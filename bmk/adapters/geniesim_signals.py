"""Genie Sim 适配层：补充派生信号（原“先人工标注”的失败模式要用）。

StateReader.read() 拼好基础 WorldState 之后调用 SignalReader.augment(state)，在物理线程里补这些字段：

| 字段 | 怎么算 | 用到它的失败标签 |
|---|---|---|
| grippers[*].pos | 夹爪中心连杆世界位置（G2：gripper_{l,r}_center_link） | ART.SLIDE slipped、HRI.GIVE arm_too_fast |
| grippers[*].grasp_type | 合爪且有接触时，按夹爪接近方向分 top / side | GRASP.HANDLE bad_grasp_pose |
| robot.head_cam / head_dir | 头部相机 prim 的世界位置和光轴（相机系 -Z） | PER.SEARCH repeated_search |
| visible | 物体包围盒中心在头部相机视锥内，且（可选）PhysX 射线先打到的是它自己 | PER.MONITOR lost_track 等 |
| robot.joint_limit | 手臂关节离限位 < 余量 | DEX.REORIENT joint_limit |
| robot_links | 手臂连杆世界包围盒 | DEX.HOLD occluded_partner |
| robot.motion_started_t | 底盘速度 / 角速度或手臂关节第一次超过阈值的时刻 | HRI.ASK acted_without_answer |
| sim_events | 物体受力扣掉夹持基准后超过契约 tear_force_n / break_force_n 时记 torn / broken | DEF torn、DEX.INSERT skewer_broken |

robot_contacts（机身接触）在 StateReader.read() 里随接触报告一起收（需要给机身连杆也开接触报告）。

环境变量（都可不设）：
  BMK_EE_LINKS         夹爪中心连杆名 JSON，默认 {"left": "gripper_l_center_link", "right": "gripper_r_center_link"}
  BMK_EE_APPROACH      夹爪接近方向在连杆系里是哪根轴，默认 +z（G2 待核对）
  BMK_HEAD_CAMERA      头部相机 prim（相对机器人根或绝对路径），默认找机器人下名字含 head 且含 front 的 Camera
  BMK_VIS_RAYCAST      1（默认）= 视锥内再用 PhysX 射线判遮挡；0 = 只看视锥
  BMK_JOINT_LIMIT_MARGIN  关节离限位多少算“到限位”，默认 0.05（弧度，约 3°）
  BMK_MOTION_SPEED     底盘速度超过多少算开始动作，默认 0.05 m/s；角速度 5 °/s；手臂关节变化 0.05 rad
  BMK_MOTION_IGNORE_S  前多少秒的动作不算（BMK_INIT 初始化会动底盘和夹爪），默认开了 BMK_INIT 时取 BMK_INIT_SETTLE，否则 0
  BMK_SIGNALS          0 = 整个模块不跑（排查问题用）

人体模型（human.*）、L2 布料撕裂、螺纹啮合状态 Genie Sim 目前没有，对应字段保持默认值，相关标签不会贴（不会误报）。
"""
from __future__ import annotations

import json
import math
import os
import re
from typing import Dict, List, Optional, Tuple

from ..state import AABB, WorldState, quat_rotate

_ARM_RE = re.compile(r"arm|gripper|hand|wrist|finger|elbow|shoulder", re.I)
_SIDE_TOKENS = {"l": "left", "left": "left", "r": "right", "right": "right"}


def side_of_name(name: str) -> Optional[str]:
    """名字按 _ 切开，有 l / r / left / right 片段就是那一侧（G2：arm_l_link3、idx21_arm_l_joint1）。"""
    for tok in re.split(r"[_/]", name.lower()):
        if tok in _SIDE_TOKENS:
            return _SIDE_TOKENS[tok]
    m = re.search(r"(left|right)", name, re.I)
    return m.group(1).lower() if m else None


def classify_grasp(approach_world: Tuple[float, float, float], top_deg: float = 35.0) -> str:
    """夹爪接近方向与竖直向下的夹角 < top_deg 为 top（从上往下抓），否则 side。"""
    n = math.sqrt(sum(c * c for c in approach_world)) or 1.0
    down = -approach_world[2] / n
    return "top" if down >= math.cos(math.radians(top_deg)) else "side"


def in_frustum(cam_pos, fwd, up, right, p, h_fov_deg: float, v_fov_deg: float, near: float, far: float) -> bool:
    d = tuple(a - b for a, b in zip(p, cam_pos))
    z = sum(a * b for a, b in zip(d, fwd))
    if not (near <= z <= far):
        return False
    x = sum(a * b for a, b in zip(d, right))
    y = sum(a * b for a, b in zip(d, up))
    return (abs(math.degrees(math.atan2(x, z))) <= h_fov_deg / 2 and
            abs(math.degrees(math.atan2(y, z))) <= v_fov_deg / 2)


def robot_link_pose(api, path: str):
    """机器人连杆世界位姿 (pos, wxyz)。形变任务（布料）的 World 跑在 cuda 上，Isaac 开 Fabric 且不回读物理结果，
    USD 上的连杆位姿一直停在加载时（12-14：DFM-1 两臂整段停在零位，躯干变换差 0.20 m / 0.20 rad）。
    这时从关节体的 PhysX 视图读（genie_sim APICore._link_pose_from_physics）；拿不到（不是关节体连杆、
    旧版 genie_sim、刚体任务）照旧读 USD。"""
    from isaacsim.core.utils.xforms import get_world_pose
    if getattr(api, "enable_deformable", False):
        # 新版 genie_sim：机器人下任意 prim（相机等非刚体也行：最近的连杆祖先 × 加载时的相对位姿）
        if hasattr(api, "_prim_pose_from_physics"):
            pose = api._prim_pose_from_physics(path.rstrip("/"))
        elif hasattr(api, "_link_pose_from_physics"):
            pose = api._link_pose_from_physics(path.rstrip("/").rsplit("/", 1)[-1])
        else:
            pose = None
        if pose is not None:
            return pose
    return get_world_pose(path)


def _quat_wxyz_mat(q):
    w, x, y, z = (float(v) for v in q)
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


class SignalReader:
    def __init__(self, reader):
        self.r = reader                    # StateReader
        self.contract = reader.contract
        self.enabled = os.environ.get("BMK_SIGNALS", "1") != "0"
        self.ee_links: Dict[str, str] = json.loads(os.environ.get(
            "BMK_EE_LINKS", '{"left": "gripper_l_center_link", "right": "gripper_r_center_link"}'))
        # 夹爪中心在该连杆系里的偏移（m），JSON {"right": [x, y, z]}；默认就是连杆原点。R1 Pro 用手腕连杆 link7，
        # 指尖在 23 cm 外：不加偏移时 drop_far_hand_contacts 会把夹得好好的接触当残留删掉，lifted 永远判不上（12-15）
        self.ee_offset: Dict[str, list] = json.loads(os.environ.get("BMK_EE_OFFSET", "{}"))
        ax = os.environ.get("BMK_EE_APPROACH", "+z")
        self.approach = tuple((1.0 if ax[0] == "+" else -1.0) if "xyz"[i] == ax[-1] else 0.0 for i in range(3))
        self.raycast = os.environ.get("BMK_VIS_RAYCAST", "1") == "1"
        self.limit_margin = float(os.environ.get("BMK_JOINT_LIMIT_MARGIN", "0.05"))
        self.motion_speed = float(os.environ.get("BMK_MOTION_SPEED", "0.05"))
        ign = os.environ.get("BMK_MOTION_IGNORE_S")
        if ign is None:
            ign = os.environ.get("BMK_INIT_SETTLE", "0.7") if os.environ.get("BMK_INIT") == "1" else "0"
        self.motion_ignore_s = float(ign)
        self.camera: Optional[str] = None
        self.cam_fov: Tuple[float, float, float, float] = (90.0, 60.0, 0.05, 10.0)   # 水平 / 竖直视场角、近 / 远
        self.arm_links: Dict[str, str] = {}          # "<side>:<连杆名>" → prim 路径
        self.arm_dofs: List[Tuple[int, str, float, float]] = []   # (dof 序号, "<side>:<关节名>", 下限, 上限)
        self.arm_q0: Optional[List[float]] = None
        self.motion_t: Optional[float] = None
        self.events: List[dict] = []
        self.grip_seg: Dict[str, tuple] = {}     # 物体 → (夹着它的手, 本段起点 t, [(t, 受力)])：按合爪后稳态受力取基准
        self._fired = set()
        self.errors: Dict[str, str] = {}             # 各子功能第一次出错的信息（写进 result.json 便于排查）
        self.unowned: Dict[str, int] = {}            # 和物体接触、却认不出是谁的刚体路径 → 次数（排查机身接触用）
        from ..fluid import FluidSignals
        self.fluid = FluidSignals.from_env()         # 绑定带 geo.fluid（液体 BMK）时读粒子流体（bmk/fluid.py）
        if self.fluid is not None:
            g = self.fluid.geo
            print(f"[bmk] 流体判定信号：{g['particles']} 盛水 {g['src']} 接水 {g.get('dst')}", flush=True)

    def _err(self, key: str, e: Exception) -> None:
        if key not in self.errors:
            self.errors[key] = f"{type(e).__name__}: {e}"

    # ---------- 回合开始（物理线程） ----------
    def setup(self, stage) -> None:
        if not self.enabled:
            return
        root = self.r.robot_root
        try:
            from pxr import Usd, UsdGeom, UsdPhysics
            want = os.environ.get("BMK_HEAD_CAMERA")
            cams = []
            for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
                path = str(prim.GetPath())
                if prim.IsA(UsdGeom.Camera):
                    cams.append(path)
                if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                    name = path.rsplit("/", 1)[-1]
                    side = side_of_name(name)
                    if side and _ARM_RE.search(name):
                        self.arm_links[f"{side}:{name}"] = path
            if want:
                self.camera = want if want.startswith("/") else f"{root}/{want}"
            else:
                pick = [c for c in cams if "head" in c.lower() and "front" in c.lower()] or \
                       [c for c in cams if "head" in c.lower()]
                self.camera = pick[0] if pick else None
            if self.camera:
                cam = UsdGeom.Camera(stage.GetPrimAtPath(self.camera))
                f = float(cam.GetFocalLengthAttr().Get())
                ha, va = float(cam.GetHorizontalApertureAttr().Get()), float(cam.GetVerticalApertureAttr().Get())
                near, far = cam.GetClippingRangeAttr().Get()
                self.cam_fov = (math.degrees(2 * math.atan(ha / (2 * f))), math.degrees(2 * math.atan(va / (2 * f))),
                                float(near), min(float(far), 10.0))
        except Exception as e:
            self._err("setup_prims", e)
        try:
            art = self.r.api._get_articulation()
            names = list(art.dof_names)
            view = getattr(art, "_articulation_view", None)
            lim = view.get_dof_limits() if view is not None else art.get_dof_limits()
            lim = lim[0] if getattr(lim, "ndim", 2) == 3 else lim
            lim = lim.cpu().numpy() if hasattr(lim, "cpu") else lim
            grip = set(self.r.gripper_joints.values())
            for i, n in enumerate(names):
                side = side_of_name(n)
                if side and "arm" in n.lower() and n not in grip:
                    self.arm_dofs.append((i, f"{side}:{n}", float(lim[i][0]), float(lim[i][1])))
        except Exception as e:
            self._err("setup_dofs", e)

    def summary(self) -> dict:
        top = sorted(self.unowned.items(), key=lambda kv: -kv[1])[:8]
        return {"camera": self.camera, "fov": [round(v, 2) for v in self.cam_fov], "arm_links": len(self.arm_links),
                "arm_dofs": len(self.arm_dofs), "ee_links": self.ee_links, "robot_root": self.r.robot_root,
                "unowned_contacts": top, "errors": self.errors}

    # ---------- 每次采样（物理线程） ----------
    def augment(self, s: WorldState) -> None:
        if self.fluid is not None and "fluid" not in self.errors:   # 判定直接要用：不受 BMK_SIGNALS=0 影响；出错一次就停
            try:
                self.fluid.augment(s)
            except Exception as e:
                self._err("fluid", e)
                print(f"[bmk] 流体判定信号出错，之后流体谓词一律判假：{type(e).__name__}: {e}", flush=True)
        if not self.enabled:
            return
        for name, fn in (("unowned", self._unowned), ("ee", self._ee), ("camera", self._camera), ("dofs", self._dofs),
                         ("links", self._links), ("motion", self._motion), ("events", self._events)):
            try:
                fn(s)
            except Exception as e:
                self._err(name, e)
        s.sim_events = list(self.events)

    def _unowned(self, s: WorldState) -> None:
        """记下和物体接触、但 _owner 认不出（既不是机器人也不是跟踪物体）的刚体路径。"""
        with self.r.contacts.lock:
            pairs = list(self.r.contacts.pairs)
        for a, b in pairs:
            ka, kb = self.r._owner(a), self.r._owner(b)
            for (k1, _), (k2, _), p in ((ka, kb, b), (kb, ka, a)):
                if k1 == "obj" and k2 == "other" and len(self.unowned) < 50:
                    self.unowned[p] = self.unowned.get(p, 0) + 1

    def _pose(self, path: str):
        p, q = robot_link_pose(self.r.api, path)
        return tuple(float(v) for v in p), tuple(float(v) for v in q)

    def _ee(self, s: WorldState) -> None:
        for side, link in self.ee_links.items():
            g = s.grippers.get(side)
            if g is None:
                continue
            path = link if link.startswith("/") else f"{self.r.robot_root}/{link}"
            p, q = self._pose(path)
            off = self.ee_offset.get(side)
            g.pos = tuple(a + b for a, b in zip(p, quat_rotate(q, tuple(off)))) if off else p
            if g.closed and g.contacts:
                g.grasp_type = classify_grasp(quat_rotate(q, self.approach))

    def _camera(self, s: WorldState) -> None:
        if not self.camera:
            return
        # 和夹爪连杆一样用 get_world_pose 读（与物理同步）；USD 相机看 -Z、上方向 +Y
        pos, q = self._pose(self.camera)
        fwd, up, right = quat_rotate(q, (0.0, 0.0, -1.0)), quat_rotate(q, (0.0, 1.0, 0.0)), quat_rotate(q, (1.0, 0.0, 0.0))
        s.robot.head_cam, s.robot.head_dir = pos, fwd
        hf, vf, near, far = self.cam_fov
        vis = set()
        q = None
        if self.raycast:
            try:
                from omni.physx import get_physx_scene_query_interface
                q = get_physx_scene_query_interface()
            except Exception as e:
                self._err("raycast", e)
        for oid, o in s.objects.items():
            c = o.aabb.center()
            if not in_frustum(pos, fwd, up, right, c, hf, vf, near, far):
                continue
            if q is not None:
                d = [a - b for a, b in zip(c, pos)]
                dist = math.sqrt(sum(x * x for x in d)) or 1e-6
                hit = q.raycast_closest(pos, tuple(x / dist for x in d), dist + 0.05)
                if hit and hit.get("hit"):
                    owner = self.r._owner(str(hit.get("rigidBody") or hit.get("collision") or ""))
                    if owner[0] == "obj" and owner[1] != oid:
                        continue            # 先打到了别的物体：被挡住
            vis.add(oid)
        s.visible = vis

    def _dof_positions(self) -> Optional[List[float]]:
        art = self.r.api._get_articulation()
        qs = art.get_joint_positions()
        qs = qs.cpu().numpy() if hasattr(qs, "cpu") else qs
        qs = qs[0] if getattr(qs, "ndim", 1) == 2 else qs
        return [float(v) for v in qs]

    def _dofs(self, s: WorldState) -> None:
        if not self.arm_dofs:
            return
        qs = self._dof_positions()
        s.robot.joint_limit = [name for i, name, lo, hi in self.arm_dofs
                               if i < len(qs) and (qs[i] - lo < self.limit_margin or hi - qs[i] < self.limit_margin)]
        s.joints.update({f"robot.{name.split(':', 1)[1]}": qs[i] for i, name, _, _ in self.arm_dofs if i < len(qs)})

    def _links(self, s: WorldState) -> None:
        if not self.arm_links:
            return
        from isaacsim.core.utils.bounds import compute_aabb, create_bbox_cache
        cache = create_bbox_cache()
        api = self.r.api
        phys = getattr(api, "enable_deformable", False) and hasattr(api, "_link_pose_from_physics")
        out = {}
        for key, path in self.arm_links.items():
            if phys:   # 形变任务：USD 包围盒停在加载时（见 robot_link_pose），用物理视图的实时位姿搬运加载时的盒子
                box = self._link_box_phys(cache, path)
                if box is not None:
                    out[key] = box
                    continue
            bb = [float(v) for v in compute_aabb(cache, prim_path=path)]
            if all(bb[i] <= bb[i + 3] for i in range(3)):   # 没有几何体的连杆（end_link、center_link）返回反向的无穷大盒子
                out[key] = AABB(tuple(bb[:3]), tuple(bb[3:]))
        s.robot_links = out

    def _link_box_phys(self, cache, path: str):
        """连杆世界包围盒：加载时的 USD 包围盒 8 个角点换到连杆系（加载时 USD 位姿，和盒子同一时刻，一致），
        再用 PhysX 视图的实时位姿换回世界系取包围盒。旋转后比贴身包围盒略大（盒子的盒子）。没有几何体 / 读不到返回 None。"""
        loc = self.__dict__.setdefault("_link_local_corners", {})
        if path not in loc:
            from isaacsim.core.utils.bounds import compute_aabb
            from isaacsim.core.utils.xforms import get_world_pose
            bb = [float(v) for v in compute_aabb(cache, prim_path=path)]
            if not all(bb[i] <= bb[i + 3] for i in range(3)):
                loc[path] = None
            else:
                p0, q0 = get_world_pose(path)
                R0 = _quat_wxyz_mat(q0)
                corners = [(x, y, z) for x in (bb[0], bb[3]) for y in (bb[1], bb[4]) for z in (bb[2], bb[5])]
                loc[path] = [tuple(sum(R0[k][i] * (c[k] - float(p0[k])) for k in range(3)) for i in range(3)) for c in corners]
        lc = loc[path]
        if lc is None:
            return None
        pose = self.r.api._link_pose_from_physics(path.rsplit("/", 1)[-1])
        if pose is None:
            return None
        p, q = pose
        R = _quat_wxyz_mat(q)
        w = [tuple(float(p[i]) + sum(R[i][k] * c[k] for k in range(3)) for i in range(3)) for c in lc]
        return AABB(tuple(min(v[i] for v in w) for i in range(3)), tuple(max(v[i] for v in w) for i in range(3)))

    def _motion(self, s: WorldState) -> None:
        if self.motion_t is None and s.t >= self.motion_ignore_s:
            moved = s.robot.speed > self.motion_speed or abs(s.robot.yaw_rate) > 5.0
            if self.arm_dofs:
                qs = [s.joints.get(f"robot.{n.split(':', 1)[1]}") for _, n, _, _ in self.arm_dofs]
                if self.arm_q0 is None:
                    self.arm_q0 = qs
                moved = moved or any(a is not None and b is not None and abs(a - b) > 0.05
                                     for a, b in zip(qs, self.arm_q0))
            if moved:
                self.motion_t = s.t
        s.robot.motion_started_t = self.motion_t

    def _events(self, s: WorldState) -> None:
        """受力扣掉“本次抓取的稳态夹持力”后超过契约 tear_force_n / break_force_n，记 torn / broken。
        基准算法同 monitors.grip_state：合爪后跳过 0.2 s，取接下来 0.5 s 的中位数；还没取到时不判。"""
        from ..monitors import GRIP_SKIP_S, GRIP_WINDOW_S
        for oid, f in s.contact_force.items():
            inst = self.contract.instances.get(oid)
            if inst is None or not any(k in inst.attrs for k in ("tear_force_n", "break_force_n")):
                continue
            holders = frozenset(h for h, g in s.grippers.items()
                                if g.holds(oid, whole=True))
            seg = self.grip_seg.get(oid)
            if seg is None or seg[0] != holders:
                seg = (holders, s.t, [])
                self.grip_seg[oid] = seg
            seg[2].append((s.t, f))
            if not holders:
                base, settling = 0.0, False
            else:
                t0 = seg[1]
                win = sorted(x for t, x in seg[2] if t0 + GRIP_SKIP_S - 1e-9 <= t <= t0 + GRIP_SKIP_S + GRIP_WINDOW_S + 1e-9)
                if s.t - t0 < GRIP_SKIP_S + GRIP_WINDOW_S - 1e-9 or not win:
                    base, settling = sum(self.contract.grip_nominal(h) for h in holders), True
                else:
                    m = len(win) // 2
                    base, settling = (win[m] if len(win) % 2 else (win[m - 1] + win[m]) / 2), False
            for attr, kind in (("tear_force_n", "torn"), ("break_force_n", "broken")):
                lim = inst.attrs.get(attr)
                if lim is None or (kind, oid) in self._fired:
                    continue
                lim = float(lim)
                if not settling and f - base > lim:
                    self._fired.add((kind, oid))
                    self.events.append({"type": kind, "obj": oid, "t": round(s.t, 3), "force_n": round(f, 1),
                                        "baseline_n": round(base, 1), "settling": settling})
