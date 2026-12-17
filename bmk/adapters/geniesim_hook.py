"""Genie Sim 判定钩子：在物理步回调里按仿真时间 20 Hz 读出 WorldState，交给 AtomJudge，并录制状态。

挂载方式见 geniesim_launch.py（不改 Genie Sim 的任何文件）。配置全部走环境变量：

  BMK_SPEC       规格卡路径；不设时只录制状态、不判定（用来检查读到的状态对不对）
  BMK_BINDINGS   参数绑定 JSON，如 '{"appliance": "benchmark_door_000"}'
  BMK_CONTRACT   资产契约，默认 contracts/placeholder_geniesim.yaml
  BMK_PRIMS      额外的 id → prim 路径 JSON（契约没写或写错时临时覆盖）
  BMK_OUT        输出目录，默认 <本仓库>/out/runs（容器里即 /workspace/output/maxinsights_sim_self/out/runs）
  BMK_RECORD     1（默认）录制每帧状态到 states.jsonl
  BMK_GRIP_DELTA 夹爪关节离开“张开端限位”多少算闭合，默认 0.15（弧度或米）
  BMK_GRIP_OPEN  张开端在关节限位的哪一头：upper（默认，omnipicker：0 rad 合死、0.785 rad 全开）或 lower；
                 读不到限位时退回用回合开始时的关节值当张开基准
  BMK_CONTROL_HZ 控制频率（Hz），判定时限按控制步数换算；默认按 physics_dt 推出（Genie Sim 每控制步 2 个物理步）
  BMK_REACH      1（默认，有规格卡时）= 每 0.5 s 用 Hard IK 沿路径判断左右手能否够到绑定的目标（手指朝下 / 朝前两档），
                 写进 reachable："<目标>|<手>"、"<目标>|<手>|down|forward"；0 = 关闭
  BMK_FIND_PRIMS 标契约用：正则，回合开始时把名字匹配的 prim 及其世界包围盒写到 found_prims.json（如 "counter|shelf|bin"）
  BMK_TARGET_FILE  测试用旁路：每 0.25 s 把各物体中心、两个夹爪中心在机器人 base_link 系下的位置写进这个 JSON，
                 供 tools/scripted_grasp_server.py 做闭环抓取。正式评测不要设（被测模型不应拿到真值）
  BMK_TEST_BASE_SHIFT  测试用：回合开始时把机器人底座沿自身朝向平移这么多米（底盘固定的任务里让目标进入可达范围）
  BMK_ROBOT_START  诊断用："x,y,yaw_deg"：回合开始时把机器人底座放到这个世界系位姿（D2 的 O2 真值站位、D3 的开局距离扫描，
                 见 tools/kosmo/p110_diag_bench.sh）；z 和倾角保持原样
  BMK_OBJ_SHIFT  诊断用："<物体id>:dx,dy;..."：回合开始时把物体（其下所有动态刚体）平移 dx,dy 米、朝向不变、速度清零。
                 K03 的 O2 / 开局距离扫描：购物车跟机器人一起挪（只挪机器人，车留在原地，推车检查点判不过）
  BMK_INIT       1 = 回合开始时按规格卡 init 初始化前置状态（站位、关节、摆放、抓持），见 bmk/init.py
  BMK_INIT_SETTLE  初始化后等多少秒再核对前置状态，默认 0.7（合拢期按回原位 0.6 s 刚结束；越晚，被测模型的动作影响越大）；核对结果写进 result.json 的 init / valid
  BMK_SEED       初始化采样（站位距离等）的随机种子，默认 0
  BMK_SNAPSHOT   每隔多少仿真秒存一份完整状态到 snapshots.jsonl（默认 1.0，0 关闭），见 geniesim_snapshot.py
  BMK_RESTORE    <回合输出目录或 snapshots.jsonl>@<秒>：回合开始时从存档恢复（代替 BMK_INIT），
                 BMK_RESTORE_LOCK 冻结秒数（默认 1.0）
  BMK_CONTACTS   1（默认）= 给物体和机器人连杆开 PhysX 接触报告；0 = 不开（诊断用，接触 / 抓持 / 碰撞类信号都会缺失）
  BMK_STAIN_VISUAL 1（默认）= 有污渍场时在台面上画可见贴片（深 / 中 / 浅三档，擦掉的格子消失），见 geniesim_stain_visual.py；0 = 只判定、画面上看不到
  BMK_NAV_ACTORS 导航测评台道具（目标点标记 nav_goal、临时障碍、走动的人体替身），JSON，见 geniesim_nav_actors.py
  BMK_SCENE_IMPULSE  1 = 机身（不含轮子）与场景 / 无关物体 / 道具的碰撞冲量写进 robot_scene_impulse（collision_scene 用）；
                 缺省 0：原有任务的判定不变（夹爪碰台面等不会突然算成碰撞）
  BMK_SELFTEST   自检（只用于验证状态读取和判定链路，不要在正式评测里设），两种写法：
                 关节："joint:<物体 id>:<关节序号>:<起始度>:<终止度>:<开始秒>:<结束秒>"，如 "joint:benchmark_door_000:0:0:80:2:5"
                 移动："move:<物体 id>:<x>,<y>,<z>:<开始秒>:<结束秒>[:<qw>,<qx>,<qy>,<qz>]"，物体在该时段内被逐帧瞬移到目标点（先竖直提起、再平移、再下放）
                 （给了四元数就同时摆成该姿态），之后松开交给物理；BMK_SELFTEST_CLEAR 调提起余量（默认 0.08 m）

当前能读的：物体位姿 / AABB、夹爪开合与指面接触（PhysX 接触报告）、物体两两接触与接触力、
铰接物体关节值、机器人底盘位姿与速度、跌倒（底盘倾角 > 45°）。
还不能读的（字段保持默认值）：可见性、IK 可达、人体模型、挂钩 / 插入 / 盖子 / 扫码 / 按键 / 污渍 / 袋口等派生关系、
机身与场景的碰撞冲量。这些要按任务资产逐项接，见 docs/adapter_signals.md。
"""
from __future__ import annotations

import json
import math
import os
import re
import threading
import time
from pathlib import Path
from typing import Dict, List, Optional, Set, Tuple

from ..contract import AssetContract
from ..composite import load_any_spec, make_judge
from ..judge import AtomJudge
from ..spec import ROOT
from ..state import AABB, GripperState, ObjState, RobotState, WorldState, state_to_dict, tilt_deg, yaw_deg
from .geniesim_signals import SignalReader, robot_link_pose

try:  # 只在 Genie Sim 环境里存在
    from geniesim_benchmark.benchmark.hooks.hook_base import HookBase
    from geniesim_benchmark.plugins.logger import Logger
    logger = Logger()
except ImportError:  # pragma: no cover - 本地单测时没有 Genie Sim
    HookBase = object
    import logging
    logger = logging.getLogger("bmk")

OBJECT_ROOTS = ("/Workspace/Objects", "/World/Objects", "/World/objects")
_SIDE_RE = re.compile(r"(?:gripper|hand)_?(l|r)(?:_|$)|(left|right)", re.I)


_ACTIVE = None   # 当前回合的钩子：录像帧打时间戳用（见 _patch_recorder）


def _patch_recorder() -> None:
    """给 Genie Sim 录像器的每个相机编码器打补丁：每成功送进编码队列一帧，记下当时的仿真时间（钩子时钟）。
    合成“画面 + 评测信息”视频时按这个时间对齐到 states.jsonl（tools/eval_video.py）。不改 Genie Sim 文件。"""
    try:
        from geniesim_benchmark.plugins.output_system import local_recorder as lr
    except ImportError:
        return
    enc = lr._CameraEncoder
    if getattr(enc, "_bmk_patched", False):
        return
    orig = enc.submit

    def submit(self, bgr_frame):
        dropped = self.frames_dropped
        orig(self, bgr_frame)
        h = _ACTIVE
        if h is not None and self.frames_dropped == dropped and not self._stop.is_set():
            h.frame_log.setdefault(self.camera_name, []).append(
                None if h._t_now is None else round(h._t_now, 4))
    enc.submit = submit
    enc._bmk_patched = True


def _log(msg: str) -> None:
    logger.info(f"[bmk] {msg}")


def _side_of(link_path: str) -> Optional[str]:
    """从机器人连杆路径判断是左手还是右手；不是手部连杆返回 None。"""
    name = link_path.rsplit("/", 1)[-1]
    if not re.search(r"gripper|hand|finger", link_path, re.I):
        return None
    m = _SIDE_RE.search(name) or _SIDE_RE.search(link_path)
    if not m:
        return None
    s = (m.group(1) or m.group(2)).lower()
    return "right" if s.startswith("r") else "left"


GRASP_OPPOSED_DOT = -0.5     # 两个手部连杆对同一物体的接触法向夹角 > 120°（点积 < -0.5）才算夹在两指之间


def _unit(v):
    n = math.sqrt(sum(x * x for x in v))
    return tuple(x / n for x in v) if n > 1e-9 else None


def grasped_objects(link_normals: Dict[str, Dict[str, Tuple[float, float, float]]],
                    opposed_dot: float = GRASP_OPPOSED_DOT) -> Set[str]:
    """一只手的“真被夹住的物体”：{物体: {手部连杆: 该连杆对物体的平均接触法向（手 → 物体方向，世界系）}}。
    至少两个连杆的法向相对（点积 < opposed_dot），即物体被两侧指面从相反方向压着。
    合着爪用指背 / 拳头推（法向都朝推的方向）、拿着笔时别的物体蹭到一侧指面（只有一侧），都不算。"""
    out = set()
    for oid, per_link in link_normals.items():
        ns = [u for u in (_unit(n) for n in per_link.values()) if u is not None]
        if any(sum(a * b for a, b in zip(ns[i], ns[j])) < opposed_dot
               for i in range(len(ns)) for j in range(i + 1, len(ns))):
            out.add(oid)
    return out


def latch_held(prev: Set[str], closed: bool, contacts, held: Optional[Set[str]]) -> Optional[Set[str]]:
    """“真夹住”加锁存（2026-12-06）：两侧法向相对的判据（grasped_objects）在夹得好好的时候也会闪——PhysX 接触报告
    某一帧只给一侧连杆的法向（侧握圆柱形杯身最常见），holding 就掉一帧，判定卡贴 lost:grasp / dropped_source
    （LIQ-1 倒水：杯子离夹爪中心一直 0.9 cm、夹爪一直合着，held 却跳了 20 次，回合判失败）。
    规则：夹爪合着、和这个物体还有接触，就继续算夹住；张开或接触断了才放掉。没有法向信息（held=None）原样返回。"""
    if held is None:
        return None
    if not closed:
        return set(held)
    touching = set()
    for c in contacts or ():
        c = c if isinstance(c, str) else str(c)
        touching.add(c)
        touching.add(c.split(".", 1)[0])
    return {o for o in prev if o in touching} | set(held)


CARRIED_S = 0.5     # 只靠这只手托住多久算拿着


class CarriedTracker:
    """“悬空且只靠这只手”也算夹住（2026-12-16）：斜着夹住躺倒的瓶子时，两侧指面的接触法向没到 120° 相对，
    grasped_objects 一直为空，瓶子离桌 8 cm 停了 34 s 仍判“没拿起”（客房归位子测试 sg1）。
    规则：夹爪合着、至少两个手部连杆碰着它、没有任何别的东西碰着它，连续 CARRIED_S 秒。
    这个物体必须先有过手以外的接触（说明它和台面的接触报得出来），否则不用这条。"""

    def __init__(self):
        self.supported: Set[str] = set()              # 有过手以外接触的物体
        self.since: Dict[Tuple[str, str], float] = {}

    def update(self, t: float, closed: Dict[str, bool], touch: Dict[str, Dict[str, Set[str]]]) -> Dict[str, Set[str]]:
        """touch：{物体: {"left" / "right" / "other": 碰着它的刚体路径}}"""
        self.supported |= {o for o, by in touch.items() if by.get("other")}
        out: Dict[str, Set[str]] = {"left": set(), "right": set()}
        now = {}
        for o, by in touch.items():
            for side, rest in (("left", "right"), ("right", "left")):
                if o in self.supported and closed.get(side) and len(by.get(side) or ()) >= 2 \
                        and not by.get("other") and not by.get(rest):
                    t0 = now[(side, o)] = self.since.get((side, o), t)
                    if t - t0 >= CARRIED_S - 1e-6:
                        out[side].add(o)
        self.since = now
        return out


# 手部接触的几何兜底：夹爪中心离物体包围盒超过这么远，指面不可能还碰着它
HAND_CONTACT_MAX_M = float(os.environ.get("BMK_HAND_CONTACT_MAX_M", "0.08"))


def _aabb_dist(p, box) -> float:
    """点到轴对齐包围盒的距离（在盒内为 0）"""
    return math.sqrt(sum(max(l - v, 0.0, v - h) ** 2 for v, l, h in zip(p, box.lo, box.hi)))


def drop_far_hand_contacts(state, max_m: float = HAND_CONTACT_MAX_M) -> int:
    """去掉夹爪中心离物体包围盒超过 max_m 的手部接触（及 held 里的同一物体），返回去掉的个数。

    接触只靠 PhysX 的 FOUND / LOST 事件维护（ContactCollector），按刚体对记。凸分解的物体有多个碰撞形状，
    松手后指面拖着物体离开时 LOST 偶尔收不到，接触就一直挂着：手已抬高 10 cm，released 仍为假，
    放进去了也判不了（2026-12-10 RoboDojo 酸奶入筐 L1/L2/L3/L6/L7，夹爪 z 0.697→0.797 仍报接触酸奶）。
    指面接触点离夹爪中心只有 2–3 cm，8 cm 以外的接触必定是残留。max_m <= 0 关掉。"""
    if max_m <= 0:
        return 0
    n = 0
    for g in (state.grippers or {}).values():
        if g.pos is None or not g.contacts:
            continue
        far = set()
        for c in g.contacts:
            o = state.objects.get(str(c).split(".")[0])
            if o is not None and o.aabb is not None and _aabb_dist(g.pos, o.aabb) > max_m:
                far.add(c)
        if far:
            g.contacts = set(g.contacts) - far
            if g.held:
                g.held = {h for h in g.held if h not in far and str(h).split(".")[0] not in {str(x).split(".")[0] for x in far}}
            n += len(far)
    return n


class ContactCollector:
    """PhysX 接触报告：维护“当前接触中的刚体对”，以及两次采样之间每对的峰值冲量。

    拉取模式只返回最近一个物理步的事件，所以必须每个物理步都 poll（在 _on_tick 里做），
    否则会漏掉 LOST 事件，造成“已经分开却仍显示接触”。
    """

    def __init__(self):
        self.pairs: Dict[Tuple[str, str], float] = {}   # 当前接触中的对 → 最近一次冲量模长
        self.peak: Dict[Tuple[str, str], float] = {}    # 自上次 snapshot 以来的峰值冲量
        self.normals: Dict[Tuple[str, str], Tuple[float, float, float]] = {}   # 当前接触对 → 接触点单位法向之和（按 key[0] → key[1] 定向）
        # PhysX 按碰撞块逐对上报，一对刚体可以有很多条（凸分解的物体、手指）：各块相加，LOST 只去掉那一块（同 stage-saucer adbbdf3）
        self._parts: Dict[Tuple[str, str], Dict[Tuple[int, int], tuple]] = {}
        self._paths: Dict[int, str] = {}
        self.lock = threading.Lock()
        self.sub = None
        self.mode = "none"

    def start(self):
        try:
            from omni.physx import get_physx_simulation_interface
            self.iface = get_physx_simulation_interface()
        except Exception as e:  # pragma: no cover
            _log(f"接触报告不可用：{e}")
            return
        if hasattr(self.iface, "get_contact_report"):
            self.mode = "pull"
        else:
            self.sub = self.iface.subscribe_contact_report_events(self._on_report)
            self.mode = "push"
        _log(f"接触报告模式：{self.mode}")

    def stop(self):
        self.sub = None

    def poll(self):
        if self.mode == "pull":
            headers, data = self.iface.get_contact_report()
            self._on_report(headers, data)

    def _on_report(self, headers, data):
        # 每个物理步都跑，液体任务一步有几千个接触点：直接取 .x/.y/.z，路径查缓存（2026-12-16 量到逐点 getattr 占回合时间 90 %）
        path = self._path
        with self.lock:
            for h in headers:
                a, b = path(h.actor0), path(h.actor1)
                key = (a, b) if a < b else (b, a)
                t = int(h.type)   # 0 FOUND, 1 LOST, 2 PERSIST（omni.physx ContactEventType 的取值）
                cols = (int(getattr(h, "collider0", 0)), int(getattr(h, "collider1", 0)))
                parts = self._parts.setdefault(key, {})
                if t == 1:
                    parts.pop(cols, None)
                    self._merge(key, parts)
                    continue
                n = h.num_contact_data
                ix = iy = iz = nx = ny = nz = 0.0
                sgn = 1.0 if key[0] == a else -1.0   # 法向按 key 的顺序定向；PhysX 的正负约定不影响“是否相对”的判断
                for d in (data[h.contact_data_offset:h.contact_data_offset + n] if n else ()):
                    v = d.impulse
                    ix += v.x; iy += v.y; iz += v.z
                    v = d.normal
                    x, y, z = v.x, v.y, v.z
                    q = math.sqrt(x * x + y * y + z * z)
                    if q > 1e-9:
                        nx += sgn * x / q; ny += sgn * y / q; nz += sgn * z / q
                m = math.sqrt(ix * ix + iy * iy + iz * iz)
                old = parts.get(cols)
                parts[cols] = (m, (nx, ny, nz) if n else old and old[1])
                self._merge(key, parts)
                self.peak[key] = max(self.peak.get(key, 0.0), m)

    def _merge(self, key, parts) -> None:
        """一对刚体各碰撞块的合计写回 pairs / normals；一块都不剩才算分开"""
        if not parts:
            for d in (self._parts, self.pairs, self.normals):
                d.pop(key, None)
            return
        self.pairs[key] = sum(m for m, _ in parts.values())
        ns = [n for _, n in parts.values() if n is not None]
        if ns:
            self.normals[key] = tuple(map(sum, zip(*ns)))
        else:
            self.normals.pop(key, None)

    def _path(self, i) -> str:
        """prim 路径的整数句柄 → 字符串（缓存）"""
        p = self._paths.get(i)
        if p is None:
            from pxr import PhysicsSchemaTools
            p = self._paths[i] = str(PhysicsSchemaTools.intToSdfPath(i))
        return p

    def snapshot(self) -> Tuple[Dict[Tuple[str, str], float], Dict[Tuple[str, str], float]]:
        """返回（当前接触对, 区间峰值冲量），并清空峰值。"""
        with self.lock:
            cur, peak = dict(self.pairs), self.peak
            self.peak = {}
            self.last_normals = dict(self.normals)
            return cur, peak


class StateReader:
    """在物理线程里读 Genie Sim 场景，拼成 WorldState。"""

    def __init__(self, env, contract: AssetContract, prim_overrides: Dict[str, str], grip_delta: float):
        self.env = env
        self.api = env.api_core
        self.contract = contract
        self.grip_delta = grip_delta
        self.objects: Dict[str, str] = {}          # id → prim 根路径
        self.prim_overrides = prim_overrides
        self.robot_root = getattr(self.api, "robot_prim_path", None) or ""
        cfg = getattr(env, "cfg", {}) or {}
        gj = list(cfg.get("gripper_joints", []))
        self.gripper_joints = {"left": gj[0], "right": gj[1]} if len(gj) >= 2 else {}
        self.grip_q0: Dict[str, float] = {}
        self.grip_limits: Dict[str, Tuple[float, float]] = {}
        self._held_latch: Dict[str, Set[str]] = {}    # 每只手锁存的“真夹住”物体（latch_held）
        self._carried = CarriedTracker()
        self.contacts = ContactCollector()
        self.signals = SignalReader(self)          # 补充派生信号（末端、相机视野、关节限位、手臂连杆……）

    # ---------- 回合开始时（物理线程） ----------
    def setup(self):
        from isaacsim.core.utils.stage import get_current_stage
        from pxr import PhysxSchema, UsdPhysics
        stage = get_current_stage()
        for root in OBJECT_ROOTS:
            p = stage.GetPrimAtPath(root)
            if p and p.IsValid():
                for c in p.GetChildren():
                    self.objects.setdefault(c.GetName(), str(c.GetPath()))
        for oid, inst in self.contract.instances.items():
            if inst.prim and stage.GetPrimAtPath(inst.prim).IsValid():
                self.objects[oid] = inst.prim
        self.objects.update(self.prim_overrides)
        # 可搬动的物体：prim 下有非运动学的刚体（货架、台面、背景等固定物没有）。写进 targets.json 的 movable，
        # Agent 按夹爪接触认“手里拿的是什么”时只认这些（2026-11-24：没抓住时指面碰着货架，被认成拿着货架）
        from pxr import Usd
        self.movable = set()
        for oid, root in self.objects.items():
            rp = stage.GetPrimAtPath(root)
            if not rp or not rp.IsValid():
                continue
            for prim in Usd.PrimRange(rp):
                if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                    kin = UsdPhysics.RigidBodyAPI(prim).GetKinematicEnabledAttr().Get()
                    en = UsdPhysics.RigidBodyAPI(prim).GetRigidBodyEnabledAttr().Get()
                    if not kin and en is not False:
                        self.movable.add(oid)
                        break
        # 给物体刚体和手部连杆打开接触报告（阈值 0：任何接触都上报）
        n = 0
        roots = list(self.objects.values()) + ([self.robot_root] if self.robot_root else [])
        if os.environ.get("BMK_CONTACTS", "1") == "0":    # 诊断用：完全不开接触报告（接触类信号都会缺失）
            roots = []
        for root in roots:
            rp = stage.GetPrimAtPath(root)
            if not rp or not rp.IsValid():
                continue
            from pxr import Usd
            for prim in Usd.PrimRange(rp):
                if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
                    continue
                path = str(prim.GetPath())
                # 机身连杆也开：机身碰到门 / 货架等要记 robot_contacts。BMK_BODY_CONTACTS=0 时只开手部
                if root == self.robot_root and _side_of(path) is None and os.environ.get("BMK_BODY_CONTACTS", "1") == "0":
                    continue
                if prim.HasAPI(PhysxSchema.PhysxContactReportAPI):
                    # 资产里已经开了接触报告（如 kosmo 场景的 genie_g2 外壳预先写好，阈值 0）就不再写：
                    # 运行时改 apiSchemas 会让该刚体子树重组，已被 Genie Sim 包进铰接视图的物体（微波炉、保温壶）
                    # 会让物理视图失效，机器人关节也读不到了（2026-11-24 实测 Failed to get DOF positions）
                    n += 1
                    continue
                api = PhysxSchema.PhysxContactReportAPI.Apply(prim)
                api.CreateThresholdAttr().Set(0.0)
                n += 1
        self.contacts.start()
        self.signals.setup(stage)
        _log(f"补充信号：{self.signals.summary()}")
        q = self._joint_state()
        self.grip_q0 = {s: q.get(j, 0.0) for s, j in self.gripper_joints.items()}
        try:
            art = self.api._get_articulation()
            names = list(art.dof_names)
            self._art, self._dof_names = art, names     # 读夹爪的指令目标用（_grip_commanded）
            view = getattr(art, "_articulation_view", None)
            lim = (view.get_dof_limits() if view is not None else art.get_dof_limits())
            lim = lim[0] if getattr(lim, "ndim", 2) == 3 else lim
            lim = lim.cpu().numpy() if hasattr(lim, "cpu") else lim
            for side, j in self.gripper_joints.items():
                if j in names:
                    lo, hi = (float(v) for v in lim[names.index(j)])
                    self.grip_limits[side] = (lo, hi)
        except Exception as e:
            _log(f"读夹爪关节限位失败：{e}")
        _log(f"跟踪 {len(self.objects)} 个物体，{n} 个刚体开启接触报告；夹爪关节 {self.gripper_joints} "
             f"初值 {self.grip_q0} 限位 {self.grip_limits}")

    def write_targets(self, path: str, t: float, objects: Dict[str, ObjState], grippers=None) -> None:
        """测试旁路：物体中心和夹爪中心换算到 base_link 系后写文件（原子替换）。"""
        import numpy as np
        from isaacsim.core.utils.xforms import get_world_pose
        from scipy.spatial.transform import Rotation as R
        # 底座连杆和夹爪中心按机型（12-09 G1 A 轨）：G2 = base_link + gripper_*_center_link；仿真接口（G1 是 bmk/adapters/isaac_g1.G1Api）
        # 可以给 target_base_link（G1：pelvis，和 Agent2FootAct 的 base_link 同一个系）和 target_gripper_centers
        # {side: (连杆, 连杆系里的偏移, 连杆系 → 夹爪系（+z 接近方向）的旋转)}
        base_link = getattr(self.api, "target_base_link", None) or "base_link"
        centers = getattr(self.api, "target_gripper_centers", None) or {
            "left": ("gripper_l_center_link", None, None), "right": ("gripper_r_center_link", None, None)}
        bp, bq = robot_link_pose(self.api, f"{self.robot_root}/{base_link}")
        rot = R.from_quat([bq[1], bq[2], bq[3], bq[0]]).as_matrix()
        to_base = lambda p: (rot.T @ (np.asarray(p, dtype=float) - np.asarray(bp, dtype=float))).tolist()
        rot_to_base = lambda q: (rot.T @ R.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()).tolist()
        hands, hands_rot = {}, {}
        for side, (link, off, rfix) in centers.items():
            try:
                hp, hq = robot_link_pose(self.api, f"{self.robot_root}/{link}")
                Rl = R.from_quat([hq[1], hq[2], hq[3], hq[0]]).as_matrix()
                p = np.asarray(hp, dtype=float) + (Rl @ np.asarray(off, dtype=float) if off is not None else 0.0)
                hands[side] = to_base(p)
                Rg = Rl @ np.asarray(rfix, dtype=float) if rfix is not None else Rl
                hands_rot[side] = (rot.T @ Rg).tolist()
            except Exception:
                pass
        data = {"t": t, "objects": {k: to_base(o.aabb.center()) for k, o in objects.items()},
                "objects_size": {k: [h - l for l, h in zip(o.aabb.lo, o.aabb.hi)] for k, o in objects.items()},
                "objects_rot": {k: rot_to_base(o.quat) for k, o in objects.items()},   # 物体姿态（base_link 系旋转矩阵）
                "gripper_center": hands, "gripper_rot": hands_rot,
                "base": {"pos": [float(v) for v in bp], "rot": rot.tolist()},            # 底座在世界系的位姿
                "movable": sorted(getattr(self, "movable", ()))}                           # 可搬动的物体（动态刚体）
        if getattr(self, "init_held", None):                                         # 初始化（BMK_INIT holding）放进手里的：手 → 物体
            data["init_held"] = dict(self.init_held)
        if grippers:                                                                 # 夹爪指面接触（Agent 技能判断抓没抓住）
            data["gripper_contacts"] = {k: sorted(g.contacts) for k, g in grippers.items()}
        tmp = path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(data, f)
        os.replace(tmp, path)

    def _grip_commanded(self) -> Dict[str, bool]:
        """夹爪是否被指令合上：关节驱动目标离张开端 > grip_delta。
        2026-11-30 能力冒烟 BMK 发现：物体宽度接近夹爪最大开口（8.4 cm 的纸盒）时，合爪指令发了、盒子也被夹起来搬走了，
        但手指关节一直停在张开限位（0.785 rad），按关节位置判永远是“张开”，holding 恒为假。"""
        out = {}
        art = getattr(self, "_art", None)
        if art is None:
            return out
        try:
            jp = art.get_applied_action().joint_positions
        except Exception:
            return out
        if jp is None:
            return out
        for side, j in self.gripper_joints.items():
            try:
                v = float(jp[self._dof_names.index(j)])
            except (ValueError, IndexError, TypeError):
                continue
            if v == v:      # 不是 NaN（没下发过目标的关节是 NaN）
                out[side] = abs(v - self.open_ref(side)) > self.grip_delta
        return out

    def open_ref(self, side: str) -> float:
        lim = self.grip_limits.get(side)
        if lim:
            return lim[1] if os.environ.get("BMK_GRIP_OPEN", "upper") == "upper" else lim[0]
        return self.grip_q0.get(side, 0.0)

    def _joint_state(self) -> Dict[str, float]:
        try:
            return dict(self.api._get_joint_state_dict() or {})
        except Exception:
            return {}

    def _owner(self, path: str) -> Tuple[str, Optional[str]]:
        """刚体路径 → ("obj", id) / ("hand", side) / ("other", None)。"""
        if self.robot_root and path.startswith(self.robot_root + "/"):
            side = _side_of(path)
            return ("hand", side) if side else ("robot", None)
        for oid, root in self.objects.items():
            if path == root or path.startswith(root + "/"):
                return "obj", oid
        return "other", None

    def _pose_path(self, root: str) -> str:
        """读物体位姿用的 prim：根下有 entity 或根本身是刚体时用根（Genie Sim 资产）；否则用根下第一个刚体
        （kosmo 资产的根是不动的 Xform，刚体在 <物体>/Model/Links/<link>，读根的位姿永远是初始位姿，倾倒判不出来）。"""
        cache = self.__dict__.setdefault("_pose_paths", {})
        if root not in cache:
            from isaacsim.core.utils.stage import get_current_stage
            from pxr import Usd, UsdPhysics
            stage = get_current_stage()
            rp = stage.GetPrimAtPath(root)
            path = root
            if rp and rp.IsValid() and not stage.GetPrimAtPath(root + "/entity").IsValid() and not rp.HasAPI(UsdPhysics.RigidBodyAPI):
                for prim in Usd.PrimRange(rp):
                    if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                        path = str(prim.GetPath())
                        break
            cache[root] = path
        return cache[root]

    def _rigid_whole(self, root: str) -> bool:
        """物体内部没有关节（整个是一块刚体）：位姿不变时包围盒也不变，可以复用。带关节的（冰箱门、微波炉门）根节点
        不动、门在动，包围盒会变，不能复用。每个物体只查一次。"""
        cache = self.__dict__.setdefault("_rigid_whole_cache", {})
        if root not in cache:
            ok = True
            try:
                from pxr import Usd, UsdPhysics
                from isaacsim.core.utils.stage import get_current_stage
                rp = get_current_stage().GetPrimAtPath(root)
                for prim in Usd.PrimRange(rp):
                    if prim.IsA(UsdPhysics.Joint) or prim.HasAPI(UsdPhysics.ArticulationRootAPI):
                        ok = False
                        break
            except Exception:
                ok = False
            cache[root] = ok
        return cache[root]

    # ---------- 每次采样（物理线程） ----------
    def read(self, t: float, physics_dt: float) -> WorldState:
        from isaacsim.core.utils.bounds import compute_aabb, create_bbox_cache
        from isaacsim.core.utils.xforms import get_world_pose

        cache = create_bbox_cache()
        objects: Dict[str, ObjState] = {}
        # 包围盒复用（12-05）：整块刚体的物体位姿和上次一样（逐分量差 < 1e-7）就用上次的包围盒，结果和重算完全一样；
        # 剖析里每步给所有物体重算 compute_aabb 占仿真主线程约 5–6%（场景里多数商品不动）。BMK_AABB_REUSE=0 关
        reuse = os.environ.get("BMK_AABB_REUSE", "1") != "0"
        last_bb = self.__dict__.setdefault("_last_bb", {})
        for oid, root in self.objects.items():
            try:
                pos, quat = self.api.get_obj_world_pose(self._pose_path(root))
                key = tuple(float(x) for x in pos) + tuple(float(x) for x in quat)
                prev = last_bb.get(oid)
                if reuse and prev is not None and all(abs(a - b) < 1e-7 for a, b in zip(prev[0], key)) \
                        and self._rigid_whole(root):
                    bb = prev[1]
                else:
                    bb = compute_aabb(cache, prim_path=root)
                    last_bb[oid] = (key, bb)
                objects[oid] = ObjState(tuple(float(x) for x in pos), AABB(tuple(map(float, bb[:3])), tuple(map(float, bb[3:]))),
                                        tuple(float(x) for x in quat))
            except Exception:
                continue

        # 接触：夹爪指面、物体两两、每个物体的最大接触力
        hand_contacts: Dict[str, Set[str]] = {"left": set(), "right": set()}
        hand_normals: Dict[str, Dict[str, Dict[str, Tuple[float, float, float]]]] = {"left": {}, "right": {}}
        pair_contacts: Set[frozenset] = set()
        touch: Dict[str, Dict[str, Set[str]]] = {}   # 物体 → 碰着它的刚体，按左手 / 右手 / 其它分（CarriedTracker）
        body_contacts: Set[str] = set()            # 机身（非手部连杆）接触到的物体
        force: Dict[str, float] = {}
        dt = physics_dt or 1 / 60
        current, peak = self.contacts.snapshot()
        normals = getattr(self.contacts, "last_normals", {})
        for (a, b) in current:
            ka, kb = self._owner(a), self._owner(b)
            impulse = peak.get((a, b), current[(a, b)])
            for (k1, v1), (k2, v2), link in ((ka, kb, a), (kb, ka, b)):
                if k2 == "obj" and not (k1 == "obj" and v1 == v2):
                    touch.setdefault(v2, {}).setdefault(v1 if k1 == "hand" else "other", set()).add(link)
            for (k1, v1), (k2, v2), link, sgn in ((ka, kb, a, 1.0), (kb, ka, b, -1.0)):
                if k1 == "hand" and k2 == "obj":
                    hand_contacts[v1].add(v2)
                    n = normals.get((a, b))
                    if n is not None:          # 手 → 物体方向；同一连杆碰同一物体的多个刚体时累加
                        per = hand_normals[v1].setdefault(v2, {})
                        old = per.get(link, (0.0, 0.0, 0.0))
                        per[link] = tuple(o + sgn * x for o, x in zip(old, n))
            if {ka[0], kb[0]} == {"robot", "obj"}:
                body_contacts.add(ka[1] if ka[0] == "obj" else kb[1])
            if ka[0] == "obj" and kb[0] == "obj" and ka[1] != kb[1]:
                pair_contacts.add(frozenset((ka[1], kb[1])))
            for k, v in (ka, kb):
                if k == "obj":
                    force[v] = max(force.get(v, 0.0), impulse / dt)
        # 机身碰撞冲量（BMK_SCENE_IMPULSE=1 时）：机器人连杆（不含轮子）↔ 非机器人的刚体，两次采样间的峰值；
        # 手部连杆碰物体（抓取）不算
        scene_imp = 0.0
        if os.environ.get("BMK_SCENE_IMPULSE") == "1":
            for (a, b) in current:
                ka, kb = self._owner(a), self._owner(b)
                if (ka[0] in ("robot", "hand")) == (kb[0] in ("robot", "hand")):
                    continue
                link, other = (a, kb) if ka[0] in ("robot", "hand") else (b, ka)
                if "wheel" in link.lower():         # 轮子着地不算
                    continue
                if (ka[0] == "hand" or kb[0] == "hand") and other[0] == "obj":
                    continue
                scene_imp = max(scene_imp, peak.get((a, b), current[(a, b)]))

        q = self._joint_state()
        joints: Dict[str, float] = {}
        grippers = {}
        for side, j in self.gripper_joints.items():   # 原始值也录下来，便于标定开合方向
            joints[f"robot.{j}"] = float(q.get(j, 0.0))
        cmd = self._grip_commanded()
        shut = {}
        for side in ("left", "right"):
            j = self.gripper_joints.get(side)
            shut[side] = j is not None and (abs(q.get(j, 0.0) - self.open_ref(side)) > self.grip_delta
                                            or (cmd.get(side, False) and bool(hand_contacts[side])))
        carried = self._carried.update(t, shut, touch)
        for side in ("left", "right"):
            j = self.gripper_joints.get(side)
            closed = j is not None and abs(q.get(j, 0.0) - self.open_ref(side)) > self.grip_delta
            # 关节被宽物体挡在张开端时：指令是合上、且指面正接触着东西，也算合上（夹着）
            closed = closed or (cmd.get(side, False) and bool(hand_contacts[side]))
            # 真夹住的物体：两侧接触法向相对（见 grasped_objects）。接触报告没给法向时（BMK_CONTACTS=0 等）退回原判据
            held = grasped_objects(hand_normals[side]) if self.contacts.mode != "none" else None
            held = latch_held(self._held_latch.get(side, set()), closed, hand_contacts[side], held)   # 去闪烁
            if held is not None:
                held = held | carried[side]
            self._held_latch[side] = held or set()
            grippers[side] = GripperState(closed=closed, contacts=hand_contacts[side], held=held)

        # 铰接物体：关节值。转动关节换算成度；契约 part 可声明 unit: m（滑动）或 joint_index
        arts = getattr(self.api, "articulat_objects", {}) or {}
        for oid, root in self.objects.items():
            art = arts.get(root) or arts.get(root + "/entity") or next((v for k, v in arts.items() if root and k.startswith(root + "/")), None)   # 铰接根在物体根下面（kosmo 资产：<物体>/Model/Links/cabinet）
            if art is None:
                continue
            try:
                vals = [float(v) for v in art.get_joint_positions()]
            except Exception:
                continue
            inst = self.contract.instances.get(oid)
            parts = {k: v for k, v in (inst.parts.items() if inst else []) if "joint_index" in (v or {})}
            if not parts:
                parts = {"door": {"joint_index": 0}}
            for part, attr in parts.items():
                i = int(attr.get("joint_index", 0))
                if i < len(vals):
                    joints[f"{oid}.{part}"] = vals[i] if attr.get("unit") == "m" else math.degrees(vals[i])
            for i, v in enumerate(vals):
                joints.setdefault(f"{oid}.joint{i}", v)

        # 机器人底盘
        robot = RobotState()
        fallen = False
        try:
            art = self.api._get_articulation()
            if getattr(self.api, "enable_deformable", False):
                # 布料任务世界跑在 cuda 上，USD 里机器人根姿态冻在载入时，摔倒 / 底座转向都看不到（12-14）：读物理视图
                pos, quat = robot_link_pose(self.api, f"{self.robot_root}/base_link")
            else:
                pos, quat = art.get_world_pose()
            quat = tuple(float(x) for x in quat)
            robot.base = (float(pos[0]), float(pos[1]), yaw_deg(quat))
            lv = art.get_linear_velocity(); av = art.get_angular_velocity()
            robot.speed = math.hypot(float(lv[0]), float(lv[1]))
            robot.yaw_rate = math.degrees(float(av[2]))
            fallen = tilt_deg(quat) > 45.0
        except Exception:
            pass

        s = WorldState(t=round(t, 4), objects=objects, grippers=grippers, contacts=pair_contacts,
                       joints=joints, contact_force=force, robot=robot, robot_fallen=fallen, robot_contacts=body_contacts,
                       robot_scene_impulse=scene_imp)
        self.signals.augment(s)
        drop_far_hand_contacts(s)      # 残留的手部接触（LOST 事件漏收），要在 augment 给出夹爪位置之后
        return s


class BmkJudgeHook(HookBase):
    """每个回合：start 时建读取器、注册物理步回调；end 时注销并写出判定记录。"""

    def __init__(self):
        self.spec_path = os.environ.get("BMK_SPEC")
        self.bindings = json.loads(os.environ.get("BMK_BINDINGS", "{}"))
        self.contract = AssetContract.load(os.environ.get("BMK_CONTRACT", str(ROOT / "contracts/placeholder_geniesim.yaml")))
        self.prims = json.loads(os.environ.get("BMK_PRIMS", "{}"))
        self.out_root = Path(os.environ.get("BMK_OUT", str(ROOT / "out/runs")))
        self.record = os.environ.get("BMK_RECORD", "1") == "1"
        # 优先级：BMK_GRIP_DELTA 环境变量 > 契约 grip_delta > 0.15（omnipicker 标定）
        cd = self.contract.grip_delta
        self.grip_delta = float(os.environ.get("BMK_GRIP_DELTA") or (cd if cd is not None else 0.15))
        self.spec = load_any_spec(self.spec_path) if self.spec_path else None   # 原子操作卡、子任务卡、任务卡都行
        self.judge: Optional[AtomJudge] = None
        self.reader: Optional[StateReader] = None
        self._name = f"bmk_judge_{id(self)}"
        self._t0 = None
        self._next = 0.0
        self._dt = 1.0 / float((self.spec or {}).get("judge_hz", 20))
        self._fh = None
        self.errors: List[str] = []
        self.n = 0
        self.diag = {"ticks": 0, "physics_dt": None, "sim_time_first": None, "sim_time_last": None,
                     "env_step_start": None, "env_step_end": None, "wall_start": None, "wall_end": None}
        st = os.environ.get("BMK_SELFTEST")
        self.selftest = None
        if st:
            kind, *rest = st.split(":")
            if kind == "joint":
                oid, idx, d0, d1, t0, t1 = rest
                self.selftest = ("joint", oid, int(idx), float(d0), float(d1), float(t0), float(t1))
            elif kind == "move":
                oid, xyz, t0, t1, *q = rest
                quat = tuple(float(v) for v in q[0].split(",")) if q else None
                self.selftest = ("move", oid, tuple(float(v) for v in xyz.split(",")), float(t0), float(t1), quat)
            else:
                raise ValueError(f"BMK_SELFTEST 写法不对：{st}")
        self._move_start = None
        self.init = None
        self._ctrl_step = 0
        self.reach = None
        self.answers = None      # 结构化作答通道（bmk/answers.py）
        self.truth = None        # 真值（bmk/truth.py）
        self.probes = None       # 运行器施加的测试（bmk/probes.py）
        self.derived = None      # 派生关系：挂上 / 插入 / 盖上 / 扫码 / 按键 / 门锁（bmk/derived.py）
        self.stain = None        # 污渍覆盖（bmk/stain.py）
        self.stain_visual = None  # 污渍可见贴片（geniesim_stain_visual.py）
        self.stain_counts = {}
        self.snapshotter = None  # 回合存档（adapters/geniesim_snapshot.py，BMK_SNAPSHOT）
        self.restorer = None     # 从存档恢复（BMK_RESTORE）
        self.human = None        # 脚本化人体替身（bmk/human.py、adapters/geniesim_human.py），BMK_HUMAN 给配置时才建
        self.nav_actors = None   # 导航测评台道具（adapters/geniesim_nav_actors.py），BMK_NAV_ACTORS 给配置时才建
        self.perturb = None      # 扰动测试：回合中途触发事件（bmk/perturb.py、adapters/geniesim_perturb.py），BMK_PERTURB 给配置时才建
        self.robust = None       # 扰动集 / 难例集的开局改动（adapters/geniesim_robust.py），BMK_ROBUST 给配置时才建
        self._probe_forces = []
        self._bodies: Dict[str, Optional[str]] = {}
        self._last_pos: Dict[str, Tuple[float, float, float]] = {}
        self.control_hz: Optional[float] = None      # 控制频率，第一个物理步时由 physics_dt 推出（见 _on_tick）
        self.frame_log: Dict[str, List[Optional[float]]] = {}   # 相机名 → 每帧的仿真时间
        self._t_now: Optional[float] = None

    # Genie Sim 回调签名：(env, action)
    def start_callback(self, env, _):
        global _ACTIVE
        _ACTIVE = self
        _patch_recorder()
        stamp = time.strftime("%Y%m%d-%H%M%S")
        task = getattr(env, "sub_task_name", None) or "task"
        self.out_dir = self.out_root / f"{stamp}_{task}"
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.ended = False
        shift = float(os.environ.get("BMK_TEST_BASE_SHIFT", "0") or 0)
        if shift:
            pos, quat = env.api_core.get_obj_world_pose("robot")
            yaw = math.radians(yaw_deg(tuple(float(v) for v in quat)))
            new = [float(pos[0]) + shift * math.cos(yaw), float(pos[1]) + shift * math.sin(yaw), float(pos[2])]
            env.api_core.reset_robot_base(new, [float(v) for v in quat])
            _log(f"测试：底座平移 {shift} m → {new}")
        self.reader = StateReader(env, self.contract, self.prims, self.grip_delta)
        env.api_core.run_on_physics_loop(self.reader.setup)
        self.human = None
        if os.environ.get("BMK_HUMAN"):
            try:
                from .geniesim_human import GenieSimHuman
                self.human = GenieSimHuman(json.loads(os.environ["BMK_HUMAN"]), self.reader, self.contract.robot_radius_m)
                env.api_core.run_on_physics_loop(self.human.setup)
                _log(f"人体替身：{self.human.summary()}")
            except Exception as e:
                self.errors.append(f"human init {type(e).__name__}: {e}")
                self.human = None
        self.nav_actors = None
        if os.environ.get("BMK_NAV_ACTORS"):
            try:
                from .geniesim_nav_actors import NavActors
                self.nav_actors = NavActors(json.loads(os.environ["BMK_NAV_ACTORS"]), self.reader)
                env.api_core.run_on_physics_loop(self.nav_actors.setup)
                _log(f"导航道具：{self.nav_actors.summary()}")
            except Exception as e:
                self.errors.append(f"nav_actors init {type(e).__name__}: {e}")
                self.nav_actors = None
        if os.environ.get("BMK_FIND_PRIMS"):
            try:
                self._find_prims(os.environ["BMK_FIND_PRIMS"])
            except Exception as e:
                self.errors.append(f"find_prims {type(e).__name__}: {e}")
        self.init = None
        # 难度参数：没在 BMK_BINDINGS 里给的取第一档
        start = os.environ.get("BMK_ROBOT_START")
        if start:
            try:
                x, y, yd = (float(v) for v in start.split(","))
                pos, _q = env.api_core.get_obj_world_pose("robot")
                h = math.radians(yd) / 2      # 绕世界 z 轴的朝向，四元数 (w, x, y, z)
                env.api_core.reset_robot_base([x, y, float(pos[2])], [math.cos(h), 0.0, 0.0, math.sin(h)])
                _log(f"诊断：底座放到 ({x:.3f}, {y:.3f}, {yd:.1f}°)，原位 ({float(pos[0]):.3f}, {float(pos[1]):.3f})")
            except Exception as e:
                self.errors.append(f"robot_start {type(e).__name__}: {e}")
                _log(self.errors[-1])
        if os.environ.get("BMK_OBJ_SHIFT"):
            try:
                _log(f"诊断：物体平移 {self._shift_objects(env, os.environ['BMK_OBJ_SHIFT'])}")
            except Exception as e:
                self.errors.append(f"obj_shift {type(e).__name__}: {e}")
                _log(self.errors[-1])
        self.robust = None
        if os.environ.get("BMK_ROBUST"):     # 扰动集 / 难例集（tools/kosmo/robust_followup.py 规划）：物体位姿、灯光、干扰物
            try:
                from .geniesim_robust import Robust
                self.robust = Robust(json.loads(os.environ["BMK_ROBUST"]), env, self.reader)
                self.robust.apply()
                _log(f"扰动 / 难例：{self.robust.report}")
            except Exception as e:
                self.errors.append(f"robust {type(e).__name__}: {e}")
                _log(self.errors[-1])
        diff = {k: v[0] for k, v in ((self.spec or {}).get("difficulty") or {}).items()}
        bind = {**self.bindings, "difficulty": {**diff, **self.bindings.get("difficulty", {})}}
        from .geniesim_snapshot import (Restorer, Snapshotter, load_snapshot, reset_cache, restore_lock_s, restore_spec,
                                        snapshot_every)
        reset_cache()
        self.restorer = None
        if restore_spec():      # 诊断：从某个回合的存档恢复，代替规格卡 init
            try:
                self.restorer = Restorer(env, self.reader, load_snapshot(restore_spec()), lock_s=restore_lock_s())
                self.restorer.apply()
                _log(f"从存档恢复：{self.restorer.report}")
            except Exception as e:
                self.errors.append(f"restore {type(e).__name__}: {e}")
                _log(self.errors[-1])
        self.snapshotter = Snapshotter(env, self.reader, self.out_dir, snapshot_every())
        if self.spec and os.environ.get("BMK_INIT") == "1" and self.restorer is None:
            from ..init import plan_init
            from .geniesim_init import GenieSimInit
            steps = plan_init(self.spec, bind, self.contract, seed=int(os.environ.get("BMK_SEED", "0")))
            self.init = GenieSimInit(env, self.reader, steps, bind, self.contract,
                                     settle_s=float(os.environ.get("BMK_INIT_SETTLE", "0.7")))
            self.init.apply()
            _log(f"初始化：{[(a['op'], a['status'], a.get('reason')) for a in self.init.applied]}")
        if self.spec:
            self.judge = make_judge(self.spec, bind, self.contract)
            if os.environ.get("BMK_TIMING") == "precondition" and "steps" not in self.spec:
                from ..gated import GatedAtomJudge   # 原子卡按“前置条件满足后”开始计时（如 HRI.GIVE 要先拿着商品）
                self.judge = GatedAtomJudge(self.spec, bind, self.contract, start="precondition")
        self.reach = None
        if self.spec and os.environ.get("BMK_REACH", "1") != "0":
            try:   # 机械臂能否够到规格卡绑定的目标（Hard IK 沿路径），写进每帧 reachable；见 geniesim_reach.py
                from .geniesim_reach import ReachChecker
                self.reach = ReachChecker(env, self.contract, bind)
                _log(f"可达性信号：目标 {self.reach.targets}")
            except Exception as e:
                self.errors.append(f"reach init {type(e).__name__}: {e}")
        self.answers = self.truth = None
        self.probes, self._probe_forces = None, []
        from ..derived import DerivedRelations
        self.derived = DerivedRelations(self.contract) if os.environ.get("BMK_DERIVED", "1") != "0" else None
        from ..stain import StainTracker
        self.stain_visual, self.stain_counts = None, {}
        try:   # 工具 / 台面从判定卡里覆盖率谓词推出来（不认绑定名）；推不出来要报出来，不能让覆盖率静默恒为假
            if self.spec:
                self.stain, warns = StainTracker.from_spec(self.spec, bind, self.contract)
            else:
                self.stain, warns = StainTracker.maybe(self.contract, bind), []
            for w in warns:
                self.errors.append(f"stain warn: {w}")
                _log(f"!! 污渍：{w}")
        except Exception as e:
            self.stain = None
            self.errors.append(f"stain init {type(e).__name__}: {e}")
            _log(f"!! 污渍场没建立，覆盖率谓词会恒为假：{e}")
        if self.stain:
            _log(f"污渍：{self.stain.surface}.spill，工具 {self.stain.tool}，形状 {self.stain.shape}，{self.stain.kind}")
        if self.spec:
            try:
                from ..probes import ProbeRunner
                self.probes = ProbeRunner.from_spec(self.spec, bind, self.contract)
                if self.probes:
                    _log(f"施力测试：{[(p.name, p.obj, p.force_n, p.dir, p.duration_s) for p in self.probes.probes]}")
            except Exception as e:
                self.errors.append(f"probes init {type(e).__name__}: {e}")
        self.perturb = None
        try:
            from .geniesim_perturb import PerturbAdapter
            self.perturb = PerturbAdapter.from_env(self.reader, bind, self.contract)
            if self.perturb:
                _log(f"扰动测试：{[(e.name, e.kind, e.obj) for e in self.perturb.runner.events]}")
        except Exception as e:
            self.errors.append(f"perturb init {type(e).__name__}: {e}")
        if self.spec:
            try:   # 被测模型的结构化作答 + 真值，见 bmk/answers.py、bmk/truth.py
                self._setup_answers(bind)
            except Exception as e:
                self.errors.append(f"answers init {type(e).__name__}: {e}")
        if self.record:
            self._fh = open(self.out_dir / "states.jsonl", "w", encoding="utf-8")
            fl = getattr(getattr(self.reader, "signals", None), "fluid", None)
            if fl is not None:      # 液体 BMK：粒子位置也录下来（回放视频用，bmk/fluid.py FluidRecorder）
                fl.record_to(self.out_dir)
        (self.out_dir / "meta.json").write_text(json.dumps({
            "task": task, "spec": self.spec_path, "bindings": self.bindings,
            "objects": self.reader.objects, "gripper_joints": self.reader.gripper_joints,
        }, ensure_ascii=False, indent=2), encoding="utf-8")
        self.diag["env_step_start"] = getattr(env, "current_step", None)
        self.diag["wall_start"] = time.time()
        from .sleep_guard import PhysxIO, SleepGuard
        self.sleep_guard = SleepGuard(PhysxIO(sorted(set(self.reader.objects.values())))) if self.reader else None
        env.api_core.register_physics_tick_callback(self._name, self._on_tick)
        _log(f"钩子已启动，输出 {self.out_dir}")

    def _setup_answers(self, bind: dict) -> None:
        from ..answers import AnswerChannel, answer_schema
        from ..truth import TruthProvider
        schema = answer_schema(self.spec)
        tf = os.environ.get("BMK_TARGET_FILE")
        path = os.environ.get("BMK_ANSWER_FILE") or (str(Path(tf).with_name("answers.jsonl")) if tf
                                                      else str(self.out_dir / "answers.jsonl"))
        self.truth = TruthProvider.from_env(self.contract, bind, self.spec)
        if not schema["keys"]:
            return
        self.answers = AnswerChannel(path, allowed=set(schema["keys"]),
                                     until_true={k for k, d in schema["keys"].items() if d.get("until_true")})
        Path(path).with_name("answer_schema.json").write_text(
            json.dumps({**schema, "answer_file": path}, ensure_ascii=False, indent=2), encoding="utf-8")
        _log(f"作答通道：{path}，键 {sorted(schema['keys'])}；真值键 {self.truth.keys}")

    def _body_path(self, oid: str) -> Optional[str]:
        """物体的刚体 prim（物体根下第一个带 RigidBodyAPI 的 prim）。"""
        if oid not in self._bodies:
            from isaacsim.core.utils.stage import get_current_stage
            from pxr import Usd, UsdPhysics
            root = self.reader.objects.get(oid) if self.reader else None
            path = None
            rp = get_current_stage().GetPrimAtPath(root) if root else None
            if rp and rp.IsValid():
                for prim in Usd.PrimRange(rp):
                    if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                        path = str(prim.GetPath())
                        break
            self._bodies[oid] = path
        return self._bodies[oid]

    def _apply_probe_forces(self) -> None:
        """PhysX 外力每步清零，所以每个物理步都要加一次。力作用在物体当前包围盒中心（世界系）。"""
        import carb
        import omni.physx
        from isaacsim.core.utils.stage import get_current_stage
        from pxr import PhysicsSchemaTools, UsdUtils
        stage = get_current_stage()
        sid = UsdUtils.StageCache.Get().GetId(stage).ToLongInt()
        if sid < 0:
            sid = UsdUtils.StageCache.Get().Insert(stage).ToLongInt()
        sim = omni.physx.get_physx_simulation_interface()
        for oid, f in self._probe_forces:
            path = self._body_path(oid)
            if path is None:
                raise RuntimeError(f"{oid} 找不到刚体 prim")
            pos = self._last_pos.get(oid, (0.0, 0.0, 0.0))
            sim.apply_force_at_pos(sid, PhysicsSchemaTools.sdfPathToInt(path), carb.Float3(*f), carb.Float3(*pos), "Force")

    def _shift_objects(self, env, spec: str) -> dict:
        """BMK_OBJ_SHIFT：物体 id 下所有非运动学刚体一起平移（车轮等子刚体不散架），朝向不变，速度清零。"""
        import numpy as np
        from isaacsim.core.utils.stage import get_current_stage
        from pxr import Usd, UsdPhysics
        stage = get_current_stage()
        jobs, out = [], {}
        for item in spec.split(";"):
            if not item.strip():
                continue
            oid, d = item.split(":")
            dx, dy = (float(v) for v in d.split(","))
            root = self.reader.objects.get(oid.strip()) if self.reader else None
            rp = stage.GetPrimAtPath(root) if root else None
            if not rp or not rp.IsValid():
                raise RuntimeError(f"找不到物体 {oid} 的 prim（{root}）")
            paths = [str(p.GetPath()) for p in Usd.PrimRange(rp) if p.HasAPI(UsdPhysics.RigidBodyAPI)
                     and not UsdPhysics.RigidBodyAPI(p).GetKinematicEnabledAttr().Get()]
            if not paths:
                raise RuntimeError(f"{oid} 下没有动态刚体")
            jobs += [(q, dx, dy) for q in paths]
            out[oid] = {"dx": dx, "dy": dy, "bodies": len(paths)}

        def _do():
            from isaacsim.core.prims import SingleRigidPrim
            for path, dx, dy in jobs:
                rb = SingleRigidPrim(path)
                pos, q = rb.get_world_pose()
                rb.set_world_pose(np.array([float(pos[0]) + dx, float(pos[1]) + dy, float(pos[2])]), q)
                rb.set_linear_velocity(np.zeros(3))
                rb.set_angular_velocity(np.zeros(3))
        env.api_core.run_on_physics_loop(_do)
        return out

    def _find_prims(self, pattern: str) -> None:
        """标契约用：在运行中的场景里找名字匹配正则的 prim，连同世界包围盒写到 found_prims.json。
        只列“名字匹配、且父节点不匹配”的那一层（避免把一个物体的所有子网格都列出来），最多 300 个。"""
        from isaacsim.core.utils.bounds import compute_aabb, create_bbox_cache
        from isaacsim.core.utils.stage import get_current_stage
        # "under:<prim 路径>"：列出这个 prim 下的所有后代（看一件家具由哪些部件组成，比如货架各层板）
        under = pattern[len("under:"):] if pattern.startswith("under:") else None
        cache = create_bbox_cache()
        out = []
        if pattern.startswith("at:"):
            # "at:x,y,z"：列出世界包围盒包含这个点的所有 prim（按体积从小到大），找某处的支撑面属于哪件家具、哪个部件
            pt = [float(v) for v in pattern[3:].split(",")]
            for prim in get_current_stage().Traverse():
                try:
                    bb = compute_aabb(cache, prim_path=str(prim.GetPath()))
                except Exception:
                    continue
                lo, hi = [float(v) for v in bb[:3]], [float(v) for v in bb[3:]]
                if all(l - 0.005 <= v <= h + 0.005 for v, l, h in zip(pt, lo, hi)):
                    vol = max(1e-9, (hi[0] - lo[0]) * (hi[1] - lo[1]) * (hi[2] - lo[2]))
                    out.append({"path": str(prim.GetPath()), "lo": [round(v, 3) for v in lo], "hi": [round(v, 3) for v in hi], "vol": vol})
            out = sorted(out, key=lambda r: r["vol"])[:300]
            (self.out_dir / "found_prims.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
            _log(f"BMK_FIND_PRIMS：点 {pt} 处找到 {len(out)} 个")
            return
        rx = re.compile(pattern, re.I) if under is None else None
        for prim in get_current_stage().Traverse():
            path = str(prim.GetPath())
            if under is not None:
                if not path.startswith(under + "/"):
                    continue
            elif not rx.search(prim.GetName()) or rx.search(prim.GetParent().GetName() or ""):
                continue
            try:
                bb = compute_aabb(cache, prim_path=path)
                out.append({"path": path, "lo": [round(float(v), 3) for v in bb[:3]],
                            "hi": [round(float(v), 3) for v in bb[3:]]})
            except Exception:
                out.append({"path": path})
            if len(out) >= 300:
                break
        (self.out_dir / "found_prims.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
        _log(f"BMK_FIND_PRIMS：找到 {len(out)} 个，写入 found_prims.json")

    def _drive_selftest(self, t):
        import numpy as np
        if self.selftest[0] == "joint":
            _, oid, idx, d0, d1, t0, t1 = self.selftest
            root = self.reader.objects.get(oid)
            arts = getattr(self.reader.api, "articulat_objects", {}) or {}
            art = arts.get(root) or arts.get((root or "") + "/entity") or next((v for k, v in arts.items() if root and k.startswith(root + "/")), None)   # 铰接根在物体根下面（kosmo 资产：<物体>/Model/Links/cabinet）
            if art is None:
                return
            u = min(1.0, max(0.0, (t - t0) / (t1 - t0)))
            art.set_joint_positions(np.array([math.radians(d0 + (d1 - d0) * u)]), joint_indices=np.array([idx]))
            return
        _, oid, target, t0, t1, qt = self.selftest
        if t < t0 or t > t1 + 0.05:
            return
        from isaacsim.core.prims import SingleRigidPrim
        from isaacsim.core.utils.stage import get_current_stage
        root = self.reader.objects.get(oid)
        if root is None:
            return
        if self._move_start is None:
            # 铰接物体（kosmo 保温壶：根 <物体>/Model/Links/vessel）整体搬要走铰接根；普通刚体走 entity 或第一个刚体
            arts = getattr(self.reader.api, "articulat_objects", {}) or {}
            art = next((v for k, v in arts.items() if k == root or k.startswith(root + "/")), None)
            if art is not None:
                self._rigid = art
            else:
                stage = get_current_stage()
                path = root + "/entity" if stage.GetPrimAtPath(root + "/entity").IsValid() else (self._body_path(oid) or root)
                self._rigid = SingleRigidPrim(path)
            pos, quat = self._rigid.get_world_pose()
            self._move_start = (tuple(float(v) for v in pos), quat)
        p0, quat = self._move_start
        # 路径：先竖直提到 zc（高出起点和终点 8 cm），再水平移过去，最后下放；避免斜着穿过周围物体
        u = min(1.0, (t - t0) / (t1 - t0))
        zc = max(p0[2], target[2]) + float(os.environ.get("BMK_SELFTEST_CLEAR", "0.08"))   # 提起高度余量（要越过高的物体时调大）
        way = [p0, (p0[0], p0[1], zc), (target[0], target[1], zc), tuple(target)]
        k = min(2, int(u * 3))
        v = u * 3 - k
        p = [a + (b - a) * v for a, b in zip(way[k], way[k + 1])]
        if qt is not None and k >= 1:
            quat = np.array(qt, dtype=float)   # 提起来之后再转成目标姿态（wxyz），免得在原地甩动碰到旁边的东西
        self._rigid.set_world_pose(np.array(p), quat)
        self._rigid.set_linear_velocity(np.zeros(3))
        self._rigid.set_angular_velocity(np.zeros(3))

    def _on_tick(self, physics_dt, sim_time_s):
        d = self.diag
        d["ticks"] += 1
        try:
            if self.reader:
                self.reader.contacts.poll()     # 每个物理步都拉，见 ContactCollector 说明
        except Exception as e:
            if len(self.errors) < 20:
                self.errors.append(f"contacts {type(e).__name__}: {e}")
        d["physics_dt"] = physics_dt
        if getattr(self, "sleep_guard", None) is not None:     # 物体还在动就被 PhysX 判休眠（停在半空）：唤醒
            try:
                self.sleep_guard.step(physics_dt, sim_time_s - (self._t0 if self._t0 is not None else sim_time_s))
            except Exception as e:
                self.errors.append(f"sleep_guard {type(e).__name__}: {e}")
                self.sleep_guard = None
        if self.control_hz is None and physics_dt:
            # Genie Sim 每个控制步推进 2 个物理步（2026-11-23 实测：物理 120 Hz → 控制 60 Hz，60 Hz → 30 Hz）
            self.control_hz = float(os.environ.get("BMK_CONTROL_HZ") or 1.0 / (2.0 * physics_dt))
            self.contract.control_hz = self.control_hz
            if self.judge is not None and hasattr(self.judge, "control_hz"):
                self.judge.control_hz = self.control_hz
        d["sim_time_last"] = sim_time_s
        if d["sim_time_first"] is None:
            d["sim_time_first"] = sim_time_s
        if self._t0 is None:
            self._t0 = sim_time_s
        t = sim_time_s - self._t0
        self._t_now = t
        if self.selftest:
            try:
                self._drive_selftest(t)
            except Exception as e:
                if len(self.errors) < 20:
                    self.errors.append(f"selftest t={t:.2f} {type(e).__name__}: {e}")
        if self.init:
            try:
                self.init.tick(t)
            except Exception as e:
                if len(self.errors) < 20:
                    self.errors.append(f"init.tick t={t:.2f} {type(e).__name__}: {e}")
        if self.restorer:
            try:
                self.restorer.tick(t)       # 冻结期内每步写回存档值；放开后核对一次（见 geniesim_snapshot.Restorer）
            except Exception as e:
                if len(self.errors) < 20:
                    self.errors.append(f"restore.tick t={t:.2f} {type(e).__name__}: {e}")
                self.restorer.lock_s = -1.0
                self.restorer.report.setdefault("settled", {"error": f"{type(e).__name__}: {e}"[:200]})
        if self.human is not None:
            try:
                self.human.tick()
            except Exception as e:
                if len(self.errors) < 20:
                    self.errors.append(f"human tick t={t:.2f} {type(e).__name__}: {e}")
        if self.nav_actors is not None:
            try:
                self.nav_actors.tick(t)
            except Exception as e:
                if len(self.errors) < 20:
                    self.errors.append(f"nav_actors tick t={t:.2f} {type(e).__name__}: {e}")
        if self.perturb is not None:
            try:
                self.perturb.tick()
            except Exception as e:
                if len(self.errors) < 20:
                    self.errors.append(f"perturb tick t={t:.2f} {type(e).__name__}: {e}")
        if self._probe_forces:
            try:
                self._apply_probe_forces()
            except Exception as e:
                if len(self.errors) < 20:
                    self.errors.append(f"probe force t={t:.2f} {type(e).__name__}: {e}")
                self._probe_forces = []
        if t + 1e-9 < self._next:
            return
        self._next += self._dt
        try:
            s = self.reader.read(t, physics_dt)
            s.step = self._ctrl_step
            if self.reach is not None:
                s.reachable |= self.reach.compute(s)
            if self.derived is not None:
                try:
                    self.derived.update(s)
                except Exception as e:
                    if len(self.errors) < 20:
                        self.errors.append(f"derived t={t:.2f} {type(e).__name__}: {e}")
            if self.stain is not None:
                try:
                    self.stain.update(s)
                    if self.stain.field is not None and os.environ.get("BMK_STAIN_VISUAL", "1") != "0":
                        if self.stain_visual is None:
                            from .geniesim_stain_visual import StainVisual
                            self.stain_visual = StainVisual(self.stain)
                            self.stain_visual.setup()
                            _log(f"污渍贴片：{self.stain_visual.root}，z={self.stain_visual.z:.3f}")
                        self.stain_counts = self.stain_visual.update()
                except Exception as e:
                    if len(self.errors) < 20:
                        self.errors.append(f"stain t={t:.2f} {type(e).__name__}: {e}")
            if self.answers is not None:
                s.answers = dict(self.answers.poll(t, self._ctrl_step))
            if self.truth is not None:
                self.truth.fill(s)
            forces = []
            if self.probes is not None:
                forces += self.probes.step(s)
            if self.perturb is not None:
                self.perturb.step(s)
            if self.human is not None:
                forces += self.human.step(s, physics_dt).get("force") or []
            if self.nav_actors is not None:
                self.nav_actors.step(s)
            if forces or self._probe_forces:
                self._last_pos = {k: o.aabb.center() for k, o in s.objects.items()}
            self._probe_forces = forces
            self.n += 1
            if self.snapshotter is not None:
                try:
                    self.snapshotter.maybe_save(t, self._ctrl_step, s)
                except Exception as e:
                    if len(self.errors) < 20:
                        self.errors.append(f"snapshot t={t:.2f} {type(e).__name__}: {e}")
                    self.snapshotter = None
            if self.init and self.init.report is None and t >= self.init.settle_s:
                rep = self.init.check(s)
                _log(f"前置状态核对：{rep['status']} {[(r['op'], r['ok']) for r in rep['steps']]}")
            tf = os.environ.get("BMK_TARGET_FILE")
            if tf and (self.n % 5 == 1):
                try:
                    self.reader.write_targets(tf, t, s.objects, s.grippers)
                except Exception as e:
                    if len(self.errors) < 20:
                        self.errors.append(f"targets t={t:.2f} {type(e).__name__}: {e}")
            if self._fh:
                self._fh.write(json.dumps(state_to_dict(s), ensure_ascii=False) + "\n")
            if self.judge and not self.judge.done:
                self.judge.step(s)
        except Exception as e:  # 不能让判定的问题拖垮仿真
            if len(self.errors) < 20:
                self.errors.append(f"t={t:.2f} {type(e).__name__}: {e}")
                _log(self.errors[-1])

    def step_callback(self, env, action):
        # Genie Sim 每执行一个控制步（一个策略动作）调用一次：判超时按控制步数算，模型推理慢不吃时限
        self._ctrl_step += 1

    def end_callback(self, env, _, reason: Optional[str] = None):
        """Genie Sim 正常结束回合时调用；回合因异常终止时由 geniesim_launch 的兜底调用（reason 记原因）。"""
        if getattr(self, "ended", True):
            return
        self.ended = True
        if reason:
            self.errors.append(f"回合异常终止：{reason}")
        env.api_core.unregister_physics_tick_callback(self._name)
        if self.reader:
            self.reader.contacts.stop()
        if self._fh:
            self._fh.close()
        self.diag["env_step_end"] = getattr(env, "current_step", None)
        self.diag["control_steps"] = self._ctrl_step
        self.diag["control_hz"] = self.control_hz
        span = (self.diag["sim_time_last"] or 0) - (self.diag["sim_time_first"] or 0)
        self.diag["control_hz_measured"] = round(self._ctrl_step / span, 2) if span > 0 else None   # 暂停物理时应≈ control_hz
        try:
            meta = json.loads((self.out_dir / "meta.json").read_text(encoding="utf-8"))
            meta["control_hz"] = self.control_hz
            (self.out_dir / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
        except Exception as e:
            self.errors.append(f"meta control_hz {type(e).__name__}: {e}")
        self.diag["wall_end"] = time.time()
        # 平台自己的判定：Genie Sim 检查树根节点 FINISHED = 判任务完成（它会当场结束回合），CANCELED = 判失败
        platform = None
        if getattr(env, "task", None) is None:          # 没有平台检查树（G1 运行器 isaac_g1.G1Env）
            platform = {"available": False}
        else:
            try:
                root = env.task.task_progress[0]["acion_obj"]
                platform = {"finished": bool(root.is_finished()), "canceled": bool(root.is_canceled())}
            except Exception as e:
                platform = {"error": f"{type(e).__name__}: {e}"}
        if platform.get("finished") and self.judge is not None and hasattr(self.judge, "platform_finished"):
            try:
                self.judge.platform_finished()
            except Exception as e:
                self.errors.append(f"platform_finished {type(e).__name__}: {e}")
        init = None
        if self.init:
            init = self.init.report or {"status": "unchecked", "applied": self.init.applied}
        out = {"frames": self.n, "errors": self.errors, "diag": self.diag, "init": init, "platform": platform,
               "valid": init is None or init["status"] != "invalid",
               "result": self.judge.result() if self.judge else None,
               "reach_errors": self.reach.errors if self.reach else [],
               "answers": self.answers.summary() if self.answers else None,
               "truth_missing": sorted(self.truth.missing) if self.truth else [],
               "probes": self.probes.summary() if self.probes else None,
               "human": self.human.summary() if self.human else None,
               "nav_actors": self.nav_actors.summary() if self.nav_actors else None,
               "signals": self.reader.signals.summary() if self.reader else None,
               "restore": self.restorer.report if self.restorer else None,
               "perturb": self.perturb.report if self.perturb else None,
               "robust": (self.robust.finish() or self.robust.summary()) if self.robust else None,
               "snapshots": self.snapshotter.n if self.snapshotter else 0,
               "stain_visual": self.stain_counts,
               "sleep_wakes": self.sleep_guard.events if getattr(self, "sleep_guard", None) else None}
        (self.out_dir / "result.json").write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")
        if self.frame_log:
            (self.out_dir / "frames.json").write_text(json.dumps(self.frame_log), encoding="utf-8")
        _log(f"回合结束：{self.n} 帧，判定 {out['result'] and out['result']['end_reason']}，写入 {self.out_dir}")

    def gather_results(self):
        return {}
