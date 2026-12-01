"""在 Genie Sim 里执行前置状态初始化（规格卡 init）。解析、几何、核对都在 bmk/init.py，这里只读写引擎。

时序：
- start_callback 里（模型第一次推理之前）同步执行：站位、关节、摆放、抓持（物体挪到夹爪中心并命令合爪）。
- 之后 hold_lock_s 内，每个物理步把“初始化时放进手里”的物体摆回它相对夹爪中心连杆的初始位姿（位置和姿态都跟着手），
  并按连杆前后两步的位姿差给物体设线速度、角速度，等夹爪合拢，避免合拢前掉下去；放开时物体正跟着手运动。
  原来只保持世界系的位置偏移、姿态不变、速度清零：策略认出手里有东西后马上转手腕搬运，指面绕着积木转、错了位，
  锁一放积木就从指间甩出去（2026-12-01 CS-PLN-4 ref / wrong 重跑：0.15 s 起手腕转，核对判无效）。
- 从初始化到前置状态核对完（release_grip），每个物理步都把这只手的夹爪目标写成合上，盖掉策略的夹爪指令：
  被测策略开头几步常发张开（还没认出手里有东西），原来 hold_lock_s 一过东西就掉了，settle_s 核对判“没拿着”，
  回合无效（2026-12-01 CS-PLN-4 三个 case 全无效）。核对完立即交还：之后策略发张开就是它自己松手。
  兜底：settle_s + GRIP_RELEASE_MAX_S 还没核对（读状态出错等）也交还。
- settle_s 时读一帧状态，用 bmk.init.check_init 核对，写进判定记录的 init 字段。

所用引擎接口：reset_robot_base（底盘）、SingleArticulation.set_joint_positions（门 / 抽屉）、
SingleRigidPrim.set_world_pose（物体）、机器人关节目标（夹爪）。
"""
from __future__ import annotations

import math
import traceback
from typing import Any, Dict, List, Optional

from ..init import InitStep, check_init, hold_placement, stance_pose
from ..state import AABB, WorldState, quat_about_z

GRIP_RELEASE_MAX_S = 2.0


def _qconj(q):
    return (q[0], -q[1], -q[2], -q[3])


def _qrot(q, v):
    """用四元数 q（wxyz）旋转向量 v。"""
    w, x, y, z = _qmul(_qmul(q, (0.0, *v)), _qconj(q))
    return (x, y, z)


def relative_pose(link_p, link_q, obj_p, obj_q):
    """物体在连杆系下的位姿。"""
    d = tuple(o - l for o, l in zip(obj_p, link_p))
    return _qrot(_qconj(link_q), d), _qmul(_qconj(link_q), obj_q)


def follow_pose(link_p, link_q, rel_p, rel_q, prev=None, dt: float = 0.0):
    """连杆当前位姿 + 物体相对位姿 → 物体世界位姿和速度。prev=(上一步连杆位置, 姿态)，按差分估连杆速度；
    返回 (位置, 姿态, 线速度, 角速度)，物体线速度 = 连杆线速度 + ω × (物体 - 连杆)。"""
    p = tuple(l + r for l, r in zip(link_p, _qrot(link_q, rel_p)))
    q = _qmul(link_q, rel_q)
    v = w = (0.0, 0.0, 0.0)
    if prev is not None and dt > 0:
        v = tuple((a - b) / dt for a, b in zip(link_p, prev[0]))
        dq = _qmul(link_q, _qconj(prev[1]))
        if dq[0] < 0:
            dq = tuple(-c for c in dq)
        s = math.sqrt(dq[1] ** 2 + dq[2] ** 2 + dq[3] ** 2)
        ang = 2 * math.atan2(s, dq[0])
        w = tuple(c / s * ang / dt for c in dq[1:]) if s > 1e-12 else (0.0, 0.0, 0.0)
        r = tuple(a - b for a, b in zip(p, link_p))
        v = (v[0] + w[1] * r[2] - w[2] * r[1], v[1] + w[2] * r[0] - w[0] * r[2], v[2] + w[0] * r[1] - w[1] * r[0])
    return p, q, v, w


def _qmul(a, b):
    """四元数乘法，wxyz。"""
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def _rigid(root: str):
    from isaacsim.core.prims import SingleRigidPrim
    from isaacsim.core.utils.stage import get_current_stage
    path = root + "/entity" if get_current_stage().GetPrimAtPath(root + "/entity").IsValid() else root
    return SingleRigidPrim(path)


def _teleport(root: str, pos, quat=None) -> None:
    import numpy as np
    rp = _rigid(root)
    _, q0 = rp.get_world_pose()
    rp.set_world_pose(np.array(pos, dtype=float), q0 if quat is None else np.array(quat, dtype=float))
    rp.set_linear_velocity(np.zeros(3))
    rp.set_angular_velocity(np.zeros(3))


class GenieSimInit:
    def __init__(self, env, reader, steps: List[InitStep], bindings: Dict[str, Any], contract,
                 settle_s: float = 1.0, hold_lock_s: float = 0.6, grip_closed: float = 0.0):
        self.env, self.reader, self.steps = env, reader, steps
        self.bindings, self.contract = bindings, contract
        self.settle_s, self.hold_lock_s, self.grip_closed = settle_s, hold_lock_s, grip_closed
        self.applied: List[Dict[str, Any]] = []
        self.locks: List[list] = []           # [物体 root, 连杆路径, 相对位姿 (p, q), 手, 上一步连杆位姿, 上一步 t]
        self.grip_hands: Dict[str, str] = {}  # 初始化放进手里的：手 → 物体 id；核对完之前钩子替策略合爪
        self.grip_released_t: Optional[float] = None
        self.report: Optional[Dict[str, Any]] = None

    # ---------- start_callback 里调用 ----------
    def apply(self) -> None:
        api = self.env.api_core
        box = {}
        api.run_on_physics_loop(lambda: box.setdefault("s", self.reader.read(0.0, 1 / 120)))
        s: WorldState = box["s"]
        for st in self.steps:
            rec = {"op": st.op, "status": "skipped"}
            if st.blocker:
                rec["reason"] = st.blocker
                self.applied.append(rec)
                continue
            try:
                fn = getattr(self, f"_do_{st.op}")
                if st.op == "robot_pose":
                    rec.update(fn(st, s) or {})          # 底盘复位不能放进物理线程
                else:
                    out = {}
                    api.run_on_physics_loop(lambda: out.update(fn(st, s) or {}))
                    rec.update(out)
                rec["status"] = "applied"
            except Exception as e:
                rec.update(status="error", reason=f"{type(e).__name__}: {e}", trace=traceback.format_exc()[-600:])
            self.applied.append(rec)
            # 后面的步骤（如抓持）要用到挪动之后的位置
            api.run_on_physics_loop(lambda: box.__setitem__("s", self.reader.read(0.0, 1 / 120)))
            s = box["s"]

    def _region(self, s: WorldState, key: str) -> AABB:
        oid, _, part = key.partition(".")
        if not part:
            return s.objects[oid].aabb
        if key in s.parts:
            return s.parts[key]
        b = self.contract.derive_part(oid, part, s.objects[oid].aabb)
        if b is None:
            raise KeyError(f"部位 {key} 没有标注也没有 derive 规则")
        return b

    def _do_robot_pose(self, st: InitStep, s: WorldState):
        a = st.args
        bx, by, _ = s.robot.base
        x, y, yaw = stance_pose(self._region(s, a["near"]), (bx, by), a["dist_m"], a.get("offset_m", 0.0))
        pos, _ = self.env.api_core.get_obj_world_pose("robot")
        new = [x, y, float(pos[2])]
        self.env.api_core.reset_robot_base(new, list(quat_about_z(yaw)))
        return {"base": [round(x, 3), round(y, 3), round(yaw, 1)]}

    def _do_joint_state(self, st: InitStep, s: WorldState):
        import numpy as np
        a = st.args
        root = self.reader.objects[a["obj"]]
        arts = getattr(self.reader.api, "articulat_objects", {}) or {}
        art = arts.get(root) or arts.get(root + "/entity") or next((v for k, v in arts.items() if root and k.startswith(root + "/")), None)   # 铰接根在物体根下面（kosmo 资产：<物体>/Model/Links/cabinet）
        if art is None:
            raise KeyError(f"{a['obj']} 不是铰接物体")
        v = a["target_value"] if a["unit"] == "m" else math.radians(a["target_value"])
        idx = np.array([a["joint_index"]])
        art.set_joint_positions(np.array([v]), joint_indices=idx)
        art.set_joint_velocities(np.array([0.0]), joint_indices=idx)
        try:   # 有位置驱动的关节同时改目标，否则驱动会把它拉回去
            from isaacsim.core.utils.types import ArticulationAction
            art.apply_action(ArticulationAction(joint_positions=np.array([v]), joint_indices=idx))
        except Exception:
            pass
        return {"set": round(a["target_value"], 2)}

    def _do_place(self, st: InitStep, s: WorldState):
        a = st.args
        oid = a["obj"].split(".", 1)[0]
        o = s.objects[oid]
        if "in" in a:
            r = self._region(s, a["in"])
            tx, ty = (r.lo[0] + r.hi[0]) / 2, (r.lo[1] + r.hi[1]) / 2
            tz = r.lo[2] + 0.01
        else:
            r = self._region(s, a["surface"])
            tx, ty = (r.lo[0] + r.hi[0]) / 2, (r.lo[1] + r.hi[1]) / 2
            tz = r.hi[2] + 0.005
        c = o.aabb.center()
        new = (o.pos[0] + tx - c[0], o.pos[1] + ty - c[1], o.pos[2] + tz - o.aabb.lo[2])
        _teleport(self.reader.objects[oid], new)
        return {"pos": [round(v, 3) for v in new]}

    def _do_holding(self, st: InitStep, s: WorldState):
        from isaacsim.core.utils.xforms import get_world_pose
        a = st.args
        oid, hand = a["obj"], a["hand"]
        link = {"left": "gripper_l_center_link", "right": "gripper_r_center_link"}[hand]
        link_path = f"{self.reader.robot_root}/{link}"
        gc, gq = get_world_pose(link_path)
        o = s.objects[oid]
        new = hold_placement(o.pos, o.aabb, tuple(float(v) for v in gc))
        quat = _qmul(quat_about_z(float(a["yaw_offset_deg"])), o.quat) if a.get("yaw_offset_deg") else None
        q_before = tuple(float(x) for x in _rigid(self.reader.objects[oid]).get_world_pose()[1])   # 刚体姿态（不瞬移姿态时保持）
        _teleport(self.reader.objects[oid], new, quat)
        self._close_gripper(hand)
        self.grip_hands[hand] = oid
        self.reader.init_held = dict(self.grip_hands)     # 写进 targets.json（测试旁路），脚本策略据此开局就发合爪
        # 相对位姿按瞬移的目标算：瞬移要到下一个物理步才生效，这时读回来的还是桌上的旧位姿
        # （2026-12-01 第一版这么读，锁把积木一直按在桌上）
        f = lambda v: tuple(float(x) for x in v)
        q_new = f(quat) if quat is not None else q_before
        self.locks.append([self.reader.objects[oid], link_path, relative_pose(f(gc), f(gq), f(new), q_new), hand, None, None])
        return {"pos": [round(v, 3) for v in new]}

    def _close_gripper(self, hand: str) -> None:
        import numpy as np
        from isaacsim.core.utils.types import ArticulationAction
        art = self.reader.api._get_articulation()
        j = self.reader.gripper_joints[hand]
        idx = list(art.dof_names).index(j)
        art.apply_action(ArticulationAction(joint_positions=np.array([self.grip_closed]),
                                            joint_indices=np.array([idx])))

    # ---------- 每个物理步（钩子 _on_tick 调用） ----------
    def tick(self, t: float) -> None:
        if self.grip_hands and self.grip_released_t is None:
            if t > self.settle_s + GRIP_RELEASE_MAX_S:
                self.release_grip(t)
            else:
                for hand in self.grip_hands:
                    self._close_gripper(hand)
        if t > self.hold_lock_s or not self.locks:
            return
        import numpy as np
        from isaacsim.core.utils.xforms import get_world_pose
        for lk in self.locks:
            root, link_path, (rel_p, rel_q), hand, prev, t_prev = lk
            gp, gq = get_world_pose(link_path)
            gp, gq = tuple(float(x) for x in gp), tuple(float(x) for x in gq)
            p, q, v, w = follow_pose(gp, gq, rel_p, rel_q, prev, (t - t_prev) if t_prev is not None else 0.0)
            rp = _rigid(root)
            rp.set_world_pose(np.array(p), np.array(q))
            rp.set_linear_velocity(np.array(v))
            rp.set_angular_velocity(np.array(w))
            lk[4], lk[5] = (gp, gq), t

    def release_grip(self, t: float) -> None:
        """前置状态核对完：夹爪交还给策略。"""
        if self.grip_hands and self.grip_released_t is None:
            self.grip_released_t = round(t, 3)
            for rec in self.applied:
                if rec.get("op") == "holding":
                    rec["grip_released_t"] = self.grip_released_t

    def check(self, s: WorldState) -> Dict[str, Any]:
        self.report = {**check_init(self.steps, self.bindings, self.contract, s), "t": s.t, "applied": self.applied}
        self.release_grip(s.t)
        return self.report
