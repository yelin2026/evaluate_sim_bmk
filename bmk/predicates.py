"""谓词库：读 WorldState 计算是 / 否（或连续值）。

新增原子操作多数只是换一种组合；只有出现新的状态读取方式时才在这里加函数。
每个谓词签名为 fn(ctx, **args)，args 里的 "$xxx" 引用由 ctx 解析。
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Callable, Deque, Dict, List, Optional, Tuple

from .contract import AssetContract
from .state import AABB, WorldState, angle_deg, quat_rotate, tilt_change_deg, tilt_deg, wrap_deg, yaw_deg


class ExprError(ValueError):
    pass


# 场景落稳检测（EvalContext.push）
SETTLE_SPEED = 0.02     # m/s
SETTLE_ROT_DEG_S = 10.0 # °/s：斜靠的商品可能边慢慢翻转边几乎不挪位置（2026-11-23 货架上斜靠的葡萄汁 1 s 内翻倒、位移仅 ~1.3 cm/s）
SETTLE_FRAMES = 3       # 20 Hz 下 0.15 s
SETTLE_MAX_S = 1.5      # 最多等这么久；2026-11-23 stock_and_straighten_shelf 篮子里的瓶子约 1.0 s 落稳


@dataclass
class EvalContext:
    bindings: Dict[str, Any]             # {"obj": "bottle_id", "hand": "right", "difficulty": {...}}
    contract: AssetContract
    # 20 Hz 下 200 s。比这长的回合里，失败标签的 ever / always 靠判定器每帧 warm_scans 增量求值，不受截断影响
    history: Deque[WorldState] = field(default_factory=lambda: deque(maxlen=4000))
    initial: Optional[WorldState] = None
    events: List[dict] = field(default_factory=list)   # 监控产生的事件（判定器写入）
    hold_anchor_t: Optional[float] = None              # 当前保持段起点（判定器写入），stable 以此为基准
    _now: Optional[WorldState] = None                  # ever 回放历史时临时替换“当前帧”
    _scan_cache: Dict[Tuple[str, int], list] = field(default_factory=dict)  # ever / always / ever_for 增量缓存
    settled: bool = False                              # 场景是否已经落稳（见 push）
    _still: int = 0

    @property
    def now(self) -> WorldState:
        return self._now if self._now is not None else self.history[-1]

    def push(self, s: WorldState) -> None:
        """喂入一帧。回合刚开始时仿真里的物体还在落稳（堆在篮子里的商品会滑、会倒），
        这段时间 initial 跟着最新帧走，等场景静止后才固定下来作为“初始状态”。
        静止 = 除夹爪正接触的物体外，所有物体连续 SETTLE_FRAMES 帧速度 < SETTLE_SPEED 且转速 < SETTLE_ROT_DEG_S；
        最多等 SETTLE_MAX_S。"""
        if not self.settled:
            prev = self.history[-1] if self.history else None
            if prev is not None and s.t > prev.t:
                held = set().union(*(g.contacts for g in s.grippers.values())) if s.grippers else set()
                dt = s.t - prev.t
                moving = [(o, prev.objects[k]) for k, o in s.objects.items() if k in prev.objects and k not in held]
                v = max((max(abs(a - b) for a, b in zip(o.pos, p.pos)) / dt for o, p in moving), default=0.0)
                w = max((math.degrees(2 * math.acos(min(1.0, abs(sum(a * b for a, b in zip(o.quat, p.quat)))))) / dt
                         for o, p in moving), default=0.0)
                self._still = self._still + 1 if v < SETTLE_SPEED and w < SETTLE_ROT_DEG_S else 0
            self.initial = s
            if self._still >= SETTLE_FRAMES or s.t >= SETTLE_MAX_S:
                self.settled = True
        self.history.append(s)

    # ---- 引用解析 ----
    def resolve(self, v: Any) -> Any:
        if not (isinstance(v, str) and v.startswith("$")):
            return v
        head, _, part = v[1:].partition(".")
        if head not in self.bindings:
            raise ExprError(f"未绑定的参数 {v}")
        base = self.bindings[head]
        if isinstance(base, dict):           # $difficulty.items_inside
            return base[part] if part else base
        return f"{base}.{part}" if part else base

    def obj(self, ref: str) -> str:
        return self.resolve(ref).split(".", 1)[0]

    def region(self, ref: str) -> AABB:
        """物体或语义部位的包围盒：先用引擎标注的部位，再按契约 derive，最后退回物体本身。"""
        key = self.resolve(ref)
        oid, _, part = key.partition(".")
        s = self.now
        if not part:
            return s.objects[oid].aabb
        if key in s.parts:
            return s.parts[key]
        if oid not in s.objects:        # 按世界坐标标注的固定部位（world_box）不需要物体被跟踪
            box = self.contract.zone_box(key, s.objects)
            if box is not None:
                return box
            raise KeyError(oid)
        box = s.objects[oid].aabb
        if self.contract.part_attr(oid, part, "derive") == "door_swing" and self.initial is not None \
                and oid in self.initial.objects:
            # 门扫过区域按回合开始（门关着）时的包围盒推：门一打开，实时包围盒就把门板包进去、正面往外长
            # （kosmo 微波炉开到 85° 时前沿外移 0.34 m），区域跟着外移会罩住站在门外的机器人（2026-11-24 BMK7 报的误报）
            box = self.initial.objects[oid].aabb
        derived = self.contract.derive_part(oid, part, box)
        if derived is None:
            raise ExprError(f"部位 {key} 既没有引擎标注，也没有契约 derive 规则")
        return derived


# ---------------- 持有与接触 ----------------
def holding(ctx: EvalContext, obj: str, hand: str = "any") -> bool:
    """夹爪闭合且指面接触目标。obj 可以是物体，也可以是部位（如 $fridge.handle）。"""
    key, hand = ctx.resolve(obj), ctx.resolve(hand)
    gs = ctx.now.grippers
    hands = gs.values() if hand == "any" else [gs[hand]]
    return any(g.holds(key) for g in hands)


def not_holding(ctx: EvalContext, obj: str, hand: str = "any") -> bool:
    return not holding(ctx, obj, hand)


def released(ctx: EvalContext, obj: str) -> bool:
    """任何夹爪都不接触该物体及其任何部位（推着门不放也不算松手）。"""
    oid = ctx.obj(obj)
    return not any(c == oid or c.startswith(oid + ".") for g in ctx.now.grippers.values() for c in g.contacts)


def grip_lost(ctx: EvalContext, hand: str = "any") -> bool:
    """夹爪还闭着、指面却什么都没碰到：东西从手里滑走了（区别于主动张开松手）。"""
    hand = ctx.resolve(hand)
    gs = ctx.now.grippers
    hands = gs.values() if hand == "any" else [gs[hand]]
    return any(g.closed and not g.contacts for g in hands)


def touching(ctx: EvalContext, a: str, b: str) -> bool:
    return ctx.now.touching(ctx.obj(a), ctx.obj(b))


# ---------------- 空间关系 ----------------
def inside_ratio(ctx: EvalContext, a: str, b: str) -> float:
    box_a = ctx.region(a)
    vol = box_a.volume()
    return box_a.intersect(ctx.region(b)).volume() / vol if vol > 0 else 0.0


def inside(ctx: EvalContext, a: str, b: str, ratio: float = 0.9) -> bool:
    return inside_ratio(ctx, a, b) >= ratio


def outside(ctx: EvalContext, a: str, b: str) -> bool:
    """a 与 b（通常是某个空间的包围盒）完全没有重叠。"""
    return inside_ratio(ctx, a, b) <= 1e-9


def lift_cm(ctx: EvalContext, obj: str) -> float:
    """物体底面比回合开始时抬高了多少厘米（“离开支撑面”的高度）。"""
    oid = ctx.obj(obj)
    return (ctx.now.objects[oid].aabb.lo[2] - ctx.initial.objects[oid].aabb.lo[2]) * 100


def lifted(ctx: EvalContext, obj: str, min_cm: float = 5.0) -> bool:
    return lift_cm(ctx, obj) >= min_cm


def displaced(ctx: EvalContext, obj: str, min_cm: float = 3.0) -> bool:
    """水平方向离开初始位置超过 min_cm。"""
    oid = ctx.obj(obj)
    p, p0 = ctx.now.objects[oid].pos, ctx.initial.objects[oid].pos
    return max(abs(p[0] - p0[0]), abs(p[1] - p0[1])) * 100 >= min_cm


def stable(ctx: EvalContext, obj: str, max_disp_cm: float = 1.0, window_s: Optional[float] = None,
           max_rot_deg: Optional[float] = None) -> bool:
    """物体位移始终 < max_disp_cm。

    不给 window_s（推荐）：以当前保持段起点为基准，与 t_hold 合成一条要求——
    “谓词成立后连续 t_hold 秒内位移 < max_disp_cm”。
    给 window_s：以最近 window_s 秒为窗口，历史不足一个窗口时为假。
    """
    oid = ctx.obj(obj)
    t_now = ctx.now.t
    if window_s is None:
        t0 = ctx.hold_anchor_t if ctx.hold_anchor_t is not None else t_now
    else:
        if t_now - ctx.history[0].t < window_s - 1e-9:
            return False
        t0 = t_now - window_s
    ref = None
    for s in ctx.history:
        if s.t < t0 - 1e-9 or s.t > t_now + 1e-9:
            continue
        o = s.objects[oid]
        if ref is None:
            ref = o
        elif max(abs(a - b) for a, b in zip(o.pos, ref.pos)) * 100 >= max_disp_cm:
            return False
        elif max_rot_deg is not None and _rot_between(ref.quat, o.quat) >= max_rot_deg:
            return False
    return True


def _rot_between(q1, q2) -> float:
    """两个姿态之间的转角（度）。"""
    d = abs(sum(a * b for a, b in zip(q1, q2)))
    return math.degrees(2 * math.acos(min(1.0, d)))


def tilted(ctx: EvalContext, obj: str, min_deg: float = 30.0, absolute: bool = False) -> bool:
    """物体倾斜 ≥ min_deg。

    默认看相对回合开始时姿态的变化（“被碰歪了没有”），不受资产自身坐标系朝向的影响。
    absolute=true 看物体“上方向”与世界竖直方向的夹角（“是不是竖直的”，用于扶正、竖直摆放）；
    上方向取资产契约 parts.up.normal（物体系），缺省 +Z。"""
    oid = ctx.obj(obj)
    q = ctx.now.objects[oid].quat
    up_given = ctx.contract.part_attr(oid, "up", "normal")
    up_local = tuple(up_given or (0.0, 0.0, 1.0))
    if absolute:
        return angle_deg(quat_rotate(q, up_local), (0.0, 0.0, 1.0)) >= min_deg
    q0 = ctx.initial.objects[oid].quat
    if up_given is None:   # 不知道哪根轴朝上：用与坐标系无关的倾倒量，原地自转不算倾斜
        return tilt_change_deg(q0, q) >= min_deg
    return angle_deg(quat_rotate(q, up_local), quat_rotate(q0, up_local)) >= min_deg


# ---------------- 铰接 ----------------
def _open_deg(ctx: EvalContext, joint_key: str) -> float:
    oid, _, part = joint_key.partition(".")
    v = ctx.contract.part_attr(oid, part, "open_deg")
    if v is None:
        raise ExprError(f"{joint_key} 没给目标角度，资产契约里也没有 open_deg")
    return float(v)


def joint_deg(ctx: EvalContext, joint: str) -> float:
    key = ctx.resolve(joint)
    if key not in ctx.now.joints:
        raise ExprError(f"状态里没有关节 {key}")
    return ctx.now.joints[key]


def joint_ge(ctx: EvalContext, joint: str, deg: Optional[float] = None) -> bool:
    """关节角 ≥ deg；不给 deg 时用资产契约里该门的 open_deg（冰箱 60°、微波炉 75°、上翻盖 70°）。"""
    key = ctx.resolve(joint)
    return joint_deg(ctx, joint) >= (_open_deg(ctx, key) if deg is None else float(ctx.resolve(deg)))


def joint_le(ctx: EvalContext, joint: str, deg: float) -> bool:
    return joint_deg(ctx, joint) <= float(ctx.resolve(deg))


# ---------------- 事件 ----------------
def event(ctx: EvalContext, type: str) -> bool:
    """本回合是否出现过某类监控事件（damage、push、knock_over …）。"""
    return any(e["type"] == type for e in ctx.events)


# ---------------- 机器人本体与导航 ----------------
def _pose_of(ctx: EvalContext, target: str):
    """目标物体（导航点标记、商品、设备）的 (x, y, yaw°)；部位取包围盒中心，yaw 为 None。"""
    key = ctx.resolve(target)
    oid, _, part = key.partition(".")
    if part:
        c = ctx.region(target).center()
        return c[0], c[1], None
    o = ctx.now.objects[oid]
    return o.pos[0], o.pos[1], yaw_deg(o.quat)


def robot_at(ctx: EvalContext, target: str, pos_m: float = 0.15, yaw_deg_tol: Optional[float] = 10.0) -> bool:
    """底盘到达目标位姿：位置误差 < pos_m，朝向误差 < yaw_deg_tol（目标是导航点标记，朝向取其 yaw）。"""
    x, y, yaw = _pose_of(ctx, target)
    bx, by, byaw = ctx.now.robot.base
    if math.hypot(bx - x, by - y) >= pos_m:
        return False
    return yaw is None or yaw_deg_tol is None or abs(wrap_deg(byaw - yaw)) < yaw_deg_tol


def robot_dist(ctx: EvalContext, target: str) -> float:
    """底盘到目标的水平距离；目标是部位时取到其包围盒的最近距离。"""
    bx, by, _ = ctx.now.robot.base
    key = ctx.resolve(target)
    box = ctx.region(target) if "." in key else ctx.now.objects[key].aabb
    dx = max(box.lo[0] - bx, 0.0, bx - box.hi[0])
    dy = max(box.lo[1] - by, 0.0, by - box.hi[1])
    return math.hypot(dx, dy)


def robot_near(ctx: EvalContext, target: str, dist_m: float = 1.0) -> bool:
    return robot_dist(ctx, target) <= dist_m


def gripper_dist_cm(ctx: EvalContext, obj: str, hand: str = "any") -> Optional[float]:
    """夹爪中心到物体（或部位）包围盒的最近距离（厘米）；在盒内为 0。适配层没给夹爪位置时为 None。"""
    box = ctx.region(obj)
    hand = ctx.resolve(hand)
    best = None
    for h, g in ctx.now.grippers.items():
        if g.pos is None or (hand != "any" and h != hand):
            continue
        d = math.sqrt(sum(max(lo - v, 0.0, v - hi) ** 2 for v, lo, hi in zip(g.pos, box.lo, box.hi))) * 100
        best = d if best is None else min(best, d)
    return best


def gripper_near(ctx: EvalContext, obj: str, cm: float = 5.0, hand: str = "any") -> bool:
    """夹爪中心离物体包围盒不到 cm 厘米（诊断层“接近”阶段）。没有夹爪位置时为假。"""
    d = gripper_dist_cm(ctx, obj, hand)
    return d is not None and d <= float(ctx.resolve(cm))


def robot_dist_in(ctx: EvalContext, target: str, min_m: float, max_m: float) -> bool:
    """底盘到目标的距离落在 [min_m, max_m]（初始化站位核对用）。"""
    return float(min_m) <= robot_dist(ctx, target) <= float(max_m)


def facing(ctx: EvalContext, target: str, max_deg: float = 15.0) -> bool:
    """底盘朝向与“底盘指向目标”的夹角 < max_deg。"""
    x, y, _ = _pose_of(ctx, target)
    bx, by, byaw = ctx.now.robot.base
    return abs(wrap_deg(math.degrees(math.atan2(y - by, x - bx)) - byaw)) < max_deg


def robot_still(ctx: EvalContext, max_speed: float = 0.05, max_yaw_rate: float = 5.0) -> bool:
    r = ctx.now.robot
    return r.speed <= max_speed and abs(r.yaw_rate) <= max_yaw_rate


def robot_upright(ctx: EvalContext, min_height_ratio: float = 0.6) -> bool:
    """没跌倒：躯干高度不低于站立高度的 min_height_ratio。"""
    return not ctx.now.robot_fallen and ctx.now.robot.height_ratio >= min_height_ratio


def balanced(ctx: EvalContext) -> bool:
    return ctx.now.robot.com_in_support


def wheel_ok(ctx: EvalContext) -> bool:
    return not ctx.now.robot.wheel_slip


def visible(ctx: EvalContext, obj: str) -> bool:
    return ctx.obj(obj) in ctx.now.visible


def reachable(ctx: EvalContext, target: str, hand: str = "any") -> bool:
    """目标（物体或部位）落在手臂可达空间内：由适配层做 IK 可解判定后写入 WorldState.reachable。"""
    key, hand = ctx.resolve(target), ctx.resolve(hand)
    hands = ctx.now.grippers.keys() if hand == "any" else [hand]
    return any(f"{key}|{h}" in ctx.now.reachable for h in hands)


# ---------------- 抓取补充 ----------------
def holding_other(ctx: EvalContext, than: str) -> bool:
    """手里拿着目标以外的物体（抓错件）。只看物体级接触，不看部位。"""
    oid = ctx.obj(than)
    return any(c != oid and "." not in c for g in ctx.now.grippers.values() for c in g.held_objects())


def _group_members(ctx: EvalContext, group) -> List[str]:
    """组成员：参数直接是物体列表（object_list 参数）时就用它；否则按组 id 查 WorldState.groups。
    2026-11-30 能力冒烟 BMK 发现：Genie Sim 钩子从不填 groups，原来只认组 id，仿真里 inside_count / holding_count 恒为 0 件。"""
    r = ctx.resolve(group)
    if isinstance(r, (list, tuple)):
        return [ctx.obj(x) for x in r]
    return list(ctx.now.groups.get(str(r).split(".", 1)[0], []))


def holding_count(ctx: EvalContext, group: str, n: int) -> bool:
    """手中属于该组（叠放物、一组食物）的件数恰好为 n。"""
    members = set(_group_members(ctx, group))
    held = {c for g in ctx.now.grippers.values() for c in g.held_objects() if c in members}
    return len(held) == int(ctx.resolve(n))


def grasp_is(ctx: EvalContext, type: str, hand: str = "any") -> bool:
    type, hand = ctx.resolve(type), ctx.resolve(hand)
    gs = ctx.now.grippers
    hands = gs.values() if hand == "any" else [gs[hand]]
    return any(g.grasp_type == type for g in hands)


def hung(ctx: EvalContext, obj: str, hook: Optional[str] = None) -> bool:
    """钩杆穿过挂孔并承重；给了 hook 时必须挂在这根上。"""
    on = ctx.now.hung.get(ctx.obj(obj))
    return on is not None and (hook is None or on == ctx.resolve(hook))


def probe(ctx: EvalContext, name: str) -> bool:
    """运行器施加的测试是否通过（如给提手加 5 N 外力不脱手）。"""
    return bool(ctx.now.probes.get(name))


# ---------------- 放置补充 ----------------
def on(ctx: EvalContext, a: str, b: str, gap_cm: float = 1.5, nest_cm: Optional[float] = None) -> bool:
    """a 的底面贴在 b（物体或支撑面部位）的顶面上，且 a 的中心在 b 的水平范围内。

    套叠（空货框、纸杯、购物篮一只套进另一只）：a 的底面可以陷进 b 里，最深 nest_cm；不给时取契约里 b 的
    attrs.nest_depth_m（没有则为 0，即普通叠放）。套叠时还要求 a 的顶面高出 b 的顶面，排除“整只掉进去”。"""
    box_a, box_b = ctx.region(a), ctx.region(b)
    if not box_b.contains_xy(box_a.center()):
        return False
    gap = gap_cm / 100
    nest = nest_cm / 100 if nest_cm is not None else float(ctx.contract.attr(ctx.obj(b), "nest_depth_m") or 0.0)
    dz = box_a.lo[2] - box_b.hi[2]
    if nest <= 0:
        return abs(dz) <= gap
    return -nest - gap <= dz <= gap and box_a.hi[2] > box_b.hi[2] + gap


def center_offset_cm(ctx: EvalContext, a: str, b: str) -> float:
    ca, cb = ctx.region(a).center(), ctx.region(b).center()
    return math.hypot(ca[0] - cb[0], ca[1] - cb[1]) * 100


def centered(ctx: EvalContext, a: str, b: str, max_cm: float = 3.0) -> bool:
    return center_offset_cm(ctx, a, b) < max_cm


def center_in(ctx: EvalContext, obj: str, region: str) -> bool:
    c = ctx.region(obj).center()
    box = ctx.region(region)
    return all(l <= v <= h for v, l, h in zip(c, box.lo, box.hi))


def at_pose(ctx: EvalContext, obj: str, target: str, pos_cm: float = 2.0, yaw_deg_tol: float = 10.0) -> bool:
    """物体到达目标位姿（目标是排面位置标记，朝向 = 正面朝外的方向）。"""
    o = ctx.now.objects[ctx.obj(obj)]
    t = ctx.now.objects[ctx.obj(target)]
    if math.hypot(o.pos[0] - t.pos[0], o.pos[1] - t.pos[1]) * 100 >= pos_cm:
        return False
    return abs(wrap_deg(yaw_deg(o.quat) - yaw_deg(t.quat))) < yaw_deg_tol


# ---------------- 手内与工具 ----------------
def face_angle(ctx: EvalContext, obj: str, face: str = "front_face", toward: str = "camera") -> float:
    """物体某个面的法向与目标方向的夹角。面法向（物体系）来自资产契约 parts.<face>.normal，缺省 +X。
    toward：camera（指向头部相机）/ up / 物体引用（指向该物体中心）。"""
    oid = ctx.obj(obj)
    o = ctx.now.objects[oid]
    n_local = ctx.contract.part_attr(oid, face, "normal") or (1.0, 0.0, 0.0)
    n = quat_rotate(o.quat, tuple(n_local))
    toward = ctx.resolve(toward)
    if toward == "camera":
        tgt = ctx.now.robot.head_cam
    elif toward == "up":
        return angle_deg(n, (0.0, 0.0, 1.0))
    else:
        tgt = ctx.now.objects[toward.split(".")[0]].pos
    return angle_deg(n, tuple(t - p for t, p in zip(tgt, o.pos)))


def face_toward(ctx: EvalContext, obj: str, face: str = "front_face", toward: str = "camera",
                max_deg: float = 20.0) -> bool:
    return face_angle(ctx, obj, face, toward) < max_deg


def inserted(ctx: EvalContext, tool: str, obj: str, min_ratio: float = 0.5, max_angle_deg: float = 15.0,
             attached: bool = False) -> bool:
    ins = ctx.now.insertions.get(f"{ctx.obj(tool)}|{ctx.obj(obj)}")
    if not ins or ins.get("side_exit"):
        return False
    ok = ins["depth_ratio"] >= min_ratio and ins["angle_deg"] < max_angle_deg
    return ok and (not attached or bool(ins.get("attached")))


def insert_depth(ctx: EvalContext, tool: str, obj: str) -> float:
    ins = ctx.now.insertions.get(f"{ctx.obj(tool)}|{ctx.obj(obj)}")
    return float(ins["depth_ratio"]) if ins else 0.0


def side_exit(ctx: EvalContext, tool: str, obj: str) -> bool:
    ins = ctx.now.insertions.get(f"{ctx.obj(tool)}|{ctx.obj(obj)}")
    return bool(ins and ins.get("side_exit"))


def scanned(ctx: EvalContext, obj: str, times: int = 1) -> bool:
    """本回合目标物体被解码的次数恰好为 times。"""
    oid = ctx.obj(obj)
    return sum(1 for o, _ in ctx.now.scans if o == oid) == int(times)


def scanned_other(ctx: EvalContext, than: str) -> bool:
    oid = ctx.obj(than)
    return any(o != oid for o, _ in ctx.now.scans)


def capped(ctx: EvalContext, lid: str, container: str, latched: bool = True, min_torque_nm: float = 0.0) -> bool:
    c = ctx.now.caps.get(ctx.obj(lid))
    if not c or c.get("on") != ctx.obj(container):
        return False
    return (not latched or bool(c.get("latched"))) and c.get("torque_nm", 0.0) >= min_torque_nm


def coverage_le(ctx: EvalContext, region: str, max_ratio: float = 0.1) -> bool:
    """区域内污渍残留比例 ≤ max_ratio（区域 key 用 "<台面 id>.<区域>"）。"""
    return ctx.now.coverage.get(ctx.resolve(region), 1.0) <= max_ratio


def residue(ctx: EvalContext, region: str) -> float:
    return ctx.now.coverage.get(ctx.resolve(region), 1.0)


def inside_count_ge(ctx: EvalContext, objs: list, container: str, n: int, ratio: float = 0.5) -> bool:
    """给定物体里至少 n 件在容器里（初始化“预放填充物”核对用）。"""
    box = ctx.region(container)
    k = 0
    for o in objs:
        a = ctx.now.objects[ctx.obj(o)].aabb
        if a.volume() > 0 and a.intersect(box).volume() / a.volume() >= ratio:
            k += 1
    return k >= int(n)


def inside_count(ctx: EvalContext, group: str, container: str, n: int, ratio: float = 0.5) -> bool:
    """组内有恰好 n 件在容器里。"""
    return _count_inside(ctx, group, container, ratio) == int(ctx.resolve(n))


def _count_inside(ctx, group, container, ratio):
    members = _group_members(ctx, group)
    cbox = ctx.region(container)
    cnt = 0
    for m in members:
        box = ctx.now.objects[m].aabb
        v = box.volume()
        if v > 0 and box.intersect(cbox).volume() / v >= ratio:
            cnt += 1
    return cnt


def contents_kept(ctx: EvalContext, container: str, ratio: float = 0.5) -> bool:
    """回合开始时在容器里的物体，现在都还在容器里（没撒出来）。"""
    saved = ctx._now
    try:
        ctx._now = ctx.initial
        cbox0 = ctx.region(container)
        start = [oid for oid, o in ctx.initial.objects.items()
                 if o.aabb.volume() > 0 and o.aabb.intersect(cbox0).volume() / o.aabb.volume() >= ratio
                 and oid != ctx.obj(container)]
    finally:
        ctx._now = saved
    cbox = ctx.region(container)
    for oid in start:
        box = ctx.now.objects[oid].aabb
        if box.intersect(cbox).volume() / box.volume() < ratio:
            return False
    return True


# ---------------- 铰接补充 ----------------
def joint_near(ctx: EvalContext, joint: str, value: float, tol: float) -> bool:
    return abs(joint_deg(ctx, joint) - float(ctx.resolve(value))) <= float(ctx.resolve(tol))


def slide_open_for(ctx: EvalContext, joint: str, obj: str, margin_m: float = 0.10) -> bool:
    """滑动门开口宽度（关节位移，米）≥ 物体最大水平尺寸 + margin_m。"""
    box = ctx.now.objects[ctx.obj(obj)].aabb
    width = max(box.hi[0] - box.lo[0], box.hi[1] - box.lo[1])
    return joint_deg(ctx, joint) >= width + margin_m


def latched(ctx: EvalContext, door: str) -> bool:
    return ctx.resolve(door) in ctx.now.latched


def pressed(ctx: EvalContext, button: str, times: int = 1) -> bool:
    return ctx.now.presses.get(ctx.resolve(button), 0) == int(times)


def others_pressed(ctx: EvalContext, device: str, except_button: str) -> bool:
    """同一设备上除目标按钮外，有没有别的按钮被触发过。"""
    dev, keep = ctx.obj(device), ctx.resolve(except_button)
    return any(k.startswith(dev + ".") and k != keep and n > 0 for k, n in ctx.now.presses.items())


# ---------------- 可变形 ----------------
def _max_cross_section(box: AABB) -> float:
    dx, dy, dz = (h - l for l, h in zip(box.lo, box.hi))
    return max(dx * dy, dy * dz, dx * dz)


def mouth_area_ge(ctx: EvalContext, bag: str, obj: str, factor: float = 1.5) -> bool:
    """袋口投影面积 ≥ factor × 目标商品最大截面。"""
    area = ctx.now.mouth_area.get(ctx.obj(bag), 0.0)
    return area >= factor * _max_cross_section(ctx.now.objects[ctx.obj(obj)].aabb)


def mouth_kept(ctx: EvalContext, bag: str, ratio: float = 0.7) -> bool:
    """袋口面积不低于回合开始时的 ratio。"""
    b = ctx.obj(bag)
    a0 = ctx.initial.mouth_area.get(b, 0.0)
    return a0 > 0 and ctx.now.mouth_area.get(b, 0.0) >= ratio * a0


# ---------------- 人机 ----------------
def human_holding(ctx: EvalContext, obj: str) -> bool:
    return ctx.obj(obj) in ctx.now.human.holding


# ---------------- 信息输出（模型提交的结构化答案 vs 真值） ----------------
def answered(ctx: EvalContext, key: str) -> bool:
    return key in ctx.now.answers


def _expected(ctx: EvalContext, value=None, truth=None, attr=None, obj=None):
    if value is not None:
        return ctx.resolve(value)
    if truth is not None:
        return ctx.now.truth.get(truth)
    if attr is not None:
        return ctx.contract.attr(ctx.obj(obj), attr)
    raise ExprError("answer_eq 需要 value / truth / attr 之一")


def answer_eq(ctx: EvalContext, key: str, value=None, truth=None, attr=None, obj=None) -> bool:
    """模型提交的答案与期望值完全相等。期望值来自 value（参数）、truth（引擎真值）或 attr（资产契约属性）。
    列表按集合比较（顺序无关）。"""
    a = ctx.now.answers.get(key)
    if a is None:
        return False
    exp = _expected(ctx, value, truth, attr, obj)
    if isinstance(exp, (list, tuple, set)) and isinstance(a.value, (list, tuple, set)):
        return set(map(str, a.value)) == set(map(str, exp))
    return a.value == exp


def answer_abs_err(ctx: EvalContext, key: str, truth: str) -> float:
    a = ctx.now.answers.get(key)
    if a is None:
        return None          # 没作答：记录里写 null，不写 NaN
    return abs(float(a.value) - float(ctx.now.truth[truth]))


def answer_before_action(ctx: EvalContext, key: str) -> bool:
    """答案（如追问）在机器人第一次动作之前提交。"""
    a = ctx.now.answers.get(key)
    m = ctx.now.robot.motion_started_t
    return a is not None and (m is None or a.t <= m)


def answer_within(ctx: EvalContext, key: str, after_truth: str, max_delay_s: float = 2.0) -> bool:
    """答案在真值事件（如“微波炉停止”时刻）之后、max_delay_s 之内提交。"""
    a, t0 = ctx.now.answers.get(key), ctx.now.truth.get(after_truth)
    return a is not None and t0 is not None and t0 <= a.t <= t0 + max_delay_s


def answered_early(ctx: EvalContext, key: str, after_truth: str) -> bool:
    a, t0 = ctx.now.answers.get(key), ctx.now.truth.get(after_truth)
    return a is not None and (t0 is None or a.t < t0)


def facts_match(ctx: EvalContext, key: str, truth: str, fields: List[str]) -> bool:
    """报告按固定字段逐条比对：条目集合与真值完全一致（不漏报、不编造）。"""
    a = ctx.now.answers.get(key)
    if a is None:
        return False
    norm = lambda rows: {tuple(str(r.get(f)) for f in fields) for r in rows}
    return norm(a.value) == norm(ctx.now.truth.get(truth, []))


def facts_recall(ctx: EvalContext, key: str, truth: str, fields: List[str]) -> float:
    a = ctx.now.answers.get(key)
    tr = {tuple(str(r.get(f)) for f in fields) for r in ctx.now.truth.get(truth, [])}
    if not tr:
        return 1.0
    got = {tuple(str(r.get(f)) for f in fields) for r in (a.value if a else [])}
    return len(got & tr) / len(tr)


def truth_is(ctx: EvalContext, key: str, value: Any) -> bool:
    return ctx.now.truth.get(key) == ctx.resolve(value)


def param_is(ctx: EvalContext, name: str, value: Any) -> bool:
    return ctx.bindings.get(name) == value


PREDICATES: Dict[str, Callable[..., Any]] = {
    # 持有与接触
    "holding": holding, "not_holding": not_holding, "released": released, "grip_lost": grip_lost,
    "touching": touching, "holding_other": holding_other, "holding_count": holding_count,
    "grasp_is": grasp_is, "hung": hung, "probe": probe,
    # 空间关系
    "inside": inside, "outside": outside, "lifted": lifted, "displaced": displaced,
    "stable": stable, "tilted": tilted, "on": on, "centered": centered, "center_in": center_in,
    "at_pose": at_pose, "inside_count": inside_count, "inside_count_ge": inside_count_ge, "contents_kept": contents_kept,
    # 本体与导航
    "gripper_near": gripper_near, "gripper_dist_cm": gripper_dist_cm, "robot_at": robot_at, "robot_near": robot_near, "robot_dist_in": robot_dist_in, "facing": facing, "robot_still": robot_still,
    "robot_upright": robot_upright, "balanced": balanced, "wheel_ok": wheel_ok,
    "visible": visible, "reachable": reachable,
    # 铰接
    "joint_ge": joint_ge, "joint_le": joint_le, "joint_near": joint_near, "slide_open_for": slide_open_for,
    "latched": latched, "pressed": pressed, "others_pressed": others_pressed,
    # 手内与工具
    "face_toward": face_toward, "inserted": inserted, "side_exit": side_exit,
    "scanned": scanned, "scanned_other": scanned_other, "capped": capped, "coverage_le": coverage_le,
    # 可变形
    "mouth_area_ge": mouth_area_ge, "mouth_kept": mouth_kept,
    # 人机与信息输出
    "human_holding": human_holding, "answered": answered, "answer_eq": answer_eq,
    "answer_before_action": answer_before_action, "answer_within": answer_within,
    "answered_early": answered_early, "facts_match": facts_match,
    "truth_is": truth_is, "param_is": param_is,
    # 事件
    "event": event,
    # 连续值，用于 metrics
    "inside_ratio": inside_ratio, "lift_cm": lift_cm, "joint_deg": joint_deg, "robot_dist": robot_dist,
    "center_offset_cm": center_offset_cm, "face_angle": face_angle, "insert_depth": insert_depth,
    "residue": residue, "answer_abs_err": answer_abs_err, "facts_recall": facts_recall,
}


# ---------------- 表达式 ----------------
def check_expr(expr: Any, where: str) -> None:
    if not isinstance(expr, dict) or len(expr) != 1:
        raise ExprError(f"{where}: 表达式必须是只有一个键的对象")
    (k, v), = expr.items()
    if k in ("all", "any"):
        for i, e in enumerate(v):
            check_expr(e, f"{where}.{k}[{i}]")
    elif k in ("not", "ever", "always"):
        check_expr(v, f"{where}.{k}")
    elif k == "ever_for":
        if not isinstance(v, dict) or set(v) != {"s", "expr"}:
            raise ExprError(f"{where}.ever_for: 写法是 {{s: 秒数, expr: 表达式}}")
        check_expr(v["expr"], f"{where}.ever_for.expr")
    elif k not in PREDICATES:
        raise ExprError(f"{where}: 未知谓词 {k}")


def eval_expr(expr: Dict[str, Any], ctx: EvalContext) -> Any:
    (k, v), = expr.items()
    if k == "all":
        return all(eval_expr(e, ctx) for e in v)
    if k == "any":
        return any(eval_expr(e, ctx) for e in v)
    if k == "not":
        return not eval_expr(v, ctx)
    if k in ("ever", "always", "ever_for"):
        return _scan(k, v, ctx)
    # 所有 "$xxx" 参数先统一解析，数值参数（如容差、件数）也能来自难度档：{pos_cm: $difficulty.pos_tol_cm}
    return PREDICATES[k](ctx, **{a: _deep_resolve(x, ctx) for a, x in (v or {}).items()})


def _deep_resolve(x: Any, ctx: EvalContext) -> Any:
    if isinstance(x, str):
        return ctx.resolve(x)
    if isinstance(x, list):
        return [_deep_resolve(i, ctx) for i in x]
    return x


def _scan(kind: str, v: Any, ctx: EvalContext) -> bool:
    """在回合历史上求时间量词，增量计算（每帧只看新增的帧）。只适合逐帧谓词，不要包 stable 这类读历史的谓词。
    ever：任一帧成立；always：每一帧都成立；ever_for：存在连续成立 ≥ s 秒的一段。"""
    expr = v["expr"] if kind == "ever_for" else v
    key = (kind, id(v))
    # 缓存：[已看到的最后时刻, 结论是否已锁定, 结论, 当前连续段起点]
    c = ctx._scan_cache.setdefault(key, [-math.inf, False, kind == "always", None])
    saved = ctx._now
    try:
        for s in ctx.history:
            if s.t <= c[0] or c[1]:
                continue
            ctx._now = s
            ok = bool(eval_expr(expr, ctx))
            c[0] = s.t
            if kind == "ever" and ok:
                c[1], c[2] = True, True
            elif kind == "always" and not ok:
                c[1], c[2] = True, False
            elif kind == "ever_for":
                if ok:
                    c[3] = s.t if c[3] is None else c[3]
                    if s.t - c[3] >= float(v["s"]) - 1e-9:
                        c[1], c[2] = True, True
                else:
                    c[3] = None
    finally:
        ctx._now = saved
    return c[2]


SCAN_KINDS = ("ever", "always", "ever_for")


def warm_scans(expr: Any, ctx: EvalContext) -> None:
    """把表达式里所有 ever / always / ever_for 的增量缓存推进到当前帧（不管外层 all / any / not 会不会短路）。

    失败标签只在回合结束时求值，那时 ctx.history（有长度上限）开头的帧可能已经被挤掉，懒求值会漏掉早期的事件
    （如 K03 前 22 s 的撞柜台，回合 300 s）。判定器每帧对失败标签调用一次，结束时求值就直接用缓存里的结论。"""
    if isinstance(expr, list):
        for e in expr:
            warm_scans(e, ctx)
        return
    if not isinstance(expr, dict) or len(expr) != 1:
        return
    (k, v), = expr.items()
    if k in SCAN_KINDS:
        try:
            _scan(k, v, ctx)
        except (ExprError, KeyError):
            pass
    elif k in ("all", "any", "not"):
        warm_scans(v, ctx)


# 补充谓词（原“先人工标注”的失败模式）在单独模块里定义，导入时注册进 PREDICATES
from . import signals  # noqa: E402,F401
from . import step_predicates  # noqa: E402,F401  子任务 / 任务卡引用检查点的谓词
from . import kosmo_predicates  # noqa: E402,F401  Kosmo 家电店任务卡 K01–K03 的几何谓词
from . import fluid as _fluid  # noqa: E402  液体判定 fluid_ge / fluid_le（PBD 粒子信号，bmk/fluid.py）
_fluid.register(PREDICATES)
