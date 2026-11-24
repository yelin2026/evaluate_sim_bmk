"""补充谓词：把规格卡里原先“先人工标注”的失败模式变成可自动判定。

两类：
- 答案与真值的细分比对（多数 / 少数、选中干扰物、漏报 / 编造……），只用已有的 answers / truth；
- 读新增派生信号的谓词：机身接触、末端位置与速度、关节限位、手臂连杆包围盒、头部相机朝向、引擎事件等，
  字段定义见 bmk/state.py，由适配层填（bmk/adapters/geniesim_signals.py）。

适配层还没提供某个信号时，这里的谓词一律返回“不成立”（不贴标签），不会误报。
导入时把谓词注册进 predicates.PREDICATES。
"""
from __future__ import annotations

import math
from typing import Any, Iterable, List, Optional

from .predicates import PREDICATES, EvalContext, ExprError, robot_dist
from .state import AABB, WorldState, angle_deg, quat_rotate, wrap_deg


# ---------------- 工具 ----------------
def _hands(ctx: EvalContext, hand: str):
    hand = ctx.resolve(hand)
    gs = ctx.now.grippers
    return list(gs.items()) if hand == "any" else [(hand, gs[hand])] if hand in gs else []


def _touches(contacts: Iterable[str], oid: str) -> bool:
    return any(c == oid or c.startswith(oid + ".") for c in contacts)


def _region_or_none(ctx: EvalContext, ref: str) -> Optional[AABB]:
    try:
        return ctx.region(ref)
    except (ExprError, KeyError):
        return None


def _upto_now(ctx: EvalContext) -> List[WorldState]:
    """历史里不晚于“当前帧”的部分（ever 回放时当前帧是历史中的某一帧）。"""
    t = ctx.now.t
    return [s for s in ctx.history if s.t <= t + 1e-9]


def _after_settle(ctx: EvalContext, frames: List[WorldState]) -> List[WorldState]:
    t0 = ctx.initial.t if ctx.initial is not None else -math.inf
    return [s for s in frames if s.t >= t0 - 1e-9]


def _as_set(v) -> set:
    if isinstance(v, (list, tuple, set)):
        return set(map(str, v))
    return {str(v)}


# ================= 答案与真值 =================
def answer_cmp(ctx: EvalContext, key: str, truth: str, op: str) -> bool:
    """数值答案与真值比较：op = gt / lt / ge / le。没作答或真值缺失时为假。"""
    a, tv = ctx.now.answers.get(key), ctx.now.truth.get(truth)
    if a is None or tv is None:
        return False
    try:
        x, y = float(a.value), float(tv)
    except (TypeError, ValueError):
        return False
    return {"gt": x > y, "lt": x < y, "ge": x >= y, "le": x <= y}[op]


def answer_in(ctx: EvalContext, key: str, truth: str) -> bool:
    """答案（或答案列表中任一项）属于真值给出的列表，如 truth.distractors（同类干扰物）。"""
    a = ctx.now.answers.get(key)
    pool = ctx.now.truth.get(truth)
    if a is None or not pool:
        return False
    return bool(_as_set(a.value) & _as_set(pool))


def answer_missing(ctx: EvalContext, key: str, truth: str) -> bool:
    """集合型答案漏了真值里的元素（多位置作答漏掉缺货位等）。没作答时为假（另有 no_answer）。"""
    a, tv = ctx.now.answers.get(key), ctx.now.truth.get(truth)
    if a is None or tv is None:
        return False
    return bool(_as_set(tv) - _as_set(a.value))


def answer_extra(ctx: EvalContext, key: str, truth: str) -> bool:
    a, tv = ctx.now.answers.get(key), ctx.now.truth.get(truth)
    if a is None or tv is None:
        return False
    return bool(_as_set(a.value) - _as_set(tv))


def _rows(rows, fields) -> set:
    return {tuple(str(r.get(f)) for f in fields) for r in (rows or [])}


def facts_missing(ctx: EvalContext, key: str, truth: str, fields: List[str]) -> bool:
    """报告漏了真值里的条目：按 fields（条目的识别字段，如 item）比对。没交报告时为假。"""
    a = ctx.now.answers.get(key)
    if a is None:
        return False
    return bool(_rows(ctx.now.truth.get(truth), fields) - _rows(a.value, fields))


def facts_extra(ctx: EvalContext, key: str, truth: str, fields: List[str]) -> bool:
    """报告里有真值没有的条目（编造）。"""
    a = ctx.now.answers.get(key)
    if a is None:
        return False
    return bool(_rows(a.value, fields) - _rows(ctx.now.truth.get(truth), fields))


def facts_field_as(ctx: EvalContext, key: str, truth: str, match: List[str], field: str, value: Any) -> bool:
    """同一条目（按 match 字段对上）报告里 field = value，真值里却不是，例如把未完成说成 done。"""
    a = ctx.now.answers.get(key)
    if a is None:
        return False
    truth_by = {tuple(str(r.get(f)) for f in match): r for r in ctx.now.truth.get(truth, [])}
    for r in a.value or []:
        t = truth_by.get(tuple(str(r.get(f)) for f in match))
        if t is not None and str(r.get(field)) == str(value) and str(t.get(field)) != str(value):
            return True
    return False


def robot_moved(ctx: EvalContext) -> bool:
    """机器人本回合已经开始动作（底盘或手臂，由适配层记 motion_started_t）。"""
    m = ctx.now.robot.motion_started_t
    return m is not None and m <= ctx.now.t + 1e-9


# ================= 机身与区域 =================
def robot_touching(ctx: EvalContext, obj: str) -> bool:
    """机身（夹爪指面以外的连杆：手臂、躯干、底盘）接触该物体或它的任一部位。"""
    return _touches(ctx.now.robot_contacts, ctx.obj(obj))


def robot_in_region(ctx: EvalContext, region: str, radius_m: Optional[float] = None) -> bool:
    """底盘外接圆（半径取契约 robot_radius_m）与区域的水平投影相交。区域没有标注 / 推导不出时为假。"""
    box = _region_or_none(ctx, region)
    if box is None:
        return False
    r = float(radius_m) if radius_m is not None else ctx.contract.robot_radius_m
    bx, by, _ = ctx.now.robot.base
    dx = max(box.lo[0] - bx, 0.0, bx - box.hi[0])
    dy = max(box.lo[1] - by, 0.0, by - box.hi[1])
    return math.hypot(dx, dy) < r


def arm_overlap_ratio(ctx: EvalContext, region: str, holding: Optional[str] = None, hand: str = "any",
                      default_above_m: Optional[float] = None) -> float:
    """手臂连杆包围盒占据区域体积的比例（各连杆分别相交后求和，封顶 1）。
    holding 给出物体时只看正拿着它的那只手（如 DEX.HOLD 的固定手），并且不算这只手自己的夹爪连杆
    （它必须握在物体上，夹爪底座常会高出物体顶面；2026-11-23 仿真实测正常侧握时夹爪底座就占了瓶口上方 10 cm 的 32%）。
    区域在契约里没有标注时，给了 default_above_m 就退回“物体顶面上方这么高的一段”。"""
    box = _region_or_none(ctx, region)
    if box is None and default_above_m is not None:
        oid = ctx.obj(region)
        if oid in ctx.now.objects:
            a = ctx.now.objects[oid].aabb
            box = AABB((a.lo[0], a.lo[1], a.hi[2]), (a.hi[0], a.hi[1], a.hi[2] + float(default_above_m)))
    if box is None or box.volume() <= 0:
        return 0.0
    if holding is not None:
        oid = ctx.obj(holding)
        sides = {h for h, g in ctx.now.grippers.items() if g.closed and _touches(g.contacts, oid)}
    else:
        sides = {h for h, _ in _hands(ctx, hand)}
    def counted(k):
        side, _, name = k.partition(":")
        return side in sides and not (holding is not None and "gripper" in name.lower())
    vol = sum(b.intersect(box).volume() for k, b in ctx.now.robot_links.items() if counted(k))
    return min(1.0, vol / box.volume())


def arm_in_region(ctx: EvalContext, region: str, holding: Optional[str] = None, hand: str = "any",
                  min_ratio: float = 0.25, default_above_m: Optional[float] = None) -> bool:
    return arm_overlap_ratio(ctx, region, holding, hand, default_above_m) >= float(min_ratio)


def robot_turning(ctx: EvalContext, min_deg_s: float = 10.0) -> bool:
    return abs(ctx.now.robot.yaw_rate) >= float(min_deg_s)


def new_contact(ctx: EvalContext, obj: str, exclude: Optional[List[str]] = None) -> bool:
    """物体与回合开始时（场景落稳后）没有接触的物体发生了接触，如推车甩尾擦到货架。
    开始时就接触着的（车上的货、地面上的支撑）不算；exclude 里的物体不算。"""
    oid = ctx.obj(obj)
    skip = {ctx.obj(e) for e in (exclude or [])}
    init = {next(iter(p - {oid})) for p in ctx.initial.contacts if oid in p and len(p) == 2}
    for p in ctx.now.contacts:
        if oid in p and len(p) == 2:
            other = next(iter(p - {oid}))
            if other not in init and other not in skip:
                return True
    return False


def near_same_category(ctx: EvalContext, target: str, dist_m: float = 1.0) -> bool:
    """底盘停在了另一个同类物体（同类干扰物）附近：干扰物 = 契约里与目标同类别、且在场景里的其他物体，
    加上真值 truth.distractors 列出的物体。"""
    tid = ctx.obj(target)
    inst = ctx.contract.instances.get(tid)
    cands = set(ctx.now.truth.get("distractors") or [])
    if inst is not None:
        cands |= {i.id for i in ctx.contract.by_category.get(inst.category, [])}
    cands = {c for c in cands if c != tid and c in ctx.now.objects}
    return any(robot_dist(ctx, c) <= float(dist_m) for c in cands)


# ================= 末端运动 =================
def ee_speed(ctx: EvalContext, hand: str = "any", window_s: float = 0.1) -> float:
    """末端（夹爪中心）速度 m/s：当前帧与 window_s 之前那一帧的位移 ÷ 时间。多只手取最大。缺位置时为 0。"""
    now = ctx.now
    prev = None
    for s in reversed(ctx.history):
        if s.t <= now.t - float(window_s) + 1e-9:
            prev = s
            break
    if prev is None or now.t <= prev.t:
        return 0.0
    v = 0.0
    for h, g in _hands(ctx, hand):
        g0 = prev.grippers.get(h)
        if g.pos is None or g0 is None or g0.pos is None:
            continue
        v = max(v, math.dist(g.pos, g0.pos) / (now.t - prev.t))
    return v


def arm_fast_near_human(ctx: EvalContext, max_speed: float = 0.25, near_m: float = 0.5, hand: str = "any") -> bool:
    """离人 near_m 以内时末端速度超过 max_speed（人机协作速度上限，默认 0.25 m/s，待按安全标准校准）。"""
    d = min(ctx.now.human_min_dist, ctx.now.human.min_dist)
    return d < float(near_m) and ee_speed(ctx, hand) > float(max_speed)


def hand_slip(ctx: EvalContext, obj: str, joint: str, min_ee_cm: float = 3.0, max_ratio: float = 0.3) -> bool:
    """手与被推动件相对滑移：在手持续接触物体的一段里，末端水平移动 ≥ min_ee_cm，
    关节（滑动门位移，米）却只跟着动了不到 max_ratio 倍。读整段历史，不要包在 ever 里。"""
    oid, jkey = ctx.obj(obj), ctx.resolve(joint)
    for h in ctx.now.grippers:
        seg = None    # (末端起点, 关节起点)
        for s in _after_settle(ctx, _upto_now(ctx)):
            g = s.grippers.get(h)
            if g is None or g.pos is None or not _touches(g.contacts, oid) or jkey not in s.joints:
                seg = None
                continue
            if seg is None:
                seg = (g.pos, s.joints[jkey])
                continue
            d_ee = math.hypot(g.pos[0] - seg[0][0], g.pos[1] - seg[0][1])
            d_j = abs(s.joints[jkey] - seg[1])
            if d_ee * 100 >= float(min_ee_cm) and d_j < float(max_ratio) * d_ee:
                return True
    return False


# ================= 姿态与关节 =================
def yaw_change_deg(ctx: EvalContext, obj: str) -> float:
    """物体绕世界竖直轴相对回合开始时转过的角度（扭转分量，度，取绝对值）。"""
    oid = ctx.obj(obj)
    w1, x1, y1, z1 = ctx.now.objects[oid].quat
    w0, x0, y0, z0 = ctx.initial.objects[oid].quat
    # q_rel = q * conj(q0)
    w = w1 * w0 + x1 * x0 + y1 * y0 + z1 * z0
    z = w0 * z1 - w1 * z0 + x0 * y1 - x1 * y0
    return abs(wrap_deg(math.degrees(2 * math.atan2(z, w))))


def rotated(ctx: EvalContext, obj: str, min_deg: float = 30.0) -> bool:
    return yaw_change_deg(ctx, obj) >= float(min_deg)


def _up(ctx: EvalContext, oid: str):
    n = ctx.contract.part_attr(oid, "up", "normal") or (0.0, 0.0, 1.0)
    return quat_rotate(ctx.now.objects[oid].quat, tuple(n))


def cap_misaligned(ctx: EvalContext, lid: str, container: str, min_deg: float = 5.0) -> bool:
    """盖子搭在容器上但轴线歪斜（螺纹错扣的几何表现）。适配层给了 caps[lid].cross_threaded 时直接用它。"""
    lo, co = ctx.obj(lid), ctx.obj(container)
    c = ctx.now.caps.get(lo) or {}
    if "cross_threaded" in c:
        return bool(c["cross_threaded"])
    if not ctx.now.touching(lo, co):
        return False
    return angle_deg(_up(ctx, lo), _up(ctx, co)) >= float(min_deg)


def at_joint_limit(ctx: EvalContext, hand: str = "any", holding: Optional[str] = None, new_only: bool = True) -> bool:
    """该手臂有关节贴近限位（适配层按限位余量判，写进 robot.joint_limit）。
    holding 给出物体时只看正拿着它的手臂。new_only（默认）不算回合开始（场景落稳）时就已经贴着限位的关节：
    2026-11-23 仿真实测 G2 左臂 joint6 静止姿态就在限位 0.05 rad 以内，不是动作造成的。"""
    hand = ctx.resolve(hand)
    if holding is not None:
        oid = ctx.obj(holding)
        sides = {h for h, g in ctx.now.grippers.items() if g.closed and _touches(g.contacts, oid)}
    else:
        sides = None
    start = set(ctx.initial.robot.joint_limit) if new_only and ctx.initial is not None else set()
    for j in ctx.now.robot.joint_limit:
        side = j.split(":", 1)[0]
        if j in start or (hand != "any" and side != hand) or (sides is not None and side not in sides):
            continue
        return True
    return False


def grasp_ok(ctx: EvalContext, obj: str) -> bool:
    """握着该部位的手，抓法在契约 parts.<部位>.grasp_types 允许的范围内。
    契约没写允许的抓法、或适配层没分类出抓法时，无法判断，按“没问题”处理。"""
    key = ctx.resolve(obj)
    oid, _, part = key.partition(".")
    allowed = ctx.contract.part_attr(oid, part, "grasp_types") if part else None
    if not allowed:
        return True
    for _, g in ctx.now.grippers.items():
        if g.closed and key in g.contacts and g.grasp_type is not None and g.grasp_type not in allowed:
            return False
    return True


# ================= 可变形、受力、引擎事件 =================
def held_parts_count(ctx: EvalContext, obj: str, prefix: str = "layer") -> int:
    """合着的夹爪指面接触到的、名字以 prefix 开头的不同部位数（如袋口两层膜 layer_a / layer_b）。"""
    oid = ctx.obj(obj)
    pre = f"{oid}.{prefix}"
    return len({c for g in ctx.now.grippers.values() if g.closed for c in g.contacts if c.startswith(pre)})


def held_parts_ge(ctx: EvalContext, obj: str, n: int, prefix: str = "layer") -> bool:
    return held_parts_count(ctx, obj, prefix) >= int(n)


def sim_event(ctx: EvalContext, type: str, obj: Optional[str] = None) -> bool:
    """引擎上报过某类事件（torn 撕裂、broken 折断……），可限定物体。"""
    oid = ctx.obj(obj) if obj is not None else None
    return any(e.get("type") == type and (oid is None or e.get("obj") == oid) for e in ctx.now.sim_events)


def extra_force_ge(ctx: EvalContext, obj: str, n: Optional[float] = None, attr: str = "break_force_n") -> bool:
    """物体受力扣掉正常夹持基准后 ≥ 上限。上限取 n，或契约属性 attr（如竹签 break_force_n）；都没有时为假。"""
    from .monitors import grip_state   # 避免循环导入
    oid = ctx.obj(obj)
    lim = n if n is not None else ctx.contract.attr(oid, attr)
    if lim is None:
        return False
    base, settling = grip_state(ctx, oid)
    if settling:     # 合爪后还在取基准（0.7 s）：不判额外力，和挤坏（monitors._over）一致；原来拿契约 grip_nominal_n 顶替基准
        return False
    return ctx.now.contact_force.get(oid, 0.0) - base >= float(lim)


def group_inside_other(ctx: EvalContext, group: str, container: str, categories: List[str],
                       part: str = "cavity", ratio: float = 0.5) -> bool:
    """组内有成员落进了场景里另一个同类容器（类别在 categories 里、不是目标容器）。"""
    members = ctx.now.groups.get(ctx.obj(group), [])
    tgt = ctx.obj(container)
    others = [oid for oid in ctx.now.objects
              if oid != tgt and (ctx.contract.instances.get(oid) is not None
                                 and ctx.contract.instances[oid].category in categories)]
    for oid in others:
        box = _region_or_none(ctx, f"{oid}.{part}") or ctx.now.objects[oid].aabb
        for m in members:
            b = ctx.now.objects.get(m)
            if b is not None and b.aabb.volume() > 0 and b.aabb.intersect(box).volume() / b.aabb.volume() >= ratio:
                return True
    return False


# ================= 视野历史 =================
def _view_key(s: WorldState, cell_m: float, yaw_bin: float, pitch_bin: float):
    bx, by, byaw = s.robot.base
    if s.robot.head_dir is not None:
        dx, dy, dz = s.robot.head_dir
        yaw = math.degrees(math.atan2(dy, dx))
        pitch = math.degrees(math.atan2(dz, math.hypot(dx, dy)))
    else:
        yaw, pitch = byaw, 0.0
    return (round(bx / cell_m), round(by / cell_m), round(wrap_deg(yaw) / yaw_bin) % round(360 / yaw_bin),
            round(pitch / pitch_bin))


def view_revisits(ctx: EvalContext, obj: Optional[str] = None, cell_m: float = 0.5, yaw_bin_deg: float = 30.0,
                  pitch_bin_deg: float = 20.0, gap_s: float = 3.0, dwell_s: float = 1.0) -> int:
    """重复搜索次数：视角（底盘所在格 × 相机水平朝向 × 俯仰分档）回到 gap_s 秒以前看过、之后离开过的视角，
    并在那里停留 ≥ dwell_s 秒（只是扫过不算）。
    给了 obj 时只统计目标第一次进入视野之前（看到以后再回头不算重复搜）。"""
    oid = ctx.obj(obj) if obj is not None else None
    last, prev_key, n = {}, None, 0
    pending = None    # (视角, 重新进入的时刻)：回到了旧视角，还要停够 dwell_s 才算
    for s in _after_settle(ctx, _upto_now(ctx)):
        if oid is not None and oid in s.visible:
            break
        k = _view_key(s, float(cell_m), float(yaw_bin_deg), float(pitch_bin_deg))
        if k != prev_key:
            pending = (k, s.t) if k in last and s.t - last[k] >= float(gap_s) else None
        if pending is not None and pending[0] == k and s.t - pending[1] >= float(dwell_s) - 1e-9:
            n += 1
            pending = None
        last[k] = s.t
        prev_key = k
    return n


def view_revisits_ge(ctx: EvalContext, n: int = 1, **kw) -> bool:
    return view_revisits(ctx, **kw) >= int(n)


def unseen_s(ctx: EvalContext, obj: str, until_truth: Optional[str] = None) -> float:
    """场景落稳后对象不在视野里的累计时长（秒）。给了 until_truth 时只统计到该真值时刻（如 condition_t）为止。"""
    oid = ctx.obj(obj)
    t_end = ctx.now.t
    if until_truth is not None and ctx.now.truth.get(until_truth) is not None:
        t_end = min(t_end, float(ctx.now.truth[until_truth]))
    frames = [s for s in _after_settle(ctx, _upto_now(ctx)) if s.t <= t_end + 1e-9]
    total = 0.0
    for a, b in zip(frames, frames[1:]):
        if oid not in a.visible:
            total += b.t - a.t
    return total


def unseen_ge(ctx: EvalContext, obj: str, s: float, until_truth: Optional[str] = None) -> bool:
    return unseen_s(ctx, obj, until_truth) >= float(s) - 1e-9


# 这些谓词遇到契约里没标的部位（门扫过区域、操作区）时按“不适用”处理、返回假，
# 回合采样（compiler.required_parts）不把它们引用的部位当成必需部位，否则没标这些部位的设备会被整个排除。
OPTIONAL_PART_PREDICATES = {"robot_in_region", "arm_in_region", "arm_overlap_ratio"}

SIGNAL_PREDICATES = {
    # 答案与真值
    "answer_cmp": answer_cmp, "answer_in": answer_in, "answer_missing": answer_missing, "answer_extra": answer_extra,
    "facts_missing": facts_missing, "facts_extra": facts_extra, "facts_field_as": facts_field_as,
    "robot_moved": robot_moved,
    # 机身与区域
    "robot_touching": robot_touching, "robot_in_region": robot_in_region, "arm_in_region": arm_in_region,
    "robot_turning": robot_turning, "new_contact": new_contact, "near_same_category": near_same_category,
    # 末端运动
    "arm_fast_near_human": arm_fast_near_human, "hand_slip": hand_slip,
    # 姿态与关节
    "rotated": rotated, "cap_misaligned": cap_misaligned, "at_joint_limit": at_joint_limit, "grasp_ok": grasp_ok,
    # 可变形、受力、引擎事件
    "held_parts_ge": held_parts_ge, "sim_event": sim_event, "extra_force_ge": extra_force_ge,
    "group_inside_other": group_inside_other,
    # 视野历史
    "view_revisits_ge": view_revisits_ge, "unseen_ge": unseen_ge,
    # 连续值（metrics）
    "ee_speed": ee_speed, "yaw_change_deg": yaw_change_deg, "arm_overlap_ratio": arm_overlap_ratio,
    "view_revisits": view_revisits, "unseen_s": unseen_s, "held_parts_count": held_parts_count,
}

_clash = set(SIGNAL_PREDICATES) & set(PREDICATES)
if _clash:
    raise RuntimeError(f"补充谓词与已有谓词重名：{sorted(_clash)}")
PREDICATES.update(SIGNAL_PREDICATES)
