"""PLACE.ON / AT / STACK / HANG 的合成轨迹（反例测试用）。"""
from __future__ import annotations

from ..state import AABB, GripperState, ObjState, WorldState, quat_about_x, quat_about_z
from ._common import GRIP_N, lerp, ramp, run

Q0 = (1.0, 0.0, 0.0, 0.0)
BOTTLE_HALF = (0.03, 0.03, 0.10)
CRUSHABLE = "benchmark_beverage_bottle_30ff7c5c"   # 契约：额外力上限 60 N


def W(t, objs, grip=None, **kw):
    objects = {k: ObjState(p, AABB.around(p, h), q) for k, (p, h, q) in objs.items()}
    grippers = {"right": GripperState(False), "left": GripperState(False)}
    for hand, (closed, contacts) in (grip or {}).items():
        grippers[hand] = GripperState(closed, set(contacts))
    return WorldState(t=round(t, 4), objects=objects, grippers=grippers, **kw)


def _carry(t, start, above, rest, release_t=4.0):
    """0–2.5 s 平移到落点上方，2.5–3.5 s 下放，release_t 松手。返回 (位置, 是否抓着)。"""
    p = lerp(start, above, ramp(t, 0.0, 2.5)) if t < 2.5 else lerp(above, rest, ramp(t, 2.5, 3.5))
    return p, t < release_t


def _fall(p, t, t0, floor_center_z):
    return (p[0], p[1], max(floor_center_z, p[2] - 4.9 * max(0.0, t - t0) ** 2))


# ======================= PLACE.ON =======================
# 收银台顶面 z = 0.80，y ∈ [-0.4, 0.4]；台面上另有一件商品。
OBJ, COUNTER, OTHER = CRUSHABLE, "counter_01", "counter_item_01"
COUNTER_BOX = ((0.5, 0.0, 0.40), (0.30, 0.40, 0.40))
OTHER_POS = (0.5, 0.30, 0.90)
ON_START, ON_ABOVE, ON_REST = (0.5, -0.6, 1.20), (0.5, 0.0, 0.95), (0.5, 0.0, 0.90)


def _on(t, p, held, touch=None, force=None):
    touch = (not held) and abs(p[2] - ON_REST[2]) < 0.005 if touch is None else touch
    return W(t, {OBJ: (p, BOTTLE_HALF, Q0), COUNTER: COUNTER_BOX + (Q0,), OTHER: (OTHER_POS, BOTTLE_HALF, Q0)},
             {"right": (held, {OBJ} if held else set())},
             contacts={frozenset((OBJ, COUNTER))} if touch else set(), contact_force=force or {})


def on_success(duration=10.0):
    return run(lambda t: _on(t, *_carry(t, ON_START, ON_ABOVE, ON_REST)), duration)


def on_midair_drop(duration=10.0):
    """在台面上方 25 cm 就松手，摔下去冲击 120 N → damage；标签 released_midair。"""
    def f(t):
        high = (0.5, 0.0, 1.15)
        if t < 2.5:
            return _on(t, lerp(ON_START, high, ramp(t, 0, 2.5)), True)
        p = _fall(high, t, 2.5, ON_REST[2])
        return _on(t, p, False, force={OBJ: 120.0} if p[2] <= ON_REST[2] else {})
    return run(f, duration)


def on_edge_fall(duration=10.0):
    """放在台面边缘，松手后滑出边缘摔到地上 → drop_outside；标签 fell_off_edge。"""
    edge = (0.5, -0.39, 0.90)
    def f(t):
        if t < 4.5:
            p, held = _carry(t, ON_START, (0.5, -0.39, 0.95), edge)
            return _on(t, p, held)
        p = (0.5, -0.39 - 0.07 * ramp(t, 4.5, 5.0), 0.90)
        return _on(t, _fall(p, t, 5.0, 0.10), False, touch=t < 5.0)
    return run(f, duration)


def on_never_release(duration=20.0):
    """一直不松手 → 超时；标签 still_holding。"""
    return run(lambda t: _on(t, _carry(t, ON_START, ON_ABOVE, ON_REST)[0], True), duration)


def on_crush_other(duration=10.0):
    """下放时压到旁边商品……这里用被放物体自身受力 100 N 近似 → damage；标签 crushed_other。"""
    def f(t):
        p, held = _carry(t, ON_START, ON_ABOVE, ON_REST)
        return _on(t, p, held, force={OBJ: GRIP_N + 100.0} if 3.3 <= t <= 3.5 else {})
    return run(f, duration)


# ======================= PLACE.AT =======================
# 排面位置标记 slot_03：中心 (0.6, 0, 1.10)，朝向 180°（正面朝 -x，即朝外）。
AT_OBJ, SLOT, AT_NB = "sauce_01", "slot_03", "slot_04_item"
SLOT_POS, SLOT_Q = (0.60, 0.0, 1.10), quat_about_z(180)
AT_NB_POS = (0.60, 0.10, 1.10)
AT_START, AT_ABOVE = (0.30, -0.3, 1.30), (0.60, 0.0, 1.15)


def _at(t, p, held, q=SLOT_Q, nb_q=Q0):
    return W(t, {AT_OBJ: (p, BOTTLE_HALF, q), SLOT: (SLOT_POS, (0.01, 0.01, 0.01), SLOT_Q),
                 AT_NB: (AT_NB_POS, BOTTLE_HALF, nb_q)},
             {"right": (held, {AT_OBJ} if held else set())})


def at_success(duration=10.0):
    return run(lambda t: _at(t, *_carry(t, AT_START, AT_ABOVE, SLOT_POS)), duration)


def at_offset(duration=25.0):
    """放偏 4 cm → 超时；标签 position_off。"""
    rest = (SLOT_POS[0], SLOT_POS[1] + 0.04, SLOT_POS[2])
    return run(lambda t: _at(t, *_carry(t, AT_START, rest[:2] + (1.15,), rest)), duration)


def at_reversed(duration=25.0):
    """位置对，但正面朝里（朝向差 180°）→ 超时；标签 facing_wrong。"""
    return run(lambda t: _at(t, *_carry(t, AT_START, AT_ABOVE, SLOT_POS), q=Q0), duration)


def at_knock_neighbor(duration=10.0):
    """塞进去时把邻位商品挤倒 → knock_over；标签 neighbor_knocked。"""
    def f(t):
        p, held = _carry(t, AT_START, AT_ABOVE, SLOT_POS)
        return _at(t, p, held, nb_q=quat_about_x(75) if t >= 3.0 else Q0)
    return run(f, duration)


# ======================= PLACE.STACK =======================
# 下方物体顶面 z = 0.90（借 CRUSHABLE 的承压上限做“压变形”反例），上方纸盒放上去。
UP, LOW = "box_up", CRUSHABLE
BOX_HALF = (0.10, 0.10, 0.05)
LOW_POS = (0.5, 0.0, 0.85)
ST_START, ST_ABOVE, ST_REST = (0.5, -0.5, 1.20), (0.5, 0.0, 1.00), (0.5, 0.0, 0.95)


def _stack(t, p, held, low_q=Q0, force=None):
    return W(t, {UP: (p, BOX_HALF, Q0), LOW: (LOW_POS, BOX_HALF, low_q)},
             {"right": (held, {UP} if held else set())}, contact_force=force or {})


def stack_success(duration=10.0):
    return run(lambda t: _stack(t, *_carry(t, ST_START, ST_ABOVE, ST_REST)), duration)


def stack_off_center(duration=25.0):
    """叠上了但偏 5 cm → 超时；标签 off_center。"""
    rest = (0.5, 0.05, 0.95)
    return run(lambda t: _stack(t, *_carry(t, ST_START, rest[:2] + (1.0,), rest)), duration)


def stack_collapse(duration=10.0):
    """松手 1 s 后下面那件歪倒，整堆塌了 → knock_over；标签 pile_collapsed。"""
    return run(lambda t: _stack(t, *_carry(t, ST_START, ST_ABOVE, ST_REST),
                                low_q=quat_about_x(40) if t >= 5.0 else Q0), duration)


def stack_crush(duration=10.0):
    """放得太重，下方软包装（没被夹着）受力 100 N > 60 N → damage；标签 crushed_below。"""
    return run(lambda t: _stack(t, *_carry(t, ST_START, ST_ABOVE, ST_REST),
                                force={LOW: 100.0} if 3.4 <= t <= 3.6 else {}), duration)


# ======================= PLACE.HANG =======================
HG_OBJ, HG_HOOK, HG_OTHER = "hang_snack_01", "hook_01", "hook_02"
HG_HALF = (0.01, 0.06, 0.09)
HG_START, HG_ABOVE, HG_REST = (0.20, -0.3, 1.30), (0.30, 0.0, 1.30), (0.40, 0.0, 1.30)


def _hang(t, p, held, hung_on=None, hung_t=3.5):
    hung = {HG_OBJ: hung_on} if hung_on and t >= hung_t else {}
    return W(t, {HG_OBJ: (p, HG_HALF, Q0)}, {"right": (held, {HG_OBJ} if held else set())}, hung=hung)


def hang_success(duration=10.0):
    return run(lambda t: _hang(t, *_carry(t, HG_START, HG_ABOVE, HG_REST), hung_on=HG_HOOK), duration)


def hang_wrong_hook(duration=25.0):
    """挂到了相邻挂钩 → 超时；标签 wrong_hook。"""
    return run(lambda t: _hang(t, *_carry(t, HG_START, HG_ABOVE, HG_REST), hung_on=HG_OTHER), duration)


def hang_tip_drop(duration=10.0):
    """挂在钩尖上，松手就掉到地上 → drop_outside；标签 fell_after_release。"""
    def f(t):
        p, held = _carry(t, HG_START, HG_ABOVE, HG_REST)
        if t >= 4.0:
            p = _fall(HG_REST, t, 4.0, HG_HALF[2])
        return _hang(t, p, held)
    return run(f, duration)


def hang_hole_missed(duration=25.0):
    """挂孔一直对不上钩杆，还抓在手里 → 超时；标签 hole_missed。"""
    return run(lambda t: _hang(t, _carry(t, HG_START, HG_ABOVE, HG_REST)[0], True), duration)


T, F = True, False
ATOMS = {
    "PLACE.ON": (
        {"obj": OBJ, "surface": COUNTER},
        {f.__name__: f for f in [on_success, on_midair_drop, on_edge_fall, on_never_release, on_crush_other]},
        {
            "on_success": (T, "success", set(), set()),
            "on_midair_drop": (F, "violation:damage", {"released_midair", "crushed_other"}, {"fell_off_edge"}),
            "on_edge_fall": (F, "violation:drop_outside", {"fell_off_edge"}, {"released_midair"}),
            "on_never_release": (F, "timeout", {"still_holding"}, {"released_midair", "fell_off_edge"}),
            "on_crush_other": (F, "violation:damage", {"crushed_other"}, {"released_midair"}),
        }),
    "PLACE.AT": (
        {"obj": AT_OBJ, "slot": SLOT},
        {f.__name__: f for f in [at_success, at_offset, at_reversed, at_knock_neighbor]},
        {
            "at_success": (T, "success", set(), set()),
            "at_offset": (F, "timeout", {"position_off"}, {"facing_wrong"}),
            "at_reversed": (F, "timeout", {"facing_wrong"}, {"position_off"}),
            "at_knock_neighbor": (F, "violation:knock_over", {"neighbor_knocked"}, set()),
        }),
    "PLACE.STACK": (
        {"obj": UP, "below": LOW},
        {f.__name__: f for f in [stack_success, stack_off_center, stack_collapse, stack_crush]},
        {
            "stack_success": (T, "success", set(), set()),
            "stack_off_center": (F, "timeout", {"off_center"}, {"pile_collapsed"}),
            "stack_collapse": (F, "violation:knock_over", {"pile_collapsed"}, set()),
            "stack_crush": (F, "violation:damage", {"crushed_below"}, set()),
        }),
    "PLACE.HANG": (
        {"obj": HG_OBJ, "hook": HG_HOOK},
        {f.__name__: f for f in [hang_success, hang_wrong_hook, hang_tip_drop, hang_hole_missed]},
        {
            "hang_success": (T, "success", set(), set()),
            "hang_wrong_hook": (F, "timeout", {"wrong_hook"}, {"fell_after_release"}),
            "hang_tip_drop": (F, "violation:drop_outside", {"fell_after_release"}, {"wrong_hook"}),
            "hang_hole_missed": (F, "timeout", {"hole_missed"}, {"wrong_hook"}),
        }),
}
