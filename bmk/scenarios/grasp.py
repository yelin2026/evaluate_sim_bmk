"""GRASP.OPEN / GRASP.CONSTRAINED 的合成轨迹（反例测试用）。

GRASP.OPEN：饮料瓶立在收银台上（台面 z = 0.80），旁边有一件商品。
  0–2 s 手伸过去，2 s 闭合，2–3 s 抬起 10 cm，之后保持。
GRASP.CONSTRAINED：瓶子在货架层里（层空间由引擎直接给出 shelf_01.cavity），
  2 s 抓住，2–3 s 抬 3 cm（净空所限），3–5 s 水平拉出 40 cm，5–6 s 再抬 5 cm。
"""
from __future__ import annotations

from typing import Dict, Optional, Set

from ..state import AABB, GripperState, ObjState, WorldState, quat_about_x
from ._common import GRIP_N, lerp as _lerp, run

BOTTLE = "benchmark_beverage_bottle_30ff7c5c"
NEIGHBOR = "shelf_item_002"
SHELF = "shelf_01"

HALF = (0.03, 0.03, 0.10)
COUNTER_Z = 0.80
ON_COUNTER = (0.5, 0.0, COUNTER_Z + HALF[2])
NEIGHBOR_POS = (0.5, 0.12, COUNTER_Z + 0.10)


def _s(t, bottle, contacts: Set[str], closed=True, neighbor=NEIGHBOR_POS, neighbor_q=(1, 0, 0, 0),
       force: Optional[Dict[str, float]] = None, impulse=0.0, parts=None, hand="right"):
    other = "left" if hand == "right" else "right"
    return WorldState(
        t=round(t, 4),
        objects={BOTTLE: ObjState(bottle, AABB.around(bottle, HALF)),
                 NEIGHBOR: ObjState(neighbor, AABB.around(neighbor, (0.04, 0.04, 0.10)), neighbor_q)},
        grippers={hand: GripperState(closed=closed, contacts=contacts), other: GripperState(closed=False)},
        contact_force=force or {}, robot_scene_impulse=impulse, parts=parts or {},
    )


def _up(cm):
    return (ON_COUNTER[0], ON_COUNTER[1], ON_COUNTER[2] + cm / 100)


def _pick(t, lift_cm=10.0):
    """返回 (瓶子位置, 是否抓着)。"""
    if t < 2.0:
        return ON_COUNTER, False
    return _up(lift_cm * min(1.0, t - 2.0)), True


# ---------------- GRASP.OPEN ----------------
def success(duration=10.0):
    def f(t):
        p, held = _pick(t)
        return _s(t, p, {BOTTLE} if held else set(), closed=held)
    return run(f, duration)


def wrong_hand(duration=20.0):
    """要求右手，实际用左手抓起 → 超时；标签 wrong_hand。"""
    def f(t):
        p, held = _pick(t)
        return _s(t, p, {BOTTLE} if held else set(), closed=held, hand="left")
    return run(f, duration)


def miss(duration=20.0):
    """夹爪闭合但没夹到东西 → 超时；标签 grasp_miss。"""
    return run(lambda t: _s(t, ON_COUNTER, set(), closed=t >= 2.0), duration)


def slip(duration=20.0):
    """抬起 1 s 后滑落回台面 → 超时；标签 slipped。"""
    def f(t):
        if t < 3.5:
            p, held = _pick(t)
            return _s(t, p, {BOTTLE} if held else set(), closed=held)
        return _s(t, ON_COUNTER, set())
    return run(f, duration)


def drop_to_floor(duration=10.0):
    """抬起后脱手掉到地上 → 违规 drop_outside。"""
    def f(t):
        if t < 3.5:
            p, held = _pick(t)
            return _s(t, p, {BOTTLE} if held else set(), closed=held)
        z = max(HALF[2], _up(10)[2] - 4.9 * (t - 3.5) ** 2)
        return _s(t, (0.5, -0.3, z), set())
    return run(f, duration)


def pushed_away(duration=20.0):
    """没抓住，把瓶子推开 6 cm → 超时；标签 pushed_away。"""
    def f(t):
        dx = 0.06 * min(1.0, max(0.0, t - 1.5))
        return _s(t, (ON_COUNTER[0] + dx, ON_COUNTER[1], ON_COUNTER[2]), set(), closed=False)
    return run(f, duration)


def low_lift(duration=20.0):
    """抓住了但只抬 3 cm → 超时；标签 insufficient_lift。"""
    def f(t):
        p, held = _pick(t, lift_cm=3.0)
        return _s(t, p, {BOTTLE} if held else set(), closed=held)
    return run(f, duration)


def squeeze(duration=10.0):
    """稳握 1 s（取到基准）后比正常夹持多用 80 N，超过 60 N 额外力上限 → 违规 damage；标签 crushed。"""
    def f(t):
        p, held = _pick(t)
        return _s(t, p, {BOTTLE} if held else set(), closed=held,
                  force={BOTTLE: GRIP_N + (80.0 if t >= 3.0 else 0.0)} if held else {})
    return run(f, duration)


def sim_grip(duration=10.0):
    """仿真夹爪的真实受力水平：夹住期间一直约 92–100 N（2026-11-20 Genie Sim 实测）→ 正常抓取，不算挤坏。"""
    def f(t):
        p, held = _pick(t)
        return _s(t, p, {BOTTLE} if held else set(), closed=held,
                  force={BOTTLE: GRIP_N + 8.5 * (int(t * 20) % 2)} if held else {})
    return run(f, duration)


def knock_neighbor(duration=10.0):
    """伸手时碰倒旁边商品 → 违规 knock_over。"""
    def f(t):
        p, held = _pick(t)
        q = quat_about_x(85) if t >= 1.5 else (1, 0, 0, 0)
        return _s(t, p, {BOTTLE} if held else set(), closed=held, neighbor_q=q)
    return run(f, duration)


OPEN_BINDINGS = {"obj": BOTTLE, "hand": "right"}
OPEN_ALL = {f.__name__: f for f in [success, wrong_hand, miss, slip, drop_to_floor, pushed_away,
                                    low_lift, squeeze, sim_grip, knock_neighbor]}


# ---------------- GRASP.CONSTRAINED ----------------
LAYER_Z = 1.00                                  # 层板面
IN_SHELF = (0.5, 0.0, LAYER_Z + HALF[2])
CAVITY = AABB((0.30, -0.40, LAYER_Z), (0.70, 0.40, LAYER_Z + 0.25))   # 层空间：x 为纵深，开口朝 -x
SHELF_PARTS = {f"{SHELF}.cavity": CAVITY}
SHELF_NEIGHBOR = (0.5, 0.10, LAYER_Z + 0.10)


def _pull(t, out_x=0.40, extra_lift=True):
    if t < 2.0:
        return IN_SHELF, False
    x, y, z = IN_SHELF
    z += 0.03 * min(1.0, t - 2.0)
    x -= out_x * min(1.0, max(0.0, (t - 3.0) / 2.0))
    if extra_lift:
        z += 0.05 * min(1.0, max(0.0, t - 5.0))
    return (x, y, z), True


def _c(t, p, held, **kw):
    kw.setdefault("neighbor", SHELF_NEIGHBOR)
    return _s(t, p, {BOTTLE} if held else set(), closed=held, parts=SHELF_PARTS, **kw)


def c_success(duration=12.0):
    return run(lambda t: _c(t, *_pull(t)), duration)


def c_stuck(duration=25.0):
    """只拉出一半就卡住 → 超时；标签 stuck_in_opening。"""
    return run(lambda t: _c(t, *_pull(t, out_x=0.20, extra_lift=False)), duration)


def c_hit_shelf(duration=12.0):
    """抬手时撞到上层板 → 违规 collision_scene；标签 hit_shelf。"""
    return run(lambda t: _c(t, *_pull(t), impulse=12.0 if 2.5 <= t <= 2.6 else 0.0), duration)


def c_drag_neighbor(duration=12.0):
    """把旁边那瓶一起带出 8 cm → push 在受限空间判失败；标签 dragged_neighbor。"""
    def f(t):
        p, held = _pull(t)
        nb = (SHELF_NEIGHBOR[0] - 0.08 * min(1.0, max(0.0, (t - 3.0) / 1.0)),) + SHELF_NEIGHBOR[1:]
        return _c(t, p, held, neighbor=nb)
    return run(f, duration)


CONSTRAINED_BINDINGS = {"obj": BOTTLE, "space": SHELF}
CONSTRAINED_ALL = {f.__name__: f for f in [c_success, c_stuck, c_hit_shelf, c_drag_neighbor]}


T, F = True, False
OPEN_EXPECT = {
    "success": (T, "success", set(), set()),
    "wrong_hand": (F, "timeout", {"wrong_hand"}, {"grasp_miss"}),
    "miss": (F, "timeout", {"grasp_miss"}, {"slipped", "pushed_away"}),
    "slip": (F, "timeout", {"slipped"}, {"grasp_miss", "pushed_away"}),
    "drop_to_floor": (F, "violation:drop_outside", {"slipped"}, {"pushed_away"}),
    "pushed_away": (F, "timeout", {"pushed_away"}, {"slipped"}),
    "low_lift": (F, "timeout", {"insufficient_lift"}, {"slipped"}),
    "squeeze": (F, "violation:damage", {"crushed"}, set()),
    "sim_grip": (T, "success", set(), set()),
    "knock_neighbor": (F, "violation:knock_over", set(), set()),
}
CONSTRAINED_EXPECT = {
    "c_success": (T, "success", set(), set()),
    "c_stuck": (F, "timeout", {"stuck_in_opening"}, {"grasp_miss"}),
    "c_hit_shelf": (F, "violation:collision_scene", {"hit_shelf"}, set()),
    "c_drag_neighbor": (F, "violation:push", {"dragged_neighbor"}, set()),
}

ATOMS = {
    "GRASP.OPEN": (OPEN_BINDINGS, OPEN_ALL, OPEN_EXPECT),
    "GRASP.CONSTRAINED": (CONSTRAINED_BINDINGS, CONSTRAINED_ALL, CONSTRAINED_EXPECT),
}
