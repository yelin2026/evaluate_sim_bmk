"""DEF.OPEN / DEF.HOLD / DEF.LIFT 的合成轨迹（反例测试用）。

袋子 bag_01 放在收银台上（台面 z = 0.80）。袋口面积 mouth_area 由适配层按袋口轮廓投影算出（m²）。
DEF.LIFT 里袋子腔体 "bag_01.cavity" 由引擎随袋子一起给出（WorldState.parts）。
"""
from __future__ import annotations

from typing import Dict, Optional

from ..state import AABB, GripperState, ObjState, WorldState
from ._common import lerp, ramp, run

T, F = True, False

BAG = "bag_01"
PRODUCT = "bottle_01"           # 最大截面 0.06 × 0.20 = 0.012 m² → DEF.OPEN 需要袋口 ≥ 0.018 m²
COUNTER_Z = 0.80
BAG_HALF = (0.15, 0.10, 0.18)


def _box(pos, half):
    return ObjState(pos, AABB.around(pos, half))


def _bag_world(t, mouth: float, bag_pos=None, contacts=(), closed=None, extra: Optional[Dict[str, ObjState]] = None,
               truth=None, parts=None, left_contacts=()):
    bag_pos = bag_pos or (0.5, 0.0, COUNTER_Z + BAG_HALF[2])
    objs = {BAG: _box(bag_pos, BAG_HALF), PRODUCT: _box((0.9, 0.3, COUNTER_Z + 0.10), (0.03, 0.03, 0.10))}
    objs.update(extra or {})
    contacts = set(contacts)
    return WorldState(
        t=round(t, 4), objects=objs,
        grippers={"right": GripperState(closed=bool(contacts) if closed is None else closed, contacts=contacts),
                  "left": GripperState(closed=bool(left_contacts), contacts=set(left_contacts))},
        mouth_area={BAG: mouth}, truth=truth or {}, parts=parts or {},
    )


# ---------------- DEF.OPEN ----------------
def _open(t, peak):
    return peak * ramp(t, 2.0, 6.0)


def open_success(duration=12.0):
    return run(lambda t: _bag_world(t, _open(t, 0.03), contacts=(f"{BAG}.rim",)), duration)


def open_partial(duration=35.0):
    """只撑开到 0.012 m²（目标 0.018）→ 超时；标签 partially_open。"""
    return run(lambda t: _bag_world(t, _open(t, 0.012), contacts=(f"{BAG}.rim",)), duration)


def open_fail(duration=35.0):
    """分不开袋口，面积一直接近 0 → 超时；标签 not_opened。"""
    return run(lambda t: _bag_world(t, 0.001, contacts=(f"{BAG}.rim",) if t > 2 else ()), duration)


def open_collapse(duration=35.0):
    """撑开后不到 3 s 袋口塌回 0.008 m² → 瞬时成功，超时；标签 partially_open。"""
    def f(t):
        a = _open(t, 0.03) if t < 6.0 else 0.008
        return _bag_world(t, a, contacts=(f"{BAG}.rim",))
    return run(f, duration)


OPEN_ALL = {f.__name__: f for f in [open_success, open_partial, open_fail, open_collapse]}
OPEN_EXPECT = {
    "open_success": (T, "success", set(), set()),
    "open_partial": (F, "timeout", {"partially_open"}, {"not_opened"}),
    "open_fail": (F, "timeout", {"not_opened"}, {"partially_open"}),
    "open_collapse": (F, "timeout", {"partially_open"}, {"not_opened"}),
}


# ---------------- DEF.HOLD（与 PLACE.IN 成对：放入在 8 s 完成） ----------------
def _hold(t, mouth=0.03, dx=0.0):
    pos = (0.5 + dx, 0.0, COUNTER_Z + BAG_HALF[2])
    return _bag_world(t, mouth, bag_pos=pos, left_contacts=(f"{BAG}.rim",),
                      truth={"partner_done": True} if t >= 8.0 else {})


def hold_success(duration=12.0):
    """袋口在 0.03 附近轻微波动（≥ 70%），放入完成 → 成功。"""
    return run(lambda t: _hold(t, mouth=0.03 - 0.006 * ramp(t, 3.0, 5.0)), duration)


def hold_collapse(duration=12.0):
    """5 s 时袋口塌到 0.015（< 0.021）→ 提前失败 fail:collapsed。"""
    return run(lambda t: _hold(t, mouth=0.015 if t >= 5.0 else 0.03), duration)


def hold_dragged(duration=12.0):
    """放入的商品把袋子带着平移 5 cm → 提前失败 fail:dragged。"""
    return run(lambda t: _hold(t, dx=0.05 * ramp(t, 4.0, 5.0)), duration)


def hold_never_done(duration=20.0):
    """配对的放入一直没完成，袋口一直撑着 → 超时，不贴塌口 / 移位标签。"""
    return run(lambda t: _bag_world(t, 0.03, left_contacts=(f"{BAG}.rim",)), duration)


HOLD_ALL = {f.__name__: f for f in [hold_success, hold_collapse, hold_dragged, hold_never_done]}
HOLD_EXPECT = {
    "hold_success": (T, "success", set(), set()),
    "hold_collapse": (F, "fail:collapsed", {"collapsed"}, {"dragged"}),
    "hold_dragged": (F, "fail:dragged", {"dragged"}, {"collapsed"}),
    "hold_never_done": (F, "timeout", set(), {"collapsed", "dragged"}),
}


# ---------------- DEF.LIFT ----------------
ITEMS = ["bag_item_1", "bag_item_2"]
ITEM_OFFSETS = [(-0.06, 0.0), (0.06, 0.0)]
HANDLE = f"{BAG}.handle"


def _lift(t, lift_m, spill_t=None, slip_t=None):
    """1–2 s 把袋子提高 lift_m；袋里两件商品随袋移动。spill_t 后第二件撒到台面外的地上。"""
    z = COUNTER_Z + BAG_HALF[2] + lift_m * ramp(t, 1.0, 2.0)
    held = t >= 0.8
    contacts, closed = ((HANDLE,), None) if held else ((), None)
    if slip_t is not None and t >= slip_t:
        z = COUNTER_Z + BAG_HALF[2]                       # 提手滑脱，袋子落回台面
        contacts, closed = (), t < slip_t + 0.8           # 夹爪闭着丢了接触，0.8 s 后张开
    bag_pos = (0.5, 0.0, z)
    bag_box = AABB.around(bag_pos, BAG_HALF)
    cavity = bag_box.shrink(0.85)
    extra = {}
    for i, (iid, (ox, oy)) in enumerate(zip(ITEMS, ITEM_OFFSETS)):
        p = (0.5 + ox, oy, cavity.lo[2] + 0.06)
        if spill_t is not None and t >= spill_t and i == 1:
            p = (0.8, 0.3, 0.05)
        extra[iid] = _box(p, (0.04, 0.04, 0.06))
    return _bag_world(t, 0.03, bag_pos=bag_pos, contacts=contacts, closed=closed, extra=extra,
                      parts={f"{BAG}.cavity": cavity})


def lift_success(duration=8.0):
    return run(lambda t: _lift(t, 0.15), duration)


def lift_spill(duration=8.0):
    """提到一半一件商品撒出来掉到地上 → 违规 knock_over；标签 spilled。"""
    return run(lambda t: _lift(t, 0.15, spill_t=1.8), duration)


def lift_slip(duration=20.0):
    """提起 0.3 s 后提手滑脱 → 超时；标签 handle_slipped。"""
    return run(lambda t: _lift(t, 0.15, slip_t=1.3), duration)


def lift_low(duration=20.0):
    """只提起 6 cm → 超时；标签 insufficient_lift。"""
    return run(lambda t: _lift(t, 0.06), duration)


LIFT_ALL = {f.__name__: f for f in [lift_success, lift_spill, lift_slip, lift_low]}
LIFT_EXPECT = {
    "lift_success": (T, "success", set(), set()),
    "lift_spill": (F, "violation:knock_over", {"spilled"}, set()),
    "lift_slip": (F, "timeout", {"handle_slipped"}, {"spilled", "insufficient_lift"}),
    "lift_low": (F, "timeout", {"insufficient_lift"}, {"handle_slipped", "spilled"}),
}


ATOMS = {
    "DEF.OPEN": ({"bag": BAG, "product": PRODUCT}, OPEN_ALL, OPEN_EXPECT),
    "DEF.HOLD": ({"bag": BAG}, HOLD_ALL, HOLD_EXPECT),
    "DEF.LIFT": ({"bag": BAG, "method": "both_handles"}, LIFT_ALL, LIFT_EXPECT),
}
