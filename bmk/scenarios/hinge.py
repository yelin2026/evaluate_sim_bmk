"""ART.HINGE.OPEN 的合成轨迹（反例测试用）。

冰箱（替身 id 见资产契约），门关节 "<id>.door" 以度为单位，契约里 open_deg = 60。
门架上放着一瓶饮料。正常流程：1 s 握把手，1–5 s 拉到 80°，5.5 s 松手。
"""
from __future__ import annotations

from ..state import AABB, GripperState, ObjState, WorldState, quat_about_x
from ._common import run

FRIDGE = "benchmark_door_002"
DOOR = f"{FRIDGE}.door"
HANDLE = f"{FRIDGE}.handle"
RACK_ITEM = "door_rack_item_001"
FRIDGE_POS = (1.0, 0.0, 0.9)
RACK_POS = (0.75, 0.2, 1.2)


def _s(t, deg, contacts=(), fallen=False, rack_q=(1, 0, 0, 0), rack_pos=RACK_POS, closed=None):
    return WorldState(
        t=round(t, 4),
        objects={FRIDGE: ObjState(FRIDGE_POS, AABB.around(FRIDGE_POS, (0.35, 0.35, 0.9))),
                 RACK_ITEM: ObjState(rack_pos, AABB.around(rack_pos, (0.03, 0.03, 0.1)), rack_q)},
        grippers={"right": GripperState(closed=bool(contacts) if closed is None else closed, contacts=set(contacts)),
                  "left": GripperState(closed=False)},
        joints={DOOR: deg},
        robot_fallen=fallen,
    )


def _open(t, target=80.0, release_t=5.5, grip_until=None):
    deg = 0.0 if t < 1.0 else target * min(1.0, (t - 1.0) / 4.0)
    grip_until = release_t if grip_until is None else grip_until
    return deg, (HANDLE,) if 1.0 <= t < grip_until else ()


def success(duration=10.0):
    return run(lambda t: _s(t, *_open(t)), duration)


def insufficient(duration=35.0):
    """只拉到 45° 就松手 → 超时；标签 insufficient_opening。"""
    return run(lambda t: _s(t, *_open(t, target=45.0)), duration)


def bounce(duration=35.0):
    """拉到 70° 松手，磁吸让门在 0.6 s 内回弹到 30° → 超时；标签 door_bounced。"""
    def f(t):
        deg, c = _open(t, target=70.0)
        if t >= 5.5:
            deg = max(30.0, 70.0 - 70.0 * (t - 5.5))
        return _s(t, deg, c)
    return run(f, duration)


def handle_slip(duration=35.0):
    """拉到约 25° 时把手从闭着的夹爪里滑出，门回到 20° → 超时；标签 handle_slipped。"""
    def f(t):
        if t < 2.25:
            return _s(t, *_open(t))
        return _s(t, 20.0, (), closed=t < 3.0)   # 滑脱后 0.75 s 才张开夹爪
    return run(f, duration)


def holds_door(duration=35.0):
    """开到 80° 后一直用手扶着门 → 超时；标签 not_released。"""
    def f(t):
        deg, _ = _open(t)
        return _s(t, deg, (HANDLE,) if t < 5.5 else (DOOR,))
    return run(f, duration)


def robot_falls(duration=10.0):
    """双足拉门时失稳摔倒 → 违规 fallen；标签 robot_fell。"""
    return run(lambda t: _s(t, *_open(t), fallen=t >= 3.0), duration)


def rack_item_falls(duration=10.0):
    """开门太猛，门架上的饮料掉下来 → 违规 knock_over。"""
    def f(t):
        deg, c = _open(t)
        if t >= 3.0:
            return _s(t, deg, c, rack_q=quat_about_x(90), rack_pos=(0.6, 0.3, 0.03))
        return _s(t, deg, c)
    return run(f, duration)


BINDINGS = {"appliance": FRIDGE}
ALL = {f.__name__: f for f in [success, insufficient, bounce, handle_slip, holds_door,
                               robot_falls, rack_item_falls]}


T, F = True, False
EXPECT = {
    "success": (T, "success", set(), set()),
    "insufficient": (F, "timeout", {"insufficient_opening"}, {"handle_slipped", "door_bounced"}),
    "bounce": (F, "timeout", {"door_bounced"}, {"handle_slipped"}),
    "handle_slip": (F, "timeout", {"handle_slipped"}, {"door_bounced"}),
    "holds_door": (F, "timeout", {"not_released"}, {"insufficient_opening"}),
    "robot_falls": (F, "violation:fallen", {"robot_fell"}, set()),
    "rack_item_falls": (F, "violation:knock_over", set(), set()),
}

ATOMS = {"ART.HINGE.OPEN": (BINDINGS, ALL, EXPECT)}
