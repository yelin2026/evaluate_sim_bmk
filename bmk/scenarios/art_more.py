"""ART.HINGE.CLOSE / ART.SLIDE / ART.BUTTON / ART.KNOB 的合成轨迹（反例测试用）。

关节值单位：旋转门、旋钮为度，滑动盖为米。手接触设备时，夹爪 contacts 里写 "<设备>.<部位>"。
"""
from __future__ import annotations

from typing import Dict, Iterable, Optional, Set

from ..state import AABB, GripperState, ObjState, WorldState, quat_about_x
from ._common import lerp, ramp, run

T, F = True, False


def _world(t, objects: Dict[str, ObjState], joints: Dict[str, float], contacts: Iterable[str] = (),
           closed: Optional[bool] = None, presses: Optional[Dict[str, int]] = None,
           latched: Optional[Set[str]] = None, force: Optional[Dict[str, float]] = None) -> WorldState:
    contacts = set(contacts)
    return WorldState(
        t=round(t, 4), objects=objects,
        grippers={"right": GripperState(closed=bool(contacts) if closed is None else closed, contacts=contacts),
                  "left": GripperState(closed=False)},
        joints=joints, presses=presses or {}, latched=latched or set(), contact_force=force or {},
    )


def _box(pos, half, q=(1, 0, 0, 0)):
    return ObjState(pos, AABB.around(pos, half), q)


# ---------------- ART.HINGE.CLOSE ----------------
# 复用替身冰箱 benchmark_door_002；门架上放着契约里的饮料瓶（契约里额外力上限 60 N，可测“夹到商品”）
FRIDGE = "benchmark_door_002"
DOOR = f"{FRIDGE}.door"
HANDLE = f"{FRIDGE}.handle"
BOTTLE = "benchmark_beverage_bottle_30ff7c5c"


def _fridge_objs(bottle_q=(1, 0, 0, 0)):
    return {FRIDGE: _box((1.0, 0.0, 0.9), (0.35, 0.35, 0.9)),
            BOTTLE: _box((0.8, 0.25, 1.2), (0.03, 0.03, 0.1), bottle_q)}


def _close(t, end_deg=0.0, release_t=3.5):
    """0.5 s 握把手，0.5–3 s 从 60° 推到 end_deg，release_t 松手。"""
    deg = 60.0 + (end_deg - 60.0) * ramp(t, 0.5, 3.0)
    return deg, (HANDLE,) if 0.5 <= t < release_t else ()


def close_success(duration=8.0):
    return run(lambda t: _world(t, _fridge_objs(), {DOOR: _close(t)[0]}, _close(t)[1]), duration)


def close_latched(duration=8.0):
    """门角停在 4°（> 3°）但门锁信号为已锁（微波炉类）→ 成功。"""
    def f(t):
        deg, c = _close(t, end_deg=4.0)
        return _world(t, _fridge_objs(), {DOOR: deg}, c, latched={DOOR} if t >= 3.0 else set())
    return run(f, duration)


def close_not_closed(duration=25.0):
    """推到 10° 就松手 → 超时；标签 not_closed。"""
    return run(lambda t: _world(t, _fridge_objs(), {DOOR: _close(t, 10.0)[0]}, _close(t, 10.0)[1]), duration)


def close_bounced(duration=25.0):
    """关到位后用力过猛又弹开到 12° → 超时；标签 bounced_open。"""
    def f(t):
        deg, c = _close(t)
        if t >= 3.5:
            deg = 12.0 * ramp(t, 3.5, 3.8)
        return _world(t, _fridge_objs(), {DOOR: deg}, c)
    return run(f, duration)


def close_pinch(duration=8.0):
    """门夹到门架上的瓶子，没被夹着、接触力 120 N 超过 60 N 上限 → 违规 damage；标签 pinched_item。"""
    def f(t):
        deg, c = _close(t)
        return _world(t, _fridge_objs(), {DOOR: deg}, c, force={BOTTLE: 120.0} if 2.0 <= t <= 2.2 else {})
    return run(f, duration)


def close_holds(duration=25.0):
    """关上后手一直按在门上 → 超时；标签 still_touching。"""
    return run(lambda t: _world(t, _fridge_objs(), {DOOR: _close(t)[0]}, (HANDLE,) if t >= 0.5 else ()), duration)


def close_knock(duration=8.0):
    """关门时把门架上的瓶子碰倒 → 违规 knock_over。"""
    def f(t):
        deg, c = _close(t)
        return _world(t, _fridge_objs(quat_about_x(80) if t >= 2.0 else (1, 0, 0, 0)), {DOOR: deg}, c)
    return run(f, duration)


CLOSE_ALL = {f.__name__: f for f in [close_success, close_latched, close_not_closed, close_bounced,
                                     close_pinch, close_holds, close_knock]}
CLOSE_EXPECT = {
    "close_success": (T, "success", set(), set()),
    "close_latched": (T, "success", set(), set()),
    "close_not_closed": (F, "timeout", {"not_closed"}, {"bounced_open", "still_touching"}),
    "close_bounced": (F, "timeout", {"bounced_open"}, {"still_touching"}),
    "close_pinch": (F, "violation:damage", {"pinched_item"}, set()),
    "close_holds": (F, "timeout", {"still_touching"}, {"not_closed"}),
    "close_knock": (F, "violation:knock_over", set(), {"pinched_item"}),
}


# ---------------- ART.SLIDE（方向 = 打开） ----------------
LID = "freezer_lid_01"
SLIDE = f"{LID}.slide"
ICE = "ice_cream_01"                      # 最大水平尺寸 0.16 m → 开口需 ≥ 0.26 m


def _freezer():
    return {LID: _box((0.6, 0.0, 0.85), (0.5, 0.35, 0.02)),
            ICE: _box((0.6, 0.1, 0.6), (0.08, 0.05, 0.04))}


def _slide(t, end_m, release_t=4.5):
    return end_m * ramp(t, 1.0, 4.0), (f"{LID}.handle",) if 1.0 <= t < release_t else ()


def slide_success(duration=8.0):
    return run(lambda t: _world(t, _freezer(), {SLIDE: _slide(t, 0.35)[0]}, _slide(t, 0.35)[1]), duration)


def slide_narrow(duration=25.0):
    """只推开 0.18 m（< 0.26 m）→ 超时；标签 insufficient_width。"""
    return run(lambda t: _world(t, _freezer(), {SLIDE: _slide(t, 0.18)[0]}, _slide(t, 0.18)[1]), duration)


def slide_stuck(duration=25.0):
    """手在玻璃盖上打滑，盖子几乎没动 → 超时；标签 not_moved。"""
    return run(lambda t: _world(t, _freezer(), {SLIDE: 0.005}, (f"{LID}.glass",) if 1.0 <= t < 5.0 else ()),
               duration)


def slide_holds(duration=25.0):
    """推开够宽但手一直不离开盖子 → 超时，没有被误判为宽度不够。"""
    return run(lambda t: _world(t, _freezer(), {SLIDE: _slide(t, 0.35)[0]}, (f"{LID}.handle",) if t >= 1 else ()),
               duration)


SLIDE_ALL = {f.__name__: f for f in [slide_success, slide_narrow, slide_stuck, slide_holds]}
SLIDE_EXPECT = {
    "slide_success": (T, "success", set(), set()),
    "slide_narrow": (F, "timeout", {"insufficient_width"}, {"not_moved", "not_closed"}),
    "slide_stuck": (F, "timeout", {"not_moved"}, {"insufficient_width"}),
    "slide_holds": (F, "timeout", set(), {"insufficient_width", "not_moved", "not_closed"}),
}


# ---------------- ART.BUTTON（目标：启动键） ----------------
MW = "microwave_01"


def _mw():
    return {MW: _box((0.6, 0.0, 1.0), (0.25, 0.2, 0.15))}


def _press(t, events, touch=None):
    """events: [(时刻, 按钮)]；每次按压前后 0.2 s 手指接触该按钮。"""
    presses: Dict[str, int] = {}
    contact = ()
    for te, b in events:
        if t >= te:
            presses[f"{MW}.{b}"] = presses.get(f"{MW}.{b}", 0) + 1
        if te - 0.2 <= t < te + 0.2:
            contact = (f"{MW}.{b}",)
    if touch and touch[0] <= t < touch[1]:
        contact = (f"{MW}.start",)
    return _world(t, _mw(), {}, contact, presses=presses)


def button_success(duration=6.0):
    return run(lambda t: _press(t, [(2.0, "start")]), duration)


def button_wrong(duration=6.0):
    """按成了数字键 3 → 提前失败 fail:wrong_key。"""
    return run(lambda t: _press(t, [(2.0, "num_3")]), duration)


def button_weak(duration=12.0):
    """手指按在启动键上但力不够，没触发 → 超时；标签 not_triggered。"""
    return run(lambda t: _press(t, [], touch=(1.5, 2.5)), duration)


def button_double(duration=12.0):
    """启动键 0.6 s 内触发两次 → 保持期间被打断，超时；标签 repeated。"""
    return run(lambda t: _press(t, [(2.0, "start"), (2.6, "start")]), duration)


BUTTON_ALL = {f.__name__: f for f in [button_success, button_wrong, button_weak, button_double]}
BUTTON_EXPECT = {
    "button_success": (T, "success", set(), set()),
    "button_wrong": (F, "fail:wrong_key", {"wrong_key"}, {"repeated"}),
    "button_weak": (F, "timeout", {"not_triggered"}, {"wrong_key", "repeated"}),
    "button_double": (F, "timeout", {"repeated"}, {"wrong_key", "not_triggered"}),
}


# ---------------- ART.KNOB（目标 90°，第 0 档每格 30°） ----------------
KNOB = f"{MW}.knob"


def _turn(t, end_deg, release_t=3.5, path=None):
    deg = path(t) if path else end_deg * ramp(t, 1.0, 3.0)
    return _world(t, _mw(), {KNOB: deg}, (KNOB,) if 1.0 <= t < release_t else ())


def knob_success(duration=8.0):
    return run(lambda t: _turn(t, 100.0), duration)


def knob_overshoot(duration=20.0):
    """拧到 150°（目标 90° ± 30°）→ 超时；标签 passed_target。"""
    return run(lambda t: _turn(t, 150.0), duration)


def knob_wrong_way(duration=20.0):
    """往反方向拧到 −60° → 超时；标签 wrong_direction。"""
    return run(lambda t: _turn(t, -60.0), duration)


def knob_slip(duration=20.0):
    """拧到 20° 时手指在旋钮上打滑（夹爪闭着却丢了接触）→ 超时；标签 finger_slip。"""
    def f(t):
        if t < 1.7:
            return _turn(t, 60.0)
        return _world(t, _mw(), {KNOB: 20.0}, (), closed=t < 3.0)
    return run(f, duration)


KNOB_ALL = {f.__name__: f for f in [knob_success, knob_overshoot, knob_wrong_way, knob_slip]}
KNOB_EXPECT = {
    "knob_success": (T, "success", set(), set()),
    "knob_overshoot": (F, "timeout", {"passed_target"}, {"wrong_direction"}),
    "knob_wrong_way": (F, "timeout", {"wrong_direction"}, {"passed_target"}),
    "knob_slip": (F, "timeout", {"finger_slip"}, {"passed_target", "wrong_direction"}),
}


ATOMS = {
    "ART.HINGE.CLOSE": ({"appliance": FRIDGE}, CLOSE_ALL, CLOSE_EXPECT),
    "ART.SLIDE": ({"lid": LID, "product": ICE, "direction": "open"}, SLIDE_ALL, SLIDE_EXPECT),
    "ART.BUTTON": ({"device": MW, "button": "start"}, BUTTON_ALL, BUTTON_EXPECT),
    "ART.KNOB": ({"device": MW, "target_deg": 90}, KNOB_ALL, KNOB_EXPECT),
}
