"""PLACE.IN 的合成轨迹，用来在没有仿真和资产时验证判定逻辑（方案“上线前验证 · 反例”）。

场景：手提袋放在原点附近，右手拿着饮料瓶从旁边移过来放进去；旁边有一件无关商品。
每个函数返回按 judge_hz 采样的 WorldState 列表。
"""
from __future__ import annotations

from typing import Callable, Dict, List, Optional

from ..state import AABB, GripperState, ObjState, WorldState, quat_about_x
from ._common import GRIP_N, HZ, lerp, run

BOTTLE = "benchmark_beverage_bottle_30ff7c5c"
BAG = "benchmark_handbag_61ef6eb2"
OTHER = "shelf_item_001"

BOTTLE_HALF = (0.03, 0.03, 0.10)
BAG_CENTER, BAG_HALF = (0.5, 0.0, 0.15), (0.17, 0.17, 0.15)   # 包围盒 z ∈ [0, 0.30]；腔体按契约缩 10%
OTHER_POS = (0.9, 0.3, 0.10)


_lerp = lerp


def _state(t, bottle_pos, held, bottle_q=(1, 0, 0, 0), bag_q=(1, 0, 0, 0), other_pos=OTHER_POS,
           other_q=(1, 0, 0, 0), touch_bag=False, force: Optional[Dict[str, float]] = None) -> WorldState:
    objs = {
        BOTTLE: ObjState(bottle_pos, AABB.around(bottle_pos, BOTTLE_HALF), bottle_q),
        BAG: ObjState(BAG_CENTER, AABB.around(BAG_CENTER, BAG_HALF), bag_q),
        OTHER: ObjState(other_pos, AABB.around(other_pos, (0.04, 0.04, 0.10)), other_q),
    }
    return WorldState(
        t=round(t, 4), objects=objs,
        grippers={"right": GripperState(closed=held, contacts={BOTTLE} if held else set()),
                  "left": GripperState(closed=False)},
        contacts={frozenset((BOTTLE, BAG))} if touch_bag else set(),
        contact_force=force or {},
    )


START = (0.5, -0.45, 0.50)
ABOVE = (0.5, 0.0, 0.45)
REST_IN = (0.5, 0.0, 0.13)          # 瓶底贴近腔体底部
REST_RIM = (0.66, 0.0, 0.40)        # 搭在袋口边沿上


def _place(t, release_t=4.5, rest=REST_IN):
    """0–2.5 s 平移到容器上方，2.5–4.0 s 下放，4.5 s 松手。"""
    if t < 2.5:
        p = _lerp(START, ABOVE, t / 2.5)
    else:
        p = _lerp(ABOVE, rest, (t - 2.5) / 1.5)
    return p, t < release_t




def success(duration=12.0):
    def f(t):
        p, held = _place(t)
        return _state(t, p, held, touch_bag=not held)
    return run(f, duration)


def contact_flicker(duration=12.0):
    """放好后某一帧接触 / 位姿抖一下（< 0.1 s），不应打断保持计时。"""
    def f(t):
        p, held = _place(t)
        if abs(t - 5.5) < 1e-6:                     # 保持期间单帧被“读成”还在手里
            return _state(t, p, True, touch_bag=True)
        return _state(t, p, held, touch_bag=not held)
    return run(f, duration)


def slides_after_release(duration=15.0):
    """松手后瓶子在袋里慢慢滑了 1.5 cm（4.5–5.5 s）：保持期间位移超过 1 cm，保持段重新计时，最终仍成功但更晚。"""
    def f(t):
        p, held = _place(t)
        if t > 4.5:
            dx = 0.015 * min(1.0, t - 4.5)
            p = (p[0] + dx, p[1], p[2])
        return _state(t, p, held, touch_bag=not held)
    return run(f, duration)


def never_release(duration=20.0):
    """一直攥着不放 → 超时；失败标签 still_holding。"""
    def f(t):
        p, _ = _place(t)
        return _state(t, p, True)
    return run(f, duration)


def on_rim(duration=20.0):
    """松手后搭在袋口边沿 → 超时；失败标签 on_rim。"""
    def f(t):
        p, held = _place(t, rest=REST_RIM)
        return _state(t, p, held, touch_bag=not held)
    return run(f, duration)


def drop_outside(duration=12.0):
    """还没到袋子上方就松手，掉到地上 → 违规 drop_outside。"""
    def f(t):
        if t < 1.5:
            return _state(t, _lerp(START, ABOVE, t / 2.5), True)
        z = max(BOTTLE_HALF[2], 0.38 - 4.9 * (t - 1.5) ** 2)
        return _state(t, (0.5, -0.18, z), False)
    return run(f, duration)


def knock_neighbor(duration=12.0):
    """路过时碰倒旁边的商品 → 违规 knock_over。"""
    def f(t):
        p, held = _place(t)
        q = quat_about_x(80) if t >= 1.0 else (1, 0, 0, 0)
        return _state(t, p, held, touch_bag=not held, other_q=q)
    return run(f, duration)


def knock_container(duration=12.0):
    """把袋子撞倒 → 违规 knock_over，失败标签 container_knocked。"""
    def f(t):
        p, held = _place(t)
        q = quat_about_x(70) if t >= 4.0 else (1, 0, 0, 0)
        return _state(t, p, held, touch_bag=not held, bag_q=q)
    return run(f, duration)


def crush(duration=12.0):
    """下放时用力过猛，瓶子比正常夹持多受 120 N，超过额外力上限（契约里 60 N）→ 违规 damage。"""
    def f(t):
        p, held = _place(t)
        force = {BOTTLE: GRIP_N + 120.0} if 4.0 <= t <= 4.2 else {}
        return _state(t, p, held, touch_bag=not held, force=force)
    return run(f, duration)


def transient(duration=20.0):
    """放好 1 秒后又拿出来 → 瞬时成功，判失败。"""
    def f(t):
        if t < 5.5:
            p, held = _place(t)
            return _state(t, p, held, touch_bag=not held)
        return _state(t, _lerp(REST_IN, ABOVE, (t - 5.5) / 1.0), True)
    return run(f, duration)


def late(duration=30.0):
    """磨蹭到 12 s 才开始放，16.5 s 才松手，保持段起点超过 t_max=15 s → 超时。"""
    def f(t):
        p, held = _place(max(0.0, t - 12.0))
        return _state(t, p, held, touch_bag=not held)
    return run(f, duration)


BINDINGS = {"obj": BOTTLE, "container": BAG}

ALL = {f.__name__: f for f in [success, contact_flicker, slides_after_release, never_release, on_rim, drop_outside,
                               knock_neighbor, knock_container, crush, transient, late]}


T, F = True, False
# 场景 → (是否成功, 结束原因, 必须出现的标签, 不许出现的标签)
EXPECT = {
    "success": (T, "success", set(), set()),
    "contact_flicker": (T, "success", set(), set()),
    "slides_after_release": (T, "success", set(), set()),
    "never_release": (F, "timeout", {"still_holding"}, {"on_rim"}),
    "on_rim": (F, "timeout", {"on_rim"}, {"still_holding"}),
    "drop_outside": (F, "violation:drop_outside", set(), set()),
    "knock_neighbor": (F, "violation:knock_over", set(), {"container_knocked", "still_holding"}),
    "knock_container": (F, "violation:knock_over", {"container_knocked"}, {"still_holding"}),
    "crush": (F, "violation:damage", {"crushed_items"}, set()),
    "transient": (F, "timeout", set(), set()),
    "late": (F, "timeout", set(), set()),
}

ATOMS = {"PLACE.IN": (BINDINGS, ALL, EXPECT)}
