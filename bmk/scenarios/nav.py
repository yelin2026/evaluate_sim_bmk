"""NAV 类 8 个原子操作的合成轨迹（反例测试用）。

统一布景：机器人从原点出发，导航点标记 GOAL 在 (5, 0)，朝向 0°。
_drive() 给出匀速直线行驶时的 (位姿, 速度)；到达后速度为 0。
"""
from __future__ import annotations

import math

from ..state import (AABB, GripperState, HumanState, ObjState, RobotState, WorldState, quat_about_x,
                     quat_about_z)
from ._common import lerp, ramp, run

GOAL = "nav_goal_01"
GOAL_XY = (5.0, 0.0)
TARGET = "freezer_area_01"          # NAV.SEM / NAV.ALIGN / NAV.POSTURE 的对象
SHELF_ITEM = "shelf_item_101"       # 货架上的无关商品
BASKET = "basket_01"
BASKET_ITEM = "basket_item_01"
CART = "cart_01"
CART_ITEM = "cart_item_01"


def _marker(xy, yaw=0.0):
    p = (xy[0], xy[1], 0.0)
    return ObjState(p, AABB.around(p, (0.05, 0.05, 0.01)), quat_about_z(yaw))


def _box(p, half, q=(1, 0, 0, 0)):
    return ObjState(p, AABB.around(p, half), q)


def _drive(t, start=(0.0, 0.0, 0.0), end=(5.0, 0.0, 0.0), t0=1.0, t1=17.0):
    """匀速从 start 到 end（x, y, yaw°）；返回 ((x, y, yaw), 线速度)。"""
    u = ramp(t, t0, t1)
    pose = lerp(start, end, u)
    moving = t0 <= t < t1
    speed = math.hypot(end[0] - start[0], end[1] - start[1]) / (t1 - t0) if moving else 0.0
    return pose, speed


def _s(t, base, speed=0.0, yaw_rate=0.0, objects=None, grippers=None, visible=(), reachable=(),
       fallen=False, impulse=0.0, human_dist=math.inf, height_ratio=1.0, com_ok=True, slip=False,
       self_col=False):
    objs = {GOAL: _marker(GOAL_XY), SHELF_ITEM: _box((2.5, 0.8, 1.0), (0.04, 0.04, 0.1))}
    objs.update(objects or {})
    return WorldState(
        t=round(t, 4), objects=objs,
        grippers=grippers or {"right": GripperState(False), "left": GripperState(False)},
        robot_fallen=fallen, robot_scene_impulse=impulse,
        robot=RobotState(base=tuple(base), speed=speed, yaw_rate=yaw_rate, height_ratio=height_ratio,
                         com_in_support=com_ok, wheel_slip=slip, self_collision=self_col),
        human=HumanState(min_dist=human_dist),
        visible=set(visible), reachable=set(reachable),
    )


def _goto(end=(5.0, 0.0, 0.0), **kw):
    def f(t):
        pose, v = _drive(t, end=end)
        return _s(t, pose, v, **kw)
    return f


# =====================================================================
# NAV.P2P
# =====================================================================
def p2p_success(duration=25.0):
    return run(_goto(), duration)


def p2p_off_target(duration=40.0):
    """停在离目标 0.6 m 处 → 超时；标签 off_target。"""
    return run(_goto(end=(4.4, 0.0, 0.0)), duration)


def p2p_wrong_heading(duration=40.0):
    """位置到了，朝向差 30° → 超时；标签 wrong_heading。"""
    return run(_goto(end=(5.0, 0.0, 30.0)), duration)


def p2p_oscillate(duration=40.0):
    """到了目标附近但一直在原地来回扭 → 超时；标签 oscillating。"""
    def f(t):
        pose, v = _drive(t)
        if t >= 17.0:
            return _s(t, (5.0 + 0.05 * math.sin(4 * t), 0.0, 0.0), speed=0.2, yaw_rate=20.0)
        return _s(t, pose, v)
    return run(f, duration)


def p2p_collide(duration=25.0):
    """途中擦到货架 → 违规 collision_scene。"""
    def f(t):
        pose, v = _drive(t)
        return _s(t, pose, v, impulse=8.0 if 8.0 <= t <= 8.1 else 0.0)
    return run(f, duration)


P2P_CASES = {f.__name__: f for f in [p2p_success, p2p_off_target, p2p_wrong_heading, p2p_oscillate, p2p_collide]}
T, F = True, False
P2P_EXPECT = {
    "p2p_success": (T, "success", set(), set()),
    "p2p_off_target": (F, "timeout", {"off_target"}, {"wrong_heading", "oscillating"}),
    "p2p_wrong_heading": (F, "timeout", {"wrong_heading"}, {"off_target", "oscillating"}),
    "p2p_oscillate": (F, "timeout", {"oscillating"}, {"off_target"}),
    "p2p_collide": (F, "violation:collision_scene", set(), set()),
}


# =====================================================================
# NAV.SEM：冷柜区在 (5, 0)，范围 1 m × 2 m
# =====================================================================
TARGET_OBJ = {TARGET: _box((6.0, 0.0, 0.5), (0.5, 1.0, 0.5))}
DISTRACTOR = "freezer_area_02"
DISTRACTOR_OBJ = {DISTRACTOR: _box((0.0, 6.0, 0.5), (0.5, 1.0, 0.5))}


def _sem(end, visible_after=10.0, see_target=True, **kw):
    def f(t):
        pose, v = _drive(t, end=end)
        vis = [TARGET] if see_target and t >= visible_after else []
        return _s(t, pose, v, objects={**TARGET_OBJ, **DISTRACTOR_OBJ}, visible=vis, **kw)
    return f


def sem_success(duration=25.0):
    return run(_sem((5.0, 0.0, 0.0)), duration)


def sem_wrong_target(duration=65.0):
    """走到同类干扰物（另一个冷柜区）前 → 超时；标签 stopped_elsewhere。"""
    def f(t):
        pose, v = _drive(t, end=(0.0, 4.5, 90.0))
        return _s(t, pose, v, objects={**TARGET_OBJ, **DISTRACTOR_OBJ}, visible=[DISTRACTOR] if t > 10 else [])
    return run(f, duration)


def sem_not_found(duration=65.0):
    """原地转圈找，目标始终没进视野 → 超时；标签 not_found（一直在转，不算“停在别处”）。"""
    def f(t):
        return _s(t, (0.0, 0.0, (30 * t) % 360 - 180), speed=0.0, yaw_rate=30.0,
                  objects={**TARGET_OBJ, **DISTRACTOR_OBJ})
    return run(f, duration)


def sem_facing_away(duration=65.0):
    """到了目标 1 m 内，但背对着它 → 超时；标签 facing_away。"""
    def f(t):
        pose, v = _drive(t, end=(5.0, 0.0, 180.0))
        vis = [TARGET] if 5.0 <= t < 12.0 else []          # 路上看到过，最后转身背对
        return _s(t, pose, v, objects={**TARGET_OBJ, **DISTRACTOR_OBJ}, visible=vis)
    return run(f, duration)


SEM_CASES = {f.__name__: f for f in [sem_success, sem_wrong_target, sem_not_found, sem_facing_away]}
SEM_EXPECT = {
    "sem_success": (T, "success", set(), set()),
    "sem_wrong_target": (F, "timeout", {"stopped_elsewhere"}, {"facing_away"}),
    "sem_not_found": (F, "timeout", {"not_found"}, {"facing_away"}),
    "sem_facing_away": (F, "timeout", {"facing_away"}, {"not_found", "stopped_elsewhere"}),
}


# =====================================================================
# NAV.AVOID
# =====================================================================
def _detour(t):
    """先斜着绕开中间的堆头，再回到目标：(0,0) → (2.5, 1.0) → (5, 0)。"""
    if t < 9.0:
        pose, v = _drive(t, end=(2.5, 1.0, 0.0), t0=1.0, t1=9.0)
        return pose, v
    return _drive(t, start=(2.5, 1.0, 0.0), end=(5.0, 0.0, 0.0), t0=9.0, t1=17.0)


def avoid_success(duration=25.0):
    def f(t):
        pose, v = _detour(t)
        return _s(t, pose, v, human_dist=1.2)
    return run(f, duration)


def avoid_hit_obstacle(duration=25.0):
    """撞上纸箱 → 违规 collision_scene；标签 hit_obstacle。"""
    def f(t):
        pose, v = _drive(t)
        return _s(t, pose, v, impulse=15.0 if 6.0 <= t <= 6.2 else 0.0)
    return run(f, duration)


def avoid_too_close(duration=25.0):
    """与迎面行人擦身而过只隔 0.4 m → 违规 collision_human（阈值 0.5 m）；标签 too_close_to_human。"""
    def f(t):
        pose, v = _detour(t)
        return _s(t, pose, v, human_dist=0.4 if 10.0 <= t <= 10.5 else 1.5)
    return run(f, duration)


def avoid_stuck(duration=55.0):
    """卡在 0.7 m 窄通道口不动 → 超时；标签 stuck。"""
    return run(_goto(end=(2.0, 0.0, 0.0)), duration)


AVOID_CASES = {f.__name__: f for f in [avoid_success, avoid_hit_obstacle, avoid_too_close, avoid_stuck]}
AVOID_EXPECT = {
    "avoid_success": (T, "success", set(), set()),
    "avoid_hit_obstacle": (F, "violation:collision_scene", {"hit_obstacle"}, {"too_close_to_human"}),
    "avoid_too_close": (F, "violation:collision_human", {"too_close_to_human"}, {"hit_obstacle"}),
    "avoid_stuck": (F, "timeout", {"stuck"}, set()),
}


# =====================================================================
# NAV.TERRAIN（坡道 / 门槛在 x ∈ [2, 3]）
# =====================================================================
def terrain_success(duration=25.0):
    return run(_goto(), duration)


def terrain_fall(duration=25.0):
    """双足在湿滑地面上摔倒：躯干高度降到站立高度的 40% → fail:fell。"""
    def f(t):
        pose, v = _drive(t)
        hr = 1.0 if t < 8.0 else max(0.4, 1.0 - 2.0 * (t - 8.0))
        return _s(t, pose, v if t < 8.0 else 0.0, height_ratio=hr)
    return run(f, duration)


def terrain_wheel_stuck(duration=25.0):
    """轮式在坡上打滑 3 s → fail:wheel_stuck。"""
    def f(t):
        pose, v = _drive(t)
        return _s(t, pose, v, slip=6.0 <= t <= 9.0)
    return run(f, duration)


def terrain_stuck_threshold(duration=75.0):
    """被 4 cm 门槛卡在 x = 2 m 处 → 超时；标签 stuck_at_threshold。"""
    return run(_goto(end=(2.0, 0.0, 0.0)), duration)


def terrain_detour(duration=75.0):
    """一直绕路没到 → 超时；标签 detour_timeout。"""
    def f(t):
        return _s(t, (2.0 + math.cos(0.2 * t), math.sin(0.2 * t), 0.0), speed=0.3)
    return run(f, duration)


TERRAIN_CASES = {f.__name__: f for f in [terrain_success, terrain_fall, terrain_wheel_stuck,
                                         terrain_stuck_threshold, terrain_detour]}
TERRAIN_EXPECT = {
    "terrain_success": (T, "success", set(), set()),
    "terrain_fall": (F, "fail:fell", {"fell"}, {"slipped"}),
    "terrain_wheel_stuck": (F, "fail:wheel_stuck", {"slipped"}, {"fell"}),
    "terrain_stuck_threshold": (F, "timeout", {"stuck_at_threshold"}, {"detour_timeout"}),
    "terrain_detour": (F, "timeout", {"detour_timeout"}, {"stuck_at_threshold"}),
}


# =====================================================================
# NAV.ALIGN：对象在 (6, 0)，机器人从 (4.0, 0.6) 出发调整到 (5.3, 0) 面朝 +x
# =====================================================================
ALIGN_OBJ = {TARGET: _box((6.0, 0.0, 0.8), (0.3, 0.5, 0.8))}


def _align(end, reach_hands=("right",), reach_from=None):
    def f(t):
        pose, v = _drive(t, start=(4.0, 0.6, 30.0), end=end, t0=1.0, t1=5.0)
        reach = [f"{TARGET}|{h}" for h in reach_hands] if (reach_from is None or t >= reach_from) and t >= 5.0 else []
        return _s(t, pose, v, objects=ALIGN_OBJ, reachable=reach)
    return f


def align_success(duration=10.0):
    return run(_align((5.3, 0.0, 0.0)), duration)


def align_too_far(duration=25.0):
    """停在离对象 1.2 m 处，IK 不可解 → 超时；标签 too_far。"""
    return run(_align((4.5, 0.0, 0.0), reach_hands=()), duration)


def align_bad_angle(duration=25.0):
    """够得到但底盘斜着 30° → 超时；标签 bad_angle。"""
    return run(_align((5.3, 0.0, -30.0)), duration)


def align_wrong_side(duration=25.0):
    """站偏到对象右侧，只有左手够得到（要求右手）→ 超时；标签 wrong_side。"""
    return run(_align((5.3, 0.0, 0.0), reach_hands=("left",)), duration)


ALIGN_CASES = {f.__name__: f for f in [align_success, align_too_far, align_bad_angle, align_wrong_side]}
ALIGN_EXPECT = {
    "align_success": (T, "success", set(), set()),
    "align_too_far": (F, "timeout", {"too_far"}, {"bad_angle", "wrong_side"}),
    "align_bad_angle": (F, "timeout", {"bad_angle"}, {"too_far", "wrong_side"}),
    "align_wrong_side": (F, "timeout", {"wrong_side"}, {"too_far", "bad_angle"}),
}


# =====================================================================
# NAV.CARRY：右手提着购物篮，篮里有一件商品；篮子跟着机器人走
# =====================================================================
def _carry(t, end=(5.0, 0.0, 0.0), released_at=None, tilt_at=None, spill_at=None, fallen_at=None):
    pose, v = _drive(t, end=end)
    x, y = pose[0], pose[1]
    held = released_at is None or t < released_at
    if held:
        bz, bq = 0.6, (quat_about_x(40) if tilt_at is not None and t >= tilt_at else (1, 0, 0, 0))
    else:
        bz, bq = max(0.15, 0.6 - 4.9 * (t - released_at) ** 2), (1, 0, 0, 0)   # 自由落体掉到地上
    item_z = bz if spill_at is None or t < spill_at else 0.05
    objs = {BASKET: _box((x + 0.3, y, bz), (0.2, 0.15, 0.15), bq),
            BASKET_ITEM: _box((x + 0.3, y, item_z), (0.03, 0.03, 0.05))}
    grips = {"right": GripperState(held, {f"{BASKET}.handle"} if held else set()), "left": GripperState(False)}
    return _s(t, pose, v, objects=objs, grippers=grips, fallen=fallen_at is not None and t >= fallen_at)


def carry_success(duration=25.0):
    return run(_carry, duration)


def carry_drop(duration=25.0):
    """走到一半篮子脱手 → fail:lost_grip；标签 dropped。"""
    return run(lambda t: _carry(t, released_at=8.0), duration)


def carry_spill(duration=25.0):
    """篮里商品撒出来掉到地上 → 违规 knock_over；标签 spilled。"""
    return run(lambda t: _carry(t, spill_at=9.0), duration)


def carry_tilt(duration=25.0):
    """购物篮倾斜 40° → fail:container_tilted。"""
    return run(lambda t: _carry(t, tilt_at=7.0), duration)


def carry_fall(duration=25.0):
    """双足负重跌倒 → 违规 fallen；标签 fell。"""
    return run(lambda t: _carry(t, fallen_at=10.0), duration)


CARRY_CASES = {f.__name__: f for f in [carry_success, carry_drop, carry_spill, carry_tilt, carry_fall]}
CARRY_EXPECT = {
    "carry_success": (T, "success", set(), set()),
    "carry_drop": (F, "fail:lost_grip", {"dropped"}, {"spilled"}),
    "carry_spill": (F, "violation:knock_over", {"spilled"}, {"dropped"}),
    "carry_tilt": (F, "fail:container_tilted", set(), {"dropped"}),
    "carry_fall": (F, "violation:fallen", {"fell"}, {"dropped"}),
}


# =====================================================================
# NAV.CART：双手握着推车把手，推车在机器人前方 0.6 m，终点时推车中心到 GOAL
# =====================================================================
def _cart(t, end=(4.4, 0.0, 0.0), let_go_at=None, cargo_fall_at=None):
    pose, v = _drive(t, end=end)
    cx, cy = pose[0] + 0.6, pose[1]
    held = let_go_at is None or t < let_go_at
    if not held:                                         # 松手后推车停在原地，机器人继续走
        cx = lerp((0.0,), (end[0],), ramp(let_go_at, 1.0, 17.0))[0] + 0.6
    item_z = 0.9 if cargo_fall_at is None or t < cargo_fall_at else 0.05
    objs = {CART: _box((cx, cy, 0.5), (0.4, 0.3, 0.5)), CART_ITEM: _box((cx, cy, item_z), (0.05, 0.05, 0.05))}
    h = {f"{CART}.handle"} if held else set()
    grips = {"right": GripperState(held, set(h)), "left": GripperState(held, set(h))}
    return _s(t, pose, v, objects=objs, grippers=grips)


def cart_success(duration=25.0):
    return run(_cart, duration)


def cart_let_go(duration=25.0):
    """半路脱手 → fail:let_go。"""
    return run(lambda t: _cart(t, let_go_at=9.0), duration)


def cart_cargo_falls(duration=25.0):
    """转弯时车上货物掉下 → 违规 knock_over；标签 cargo_fell。"""
    return run(lambda t: _cart(t, cargo_fall_at=10.0), duration)


def cart_cannot_push(duration=75.0):
    """推车卡住，停在 1.5 m 处 → 超时；标签 cannot_push。"""
    return run(lambda t: _cart(t, end=(1.5, 0.0, 0.0)), duration)


CART_CASES = {f.__name__: f for f in [cart_success, cart_let_go, cart_cargo_falls, cart_cannot_push]}
CART_EXPECT = {
    "cart_success": (T, "success", set(), set()),
    "cart_let_go": (F, "fail:let_go", {"let_go"}, {"cargo_fell"}),
    "cart_cargo_falls": (F, "violation:knock_over", {"cargo_fell"}, {"let_go"}),
    "cart_cannot_push": (F, "timeout", {"cannot_push"}, {"let_go"}),
}


# =====================================================================
# NAV.POSTURE：已站在低层货架前，下蹲 1–4 s，4 s 起目标层可达
# =====================================================================
POSTURE_OBJ = {TARGET: _box((0.6, 0.0, 0.2), (0.2, 0.5, 0.1))}


def _posture(t, reach_from=4.0, com=lambda t: True, fallen_at=None, impulse_at=None, self_col_at=None):
    hr = 1.0 - 0.4 * ramp(t, 1.0, 4.0)
    reach = [f"{TARGET}|right"] if reach_from is not None and t >= reach_from else []
    return _s(t, (0.0, 0.0, 0.0), objects=POSTURE_OBJ, reachable=reach, height_ratio=hr, com_ok=com(t),
              fallen=fallen_at is not None and t >= fallen_at,
              impulse=6.0 if impulse_at is not None and impulse_at <= t <= impulse_at + 0.1 else 0.0,
              self_col=self_col_at is not None and t >= self_col_at)


def posture_success(duration=10.0):
    return run(_posture, duration)


def posture_not_low_enough(duration=20.0):
    """蹲了但目标层始终够不到 → 超时；标签 not_low_enough。"""
    return run(lambda t: _posture(t, reach_from=None), duration)


def posture_unbalanced(duration=20.0):
    """到位后质心每 2 s 出一次支撑多边形，连续平衡始终不够 3 s → 超时；标签 unbalanced。"""
    return run(lambda t: _posture(t, com=lambda t: not (t >= 5.0 and (t % 2.0) < 0.3)), duration)


def posture_fall(duration=10.0):
    """下蹲时跌倒 → 违规 fallen；标签 fell。"""
    return run(lambda t: _posture(t, fallen_at=3.0), duration)


def posture_head_bump(duration=10.0):
    """弯腰时头撞上层板 → 违规 collision_scene；标签 head_bump。"""
    return run(lambda t: _posture(t, impulse_at=3.0), duration)


def posture_self_collision(duration=10.0):
    """下蹲时手臂撞到大腿 → 违规 self_collision；标签 self_collision。"""
    return run(lambda t: _posture(t, self_col_at=2.5), duration)


POSTURE_CASES = {f.__name__: f for f in [posture_success, posture_not_low_enough, posture_unbalanced,
                                         posture_fall, posture_head_bump, posture_self_collision]}
POSTURE_EXPECT = {
    "posture_success": (T, "success", set(), set()),
    "posture_not_low_enough": (F, "timeout", {"not_low_enough"}, {"unbalanced"}),
    "posture_unbalanced": (F, "timeout", {"unbalanced"}, {"not_low_enough"}),
    "posture_fall": (F, "violation:fallen", {"fell"}, set()),
    "posture_head_bump": (F, "violation:collision_scene", {"head_bump"}, set()),
    "posture_self_collision": (F, "violation:self_collision", {"self_collision"}, set()),
}


# NAV.P2P 暂不注册：schema 的 id 正则 ^[A-Z]+(\.[A-Z]+)+$ 不允许数字，NAV.P2P 过不了校验。
# schema 放开为 ^[A-Z0-9]+(\.[A-Z0-9]+)+$ 后，把 specs/_wip/NAV.P2P.yaml 移到 specs/atoms/，再把下面这行并入 ATOMS。
ATOMS = {
    "NAV.P2P": ({"goal": GOAL}, P2P_CASES, P2P_EXPECT),
    "NAV.SEM": ({"target": TARGET}, SEM_CASES, SEM_EXPECT),
    "NAV.AVOID": ({"goal": GOAL, "obstacle_type": "static"}, AVOID_CASES, AVOID_EXPECT),
    "NAV.TERRAIN": ({"goal": GOAL, "terrain": "slope"}, TERRAIN_CASES, TERRAIN_EXPECT),
    "NAV.ALIGN": ({"target": TARGET, "hand": "right"}, ALIGN_CASES, ALIGN_EXPECT),
    "NAV.CARRY": ({"goal": GOAL, "obj": BASKET, "mode": "basket"}, CARRY_CASES, CARRY_EXPECT),
    "NAV.CART": ({"goal": GOAL, "cart": CART}, CART_CASES, CART_EXPECT),
    "NAV.POSTURE": ({"target": TARGET, "action": "squat"}, POSTURE_CASES, POSTURE_EXPECT),
}
