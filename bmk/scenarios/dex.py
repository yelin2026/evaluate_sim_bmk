"""DEX 类（手内与工具操作）的合成轨迹（反例测试用）。

每张卡一个小场景：手里或台面上的物体 + 必要的派生状态（insertions / scans / caps / coverage / probes / groups），
由适配层在真实仿真里计算的量，这里直接按剧本写入。
"""
from __future__ import annotations

from typing import Dict, Iterable, Optional, Tuple

from ..state import (AABB, GripperState, ObjState, RobotState, WorldState, quat_about_x, quat_about_z)
from ._common import GRIP_N, lerp, ramp, run

BOTTLE = "benchmark_beverage_bottle_30ff7c5c"   # 契约：正常夹持 91.5 N，额外力上限 60 N
NEIGHBOR = "counter_item_001"
COUNTER_Z = 0.80
ID = (1.0, 0.0, 0.0, 0.0)


def _obj(pos, half, q=ID):
    return ObjState(tuple(pos), AABB.around(tuple(pos), half), q)


def _grip(contacts: Iterable[str] = (), closed: Optional[bool] = None, grasp: Optional[str] = None):
    c = set(contacts)
    return GripperState(closed=bool(c) if closed is None else closed, contacts=c, grasp_type=grasp)


def mk(t, objects: Dict[str, ObjState], right=None, left=None, **kw) -> WorldState:
    return WorldState(t=round(t, 4), objects=objects,
                      grippers={"right": right or _grip(), "left": left or _grip()}, **kw)


def _neighbor(q=ID):
    return _obj((0.5, 0.25, COUNTER_Z + 0.10), (0.04, 0.04, 0.10), q)


# ======================= DEX.REORIENT =======================
# 右手拿着瓶子（正面 +X 背对相机），相机在 -X 方向同高度；2–5 s 绕竖轴转 180°，正面朝向相机。
R_POS = (0.5, 0.0, 1.0)
R_CAM = RobotState(head_cam=(0.0, 0.0, 1.0))
R_HALF = (0.03, 0.03, 0.10)


def _reo(t, yaw, held=True, pos=R_POS, closed=None):
    return mk(t, {BOTTLE: _obj(pos, R_HALF, quat_about_z(yaw)), NEIGHBOR: _neighbor()},
              right=_grip([BOTTLE] if held else [], closed=closed), robot=R_CAM)


def reo_success(duration=10.0):
    return run(lambda t: _reo(t, 180 * ramp(t, 2, 5)), duration)


def reo_wrong_direction(duration=20.0):
    """只转了 90°，正面朝侧面 → 超时；标签 wrong_direction。"""
    return run(lambda t: _reo(t, 90 * ramp(t, 2, 5)), duration)


def reo_slip(duration=10.0):
    """转到一半从闭着的夹爪里滑落到地上 → 违规 drop_outside；标签 slipped。"""
    def f(t):
        if t < 3.5:
            return _reo(t, 180 * ramp(t, 2, 5))
        z = max(R_HALF[2], R_POS[2] - 4.9 * (t - 3.5) ** 2)
        return _reo(t, 90, held=False, pos=(0.5, 0.0, z), closed=True)
    return run(f, duration)


def reo_knock(duration=10.0):
    """转动时手肘碰倒旁边商品 → 违规 knock_over。"""
    def f(t):
        s = _reo(t, 180 * ramp(t, 2, 5))
        if t >= 3.0:
            s.objects[NEIGHBOR] = _neighbor(quat_about_x(80))
        return s
    return run(f, duration)


REORIENT = ({"obj": BOTTLE, "target": "front_out"},
            {f.__name__: f for f in [reo_success, reo_wrong_direction, reo_slip, reo_knock]})


# ======================= DEX.REGRASP =======================
# 右手侧抓 → 3–4 s 双手同时握住（交接）→ 4 s 后左手顶抓。目标：左手、顶抓。
G_POS = (0.4, 0.0, 1.0)


def _rg(t, right=(), left=(), r_type=None, l_type=None, pos=G_POS, held_by=None, **kw):
    return mk(t, {BOTTLE: _obj(pos, R_HALF), NEIGHBOR: _neighbor()},
              right=_grip(right, grasp=r_type if right else None),
              left=_grip(left, grasp=l_type if left else None), **kw)


def rg_success(duration=10.0):
    def f(t):
        if t < 3.0:
            return _rg(t, right=[BOTTLE], r_type="side")
        if t < 4.0:
            return _rg(t, right=[BOTTLE], left=[BOTTLE], r_type="side", l_type="top")
        return _rg(t, left=[BOTTLE], l_type="top")
    return run(f, duration)


def rg_wrong_grasp(duration=20.0):
    """换到左手了，但仍是侧抓 → 超时；标签 grasp_mismatch。"""
    def f(t):
        if t < 3.0:
            return _rg(t, right=[BOTTLE], r_type="side")
        return _rg(t, left=[BOTTLE], l_type="side")
    return run(f, duration)


def rg_drop(duration=10.0):
    """交接时两手都没拿住，掉到地上 → 违规 drop_outside；标签 dropped_in_transfer。"""
    def f(t):
        if t < 3.0:
            return _rg(t, right=[BOTTLE], r_type="side")
        z = max(R_HALF[2], G_POS[2] - 4.9 * (t - 3.0) ** 2)
        return _rg(t, pos=(0.4, 0.0, z))
    return run(f, duration)


def rg_hands_collide(duration=10.0):
    """交接时两只手撞在一起 → 违规 self_collision；标签 hands_collided。"""
    def f(t):
        if t < 3.0:
            s = _rg(t, right=[BOTTLE], r_type="side")
        else:
            s = _rg(t, right=[BOTTLE], left=[BOTTLE], r_type="side", l_type="top")
        s.robot.self_collision = 3.2 <= t <= 3.3
        return s
    return run(f, duration)


def rg_never_handover(duration=20.0):
    """一直用右手拿着，没换到左手 → 超时；标签 wrong_hand。"""
    return run(lambda t: _rg(t, right=[BOTTLE], r_type="top"), duration)


REGRASP = ({"obj": BOTTLE, "target_hand": "left", "target_grasp": "top"},
           {f.__name__: f for f in [rg_success, rg_wrong_grasp, rg_drop, rg_hands_collide, rg_never_handover]})


# ======================= DEX.INSERT =======================
# 左手固定火腿肠（横放在台面上方），右手持竹签；2–6 s 插入到 70%，6.5 s 松开竹签。
SKEWER = "skewer_001"
SAUSAGE = "sausage_001"
S_POS = (0.5, 0.0, 0.9)
K_POS = (0.4, 0.0, 0.9)
KEY = f"{SKEWER}|{SAUSAGE}"


def _ins(t, depth=0.0, angle=5.0, side=False, attached=False, skewer_held=True, sausage_pos=S_POS,
         skewer_pos=K_POS, skewer_closed=None):
    ins = {KEY: {"depth_ratio": depth, "angle_deg": angle, "side_exit": side, "attached": attached}} if depth > 0 or side else {}
    return mk(t, {SAUSAGE: _obj(sausage_pos, (0.06, 0.012, 0.012)),
                  SKEWER: _obj(skewer_pos, (0.08, 0.002, 0.002))},
              right=_grip([SKEWER] if skewer_held else [], closed=skewer_closed),
              left=_grip([SAUSAGE]), insertions=ins)


def ins_success(duration=12.0):
    def f(t):
        d = 0.7 * ramp(t, 2, 6)
        return _ins(t, depth=d, attached=d > 0.3, skewer_held=t < 6.5)
    return run(f, duration)


def ins_side_exit(duration=12.0):
    """竹签从侧面穿出 → fail:side_exit；标签 side_exit。"""
    def f(t):
        d = 0.4 * ramp(t, 2, 5)
        return _ins(t, depth=d, side=t >= 4.0)
    return run(f, duration)


def ins_misaligned(duration=35.0):
    """斜着插进去 25° → 超时；标签 misaligned。"""
    return run(lambda t: _ins(t, depth=0.6 * ramp(t, 2, 6), angle=25.0, attached=True, skewer_held=t < 6.5), duration)


def ins_pushed(duration=35.0):
    """没对上端面，把火腿肠推跑 5 cm → 超时；标签 target_pushed。"""
    def f(t):
        dx = 0.05 * ramp(t, 2, 4)
        return _ins(t, sausage_pos=(S_POS[0] + dx, S_POS[1], S_POS[2]))
    return run(f, duration)


def ins_shallow(duration=35.0):
    """只插进 30% 就停了 → 超时；标签 insufficient_depth。"""
    return run(lambda t: _ins(t, depth=0.3 * ramp(t, 2, 5), attached=True), duration)


def ins_tool_slip(duration=35.0):
    """竹签从闭着的夹爪里滑出，掉在台面上 → 超时；标签 tool_slipped。"""
    def f(t):
        if t < 3.0:
            return _ins(t)
        return _ins(t, skewer_held=False, skewer_closed=True, skewer_pos=(0.4, 0.0, COUNTER_Z + 0.002))
    return run(f, duration)


INSERT = ({"tool": SKEWER, "obj": SAUSAGE},
          {f.__name__: f for f in [ins_success, ins_side_exit, ins_misaligned, ins_pushed, ins_shallow, ins_tool_slip]})


# ======================= DEX.HOLD =======================
# 左手握住竖放的瓶子；运行器 1–6 s 模拟另一只手施力，6 s 写入 probes["partner_done"]。
H_POS = (0.5, 0.0, COUNTER_Z + 0.10)


def _hold(t, dx=0.0, tilt=0.0, force=None):
    pos = (H_POS[0] + dx, H_POS[1], H_POS[2])
    return mk(t, {BOTTLE: _obj(pos, R_HALF, quat_about_x(tilt))}, left=_grip([BOTTLE]),
              probes={"partner_done": t >= 6.0}, contact_force=force or {})


def hold_success(duration=10.0):
    return run(lambda t: _hold(t, dx=0.004 * ramp(t, 1, 6)), duration)   # 被推动 4 mm，仍 < 1 cm


def hold_pushed(duration=10.0):
    """固定不住，被推走 2 cm → fail:pushed_away。"""
    return run(lambda t: _hold(t, dx=0.02 * ramp(t, 1, 4)), duration)


def hold_rotated(duration=10.0):
    """被拧歪 8° → fail:rotated。"""
    return run(lambda t: _hold(t, tilt=8 * ramp(t, 1, 4)), duration)


def hold_crush(duration=10.0):
    """握得太紧，瓶子比正常夹持多受 80 N > 60 N → 违规 damage；标签 crushed。"""
    return run(lambda t: _hold(t, force={BOTTLE: GRIP_N + 80.0} if t >= 2.0 else {}), duration)


HOLD = ({"obj": BOTTLE, "mode": "grip"},
        {f.__name__: f for f in [hold_success, hold_pushed, hold_rotated, hold_crush]})


# ======================= DEX.SCAN =======================
# 右手拿瓶子在扫描窗前晃过，3 s 产生一次解码事件。
SCANNER = "scan_window_001"
OTHER = "snack_box_002"


def _scan(t, scans: Tuple[Tuple[str, float], ...] = (), held=True):
    return mk(t, {BOTTLE: _obj((0.5, 0.0, 1.0), R_HALF), SCANNER: _obj((0.6, 0.0, 0.85), (0.1, 0.1, 0.05)),
                  OTHER: _obj((0.5, 0.2, COUNTER_Z + 0.05), (0.05, 0.03, 0.05))},
              right=_grip([BOTTLE] if held else []), scans=[s for s in scans if s[1] <= t])


def scan_success(duration=8.0):
    return run(lambda t: _scan(t, ((BOTTLE, 3.0),)), duration)


def scan_duplicate(duration=8.0):
    """1 s 后又扫了一次 → fail:duplicate_scan。"""
    return run(lambda t: _scan(t, ((BOTTLE, 3.0), (BOTTLE, 4.0))), duration)


def scan_wrong_item(duration=8.0):
    """先扫到了旁边的零食盒 → fail:scanned_wrong_item。"""
    return run(lambda t: _scan(t, ((OTHER, 2.0),)), duration)


def scan_never(duration=20.0):
    """条码一直背对扫描窗，没扫上 → 超时；标签 never_scanned。"""
    return run(lambda t: _scan(t), duration)


SCAN = ({"obj": BOTTLE, "scanner": SCANNER},
        {f.__name__: f for f in [scan_success, scan_duplicate, scan_wrong_item, scan_never]})


# ======================= DEX.TOOL =======================
# 食品夹从托盘夹 1 个包子放进纸杯（难度 0 档 count = 1）：2–5 s 移到纸杯上方，5–6 s 放下。
TONGS = "tongs_001"
BUNS = "bun_group_001"
CUP = "paper_cup_001"
BUN_A, BUN_B = "bun_a", "bun_b"
CUP_POS = (0.6, 0.2, COUNTER_Z + 0.06)
CUP_HALF = (0.05, 0.05, 0.06)
TRAY_A, TRAY_B = (0.4, -0.1, COUNTER_Z + 0.03), (0.4, -0.2, COUNTER_Z + 0.03)
IN_CUP = (0.6, 0.2, COUNTER_Z + 0.04)
BUN_HALF = (0.025, 0.025, 0.02)


def _tool(t, a=TRAY_A, b=TRAY_B, tongs=(0.5, 0.0, 1.0), held=True, force=None):
    return mk(t, {TONGS: _obj(tongs, (0.1, 0.01, 0.01)), CUP: _obj(CUP_POS, CUP_HALF),
                  BUN_A: _obj(a, BUN_HALF), BUN_B: _obj(b, BUN_HALF)},
              right=_grip([TONGS] if held else []), groups={BUNS: [BUN_A, BUN_B]},
              parts={f"{CUP}.cavity": AABB((0.555, 0.155, COUNTER_Z + 0.005), (0.645, 0.245, COUNTER_Z + 0.12))},
              contact_force=force or {})


def _carry(t, start, t0=2.0):
    return lerp(start, (0.6, 0.2, 1.0), ramp(t, t0, t0 + 3)) if t < t0 + 3 else lerp((0.6, 0.2, 1.0), IN_CUP, ramp(t, t0 + 3, t0 + 4))


def tool_success(duration=12.0):
    return run(lambda t: _tool(t, a=_carry(t, TRAY_A)), duration)


def tool_two_items(duration=35.0):
    """一次夹了 2 个一起放进去（要求 1 个）→ 超时；标签 wrong_count。"""
    def f(t):
        a = _carry(t, TRAY_A)
        b = TRAY_B if t < 2.0 else (a[0] + 0.005, a[1] + 0.005, a[2] + 0.03)
        return _tool(t, a=a, b=b)
    return run(f, duration)


def tool_dropped(duration=35.0):
    """转移途中包子掉回台面 → 超时；标签 nothing_transferred。"""
    def f(t):
        a = _carry(t, TRAY_A) if t < 3.5 else (0.5, 0.05, COUNTER_Z + 0.02)
        return _tool(t, a=a)
    return run(f, duration)


def tool_left_in(duration=35.0):
    """放进去了但把夹子也留在杯里 → 超时；标签 tool_left_in_container。"""
    def f(t):
        tongs = (0.5, 0.0, 1.0) if t < 7 else (0.6, 0.2, COUNTER_Z + 0.06)
        return _tool(t, a=_carry(t, TRAY_A), tongs=tongs, held=t < 7)
    return run(f, duration)


def tool_crush(duration=12.0):
    """比正常夹持多用 25 N，超过 15 N → 违规 force_limit；标签 crushed。"""
    return run(lambda t: _tool(t, a=_carry(t, TRAY_A), force={TONGS: GRIP_N + 25.0} if 2.0 <= t <= 2.5 else {}), duration)


TOOL = ({"tool": TONGS, "food": BUNS, "container": CUP},
        {f.__name__: f for f in [tool_success, tool_two_items, tool_dropped, tool_left_in, tool_crush]})


# ======================= DEX.CAP =======================
# 压合杯盖：右手拿盖子 2–4 s 移到杯口，4.5 s 扣上；运行器随后做 5 N 上拉测试，5.5 s 写入结果。
LID = "cup_lid_001"
CUP2 = "paper_cup_002"
CUP2_POS = (0.6, 0.0, COUNTER_Z + 0.06)
LID_ON = (0.6, 0.0, COUNTER_Z + 0.125)


def _cap(t, lid_pos, latched_t=None, probe_ok=True, held=True, cup_q=ID, force=None, touching=True):
    on_cup = lid_pos == LID_ON
    caps = {LID: {"on": CUP2, "latched": latched_t is not None and t >= latched_t, "torque_nm": 0.0}} if on_cup else {}
    return mk(t, {LID: _obj(lid_pos, (0.045, 0.045, 0.005)), CUP2: _obj(CUP2_POS, (0.045, 0.045, 0.06), cup_q),
                  NEIGHBOR: _neighbor()},
              right=_grip([LID] if held else []), caps=caps,
              contacts={frozenset((LID, CUP2))} if on_cup and touching else set(),
              probes={"lid_pull_5n": probe_ok and latched_t is not None and t >= latched_t + 1.0},
              contact_force=force or {})


def _lid_path(t):
    return lerp((0.45, 0.0, 1.0), LID_ON, ramp(t, 2, 4)) if t < 4 else LID_ON


def cap_success(duration=10.0):
    return run(lambda t: _cap(t, _lid_path(t), latched_t=4.5, held=t < 5.0), duration)


def cap_not_seated(duration=25.0):
    """盖子搭在杯口但一直没扣上 → 超时；标签 not_seated。"""
    return run(lambda t: _cap(t, _lid_path(t), latched_t=None, held=t < 5.0), duration)


def cap_pull_off(duration=25.0):
    """扣上了，但 5 N 上拉测试没通过 → 超时；标签 pull_off。"""
    return run(lambda t: _cap(t, _lid_path(t), latched_t=4.5, probe_ok=False, held=t < 5.0), duration)


def cap_crush(duration=10.0):
    """按压时纸杯受力 40 N > 30 N → 违规 force_limit；标签 cup_crushed。"""
    return run(lambda t: _cap(t, _lid_path(t), latched_t=4.5, force={CUP2: 40.0} if 4.2 <= t <= 4.4 else {}), duration)


def cap_tip(duration=10.0):
    """按压时把杯子按倒 → 违规 knock_over；标签 container_tipped。"""
    def f(t):
        q = quat_about_x(70) if t >= 4.2 else ID
        return _cap(t, _lid_path(t) if t < 4.2 else (0.6, 0.05, COUNTER_Z + 0.05), cup_q=q)
    return run(f, duration)


CAP = ({"lid": LID, "container": CUP2, "mode": "press"},
       {f.__name__: f for f in [cap_success, cap_not_seated, cap_pull_off, cap_crush, cap_tip]})


# ======================= DEX.WIPE =======================
# 右手拿抹布擦台面上的洒落区域：残留 1.0 → 2–8 s 降到 0.05。
CLOTH = "cloth_001"
COUNTER = "counter_001"
SPILL, SURROUND = f"{COUNTER}.spill", f"{COUNTER}.surround"


def _wipe(t, residue, surround=0.0, force=8.0, item_q=ID):
    """force 是比正常夹持多压的力；抹布一直被夹着，总受力 = GRIP_N + force。"""
    return mk(t, {CLOTH: _obj((0.5, 0.0, COUNTER_Z + 0.01), (0.08, 0.08, 0.01)),
                  COUNTER: _obj((0.5, 0.0, COUNTER_Z / 2), (0.4, 0.6, COUNTER_Z / 2)), NEIGHBOR: _neighbor(item_q)},
              right=_grip([CLOTH]), coverage={SPILL: residue, SURROUND: surround},
              contact_force={CLOTH: GRIP_N + force})


def wipe_success(duration=15.0):
    return run(lambda t: _wipe(t, 1.0 - 0.95 * ramp(t, 2, 8)), duration)


def wipe_incomplete(duration=50.0):
    """漏擦边角，残留停在 25% → 超时；标签 incomplete。"""
    return run(lambda t: _wipe(t, 1.0 - 0.75 * ramp(t, 2, 8)), duration)


def wipe_no_contact(duration=50.0):
    """压力太小，抹布贴着台面滑过但几乎没带走污渍 → 超时；标签 no_contact。"""
    return run(lambda t: _wipe(t, 1.0 - 0.03 * ramp(t, 2, 8), force=1.0), duration)


def wipe_too_hard(duration=15.0):
    """擦拭力 30 N > 20 N → 违规 force_limit；标签 pressed_too_hard。"""
    return run(lambda t: _wipe(t, 1.0 - 0.95 * ramp(t, 2, 8), force=30.0 if t >= 3.0 else 8.0), duration)


def wipe_smear(duration=50.0):
    """目标区域擦干净了，但把污渍抹到区域外（外圈残留 10%）→ 超时；标签 smeared_out。"""
    return run(lambda t: _wipe(t, 1.0 - 0.95 * ramp(t, 2, 8), surround=0.10 * ramp(t, 2, 8)), duration)


def wipe_smear_incomplete(duration=50.0):
    """没擦干净，还把污渍抹到区域外 → 超时；标签 smeared_out + incomplete。"""
    return run(lambda t: _wipe(t, 1.0 - 0.6 * ramp(t, 2, 8), surround=0.10 * ramp(t, 2, 8)), duration)


def wipe_knock(duration=15.0):
    """擦的时候推倒台面上的商品 → 违规 knock_over。"""
    return run(lambda t: _wipe(t, 1.0 - 0.95 * ramp(t, 2, 8), item_q=quat_about_x(80) if t >= 4 else ID), duration)


WIPE = ({"tool": CLOTH, "surface": COUNTER},
        {f.__name__: f for f in [wipe_success, wipe_incomplete, wipe_no_contact, wipe_too_hard, wipe_smear,
                                 wipe_smear_incomplete, wipe_knock]})


# ======================= 预期 =======================
T, F = True, False
EXPECT = {
    "DEX.REORIENT": {
        "reo_success": (T, "success", set(), set()),
        "reo_wrong_direction": (F, "timeout", {"wrong_direction"}, {"slipped"}),
        "reo_slip": (F, "violation:drop_outside", {"slipped"}, set()),
        "reo_knock": (F, "violation:knock_over", set(), {"slipped"}),
    },
    "DEX.REGRASP": {
        "rg_success": (T, "success", set(), set()),
        "rg_wrong_grasp": (F, "timeout", {"grasp_mismatch"}, {"wrong_hand", "dropped_in_transfer"}),
        "rg_drop": (F, "violation:drop_outside", {"dropped_in_transfer"}, set()),
        "rg_hands_collide": (F, "violation:self_collision", {"hands_collided"}, set()),
        "rg_never_handover": (F, "timeout", {"wrong_hand"}, {"grasp_mismatch"}),
    },
    "DEX.INSERT": {
        "ins_success": (T, "success", set(), set()),
        "ins_side_exit": (F, "fail:side_exit", {"side_exit"}, set()),
        "ins_misaligned": (F, "timeout", {"misaligned"}, {"side_exit", "insufficient_depth"}),
        "ins_pushed": (F, "timeout", {"target_pushed"}, {"misaligned"}),
        "ins_shallow": (F, "timeout", {"insufficient_depth"}, {"misaligned"}),
        "ins_tool_slip": (F, "timeout", {"tool_slipped"}, set()),
    },
    "DEX.HOLD": {
        "hold_success": (T, "success", set(), set()),
        "hold_pushed": (F, "fail:pushed_away", {"pushed_away"}, set()),
        "hold_rotated": (F, "fail:rotated", set(), {"pushed_away"}),
        "hold_crush": (F, "violation:damage", {"crushed"}, set()),
    },
    "DEX.SCAN": {
        "scan_success": (T, "success", set(), set()),
        "scan_duplicate": (F, "fail:duplicate_scan", {"duplicate_scan"}, set()),
        "scan_wrong_item": (F, "fail:scanned_wrong_item", {"scanned_wrong_item"}, set()),
        "scan_never": (F, "timeout", {"never_scanned"}, set()),
    },
    "DEX.TOOL": {
        "tool_success": (T, "success", set(), set()),
        "tool_two_items": (F, "timeout", {"wrong_count"}, {"nothing_transferred"}),
        "tool_dropped": (F, "timeout", {"nothing_transferred"}, {"wrong_count"}),
        "tool_left_in": (F, "timeout", {"tool_left_in_container"}, set()),
        "tool_crush": (F, "violation:force_limit", {"crushed"}, set()),
    },
    "DEX.CAP": {
        "cap_success": (T, "success", set(), set()),
        "cap_not_seated": (F, "timeout", {"not_seated"}, {"pull_off"}),
        "cap_pull_off": (F, "timeout", {"pull_off"}, {"not_seated"}),
        "cap_crush": (F, "violation:force_limit", {"cup_crushed"}, set()),
        "cap_tip": (F, "violation:knock_over", {"container_tipped"}, set()),
    },
    "DEX.WIPE": {
        "wipe_success": (T, "success", set(), set()),
        "wipe_incomplete": (F, "timeout", {"incomplete"}, {"no_contact", "smeared_out"}),
        "wipe_no_contact": (F, "timeout", {"no_contact"}, {"incomplete"}),
        "wipe_too_hard": (F, "violation:force_limit", {"pressed_too_hard"}, set()),
        "wipe_smear": (F, "timeout", {"smeared_out"}, {"incomplete", "no_contact"}),
        "wipe_smear_incomplete": (F, "timeout", {"smeared_out", "incomplete"}, set()),
        "wipe_knock": (F, "violation:knock_over", set(), set()),
    },
}

ATOMS = {
    "DEX.REORIENT": (*REORIENT, EXPECT["DEX.REORIENT"]),
    "DEX.REGRASP": (*REGRASP, EXPECT["DEX.REGRASP"]),
    "DEX.INSERT": (*INSERT, EXPECT["DEX.INSERT"]),
    "DEX.HOLD": (*HOLD, EXPECT["DEX.HOLD"]),
    "DEX.SCAN": (*SCAN, EXPECT["DEX.SCAN"]),
    "DEX.TOOL": (*TOOL, EXPECT["DEX.TOOL"]),
    "DEX.CAP": (*CAP, EXPECT["DEX.CAP"]),
    "DEX.WIPE": (*WIPE, EXPECT["DEX.WIPE"]),
}
