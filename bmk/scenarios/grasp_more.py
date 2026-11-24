"""GRASP.CLUTTER / PREP / BIMANUAL / HANDLE / HOOK / SEPARATE 的合成轨迹（反例测试用）。

坐标约定：机器人在 -x 一侧，货架层面 z = 1.00，开口在 x = 0.30，纵深沿 +x。
"""
from __future__ import annotations

from ..state import AABB, GripperState, ObjState, WorldState, quat_about_x
from ._common import GRIP_N, lerp, ramp, run

Q0 = (1.0, 0.0, 0.0, 0.0)
BOTTLE_HALF = (0.03, 0.03, 0.10)
CRUSHABLE = "benchmark_beverage_bottle_30ff7c5c"   # 契约：额外力上限 60 N，用来做“压坏 / 捏变形”反例


def W(t, objs, grip=None, **kw):
    """objs: id → (位置, 半尺寸, 四元数)；grip: 手 → (是否闭合, 接触集合)。"""
    objects = {k: ObjState(p, AABB.around(p, h), q) for k, (p, h, q) in objs.items()}
    grippers = {"right": GripperState(False), "left": GripperState(False)}
    for hand, (closed, contacts) in (grip or {}).items():
        grippers[hand] = GripperState(closed, set(contacts))
    return WorldState(t=round(t, 4), objects=objects, grippers=grippers, **kw)


def _lift(p, t, t0=2.0, cm=10.0):
    return (p[0], p[1], p[2] + cm / 100 * ramp(t, t0, t0 + 1.0))


# ======================= GRASP.CLUTTER =======================
# 三瓶并排、间距 1 cm，取中间那瓶。
CT, CN1, CN2 = "clutter_target", "clutter_left", "clutter_right"
C_POS = {CT: (0.5, 0.0, 1.10), CN1: (0.5, 0.07, 1.10), CN2: (0.5, -0.07, 1.10)}


def _clutter(t, target_p=None, n1=None, n1_q=Q0, n2_q=Q0, grip=None):
    return W(t, {CT: (target_p or C_POS[CT], BOTTLE_HALF, Q0),
                 CN1: (n1 or C_POS[CN1], BOTTLE_HALF, n1_q),
                 CN2: (C_POS[CN2], BOTTLE_HALF, n2_q)}, grip)


def clutter_success(duration=8.0):
    return run(lambda t: _clutter(t, _lift(C_POS[CT], t), grip={"right": (t >= 2, {CT} if t >= 2 else set())}), duration)


def clutter_wrong_item(duration=25.0):
    """抓起旁边那瓶 → 超时；标签 wrong_item。"""
    return run(lambda t: _clutter(t, n1=_lift(C_POS[CN1], t), grip={"right": (t >= 2, {CN1} if t >= 2 else set())}),
               duration)


def clutter_neighbor_dragged(duration=8.0):
    """抽出时把左边那瓶带出 4 cm → push（3 cm，判失败）；标签 neighbor_moved。"""
    def f(t):
        n1 = (C_POS[CN1][0] - 0.04 * ramp(t, 2.0, 2.5),) + C_POS[CN1][1:]
        return _clutter(t, _lift(C_POS[CT], t), n1=n1, grip={"right": (t >= 2, {CT} if t >= 2 else set())})
    return run(f, duration)


def clutter_row_toppled(duration=8.0):
    """伸手时带倒右边那瓶 → knock_over；标签 row_toppled。"""
    return run(lambda t: _clutter(t, n2_q=quat_about_x(80) if t >= 1.5 else Q0), duration)


def clutter_miss(duration=25.0):
    """夹爪闭合但没夹到 → 超时；标签 grasp_miss。"""
    return run(lambda t: _clutter(t, grip={"right": (t >= 2, set())}), duration)


# ======================= GRASP.PREP =======================
# 一盒商品在层板深处（x = 0.60），要拉到前沿区（x ∈ [0.30, 0.36]）。不抓握：夹爪张开、指面接触。
PT, PZ = "prep_item", "front_zone_01"
P_START = (0.60, 0.0, 1.10)
ZONE = ((0.33, 0.0, 1.15), (0.03, 0.40, 0.15))


def _prep(t, p, q=Q0, touch=True):
    return W(t, {PT: (p, BOTTLE_HALF, q), PZ: ZONE + (Q0,)}, {"right": (False, {PT} if touch else set())})


def _pull_to(t, x_end, t0=2.0, t1=5.0):
    return (lerp((P_START[0],), (x_end,), ramp(t, t0, t1))[0], P_START[1], P_START[2])


def prep_success(duration=10.0):
    return run(lambda t: _prep(t, _pull_to(t, 0.33), touch=t < 5.2), duration)


def prep_toppled(duration=10.0):
    """拉的过程中把高瘦商品拉倒 → fail:toppled；标签 pushed_over。"""
    return run(lambda t: _prep(t, _pull_to(t, 0.33), q=quat_about_x(70) if t >= 3.0 else Q0), duration)


def prep_fell_off(duration=10.0):
    """拉过头掉下层板 → fail:fell_off；标签 fell_off_shelf。"""
    def f(t):
        p = _pull_to(t, 0.20, t1=4.0)
        if t > 4.0:
            p = (p[0], p[1], max(0.10, p[2] - 4.9 * (t - 4.0) ** 2))
        return _prep(t, p)
    return run(f, duration)


def prep_not_moved(duration=20.0):
    """拉不动 → 超时；标签 not_moved。"""
    return run(lambda t: _prep(t, P_START), duration)


def prep_short(duration=20.0):
    """只拉到 x = 0.45，没进前沿区 → 超时；标签 short_of_zone。"""
    return run(lambda t: _prep(t, _pull_to(t, 0.45)), duration)


def prep_upright_success(duration=10.0):
    """（用途 = upright 时的成功轨迹，需把绑定 purpose 改成 upright 才成立）倒伏 → 2–4 s 扶正，4.2 s 撤手。"""
    def f(t):
        q = quat_about_x(90 * (1 - ramp(t, 2.0, 4.0)))
        return _prep(t, P_START, q=q, touch=t < 4.2)
    return run(f, duration)


# ======================= GRASP.BIMANUAL =======================
# 整箱货放在 12 cm 高的托盘上（底面 z = 0.12），双手两侧夹抱。
BT = "carton_01"
B_HALF = (0.20, 0.15, 0.15)
B_POS = (0.5, 0.0, 0.27)


def _box(t, p=B_POS, q=Q0, hands=("left", "right"), **kw):
    held = t >= 2.0
    grip = {h: (held, {BT} if held else set()) for h in hands}
    return W(t, {BT: (p, B_HALF, q)}, grip, **kw)


def bimanual_success(duration=8.0):
    return run(lambda t: _box(t, _lift(B_POS, t)), duration)


def bimanual_one_hand(duration=25.0):
    """只有右手夹住，箱子抬不起来 → 超时；标签 one_hand_only。"""
    return run(lambda t: _box(t, hands=("right",)), duration)


def bimanual_tilted(duration=25.0):
    """两手不同步，抬起后倾斜 25° → 超时；标签 tilted_unsync。"""
    return run(lambda t: _box(t, _lift(B_POS, t), q=quat_about_x(25 * ramp(t, 2.0, 3.0))), duration)


def bimanual_slip(duration=25.0):
    """抬起后两手同时滑脱，箱子落回托盘 → 超时；标签 slipped。"""
    def f(t):
        if t < 3.5:
            return _box(t, _lift(B_POS, t))
        return W(t, {BT: (B_POS, B_HALF, Q0)}, {"left": (True, set()), "right": (True, set())})
    return run(f, duration)


def bimanual_fall(duration=8.0):
    """双足抱起时重心失稳摔倒 → fallen；标签 lost_balance。"""
    return run(lambda t: _box(t, _lift(B_POS, t), robot_fallen=t >= 2.5), duration)


# ======================= GRASP.HANDLE =======================
HB = "basket_01"
H_HANDLE, H_RIM = f"{HB}.handle", f"{HB}.rim"


def _handle(t, contacts, closed=True, probe_ok=False):
    return W(t, {HB: ((0.5, 0.0, 0.95), (0.2, 0.15, 0.12), Q0)}, {"right": (closed, contacts)},
             probes={"handle_pull_5n": True} if probe_ok else {})


def handle_success(duration=6.0):
    """2 s 握住，2.5 s 运行器施加 5 N 外力测试通过 → 再保持 1 s。"""
    return run(lambda t: _handle(t, {H_HANDLE} if t >= 2 else set(), closed=t >= 2, probe_ok=t >= 2.5), duration)


def handle_wrong_part(duration=12.0):
    """抓到了篮子边沿 → 超时；标签 wrong_part。"""
    return run(lambda t: _handle(t, {H_RIM} if t >= 2 else set(), closed=t >= 2), duration)


def handle_slip(duration=12.0):
    """软提手从闭着的夹爪里滑走 → 超时；标签 handle_slipped。"""
    return run(lambda t: _handle(t, {H_HANDLE} if 2 <= t < 2.6 else set(), closed=t >= 2), duration)


def handle_pull_fail(duration=12.0):
    """握着，但 5 N 外力测试没通过 → 超时；标签 pull_test_failed。"""
    return run(lambda t: _handle(t, {H_HANDLE} if t >= 2 else set(), closed=t >= 2), duration)


# ======================= GRASP.HOOK =======================
# hook_01 上挂三件，H1 在最外；钩杆沿 -x 指向机器人。hook_02 是相邻挂钩。
H1, H2, H3, H4 = "hang_item_1", "hang_item_2", "hang_item_3", "hang_item_4"
HK1, HK2 = "hook_01", "hook_02"
HOOK_HALF = (0.01, 0.06, 0.09)
HOOK_POS = {H1: (0.40, 0.0, 1.30), H2: (0.43, 0.0, 1.30), H3: (0.46, 0.0, 1.30), H4: (0.40, 0.15, 1.30)}


def _hook(t, pos=None, grip=None, hung=None):
    pos = {**HOOK_POS, **(pos or {})}
    return W(t, {k: (p, HOOK_HALF, Q0) for k, p in pos.items()}, grip,
             hung=hung if hung is not None else {H1: HK1, H2: HK1, H3: HK1, H4: HK2})


def hook_success(duration=8.0):
    """2 s 抓住 H1，2–4 s 沿钩杆向外滑，3.5 s 脱离钩杆。"""
    def f(t):
        p = (HOOK_POS[H1][0] - 0.15 * ramp(t, 2.0, 4.0),) + HOOK_POS[H1][1:]
        hung = {H2: HK1, H3: HK1, H4: HK2} if t >= 3.5 else None
        return _hook(t, {H1: p}, {"right": (t >= 2, {H1} if t >= 2 else set())}, hung)
    return run(f, duration)


def hook_yank(duration=8.0):
    """垂直往下硬拽，把后面两件一起带掉 → knock_over；标签 dragged_string。"""
    def f(t):
        drop = 0.30 * ramp(t, 2.5, 3.0)
        pos = {H2: HOOK_POS[H2][:2] + (HOOK_POS[H2][2] - drop,), H3: HOOK_POS[H3][:2] + (HOOK_POS[H3][2] - drop,)}
        return _hook(t, pos, {"right": (t >= 2, {H1} if t >= 2 else set())})
    return run(f, duration)


def hook_wrong_item(duration=20.0):
    """抓到了相邻挂钩上的商品 → 超时；标签 wrong_hook_item。"""
    def f(t):
        p = (HOOK_POS[H4][0] - 0.15 * ramp(t, 2.0, 4.0),) + HOOK_POS[H4][1:]
        hung = {H1: HK1, H2: HK1, H3: HK1} if t >= 3.5 else None
        return _hook(t, {H4: p}, {"right": (t >= 2, {H4} if t >= 2 else set())}, hung)
    return run(f, duration)


def hook_stuck(duration=20.0):
    """抓着 H1，但挂孔卡在钩杆上脱不出来 → 超时；标签 still_on_hook。"""
    return run(lambda t: _hook(t, grip={"right": (t >= 2, {H1} if t >= 2 else set())}), duration)


# ======================= GRASP.SEPARATE =======================
# 5 个套叠纸杯，最上面一个是 CRUSHABLE（借它的承压上限做“捏变形”反例）。
STACK = "cup_stack_01"
CUPS = ["cup_1", "cup_2", "cup_3", "cup_4", CRUSHABLE]
CUP_HALF = (0.04, 0.04, 0.05)
CUP_POS = {c: (0.5, 0.0, 0.85 + 0.015 * i) for i, c in enumerate(CUPS)}


def _cups(t, held=(), lift=True, q1=Q0, force=None):
    pos = dict(CUP_POS)
    for c in held:
        pos[c] = _lift(CUP_POS[c], t) if lift else CUP_POS[c]
    objs = {c: (p, CUP_HALF, q1 if c == "cup_1" else Q0) for c, p in pos.items()}
    grip = {"right": (t >= 2, set(held) if t >= 2 else set())}
    return W(t, objs, grip, groups={STACK: list(CUPS)}, contact_force=force or {})


def separate_success(duration=6.0):
    return run(lambda t: _cups(t, held=(CRUSHABLE,)), duration)


def separate_two(duration=25.0):
    """一次带出两个纸杯 → 超时；标签 took_multiple。"""
    return run(lambda t: _cups(t, held=(CRUSHABLE, "cup_4")), duration)


def separate_miss(duration=25.0):
    """分不开，夹爪闭合但没拿到 → 超时；标签 not_separated。"""
    return run(lambda t: _cups(t), duration)


def separate_toppled(duration=6.0):
    """拔的时候把整叠碰倒 → knock_over；标签 stack_toppled。"""
    return run(lambda t: _cups(t, held=(CRUSHABLE,), q1=quat_about_x(70) if t >= 2.5 else Q0), duration)


def separate_squash(duration=6.0):
    """稳握 1 s（取到基准）后捏得太紧（比正常夹持多 80 N > 60 N）→ damage；标签 squashed。"""
    return run(lambda t: _cups(t, held=(CRUSHABLE,),
                               force={CRUSHABLE: GRIP_N + (80.0 if t >= 3.0 else 0.0)} if t >= 2 else {}), duration)


T, F = True, False
ATOMS = {
    "GRASP.CLUTTER": (
        {"obj": CT},
        {f.__name__: f for f in [clutter_success, clutter_wrong_item, clutter_neighbor_dragged,
                                 clutter_row_toppled, clutter_miss]},
        {
            "clutter_success": (T, "success", set(), set()),
            "clutter_wrong_item": (F, "timeout", {"wrong_item"}, {"grasp_miss"}),
            "clutter_neighbor_dragged": (F, "violation:push", {"neighbor_moved"}, set()),
            "clutter_row_toppled": (F, "violation:knock_over", {"row_toppled"}, set()),
            "clutter_miss": (F, "timeout", {"grasp_miss"}, {"wrong_item"}),
        }),
    "GRASP.PREP": (
        {"obj": PT, "purpose": "pull_front", "zone": PZ},
        {f.__name__: f for f in [prep_success, prep_toppled, prep_fell_off, prep_not_moved, prep_short]},
        {
            "prep_success": (T, "success", set(), set()),
            "prep_toppled": (F, "fail:toppled", {"pushed_over"}, {"fell_off_shelf"}),
            "prep_fell_off": (F, "fail:fell_off", {"fell_off_shelf"}, {"pushed_over"}),
            "prep_not_moved": (F, "timeout", {"not_moved"}, {"short_of_zone"}),
            "prep_short": (F, "timeout", {"short_of_zone"}, {"not_moved"}),
        }),
    "GRASP.BIMANUAL": (
        {"obj": BT},
        {f.__name__: f for f in [bimanual_success, bimanual_one_hand, bimanual_tilted, bimanual_slip,
                                 bimanual_fall]},
        {
            "bimanual_success": (T, "success", set(), set()),
            "bimanual_one_hand": (F, "timeout", {"one_hand_only"}, {"slipped"}),
            "bimanual_tilted": (F, "timeout", {"tilted_unsync"}, {"one_hand_only"}),
            "bimanual_slip": (F, "timeout", {"slipped"}, {"tilted_unsync"}),
            "bimanual_fall": (F, "violation:fallen", {"lost_balance"}, set()),
        }),
    "GRASP.HANDLE": (
        {"obj": HB},
        {f.__name__: f for f in [handle_success, handle_wrong_part, handle_slip, handle_pull_fail]},
        {
            "handle_success": (T, "success", set(), set()),
            "handle_wrong_part": (F, "timeout", {"wrong_part"}, {"handle_slipped", "pull_test_failed"}),
            "handle_slip": (F, "timeout", {"handle_slipped"}, {"wrong_part"}),
            "handle_pull_fail": (F, "timeout", {"pull_test_failed"}, {"wrong_part", "handle_slipped"}),
        }),
    "GRASP.HOOK": (
        {"obj": H1, "hook": HK1},
        {f.__name__: f for f in [hook_success, hook_yank, hook_wrong_item, hook_stuck]},
        {
            "hook_success": (T, "success", set(), set()),
            "hook_yank": (F, "violation:knock_over", {"dragged_string"}, set()),
            "hook_wrong_item": (F, "timeout", {"wrong_hook_item"}, {"still_on_hook"}),
            "hook_stuck": (F, "timeout", {"still_on_hook"}, {"wrong_hook_item"}),
        }),
    "GRASP.SEPARATE": (
        {"stack": STACK, "count": 1},
        {f.__name__: f for f in [separate_success, separate_two, separate_miss, separate_toppled,
                                 separate_squash]},
        {
            "separate_success": (T, "success", set(), set()),
            "separate_two": (F, "timeout", {"took_multiple"}, {"not_separated"}),
            "separate_miss": (F, "timeout", {"not_separated"}, {"took_multiple"}),
            "separate_toppled": (F, "violation:knock_over", {"stack_toppled"}, set()),
            "separate_squash": (F, "violation:damage", {"squashed"}, set()),
        }),
}
