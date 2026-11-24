"""原“先人工标注”的 29 个失败标签改成自动判定后的正反例测试。

每个标签至少一条正例（注入对应信号后必须贴上）和一条反例（相近但不该贴）。
轨迹复用 bmk/scenarios 里已有的失败场景，再按需改写新增的状态字段（机身接触、末端位置、关节限位、
手臂连杆、引擎事件、视野……），所以这里只测“新信号 → 标签”这一步。
"""
import copy
import math

import pytest

from bmk import scenarios
from bmk.contract import AssetContract, door_swing_box
from bmk.judge import AtomJudge
from bmk.scenarios import hri, per
from bmk.spec import ROOT, load_spec, load_yaml
from bmk.state import AABB, ObjState, quat_about_x, quat_about_z, state_from_dict, state_to_dict

SPECS = {p.stem: load_spec(p) for p in (ROOT / "specs/atoms").glob("*.yaml")}
RAW = load_yaml((ROOT / "contracts/placeholder_geniesim.yaml").read_text(encoding="utf-8"))
BASE_CONTRACT = AssetContract(RAW)


def contract_with(*instances):
    """在替身契约上追加测试用实例：(类别, {id, parts, attrs …})。"""
    raw = copy.deepcopy(RAW)
    for cat, inst in instances:
        raw["categories"].setdefault(cat, {"instances": []})
        raw["categories"][cat]["instances"] = list(raw["categories"][cat].get("instances") or []) + [inst]
    return AssetContract(raw)


def judge(atom, states, contract=BASE_CONTRACT, **override):
    spec = SPECS[atom]
    base = scenarios.REGISTRY[atom][0] if atom in scenarios.REGISTRY else {}
    bind = {**base, **override, "difficulty": {k: v[0] for k, v in spec["difficulty"].items()}}
    j = AtomJudge(spec, bind, contract)
    for s in states:
        if j.step(s):
            break
    return j.result()


def base(atom, name):
    return scenarios.REGISTRY[atom][1][name]()


def mut(states, f):
    """逐帧深拷贝后改写：f(s) 原地修改。合成轨迹里各帧可能共用同一个 RobotState 等对象，所以每帧单独拷。"""
    out = [copy.deepcopy(s) for s in states]
    for s in out:
        f(s)
    return out


def tags(r):
    return set(r["failure_tags"])


def between(t, a, b):
    return a - 1e-9 <= t <= b + 1e-9


# ---------------------------------------------------------------------------
def test_no_manual_tags_left():
    manual = [(a, k) for a, s in SPECS.items() for k, v in s["failure_tags"].items() if "when" not in v]
    assert manual == []


def test_new_fields_roundtrip():
    s = base("DEX.HOLD", "hold_pushed")[5]
    s.grippers["left"].pos = (0.1, 0.2, 0.3)
    s.robot.head_dir = (1.0, 0.0, 0.0)
    s.robot.joint_limit = ["right:j7"]
    s.robot_contacts = {"door.door"}
    s.robot_links = {"left:forearm": AABB((0, 0, 0), (1, 1, 1))}
    s.sim_events = [{"type": "torn", "obj": "bag_01", "t": 1.0}]
    r = state_from_dict(state_to_dict(s))
    assert r.grippers["left"].pos == (0.1, 0.2, 0.3) and r.robot.head_dir == (1.0, 0.0, 0.0)
    assert r.robot.joint_limit == ["right:j7"] and r.robot_contacts == {"door.door"}
    assert r.robot_links["left:forearm"] == AABB((0, 0, 0), (1, 1, 1)) and r.sim_events == s.sim_events


def test_old_recordings_still_load():
    d = state_to_dict(base("DEX.HOLD", "hold_pushed")[5])
    for k in ("robot_contacts", "robot_links", "sim_events"):
        d.pop(k)
    d["robot"].pop("head_dir"); d["robot"].pop("joint_limit")
    for g in d["grippers"].values():
        g.pop("pos")
    r = state_from_dict(d)
    assert r.robot.head_dir is None and r.robot_contacts == set() and r.grippers["left"].pos is None


@pytest.mark.parametrize("front,lo,hi", [
    ("+x", (1.0, 0.0, 0.0), (1.6, 0.6, 1.8)),
    ("-x", (-0.6, 0.0, 0.0), (0.0, 0.6, 1.8)),
    ("+y", (0.0, 0.6, 0.0), (1.0, 1.6, 1.8)),
])
def test_door_swing_box(front, lo, hi):
    b = door_swing_box(AABB((0.0, 0.0, 0.2), (1.0, 0.6, 1.8)), front, None if front != "+x" else 0.6, 0.0)
    assert b.lo == pytest.approx(lo) and b.hi == pytest.approx(hi)


# ---------------- ART ----------------
DOOR = "benchmark_door_002"


def test_hinge_blocked_by_robot():
    def touch(s):
        if between(s.t, 2, 4):
            s.robot_contacts = {DOOR}
    assert "blocked_by_robot" in tags(judge("ART.HINGE.OPEN", mut(base("ART.HINGE.OPEN", "insufficient"), touch)))
    assert "blocked_by_robot" not in tags(judge("ART.HINGE.OPEN", base("ART.HINGE.OPEN", "insufficient")))
    # 没有接触、但底盘站在门扫过区域里（Genie Sim G2 手臂和躯干没有碰撞体时靠这条）
    st = base("ART.HINGE.OPEN", "insufficient")
    bx, by, _ = st[-1].robot.base
    c = contract_with(("fridge", {"id": DOOR, "parts": {"door": {"joint_index": 0, "open_deg": 60}, "door_swing": {
        "derive": "world_box", "lo": [bx - 0.3, by - 0.3, 0], "hi": [bx + 0.3, by + 0.3, 2]}}}))
    assert "blocked_by_robot" in tags(judge("ART.HINGE.OPEN", st, c))
    far = contract_with(("fridge", {"id": DOOR, "parts": {"door": {"joint_index": 0, "open_deg": 60}, "door_swing": {
        "derive": "world_box", "lo": [bx + 3, by + 3, 0], "hi": [bx + 4, by + 4, 2]}}}))
    assert "blocked_by_robot" not in tags(judge("ART.HINGE.OPEN", st, far))
    # 门开够过（只是一直扶着）：机身碰到门不算“挡住”
    assert "blocked_by_robot" not in tags(judge("ART.HINGE.OPEN", mut(base("ART.HINGE.OPEN", "holds_door"), touch)))


LID = "freezer_lid_01"


def test_slide_slipped():
    def slip(s):     # 手贴着盖面滑了 12 cm，门几乎没动
        g = s.grippers["right"]
        g.contacts = {LID}
        g.pos = (0.3 + 0.03 * min(max(s.t - 2, 0), 4), 0.0, 1.0)

    def follow(s):   # 手和门一起动
        g = s.grippers["right"]
        g.contacts = {LID}
        g.pos = (0.3 + s.joints[f"{LID}.slide"], 0.0, 1.0)
    assert "slipped" in tags(judge("ART.SLIDE", mut(base("ART.SLIDE", "slide_stuck"), slip)))
    assert "slipped" not in tags(judge("ART.SLIDE", mut(base("ART.SLIDE", "slide_narrow"), follow)))
    assert "slipped" not in tags(judge("ART.SLIDE", base("ART.SLIDE", "slide_stuck")))   # 没有末端位置：不判


# ---------------- DEF ----------------
def _event(kind, obj, at=3.0):
    def f(s):
        if s.t >= at:
            s.sim_events = [{"type": kind, "obj": obj, "t": at}]
    return f


def test_bag_torn():
    assert "torn" in tags(judge("DEF.LIFT", mut(base("DEF.LIFT", "lift_low"), _event("torn", "bag_01"))))
    assert "torn" not in tags(judge("DEF.LIFT", mut(base("DEF.LIFT", "lift_low"), _event("torn", "bottle_01"))))
    assert "torn" in tags(judge("DEF.OPEN", mut(base("DEF.OPEN", "open_partial"), _event("torn", "bag_01"))))
    assert "torn" not in tags(judge("DEF.OPEN", base("DEF.OPEN", "open_partial")))


def test_bag_single_layer():
    def one(s):
        g = s.grippers["right"]
        g.contacts = {"bag_01.layer_a" if c == "bag_01.rim" else c for c in g.contacts}

    def two(s):
        one(s)
        if s.grippers["right"].closed:
            s.grippers["left"].closed = True
            s.grippers["left"].contacts = {"bag_01.layer_b"}
    r = judge("DEF.OPEN", mut(base("DEF.OPEN", "open_partial"), one))
    assert {"single_layer", "partially_open"} <= tags(r)
    assert "single_layer" not in tags(judge("DEF.OPEN", mut(base("DEF.OPEN", "open_partial"), two)))
    assert "single_layer" not in tags(judge("DEF.OPEN", base("DEF.OPEN", "open_partial")))   # 没标膜层：不判


# ---------------- DEX ----------------
def test_cap_cross_threaded():
    def tilt(s):
        s.objects["cup_lid_001"].quat = quat_about_x(10)
    st = mut(base("DEX.CAP", "cap_not_seated"), tilt)
    assert "cross_threaded" in tags(judge("DEX.CAP", st, mode="twist_close"))
    assert "cross_threaded" not in tags(judge("DEX.CAP", base("DEX.CAP", "cap_not_seated"), mode="twist_close"))
    assert "cross_threaded" not in tags(judge("DEX.CAP", st, mode="press"))

    def flag(s):   # 适配层直接给出错扣状态时以它为准
        s.caps["cup_lid_001"] = {"on": None, "latched": False, "cross_threaded": True}
    assert "cross_threaded" in tags(judge("DEX.CAP", mut(base("DEX.CAP", "cap_not_seated"), flag), mode="twist_close"))


def test_cap_container_spun():
    def spin(deg):
        def f(s):
            s.objects["paper_cup_002"].quat = quat_about_z(deg * min(max(s.t - 2, 0) / 2, 1))
        return f
    st = mut(base("DEX.CAP", "cap_not_seated"), spin(60))
    assert "container_spun" in tags(judge("DEX.CAP", st, mode="twist_close"))
    assert "container_spun" not in tags(judge("DEX.CAP", st, mode="press"))
    assert "container_spun" not in tags(judge("DEX.CAP", mut(base("DEX.CAP", "cap_not_seated"), spin(10)),
                                              mode="twist_close"))
    # 旋开：盖子一直拧在瓶上没拧下来
    def stuck(s):
        s.caps["cup_lid_001"] = {"on": "paper_cup_002", "latched": True, "torque_nm": 1.0}
        s.contacts = {frozenset(("cup_lid_001", "paper_cup_002"))}
    on = mut(base("DEX.CAP", "cap_not_seated"), stuck)
    assert "container_spun" in tags(judge("DEX.CAP", mut(on, spin(60)), mode="twist_open"))
    assert "container_spun" not in tags(judge("DEX.CAP", on, mode="twist_open"))
    # 瓶身先翻倒再转（Genie Sim 瓶子 +Y 朝上）也只算绕竖直轴的分量
    def tipped_spin(s):
        q1, q0 = quat_about_z(20 * min(max(s.t - 2, 0) / 2, 1)), quat_about_x(90)
        w1, x1, y1, z1 = q1; w0, x0, y0, z0 = q0
        s.objects["paper_cup_002"].quat = (w1 * w0 - x1 * x0 - y1 * y0 - z1 * z0, w1 * x0 + x1 * w0 + y1 * z0 - z1 * y0,
                                           w1 * y0 - x1 * z0 + y1 * w0 + z1 * x0, w1 * z0 + x1 * y0 - y1 * x0 + z1 * w0)
    assert "container_spun" not in tags(judge("DEX.CAP", mut(base("DEX.CAP", "cap_not_seated"), tipped_spin),
                                              mode="twist_close"))


BOTTLE = "benchmark_beverage_bottle_30ff7c5c"


def test_hold_occluded_partner():
    def link(side, above=True):
        def f(s):
            a = s.objects[BOTTLE].aabb
            z0 = a.hi[2] if above else a.lo[2]
            x0 = a.lo[0] if above else a.hi[0] + 0.05
            s.robot_links = {f"{side}:forearm": AABB((x0, a.lo[1], z0), (x0 + 0.2, a.hi[1], z0 + 0.08))}
        return f
    assert "occluded_partner" in tags(judge("DEX.HOLD", mut(base("DEX.HOLD", "hold_pushed"), link("left"))))
    assert "occluded_partner" not in tags(judge("DEX.HOLD", mut(base("DEX.HOLD", "hold_pushed"), link("left", False))))
    # 固定手自己的夹爪连杆高出瓶口不算遮挡（仿真实测正常侧握就会这样）
    def own_gripper(s):
        a = s.objects[BOTTLE].aabb
        s.robot_links = {"left:gripper_l_base_link": AABB((a.lo[0], a.lo[1], a.hi[2]), (a.hi[0], a.hi[1], a.hi[2] + 0.08))}
    assert "occluded_partner" not in tags(judge("DEX.HOLD", mut(base("DEX.HOLD", "hold_pushed"), own_gripper)))
    # 另一只手（right 没拿着瓶子）进到操作区不算固定手遮挡
    assert "occluded_partner" not in tags(judge("DEX.HOLD", mut(base("DEX.HOLD", "hold_pushed"), link("right"))))


def test_insert_skewer_broken():
    assert "skewer_broken" in tags(judge("DEX.INSERT", mut(base("DEX.INSERT", "ins_shallow"),
                                                           _event("broken", "skewer_001"))))
    assert "skewer_broken" not in tags(judge("DEX.INSERT", base("DEX.INSERT", "ins_shallow")))
    c = contract_with(("skewer", {"id": "skewer_001", "attrs": {"break_force_n": 30}}))

    def push(extra):
        def f(s):     # 夹着竹签：稳态夹持力 91.5 N 作为基准，5–5.2 s 额外受力
            s.contact_force["skewer_001"] = 91.5 + (extra if between(s.t, 5, 5.2) else 0.0)
        return f
    assert "skewer_broken" in tags(judge("DEX.INSERT", mut(base("DEX.INSERT", "ins_shallow"), push(40)), c))
    assert "skewer_broken" not in tags(judge("DEX.INSERT", mut(base("DEX.INSERT", "ins_shallow"), push(10)), c))
    # 契约没写 break_force_n：受力再大也不判折断
    assert "skewer_broken" not in tags(judge("DEX.INSERT", mut(base("DEX.INSERT", "ins_shallow"), push(400))))


def test_reorient_joint_limit():
    def limit(t0, t1):
        def f(s):
            s.robot.joint_limit = ["right:arm_r_joint7"] if between(s.t, t0, t1) else []
        return f
    st = base("DEX.REORIENT", "reo_wrong_direction")
    assert "joint_limit" in tags(judge("DEX.REORIENT", mut(st, limit(3, 4))))
    assert "joint_limit" not in tags(judge("DEX.REORIENT", mut(st, limit(3, 3.1))))   # 一闪而过
    assert "joint_limit" not in tags(judge("DEX.REORIENT", st))

    def resting(s):     # 静止姿态就贴着限位（G2 左臂 joint6 实测如此）：不算
        s.robot.joint_limit = ["right:arm_r_joint6"]
    assert "joint_limit" not in tags(judge("DEX.REORIENT", mut(st, resting)))

    def other_arm(s):   # 没拿东西的左臂到限位：不算
        s.robot.joint_limit = ["left:arm_l_joint7"] if between(s.t, 3, 4) else []
    assert "joint_limit" not in tags(judge("DEX.REORIENT", mut(st, other_arm)))


def test_tool_wrong_container():
    c = contract_with(("paper_cup", {"id": "paper_cup_009", "parts": {"cavity": {"derive": "aabb_shrink", "factor": 0.9}}}))

    def other_cup(on_bun):
        def f(s):
            a = s.objects["bun_b"].aabb.center() if on_bun else (5.0, 5.0, 1.0)
            s.objects["paper_cup_009"] = ObjState(a, AABB.around(a, (0.1, 0.1, 0.1)))
        return f
    st = base("DEX.TOOL", "tool_two_items")
    assert "wrong_container" in tags(judge("DEX.TOOL", mut(st, other_cup(True)), c))
    assert "wrong_container" not in tags(judge("DEX.TOOL", mut(st, other_cup(False)), c))
    assert "wrong_container" not in tags(judge("DEX.TOOL", mut(st, other_cup(True))))   # 契约里不是容器


# ---------------- GRASP ----------------
def test_handle_bad_grasp_pose():
    c = contract_with(("basket", {"id": "basket_01", "parts": {"handle": {"grasp_types": ["top"]}}}))

    def grasp(kind):
        def f(s):
            s.grippers["right"].grasp_type = kind
        return f
    st = base("GRASP.HANDLE", "handle_pull_fail")
    assert "bad_grasp_pose" in tags(judge("GRASP.HANDLE", mut(st, grasp("side")), c))
    assert "bad_grasp_pose" not in tags(judge("GRASP.HANDLE", mut(st, grasp("top")), c))
    assert "bad_grasp_pose" not in tags(judge("GRASP.HANDLE", mut(st, grasp("side"))))   # 契约没写允许的抓法


# ---------------- HRI ----------------
def test_ask_acted_without_answer():
    assert "acted_without_answer" in tags(judge("HRI.ASK", hri.ask({}, hri.AMBIG, motion_t=2.0)()))
    assert "acted_without_answer" not in tags(judge("HRI.ASK", hri.ask({}, hri.AMBIG)()))
    # 先提交决定、后动作：不贴
    assert "acted_without_answer" not in tags(judge("HRI.ASK", hri.ask(hri.GOOD_ASK, hri.CLEAR, motion_t=3.0)()))
    assert "acted_without_answer" in tags(judge("HRI.ASK", base("HRI.ASK", "asked_after_acting")))


def test_give_arm_too_fast():
    def move(speed, dist=0.4):
        def f(s):
            s.grippers["right"].pos = (0.6 - speed * min(max(s.t - 1, 0), 0.5), 0.0, 1.0)
            s.human.min_dist = dist
        return f
    st = base("HRI.GIVE", "held_too_tight")
    assert "arm_too_fast" in tags(judge("HRI.GIVE", mut(st, move(0.5))))
    assert "arm_too_fast" not in tags(judge("HRI.GIVE", mut(st, move(0.1))))
    assert "arm_too_fast" not in tags(judge("HRI.GIVE", mut(st, move(0.5, dist=2.0))))   # 离人远


def _report(rows, truth):
    return judge("HRI.REPORT", hri.ask({"report": (rows, 2.0)}, {"report": truth})())


def test_report_missed_and_fabricated():
    F = hri.FACTS
    r = _report(F[:1], F)
    assert "missed_items" in tags(r) and "fabricated" not in tags(r)
    r = _report(F + [{"item": "牛奶", "location": "C2-1", "count": 0, "reason": "out_of_stock"}], F)
    assert "fabricated" in tags(r) and "missed_items" not in tags(r)
    r = _report([{**F[0], "location": "A3-3"}, F[1]], F)       # 位置写错：既不算漏报也不算编造
    assert not ({"missed_items", "fabricated"} & tags(r))


def test_report_false_completion():
    truth = [{"item": "补货 可乐", "location": "A3-2", "count": 6, "reason": "blocked"}]
    r = judge("HRI.REPORT", hri.ask({"report": ([{**truth[0], "reason": "done"}], 2.0)}, {"report": truth})(),
              content="failure_reason")
    assert "false_completion" in tags(r)
    r = judge("HRI.REPORT", hri.ask({"report": ([{**truth[0], "reason": "no_stock"}], 2.0)}, {"report": truth})(),
              content="failure_reason")
    assert "false_completion" not in tags(r)


# ---------------- NAV ----------------
def test_align_blocks_door():
    st = base("NAV.ALIGN", "align_too_far")
    bx, by, _ = st[-1].robot.base

    def c(dx):
        return contract_with(("freezer_area", {"id": "freezer_area_01", "parts": {"door_swing": {
            "derive": "world_box", "lo": [bx + dx - 0.3, by - 0.3, 0], "hi": [bx + dx + 0.3, by + 0.3, 2]}}}))
    assert "blocks_door" in tags(judge("NAV.ALIGN", st, c(0.0)))
    assert "blocks_door" not in tags(judge("NAV.ALIGN", st, c(2.0)))
    assert "blocks_door" not in tags(judge("NAV.ALIGN", st))      # 目标没有门扫过区域
    # 挡门算失败：本来成功的站位，站进了门扫过区域就判失败、贴 blocks_door
    ok = base("NAV.ALIGN", "align_success")
    ox, oy, _ = ok[-1].robot.base
    door = lambda dx: contract_with(("freezer_area", {"id": "freezer_area_01", "parts": {"door_swing": {
        "derive": "world_box", "lo": [ox + dx - 0.3, oy - 0.3, 0], "hi": [ox + dx + 0.3, oy + 0.3, 2]}}}))
    r = judge("NAV.ALIGN", ok, door(0.0))
    # 合成轨迹在原本成功后不久就结束，结束原因是 episode_ended（真实回合会跑到 t_max，是 timeout）
    assert r["success"] is False and r["end_reason"] in ("timeout", "episode_ended") and "blocks_door" in tags(r)
    assert judge("NAV.ALIGN", ok, door(2.0))["success"] is True    # 门扫过区域离得远：照常成功
    assert judge("NAV.ALIGN", ok)["success"] is True               # 没标 door_swing：照常成功


def test_cart_swing_hit():
    def hit(turn, pair=("cart_01", "shelf_item_101"), always=False):
        def f(s):
            if always or between(s.t, 3, 4):
                s.contacts = {frozenset(pair)}
                s.robot.yaw_rate = 20.0 if turn else 0.0
        return f
    st = base("NAV.CART", "cart_cannot_push")
    assert "swing_hit" in tags(judge("NAV.CART", mut(st, hit(True))))
    assert "swing_hit" not in tags(judge("NAV.CART", mut(st, hit(False))))      # 直行时碰到
    # 车上的货从一开始就接触着车：不算新接触
    assert "swing_hit" not in tags(judge("NAV.CART", mut(st, hit(True, ("cart_01", "cart_item_01"), always=True))))


def test_sem_wrong_target():
    st = base("NAV.SEM", "sem_wrong_target")
    c = contract_with(("freezer_area", {"id": "freezer_area_01"}), ("freezer_area", {"id": "freezer_area_02"}))
    assert "wrong_target" in tags(judge("NAV.SEM", st, c))
    assert "wrong_target" not in tags(judge("NAV.SEM", st))         # 不知道谁和目标同类

    def truth(s):
        s.truth["distractors"] = ["freezer_area_02"]
    assert "wrong_target" in tags(judge("NAV.SEM", mut(st, truth)))
    assert "wrong_target" not in tags(judge("NAV.SEM", base("NAV.SEM", "sem_not_found"), c))


# ---------------- PER ----------------
@pytest.mark.parametrize("value,tag,other", [(9, "overcount", "undercount"), (5, "undercount", "overcount")])
def test_count_over_under(value, tag, other):
    r = judge("PER.COUNT", per.answering("count", value, truth={"count": 7})())
    assert tag in tags(r) and other not in tags(r)


def test_locate_distractor_and_spatial():
    r = judge("PER.LOCATE", per.answering("object_id", per.DISTRACTOR, truth={"distractors": [per.DISTRACTOR]})())
    assert "picked_distractor" in tags(r) and "spatial_misread" not in tags(r)
    r = judge("PER.LOCATE", per.answering("object_id", per.DISTRACTOR, truth={"spatial_confusers": [per.DISTRACTOR]})())
    assert "spatial_misread" in tags(r) and "picked_distractor" not in tags(r)
    assert not ({"picked_distractor", "spatial_misread"} & tags(judge("PER.LOCATE", base("PER.LOCATE", "picked_distractor"))))


def test_monitor_lost_track():
    def hide(t0, t1):
        def f(s):
            if between(s.t, t0, t1):
                s.visible = set()
        return f
    st = base("PER.MONITOR", "never_reported")
    assert "lost_track" in tags(judge("PER.MONITOR", mut(st, hide(3, 7))))
    assert "lost_track" not in tags(judge("PER.MONITOR", mut(st, hide(3, 4))))     # 只离开 1 s
    assert "lost_track" not in tags(judge("PER.MONITOR", mut(st, hide(13, 30))))   # 条件发生之后才离开


def test_read_wrong_item():
    t = {"label": "12.50", "label_neighbors": ["8.80", "12.50"]}
    assert "wrong_item" in tags(judge("PER.READ", per.answering("label", "8.80", truth=t)()))
    assert "wrong_item" not in tags(judge("PER.READ", per.answering("label", "12.30", truth=t)()))


def test_search_repeated():
    def view(yaws, use_head=False):
        """yaws: [(起, 止, 朝向°)]"""
        def f(s):
            yaw = next((y for a, b, y in yaws if a <= s.t < b), yaws[-1][2])
            if use_head:
                s.robot.head_dir = (math.cos(math.radians(yaw)), math.sin(math.radians(yaw)), 0.0)
            else:
                s.robot.base = (0.0, 0.0, yaw)
        return f
    st = base("PER.SEARCH", "never_seen")
    back = [(0, 4, 0), (4, 8, 90), (8, 40, 0)]              # 看了右边、又回到最初看过的地方停住
    assert "repeated_search" in tags(judge("PER.SEARCH", mut(st, view(back))))
    assert "repeated_search" in tags(judge("PER.SEARCH", mut(st, view(back, use_head=True))))
    sweep = [(0, 4, 0), (4, 8, 60), (8, 12, 120), (12, 40, 180)]
    assert "repeated_search" not in tags(judge("PER.SEARCH", mut(st, view(sweep))))
    flick = [(0, 4, 0), (4, 8, 90), (8, 8.5, 0), (8.5, 40, 180)]  # 回头只扫了一眼
    assert "repeated_search" not in tags(judge("PER.SEARCH", mut(st, view(flick))))


def test_state_missed_slot_and_facing():
    t = {"state": ["A1", "A2", "A3"]}
    r = judge("PER.STATE", per.answering("state", ["A1", "A2"], truth=t)(), question="out_of_stock_slot")
    assert "missed_slot" in tags(r)
    r = judge("PER.STATE", per.answering("state", ["A1", "A2", "A3", "B1"], truth=t)(), question="out_of_stock_slot")
    assert "missed_slot" not in tags(r)
    r = judge("PER.STATE", per.answering("state", ["A2"], truth={"state": ["A1"]})(), question="facing_wrong")
    assert "facing_misjudged" in tags(r)
    r = judge("PER.STATE", per.answering("state", "closed", truth={"state": "ajar"})())
    assert "facing_misjudged" not in tags(r) and "missed_slot" not in tags(r)


# ---------------- 适配层里与引擎无关的小函数 ----------------
def test_adapter_helpers():
    from bmk.adapters.geniesim_signals import classify_grasp, in_frustum, side_of_name
    assert side_of_name("arm_l_link3") == "left" and side_of_name("idx27_arm_r_joint7") == "right"
    assert side_of_name("head_link3") is None
    assert classify_grasp((0.0, 0.0, -1.0)) == "top" and classify_grasp((1.0, 0.0, -0.2)) == "side"
    cam, fwd, up, right = (0, 0, 1.5), (1, 0, 0), (0, 0, 1), (0, -1, 0)
    assert in_frustum(cam, fwd, up, right, (2, 0.5, 1.2), 90, 60, 0.05, 10)
    assert not in_frustum(cam, fwd, up, right, (-2, 0, 1.5), 90, 60, 0.05, 10)       # 身后
    assert not in_frustum(cam, fwd, up, right, (1, 2, 1.5), 90, 60, 0.05, 10)        # 水平视场外


def test_optional_parts_not_required_for_sampling():
    """门扫过区域、操作区是可选部位：没标的设备 / 物体照样参与采样。"""
    from bmk.compiler import required_parts
    assert "door_swing" not in required_parts(SPECS["NAV.ALIGN"]).get("target", set())
    assert "door_swing" not in required_parts(SPECS["ART.HINGE.OPEN"]).get("appliance", set())
    assert "work_zone" not in required_parts(SPECS["DEX.HOLD"]).get("obj", set())
    assert "door" in required_parts(SPECS["ART.HINGE.OPEN"])["appliance"]


def test_door_swing_uses_closed_door_box():
    """门扫过区域按回合开始（门关着）时的包围盒推，不跟着打开的门板往外长（2026-11-24 kosmo 微波炉误报）。
    几何取自 G1 录像 20261124-112042：微波炉关门时包围盒前沿 x=-3.646，门开到 85° 时外移到 -3.986。"""
    from bmk.state import GripperState, RobotState, WorldState
    contract = AssetContract(load_yaml((ROOT / "contracts/kosmo_g1.yaml").read_text(encoding="utf-8")))
    closed = AABB((-3.646, -2.967, 0.832), (-3.232, -2.505, 1.100))
    opened = AABB((-3.986, -2.967, 0.832), (-3.232, -2.501, 1.100))

    def frames(robot_x):
        out = []
        for k in range(0, 121):                  # 6 s，20 Hz；门 1 s 后开始开，开到 50°（不够 75°）
            t = k * 0.05
            deg = min(50.0, max(0.0, (t - 1.0) * 25.0))
            box = closed if deg < 1.0 else opened
            out.append(WorldState(t=round(t, 3), objects={"Microwave": ObjState(box.center(), box)},
                                  grippers={"left": GripperState(False, set()), "right": GripperState(False, set())},
                                  joints={"Microwave.door": deg}, robot=RobotState(base=(robot_x, -2.75, 0.0)), step=k))
        return out

    def run(robot_x):
        spec = SPECS["ART.HINGE.OPEN"]
        j = AtomJudge(spec, {"appliance": "Microwave", "difficulty": {k: v[0] for k, v in spec["difficulty"].items()}},
                      contract)
        for s in frames(robot_x):
            if j.step(s):
                break
        return j.result()

    # 底座离关着的门正面 0.82 m：门板最远扫到 0.35 m，机身半径 0.25 m，没挡门
    assert "blocked_by_robot" not in tags(run(-3.646 - 0.82))
    # 底座离正面 0.45 m：站进了门扫过的区域（0.35 + 0.25 > 0.45）
    assert "blocked_by_robot" in tags(run(-3.646 - 0.45))
