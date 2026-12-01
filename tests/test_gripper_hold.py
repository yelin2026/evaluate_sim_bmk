"""夹爪“拿着”的判据和开局抓持初始化（能力冒烟 BMK 第 3 节第 8、9 条，2026-12-01）。

8：原判据“合爪 + 指面接触”把合着爪推东西、拿着笔推时指面碰到别的物体都算成拿着。现在适配层给 GripperState.held
   （两侧接触法向相对 = 物体夹在两指之间），谓词按它判；适配层不给（held=None）时退回原判据。
9：BMK_INIT 的 holding：钩子替策略合爪一直到前置状态核对完，再把夹爪交还给策略。
"""
import pytest

from bmk.adapters.geniesim_hook import grasped_objects
from bmk.adapters.geniesim_init import GRIP_RELEASE_MAX_S, GenieSimInit
from bmk.contract import AssetContract
from bmk.predicates import EvalContext, eval_expr
from bmk.state import AABB, GripperState, ObjState, WorldState, state_from_dict, state_to_dict

L1, L2, BASE = "/G2/gripper_r_support_link1", "/G2/gripper_r_support_link2", "/G2/gripper_r_base_link"


# ---------------- 适配层：接触法向 → 真被夹住的物体 ----------------
def test_pinch_between_two_fingers_is_held():
    assert grasped_objects({"box": {L1: (0, 1, 0), L2: (0, -1, 0)}}) == {"box"}


def test_wide_object_fingers_at_open_limit_still_held():
    # 宽盒子：关节被挡在张开端（closed 靠 _grip_commanded），两侧指面仍从相反方向压着盒子
    assert grasped_objects({"box": {L1: (0.1, 0.9, 0.0), L2: (-0.1, -0.95, 0.05), BASE: (1, 0, 0)}}) == {"box"}


def test_fist_push_not_held():
    # 合着爪用指尖 / 指背推：两指接触法向都朝推的方向
    assert grasped_objects({"box": {L1: (1, 0.05, 0), L2: (0.98, -0.05, 0)}}) == set()


def test_single_side_contact_not_held():
    # 手里拿着笔，别的积木蹭到一侧指面：只有一个连杆接触
    assert grasped_objects({"pen": {L1: (0, 1, 0), L2: (0, -1, 0)}, "block": {L2: (0, 1, 0)}}) == {"pen"}


def test_perpendicular_contacts_not_held():
    # 一指和掌根碰在盒子两个相邻面上（法向垂直）：没夹住
    assert grasped_objects({"box": {L1: (0, 1, 0), BASE: (1, 0, 0)}}) == set()


def test_zero_normal_ignored():
    assert grasped_objects({"box": {L1: (0, 0, 0), L2: (0, -1, 0)}}) == set()


# ---------------- GripperState.holds ----------------
def test_holds_fallback_without_adapter_held():
    g = GripperState(True, {"box"})
    assert g.holds("box") and not g.holds("cup")
    assert not GripperState(False, {"box"}).holds("box")


def test_holds_uses_adapter_held():
    g = GripperState(True, {"pen", "block"}, held={"pen"})
    assert g.holds("pen") and not g.holds("block")
    assert g.held_objects() == {"pen"}
    assert not GripperState(False, {"pen"}, held={"pen"}).holds("pen")


def test_holds_parts_and_whole():
    g = GripperState(True, {"fridge.handle"}, held={"fridge"})
    assert g.holds("fridge.handle") and g.holds("fridge", whole=True)
    assert not GripperState(True, {"fridge.handle"}, held=set()).holds("fridge", whole=True)


def test_state_roundtrip_keeps_held():
    s = WorldState(0.0, {}, {"right": GripperState(True, {"a", "b"}, held={"a"}), "left": GripperState(False)})
    d = state_to_dict(s)
    assert d["grippers"]["right"]["held"] == ["a"] and "held" not in d["grippers"]["left"]
    s2 = state_from_dict(d)
    assert s2.grippers["right"].held == {"a"} and s2.grippers["left"].held is None


# ---------------- 谓词 ----------------
def _ctx(grippers):
    c = AssetContract({"version": "t", "categories": {"x": {"instances": [{"id": i} for i in ("box", "pen", "block")]}}})
    ctx = EvalContext({"obj": "box", "tool": "pen", "other": "block", "grp": ["box", "block"]}, c)
    p = (0.5, 0.0, 0.8)
    objs = {k: ObjState(p, AABB.around(p, (0.03, 0.03, 0.03))) for k in ("box", "pen", "block")}
    ctx.push(WorldState(0.0, objs, grippers))
    return ctx


def test_predicates_fist_push_is_not_grasp():
    ctx = _ctx({"right": GripperState(True, {"box"}, held=set()), "left": GripperState(False)})
    assert not eval_expr({"holding": {"obj": "$obj"}}, ctx)
    assert eval_expr({"not_holding": {"obj": "$obj"}}, ctx)
    assert not eval_expr({"holding_other": {"than": "$tool"}}, ctx)


def test_predicates_tool_push_holds_tool_only():
    ctx = _ctx({"right": GripperState(True, {"pen", "block"}, held={"pen"}), "left": GripperState(False)})
    assert eval_expr({"holding": {"obj": "$tool"}}, ctx)
    assert not eval_expr({"holding": {"obj": "$other"}}, ctx)
    assert not eval_expr({"holding_other": {"than": "$tool"}}, ctx)
    assert eval_expr({"holding_count": {"group": "$grp", "n": 0}}, ctx)


def test_predicates_real_grasp_still_detected():
    ctx = _ctx({"right": GripperState(True, {"box"}, held={"box"}), "left": GripperState(False)})
    assert eval_expr({"holding": {"obj": "$obj", "hand": "right"}}, ctx)
    assert eval_expr({"holding_other": {"than": "$tool"}}, ctx)
    assert eval_expr({"holding_count": {"group": "$grp", "n": 1}}, ctx)


# ---------------- 开局抓持：核对完才把夹爪交还策略 ----------------
class _Reader:
    robot_root = "/G2"


def _init(monkeypatch):
    it = GenieSimInit(env=None, reader=_Reader(), steps=[], bindings={}, contract=None, settle_s=0.7, hold_lock_s=0.6)
    closes = []
    monkeypatch.setattr(it, "_close_gripper", lambda hand: closes.append(hand))
    it.grip_hands = {"right": "cs_held"}
    it.applied = [{"op": "holding", "status": "applied"}]
    return it, closes


def test_hook_keeps_gripper_closed_until_check(monkeypatch):
    it, closes = _init(monkeypatch)
    for t in (0.1, 0.6, 0.65, 0.69):          # 过了 hold_lock_s（0.6）还在替策略合爪
        it.tick(t)
    assert closes == ["right"] * 4
    it.check(WorldState(0.7, {}, {"right": GripperState(True, {"cs_held"}, held={"cs_held"})}))
    assert it.grip_released_t == 0.7 and it.applied[0]["grip_released_t"] == 0.7
    it.tick(0.75)
    assert len(closes) == 4                   # 核对完交还：不再盖掉策略的夹爪指令


def test_hook_releases_grip_if_check_never_runs(monkeypatch):
    it, closes = _init(monkeypatch)
    it.tick(0.7 + GRIP_RELEASE_MAX_S - 0.01)
    assert it.grip_released_t is None
    it.tick(0.7 + GRIP_RELEASE_MAX_S + 0.01)
    assert it.grip_released_t is not None and len(closes) == 1


def test_no_holding_step_no_override(monkeypatch):
    it, closes = _init(monkeypatch)
    it.grip_hands = {}
    it.tick(0.1)
    assert closes == []



# ---------------- 开局抓持的瞬移锁：物体跟着夹爪中心连杆的位姿走 ----------------
def test_follow_pose_tracks_wrist_rotation():
    import math
    from bmk.adapters.geniesim_init import follow_pose, relative_pose
    lp, lq = (0.5, -0.3, 1.0), (1.0, 0.0, 0.0, 0.0)
    rel = relative_pose(lp, lq, (0.5, -0.3, 0.95), (1.0, 0.0, 0.0, 0.0))     # 物体在连杆下方 5 cm
    h = math.radians(90) / 2
    q90x = (math.cos(h), math.sin(h), 0.0, 0.0)                               # 手腕绕 x 转 90°
    p, q, v, w = follow_pose(lp, q90x, *rel, prev=(lp, lq), dt=0.5)
    assert p == pytest.approx((0.5, -0.25, 1.0), abs=1e-9)                    # 下方 5 cm 转到 +y 方向
    assert q == pytest.approx(q90x)
    assert w == pytest.approx((math.pi, 0.0, 0.0))                            # 90° / 0.5 s
    assert v == pytest.approx((0.0, 0.0, math.pi * 0.05))                     # ω × r：r = (0, 0.05, 0)


def test_follow_pose_translation_velocity():
    from bmk.adapters.geniesim_init import follow_pose, relative_pose
    lq = (1.0, 0.0, 0.0, 0.0)
    rel = relative_pose((0, 0, 1), lq, (0.02, 0, 0.95), lq)
    p, q, v, w = follow_pose((0.1, 0, 1), lq, *rel, prev=((0, 0, 1), lq), dt=0.5)
    assert p == pytest.approx((0.12, 0, 0.95)) and v == pytest.approx((0.2, 0, 0)) and w == pytest.approx((0, 0, 0))
    assert follow_pose((0.1, 0, 1), lq, *rel)[2] == (0.0, 0.0, 0.0)          # 第一步没有上一步位姿：速度 0
