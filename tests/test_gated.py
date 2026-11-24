"""前置条件满足后才开始计时（bmk/gated.py，2026-11-23 用户定）。"""
import pytest

from bmk.contract import AssetContract
from bmk.gated import GatedAtomJudge, start_conditions
from bmk.judge import AtomJudge
from bmk.state import AABB, GripperState, ObjState, WorldState

CONTRACT = AssetContract({"version": "t", "categories": {"beverage_bottle": {"instances": [{"id": "bottle"}]}}})
BIND = {"obj": "bottle", "difficulty": {}}
SPEC = {   # 一张“放下”类的小卡：前置 = 右手抓着；成功 = 松手；时限 3 s
    "id": "TEST.RELEASE", "version": "0", "related": ["$obj"],
    "init": [{"robot_pose": {"near": "$obj", "dist": [0.4, 0.6]}}, {"holding": {"hand": "right", "obj": "$obj"}}],
    "success": {"not_holding": {"obj": "$obj"}},
    "t_max": 3, "t_hold": 0.5, "violations": [], "failure_tags": {},
}


def _states(grab_t=None, release_t=None, end=12.0):
    out = []
    for i in range(int(end * 20) + 1):
        t = i * 0.05
        held = grab_t is not None and t >= grab_t and (release_t is None or t < release_t)
        p = (0.5, 0.0, 0.85)
        out.append(WorldState(t=round(t, 4), objects={"bottle": ObjState(p, AABB.around(p, (0.03, 0.03, 0.08)))},
                              grippers={"right": GripperState(held, {"bottle"} if held else set()),
                                        "left": GripperState(False)}))
    return out


def _run(judge, states):
    for s in states:
        if judge.step(s):
            break
    return judge.result()


def test_start_conditions_skip_robot_pose():
    assert start_conditions(SPEC, BIND, CONTRACT) == [{"holding": {"obj": "bottle", "hand": "right"}}]


def test_clock_starts_when_precondition_met():
    """5 s 才抓住、7 s 松手。从回合开始算：还没抓“已松手”就成立，一开场就判成功（错的）；
    从抓住算：2 s 后松手 → 7 s 达成，判成功（对的）。"""
    st = _states(grab_t=5.0, release_t=7.0)
    plain = _run(AtomJudge(SPEC, BIND, CONTRACT), st)
    gated = _run(GatedAtomJudge(SPEC, BIND, CONTRACT), st)
    assert plain["success"] is True and plain["first_achieved_t"] < 1.5
    assert gated["success"] is True and gated["started_t"] == pytest.approx(5.0)
    assert gated["first_achieved_t"] == pytest.approx(7.0)      # 换回回合时间


def test_timeout_counts_from_start():
    st = _states(grab_t=5.0, release_t=None)
    r = _run(GatedAtomJudge(SPEC, BIND, CONTRACT), st)
    assert r["end_reason"] == "timeout" and r["end_t"] == pytest.approx(5.0 + 3.0, abs=0.06)


def test_never_met_is_not_started_not_failure_reason():
    r = _run(GatedAtomJudge(SPEC, BIND, CONTRACT), _states())
    assert r["end_reason"] == "not_started" and r["started_t"] is None and r["violations"] == []


def test_card_without_object_preconditions_behaves_like_atom_judge():
    spec = {**SPEC, "init": [{"robot_pose": {"near": "$obj", "dist": [0.4, 0.6]}}]}
    st = _states(grab_t=5.0, release_t=7.0)
    a, g = _run(AtomJudge(spec, BIND, CONTRACT), st), _run(GatedAtomJudge(spec, BIND, CONTRACT), st)
    assert g["started_t"] is not None and g["started_t"] < 0.3 and g["start_mode"] == "settle"   # 场景落稳即开始
    assert (a["success"], a["end_reason"], a["first_achieved_t"]) == (g["success"], g["end_reason"], g["first_achieved_t"])


def test_chain_starts_at_previous_success_and_stops_after_failure():
    """链式计时（CALVIN / Genie Sim）：从上一步判成功的时刻开始；上一步没成，这张不开始。"""
    st = _states(grab_t=5.0, release_t=7.0)
    spec = {**SPEC, "init": []}
    r = _run(GatedAtomJudge(spec, BIND, CONTRACT, start="at", start_at=6.5), st)
    assert r["started_t"] == pytest.approx(6.5) and r["success"] and r["first_achieved_t"] == pytest.approx(7.0)
    r = _run(GatedAtomJudge(spec, BIND, CONTRACT, start="at", start_at=None), st)
    assert r["end_reason"] == "not_started" and "previous_step_failed" in r["failure_tags"]


def test_settle_mode_timeout_counts_from_settle():
    spec = {**SPEC, "init": [], "success": {"holding": {"obj": "$obj"}}, "t_hold": 0.5}
    r = _run(GatedAtomJudge(spec, BIND, CONTRACT, start="settle"), _states())
    assert r["end_reason"] == "timeout" and r["end_t"] == pytest.approx(r["started_t"] + 3.0, abs=0.06)


def test_end_t_fixed_at_decision_even_if_fed_more():
    """判完后继续 observe() 喂帧（视频里为了显示判据），end_t 仍是判定结束那一刻；链式下一张从这里起算。"""
    st = _states(grab_t=5.0, release_t=7.0)
    spec = {**SPEC, "init": []}
    j = GatedAtomJudge(spec, BIND, CONTRACT, start="at", start_at=6.5)
    for s in st:
        if not j.done:
            j.step(s)
        else:
            j.observe(s)
    assert j.result()["end_t"] == pytest.approx(7.5, abs=0.06)      # 7.0 达成 + 保持 0.5 s
