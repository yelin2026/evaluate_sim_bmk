"""判定时限按控制步数计（2026-11-23 用户定）：模型推理慢、物理在推理期间继续走，不占时限。"""
import pytest

from bmk.contract import AssetContract
from bmk.judge import AtomJudge
from bmk.state import AABB, GripperState, ObjState, WorldState

SPEC = {"id": "TEST.HOLD", "version": "0", "related": ["$obj"], "init": [],
        "success": {"holding": {"obj": "$obj"}}, "t_max": 3, "t_hold": 0.5, "violations": [], "failure_tags": {}}
BIND = {"obj": "bottle", "difficulty": {}}


def _contract(hz):
    c = AssetContract({"version": "t", "categories": {"beverage_bottle": {"instances": [{"id": "bottle"}]}}})
    c.control_hz = hz
    return c


def _states(steps_per_s, grab_t, end=10.0):
    """仿真时间每秒只执行 steps_per_s 个控制步（推理慢、物理不暂停时就是这样）。"""
    out = []
    for i in range(int(end * 20) + 1):
        t = i * 0.05
        held = t >= grab_t
        p = (0.5, 0.0, 0.85)
        out.append(WorldState(t=round(t, 4), step=int(t * steps_per_s),
                              objects={"bottle": ObjState(p, AABB.around(p, (0.03, 0.03, 0.08)))},
                              grippers={"right": GripperState(held, {"bottle"} if held else set()),
                                        "left": GripperState(False)}))
    return out


def _run(j, st):
    for s in st:
        if j.step(s):
            break
    return j.result()


def test_slow_model_not_penalized_by_sim_time():
    """控制 30 Hz、时限 3 s = 90 步。模型慢，仿真每秒只走 10 步：第 5 s 抓住时才用了 50 步 → 成功。
    按仿真时间算会在 3 s 超时。"""
    st = _states(10, grab_t=5.0)
    by_steps = _run(AtomJudge(SPEC, BIND, _contract(30.0)), st)
    by_time = _run(AtomJudge(SPEC, BIND, _contract(None)), st)
    assert by_steps["success"] and by_steps["clock"] == "control_steps" and by_steps["t_max_steps"] == 90
    assert not by_time["success"] and by_time["end_reason"] == "timeout" and by_time["clock"] == "sim_time"


def test_step_deadline_still_times_out():
    r = _run(AtomJudge(SPEC, BIND, _contract(30.0)), _states(30, grab_t=99.0))
    assert r["end_reason"] == "timeout" and r["steps_used"] == pytest.approx(91, abs=2)


def test_hold_still_in_physics_time():
    """保持 0.5 s 按仿真时间：抓住后物理走了 0.5 s 就算保持够，与这期间执行了几步无关。"""
    r = _run(AtomJudge(SPEC, BIND, _contract(30.0)), _states(2, grab_t=1.0))
    assert r["success"] and r["first_achieved_t"] == pytest.approx(1.0) and r["hold_s"] >= 0.5


def test_platform_finished_truncates_hold():
    """平台判完成、当场结束回合：判据此刻成立、保持没满，判 success_platform_end；判据不成立的不改。"""
    j = AtomJudge(SPEC, BIND, _contract(30.0))
    for s in _states(30, grab_t=1.0, end=1.2):    # 1.0 s 抓住，1.2 s 回合被平台结束（保持 0.5 s 没满）
        j.step(s)
    j.platform_finished()
    r = j.result()
    assert r["success"] and r["end_reason"] == "success_platform_end" and r["hold_truncated"] and r["platform_end"]
    j2 = AtomJudge(SPEC, BIND, _contract(30.0))
    for s in _states(30, grab_t=99.0, end=1.2):
        j2.step(s)
    j2.platform_finished()
    assert j2.result()["end_reason"] == "episode_ended"
