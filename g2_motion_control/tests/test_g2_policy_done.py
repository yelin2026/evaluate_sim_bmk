"""policy_done.install_hook：被测方宣布完成 / 放弃后再等几秒判定，没过就判失败结束（假 StepOut / 判定器，不开 Isaac）。"""
import json
import sys
import types

import pytest


class StepOut:
    def __init__(self):
        self._done_flag = False
        self.progress_info = {}

    def is_running(self):
        return True

    def update(self, delta_time):
        return self._done_flag


class Judge:
    def __init__(self):
        self.done, self.success, self.end_reason = False, None, None
        self.ctx = types.SimpleNamespace(now=types.SimpleNamespace(t=0.0))

    def _finish(self, ok, reason):
        self.done, self.success, self.end_reason = True, ok, reason


@pytest.fixture
def setup(monkeypatch, tmp_path):
    ca = types.ModuleType("common_actions")
    ca.StepOut = type("StepOut", (StepOut,), {})
    names = ["geniesim_benchmark", "geniesim_benchmark.plugins", "geniesim_benchmark.plugins.ader",
             "geniesim_benchmark.plugins.ader.action"]
    for n in names:
        monkeypatch.setitem(sys.modules, n, types.ModuleType(n))
    sys.modules["geniesim_benchmark.plugins.ader.action"].common_actions = ca
    monkeypatch.setitem(sys.modules, "geniesim_benchmark.plugins.ader.action.common_actions", ca)
    from g2_motion_control import policy_done as gl
    judge = Judge()
    active = [types.SimpleNamespace(judge=judge)]
    path = tmp_path / "policy_done"
    gl.install_hook(active, str(path), 5.0)
    return ca.StepOut, judge, path


def run(cls, judge, t_end, dt=0.5):
    so = cls()
    while judge.ctx.now.t < t_end and not so._done_flag:
        so.update(dt)
        judge.ctx.now.t += dt
    return so


def test_no_file_no_effect(setup):
    cls, judge, _ = setup
    so = run(cls, judge, 60)
    assert not so._done_flag and not judge.done


def test_complete_unverified_ends_after_grace(setup):
    cls, judge, path = setup
    path.write_text(json.dumps({"status": "complete"}))
    judge.ctx.now.t = 10.0
    so = run(cls, judge, 60)
    assert so._done_flag and judge.end_reason == "policy_complete_unverified" and judge.success is False
    assert 15.0 <= judge.ctx.now.t <= 16.0


def test_abandon_reason(setup):
    cls, judge, path = setup
    path.write_text(json.dumps({"status": "abandon"}))
    run(cls, judge, 60)
    assert judge.end_reason == "policy_abandon"


def test_judge_success_within_grace_kept(setup):
    cls, judge, path = setup
    path.write_text(json.dumps({"status": "complete"}))
    so = cls()
    so.update(0.5)                    # 看到文件，开始计时
    judge._finish(True, "success")    # 宽限期内判定成功
    judge.ctx.now.t = 30.0
    so.update(0.5)
    assert judge.success is True and judge.end_reason == "success" and not so._done_flag


def test_agent_writer(tmp_path):
    from g2_motion_control.policy_done import write_from_chunk
    p = str(tmp_path / "done")
    chunk = types.SimpleNamespace(metadata={"status": "running"})
    assert not write_from_chunk(p, chunk)
    chunk.metadata["status"] = "planner_abandoned"
    assert write_from_chunk(p, chunk, 7) and json.load(open(p))["status"] == "abandon"
    assert not write_from_chunk(p, chunk)          # 已存在不覆盖
