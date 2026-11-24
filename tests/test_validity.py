"""bmk.validity：无效回合（仿真崩溃、服务断连、初始化没摆好）与被测模型自己的失败要分开。"""
import json

from bmk.validity import classify


def _episode(tmp_path, result=None, sim_rc=0, server_alive=1, server_log="", logs=None):
    hook, work = tmp_path / "hook", tmp_path / "work"
    hook.mkdir()
    work.mkdir()
    if result is not None:
        (hook / "20261123-000000_task").mkdir()
        (hook / "20261123-000000_task" / "result.json").write_text(json.dumps(result))
    if sim_rc is not None:
        (work / "sim_rc").write_text(str(sim_rc))
    if server_alive is not None:
        (work / "server_alive").write_text(str(server_alive))
    (work / "server.log").write_text(server_log)
    for name, events in (logs or {}).items():
        (work / name).write_text("".join(json.dumps(e) + "\n" for e in events))
    return hook, work


OK = {"errors": [], "valid": True, "platform": {"finished": False, "canceled": True}}


def test_normal_failure_is_valid(tmp_path):
    # StepOut 判负、被测模型没完成：有效回合
    v = classify(*_episode(tmp_path, OK, logs={"wam_log.jsonl": [{"event": "connection_closed", "error": "x"}]}))
    assert v["valid"] and v["reasons"] == []


def test_missing_result_is_sim_crash(tmp_path):
    v = classify(*_episode(tmp_path, None, sim_rc=139))
    assert not v["valid"] and v["kinds"] == ["sim"]
    assert "139" in v["reasons"][0]["reason"]


def test_sim_timeout(tmp_path):
    v = classify(*_episode(tmp_path, OK, sim_rc=124))
    assert not v["valid"] and v["kinds"] == ["sim"]


def test_episode_exception_but_ik_is_models_fault(tmp_path):
    (tmp_path / "a").mkdir()
    (tmp_path / "b").mkdir()
    ik = dict(OK, errors=["回合异常终止：IKConvergenceError: Hard IK did not converge for right"])
    assert classify(*_episode(tmp_path / "a", ik))["valid"]
    crash = dict(OK, errors=["回合异常终止：RuntimeError: PhysX scene lost"])
    v = classify(*_episode(tmp_path / "b", crash))
    assert not v["valid"] and v["kinds"] == ["sim"]


def test_server_died(tmp_path):
    v = classify(*_episode(tmp_path, OK, server_alive=0))
    assert not v["valid"] and v["kinds"] == ["service"]


def test_server_traceback(tmp_path):
    log = "ok\nTraceback (most recent call last):\n  File x\nsubprocess.TimeoutExpired: claude timed out\n"
    v = classify(*_episode(tmp_path, OK, server_log=log))
    assert not v["valid"] and "TimeoutExpired" in v["reasons"][0]["reason"]


def test_bridge_service_error(tmp_path):
    v = classify(*_episode(tmp_path, OK, logs={"wam_log.jsonl": [{"event": "service_error", "where": "step"}]}))
    assert not v["valid"] and v["kinds"] == ["service"]


def test_claude_api_failure_vs_bad_answer(tmp_path):
    api = {"event": "decision", "meta": {"error": "claude 输出不是 JSON（退出码 1）"}}
    bad_answer = {"event": "decision", "meta": {"error": "回复里没有技能 JSON"}}
    (tmp_path / "a").mkdir()
    (tmp_path / "b").mkdir()
    assert not classify(*_episode(tmp_path / "a", OK, logs={"agent_log.jsonl": [api]}))["valid"]
    assert classify(*_episode(tmp_path / "b", OK, logs={"agent_log.jsonl": [bad_answer]}))["valid"]


def test_init_invalid(tmp_path):
    v = classify(*_episode(tmp_path, dict(OK, valid=False)))
    assert not v["valid"] and v["kinds"] == ["init"]


def test_several_reasons_collected(tmp_path):
    v = classify(*_episode(tmp_path, None, sim_rc=124, server_alive=0))
    assert v["kinds"] == ["service", "sim"] and len(v["reasons"]) == 3


def test_repeated_reconnect_errors_merged(tmp_path):
    ev = [{"event": "service_error", "where": "connect_wam", "error": "refused", "wall": w} for w in (1.0, 2.0, 3.0)]
    v = classify(*_episode(tmp_path, OK, logs={"wam_log.jsonl": ev}))
    assert not v["valid"] and len(v["reasons"]) == 1 and v["reasons"][0]["count"] == 3


def test_preflight_failure_skips_sim_checks(tmp_path):
    hook, work = _episode(tmp_path, None, sim_rc=None, server_alive=None)
    (work / "preflight_failed").write_text("OpenWAM ws://127.0.0.1:18849 连不上：ConnectionRefusedError")
    v = classify(hook, work)
    assert not v["valid"] and v["kinds"] == ["service"] and len(v["reasons"]) == 1
