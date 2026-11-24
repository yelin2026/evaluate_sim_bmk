"""落地与运营指标。"""
import json

import pytest

from bmk.ops import load_runs, ops_report, poisson_ci


def test_poisson_ci_matches_exact_values():
    lo, hi = poisson_ci(10)                 # 精确（Garwood）区间 4.795–18.39
    assert lo == pytest.approx(4.795, abs=0.02) and hi == pytest.approx(18.39, abs=0.05)
    assert poisson_ci(0) == (0.0, 3.689)


def run(unit, ok, end_t, secs=None, viol=(), level="task"):
    r = {"success": ok, "end_t": end_t, "violations": [{"type": v} for v in viol]}
    r.update({"level": level, "id": unit} if level == "task" else {"atom": unit})
    return {"result": r, "valid": True, "model_secs": secs}


def test_interventions_throughput_and_two_clocks():
    runs = [run("GS01", True, 60, 30), run("GS01", True, 60, 30), run("GS01", False, 120, 60),
            run("GS01", True, 60, 30, viol=["damage"])]           # 成功但压坏商品：也要人管
    e = ops_report(runs, baseline={})["units"]["GS01"]
    assert e["items_per_episode"] == 2 and e["interventions"] == 2 and e["safety_events"] == 1
    assert e["sim"]["hours"] == pytest.approx(300 / 3600, abs=1e-4)
    assert e["sim"]["interventions_per_h"] == pytest.approx(24.0)
    assert e["sim"]["throughput_items_per_h"] == pytest.approx(3 * 2 / (300 / 3600), abs=0.1)
    assert e["with_model"]["throughput_items_per_h"] == pytest.approx(6 / (450 / 3600), abs=0.1)   # 含推理更慢
    assert e["safety_per_1000_items"] == 125.0
    assert e["relative_clerk_efficiency"] is None and "人类基线" in e["relative_clerk_efficiency_note"]


def test_no_intervention_reports_lower_bound_and_clerk_efficiency():
    runs = [run("PLACE.ON", True, 10, 5, level="atom"), run("PLACE.ON", True, 20, 5, level="atom")]
    e = ops_report(runs, baseline={"PLACE.ON": {"clerk_s": 4.0}})["units"]["PLACE.ON"]
    assert e["sim"]["mtbi_min"] is None and e["sim"]["mtbi_min_lower_bound"] == 0.5
    assert e["relative_clerk_efficiency"] == pytest.approx(4.0 / 20.0)    # 店员 4 s、机器人平均 20 s（含推理）


def test_load_runs_reads_model_time_and_skips_invalid(tmp_path):
    run_dir = tmp_path / "out" / "runs_agent" / "S_T" / "sub"
    run_dir.mkdir(parents=True)
    (run_dir / "result.json").write_text(json.dumps({"valid": True, "result": {"level": "task", "id": "GS01", "success": True, "end_t": 40}}))
    work = tmp_path / "out" / "agent_work" / "S_T"
    work.mkdir(parents=True)
    (work / "agent_log.jsonl").write_text("\n".join(json.dumps({"event": "decision", "meta": {"secs": s}}) for s in (3, 4)))
    bad = tmp_path / "out" / "runs_agent" / "S2_T" / "sub"
    bad.mkdir(parents=True)
    (bad / "result.json").write_text(json.dumps({"valid": False, "result": {"level": "task", "id": "GS01", "success": False, "end_t": 5}}))
    runs = load_runs([tmp_path / "out" / "runs_agent"])
    assert sorted(x["valid"] for x in runs) == [False, True]
    rep = ops_report(runs, baseline={})
    assert rep["overall"]["invalid_excluded"] == 1 and rep["units"]["GS01"]["with_model"]["hours"] == pytest.approx(47 / 3600, abs=1e-4)
