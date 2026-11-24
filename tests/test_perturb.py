"""扰动测试：触发逻辑与恢复率。"""
import json

import pytest

from bmk import scenarios
from bmk.contract import AssetContract
from bmk.perturb import PerturbRunner, load_manifest, ratio_ci, recovery_report
from bmk.spec import ROOT

C = AssetContract.load(ROOT / "contracts/placeholder_geniesim.yaml")


def test_fires_once_after_condition_holds_for_delay():
    base, cases = scenarios.REGISTRY["GRASP.OPEN"]
    states = cases["success"]()
    r = PerturbRunner([{"name": "take", "when": {"holding": {"obj": "$obj"}}, "delay_s": 0.2,
                        "action": {"remove": "$obj"}}], dict(base), C)
    fired = [(s.t, a) for s in states for a in r.step(s)]
    assert len(fired) == 1
    t_fire, act = fired[0]
    first_hold = next(s.t for s in states if any(g.closed and base["obj"] in g.contacts for g in s.grippers.values()))
    assert t_fire >= first_hold + 0.2 - 1e-6 and act["kind"] == "remove" and act["obj"] == base["obj"]
    assert r.report["events"][0]["fired_t"] == round(t_fire, 3)


def test_never_fires_when_condition_false_and_bad_action_rejected():
    base, cases = scenarios.REGISTRY["GRASP.OPEN"]
    r = PerturbRunner([{"when": {"lifted": {"obj": "$obj", "min_cm": 500}}, "action": {"move": "$obj", "offset": [0.1, 0, 0]}}], dict(base), C)
    assert not [a for s in cases["success"]() for a in r.step(s)] and r.report["events"][0]["fired_t"] is None
    with pytest.raises(ValueError):
        PerturbRunner([{"action": {"close_door": "$obj"}}], dict(base), C)


def test_recovery_rate_and_warnings():
    rows = ([{"pair": "gs01", "perturb": None, "success": s} for s in (1, 1, 1, 0)]
            + [{"pair": "gs01", "perturb": "move_gj", "success": s, "fired_t": 30.0, "end_t": 42.0} for s in (1, 1, 0)]
            + [{"pair": "gs01", "perturb": "take_oj", "success": 0, "fired_t": None, "end_t": 20.0}])
    rep = recovery_report(rows)["events"]
    m = rep["gs01|move_gj"]
    assert m["recovery_rate"] == pytest.approx((2 / 3) / (3 / 4), abs=1e-4) and m["recovery_time_s_mean"] == 12.0
    assert "没触发" in rep["gs01|take_oj"]["warning"]
    lo, hi = ratio_ci(2, 3, 3, 4)
    assert lo < m["recovery_rate"] < hi
    none = recovery_report([{"pair": "p", "perturb": None, "success": 0}, {"pair": "p", "perturb": "e", "success": 1}])
    assert none["events"]["p|e"]["recovery_rate"] is None and "对照组" in none["events"]["p|e"]["note"]


def test_manifest_reads_fired_time(tmp_path):
    d = tmp_path / "r"
    d.mkdir()
    (d / "result.json").write_text(json.dumps({"valid": True, "result": {"success": True, "end_t": 9.0},
                                               "perturb": {"events": [{"name": "x", "fired_t": 4.0, "applied": True}]}}))
    (tmp_path / "m.jsonl").write_text(json.dumps({"run_dir": str(d), "perturb": "x", "pair": "p"}))
    r = load_manifest([tmp_path / "m.jsonl"])[0]
    assert (r["fired_t"], r["applied"], r["success"]) == (4.0, True, True)
