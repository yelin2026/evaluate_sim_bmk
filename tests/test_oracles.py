"""诊断层 D2：真值替换结果分析。"""
import json

import pytest

from bmk.oracles import load_manifest, newcombe, oracle_report


def test_newcombe_matches_published_example():
    # Newcombe (1998) Stat Med 17:873，表 II 例：56/70 对 48/80，方法 10 的区间 0.0524–0.3339
    lo, hi = newcombe(56, 70, 48, 80)
    assert (round(lo, 4), round(hi, 4)) == (0.0524, 0.3339)


def rows(cfg, ok, n, prog=None):
    return [{"run_dir": f"/r/{cfg}/{i}", "config": cfg, "valid": True, "success": i < ok,
             "progress": prog, "first_failed_step": None if i < ok else "place"} for i in range(n)]


def test_bottleneck_needs_lift_beyond_noise():
    r = oracle_report(rows("base", 2, 20) + rows("O2", 17, 20) + rows("O1", 4, 20))
    assert r["bottlenecks"] == ["O2"]
    assert r["groups"]["O2"]["lift"] == pytest.approx(0.75)
    assert not r["groups"]["O1"]["bottleneck"]               # 10 → 20%：在波动范围内
    assert r["ranked_by_lift"][0] == "O2" and "O2 真值站位" in r["summary"]


def test_small_samples_no_verdict_and_o5_feasibility():
    r = oracle_report(rows("base", 0, 3) + rows("O3", 1, 3) + rows("O5", 3, 3))
    assert r["bottlenecks"] == [] and r["feasible"] is True
    assert "每组约需" in r["summary"]
    r2 = oracle_report(rows("base", 0, 5) + rows("O1", 3, 5) + rows("O5", 0, 5))
    assert r2["feasible"] is False and "场景" in r2["summary"]
    assert not r2["groups"]["O5"].get("bottleneck")      # O5 是可行性基线，不和别的组比


def test_invalid_runs_excluded_and_progress(tmp_path):
    man = tmp_path / "m.jsonl"
    lines = []
    for i, (cfg, valid, ok, prog) in enumerate([("base", True, False, 0.25), ("base", True, False, 0.5),
                                                ("O1+O2", True, True, 1.0), ("O1+O2", False, False, 0.0)]):
        d = tmp_path / f"r{i}"
        d.mkdir()
        (d / "result.json").write_text(json.dumps({"valid": valid, "result": {"success": ok, "progress": prog}}))
        lines.append(json.dumps({"run_dir": str(d), "config": cfg}))
    man.write_text("\n".join(lines))
    r = oracle_report(load_manifest([man]))
    g = r["groups"]["O1+O2"]
    assert (g["n"], g["invalid"], g["progress_mean"]) == (1, 1, 1.0)
    assert r["groups"]["base"]["progress_mean"] == 0.375 and g["progress_lift"] == 0.625
    assert "O1 真值目标 + O2 真值站位" == g["name_zh"]


def test_stepwise_controls():
    """分步测瓶颈：O2 对 base，O2+O1 / O2+O3 对 O2。"""
    r = oracle_report(rows("base", 0, 10) + rows("O2", 3, 10) + rows("O2+O1", 3, 10) + rows("O2+O3", 10, 10) + rows("O5", 10, 10))
    g = r["groups"]
    assert (g["O2"]["control"], g["O2+O1"]["control"], g["O2+O3"]["control"]) == ("base", "O2", "O2")
    assert "control" not in g["O5"] and "control" not in g["base"]
    assert r["bottlenecks"] == ["O2+O3"] and "O2 真值站位 + O3 真值接触位姿" in r["summary"]
