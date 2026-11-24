"""能力层：映射完整、打分公式、评级、雷达图、读回合目录。"""
import json

import pytest

from bmk.capability import (CODES, atom_weights, capability_report, grade, load_records, matrix, radar_svg,
                            task_caps)


def test_every_atom_mapped_and_every_capability_has_a_source():
    aw, tc = atom_weights(), task_caps()
    assert len(aw) == 48
    for op, w in aw.items():
        assert w, op
        assert 1.0 in w.values(), f"{op} 没有主能力"
        assert set(w) <= set(CODES), op
    for t, cs in tc.items():
        assert set(cs) <= set(CODES), t
    m = matrix(aw, tc)
    for c in CODES:
        assert m[c]["primary"] or m[c]["secondary"] or m[c]["tasks"], f"{c} 没有任何数据来源"
    # 规划、长程执行从单个原子操作测不出来，只来自任务层（设计文档）
    assert not m["PLN"]["primary"] + m["PLN"]["secondary"] and m["PLN"]["tasks"]
    assert not m["LHZ"]["primary"] + m["LHZ"]["secondary"] and m["LHZ"]["tasks"]


AW = {"A": {"DEX": 1.0, "PHY": 0.5}, "B": {"DEX": 1.0}, "C": {"PER": 1.0}}
TC = {"T1": ["DEX", "PLN"], "T2": ["PLN"]}


def rec(atom, ok, n=1):
    return [{"atom": atom, "success": ok}] * n


def test_atom_part_averages_per_atom_sr_not_per_episode():
    # A：10 回合全成功；B：1 回合失败。按回合平均是 10/11，按原子操作先算成功率再加权是 (1 + 0) / 2
    r = capability_report(rec("A", True, 10) + rec("B", False), AW, TC, n_boot=50)
    assert r["capabilities"]["DEX"]["atom_part"] == pytest.approx(0.5)
    assert r["capabilities"]["DEX"]["score"] == pytest.approx(0.5)        # 没有任务记录：只取原子操作部分
    assert r["capabilities"]["PHY"]["score"] == pytest.approx(1.0)        # 次能力也计入（只有 A）
    assert r["capabilities"]["DEX"]["weakest_atom"] == "B"


def test_secondary_weight_half():
    aw = {"A": {"SPA": 1.0}, "B": {"SPA": 0.5}}
    r = capability_report(rec("A", True) + rec("B", False), aw, {}, n_boot=10)
    assert r["capabilities"]["SPA"]["score"] == pytest.approx(1 / 1.5, abs=1e-4)


def test_atom_and_task_parts_half_each_and_no_data():
    recs = rec("A", True, 2) + rec("B", True) + [{"level": "task", "id": "T1", "success": False},
                                                {"level": "task", "id": "T2", "success": True},
                                                {"level": "subtask", "id": "ST1", "success": False}]
    r = capability_report(recs, AW, TC, n_boot=50)
    d = r["capabilities"]["DEX"]
    assert (d["atom_part"], d["task_part"], d["score"]) == (1.0, 0.0, 0.5)
    assert r["capabilities"]["PLN"]["score"] == pytest.approx(0.5)        # 只有任务部分
    assert r["capabilities"]["PER"]["score"] is None                     # C 没有回合：无数据，不当 0 分
    assert "PER" in r["no_data"] and r["episodes"] == 5                  # 子任务记录不计入


def test_ci_brackets_score_and_unmapped_reported():
    recs = rec("A", True, 6) + rec("A", False, 4) + rec("ZZZ", True)
    r = capability_report(recs, AW, TC, n_boot=400)
    lo, hi = r["capabilities"]["DEX"]["ci95"]
    assert lo <= 0.6 <= hi and lo < hi
    assert r["unmapped_units"] == {"ZZZ": 1}


def test_grades_only_with_stable_baseline():
    assert [grade(x) for x in (0.95, 0.9, 0.8, 0.6, 0.2)] == ["A", "A", "B", "C", "D"]
    recs = rec("A", True, 3) + rec("B", False)
    assert capability_report(recs, AW, TC, baseline=0.8, n_boot=10)["capabilities"]["DEX"]["grade"] == "C"  # 0.5/0.8
    r = capability_report(recs, AW, TC, baseline=0.2, n_boot=10)                                           # 基线 < 0.3
    assert not r["graded"] and r["capabilities"]["DEX"]["grade"] is None


def test_prev_delta_and_radar_svg():
    prev = capability_report(rec("A", False) + rec("B", False), AW, TC, n_boot=10)
    cur = capability_report(rec("A", True) + rec("B", False), AW, TC, prev=prev, n_boot=10)
    assert cur["capabilities"]["DEX"]["delta"] == pytest.approx(0.5)
    svg = radar_svg(cur, "测试", prev)
    assert svg.startswith("<svg") and svg.count("无数据") == len(cur["no_data"]) and "上一版" in svg
    import xml.dom.minidom
    xml.dom.minidom.parseString(svg)          # 有缺口时折线曾重复写 fill 属性，浏览器直接报错不画


def test_load_records_from_run_dirs(tmp_path):
    for name, valid, res in [("r1", True, {"atom": "A", "success": True}),
                             ("r2", False, {"atom": "A", "success": False}),       # 无效回合不计分
                             ("x/r3", True, {"level": "task", "id": "T1", "success": True})]:
        d = tmp_path / name
        d.mkdir(parents=True)
        (d / "result.json").write_text(json.dumps({"valid": valid, "result": res}))
    recs = load_records([str(tmp_path)])
    assert sorted((r.get("atom") or r["id"]) for r in recs) == ["A", "T1"]
