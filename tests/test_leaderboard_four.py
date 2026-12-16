"""首页四项总分：各项排名、能力只平均共有项、缺数据不当 0。"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/kosmo/a2a_report"))
import leaderboard as L  # noqa: E402


def _row(n, sr, prog, cond, cap, me=False):
    return {"label": n, "me": me, "layers": {"task": {"strict_sr": sr, "strict_ci": [sr - .1, sr + .1]}, "subtask": {"progress": prog},
            "instruction": {"cond_rate": cond, "cond_ci": [cond - .1, cond + .1]}, "capability": {k: {"score": v} for k, v in cap.items()}}}


def test_scores_and_rank():
    sc, n = L.layer_scores([_row("a", .2, .5, .6, {"X": .4, "Y": None, "Z": 0.0}, True), _row("b", .3, .4, .7, {"X": .2, "Y": 1.0, "Z": 0.0})])
    assert [x[0] for x in sc["task"]] == ["b", "a"] and [x[0] for x in sc["chain"]] == ["a", "b"]
    assert n["n_cap"] == 2 and abs(dict((x[0], x[2]) for x in sc["capability"])["b"] - .1) < 1e-9      # Y 只有 b 有，不算


def test_missing_is_not_zero():
    h = L.four_html([_row("a", .2, .5, .6, {"X": .4}, True), {"label": "old", "layers": None}])
    assert h.count("没有数据") == 6      # old 缺 5 栏，a 没跑隔离
    assert L.four_html([{"label": "old"}]) == ""


def test_isolation_only_common_steps(tmp_path):
    import json
    (tmp_path / "isolation.json").write_text(json.dumps({"tasks": {"t": {"steps": {
        "a|model": {"success": 1, "n": 2}, "b|model": {"success": 2, "n": 2}, "a|reference": {"success": 2, "n": 2}}}}}))
    iso = L.iso_steps(tmp_path)
    assert iso == {"t|a": [1, 2], "t|b": [2, 2]} and L.iso_steps(tmp_path / "x") == {}
    a, b = _row("a", .2, .5, .6, {"X": .4}, True), _row("b", .2, .5, .6, {"X": .4})
    a["iso"], b["iso"] = iso, {"t|a": [2, 2]}
    sc, n = L.layer_scores([a, b])
    assert n["n_iso"] == 1 and [(x[0], x[2]) for x in sc["iso"]] == [("b", 1.0), ("a", .5)]


def test_same_shown_score_ties():
    h = L._ranked([("a", True, .444, None), ("b", False, .436, None), ("c", False, .30, None)], True)
    assert h.count("第 1 名") == 2 and "第 3 名" in h


def test_whole_card_links_and_color_follows_model():
    h = L.four_html([_row("b", .3, .2, .7, {"X": .2}), _row("a", .2, .5, .6, {"X": .4}, True)])
    for f in ("task", "subtask", "instruction", "capability"):
        assert f"' href='{f}.html'><h3>" in h
    assert L._model_colors([{"label": "b"}, {"label": "a", "me": True}]) == {"a": "--m0", "b": "--m1"}
