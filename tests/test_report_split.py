"""少于 8 个任务：各页不按任务类别分、不折叠；8 个及以上才分类折叠（12-16 用户）。"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/kosmo/a2a_report"))
import bmk_cards as B  # noqa: E402
import leaderboard as L  # noqa: E402
import scene_view as S  # noqa: E402


def test_threshold():
    assert [S.split_cats(n) for n in (1, 7, 8, 27)] == [False, False, True, True]


def test_groups():
    cat = {"a": "抓取", "b": "放置"}
    assert B.ordered_groups(["b", "a"], cat) == [("抓取", ["a"]), ("放置", ["b"])]
    assert B.ordered_groups(["b", "a"], cat, None, False) == [("", ["a", "b"])] and B.ordered_groups([], cat, None, False) == []


def _rows():
    return [{"label": "m", "me": True, "tasks": {"a": [1, 2], "b": [0, 2]}, "prog": {"a": .5, "b": .2}}]


def test_leaderboard_table():
    cat, zh = {"a": "抓取", "b": "放置"}, {"a": "抓杯子", "b": "放杯子"}
    flat = L.render(_rows(), cat, zh, part="cat", split=False)
    assert "逐个 BMK" in flat and "<details" not in flat and "抓杯子" in flat and "按任务类别" not in flat
    assert "<details" in L.render(_rows(), cat, zh, part="cat")


def test_cards_page(tmp_path):
    ev = [{"spec": k, "task": f"{k}_l0", "layout": "L0", "success": False, "subtasks": {}} for k in ("a", "b")]
    cat = {"a": "抓取", "b": "放置"}
    h, _ = B.render(tmp_path, ev, {"a": "抓杯子", "b": "放杯子"}, cat, lambda e: "", split=False)
    assert "class='bgrp'" not in h and "hidden" not in h and "id='bk-a'" in h and "id='bk-b'" in h
    assert "class='bgrp'" in B.render(tmp_path, ev, {}, cat, lambda e: "")[0]
