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
    assert "逐个任务" in flat and "<details" not in flat and "抓杯子" in flat and "按任务类别" not in flat
    assert "<details" in L.render(_rows(), cat, zh, part="cat")


def test_cards_page(tmp_path):
    ev = [{"spec": k, "task": f"{k}_l0", "layout": "L0", "success": False, "subtasks": {}} for k in ("a", "b")]
    cat = {"a": "抓取", "b": "放置"}
    h, _ = B.render(tmp_path, ev, {"a": "抓杯子", "b": "放杯子"}, cat, lambda e: "", split=False)
    assert "class='bgrp'" not in h and "hidden" not in h and "id='bk-a'" in h and "id='bk-b'" in h
    assert "class='bgrp'" in B.render(tmp_path, ev, {}, cat, lambda e: "")[0]


def test_why_link():
    """没成功的回合“卡在”后面有到 7.4 溯因卡的链接（占位 @DIAG@，gen_report 换成真实页面）；成功的没有。"""
    ok = {"spec": "x", "task": "t_ok", "layout": "L0", "success": True, "subtasks": {"a": 1.0}}
    bad = {"spec": "x", "task": "t_bad", "layout": "L1", "success": False, "subtasks": {"a": None}, "first_failed_step": "a"}
    pill = lambda e: ""   # noqa: E731
    assert "class='why'" not in B._caption(ok, pill, None)
    assert "href='@DIAG@#dg-t_bad'" in B._caption(bad, pill, None) and "为什么没做成" in B._caption(bad, pill, None)


def test_diag_cards_anchor_and_script():
    import diag_report as DR
    assert "dg-" in DR.DG_JS and "p.open=true" in DR.DG_JS and ".dg-hit" in DR.EXTRA_CSS


def test_ctrack_off_by_default():
    import report_spec
    assert report_spec.SHOW_CTRACK is False     # 12-18 用户：C 轨暂不放进报告



def test_no_bmk_wording():
    from report_style import no_bmk
    h = no_bmk("<p title='看这个 BMK'>3 个 BMK，墙钟到 BMK_WALL_DEADLINE；BMK G2 能力雷达</p><a href='bmks.html#bk-BMK_x'>x</a><script>var BMK=1</script>")
    assert "3 个 Task" in h and "看这个 Task" in h and "到墙钟上限" in h and ">x<" in h and "bk-BMK_x" in h and "var BMK=1" in h and "；G2 能力雷达" in h
