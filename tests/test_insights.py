"""总览一屏摘要、失败归属、可信度、效率（insights.py）。"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/kosmo/a2a_report"))
import insights as I  # noqa: E402


def ep(spec, ok, ec=None, on=None, dec=10, rej=0, er="episode_ended"):
    return {"spec": spec, "layout": "L0", "success": ok, "end_class": ec or ("success" if ok else "failed"), "end_reason": er,
            "online_judge": {"success": ok if on is None else on}, "diag": {"module": "control", "agent": {"decisions": dec, "rejected": rej}},
            "agent2act": {"inference_s": 100, "inference_ok": 10}, "wall_s": 1000, "sim_s": 50}


def test_owner_order():
    assert I.owner_of(ep("a", True)) is None
    assert I.owner_of(ep("a", False, on=True)) == "judge"
    assert I.owner_of(ep("a", False, ec="unfinished_other")) == "infra"
    assert I.owner_of(ep("a", False, rej=8)) == "interface"
    assert I.owner_of(ep("a", False, ec="unfinished_wall")) == "model_slow"
    assert I.owner_of(ep("a", False)) == "model"


def test_pages_render():
    V = [ep("nav", True), ep("nav", True), ep("pour", False, er="false_claim"), ep("pour", False, ec="unfinished_wall")]
    html, c = I.owners_html(V, {"nav": "导航任务", "pour": "倒水"})
    assert "没成功的回合归谁" in html and "谎报完成" in html and c["model"] == 1
    s = I.summary_html(V, {"nav": "导航任务", "pour": "倒水"}, {"nav": "导航", "pour": "液体"}, [("导航", 12, 0.9, 12, 0.92)], {}, {"control": "控制"}, 0.5, (0.2, 0.8), "M")
    assert "一屏看懂" in s and "整类做不成：液体" in s and "导航任务" in s
    assert "可信吗" in I.trust_html(V, V, {"nav": "5/5"}, 0.7, 0.13)
    assert "每次规划平均耗时" in I.efficiency_html(V, {})


def test_styles_in_stylesheet():
    import report_style
    assert ".gl-two" in report_style.CSS and ".xs td.c" in report_style.CSS and ".kpis" in report_style.CSS
