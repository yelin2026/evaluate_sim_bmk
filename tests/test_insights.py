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
    assert "可信吗" in I.trust_html(V, V, {"nav": "5/5"}, 0.7, 0.13)
    assert "每次规划平均耗时" in I.efficiency_html(V, {})


def test_styles_in_stylesheet():
    import report_style
    assert ".gl-two" in report_style.CSS and ".xs td.c" in report_style.CSS and ".kpis" in report_style.CSS


def _pc(V, atoms, split):
    link = lambda k, e=None, t=None: f"[{t}]"   # noqa: E731
    return I.pros_cons(V, {"nav": "导航任务", "pour": "倒水"}, {"nav": "导航", "pour": "液体"}, atoms, lambda e: "没倒够", split, link)


def test_pros_cons():
    atoms = {"导航": {"att": 12, "ok": 11, "cond": 11 / 12}, "抬起": {"att": 5, "ok": 5, "cond": 1.0}, "倒液体": {"att": 10, "ok": 2, "cond": 0.2}}
    V = [ep("nav", True)] * 2 + [ep("pour", False, er="false_claim")] * 4 + [ep("pour", False, rej=8)]
    pros, cons = _pc(V, atoms, True)
    assert "导航" in pros[0] and "抬起" not in "".join(pros) and "整任务成功 2/2" in pros[1]      # 样本不足 10 的不写
    assert len(cons) == 3 and "液体 0/5（其中 1 个回合" in cons[0] and "4 个回合，占模型自己没做成的 100%" in cons[1]
    assert "4 个模型自己没做成的回合里有 4 个（已剔除" in cons[2]
    assert "[导航任务] 2/2" in _pc(V, atoms, False)[0][1] and "[倒水] 0/5" in _pc(V, atoms, False)[1][0]


def test_pros_cons_only_model_fault():
    V = [ep("pour", False, rej=8)] * 5       # 全是接口问题：不算模型的不足
    pros, cons = _pc(V, {}, True)
    assert pros == [] and cons == [] and "没有归到模型自己的失败" in I.pros_cons_html(pros, cons)
    assert I.pros_cons([], {}, {}, {}, str, True, str) == ([], [])
