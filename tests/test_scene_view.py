"""按任务类别 / 场景汇总、统计口径（scene_view.py）。"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/kosmo/a2a_report"))
import scene_view as SV  # noqa: E402


def test_task_cat_and_scene():
    assert SV.task_cat("nav_turn", "NAV-2 转弯后到达目标") == "导航"
    assert SV.task_cat("x", "GRASP.BASKET 握住购物篮") == "抓取"
    assert SV.task_cat("open_articulated__fridge_b__j_link_0", "打开冰箱") == "铰链 / 按键"
    assert SV.task_cat("dfm_cloth_in__towel", "可变形物体：把毛巾放进洗衣篮") == "柔性物体"
    assert SV.task_cat("K01", "开微波炉", "基础") == "基础"
    assert SV.scene_of({"scene_bg": "background/kosmo_appliances/genie_g2"}) == "家电店"
    assert SV.scene_of({}) == "未记录"


def test_stats_numbers():
    lo, hi = SV.wilson(0, 5)
    assert lo == 0 and 0.4 < hi < 0.45
    assert SV.mdd(0.2, 5) > SV.mdd(0.2, 139)
    assert 70 < SV.n_for(0.19, 0.2) < 100


def test_render_groups():
    eps = [{"spec": s, "layout": f"L{i}", "success": i == 0, "progress": 0.5, "scene_bg": "background/kosmo_appliances/genie_g2",
            "diag": {"module": "control"}} for s in ("nav_turn", "fine_stack") for i in range(3)]
    zh = {"nav_turn": "NAV-2 转弯", "fine_stack": "FINE-3 叠放"}
    bar = lambda *a, **k: ""  # noqa: E731
    html, cat, scn = SV.render(eps, zh, {}, bar, lambda e: "没抓住", lambda e: e["progress"], {"control": "控制"}, {"nav_turn": "5/5"})
    assert "按任务类别" in html and "按场景" in html and cat["fine_stack"] == "精细操作" and scn["nav_turn"] == "家电店"
    assert "统计口径" in SV.stats_html(eps, cat)
