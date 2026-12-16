"""bmk/adapters/liquid_visual.py：不开仿真能查的部分（装填、支撑面、默认关闭条件）"""
import numpy as np

from bmk.adapters import liquid_visual as lv

PROF = [[0.0023, 0.0238], [0.0776, 0.0299]]


def test_fill_stays_inside_the_cup():
    P = np.array(lv.fill_points(PROF, 0.061))
    assert 4000 < len(P) < 20000
    assert P[:, 2].min() > PROF[0][0] and P[:, 2].max() <= 0.061
    assert all(np.hypot(x, y) < lv.radius_at(PROF, z) for x, y, z in P)


def test_tops_covers_a_table_and_skips_walls():
    # a 0.4 x 0.3 m table top at 0.9 m and a wall next to it
    V = np.array([[0, 0, .9], [.4, 0, .9], [.4, .3, .9], [0, .3, .9], [0, 0, 0], [.4, 0, 0]], float)
    F = np.array([[0, 1, 2], [0, 2, 3], [0, 1, 5], [0, 5, 4]])
    B = lv.tops(V, F, np.array([-1., -1.]), np.array([1., 1.]))
    assert B and all(abs(b[4] - .9) < 1e-6 for b in B)
    area = sum((b[2] - b[0]) * (b[3] - b[1]) for b in B)
    assert abs(area - .12) < .02


def test_switch(monkeypatch):
    monkeypatch.setenv("BMK_LIQUID", "0")
    assert not lv.enabled() and lv.build_all(None, "/World/Objects", "/World/Robot") == []
    monkeypatch.delenv("BMK_LIQUID")
    assert lv.enabled()
