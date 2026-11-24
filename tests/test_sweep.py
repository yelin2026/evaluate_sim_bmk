"""诊断层 D3：难度扫描与能力边界。"""
import xml.dom.minidom

import pytest

from bmk.sweep import crossing, curve_svg, pava_nonincreasing, sweep_report


def test_pava_monotone():
    assert pava_nonincreasing([1.0, 0.5, 0.75, 0.0], [4, 4, 4, 4]) == [1.0, 0.625, 0.625, 0.0]
    assert pava_nonincreasing([0.2, 0.8], [1, 3]) == pytest.approx([0.65, 0.65])
    assert pava_nonincreasing([1.0, 0.8, 0.1], [1, 1, 1]) == [1.0, 0.8, 0.1]


def test_crossing_interpolates_and_reports_out_of_range():
    assert crossing([10, 20, 30], [1.0, 0.75, 0.25]) == (25.0, "inside")
    assert crossing([10, 20], [0.9, 0.6]) == (None, "beyond_hardest")
    assert crossing([10, 20], [0.4, 0.1]) == (None, "below_easiest")


def pts(spec):
    return {v: [True] * k + [False] * (n - k) for v, (k, n) in spec.items()}


def test_boundary_up_and_down():
    r = sweep_report(pts({30: (10, 10), 50: (8, 10), 70: (2, 10), 90: (0, 10)}), "up", n_boot=300)
    assert r["boundary_status"] == "inside" and r["boundary"] == pytest.approx(50 + 20 * 0.3 / 0.6)
    lo, hi = r["boundary_ci95"]
    assert 30 <= lo <= r["boundary"] <= hi <= 90      # 后验抽样下 50 那档也可能跌破 50%，下界略低于 50 是合理的
    # 数值越小越难（如底座前移量：前移越少，目标越远）
    r2 = sweep_report(pts({0.12: (5, 5), 0.06: (4, 5), 0.0: (0, 5)}), "down", n_boot=100)
    assert [x["value"] for x in r2["levels"]] == [0.12, 0.06, 0.0]
    assert 0.0 < r2["boundary"] < 0.06


def test_non_monotone_noise_smoothed_and_svg():
    r = sweep_report(pts({1: (3, 4), 2: (4, 4), 3: (1, 4), 4: (0, 4)}), n_boot=100)
    fits = [x["fit"] for x in r["levels"]]
    assert fits == sorted(fits, reverse=True)
    xml.dom.minidom.parseString(curve_svg(r, "距离"))
    r3 = sweep_report(pts({1: (4, 4), 2: (3, 4)}), n_boot=50)
    assert r3["boundary"] is None and r3["boundary_status"] == "beyond_hardest"
    xml.dom.minidom.parseString(curve_svg(r3, "距离"))


def test_boundary_interval_honest_with_one_episode_per_level():
    """每档 1 回合：边界点估计照读，但区间要宽，且重采样里有相当比例落在扫描范围外。"""
    r = sweep_report(pts({0.12: (1, 1), 0.08: (1, 1), 0.04: (1, 1), 0.0: (0, 1)}), "down", n_boot=1000)
    assert r["boundary"] == pytest.approx(0.02)
    lo, hi = r["boundary_ci95"]
    assert hi - lo > 0.03
    assert sum(r["bootstrap_outside"].values()) > 0.1
