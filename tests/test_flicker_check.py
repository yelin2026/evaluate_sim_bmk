"""tools/flicker_check.py：一块画面突然跳一两帧再恢复 = 闪；移动的东西、镜头移动不算"""
import numpy as np
import pytest

pytest.importorskip("scipy")
from tools import flicker_check as fc


def movie(n=120, flash=(), moving=False, pan=False):
    rng = np.random.default_rng(0)
    base = rng.uniform(20, 60, (240, 320)).astype(np.float32)
    for t in range(n):
        a = base.copy()
        if pan:
            a = np.roll(base, t * 5, axis=1)
        a[100:150, 100:150] = 30 + (6 if t in flash else 0)
        if moving:
            x = 10 + 2 * t
            a[180:210, x:x + 30] = 90
        yield a + rng.normal(0, .1, a.shape).astype(np.float32)


def test_flashes_are_found_at_their_place():
    r = fc.analyse(movie(flash=(30, 45, 55, 56, 80)), 10)
    p = fc.places(r["events"])
    assert len(p) == 1 and p[0]["count"] >= 4
    x0, y0, x1, y1 = p[0]["box"]
    assert x0 <= 125 <= x1 and y0 <= 125 <= y1


@pytest.mark.parametrize("kw", [{}, {"moving": True}, {"pan": True}])
def test_no_false_alarm(kw):
    assert fc.places(fc.analyse(movie(**kw), 10)["events"]) == []


def test_one_flash_is_not_a_fault():
    r = fc.analyse(movie(flash=(50,)), 10)
    assert len(r["events"]) >= 1 and fc.places(r["events"]) == []
