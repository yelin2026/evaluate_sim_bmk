"""latch_held: 夹爪合着、还接触着的物体继续算夹住（两侧法向判据单帧闪烁不再掉 holding）。"""
from bmk.adapters.geniesim_hook import latch_held


def test_latch_keeps_while_closed_and_touching():
    h = latch_held(set(), True, ["WaterGlass"], {"WaterGlass"})
    assert h == {"WaterGlass"}
    h = latch_held(h, True, ["WaterGlass"], set())          # 这一帧只剩一侧法向：仍算夹住
    assert h == {"WaterGlass"}
    h = latch_held(h, True, [], set())                      # 接触断了：放掉
    assert h == set()


def test_latch_releases_on_open_and_parts():
    h = latch_held(set(), True, ["fridge.handle"], {"fridge"})
    assert latch_held(h, True, ["fridge.handle"], set()) == {"fridge"}    # 部位接触也算接触着这个物体
    assert latch_held(h, False, ["fridge.handle"], set()) == set()        # 张开：放掉
    assert latch_held({"x"}, True, ["x"], None) is None                   # 没有法向信息：原样
