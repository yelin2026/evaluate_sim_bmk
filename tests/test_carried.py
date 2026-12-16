"""CarriedTracker: 悬空、只靠合着的这只手托着的物体算夹住（法向不够相对时，sg1 2026-12-16）。"""
from bmk.adapters.geniesim_hook import CarriedTracker

SHUT, F2 = {"right": True}, {"/r/finger1", "/r/finger2"}


def run(seq, closed=SHUT):
    c, out = CarriedTracker(), None
    for i, by in enumerate(seq):
        out = c.update(i * 0.05, closed, {"Bottle": by})
    return "Bottle" in out["right"]


def test_in_the_air_after_half_a_second():
    table = {"other": {"/table"}, "right": F2}
    assert not run([table] * 40)                                   # 还压在桌上
    assert not run([table] + [{"right": F2}] * 5)                  # 刚离桌 0.2 s
    assert run([table] + [{"right": F2}] * 12)


def test_not_carried():
    table = {"other": {"/table"}}
    air = {"right": F2}
    assert not run([table] + [air] * 20, closed={"right": False})  # 夹爪没合
    assert not run([table] + [{"right": {"/r/finger1"}}] * 20)     # 只碰着一个连杆
    assert not run([table] + [{**air, "left": {"/l/finger1"}}] * 20)   # 另一只手也碰着
    assert not run([air] * 40)                                     # 从没报过手以外的接触：这条不用
    assert not run([table] + [air] * 8 + [table] + [air] * 5)      # 中途又碰到桌子：重新计时
