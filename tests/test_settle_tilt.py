"""场景落稳与“与坐标系无关的倾倒量”（2026-11-23 stock_and_straighten_shelf 实测问题）。"""
import pytest

from bmk.contract import AssetContract
from bmk.monitors import KnockOver
from bmk.predicates import EvalContext, SETTLE_MAX_S
from bmk.state import AABB, GripperState, ObjState, WorldState, quat_about_x, quat_about_z, tilt_change_deg

Y_UP = quat_about_x(90)   # Genie Sim 饮料瓶：物体系 +Y 朝上，竖直放着时姿态是绕 x 转 90°


def _qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def quat_about_y(deg):
    import math
    h = math.radians(deg) / 2
    return (math.cos(h), 0.0, math.sin(h), 0.0)


@pytest.mark.parametrize("fall", [quat_about_x(70), quat_about_y(70)])
def test_tilt_change_detects_fall_of_y_up_bottle(fall):
    # 世界系里倒 70°（绕世界 x 或 y），不论资产哪根轴朝上都要能看出来
    assert tilt_change_deg(Y_UP, _qmul(fall, Y_UP)) == pytest.approx(70, abs=0.5)


def test_tilt_change_ignores_spin_about_vertical():
    assert tilt_change_deg(Y_UP, _qmul(quat_about_z(120), Y_UP)) == pytest.approx(0, abs=1e-6)


def _scene(t, z_neighbor, q_neighbor=(1, 0, 0, 0)):
    p = (0.0, 0.3, z_neighbor)
    return WorldState(t=round(t, 4),
                      objects={"target": ObjState((0, 0, 0.1), AABB.around((0, 0, 0.1), (0.03, 0.03, 0.1))),
                               "neighbor": ObjState(p, AABB.around(p, (0.03, 0.03, 0.1)), q_neighbor)},
                      grippers={"left": GripperState(False), "right": GripperState(False)})


def test_settling_in_first_second_is_not_knock_over():
    """开场 0.5 s 内邻位商品倒下 + 下落 3 cm（物理落稳），之后静止 → 不算碰倒，初始状态取落稳后的。"""
    ctx = EvalContext({}, AssetContract({"version": "t"}))
    mon = KnockOver({"target"})
    events = []
    for i in range(60):
        t = i * 0.05
        u = min(1.0, t / 0.5)
        ctx.push(_scene(t, 0.13 - 0.03 * u, quat_about_x(40 * u)))
        if ctx.settled:
            events += mon.update(ctx)
    assert ctx.settled and events == []
    assert ctx.initial.t < SETTLE_MAX_S and ctx.initial.objects["neighbor"].pos[2] == pytest.approx(0.10)


def test_knock_over_after_settle_still_fires():
    ctx = EvalContext({}, AssetContract({"version": "t"}))
    mon = KnockOver({"target"})
    events = []
    for i in range(60):
        t = i * 0.05
        q = quat_about_x(80) if t >= 2.0 else (1, 0, 0, 0)
        ctx.push(_scene(t, 0.10, q))
        if ctx.settled:
            events += mon.update(ctx)
    assert [e["target"] for e in events] == ["neighbor"]


def test_settle_gives_up_after_max_wait():
    """一直有东西在动（如传送带）：最多等 SETTLE_MAX_S 就开始判。"""
    ctx = EvalContext({}, AssetContract({"version": "t"}))
    i = 0
    while not ctx.settled:
        ctx.push(_scene(i * 0.05, 0.10 + 0.01 * i))
        i += 1
    assert ctx.initial.t == pytest.approx(SETTLE_MAX_S)


def test_tilt_increase_fall_and_upright():
    from bmk.state import tilt_increase_deg
    lying = _qmul(quat_about_y(90), Y_UP)
    # 竖直的 +Y 朝上瓶子倒下：不给上方向也能算出 +90
    assert tilt_increase_deg(Y_UP, lying) == pytest.approx(90, abs=0.5)
    # 躺着的瓶子被扶正：给了上方向时是 -90（变正，不算碰倒）
    assert tilt_increase_deg(lying, Y_UP, (0.0, 1.0, 0.0)) == pytest.approx(-90, abs=0.5)
    # 倒立（翻了 180°）也算变倒
    assert tilt_increase_deg(Y_UP, _qmul(quat_about_x(180), Y_UP)) == pytest.approx(180, abs=0.5)


def test_standing_up_unrelated_object_is_not_knock_over():
    contract = AssetContract({"version": "t", "categories": {"beverage_bottle": {"instances": [
        {"id": "neighbor", "parts": {"up": {"normal": [0, 1, 0]}}}]}}})
    lying = _qmul(quat_about_y(90), Y_UP)
    ctx = EvalContext({}, contract)
    mon = KnockOver({"target"})
    events = []
    for i in range(60):
        t = i * 0.05
        ctx.push(_scene(t, 0.10, Y_UP if t >= 2.0 else lying))
        if ctx.settled:
            events += mon.update(ctx)
    assert events == []


def test_slow_topple_with_little_translation_is_settling():
    """斜靠的商品开场边翻转边几乎不挪（位移 < 2 cm/s）：仍算“落稳中”，倒下不判碰倒（2026-11-23 葡萄汁实测）。"""
    ctx = EvalContext({}, AssetContract({"version": "t"}))
    mon = KnockOver({"target"})
    events = []
    for i in range(60):
        t = i * 0.05
        u = min(1.0, t / 1.0)        # 1 s 内翻倒 60°，平移只有 1 cm
        ctx.push(_scene(t, 0.10 - 0.01 * u, quat_about_x(60 * u)))
        if ctx.settled:
            events += mon.update(ctx)
    assert ctx.settled and events == [] and ctx.initial.t >= 1.0
