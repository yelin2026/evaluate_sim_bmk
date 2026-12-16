"""tipped：规格卡点名要全程立着的被操作物体（装了饮料的杯子）倒了就违规（2026-12-16 取热饮：杯子倒在台面上没有判违规）。"""
from bmk.contract import AssetContract
from bmk.monitors import DropOutside, KnockOver, Tipped, build_monitors
from bmk.predicates import EvalContext
from bmk.state import AABB, GripperState, ObjState, WorldState, quat_about_x

CUP, TOP = "cup", 0.90


def _run(pose, t_end=6.0, **kw):
    """pose(t) -> (z, 倾角)；返回 [(类型, 时刻, 致命)]"""
    ctx = EvalContext({"obj": CUP}, AssetContract({"version": "t", "categories": {}}))
    ms = [KnockOver({CUP}), DropOutside({CUP}), Tipped({CUP}, obj="$obj", **kw)]
    out = []
    for i in range(int(t_end / 0.05)):
        t = round(i * 0.05, 4)
        z, deg = pose(t)
        o = {CUP: ObjState((0.0, 0.0, z), AABB.around((0.0, 0.0, z), (0.04, 0.04, 0.04)), quat_about_x(deg))}
        ctx.push(WorldState(t=t, objects=o, grippers={"left": GripperState(False), "right": GripperState(False)}))
        if ctx.settled:
            for m in ms:
                out += [(e["type"], e["t"], e["fatal"]) for e in m.update(ctx)]
            if any(e[2] for e in out):
                break
    return out


def test_cup_lying_on_the_counter_is_a_fatal_violation():
    assert _run(lambda t: (TOP, 85 if t >= 2.0 else 0)) == [("tipped", 3.0, True)]


def test_setting_it_upright_again_does_not_undo_the_spill():
    assert _run(lambda t: (TOP, 85 if 2.0 <= t < 2.3 else 0)) == [("tipped", 3.0, True)]


def test_small_tilt_while_carried_is_fine():
    assert _run(lambda t: (TOP + 0.1, 25 if t >= 2.0 else 0)) == []


def test_falling_off_the_edge_stays_drop_outside():
    """从台面边翻下去：先倾斜、约 0.4 s 后落地 → 仍归 drop_outside。"""
    assert [e[0] for e in _run(lambda t: (TOP, 0) if t < 2.0 else (max(0.04, TOP - 4.9 * (t - 2.0) ** 2), 60))] == ["drop_outside"]


def test_card_syntax():
    assert [m.name for m in build_monitors([{"tipped": {"obj": "$obj"}}], {CUP})] == ["tipped"]
