"""散放区（购物车 / 购物篮）：区内的非易损商品被弄乱只计数；掉出区外、易损品、区外商品照旧判碰倒（2026-11-23 用户定）。"""
import pytest

from bmk.contract import AssetContract
from bmk.monitors import KnockOver, LooseDisturbed, Push, build_monitors
from bmk.predicates import EvalContext
from bmk.state import AABB, GripperState, ObjState, WorldState, quat_about_x

CONTRACT = {
    "version": "t",
    "loose_zones": ["cart.cavity"],
    "fragile_categories": ["chips_bag"],
    "categories": {
        "shopping_cart": {"instances": [{"id": "cart", "parts": {
            "cavity": {"derive": "world_box", "lo": [-0.3, -0.3, 0.6], "hi": [0.3, 0.3, 1.0]}}}]},
        "chips_bag": {"instances": [{"id": "chips"}]},
        "beverage_bottle": {"instances": [{"id": "glass_jar", "attrs": {"fragile": True}}]},
    },
}
IN_CART = (0.0, 0.0, 0.75)
ON_SHELF = (1.0, 0.0, 1.10)


def _state(t, objs):
    """objs: {id: (pos, quat)}；target 是任务物体（related），不参与。"""
    o = {"target": ObjState((0.5, 0.5, 0.8), AABB.around((0.5, 0.5, 0.8), (0.03, 0.03, 0.08)))}
    for k, (p, q) in objs.items():
        o[k] = ObjState(p, AABB.around(p, (0.03, 0.03, 0.08)), q)
    return WorldState(t=round(t, 4), objects=o, grippers={"left": GripperState(False), "right": GripperState(False)})


def _run(oid, start, end, quat_end=(1, 0, 0, 0), t_change=2.0):
    ctx = EvalContext({}, AssetContract(CONTRACT))
    ms = [KnockOver({"target"}), Push({"target"}), LooseDisturbed({"target"})]
    events = []
    for i in range(80):
        t = i * 0.05
        p, q = (end, quat_end) if t >= t_change else (start, (1, 0, 0, 0))
        ctx.push(_state(t, {oid: (p, q)}))
        if ctx.settled:
            for m in ms:
                events += m.update(ctx)
    return [(e["type"], e["fatal"], e.get("left_loose_zone", False)) for e in events]


def test_tipped_inside_cart_is_counted_not_failed():
    assert _run("bottle", IN_CART, (0.05, 0.05, 0.72), quat_about_x(80)) == [("loose_disturbed", False, False)]


def test_pushed_inside_cart_is_counted_not_push():
    assert _run("bottle", IN_CART, (0.15, 0.0, 0.75)) == [("loose_disturbed", False, False)]


def test_fell_out_of_cart_is_knock_over():
    assert _run("bottle", IN_CART, (0.6, 0.0, 0.05), quat_about_x(80)) == [("knock_over", True, True)]


@pytest.mark.parametrize("oid", ["chips", "glass_jar"])   # 类别是易损品 / 单件标了 fragile
def test_fragile_in_cart_still_knock_over(oid):
    assert _run(oid, IN_CART, IN_CART, quat_about_x(80)) == [("knock_over", True, False)]


def test_knocked_on_shelf_unchanged():
    assert _run("bottle", ON_SHELF, ON_SHELF, quat_about_x(80)) == [("knock_over", True, False)]


def test_build_monitors_adds_loose_disturbed():
    names = [m.name for m in build_monitors(["knock_over", "damage"], set())]
    assert "loose_disturbed" in names
    assert "loose_disturbed" not in [m.name for m in build_monitors(["damage"], set())]


def test_taken_out_and_placed_higher_is_counted():
    """被拿出购物车放到更高的货架上：不是“掉出来”，只计数。"""
    assert _run("bottle", IN_CART, ON_SHELF) == [("loose_disturbed", False, False)]


def test_on_with_nesting():
    """空货框套叠（stack_crates 实测：套进去 18.2 cm）：契约标了 nest_depth_m 才算“放在上面”；整只掉进去不算。"""
    from bmk.predicates import on
    c = AssetContract({"version": "t", "categories": {"tote": {"instances": [
        {"id": "base", "attrs": {"nest_depth_m": 0.19}}, {"id": "plain"}]}}})
    half = (0.19, 0.14, 0.14)

    def ctx_with(top_lo, below="base"):
        b = (0.0, 0.0, 0.14)
        a = (0.0, 0.0, top_lo + 0.14)
        s = WorldState(t=0.0, objects={below: ObjState(b, AABB.around(b, half)), "top": ObjState(a, AABB.around(a, half))},
                       grippers={})
        ctx = EvalContext({}, c)
        ctx.push(s)
        return ctx
    assert on(ctx_with(0.28 - 0.182), "top", "base")            # 正确套上
    assert on(ctx_with(0.28), "top", "base")                    # 普通叠放也算
    assert not on(ctx_with(0.28 - 0.182, below="plain"), "top", "plain")   # 没标套叠深度：按普通叠放判
    assert not on(ctx_with(0.0), "top", "base")                 # 整只掉进去 / 并排放在地上


def test_drop_outside_needs_object_to_leave_floor_first():
    """地上的货框：开局在地上不算掉落；抬起 10 cm 后落回地面才算（2026-11-23 stack_crates）。"""
    from bmk.monitors import DropOutside
    half = (0.19, 0.14, 0.14)

    def run(lift):
        ctx = EvalContext({}, AssetContract({"version": "t"}))
        m = DropOutside({"crate"})
        ev = []
        for i in range(80):
            t = i * 0.05
            z = 0.14 + (0.10 if lift and 1.5 <= t < 2.5 else 0.0)
            ctx.push(WorldState(t=round(t, 4), objects={"crate": ObjState((0, 0, z), AABB.around((0, 0, z), half))}, grippers={}))
            if ctx.settled:
                ev += m.update(ctx)
        return [e["type"] for e in ev]
    assert run(lift=False) == []
    assert run(lift=True) == ["drop_outside"]


def test_drop_into_bin_on_floor_is_not_drop_outside():
    """放在地上的垃圾桶：扔进去的易拉罐底面贴地，但在桶的内腔里，不算掉落（2026-11-23 discard_rubbish）。"""
    from bmk.monitors import DropOutside
    c = AssetContract({"version": "t", "categories": {"trash_can": {"instances": [
        {"id": "bin", "parts": {"cavity": {"derive": "aabb_shrink", "factor": 0.95}}}]}}})
    bin_ = ObjState((0, 0, 0.17), AABB.around((0, 0, 0.17), (0.18, 0.18, 0.17)))

    def run(xy):
        ctx = EvalContext({}, c)
        m = DropOutside({"can"})
        ev = []
        for i in range(80):
            t = i * 0.05
            z = 0.9 if t < 2.0 else 0.06
            p = (0.0, 0.0, 0.9) if t < 2.0 else (xy[0], xy[1], z)
            ctx.push(WorldState(t=round(t, 4), objects={"bin": bin_, "can": ObjState(p, AABB.around(p, (0.03, 0.03, 0.056)))}, grippers={}))
            if ctx.settled:
                ev += m.update(ctx)
        return [e["type"] for e in ev]
    assert run((0.0, 0.0)) == []                 # 进桶
    assert run((0.6, 0.0)) == ["drop_outside"]   # 掉在桶外地上


def test_world_box_region_without_tracked_object():
    from bmk.predicates import on
    c = AssetContract({"version": "t", "categories": {"checkout_counter": {"instances": [
        {"id": "cashier", "parts": {"top": {"derive": "world_box", "lo": [0, 0, 0.86], "hi": [1, 1, 0.88]}}}]}}})
    p = (0.5, 0.5, 0.88 + 0.07)
    ctx = EvalContext({}, c)
    ctx.push(WorldState(t=0.0, objects={"juice": ObjState(p, AABB.around(p, (0.03, 0.03, 0.07)))}, grippers={}))
    assert on(ctx, "juice", "cashier.top")       # 收银台本身没被跟踪也能判
