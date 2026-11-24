"""前置状态初始化：解析、站位几何、初始化后核对。"""
import math

import pytest

from bmk import scenarios
from bmk.contract import AssetContract
from bmk.init import check_init, hold_placement, plan_init, stance_pose
from bmk.predicates import EvalContext, robot_dist
from bmk.spec import ROOT, load_spec
from bmk.state import AABB, GripperState, ObjState, RobotState, WorldState

CONTRACT = AssetContract.load(ROOT / "contracts/placeholder_geniesim.yaml")
SPECS = {p.stem: load_spec(p) for p in (ROOT / "specs/atoms").glob("*.yaml")}
DOOR, BOTTLE = "benchmark_door_000", "benchmark_beverage_bottle_0fe25dfa"


def _bind(atom, **kw):
    base, _ = scenarios.REGISTRY[atom]
    return {**base, **kw, "difficulty": {k: v[0] for k, v in SPECS[atom]["difficulty"].items()}}


def test_every_spec_init_plans():
    """48 张卡的 init 都能解析；做不到的步骤必须给出原因。"""
    for atom, spec in SPECS.items():
        for s in plan_init(spec, _bind(atom), CONTRACT):
            assert s.blocker or s.check is not None, (atom, s.op)


def test_yaml_on_key_not_bool():
    ops = [next(iter(o.values())) for o in SPECS["GRASP.OPEN"]["init"]]
    assert ops[0]["on"] == "counter"


def test_hinge_close_plan():
    steps = plan_init(SPECS["ART.HINGE.CLOSE"], _bind("ART.HINGE.CLOSE", appliance=DOOR), CONTRACT)
    js, rp = steps
    assert (js.args["obj"], js.args["joint_index"], js.args["target_value"]) == (DOOR, 0, 90.0)
    assert js.check == {"joint_near": {"joint": f"{DOOR}.door", "value": 90.0, "tol": 3.0}}
    assert 0.5 <= rp.args["dist_m"] <= 0.7 and rp.blocker is None


def test_hinge_open_closed_value_and_seeded_dist():
    a = plan_init(SPECS["ART.HINGE.OPEN"], _bind("ART.HINGE.OPEN", appliance=DOOR), CONTRACT, seed=1)
    b = plan_init(SPECS["ART.HINGE.OPEN"], _bind("ART.HINGE.OPEN", appliance=DOOR), CONTRACT, seed=1)
    assert a[0].args["target_value"] == 0.0
    assert a[1].args["dist_m"] == b[1].args["dist_m"]


def test_blockers_are_explicit():
    steps = {s.op: s for s in plan_init(SPECS["GRASP.OPEN"], _bind("GRASP.OPEN"), CONTRACT)}
    assert "counter" in steps["place"].blocker
    assert steps["place"].ignored == ["pose"]
    scan = [s for s in plan_init(SPECS["DEX.SCAN"], _bind("DEX.SCAN"), CONTRACT) if s.op == "joint_state"][0]
    assert scan.optional and scan.blocker


def test_fill_zero_is_dropped():
    b = _bind("PLACE.IN")
    b["difficulty"]["items_inside"] = 0
    assert "fill_container" not in [s.op for s in plan_init(SPECS["PLACE.IN"], b, CONTRACT)]


@pytest.mark.parametrize("from_xy,dist,offset", [((-2.0, 0.0), 0.5, 0.0), ((3.0, 4.0), 0.4, 0.0),
                                                 ((0.0, -5.0), 0.6, 0.0), ((-1.0, 1.0), 0.5, 0.1)])
def test_stance_pose(from_xy, dist, offset):
    box = AABB((-0.2, -0.3, 0.0), (0.2, 0.3, 1.0))
    x, y, yaw = stance_pose(box, from_xy, dist, offset)
    s = WorldState(0.0, {"t": ObjState((0, 0, 0.5), box)}, {}, robot=RobotState(base=(x, y, yaw)))
    ctx = EvalContext({}, CONTRACT)
    ctx.push(s)
    d = robot_dist(ctx, "t")
    assert d == pytest.approx(dist, abs=1e-6)
    assert abs(((math.degrees(math.atan2(-y, -x)) - yaw) + 180) % 360 - 180) < 1e-6   # 朝向包围盒中心
    # 保持原来所在的一侧
    assert x * from_xy[0] + y * from_xy[1] > 0


def test_hold_placement_centers_aabb():
    box = AABB((0.0, 0.0, 0.0), (0.1, 0.1, 0.2))
    assert hold_placement((0.05, 0.05, 0.08), box, (1.0, 2.0, 3.0)) == pytest.approx((1.0, 2.0, 2.98))


def _state(joint=90.0, held=True, base=(-1.0, 0.0, 0.0)):
    door = ObjState((0.0, 0.0, 1.0), AABB((-0.05, -0.4, 0.0), (0.05, 0.4, 2.0)))
    return WorldState(0.0, {DOOR: door}, {"right": GripperState(held, set())},
                      joints={f"{DOOR}.door": joint}, robot=RobotState(base=base))


def test_check_init_status():
    bind = _bind("ART.HINGE.CLOSE", appliance=DOOR)
    steps = plan_init(SPECS["ART.HINGE.CLOSE"], bind, CONTRACT)
    steps[1].args["dist_m"] = 0.6
    x, y, yaw = stance_pose(_state().objects[DOOR].aabb, (-1.0, 0.0), 0.6)
    ok = check_init(steps, bind, CONTRACT, _state(base=(x, y, yaw)))
    assert ok["status"] == "ok", ok
    bad = check_init(steps, bind, CONTRACT, _state(joint=40.0, base=(x, y, yaw)))
    assert bad["status"] == "invalid" and bad["steps"][0]["ok"] is False
    far = check_init(steps, bind, CONTRACT, _state(base=(-3.0, 0.0, 0.0)))
    assert far["status"] == "invalid" and far["steps"][1]["ok"] is False


def test_check_init_optional_blocked_is_partial():
    bind = _bind("PLACE.IN")
    steps = [s for s in plan_init(SPECS["PLACE.IN"], bind, CONTRACT) if s.op == "joint_state"]
    assert check_init(steps, bind, CONTRACT, _state())["status"] == "partial"
