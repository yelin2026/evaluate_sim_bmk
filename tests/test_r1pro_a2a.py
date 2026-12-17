"""Offline tests for the R1 Pro Agent2Act stack (tools/r1pro/a2a): no Isaac, no Agent2Act, no GPU."""
from __future__ import annotations

import importlib.util
import json
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
A2A = ROOT / "tools/r1pro/a2a"
sys.path.insert(0, str(A2A))

import r1pro as R  # noqa: E402


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


cfgmod = _load("r1pro_a2a_config", A2A / "config.py")
urdfmod = _load("r1pro_make_urdf", A2A / "make_r1pro_urdf.py")
try:                                   # msgpack / websockets / PIL live in the Agent2Act python, not in every env
    bridge = _load("r1pro_a2a_bridge", A2A / "bridge.py")
except Exception:                      # pragma: no cover - import environment
    bridge = None


# ---------------------------------------------------------------- robot facts
def test_hand_joint_names():
    for side in R.SIDES:
        js = R.hand_joints(side)
        assert len(js) == 20 and len(set(js)) == 20
        assert all(j.startswith(R.HAND_PREFIX[side]) for j in js)
    assert set(R.hand_joints("left")) & set(R.hand_joints("right")) == set()


def test_mirror_pose_flips_only_abduction():
    right = {"r_index_finger_mcp_flex": 1.3, "r_index_finger_mcp_abd": -0.15, "r_thumb_cmc_abd": -1.0,
             "r_thumb_ip": 1.085}
    left = R.mirror_pose(right, "left")
    assert left == {"l_index_finger_mcp_flex": 1.3, "l_index_finger_mcp_abd": 0.15, "l_thumb_cmc_abd": 1.0,
                    "l_thumb_ip": 1.085}
    # mirroring twice is the identity
    assert R.mirror_pose(left, "right") == right


def test_tcp_rotation_is_a_rotation_with_the_documented_axes():
    for side in R.SIDES:
        M = [list(r) for r in R.tcp_rotation(side)]
        cols = [[M[r][c] for r in range(3)] for c in range(3)]
        for c in cols:
            assert abs(math.sqrt(sum(v * v for v in c)) - 1) < 1e-9
        for i in range(3):
            for j in range(i + 1, 3):
                assert abs(sum(a * b for a, b in zip(cols[i], cols[j]))) < 1e-9
        det = (cols[0][0] * (cols[1][1] * cols[2][2] - cols[1][2] * cols[2][1])
               - cols[1][0] * (cols[0][1] * cols[2][2] - cols[0][2] * cols[2][1])
               + cols[2][0] * (cols[0][1] * cols[1][2] - cols[0][2] * cols[1][1]))
        assert abs(det - 1) < 1e-9, f"{side}: left handed frame"
        assert cols[1] == list(R.CLOSING)                      # +y = closing
        sign = 1.0 if side == "right" else -1.0
        assert cols[2] == [sign * a for a in R.APPROACH]       # +z = approach (mirrored on the left)


def test_rpy_round_trip():
    for side in R.SIDES:
        M = R.tcp_rotation(side)
        r, p, y = R.rpy_from_matrix(M)
        cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
        back = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                [-sp, cp * sr, cp * cr]]
        for a, b in zip(sum(M, []), sum(back, [])):
            assert abs(a - b) < 1e-9


def test_tcp_offset_mirrors_in_y():
    left, right = R.tcp_offset("left"), R.tcp_offset("right")
    assert left[0] == right[0] and left[2] == right[2]
    assert left[1] == pytest.approx(-(right[1] - R.MOUNT_XYZ[1]) + R.MOUNT_XYZ[1])


# ---------------------------------------------------------------- URDF
MINI_URDF = """<robot name="mini">
  <link name="base_link"/>
  <link name="left_arm_link7"><visual><geometry><box size="1 1 1"/></geometry></visual></link>
  <link name="right_arm_link7"/>
  <joint name="j1" type="revolute"><parent link="base_link"/><child link="left_arm_link7"/>
    <limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
  <joint name="j2" type="revolute"><parent link="base_link"/><child link="right_arm_link7"/>
    <limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
</robot>"""


def test_make_urdf_adds_both_ee_links(tmp_path):
    src = tmp_path / "mini.urdf"
    src.write_text(MINI_URDF, encoding="utf-8")
    root = urdfmod.build(src).getroot()
    links = {l.get("name") for l in root.iter("link")}
    assert {"left_ee_link", "right_ee_link"} <= links
    joints = {j.get("name"): j for j in root.iter("joint")}
    for side in R.SIDES:
        j = joints[f"{side}_ee_fixed"]
        assert j.get("type") == "fixed"
        assert j.find("parent").get("link") == f"{side}_arm_link7"
        xyz = [float(v) for v in j.find("origin").get("xyz").split()]
        assert xyz == pytest.approx(R.tcp_offset(side), abs=1e-6)
    assert not list(root.iter("visual")), "meshes should be dropped"


def test_make_urdf_refuses_a_second_run(tmp_path):
    src = tmp_path / "mini.urdf"
    src.write_text(MINI_URDF, encoding="utf-8")
    out = tmp_path / "out.urdf"
    urdfmod.main(["--src", str(src), "--out", str(out)])
    with pytest.raises(SystemExit):
        urdfmod.build(out)


# ---------------------------------------------------------------- Agent2Act config
@pytest.mark.parametrize("template", ["r1pro_wuji_gemini_argon", "r1pro_wuji_opus55"])
def test_config_template(template):
    c = cfgmod.build(template, control_hz=30, llm_port=18990)
    assert c["robot"]["robot_type"] == "r1pro_wuji"
    assert c["robot"]["left_joints"] == R.ARM["left"] and c["robot"]["right_joints"] == R.ARM["right"]
    assert c["robot"]["body_joints"] == R.TORSO
    assert len(c["robot"]["body_limits"]) == len(R.TORSO)
    assert c["robot"]["dt_s"] == pytest.approx(1 / 30)
    assert c["motion_backend"]["left_link"] == "left_ee_link"
    assert Path(c["embodiment"]["path"]).exists()
    assert c["motion_backend"]["base_control"]["linear_speed_m_s"] > 0


def test_config_rescales_step_counts():
    a = cfgmod.build("r1pro_wuji_gemini_argon", control_hz=30)
    b = cfgmod.build("r1pro_wuji_gemini_argon", control_hz=60)
    assert b["robot"]["dt_s"] == pytest.approx(1 / 60)
    for k in cfgmod.STEP_KEYS:
        if k in a["execution"]:
            assert b["execution"][k] == pytest.approx(2 * a["execution"][k], rel=0.02)
    assert b["robot"]["max_chunk_steps"] >= math.ceil(cfgmod.MAX_CHUNK_S * 60)


def test_embodiment_matches_the_robot():
    e = json.loads((A2A / "robots/r1pro_wuji/r1pro_wuji_embodiment.json").read_text(encoding="utf-8"))
    assert e["robot_type"] == "r1pro_wuji"
    assert e["gripper_open_closed"] == {"left": [0.0, 1.0], "right": [0.0, 1.0]}
    # the ee links are already at the TCP, so Agent2Act must not add an offset
    assert e["tcp"]["offset_m"] == {"left": [0, 0, 0], "right": [0, 0, 0]}


# ---------------------------------------------------------------- hand config
def test_dual_hand_config_covers_both_hands(tmp_path):
    mk = _load("mk_dual", ROOT / "tools/r1pro/make_dual_hand_cfg.py")
    src = {"grip_joint": "r_index_finger_mcp_flex", "default_type": "power",
           "types": {"power": {"open": {"r_index_finger_mcp_flex": 0.0, "r_thumb_cmc_abd": -1.0},
                               "closed": {"r_index_finger_mcp_flex": 1.3, "r_thumb_cmc_abd": -1.0},
                               "tcp_xyz": [1, 2, 3]}}}
    d = mk.dual(src)
    assert set(d["hands"]) == {"left", "right"}
    assert d["grip_joints"] == {"left": "l_index_finger_mcp_flex", "right": "r_index_finger_mcp_flex"}
    p = d["types"]["power"]
    assert p["tcp_xyz"] == [1, 2, 3]
    assert p["closed"]["l_index_finger_mcp_flex"] == 1.3
    assert p["closed"]["l_thumb_cmc_abd"] == 1.0          # abduction mirrors
    assert set(p["open"]) == {"r_index_finger_mcp_flex", "r_thumb_cmc_abd",
                              "l_index_finger_mcp_flex", "l_thumb_cmc_abd"}


# ---------------------------------------------------------------- bridge
@pytest.mark.skipif(bridge is None, reason="bridge needs msgpack / websockets / PIL")
def test_base_pose_compose_round_trip():
    pose = [1.0, -2.0, 30.0]
    for delta in ([0.5, 0.0, 0.0], [0.0, 0.3, math.pi / 2], [-0.2, 0.1, -0.4]):
        target = bridge.compose(pose, delta)
        back = bridge.relative(pose, target)
        assert back == pytest.approx(delta, abs=1e-9)


@pytest.mark.skipif(bridge is None, reason="bridge needs msgpack / websockets / PIL")
def test_compose_moves_along_the_heading():
    assert bridge.compose([0.0, 0.0, 90.0], [1.0, 0.0, 0.0]) == pytest.approx([0.0, 1.0, 90.0], abs=1e-9)
    assert bridge.compose([0.0, 0.0, 0.0], [0.0, 1.0, 0.0]) == pytest.approx([0.0, 1.0, 0.0], abs=1e-9)


@pytest.mark.skipif(bridge is None, reason="bridge needs msgpack / websockets / PIL")
def test_to_rows_maps_arms_torso_and_both_hands():
    res = {"left_arm": {"kind": "JOINT_ABS", "values": [[0.1] * 7, [0.2] * 7]},
           "right_arm": {"kind": "JOINT_ABS", "values": [[0.3] * 7, [0.4] * 7]},
           "waist": {"kind": "JOINT_ABS", "values": [[0.0] * 4, [0.1] * 4]},
           "left_effector": [[0.0], [1.0]], "right_effector": [[0.5], [0.5]]}
    names, rows = bridge.Bridge.to_rows(res)
    assert names == R.ARM["left"] + R.ARM["right"] + R.TORSO
    assert len(rows) == 2 and len(rows[0][0]) == 18
    assert rows[1][1] == [1.0, 0.5]
    assert rows[0][0][:7] == [0.1] * 7 and rows[0][0][14:] == [0.0] * 4


@pytest.mark.skipif(bridge is None, reason="bridge needs msgpack / websockets / PIL")
def test_to_rows_rejects_non_joint_actions():
    res = {"left_arm": {"kind": "EEF_POSE", "values": [[0] * 7]}, "right_arm": {"kind": "JOINT_ABS", "values": [[0] * 7]}}
    with pytest.raises(ValueError):
        bridge.Bridge.to_rows(res)


@pytest.mark.skipif(bridge is None, reason="bridge needs msgpack / websockets / PIL")
def test_wheels_become_an_absolute_world_target():
    res = {"wheels": {"kind": "POSE_DELTA", "values": [[0.1, 0, 0], [0.5, 0.0, 0.0]]}}
    goal = bridge.Bridge.wheels_to_base_goal(res, [2.0, 3.0, 0.0])
    assert goal == pytest.approx([2.5, 3.0, 0.0], abs=1e-9)
    assert bridge.Bridge.wheels_to_base_goal({}, [0, 0, 0]) is None
    assert bridge.Bridge.wheels_to_base_goal({"wheels": {"kind": "JOINT_ABS", "values": [[1]]}}, [0, 0, 0]) is None


@pytest.mark.skipif(bridge is None, reason="bridge needs msgpack / websockets / PIL")
def test_closure_reads_both_hands():
    assert bridge.Bridge.closure({"hand": {"left": 0.25, "right": 0.75}}, "left") == 0.25
    assert bridge.Bridge.closure({"hand": 0.5}, "right") == 0.5
    assert bridge.Bridge.closure({}, "left") == 0.0


# ---------------------------------------------------------------- interface spec
def test_interface_cameras_match_the_bridge():
    yaml = pytest.importorskip("yaml")
    spec = yaml.safe_load((ROOT / "configs/r1pro_interface.yaml").read_text(encoding="utf-8"))
    cams = spec["cameras"]
    assert set(R.CAMS) <= set(cams)
    for name in R.CAMS:
        cs = {**(cams[cams[name]["same_as"]] if "same_as" in cams[name] else {}), **cams[name]}
        assert cs["parent_link"] and cs["width"] and cs["height"]
        assert len(cs["K"]) == 3 and len(cs["K"][0]) == 3
    assert spec["joints"]["left_arm"] == R.ARM["left"]
    assert spec["joints"]["torso"] == R.TORSO


# ---------------------------------------------------------------- torso bending (torso.py)
torso = _load("r1pro_a2a_torso", A2A / "torso.py")


@pytest.mark.parametrize("lower", [0.0, 0.1, 0.2, 0.3, 0.4, 0.5])
@pytest.mark.parametrize("lean", [0.0, 0.2, 0.4])
def test_torso_posture_round_trip_inside_limits(lower, lean):
    if lower == 0.5 and lean == 0.0:
        return
    q = torso.posture(lower, lean)
    back = torso.measured(q)
    assert abs(back[0] - lower) < 1e-6 and abs(back[1] - lean) < 1e-6
    assert all(lo < v < hi for v, (lo, hi) in zip(q, R.TORSO_LIMITS))


def test_torso_posture_upright_and_rejections():
    assert all(abs(v) < 1e-9 for v in torso.posture(0.0, 0.0))
    for bad in ((-0.1, 0.0), (0.6, 0.0), (0.2, 1.2)):
        with pytest.raises(ValueError):
            torso.posture(*bad)


def test_torso_limits_match_robot():
    assert [list(v) for v in torso.J_LIMITS] == R.TORSO_LIMITS[:3]


@pytest.mark.skipif(bridge is None, reason="needs msgpack / websockets / Pillow")
class _Elbow:
    """planar hand: joint 0 = height above / below, joint 1 = forward; joint 2 swings the hand sideways in the middle"""
    def poses(self, q, body):
        p = [q[1], 4 * q[2] * (1 - q[2]) * 0.8, q[0], 0, 0, 0, 1]
        return {"left": p, "right": p}


def _swing(q0, q1, grips0=(0, 0), grips1=(0, 0), wp=None):
    torso.check_swing(_Elbow(), q0, q1, [], [], list(grips0), list(grips1), wp or {"right_pose": 1}, ValueError)


def test_swing_next_to_the_object_or_with_it_in_the_hand_is_rejected():
    off, dip, net = torso.swing(_Elbow(), [1.0, 0, 0], [0.9, 0, 1], [], [], "right")
    assert abs(off - 0.8) < 0.01 and dip <= 0 and abs(net - 0.1) < 1e-9
    with pytest.raises(ValueError, match="0.10 m adjustment"):
        _swing([1.0, 0, 0], [0.9, 0, 1])
    with pytest.raises(ValueError, match="gripper closed"):
        _swing([1.0, 0, 0], [0.9, 0.6, 1], (0, 1), (0, 1))
    _swing([1.0, 0, 0], [0.9, 0.6, 1])                    # a long move from a high pose may change the elbow
    _swing([1.0, 0, 0], [0.5, 0, 0], (0, 1), (0, 1))      # straight: fine with an object
    _swing([1.0, 0, 0], [0.9, 0, 1], wp={"torso": [0, 0.3]})   # no arm target: the arm rides along


def test_text_for_the_model_has_the_current_limits_and_no_advice():
    src = (A2A / "torso.py").read_text()
    text = torso.INSTRUCTIONS + torso.SWING_HINT + src[src.index("P.BASE_INSTRUCTIONS ="):src.index("keep = M._with")]
    flat = " ".join(text.split())
    for v in (torso.SWING_MAX, torso.SWING_SHORT, torso.SWING_DIP):
        assert f"{v} m" in flat
    for advice in ("Bend whenever", "Stand up", "first move", "Choose", "do not repeat", "pull the arm", "Bring the hand",
                   "make it a high pose", "drive around"):
        assert advice.lower() not in flat.lower()


def test_bridge_reports_torso_posture_and_blocked_base():
    b = bridge.Bridge.__new__(bridge.Bridge)
    b.args = type("A", (), {"base_tol_m": 0.05, "base_tol_deg": 5.0})()
    st = b.base_states({"base_pose": [0.0, 0.0, 0.0]}, [0.4, 0.0, 0.0], [0.0, 0.0, 0.0], True)
    assert st["base_blocked"] == [1] and st["base_goal_done"] == [0]
    assert set(st) - {"base_odom"} <= set(torso.KEEP_STATES)


@pytest.mark.skipif(bridge is None, reason="needs msgpack / websockets / Pillow")
def test_bridge_measures_a_blocked_arm():
    names = R.ARM["left"] + R.ARM["right"]
    cmd = {n: 0.0 for n in names}
    q = [0.0] * len(names)
    assert bridge.Bridge.arm_lag({"joint_names": names, "q": q}, cmd) == [0.0, 0.0]
    cmd["right_arm_joint2"], q[names.index("right_arm_joint2")] = -3.09, -0.61      # the hand stopped at the wall
    assert bridge.Bridge.arm_lag({"joint_names": names, "q": q}, cmd) == pytest.approx([0.0, 2.48])
    assert "arm_blocked" in torso.KEEP_STATES


@pytest.mark.skipif(bridge is None, reason="needs msgpack / websockets / Pillow")
def test_base_is_paced_while_carrying():
    path = bridge.Bridge.carry_path([0.0, 0.0, 170.0], [0.4, 0.0, -100.0], 0.2, 25.0, 30.0)
    assert len(path) == 108 and path[-1] == [0.4, 0.0, -100.0]                 # 90 deg the short way round: 3.6 s
    yaw = [170.0] + [p[2] for p in path[:-1]] + [260.0]
    assert max(b - a for a, b in zip(yaw, yaw[1:])) <= 25.0 / 30.0 + 1e-6
    rows, rest = bridge.Bridge.next_base(path, 50)
    assert len(rows) == 50 and len(rest) == 58
    rows, rest = bridge.Bridge.next_base(path[-3:], 50)
    assert len(rows) == 50 and rows[-1] == [0.4, 0.0, -100.0] and rest == []


def test_ik_limits_leave_the_bridge_margin():
    urdf = A2A / "robots/r1pro_gripper/r1pro_gripper.urdf"
    c = cfgmod.build("r1pro_gripper_gemini_argon", control_hz=30, robot="r1pro_gripper", urdf=urdf)
    lim = c["robot"]["joint_limits"]
    assert len(lim) == 14 and abs(lim[8][0] - (-3.1416 + 0.05)) < 1e-3
    if bridge is not None:
        assert bridge.parse_args(["--port", "1", "--a2a", "x"]).arm_limit_margin == cfgmod.ARM_LIMIT_MARGIN


# ---------------------------------------------------------------- gripper reading
def test_gripper_reading_uses_both_fingers():
    """an off-centre object leaves one finger at its open end: the reading must still say how far the jaw is closed"""
    h = _load("r1pro_hand_reading", ROOT / "tools/r1pro/hand_reading.py")
    for name, sides in (("r1pro_gripper", ("right",)), ("r1pro_gripper_both", ("left", "right"))):
        cfg = json.loads((ROOT / f"configs/{name}.json").read_text())
        o, c = cfg["types"]["power"]["open"], cfg["types"]["power"]["closed"]
        for side in sides:
            js = cfg["read_joints"][side]
            assert len(js) == 2 and all(j in o and j in c and j.startswith(side) for j in js)
            read = lambda a, b: h.closure(js, dict(zip(js, (a, b))), o, c)
            assert read(0.05, 0.05) == pytest.approx(0.0) and read(0.0, 0.0) == pytest.approx(1.0)
            assert read(0.05, 0.0) == read(0.0, 0.05) == pytest.approx(0.5)      # 5 cm object, all travel on one finger
            assert read(0.025, 0.025) == pytest.approx(0.5)                      # same gap, centred
    assert h.closure(["x"], {}, {}, {}) is None
