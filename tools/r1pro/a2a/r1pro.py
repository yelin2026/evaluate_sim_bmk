"""Galaxea R1 Pro + two Wuji Hand 2.2: joint groups, cameras, hand presets and the Agent2Act RobotSpec.

The robot (bmk-robot-galaxea-r1pro tools/build_r1pro_wuji.py --ee wuji_dual) is one articulation:

    base_footprint_{x,y,z,rx,ry,rz}_joint   virtual base, relative to the /World/Robot Xform (x / y / rz driven,
                                            the other three locked at 0 by the runner)
    torso_joint1..4                         1 = knee, 2 = hip, 3 = waist pitch, 4 = waist yaw (kept at 0)
    {left,right}_arm_joint1..7              7 per arm; right joint2 is mirrored (limits differ, see the URDF)
    {l,r}_<finger>_<joint>                  20 per hand (Wuji Hand 2.2, wuji-description v2026.12.7)

Frames: the IK chain is rooted at base_link (x forward, y left, z up). The hand is bolted to {side}_arm_link7 at
MOUNT_XYZ; the TCP links this module writes into the URDF ({side}_ee_link) put +z along the approach direction and
+y along the closing direction, the convention Agent2Act's `wrist_parallel` embodiment expects.

The hand itself is driven by one number per side (closure 0 open .. 1 closed) interpolated between the presets of
the runner hand config (configs/r1pro_dual_wuji.json), so Agent2Act sees an ordinary two-finger gripper per arm.
`power` is the whole-hand wrap, `pinch` is thumb + index only; the grasp type is chosen per decision (the bridge
passes it to the runner, which interpolates between that preset's open and closed poses).
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Dict, List, Sequence

ROBOT_DIR = Path(__file__).resolve().parent / "robots" / "r1pro_wuji"
EMBODIMENT = ROBOT_DIR / "r1pro_wuji_embodiment.json"
URDF = ROBOT_DIR / "r1pro_wuji.urdf"          # written by make_r1pro_urdf.py (adds the two TCP links)

SIDES = ("left", "right")
ARM: Dict[str, List[str]] = {s: [f"{s}_arm_joint{k}" for k in range(1, 8)] for s in SIDES}
TORSO = [f"torso_joint{k}" for k in range(1, 5)]
BASE = {"x": "base_footprint_x_joint", "y": "base_footprint_y_joint", "yaw": "base_footprint_rz_joint"}
EE_LINK = {s: f"{s}_ee_link" for s in SIDES}          # TCP links added to the URDF (see make_r1pro_urdf.py)
FLANGE_LINK = {s: f"{s}_arm_link7" for s in SIDES}    # the real URDF link the hand is bolted to
HAND_PREFIX = {"left": "l_", "right": "r_"}

# runner camera name -> Agent2Act image key
CAMS = {"head": "head", "left_wrist": "hand_left", "right_wrist": "hand_right"}

# torso limits (r1pro_original_mirror.urdf). joint4 (waist yaw) is kept at 0 by the runner, so Agent2Act is given
# the three-joint pitch chain only; see TORSO_POSES for the postures the skill track uses.
TORSO_LIMITS = [[-1.1345, 1.8326], [-2.7925, 2.5307], [-1.8326, 1.5708], [-3.0543, 3.0543]]
TORSO_SPEED = [2.5, 2.5, 2.5, 2.5]
# measured postures (bmk-robot-galaxea-r1pro r1pro.py TORSO_POSES): the height ladder set_posture uses
TORSO_POSES = {"low": [1.6, -2.5, -0.94, 0.0], "table": [0.7, -1.4, -0.9, 0.0],
               "middle": [1.025, -1.45, -0.47, 0.0], "high": [0.45, -0.4, 0.0, 0.0],
               "upright": [0.0, 0.0, 0.0, 0.0]}

# Wuji Hand 2.2, right hand, in the r_mount frame (bmk-robot-galaxea-r1pro r1pro_hand.py, measured on the USD):
# fingers point -z, they curl towards +y (palm normal +y), the thumb sits on the +x side.
MOUNT_XYZ = (-0.0295, 0.0, -0.03)             # {side}_arm_link7 -> {l,r}_mount
# "gripper" = the R1 Pro's own parallel gripper (bmk-robot-galaxea-r1pro r1pro_gripper.py): TCP (-0.0295, 0, -0.22565) in
# link7, approach = link7 -z, closing = link7 +y. Only the right arm carries one (r1pro_gripper.usda).
TCP_XYZ = {"power": (-0.03, 0.056, -0.13), "pinch": (-0.0047, 0.0788, -0.155), "gripper": (0.0, 0.0, -0.19565)}
APPROACH = (0.0, 1.0, 0.0)                    # palm normal, r_mount frame
CLOSING = (0.0, 0.0, -1.0)                    # thumb -> fingers, r_mount frame
MAX_WIDTH = {"power": 0.085, "pinch": 0.03}
MIN_WIDTH = {"power": 0.04, "pinch": 0.0}

FINGERS = ("index_finger", "middle_finger", "ring_finger", "pinky")
HAND_JOINTS = ["thumb_cmc_flex", "thumb_cmc_abd", "thumb_mcp", "thumb_ip"] + [
    f"{f}_{j}" for f in FINGERS for j in ("mcp_flex", "mcp_abd", "pip", "dip")]


def hand_joints(side: str) -> List[str]:
    """the 20 joint names of one hand, in r1pro_hand.py order"""
    return [HAND_PREFIX[side] + j for j in HAND_JOINTS]


def mirror_pose(pose: Dict[str, float], to_side: str = "left") -> Dict[str, float]:
    """Right-hand joint targets -> the other hand's. The left Wuji is a true mirror of the right one
    (wuji-description left.urdf: flexion axes negated, abduction axis unchanged, origins mirrored in y), so the same
    motion is the same flexion value and the opposite abduction value."""
    pre = HAND_PREFIX[to_side]
    out = {}
    for name, v in pose.items():
        short = name[2:] if name[:2] in ("l_", "r_") else name
        out[pre + short] = -float(v) if short.endswith("_abd") else float(v)
    return out


def arm_sign(side: str) -> float:
    """+1 right, -1 left: R1 Pro's arm_joint2 is mirrored between the arms (r1pro_original_mirror.urdf)."""
    return 1.0 if side == "right" else -1.0


def tcp_rotation(side: str, grasp: str = "power") -> List[List[float]]:
    """Rotation {side}_arm_link7 -> {side}_ee_link: +z = approach, +y = closing, +x = y cross z (right handed).
    The left hand is the mirror of the right one, so its approach and x axis flip sign in the link7 frame."""
    m = 1.0 if side == "right" else -1.0
    z = [m * a for a in APPROACH]
    y = list(CLOSING)
    if grasp == "gripper":                    # parallel jaw: straight out of the flange, no mirroring
        z, y = [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]
    x = [y[1] * z[2] - y[2] * z[1], y[2] * z[0] - y[0] * z[2], y[0] * z[1] - y[1] * z[0]]
    return [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]]


def tcp_offset(side: str, grasp: str = "power") -> List[float]:
    """{side}_arm_link7 -> TCP, metres. The hand mount is on the link7 axis, the TCP is measured in the hand frame."""
    t = TCP_XYZ[grasp]
    m = 1.0 if side == "right" else -1.0
    return [MOUNT_XYZ[0] + t[0], MOUNT_XYZ[1] + m * t[1], MOUNT_XYZ[2] + t[2]]


def rpy_from_matrix(R: Sequence[Sequence[float]]) -> List[float]:
    """URDF roll-pitch-yaw (fixed axis X-Y-Z) from a rotation matrix."""
    sy = math.hypot(R[0][0], R[1][0])
    if sy < 1e-9:
        return [math.atan2(-R[1][2], R[1][1]), math.atan2(-R[2][0], sy), 0.0]
    return [math.atan2(R[2][1], R[2][2]), math.atan2(-R[2][0], sy), math.atan2(R[1][0], R[0][0])]


def robot_spec(robot_type: str, dt_s: float, hands: Sequence[str] = SIDES):
    """Agent2Act RobotSpec for the R1 Pro. body = the torso chain; the hand is one normalised number per arm."""
    from agent2act.domain.models import RobotSpec

    return RobotSpec(robot_type=robot_type, left_joints=ARM["left"], right_joints=ARM["right"], dt_s=dt_s,
                     gripper_bounds=[[0.0, 1.0], [0.0, 1.0]], body_joints=TORSO, body_limits=TORSO_LIMITS,
                     body_speed_limits=TORSO_SPEED)


def runner_hand_config(path: Path | str | None = None) -> dict:
    """the runner's hand config (configs/r1pro_dual_wuji.json): presets both hands are interpolated between"""
    p = Path(path) if path else Path(__file__).resolve().parents[3] / "configs/r1pro_dual_wuji.json"
    return json.loads(Path(p).read_text(encoding="utf-8"))
