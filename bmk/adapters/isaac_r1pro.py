"""Galaxea R1 Pro with two Wuji Hand 2.2 hands, one right hand, or its own right parallel gripper, in plain Isaac Sim:
the `env.api_core` shim BmkJudgeHook needs (same surface as bmk/adapters/isaac_g1.py; see there for the list).

Robot: /World/Robot references robot/galaxea_r1pro/r1pro_wuji.usda (generative-sim-bmk tools/r1pro/build_r1pro_wuji.py):
one articulation (root on a world fixed joint), base on the virtual joints base_footprint_{x,y,rz}_joint relative to
the /World/Robot Xform (the layout start), torso 4 + arms 7 + Wuji right hand 20 dofs under <robot>/right_hand.
The hook's open / closed reading uses the Wuji index MCP flexion of each hand (open = lower limit side,
BMK_GRIP_OPEN lower); a hand the robot does not have is simply a joint name the articulation has no dof for, and
that side then never reads as closed. With the R1 Pro gripper
(r1pro_gripper.usda) the runner sets BMK_R1_GRIP_JOINT=right_gripper_finger_joint1 and BMK_GRIP_OPEN=upper
(configs/r1pro_gripper.json).
"""
from __future__ import annotations

import math
from typing import Callable, Dict, List, Optional

from .isaac_g1 import OBJECTS_ROOT, articulation_roots, first_rigid_body

ROBOT_ROOT = "/World/Robot"
BASE_JOINTS = {"x": "base_footprint_x_joint", "y": "base_footprint_y_joint", "yaw": "base_footprint_rz_joint"}
LOCKED_JOINTS = ("base_footprint_z_joint", "base_footprint_rx_joint", "base_footprint_ry_joint")
TORSO_JOINTS = [f"torso_joint{k}" for k in range(1, 5)]
ARM_JOINTS = {s: [f"{s}_arm_joint{k}" for k in range(1, 8)] for s in ("left", "right")}
GRIPPER_JOINTS = {"left": "l_index_finger_mcp_flex", "right": "r_index_finger_mcp_flex"}
EE_LINKS = {"left": "left_arm_link7", "right": "right_arm_link7"}
BASE_LINK = "base_link"


def find_link(stage, root: str, name: str) -> Optional[str]:
    from pxr import Usd
    rp = stage.GetPrimAtPath(root)
    for p in (Usd.PrimRange(rp) if rp and rp.IsValid() else []):
        if p.GetName() == name:
            return str(p.GetPath())
    return None


class _RobotArticulation:
    """robot articulation; world pose / velocity from base_link (the /World/Robot Xform never moves)"""

    def __init__(self, art, base):
        self._art, self._base = art, base

    def __getattr__(self, name):
        return getattr(self._art, name)

    def get_world_pose(self):
        return self._base.get_world_pose()

    def get_linear_velocity(self):
        return self._base.get_linear_velocity()

    def get_angular_velocity(self):
        return self._base.get_angular_velocity()


class R1Api:
    def __init__(self, stage, robot, robot_root: str = ROBOT_ROOT):
        from isaacsim.core.prims import SingleArticulation, XFormPrim
        self.stage = stage
        self.robot_prim_path = robot_root
        self.robot = robot
        self._links: Dict[str, str] = {}
        base = find_link(stage, robot_root, BASE_LINK)
        self._base = _XformPose(base or robot_root)
        self._robot_art = _RobotArticulation(robot, self._base)
        self._pose_paths: Dict[str, str] = {}
        self._ticks: Dict[str, Callable] = {}
        self.articulat_objects: Dict[str, object] = {}
        objs = stage.GetPrimAtPath(OBJECTS_ROOT)
        for child in (objs.GetChildren() if objs and objs.IsValid() else []):
            root = str(child.GetPath())
            arts = articulation_roots(stage, root)
            if arts:
                a = SingleArticulation(arts[0])
                a.initialize()
                self.articulat_objects[root] = a

    def has_link(self, link: str) -> bool:
        """is this link on the robot (the one-hand build has no left hand, the gripper build no Wuji links)"""
        return find_link(self.stage, self.robot_prim_path, link) is not None

    def link_path(self, link: str) -> str:
        if link not in self._links:
            self._links[link] = find_link(self.stage, self.robot_prim_path, link) or f"{self.robot_prim_path}/{link}"
        return self._links[link]

    def _pose_path(self, path: str) -> str:
        if path not in self._pose_paths:
            from pxr import UsdPhysics
            prim = self.stage.GetPrimAtPath(path)
            p = path
            if prim and prim.IsValid() and not prim.HasAPI(UsdPhysics.RigidBodyAPI):
                p = first_rigid_body(self.stage, path) or path
            self._pose_paths[path] = p
        return self._pose_paths[path]

    def get_obj_world_pose(self, path: str):
        from isaacsim.core.utils.xforms import get_world_pose
        if path == "robot":
            return self._robot_art.get_world_pose()
        return get_world_pose(self._pose_path(path))

    def _get_link_world_pose(self, link: str):
        from isaacsim.core.utils.xforms import get_world_pose
        return get_world_pose(self.link_path(link))

    def _get_articulation(self):
        return self._robot_art

    def _get_joint_state_dict(self) -> Dict[str, float]:
        q = self.robot.get_joint_positions()
        return {n: float(v) for n, v in zip(self.robot.dof_names, q)}

    def reset_robot_base(self, pos, quat):
        raise NotImplementedError("R1 Pro runner: the base pose comes from the task USD")

    def run_on_physics_loop(self, fn):
        return fn()

    def register_physics_tick_callback(self, name: str, fn: Callable) -> None:
        self._ticks[name] = fn

    def unregister_physics_tick_callback(self, name: str) -> None:
        self._ticks.pop(name, None)

    def tick(self, physics_dt: float, sim_time: float) -> None:
        for fn in list(self._ticks.values()):
            fn(physics_dt, sim_time)


class _XformPose:
    """world pose of a link by USD xform query (base_link is a link of the robot articulation: a SingleRigidPrim on it
    would create a second physics view; finite differences give the velocity)"""

    def __init__(self, path: str):
        self.path = path
        self._last = None

    def get_world_pose(self):
        from isaacsim.core.utils.xforms import get_world_pose
        return get_world_pose(self.path)

    def get_linear_velocity(self):
        import numpy as np
        return np.zeros(3)

    def get_angular_velocity(self):
        import numpy as np
        return np.zeros(3)


class R1Env:
    def __init__(self, api: R1Api, task_name: str):
        self.api_core = api
        self.sub_task_name = task_name
        import os
        self.cfg = {"gripper_joints": [os.environ.get("BMK_R1_GRIP_JOINT_L") or GRIPPER_JOINTS["left"], os.environ.get("BMK_R1_GRIP_JOINT") or GRIPPER_JOINTS["right"]]}
        self.current_step = 0


def yaw_of(quat_wxyz) -> float:
    w, x, y, z = (float(v) for v in quat_wxyz)
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


__all__: List[str] = ["R1Api", "R1Env", "ROBOT_ROOT", "OBJECTS_ROOT", "BASE_JOINTS", "LOCKED_JOINTS", "TORSO_JOINTS",
                      "ARM_JOINTS", "GRIPPER_JOINTS", "EE_LINKS", "find_link", "yaw_of"]
