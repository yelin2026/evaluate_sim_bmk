"""ARX X5 dual arm (generative-sim-bmk robot.preset arx_x5, plugin bmk-robot-arx-x5) in plain Isaac Sim: the
`env.api_core` shim BmkJudgeHook needs (same surface as bmk/adapters/isaac_r1pro.py).

Robot: /World/Robot references robot/arx_x5/arx_x5_dual.usd (bmk-robot-arx-x5 tools/build_arx_x5.py): ONE articulation
(root on the fixed joint root_fix, anchored to the /World/Robot Xform at the table edge), two 6-dof arms left_* / right_*
with prismatic finger joints <side>_joint7 / <side>_joint8 (0 = closed .. 0.044 m = open, no mimic: the runner drives
both). Finger links are named <side>_gripper_finger1 / 2 so the hook counts their contacts as that hand's.
The hook's open / closed reading: <side>_joint7, open at the upper limit (BMK_GRIP_OPEN=upper, configs/arx_x5_gripper.json).
"""
from __future__ import annotations

import os
from typing import List

from .isaac_g1 import OBJECTS_ROOT
from .isaac_r1pro import R1Api, find_link, yaw_of

ROBOT_ROOT = "/World/Robot"
SIDES = ("left", "right")
ARM_JOINTS = {s: [f"{s}_joint{k}" for k in range(1, 7)] for s in SIDES}
FINGER_JOINTS = {s: [f"{s}_joint7", f"{s}_joint8"] for s in SIDES}
GRIPPER_JOINTS = {s: f"{s}_joint7" for s in SIDES}
EE_LINKS = {s: f"{s}_link6" for s in SIDES}          # the TCP is 0.145 m along link6 +x (RoboDojo gripper_bias)
BASE_LINK = "base_link"
TCP_X = 0.145
GRIP_OPEN, GRIP_CLOSE_CMD = 0.044, -0.005            # closure 0 -> open, 1 -> squeeze below the closed limit


class ArxApi(R1Api):
    """R1Api without a moving base: the robot frame (base_link) is fixed to the /World/Robot Xform. Links are looked up
    as rigid bodies at <root>/<link> or <root>/<side>/<link> first: the arm meshes hold prims named after the URDF links
    (left_base_link/visuals/base_link), which a plain name search finds before the robot's own base_link"""

    def __init__(self, stage, robot, robot_root: str = ROBOT_ROOT):
        super().__init__(stage, robot, robot_root)
        from .isaac_r1pro import _RobotArticulation, _XformPose
        self._links = {}
        self._base = _XformPose(self.link_path(BASE_LINK))
        self._robot_art = _RobotArticulation(robot, self._base)

    def link_path(self, link: str) -> str:
        if link not in self._links:
            from pxr import UsdPhysics
            root = self.robot_prim_path
            side = link.split("_", 1)[0]
            for c in (f"{root}/{link}", f"{root}/{side}/{link}"):
                p = self.stage.GetPrimAtPath(c)
                if p and p.IsValid() and p.HasAPI(UsdPhysics.RigidBodyAPI):
                    self._links[link] = c
                    break
            else:
                return super().link_path(link)
        return self._links[link]

    def reset_robot_base(self, pos, quat):
        raise NotImplementedError("ARX X5 runner: the table-edge mount comes from the task USD")


class ArxEnv:
    def __init__(self, api: ArxApi, task_name: str):
        self.api_core = api
        self.sub_task_name = task_name
        self.cfg = {"gripper_joints": [os.environ.get("BMK_ARX_GRIP_LEFT") or GRIPPER_JOINTS["left"],
                                       os.environ.get("BMK_ARX_GRIP_RIGHT") or GRIPPER_JOINTS["right"]]}
        self.current_step = 0


def finger_q(closure: float) -> float:
    c = min(1.0, max(0.0, float(closure)))
    return GRIP_OPEN + c * (GRIP_CLOSE_CMD - GRIP_OPEN)


__all__: List[str] = ["ArxApi", "ArxEnv", "ROBOT_ROOT", "OBJECTS_ROOT", "SIDES", "ARM_JOINTS", "FINGER_JOINTS",
                      "GRIPPER_JOINTS", "EE_LINKS", "BASE_LINK", "TCP_X", "find_link", "finger_q", "yaw_of"]
