"""Franka Panda + Franka Hand in plain Isaac Sim (generative-sim-bmk robot presets panda_table / panda_floor /
panda_omron, plugin bmk-robot-franka-panda): the `env.api_core` shim BmkJudgeHook needs (the surface of
bmk/adapters/isaac_r1pro.py, which this reuses; see bmk/adapters/isaac_g1.py for the list).

Robot: /World/Robot references robot/franka_panda/panda.usda (fixed base: the articulation root is the root fixed joint,
body0 = the /World/Robot Xform, so the arm base is where the task USD places it) or panda_omron.usda (Omron base on the
virtual joints base_x_joint / base_y_joint / base_yaw_joint relative to the /World/Robot Xform, torso_lift_joint,
then the arm). Joint names, links and the hand presets come from the robot config (configs/panda.json,
configs/panda_omron.json): the hook's open / closed reading uses panda_finger_joint1 (open = upper limit 0.04 m).
"""
from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Dict, List, Optional

from .isaac_g1 import OBJECTS_ROOT
from .isaac_r1pro import R1Api, _RobotArticulation, _XformPose, find_link, yaw_of

ROBOT_ROOT = "/World/Robot"
ROOT = Path(__file__).resolve().parents[2]


def load_cfg(path: Optional[str] = None) -> dict:
    p = Path(path or os.environ.get("BMK_PANDA_CFG") or ROOT / "configs/panda.json")
    if not p.is_absolute() and not p.exists():
        p = ROOT / p
    return json.loads(p.read_text())


class PandaApi(R1Api):
    """R1Api with the robot pose read from the config's base link (panda_link0 on a fixed mount, base_link on the
    Omron base)"""

    def __init__(self, stage, robot, cfg: dict, robot_root: str = ROBOT_ROOT):
        super().__init__(stage, robot, robot_root)
        base = find_link(stage, robot_root, cfg.get("base_link") or "panda_link0")
        self._base = _XformPose(base or robot_root)
        self._robot_art = _RobotArticulation(robot, self._base)

    def reset_robot_base(self, pos, quat):
        raise NotImplementedError("Panda runner: the base pose comes from the task USD")


class PandaEnv:
    def __init__(self, api: PandaApi, task_name: str, cfg: dict):
        self.api_core = api
        self.sub_task_name = task_name
        # [left, right]: no left hand (a joint name that does not exist -> left never closed)
        self.cfg = {"gripper_joints": ["no_left_hand", cfg.get("grip_joint") or "panda_finger_joint1"]}
        self.current_step = 0


__all__: List[str] = ["PandaApi", "PandaEnv", "ROBOT_ROOT", "OBJECTS_ROOT", "find_link", "load_cfg", "yaw_of"]
