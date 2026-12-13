"""Unitree G1 (29 DoF + Dex1 two-finger gripper) in plain Isaac Sim: the `env.api_core` shim the BMK hook needs.

Genie Sim does not support the Unitree G1, so tools/g1/run_episode.py drives Isaac Sim itself and hands
BmkJudgeHook (geniesim_hook.py) a small object with the same surface Genie Sim's env has:

  env.api_core.robot_prim_path              robot root (/World/Robot)
  env.api_core.get_obj_world_pose(path)     (pos xyz, quat wxyz); for an object root that is a plain Xform the
                                            first rigid body under it is used (kosmo assets: <obj>/Model/Links/<link>)
  env.api_core.articulat_objects            {object root path: SingleArticulation of the articulation root under it}
  env.api_core._get_articulation()          robot articulation; world pose / velocity come from the pelvis
  env.api_core._get_joint_state_dict()      {dof name: position}
  env.api_core._get_link_world_pose(link)   world pose of /World/Robot/<link>
  env.api_core.run_on_physics_loop(fn)      runs fn now (the runner is single-threaded)
  env.api_core.(un)register_physics_tick_callback(name, fn)   fn(physics_dt, sim_time) after every physics step
  env.cfg["gripper_joints"]                 [left, right] finger joints the hook uses for open / closed

Nothing here imports Genie Sim. Everything Isaac-specific is imported lazily (after SimulationApp starts).
"""
from __future__ import annotations

from typing import Callable, Dict, List, Optional

ROBOT_ROOT = "/World/Robot"
OBJECTS_ROOT = "/World/Objects"

# Dex1: two prismatic fingers per hand (left_hand_Joint1_1 / Joint2_1, range -0.02 .. 0.0245 m, X axis).
# The hook reads one finger per side to decide open / closed (BMK_GRIP_OPEN / BMK_GRIP_DELTA set by the runner).
GRIPPER_JOINTS = {"left": "left_hand_Joint1_1", "right": "right_hand_Joint1_1"}
FINGER_JOINTS = {side: [f"{side}_hand_Joint1_1", f"{side}_hand_Joint2_1"] for side in ("left", "right")}
EE_LINKS = {"left": "left_hand_base_link", "right": "right_hand_base_link"}
ARM_JOINTS = {side: [f"{side}_{j}_joint" for j in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
                                                   "wrist_roll", "wrist_pitch", "wrist_yaw")]
              for side in ("left", "right")}
WAIST_JOINTS = ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"]


def first_rigid_body(stage, root: str) -> Optional[str]:
    from pxr import Usd, UsdPhysics
    rp = stage.GetPrimAtPath(root)
    if not rp or not rp.IsValid():
        return None
    for prim in Usd.PrimRange(rp):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            return str(prim.GetPath())
    return None


def articulation_roots(stage, root: str) -> List[str]:
    from pxr import Usd, UsdPhysics
    rp = stage.GetPrimAtPath(root)
    if not rp or not rp.IsValid():
        return []
    return [str(p.GetPath()) for p in Usd.PrimRange(rp) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]


class _RobotArticulation:
    """SingleArticulation of the robot, but world pose / velocity read from the pelvis rigid body
    (the /World/Robot Xform itself never moves; the pelvis does once the base is not fixed)."""

    def __init__(self, art, pelvis):
        self._art, self._pelvis = art, pelvis

    def __getattr__(self, name):
        return getattr(self._art, name)

    def get_world_pose(self):
        return self._pelvis.get_world_pose()

    def get_linear_velocity(self):
        return self._pelvis.get_linear_velocity()

    def get_angular_velocity(self):
        return self._pelvis.get_angular_velocity()


class G1Api:
    def __init__(self, stage, robot, robot_root: str = ROBOT_ROOT):
        from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
        self.stage = stage
        self.robot_prim_path = robot_root
        # 钩子写真值 / 定位文件（BMK_TARGET_FILE，geniesim_hook.StateReader.write_targets）用：底座 = 骨盆（Agent2FootAct 的
        # base_link），夹爪中心 = hand_base_link 沿 +y（手指方向）0.12 m（Dex1 指垫中心，Agent2FootAct g1_dex1_embodiment.json）；
        # 夹爪系 = Agent2FootAct 的 ee 系（+z 手指方向 = hand +y，+y 开合 = hand +x，+x = hand +z）
        self.target_base_link = "pelvis"
        self.target_gripper_centers = {s: (f"{s}_hand_base_link", [0.0, 0.12, 0.0],
                                           [[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]]) for s in ("left", "right")}
        self.robot = robot                                   # initialized SingleArticulation of the robot
        from pxr import UsdPhysics
        if stage.GetPrimAtPath(f"{robot_root}/pelvis").HasAPI(UsdPhysics.ArticulationRootAPI):
            # floating base: the pelvis is the articulation root link. The tensor API has no standalone rigid body
            # for it, and even a failed SingleRigidPrim attempt invalidates the physics view, so do not try;
            # the articulation root pose / velocity are the pelvis pose / velocity.
            pelvis = robot
        else:
            pelvis = SingleRigidPrim(f"{robot_root}/pelvis")
        self._robot_art = _RobotArticulation(robot, pelvis)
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

    # ---- poses ----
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
        return get_world_pose(f"{self.robot_prim_path}/{link}")

    # ---- robot ----
    def _get_articulation(self):
        return self._robot_art

    def _get_joint_state_dict(self) -> Dict[str, float]:
        q = self.robot.get_joint_positions()
        return {n: float(v) for n, v in zip(self.robot.dof_names, q)}

    def reset_robot_base(self, pos, quat):
        raise NotImplementedError("G1 runner: the base pose comes from the task USD (fixed root_joint)")

    # ---- loop ----
    def run_on_physics_loop(self, fn):
        return fn()

    def register_physics_tick_callback(self, name: str, fn: Callable) -> None:
        self._ticks[name] = fn

    def unregister_physics_tick_callback(self, name: str) -> None:
        self._ticks.pop(name, None)

    def tick(self, physics_dt: float, sim_time: float) -> None:
        for fn in list(self._ticks.values()):
            fn(physics_dt, sim_time)


class G1Env:
    """What BmkJudgeHook.start_callback / end_callback read from Genie Sim's env."""

    def __init__(self, api: G1Api, task_name: str):
        self.api_core = api
        self.sub_task_name = task_name
        self.cfg = {"gripper_joints": [GRIPPER_JOINTS["left"], GRIPPER_JOINTS["right"]]}
        self.current_step = 0
