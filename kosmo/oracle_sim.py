"""Shared Isaac Sim runtime for the BMK-2 reference solutions (oracles). Import AFTER SimulationApp.

What is scripted vs physical (same convention as render_task3.py):
  * robot = fixed-base G1; walking = pelvis pose moved along a path + leg gait animation;
  * arm/waist joints are set every frame from offline IK keyframes (oracle_plan.py) and held by the drives;
  * grasp = AttachGrasp: a PhysX joint created between the palm link and the object link at the moment of
    grasping (FixedJoint for rigid pick-up, SphericalJoint for a bar handle the hand can roll on).
    It is the only "non-physical" piece of manipulation and sits behind a 2-method interface
    (attach(target_path) / release()) so bmk1's friction grasp can replace it.
  * everything else (door hinge, thermos, other objects, table contacts) is plain PhysX.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdPhysics
from scipy.spatial.transform import Rotation as Rot

import omni.usd
from isaacsim.core.api import SimulationContext
from isaacsim.core.prims import SingleArticulation, SingleXFormPrim
from isaacsim.core.utils.types import ArticulationAction

RB = "/World/Robot"
PALM = f"{RB}/right_hand_palm_link"
PELVIS_Z = 0.793
FINGERS_CLOSED = {"right_hand_index_0_joint": 0.9, "right_hand_index_1_joint": 0.9,
                  "right_hand_middle_0_joint": 0.9, "right_hand_middle_1_joint": 0.9,
                  "right_hand_thumb_0_joint": 0.0, "right_hand_thumb_1_joint": -0.5, "right_hand_thumb_2_joint": -0.9}
LEFT_DOWN = {"left_shoulder_pitch_joint": 0.25, "left_shoulder_roll_joint": 0.20, "left_shoulder_yaw_joint": 0.0,
             "left_elbow_joint": 0.35, "left_wrist_roll_joint": 0.0, "left_wrist_pitch_joint": 0.0,
             "left_wrist_yaw_joint": 0.0}


def smooth(t):
    return t * t * (3 - 2 * t)


def T_of(pos, quat_wxyz):
    T = np.eye(4)
    T[:3, :3] = Rot.from_quat([quat_wxyz[1], quat_wxyz[2], quat_wxyz[3], quat_wxyz[0]]).as_matrix()
    T[:3, 3] = pos
    return T


def tilt_deg(T):
    return math.degrees(math.acos(float(np.clip(T[2, 2], -1, 1))))


class Rig:
    def __init__(self, app, task_usda, physics_dt=1 / 120, substeps=4):
        self.app = app
        omni.usd.get_context().open_stage(task_usda)
        for _ in range(30):
            app.update()
        self.stage = omni.usd.get_context().get_stage()
        self.substeps = substeps
        self.sim = SimulationContext(physics_dt=physics_dt, rendering_dt=physics_dt * substeps,
                                     stage_units_in_meters=1.0)
        self.sim.initialize_physics()
        self.sim.play()
        self.robot = SingleArticulation(RB)
        self.robot.initialize()
        self.dof = list(self.robot.dof_names)
        self.idx = {n: i for i, n in enumerate(self.dof)}
        init_deg = self.stage.GetRootLayer().customLayerData.get("init_joint_positions_deg", {})
        self.Q = np.zeros(len(self.dof))
        for n, v in init_deg.items():
            self.Q[self.idx[n]] = math.radians(v)
        self.palm = SingleXFormPrim(PALM)
        self.base = np.zeros(2)
        self.yaw = 0.0
        self.hooks = []        # called every physics substep: f(rig)
        self.frame_hooks = []  # called every frame (after the substeps): f(rig)
        self.t = 0.0
        self.phase = "init"
        self.finger_scale = 1.0

    # ------------------------------------------------------------------ robot state
    def set_base(self, xy, yaw_deg):
        self.base = np.array(xy, dtype=float)
        self.yaw = float(yaw_deg)

    def base_T(self):
        T = np.eye(4)
        T[:3, :3] = Rot.from_euler("z", self.yaw, degrees=True).as_matrix()
        T[:3, 3] = [self.base[0], self.base[1], PELVIS_Z]
        return T

    def set_q(self, qd):
        for n, v in qd.items():
            if n in self.idx:
                self.Q[self.idx[n]] = v

    def get_q(self, names):
        return {n: float(self.Q[self.idx[n]]) for n in names}

    def apply(self):
        y = math.radians(self.yaw)
        self.robot.set_world_pose(position=np.array([self.base[0], self.base[1], PELVIS_Z]),
                                  orientation=np.array([math.cos(y / 2), 0, 0, math.sin(y / 2)]))
        self.robot.set_joint_positions(self.Q)
        self.robot.set_joint_velocities(np.zeros(len(self.dof)))
        self.robot.apply_action(ArticulationAction(joint_positions=self.Q))

    def frames(self, n, fn=None):
        for k in range(n):
            if fn:
                fn(k / max(1, n - 1), k)
            self.apply()
            for _ in range(self.substeps):
                for h in self.hooks:
                    h(self)
                self.sim.step(render=False)
                self.t += self.sim.get_physics_dt()
            for h in self.frame_hooks:
                h(self)

    def palm_world(self):
        p, q = self.palm.get_world_pose()
        return T_of(p, q)

    # ------------------------------------------------------------------ legs / walking (scripted)
    def gait(self, phase, amp=1.0):
        Q, I = self.Q, self.idx
        for side, ph in (("left", phase), ("right", phase + math.pi)):
            s = math.sin(ph)
            Q[I[f"{side}_hip_pitch_joint"]] = -0.28 * s * amp - 0.05 * amp
            Q[I[f"{side}_knee_joint"]] = (0.10 + 0.55 * max(0.0, s)) * amp
            Q[I[f"{side}_ankle_pitch_joint"]] = (-0.05 - 0.30 * max(0.0, s)) * amp + 0.084 * s * amp

    def legs_stand(self):
        for side in ("left", "right"):
            for j in ("hip_pitch", "knee", "ankle_pitch"):
                self.Q[self.idx[f"{side}_{j}_joint"]] = 0.0

    def turn_to(self, yaw_deg, rate=70.0):
        y0 = self.yaw
        dy = (yaw_deg - y0 + 180.0) % 360.0 - 180.0
        n = max(8, int(abs(dy) / rate * 30))
        if abs(dy) < 1.0:
            self.yaw = yaw_deg
            return

        def f(t, k):
            self.yaw = y0 + dy * smooth(t)
            self.gait(k * 2 * math.pi / 22, amp=0.6 * min(1.0, 4 * t, 4 * (1 - t)))
        self.frames(n, f)
        self.legs_stand()

    def step_to(self, xy, speed=0.30, keep_yaw=True):
        """short shuffle (sideways/backwards allowed) keeping the heading"""
        b0 = self.base.copy()
        d = float(np.linalg.norm(np.array(xy) - b0))
        if d < 0.005:
            return
        n = max(10, int(d / speed * 30))

        def f(t, k):
            self.base = b0 + (np.array(xy) - b0) * smooth(t)
            self.gait(k * 2 * math.pi / 22, amp=0.5 * min(1.0, 4 * t, 4 * (1 - t)))
        self.frames(n, f)
        self.legs_stand()

    def walk_path(self, pts, speed=0.45, final_yaw=None):
        """turn in place towards each waypoint, walk straight to it; then turn to final_yaw"""
        for p in pts:
            p = np.array(p, dtype=float)
            d = p - self.base
            L = float(np.linalg.norm(d))
            if L < 0.01:
                continue
            self.turn_to(math.degrees(math.atan2(d[1], d[0])))
            b0 = self.base.copy()
            n = max(10, int(L / speed * 30))

            def f(t, k, b0=b0, p=p):
                self.base = b0 + (p - b0) * smooth(t)
                self.gait(k * 2 * math.pi / 22, amp=min(1.0, 4 * t, 4 * (1 - t)))
            self.frames(n, f)
            self.legs_stand()
        if final_yaw is not None:
            self.turn_to(final_yaw)

    # ------------------------------------------------------------------ arm motion
    def move_q(self, qb, n, fingers=None):
        """smooth joint-space move from the current joints to qb (dict); fingers: None|'close'|'open'"""
        qa = self.get_q([k for k in qb if k in self.idx])

        def f(t, k):
            s = smooth(t)
            self.set_q({j: qa[j] + (qb[j] - qa[j]) * s for j in qa})
            if fingers:
                self.set_fingers(s if fingers == "close" else 1 - s)
        self.frames(n, f)

    def follow_q(self, qs, n_per):
        """pass through a dense list of joint keyframes (Cartesian path pre-solved by IK)"""
        for q in qs:
            self.move_lin(q, n_per)

    def move_lin(self, qb, n):
        qa = self.get_q([k for k in qb if k in self.idx])

        def f(t, k):
            s = (k + 1) / n
            self.set_q({j: qa[j] + (qb[j] - qa[j]) * s for j in qa})
        self.frames(n, f)

    def set_fingers(self, s):
        self.set_q({j: v * s * self.finger_scale for j, v in FINGERS_CLOSED.items()})


class AttachGrasp:
    """Temporary grasp: a PhysX joint palm <-> object link at the current relative pose.
    kind='fixed' (rigid pick) or 'spherical' (hand may roll about the grasped bar).
    Replace with a friction grasp by providing the same attach()/release() methods."""

    def __init__(self, rig, palm_path=PALM, kind="fixed", path="/World/OracleGrasp"):
        self.rig, self.palm_path, self.kind, self.path = rig, palm_path, kind, path
        self.target = None

    def attach(self, target_path, anchor_world=None):
        st = self.rig.stage
        Tp = T_of(*SingleXFormPrim(self.palm_path).get_world_pose())
        To = T_of(*SingleXFormPrim(target_path).get_world_pose())
        A = np.array(anchor_world if anchor_world is not None else Tp[:3, 3], dtype=float)
        J = (UsdPhysics.FixedJoint if self.kind == "fixed" else UsdPhysics.SphericalJoint).Define(st, self.path)
        J.CreateBody0Rel().SetTargets([Sdf.Path(self.palm_path)])
        J.CreateBody1Rel().SetTargets([Sdf.Path(target_path)])
        for (T, pos_attr, rot_attr) in ((Tp, J.CreateLocalPos0Attr, J.CreateLocalRot0Attr),
                                        (To, J.CreateLocalPos1Attr, J.CreateLocalRot1Attr)):
            Ti = np.linalg.inv(T)
            pos_attr().Set(Gf.Vec3f(*(Ti[:3, :3] @ A + Ti[:3, 3]).tolist()))
            q = Rot.from_matrix(Ti[:3, :3]).as_quat()  # world-aligned joint frame
            rot_attr().Set(Gf.Quatf(float(q[3]), float(q[0]), float(q[1]), float(q[2])))
        # NB: author only bodies + local frames. Setting further joint attributes (breakForce,
        # collisionEnabled) on a joint created during play left it inert in Isaac 6.2 (attach sub-test).
        self.target = target_path

    def release(self):
        if self.target is not None:
            self.rig.stage.RemovePrim(self.path)
            self.target = None

    @property
    def holding(self):
        return self.target is not None


class Monitor:
    """per-phase disturbance log for a set of rigid prims: max speed and displacement per phase"""

    def __init__(self, rig, paths, speed_warn=1.0):
        self.rig = rig
        self.prims = {p: SingleXFormPrim(p) for p in paths}
        self.ref = {p: self.pose(p) for p in paths}
        self.prev = {p: self.ref[p][:3, 3].copy() for p in paths}
        self.init = {p: self.ref[p].copy() for p in paths}
        self.speed_warn = speed_warn
        self.max_speed = {}
        self.events = []
        self.exclude = set()
        rig.frame_hooks.append(self.on_frame)

    def pose(self, p):
        return T_of(*self.prims[p].get_world_pose())

    def on_frame(self, rig):
        dt = rig.sim.get_physics_dt() * rig.substeps
        for p in self.prims:
            x = self.pose(p)[:3, 3]
            v = float(np.linalg.norm(x - self.prev[p]) / dt)
            self.prev[p] = x
            if p in self.exclude:
                continue
            key = (rig.phase, p)
            if v > self.max_speed.get(key, 0.0):
                self.max_speed[key] = v
            if v > self.speed_warn:
                self.events.append((rig.phase, p, v))

    def summary(self, exclude=()):
        """final displacement / tilt change of every watched prim vs the start"""
        out = {}
        for p in self.prims:
            if p in exclude:
                continue
            T0, T1 = self.init[p], self.pose(p)
            dtilt = abs(tilt_deg(T1) - tilt_deg(T0))
            out[p] = dict(disp=float(np.linalg.norm(T1[:3, 3] - T0[:3, 3])), dtilt=dtilt)
        return out
