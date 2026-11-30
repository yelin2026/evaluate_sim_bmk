"""Carry stabiliser for the walking G1 (SONIC, direct arms): keep the palms level and at a steady height above the
floor while the pelvis bobs and sways with the gait.

Bench `carry` (tray pose, 3 m walk + 90 deg turn) without it: the arm joints track their targets to 3 mm, but the
palm still moves 6-8 cm up and down: the pelvis bobs 4-5 cm (3 cm in 0.1 s at heel strike), walks 2 cm lower than
it stands, and the torso rolls and pitches with every step.

How: when it is switched on, the pelvis height above the lower foot, the pelvis roll / pitch and the waist joints
are frozen as the reference ("the robot as it stood"). Every control step the palm target is the commanded arm pose
seen from that reference pelvis (placed at the current x / y / yaw, at the frozen height above the low-passed floor
under the lower foot), and the arm joints get the correction that puts the palm there from the actual pelvis,
predicted LEAD s ahead from its velocity (arm PD lag). The correction is one damped least-squares step with the arm
Jacobian at the commanded pose. Tried first: a low-passed pelvis frame as the reference (follows the 2 cm walking
crouch, palm range 5.2 cm) and an iterative IK per step (too slow for the heel strike, traded palm tilt for height:
31 deg spikes). New arm / ee commands move the target with them; standing still nothing changes.

It needs bent elbows: with the arms hanging nearly straight (bench carry_hang, G1 elbow 1.45 rad = almost straight,
since elbow 0 is a right angle) no arm joint can raise the palm (< 1 cm per 0.1 rad),
so the palm just follows the shoulder there.

Explicit only (runner action "carry_level"): it changes the arm joints of any pose it is on for; switch it on once
the robot stands in the posture it will carry in.
"""
import os

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from tools.g1.arm_ik import AXIS, WAIST, arm_joints

LEAD = float(os.environ.get("CARRY_LEAD", 0.03))       # s, pelvis pose predicted this far ahead (arm PD lag)
TAU_FLOOR = 0.5    # s, low-pass of the floor height under the lower foot
MAX_DEV = 0.40     # rad, the correction never moves an arm joint further than this from its commanded value
W_ROT = 0.5        # m per rad: orientation weight in the least-squares step
LAM = float(os.environ.get("CARRY_LAM", 0.06))        # damping: forearm-forward poses (palm height 2.6 cm per 0.1 rad shoulder pitch) keep ~90 % of the
#                    step; near-straight hanging arms (< 1 cm per 0.1 rad) only get small corrections instead of swings
LEG_J = ["hip_pitch_joint", "hip_roll_joint", "hip_yaw_joint", "knee_joint", "ankle_pitch_joint", "ankle_roll_joint"]


class CarryLevel:
    def __init__(self, kin, names, dt, pelvis_state, stage, robot_prim="/World/Robot"):
        """kin: tools.g1.arm_ik.ArmKin; names: articulation dof names;
        pelvis_state(): (pos xyz, quat wxyz, linear velocity, angular velocity), world frame."""
        from pxr import UsdPhysics
        self.kin, self.dt, self.pelvis_state = kin, dt, pelvis_state
        self.idx = {n: i for i, n in enumerate(names)}
        self.leg = {}
        for side in ("left", "right"):
            ch = []
            for j in LEG_J:
                jn = f"{side}_{j}"
                jt = UsdPhysics.RevoluteJoint(stage.GetPrimAtPath(f"{robot_prim}/joints/{jn}"))
                T = np.eye(4)
                q = jt.GetLocalRot0Attr().Get()
                im = q.GetImaginary()
                T[:3, :3] = Rot.from_quat([im[0], im[1], im[2], q.GetReal()]).as_matrix()
                T[:3, 3] = np.array(jt.GetLocalPos0Attr().Get(), dtype=float)
                ch.append((self.idx[jn], T, AXIS[jt.GetAxisAttr().Get()]))
            self.leg[side] = ch
        self.sides = ()
        self.ref = None
        self.J = {}

    def set(self, sides):
        """sides: iterable of "left" / "right" (empty = off). The reference is taken at the next step."""
        sides = tuple(s for s in ("left", "right") if s in tuple(sides))
        if sides != self.sides:
            self.ref, self.J = None, {}
        self.sides = sides

    @property
    def on(self):
        return bool(self.sides)

    def ankle_z(self, q_full, T_pel):
        """World z of the lower ankle (pelvis pose T_pel, measured leg joints)."""
        zs = []
        for ch in self.leg.values():
            T = T_pel.copy()
            for i, T0, ax in ch:
                R = np.eye(4)
                R[:3, :3] = Rot.from_rotvec(ax * float(q_full[i])).as_matrix()
                T = T @ T0 @ R
            zs.append(T[2, 3])
        return min(zs)

    def jac(self, side, q):
        """Damped pseudo-inverse of the palm Jacobian (pelvis frame, rotation weighted W_ROT) at q, cached per arm
        pose, and the palm pose there."""
        arm = arm_joints(side)
        key = np.array([q[n] for n in arm])
        c = self.J.get(side)
        if c is not None and np.abs(c[0] - key).max() < 0.02:
            return c[1]
        T = self.kin.fk(side, q)
        J = np.zeros((6, 7))
        for k, jn in enumerate(arm):
            dq = dict(q)
            dq[jn] += 1e-4
            T2 = self.kin.fk(side, dq)
            J[:3, k] = (T2[:3, 3] - T[:3, 3]) / 1e-4
            J[3:, k] = Rot.from_matrix(T2[:3, :3] @ T[:3, :3].T).as_rotvec() / 1e-4 * W_ROT
        Jp = J.T @ np.linalg.inv(J @ J.T + LAM ** 2 * np.eye(6))
        self.J[side] = (key, Jp)
        return Jp

    def __call__(self, tf, q_full):
        """tf: full target vector (commanded, slewed); q_full: measured joints. Returns tf with corrected arms."""
        if not self.sides:
            return tf
        pos, quat, v, w = (np.asarray(a, dtype=float) for a in self.pelvis_state())
        R_act = Rot.from_quat([quat[1], quat[2], quat[3], quat[0]])
        yaw, pitch, roll = R_act.as_euler("ZYX")
        T_act = np.eye(4)
        T_act[:3, :3], T_act[:3, 3] = R_act.as_matrix(), pos
        floor = self.ankle_z(q_full, T_act)
        waist = {n: float(q_full[self.idx[n]]) for n in WAIST}
        if self.ref is None:
            self.ref = dict(h=float(pos[2] - floor), roll=float(roll), pitch=float(pitch), waist=dict(waist),
                            floor=floor)
        r = self.ref
        r["floor"] += min(1.0, self.dt / TAU_FLOOR) * (floor - r["floor"])
        T_pred = np.eye(4)            # actual pelvis, LEAD s ahead
        T_pred[:3, :3] = (Rot.from_rotvec(w * LEAD) * R_act).as_matrix()
        T_pred[:3, 3] = pos + v * LEAD
        T_ref = np.eye(4)             # reference pelvis: frozen height above the floor, roll, pitch; current x y yaw
        T_ref[:3, :3] = Rot.from_euler("ZYX", [yaw + w[2] * LEAD, r["pitch"], r["roll"]]).as_matrix()
        T_ref[:3, 3] = [T_pred[0, 3], T_pred[1, 3], r["floor"] + r["h"]]
        T_rel = np.linalg.inv(T_pred) @ T_ref
        out = tf.copy()
        for side in self.sides:
            arm = arm_joints(side)
            q_nom = dict(r["waist"])
            q_nom.update({n: float(tf[self.idx[n]]) for n in arm})
            Jp = self.jac(side, q_nom)
            T_des = T_rel @ self.kin.fk(side, q_nom)   # palm target, actual (predicted) pelvis frame
            q_cur = dict(q_nom)
            q_cur.update(waist)                          # the commanded arm with the measured waist
            T_cur = self.kin.fk(side, q_cur)
            e = np.r_[T_des[:3, 3] - T_cur[:3, 3], Rot.from_matrix(T_des[:3, :3] @ T_cur[:3, :3].T).as_rotvec() * W_ROT]
            dq = np.clip(Jp @ e, -MAX_DEV, MAX_DEV)
            for k, n in enumerate(arm):
                out[self.idx[n]] = q_nom[n] + float(dq[k])
        return out
