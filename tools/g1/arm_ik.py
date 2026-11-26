"""G1 arm kinematics for both arms (pelvis frame), for the runner's end-effector action ("ee").

Generalises kosmo/g1_kin.py (right arm, FK checked against PhysX to 2-10 mm) to either side: the chain is
pelvis -> waist yaw/roll/pitch -> {side} shoulder pitch/roll/yaw -> elbow -> wrist roll/pitch/yaw -> palm, built from
the joint frames in the USD. The palm frame is g1_kin's (x along the fingers, origin between the finger pads).
IK is damped least squares over the 7 arm joints with the waist held at its current target, like g1_kin.ik.
This is the runner's stand-in for AA-Robotics-Sim's "arm motion planner": straight-line palm interpolation +
IK per control row, joint limits respected, no collision checking.
"""
import math

import numpy as np
from scipy.spatial.transform import Rotation as Rot

WAIST = ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"]
ARM_J = ["shoulder_pitch_joint", "shoulder_roll_joint", "shoulder_yaw_joint", "elbow_joint", "wrist_roll_joint",
         "wrist_pitch_joint", "wrist_yaw_joint"]
AXIS = {"X": np.array([1.0, 0, 0]), "Y": np.array([0, 1.0, 0]), "Z": np.array([0, 0, 1.0])}
PALM_OFFSET = {"right": [0.0415, -0.003, 0.0], "left": [0.0415, 0.003, 0.0]}


def arm_joints(side):
    return [f"{side}_{j}" for j in ARM_J]


class ArmKin:
    def __init__(self, stage, robot_prim="/World/Robot"):
        from pxr import UsdPhysics
        self.jp = {}
        for jn in WAIST + arm_joints("left") + arm_joints("right"):
            p = stage.GetPrimAtPath(f"{robot_prim}/joints/{jn}")
            j = UsdPhysics.RevoluteJoint(p)
            T = np.eye(4)
            q = j.GetLocalRot0Attr().Get()
            im = q.GetImaginary()
            T[:3, :3] = Rot.from_quat([im[0], im[1], im[2], q.GetReal()]).as_matrix()
            T[:3, 3] = np.array(j.GetLocalPos0Attr().Get(), dtype=float)
            self.jp[jn] = dict(T0=T, axis=AXIS[j.GetAxisAttr().Get()],
                               lo=math.radians(j.GetLowerLimitAttr().Get()), hi=math.radians(j.GetUpperLimitAttr().Get()))
        self.palm = {}
        for side, off in PALM_OFFSET.items():
            P = np.eye(4)
            P[:3, 3] = off
            self.palm[side] = P

    def fk(self, side, q):
        """q: dict joint name -> angle (waist + that arm). Returns the 4x4 palm pose in the pelvis frame."""
        T = np.eye(4)
        for jn in WAIST + arm_joints(side):
            R = np.eye(4)
            R[:3, :3] = Rot.from_rotvec(self.jp[jn]["axis"] * q.get(jn, 0.0)).as_matrix()
            T = T @ self.jp[jn]["T0"] @ R
        return T @ self.palm[side]

    def ik(self, side, T_target, q0, iters=60, w_rot=0.35, lam=0.03, max_step=0.12, w_rest=0.1):
        """Damped least squares from q0 (dict, waist + arm). Returns (q dict, position error m, rotation error deg).
        Every arm joint stays within max_step rad of q0 (one control row), and the null space is pulled towards q0
        (w_rest), so an unreachable target moves the arm a bounded step towards the closest pose instead of
        flipping the shoulder (seen: 3.5 rad in one row, the robot fell; README_sonic.md sub-test S4)."""
        arm = arm_joints(side)
        q = dict(q0)

        def err(qq):
            T = self.fk(side, qq)
            return T, np.r_[T_target[:3, 3] - T[:3, 3],
                            Rot.from_matrix(T_target[:3, :3] @ T[:3, :3].T).as_rotvec() * w_rot]
        T, e = err(q)
        for _ in range(iters):
            if np.linalg.norm(e[:3]) < 1e-4 and np.linalg.norm(e[3:]) < 1e-3:
                break
            J = np.zeros((6, 7))
            for k, jn in enumerate(arm):
                dq = dict(q)
                dq[jn] += 1e-4
                T2 = self.fk(side, dq)
                J[:3, k] = (T2[:3, 3] - T[:3, 3]) / 1e-4
                J[3:, k] = Rot.from_matrix(T2[:3, :3] @ T[:3, :3].T).as_rotvec() / 1e-4 * w_rot
            Jp = J.T @ np.linalg.inv(J @ J.T + lam ** 2 * np.eye(6))
            dqv = Jp @ e + w_rest * (np.eye(7) - Jp @ J) @ np.array([q0[jn] - q[jn] for jn in arm])
            for alpha in (1.0, 0.5, 0.25, 0.125):     # backtracking: a step must reduce the error
                qn = dict(q)
                for k, jn in enumerate(arm):
                    lo = max(self.jp[jn]["lo"], q0[jn] - max_step)
                    hi = min(self.jp[jn]["hi"], q0[jn] + max_step)
                    qn[jn] = float(np.clip(q[jn] + alpha * dqv[k], lo, hi))
                Tn, en = err(qn)
                if np.linalg.norm(en) < np.linalg.norm(e) - 1e-6:
                    q, T, e = qn, Tn, en
                    break
            else:
                break
        T = self.fk(side, q)
        rot_err = np.degrees(np.linalg.norm(Rot.from_matrix(T_target[:3, :3] @ T[:3, :3].T).as_rotvec()))
        return q, float(np.linalg.norm(T_target[:3, 3] - T[:3, 3])), float(rot_err)


def pose7_to_T(p):
    """[x, y, z, qw, qx, qy, qz] -> 4x4."""
    T = np.eye(4)
    T[:3, 3] = p[:3]
    T[:3, :3] = Rot.from_quat([p[4], p[5], p[6], p[3]]).as_matrix()
    return T


def T_to_pose7(T):
    x, y, z, w = Rot.from_matrix(T[:3, :3]).as_quat()
    return [float(v) for v in T[:3, 3]] + [float(w), float(x), float(y), float(z)]


def interp_T(Ta, Tb, s):
    """Straight-line position, slerp orientation."""
    from scipy.spatial.transform import Slerp
    T = np.eye(4)
    T[:3, 3] = (1 - s) * Ta[:3, 3] + s * Tb[:3, 3]
    sl = Slerp([0, 1], Rot.from_matrix(np.stack([Ta[:3, :3], Tb[:3, :3]])))
    T[:3, :3] = sl([s]).as_matrix()[0]
    return T
