"""G1 right-arm kinematics built from the USD joint frames (pure numpy/pxr, no simulator).

Chain: pelvis -> waist yaw/roll/pitch -> right shoulder pitch/roll/yaw -> elbow -> wrist roll/pitch/yaw -> palm.
FK was checked against PhysX: palm position differs by 2-10 mm.
"""
import math

import numpy as np
from pxr import Usd, UsdPhysics
from scipy.spatial.transform import Rotation as Rot

CHAIN = ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
         "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
         "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint"]
ARM = CHAIN[3:]
AXIS = {"X": np.array([1.0, 0, 0]), "Y": np.array([0, 1.0, 0]), "Z": np.array([0, 0, 1.0])}
PALM = np.eye(4)
PALM[:3, 3] = [0.0415, -0.003, 0.0]
# arms folded in front of the chest (safe for turning / standing at the counter)
TUCK = {"right_shoulder_pitch_joint": 0.15, "right_shoulder_roll_joint": -0.12, "right_shoulder_yaw_joint": 0.0,
        "right_elbow_joint": 1.45, "right_wrist_roll_joint": 0.0, "right_wrist_pitch_joint": 0.0,
        "right_wrist_yaw_joint": 0.0}


def load(stage_or_path, robot_prim="/World/Robot"):
    stage = Usd.Stage.Open(stage_or_path) if isinstance(stage_or_path, str) else stage_or_path
    jp = {}
    for jn in CHAIN:
        p = stage.GetPrimAtPath(f"{robot_prim}/joints/{jn}")
        if not p.IsValid():
            p = [x for x in stage.Traverse() if x.GetName() == jn][0]
        j = UsdPhysics.RevoluteJoint(p)
        T = np.eye(4)
        q = j.GetLocalRot0Attr().Get()
        im = q.GetImaginary()
        T[:3, :3] = Rot.from_quat([im[0], im[1], im[2], q.GetReal()]).as_matrix()
        T[:3, 3] = np.array(j.GetLocalPos0Attr().Get(), dtype=float)
        jp[jn] = dict(T0=T, axis=AXIS[j.GetAxisAttr().Get()],
                      lo=math.radians(j.GetLowerLimitAttr().Get()), hi=math.radians(j.GetUpperLimitAttr().Get()))
    return jp


def fk(jp, q):
    T = np.eye(4)
    for jn in CHAIN:
        R = np.eye(4)
        R[:3, :3] = Rot.from_rotvec(jp[jn]["axis"] * q.get(jn, 0.0)).as_matrix()
        T = T @ jp[jn]["T0"] @ R
    return T @ PALM


def ik(jp, T_target, q0, iters=80, w_rot=0.35, lam=0.03):
    q = dict(q0)
    for _ in range(iters):
        T = fk(jp, q)
        ep = T_target[:3, 3] - T[:3, 3]
        er = Rot.from_matrix(T_target[:3, :3] @ T[:3, :3].T).as_rotvec() * w_rot
        if np.linalg.norm(ep) < 1e-4 and np.linalg.norm(er) < 1e-3:
            break
        J = np.zeros((6, len(ARM)))
        for k, jn in enumerate(ARM):
            dq = dict(q)
            dq[jn] += 1e-4
            T2 = fk(jp, dq)
            J[:3, k] = (T2[:3, 3] - T[:3, 3]) / 1e-4
            J[3:, k] = Rot.from_matrix(T2[:3, :3] @ T[:3, :3].T).as_rotvec() / 1e-4 * w_rot
        dqv = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), np.r_[ep, er])
        for k, jn in enumerate(ARM):
            q[jn] = float(np.clip(q[jn] + dqv[k], jp[jn]["lo"], jp[jn]["hi"]))
    T = fk(jp, q)
    rot_err = np.degrees(np.linalg.norm(Rot.from_matrix(T_target[:3, :3] @ T[:3, :3].T).as_rotvec()))
    return q, float(np.linalg.norm(T_target[:3, 3] - T[:3, 3])), float(rot_err)


def pose(xyz, yaw_deg=0.0, R=None):
    T = np.eye(4)
    T[:3, :3] = R if R is not None else Rot.from_euler("z", yaw_deg, degrees=True).as_matrix()
    T[:3, 3] = xyz
    return T


SEEDS = [TUCK,
         {"right_shoulder_pitch_joint": -0.7, "right_shoulder_roll_joint": -0.3, "right_shoulder_yaw_joint": 0.3,
          "right_elbow_joint": 0.8, "right_wrist_roll_joint": 0.0, "right_wrist_pitch_joint": 0.0,
          "right_wrist_yaw_joint": 0.0}]


def best_grasp(jp, centre, g_nom, waists, yaws, extra=None, seeds=SEEDS):
    """centre: object centre in pelvis frame. palm = centre - Rz(yaw) g_nom, palm rot = Rz(yaw).
    extra(T_grasp) -> list of further palm targets that must also be reachable at the same waist/yaw.
    Returns best (score, waist_deg, yaw_deg, q, residuals)."""
    best = None
    for w in waists:
        for y in yaws:
            R = Rot.from_euler("z", y, degrees=True).as_matrix()
            Tg = pose(centre - R @ g_nom, R=R)
            targets = [Tg] + (extra(Tg) if extra else [])
            res, qs = [], []
            for T in targets:
                cand = []
                for s in seeds:
                    q0 = dict(s)
                    q0["waist_yaw_joint"] = math.radians(w)
                    cand.append(ik(jp, T, q0, iters=60))
                q, pe, re = min(cand, key=lambda c: c[1] + c[2] / 300)
                res.append((pe, re))
                qs.append(q)
            score = max(pe + re / 300 for pe, re in res)
            if best is None or score < best[0]:
                best = (score, w, y, qs, res)
    return best
