"""Helpers for policy clients of tools/g1/run_episode.py (interface g1-bmk/0.1 + the walking / end-effector fields).
Plain numpy; a client imports this, the runner does not.

  pixel_to_point(obs, "head", u, v)      -> [x, y, z] in the pelvis frame (and the level frame) from the depth image
  palm_target(xyz, yaw_deg, pitch_deg)   -> [x, y, z, qw, qx, qy, qz] for the action field "ee"
  base_yaw(obs)                          -> robot heading (rad) from obs["base_pose"]

This is the counterpart of AA-Robotics-Sim's / RAX's "pixel-to-point helper": it needs --cams head --depth on the
runner. Depth is uint16 mm (0 = no depth; the store background is a Gaussian splat and has none, only meshes do).
"""
import math

import numpy as np


def _quat_to_R(qw, qx, qy, qz):
    return np.array([[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                     [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                     [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])


def depth_image(obs, cam="head"):
    d = obs["depth"][cam]
    return np.frombuffer(d["data"], dtype=np.uint16).reshape(d["shape"][:2]).astype(np.float64) / 1000.0


def pixel_to_point(obs, cam, u, v, window=2):
    """Pixel (u right, v down) -> point in the pelvis frame. The depth is the median of the valid pixels in a
    (2*window+1)^2 patch. Returns dict(pelvis=[x,y,z], level=[x,y,z], depth_m) or None when there is no depth.
    level frame: pelvis origin, z up, x along the heading (roll / pitch of the pelvis removed)."""
    D = depth_image(obs, cam)
    h, w = D.shape
    u, v = int(round(u)), int(round(v))
    patch = D[max(0, v - window):min(h, v + window + 1), max(0, u - window):min(w, u + window + 1)]
    valid = patch[patch > 0]
    if valid.size == 0:
        return None
    z = float(np.median(valid))
    c = obs["cameras"][cam]
    K = np.asarray(c["K"], dtype=float).reshape(3, 3)
    p_cam = np.array([(u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z, 1.0])   # OpenCV camera axes
    T = np.asarray(c["pose_pelvis"], dtype=float).reshape(4, 4)
    p_pel = (T @ p_cam)[:3]
    qw, qx, qy, qz = obs["base_pose"][3:7]
    Rwb = _quat_to_R(qw, qx, qy, qz)
    yaw = base_yaw(obs)
    Rlev = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    p_lev = Rlev.T @ (Rwb @ p_pel)
    return {"pelvis": p_pel.tolist(), "level": p_lev.tolist(), "depth_m": z}


def base_yaw(obs):
    qw, qx, qy, qz = obs["base_pose"][3:7]
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def palm_target(xyz, yaw_deg=0.0, pitch_deg=0.0, roll_deg=0.0):
    """Palm pose for the "ee" action: palm frame x along the fingers; rotations applied z (yaw), then y, then x."""
    cy, sy = math.cos(math.radians(yaw_deg) / 2), math.sin(math.radians(yaw_deg) / 2)
    cp, sp = math.cos(math.radians(pitch_deg) / 2), math.sin(math.radians(pitch_deg) / 2)
    cr, sr = math.cos(math.radians(roll_deg) / 2), math.sin(math.radians(roll_deg) / 2)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return [float(xyz[0]), float(xyz[1]), float(xyz[2]), qw, qx, qy, qz]
