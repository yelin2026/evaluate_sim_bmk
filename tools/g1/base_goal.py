"""Closed-loop base goal for the walking G1 (run_episode.py action field "base_goal"), plain python.

Semantics follow genie_sim's wheels POSE_DELTA: base_goal = [dx, dy, dyaw] (m, m, rad) relative to the pelvis pose
at the moment the action arrives (the anchor), expressed in the anchor frame (x forward, y left, yaw CCW).
The runner then generates base_vel every control step until the pelvis is within POS_TOL / YAW_TOL of the goal,
and keeps holding it (re-engages when it drifts past twice the tolerance) until a new base_goal or an explicit
base_vel (which cancels the goal) arrives.

Controller, shaped by what the SONIC controller does well (README_sonic.md): forward walking and in-place turns are
reliable, backwards / sideways are slow. Far (> NEAR): turn on the spot towards the goal when the bearing is off by
more than TURN_ENTER, else walk forward steering onto it. Near: small body-frame corrections (vx, vy) while turning to
the final heading. At the goal: turn on the spot to the final heading.
Obs (runner): goal_done, goal_err = goal minus current pose in the current pelvis frame [dx, dy, dyaw],
odom = current pose relative to the anchor in the anchor frame [dx, dy, dyaw].
"""
import math

import numpy as np

POS_TOL, YAW_TOL = 0.06, math.radians(6)
HOLD_BAND = 2.5              # once reached, the goal counts as done until the pose drifts past HOLD_BAND x the tolerance
W_ALIGN_MIN = 0.4            # rad/s: SONIC barely turns for smaller in-place commands (run goal1: stuck at 6-8 deg)
V_NEAR_MIN = 0.12            # m/s, smallest forward / backward command near the goal
LAT_MAX = 0.10               # a mostly-sideways offset above this is walked as turn / walk / turn even when near
                             # (run g1g: 0.15-0.2 m side offsets never closed with vy)
NEAR = 0.6                   # within this, no turning towards the goal: body-frame vx / vy at the final heading.
                             # (turn-walk-turn for a 0.4 m side step swung the robot into the counter: run g1d)
TURN_ENTER, TURN_EXIT = math.radians(35), math.radians(12)
V_FAR, W_SPOT = 0.35, 0.5
ACC, WACC = 0.5, 1.0                     # command rate limits (m/s^2, rad/s^2)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def rel(a, b):
    """pose b in the frame of pose a (x, y, yaw) -> [dx, dy, dyaw]"""
    dx, dy = b[0] - a[0], b[1] - a[1]
    c, s = math.cos(a[2]), math.sin(a[2])
    return [c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2])]


def compose(a, d):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * d[0] - s * d[1], a[1] + s * d[0] + c * d[1], wrap(a[2] + d[2]))


class BaseGoal:
    def __init__(self, lim_lo, lim_hi):
        self.lo, self.hi = np.asarray(lim_lo, float), np.asarray(lim_hi, float)
        self.anchor, self.goal, self.active, self.done = None, None, False, False
        self.cmd = np.zeros(3)
        self.mode = "walk"            # walk | spot (turn on the spot towards the goal) | align | hold
        self.err = [0.0, 0.0, 0.0]

    def start(self, pose):
        if self.anchor is None:
            self.anchor = tuple(pose)

    def set(self, pose, delta):
        d = list(np.asarray(delta, dtype=float).reshape(-1, 3)[-1])   # a chunk of rows: the last row counts
        self.anchor = tuple(pose)
        self.goal = compose(self.anchor, d)
        self.active, self.done, self.mode = True, False, "walk"

    def cancel(self):
        self.active = False

    def odom(self, pose):
        return rel(self.anchor, pose) if self.anchor is not None else [0.0, 0.0, 0.0]

    def step(self, pose, dt):
        """base_vel for this control step (rate limited, clipped to the interface limits)"""
        ex, ey, eyaw = rel(pose, self.goal)
        self.err = [ex, ey, eyaw]
        d = math.hypot(ex, ey)
        bearing = math.atan2(ey, ex)
        want = np.zeros(3)
        if self.mode == "hold" and (d > HOLD_BAND * POS_TOL or abs(eyaw) > HOLD_BAND * YAW_TOL):
            self.mode, self.done = "walk", False
        if self.mode in ("walk", "spot") and d <= POS_TOL:
            self.mode = "align"
        lateral = abs(ey) > LAT_MAX and abs(ey) > 0.7 * abs(ex)     # mostly sideways: SONIC side steps barely move
        if self.mode == "walk" and (d > NEAR or lateral) and abs(bearing) > TURN_ENTER:
            self.mode = "spot"
        if self.mode == "spot":
            if abs(bearing) < TURN_EXIT or (d <= NEAR and not lateral):
                self.mode = "walk"
            else:
                want = np.array([0.0, 0.0, math.copysign(W_SPOT, bearing)])
        if self.mode == "walk":
            if d > NEAR or (lateral and abs(bearing) < TURN_ENTER):
                want = np.array([float(np.clip(0.8 * d, 0.25, V_FAR)), 0.0, float(np.clip(1.5 * bearing, -0.5, 0.5))])
            else:   # near: body-frame corrections, heading towards the final yaw
                # at least V_NEAR_MIN: SONIC does not step for ~0.06 m/s (run g1i: a 5 cm gap never closed)
                want = np.array([float(np.clip(math.copysign(max(V_NEAR_MIN, 1.2 * abs(ex)), ex), -0.2, 0.3))
                                 if abs(ex) > 0.02 else 0.0,
                                 float(np.clip(1.5 * ey, -0.2, 0.2)) if abs(ey) > 0.02 else 0.0,
                                 float(np.clip(1.5 * eyaw, -0.5, 0.5))])
        if self.mode == "align":
            if d > 2 * POS_TOL:
                self.mode = "walk"
            elif abs(eyaw) > YAW_TOL:
                want = np.array([0.0, 0.0, math.copysign(max(W_ALIGN_MIN, min(W_SPOT, 1.5 * abs(eyaw))), eyaw)])
            else:
                self.mode, self.done = "hold", True
        self.done = self.mode == "hold"
        lim = np.array([ACC, ACC, WACC]) * dt
        self.cmd = self.cmd + np.clip(want - self.cmd, -lim, lim)
        self.cmd = np.clip(self.cmd, self.lo, self.hi)
        return self.cmd.copy()


def fall_risk(tilt_deg, gyro_xy):
    """0 (upright, quiet) .. 1 (about to fall): tilt 15 -> 45 deg, or roll / pitch rate 1.5 -> 4.5 rad/s"""
    return float(max(np.clip((tilt_deg - 15.0) / 30.0, 0.0, 1.0), np.clip((gyro_xy - 1.5) / 3.0, 0.0, 1.0)))
