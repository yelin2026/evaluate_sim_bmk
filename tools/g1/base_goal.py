"""Closed-loop base goal for the walking G1 (run_episode.py action field "base_goal"), plain python.

Semantics follow genie_sim's wheels POSE_DELTA: base_goal = [dx, dy, dyaw] (m, m, rad) relative to the pelvis pose
at the moment the action arrives (the anchor), expressed in the anchor frame (x forward, y left, yaw CCW).
The runner then generates base_vel every control step until the pelvis is within POS_TOL / YAW_TOL of the goal,
and keeps holding it (re-engages when it drifts past HOLD_BAND x the tolerance; after a coarse arrival, see
SETTLE_TOL, 5 cm beyond the accepted position error) until a new base_goal or an explicit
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
FLIP_TOL = math.radians(18)              # align: the heading error changed sign within FLIP_TOL -> SONIC overshoots
                                         # (its 0.4 rad/s minimum swung a robot at a counter +-15 deg for good: K01 nav
                                         # test B) -> "stepped" alignment: turn until the error is below an adaptive
                                         # lead, stand still STEP_SETTLE s, look again; the lead grows after an
                                         # overshoot and shrinks after an undershoot (SONIC snaps its facing to the
                                         # measured heading once wz is 0, so short pulses do not work)
STEP_SETTLE, STEP_MAX, LEAD0 = 0.8, 5, math.radians(4)
# final_check (per instance, default off): settle and re-check the heading before "done" (see align). On for
# nav.Navigator's final approach; off for plain base_goal (it changed every alignment of the K03 reference solution
# and broke it: run capfix k03_quick, 11-28)
MAX_FLIPS = 99                           # hold: no re-engage on heading after a stepped alignment (see hold rule)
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
STUCK_S, STUCK_DIST = 4.0, 0.03         # blocked: walking (mode walk, goal still > SETTLE_TOL away) for STUCK_S without the
                                         # distance to the goal shrinking by STUCK_DIST -> the goal stops (cmd 0, goal_blocked)
                                         # instead of pushing on. A2A diag 11-27 K01 L0 pushed into the counter ~15 s and fell;
                                         # bench 'obstacle' slid along the block for 30 s. Not checked while turning on the spot
                                         # (the distance does not change then) nor within SETTLE_TOL, where small corrections are
                                         # slow by nature (checking there broke K03 L0, bench 11-28).
SETTLE_TOL, SETTLE_S = 0.15, 3.0         # within SETTLE_TOL, forward gap <= POS_TOL, for SETTLE_S: accept the position
                                         # ("coarse" arrival) and only align the heading. SONIC sways +-5 cm per step and
                                         # barely side-steps, so a 0.1 m lateral residual after a long walk never closed:
                                         # turn-walk-turn overshot, vy did not move it, a limit cycle until the timeout
                                         # (loco_cap_bench corridor_1.0, 2026-11-27). No turn-walk-turn inside SETTLE_TOL.
                                         # Only for goals set more than NEAR away: short stand-point corrections keep the
                                         # exact old behaviour (applied to them it broke K03 L0, run capfix k03_new3).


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
        self.settle_t, self.coarse, self.hold_pos = 0.0, False, HOLD_BAND * POS_TOL
        self.flips, self.last_sign = 0, 0
        self.stepped, self.lead, self.n_steps, self.checked = None, LEAD0, 0, False
        self.far = False              # goal set more than NEAR away: the SETTLE rule applies (long walks only)
        self.blocked, self.t, self.prog = False, 0.0, []
        self.check_stuck = getattr(self, "check_stuck", True)
        self.final_check = getattr(self, "final_check", False)

    def start(self, pose):
        if self.anchor is None:
            self.anchor = tuple(pose)

    def set(self, pose, delta):
        d = list(np.asarray(delta, dtype=float).reshape(-1, 3)[-1])   # a chunk of rows: the last row counts
        self.anchor = tuple(pose)
        self.goal = compose(self.anchor, d)
        self.active, self.done, self.mode = True, False, "walk"
        self.settle_t, self.coarse = 0.0, False
        self.far = math.hypot(d[0], d[1]) > NEAR
        self.flips, self.last_sign = 0, 0
        self.stepped, self.lead, self.n_steps, self.checked = None, LEAD0, 0, False
        self.blocked, self.t, self.prog = False, 0.0, []

    def cancel(self):
        self.active = False

    def _stuck(self, d):
        """True after STUCK_S of walking towards a goal > SETTLE_TOL away without getting STUCK_DIST closer.
        check_stuck = False: the owner watches progress itself (nav.Navigator's final approach)."""
        if not self.check_stuck or self.mode != "walk" or d <= SETTLE_TOL or float(np.abs(self.cmd[:2]).max()) < 0.08:
            self.prog = []
            return False
        self.prog.append((self.t, d))
        while self.prog and self.prog[0][0] < self.t - STUCK_S - 1e-9:
            self.prog.pop(0)
        t0, d0 = self.prog[0]
        return self.t - t0 >= STUCK_S - 0.05 and d0 - d < STUCK_DIST

    def _stepped(self, pose, eyaw, dt):
        """one control step of the stepped alignment; returns the command, or None when finished"""
        P = self.stepped
        P["t"] += dt
        if P["phase"] == "settle":
            if P["t"] < STEP_SETTLE:
                return np.zeros(3)
            sg = 1 if eyaw > 0 else -1
            if "e0" in P:                           # adapt the lead from the last step's result
                if sg != P["sign"]:                 # overshot by |eyaw|
                    self.lead = min(math.radians(25), self.lead + 0.8 * abs(eyaw))
                else:                               # stopped short
                    self.lead = max(0.0, self.lead - 0.5 * abs(eyaw))
            if abs(eyaw) <= YAW_TOL or self.n_steps >= STEP_MAX:
                self.stepped = None
                return None
            P.update(phase="turn", t=0.0, sign=sg, e0=abs(eyaw))
            self.n_steps += 1
        if P["phase"] == "turn":
            if abs(eyaw) <= self.lead or (1 if eyaw > 0 else -1) != P["sign"] or P["t"] > 4.0:
                P.update(phase="settle", t=0.0)
                return np.zeros(3)
            return np.array([0.0, 0.0, P["sign"] * W_ALIGN_MIN])
        return np.zeros(3)

    def odom(self, pose):
        return rel(self.anchor, pose) if self.anchor is not None else [0.0, 0.0, 0.0]

    def step(self, pose, dt):
        """base_vel for this control step (rate limited, clipped to the interface limits)"""
        ex, ey, eyaw = rel(pose, self.goal)
        self.err = [ex, ey, eyaw]
        d = math.hypot(ex, ey)
        bearing = math.atan2(ey, ex)
        want = np.zeros(3)
        if self.mode == "hold" and (d > self.hold_pos or (abs(eyaw) > HOLD_BAND * YAW_TOL and not self.flips)):
            self.mode, self.done, self.settle_t, self.coarse = "walk", False, 0.0, False
        self.t += dt
        if self._stuck(d):
            self.blocked, self.active, self.done = True, False, False
            self.cmd = np.zeros(3)
            return self.cmd.copy()
        if self.mode in ("walk", "spot"):
            # only a residual SONIC cannot close counts: sideways. Forward / backward gaps close with V_NEAR_MIN steps
            # (K03 stand points: accepting a 0.08-0.12 m forward gap made the grasp miss, run capfix k03_reg)
            self.settle_t = self.settle_t + dt if self.far and d <= SETTLE_TOL and abs(ex) <= POS_TOL else 0.0
            if d <= POS_TOL or self.settle_t >= SETTLE_S:
                self.mode, self.coarse = "align", d > POS_TOL
        # mostly sideways: SONIC side steps barely move (not for small residuals: see SETTLE_TOL)
        lateral = (d > SETTLE_TOL or not self.far) and abs(ey) > LAT_MAX and abs(ey) > 0.7 * abs(ex)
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
            if d > (1.5 * SETTLE_TOL if self.coarse else 2 * POS_TOL):
                self.mode, self.settle_t, self.coarse = "walk", 0.0, False
            elif self.stepped is not None:
                r = self._stepped(pose, eyaw, dt)
                if r is None:
                    self.mode, self.done = "hold", True
                    self.hold_pos = max(HOLD_BAND * POS_TOL, d + 0.05)
                    self.cmd = np.zeros(3)
                    return self.cmd.copy()
                self.cmd = np.clip(r, self.lo, self.hi)       # no rate limit: the turn has to stop when told
                return self.cmd.copy()
            elif abs(eyaw) > YAW_TOL:
                sg = 1 if eyaw > 0 else -1
                if self.last_sign and sg != self.last_sign and abs(eyaw) < FLIP_TOL:
                    self.flips += 1
                    self.stepped = {"phase": "settle", "t": 0.0, "sign": sg}
                    self.cmd = np.zeros(3)
                    return self.cmd.copy()
                self.last_sign = sg
                want = np.array([0.0, 0.0, math.copysign(max(W_ALIGN_MIN, min(W_SPOT, 1.5 * abs(eyaw))), eyaw)])
            elif self.final_check and not self.checked:
                # inside the tolerance: stand still STEP_SETTLE s and look again before calling it done (SONIC keeps
                # turning after wz -> 0: "done" robots ended 8-20 deg off); off again -> stepped alignment
                self.checked = True
                self.stepped = {"phase": "settle", "t": 0.0, "sign": 1 if eyaw > 0 else -1}
                self.cmd = np.zeros(3)
                return self.cmd.copy()
            else:
                self.mode, self.done = "hold", True
                self.hold_pos = max(HOLD_BAND * POS_TOL, d + 0.05)
        self.done = self.mode == "hold"
        lim = np.array([ACC, ACC, WACC]) * dt
        self.cmd = self.cmd + np.clip(want - self.cmd, -lim, lim)
        self.cmd = np.clip(self.cmd, self.lo, self.hi)
        return self.cmd.copy()


def fall_risk(tilt_deg, gyro_xy):
    """0 (upright, quiet) .. 1 (about to fall): tilt 15 -> 45 deg, or roll / pitch rate 1.5 -> 4.5 rad/s"""
    return float(max(np.clip((tilt_deg - 15.0) / 30.0, 0.0, 1.0), np.clip((gyro_xy - 1.5) / 3.0, 0.0, 1.0)))
