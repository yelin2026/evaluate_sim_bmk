"""Scripted (oracle) client for K03 cart_drinks_to_cart, push phase, on the walking G1 (run_episode.py --base floating
--loco-ctrl sonic --truth). Uses ground truth for the cart pose (obs["truth"]), so it is a reference / test client for
the walking + end-effector interface, not an evaluated policy.

  python3 tools/g1/cart_push_policy.py --port 18990 --level L0

Phases: open the grippers -> both palms to a pre-grasp 9 cm behind the handle bar -> forward onto the bar -> close ->
walk forward (vx --vx, pure pursuit on the lane x = start x) until the pelvis reaches the parking point -> hold ->
open -> pull the palms back -> turn in place to the counter heading -> step to the drink-placing stand point -> hold.
Handle bar: cart entity local (y up) x = 0.385 (handle end), y = 0.385 (height), z = +-0.15 (hands); bar 3.5 cm.
Palms: x along the fingers, fingers close along palm y, so palm y is turned vertical (roll -90 right / +90 left)
and the bar sits between the pads at palm (0.095, 0, 0.014).
Prints [CART] lines with the phase, the cart centre and the robot pose.
"""
import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))   # repo root: tools.g1.arm_ik

import msgpack
import numpy as np
from websockets.sync.server import serve

# K03 layouts (docs/kosmo_tasks/cart_drinks_to_cart.md): parking point of the robot, then stand point / heading
LAYOUTS = {"L0": {"park": (-4.15, -0.44), "stand": (-4.05, -0.44), "face": 0.0},
           "L1": {"park": (-4.15, -1.43), "stand": (-4.05, -1.43), "face": 0.0},
           "L2": {"park": (-4.15, 0.78), "stand": (-4.05, 0.78), "face": 0.0},
           "L3": {"park": (-7.52, -2.45), "stand": (-7.62, -2.45), "face": 180.0},
           "L4": {"park": (-7.52, 2.60), "stand": (-7.62, 2.60), "face": 180.0}}
HANDLE = np.array([0.385, 0.385, 0.0])          # cart entity local
HAND_SPREAD = 0.15
GRIP_CENTRE = np.array([0.095, 0.0, 0.014])     # bar position in the palm frame when gripped
PRE_BACK = 0.09
# drinks (K03 second half): right hand, palm yaw searched online with the same IK as the runner (tools/g1/arm_ik.py);
# drop into the basket from DROP_Z (BMK1 cart_test: drops from ~15 cm above the rim land inside)
ROBOT_USD = "/geniesim_assets/robot/unitree_g1/g1-29dof_wholebody_dex1/g1_29dof_with_dex1_rev_1_0.usd"
DRINK_ORDER = ["GrapeJuice", "OrangeJuice", "Cola"]
DRINK_PRE_BACK, DRINK_LIFT = 0.10, 0.12
PLACE_WAIST = math.radians(-30)
SERVO_PHASES = ("d_raise", "d_pre", "d_grasp", "d_close", "d_lift", "d_place", "d_release", "d_up", "d_rec_up")
GRASP_WAISTS = [0.0, math.radians(15), math.radians(-15)]
SERVO_GAIN = 0.0              # --servo-gain: integral palm correction per control step (0.1 with --sonic-arms sonic)
RAISE_X, RAISE_UP = 0.06, 0.06    # via point before the pre-grasp: at most this far forward, this much higher
BACK_OFF = 0.15              # m: step back from the counter before a side move between drinks
RIGHT_SHIFT = 0.12           # stand this far to the left of the drink (right shoulder in front of it)
DRINK_AHEAD = 0.40           # stand point: drink centre this far ahead (0.36 put the hand under the counter overhang: run g2a)
MAX_IK_COST = 0.015          # grasp plan residual above this: skip the drink (k03b: 3-4 cm -> missed / fell)
DROP_Z = 0.97
# drop slots (along the push direction, along its left normal) from the cart centre (kosmo/reach_probe.py SLOT_AB)
SLOT_AB = [(-0.16, 0.03), (-0.08, -0.07), (-0.04, 0.05)]
# Where the drop slot must be for the place IK (pelvis frame, facing the counter): the passing runs had it at
# (0.04-0.11, -0.70..-0.80). How far the cart coasts after the push varies 0.11-0.36 m (mm-dev4 2026-11-30, Dex1 armature
# layer 72d08e2f): slot at (-0.03, -1.07) / (-0.26, -0.93) with the robot 15 deg off -> IK cost 0.34-0.50, drink
# dropped outside the cart. Walking the gripped cart back to its spot does not work (8 s backwards: 5 cm). So after
# the lift the robot walks the drink to a stand point where the slot is at SLOT_PELVIS (phase d_toslot), when off by
# more than SLOT_TOL, at most SLOT_STEP_MAX.
# Place IK reach (out/place_reach.py, offline, waist -30 deg, drop height): palm error 0 for a slot up to 0.55 m to the
# side (x 0-0.2), 0.05-0.10 at 0.65 m, 0.15-0.26 at 0.75-0.85 m. The passing runs released 0.21 m short at -0.80 and
# the drink still landed in the cart by luck. So the place stand puts the slot at 0.55 m.
SLOT_PELVIS, SLOT_TOL, SLOT_STEP_MAX = (0.05, -0.55), 0.05, 0.40
# Standing that close, the hand over the cart dragged it when the arm went home (one-row snap: the hand swept down into
# the cart, run 2026-11-30 t=137 s, the cart moved 0.2 m and the next stand point could not be reached). So after the
# release: hand PLACE_UP above the drop point, waist back, step AWAY_Y away from the cart (d_away), then the arm home
# interpolated over HOME_S.
# AWAY_Y below base_goal.py LAT_MAX (0.10): a larger sideways goal is walked turn / walk / turn and the robot was
# still 53 deg off when the next step went 'back' along that heading into the cart (fell, run 2026-11-30 t=141 s)
PLACE_UP, AWAY_Y, HOME_S, AWAY_S = 0.20, 0.09, 1.2, 10.0
HOME_RIGHT = [0.2, -0.2, 0.0, 0.6, 0.0, 0.0, 0.0]  # right shoulder pitch / roll / yaw, elbow, wrist r/p/y (SONIC default)
# Closed loop (2026-11-30): cart footprint half extents (entity local x = lane, z = across; aabb 0.84 x 0.49 m), the
# pelvis keeps CART_CLEAR from it (a hand hanging at the side caught the rim at 0.17 m and dragged the cart), stand
# points slide along the counter at most CART_SHIFT_MAX for that; the grasp is aborted when the base drifts more than
# DRIFT_MAX after planning (0.12-0.17 m drifts missed the drink) or the grip centre is GRASP_TOL off the drink;
# a drink not lifted is retried, GRASP_TRIES attempts in all.
CART_HALF, CART_CLEAR, CART_SHIFT_MAX = (0.42, 0.245), 0.30, 0.25
# DRIFT_MAX is only a safety stop: the grasp servo targets are world-fixed, 4 cm drifts are absorbed (the check that
# matters is the grip centre vs the drink before closing, GRASP_TOL); SONIC cannot place the pelvis better than
# ~5 cm / 6 deg with short corrections (retries below that did not converge), so stands accept STAND_TOL and the
# arm plans from where the robot actually stands.
DRIFT_MAX, GRASP_TOL, GRASP_TRIES = 0.08, 0.035, 2
STAND_TOL = (0.05, math.radians(6))
LIFT_MIN = 0.03
GRASP_TURNS, COUNTER_MIN = (0, 10, 20, 30), 0.32   # deg about the drink; min drink-ahead distance along the facing
SEEDS = [dict(shoulder_pitch_joint=0.2, shoulder_roll_joint=-0.2, elbow_joint=0.6),
         dict(shoulder_pitch_joint=-0.6, shoulder_roll_joint=-0.3, shoulder_yaw_joint=0.3, elbow_joint=0.0)]
STOP_EARLY = 0.12                               # stop commanding this far before the parking point (coasting)
PUSH_MIN_V = 0.25
CLEAR_UP = 0.14                                 # via point above the bar (pre-grasp height + this)


def qmat(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def roll_quat(deg):
    h = math.radians(deg) / 2
    return [math.cos(h), math.sin(h), 0.0, 0.0]


STAND_TRIES = 3


def one_axis(e):
    """stand-point correction along one axis only (the largest): a small mixed forward + sideways + turn goal
    (0.11, 0.07 m, -4 deg) left SONIC stepping in place for 45 s (mm-dev4 2026-11-30, OrangeJuice), pure forward /
    sideways / turn corrections close (base_goal.py V_NEAR_MIN)"""
    lin = [abs(e[0]), abs(e[1]), abs(e[2]) * 0.3]          # 4 deg ~ 2 cm
    k = int(np.argmax(lin))
    d = [0.0, 0.0, 0.0]
    d[k] = float(e[k])
    return d


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Cart:
    def __init__(self, level, vx, z_off, stop_after="", drinks=True, start="open", grasp_only=False):
        self.stop_after, self.grasp_only = stop_after, grasp_only
        self.drinks, self.kin, self.plan_k, self.k, self.skip = drinks, None, None, 0, False
        self.servo = None
        self.base_stop = False
        self.base_tries = 0
        self.toslot_skip = False
        self.tries, self.target = 0, None
        self.L = LAYOUTS[level]
        self.vx, self.z_off = vx, z_off
        self.phase, self.t_phase, self.lane_x, self.cmd = start, None, None, np.zeros(3)
        self.lane_dir = None
        self.offset = {"left": np.zeros(3), "right": np.zeros(3)}   # palm sag correction (measured at pre-grasp)
        self.sent = {}
        self.grip = {}

    def handle_in_pelvis(self, obs):
        objs = obs["truth"]["objects"]
        key = next(k for k in objs if "cart" in k.lower())
        c = objs[key]
        Rc = qmat(*c[3:7])
        bp = obs["base_pose"]
        Rb = qmat(*bp[3:7])
        out = {}
        for side, s in (("right", -1.0), ("left", 1.0)):
            # local z of the cart entity is the robot's lateral axis; pick the end on the robot's side
            cand = [np.asarray(c[:3]) + Rc @ (HANDLE + np.array([0, 0, sz])) for sz in (HAND_SPREAD, -HAND_SPREAD)]
            pel = [Rb.T @ (p - np.asarray(bp[:3])) for p in cand]
            out[side] = min(pel, key=lambda p: abs(p[1] - s * HAND_SPREAD))
        return out, np.asarray(c[:3])

    def palm(self, bar_pel, side, back):
        roll = -90.0 if side == "right" else 90.0
        q = roll_quat(roll)
        R = qmat(*q)
        p = bar_pel - R @ GRIP_CENTRE - np.array([back, 0.0, 0.0]) + np.array([0, 0, self.z_off]) + self.offset[side]
        self.sent[side] = p - self.offset[side]          # the pose we want (before the sag correction)
        return [*map(float, p), *q]

    # ------------------------------------------------------------ drinks (K03 second half)
    def pelvis(self, obs, pw):
        bp = obs["base_pose"]
        return qmat(*bp[3:7]).T @ (np.asarray(pw, dtype=float) - np.asarray(bp[:3]))

    @staticmethod
    def base_T(obs):
        bp = obs["base_pose"]
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = qmat(*bp[3:7]), bp[:3]
        return T

    def servo_to(self, obs, pose7_pel, dur, Tb_plan=None):
        """move the right palm to a pose given in the CURRENT pelvis frame, but servo it as a WORLD-fixed target:
        every control step the interpolated world pose is re-expressed in the moving pelvis frame (the robot
        steps back ~0.1 m when the arm reaches forward; pelvis-frame targets then miss: run k03c, sub-test G1)"""
        from tools.g1.arm_ik import pose7_to_T
        Tb = self.base_T(obs)
        self.servo = {"T0": Tb @ pose7_to_T(np.asarray(obs["ee_pose"]["right"], dtype=float)),
                      "T1": (Tb if Tb_plan is None else Tb_plan) @ pose7_to_T(np.asarray(pose7_pel, dtype=float)), "dur": max(dur, 0.04), "t0": float(obs["t"])}
        return self.servo_cmd(obs)

    def servo_cmd(self, obs):
        """interpolated world target; with --servo-gain > 0 the measured palm error (world, FK of the measured joints)
        is integrated into the command, so a controller that tracks the arm only approximately (SONIC arms) still
        puts the palm on the target"""
        from tools.g1.arm_ik import T_to_pose7, interp_T, pose7_to_T
        sv = self.servo
        a = min(1.0, (float(obs["t"]) - sv["t0"]) / sv["dur"])
        Tw = interp_T(sv["T0"], sv["T1"], a)
        Tb = self.base_T(obs)
        if SERVO_GAIN > 0 and a > 0.3:
            meas = Tb @ pose7_to_T(np.asarray(obs["ee_pose"]["right"], dtype=float))
            prev = sv.get("cmd", Tw)
            sv["corr"] = np.clip(sv.get("corr", np.zeros(3)) + SERVO_GAIN * (prev[:3, 3] - meas[:3, 3]), -0.08, 0.08)
        Tc = Tw.copy()
        Tc[:3, 3] += sv.get("corr", np.zeros(3))
        sv["cmd"] = Tw
        return {"ee": {"right": [T_to_pose7(np.linalg.inv(Tb) @ Tc)]}}

    def ik_best(self, T_list, waist, yaws):
        """pick the palm yaw whose targets (built by T_list(yaw)) all solve best (right arm, waist fixed)"""
        from tools.g1.arm_ik import ArmKin
        if self.kin is None:
            from pxr import Usd
            st = Usd.Stage.Open(ROBOT_USD)
            self.kin = ArmKin(st, str(st.GetDefaultPrim().GetPath()))
        best = None
        for yw in yaws:
            Ts, cost = T_list(yw), 0.0
            for T in Ts:
                res = None
                for sd in SEEDS:
                    q = {j: 0.0 for j in self.kin.jp}
                    q["waist_yaw_joint"] = waist
                    q.update({f"right_{k}": v for k, v in sd.items()})
                    for _ in range(4):
                        q, pe, re = self.kin.ik("right", T, q, iters=60, max_step=0.6)
                    if res is None or pe + re / 300 < res:
                        res = pe + re / 300
                cost = max(cost, res)
            if best is None or cost < best[0]:
                best = (cost, yw, Ts)
        return best

    def grasp_targets(self, c):
        """best over waist yaw GRASP_WAISTS (prefer 0) and palm yaw; returns (cost, (waist, yaw), Ts)"""
        best = None
        for w in GRASP_WAISTS:
            b = self.grasp_targets_w(c, w)
            if best is None or b[0] < best[0] - 0.008:      # a waist turn must buy > 8 mm
                best = (b[0], (w, b[1]), b[2])
            if best[0] < 0.005:
                break
        return best

    def grasp_targets_w(self, c, waist):
        from scipy.spatial.transform import Rotation as Rot

        def T_list(yw):
            R = Rot.from_euler("z", yw, degrees=True).as_matrix()
            Tg = np.eye(4)
            Tg[:3, :3], Tg[:3, 3] = R, c - R @ GRIP_CENTRE
            Tp = Tg.copy()
            Tp[:3, 3] += -R @ np.array([DRINK_PRE_BACK, 0, 0]) + np.array([0, 0, 0.04])
            Tl = Tg.copy()
            Tl[:3, 3] += [0, 0, DRINK_LIFT]
            return [Tg, Tp, Tl]
        return self.ik_best(T_list, waist, range(-60, 41, 10))

    def place_targets(self, c):
        from scipy.spatial.transform import Rotation as Rot

        def T_list(yw):
            R = Rot.from_euler("z", yw, degrees=True).as_matrix()
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = R, c - R @ GRIP_CENTRE
            return [T]
        return self.ik_best(T_list, PLACE_WAIST, range(-180, 1, 15))

    def slot_world(self, objs):
        cart = objs[next(k for k in objs if "cart" in k.lower())]
        u = np.array([0.0, self.lane_dir, 0.0])
        v = np.array([-u[1], u[0], 0.0])
        a_, b_ = SLOT_AB[self.k]
        slot = np.asarray(cart[:3]) + a_ * u + b_ * v
        slot[2] = DROP_Z
        return slot

    # ------------------------------------------------------------ closed-loop drink cycle (2026-11-30 rewrite)
    # Every target is computed from the measured scene each time it is used (cart pose, drink pose, robot pose), every
    # step is checked before the next one starts, and a failed grasp is recovered instead of carried on:
    #   d_back (world back-off) -> d_side (aisle point) -> d_base (grasp stand, cart clearance) -> d_gwaist .. d_lift
    #   (base drift checked) -> d_check (drink lifted?) -> d_toslot (place stand from the measured cart) -> d_waist ..
    #   d_home -> d_verify (drink in the cart?) -> next drink.  Failed grasp / drift: d_rec_open -> d_rec_up ->
    #   d_rec_home -> d_back (same drink, at most GRASP_TRIES attempts).
    def yaw_of(self, obs):
        bp = obs["base_pose"]
        return math.atan2(2 * (bp[3] * bp[6] + bp[4] * bp[5]), 1 - 2 * (bp[5] ** 2 + bp[6] ** 2))

    def frames(self):
        f = math.radians(self.L["face"])
        return f, np.array([math.cos(f), math.sin(f)]), np.array([-math.sin(f), math.cos(f)])

    def cart_pose(self, obs):
        objs = obs["truth"]["objects"]
        c = objs[next(k for k in objs if "cart" in k.lower())]
        return np.asarray(c[:3]), qmat(*c[3:7])

    def cart_dist(self, obs, p2):
        """distance (m) from a floor point to the cart footprint (cart entity local x = lane, z = across, y = up)"""
        c, Rc = self.cart_pose(obs)
        loc = Rc.T @ (np.array([p2[0], p2[1], c[2]]) - c)
        dx = max(abs(loc[0]) - CART_HALF[0], 0.0)
        dz = max(abs(loc[2]) - CART_HALF[1], 0.0)
        return math.hypot(dx, dz) if (dx > 0 or dz > 0) else -min(CART_HALF[0] - abs(loc[0]), CART_HALF[1] - abs(loc[2]))

    def clear_of_cart(self, obs, p2, why):
        """shift a stand point along the counter (away from the cart) until the pelvis is CART_CLEAR from the cart"""
        f, fv, nv = self.frames()
        c, _ = self.cart_pose(obs)
        away = nv if float(np.dot(np.asarray(p2) - c[:2], nv)) >= 0 else -nv
        p = np.asarray(p2, dtype=float).copy()
        d0 = self.cart_dist(obs, p)
        shift = 0.0
        while self.cart_dist(obs, p) < CART_CLEAR and shift < CART_SHIFT_MAX:
            p, shift = p + 0.01 * away, shift + 0.01
        if shift > 0:
            print(f"[DRINK] {why}: {d0:.3f} m from the cart, moved {shift:.2f} m along the counter "
                  f"({self.cart_dist(obs, p):.3f} m)", flush=True)
        return p

    def grasp_stand(self, obs, back=0.0):
        """stand for the drink: straight ahead of the right shoulder, facing the counter. Next to the cart, turn about
        the drink towards the cart side (GRASP_TURNS) so the body keeps CART_CLEAR while the drink stays in front of
        the shoulder: sliding the stand along the counter instead put the Cola 0.27-0.30 m to the right, the arm at
        its limit missed it twice (2026-11-30). Aisle point (back > 0): BACK_OFF behind it, facing the counter."""
        f, fv, nv = self.frames()
        d = np.asarray(obs["truth"]["objects"][DRINK_ORDER[self.k]][:2])
        c, _ = self.cart_pose(obs)
        p0 = d - DRINK_AHEAD * fv + RIGHT_SHIFT * nv
        sign = -1.0 if float(np.dot(p0 - c[:2], nv)) >= 0 else 1.0      # turn towards the cart side
        best = None
        for deg in GRASP_TURNS:
            th = f + sign * math.radians(deg)
            fth, nth = np.array([math.cos(th), math.sin(th)]), np.array([-math.sin(th), math.cos(th)])
            p = d - DRINK_AHEAD * fth + RIGHT_SHIFT * nth
            if float(np.dot(d - p, fv)) < COUNTER_MIN:                    # body too close to the counter
                continue
            if self.cart_dist(obs, p) >= CART_CLEAR:
                best = (p, th, deg)
                break
        if best is None:
            best = (self.clear_of_cart(obs, p0, f"{DRINK_ORDER[self.k]} grasp stand"), f, 0)
        elif best[2]:
            print(f"[DRINK] {DRINK_ORDER[self.k]} grasp stand turned {sign * best[2]:+.0f} deg towards the cart side "
                  f"({self.cart_dist(obs, best[0]):.3f} m from the cart)", flush=True)
        p, th = best[0], best[1]
        if back > 0:
            p = p - back * fv
            th = f
        return (float(p[0]), float(p[1]), float(th))

    def place_stand(self, obs):
        f, fv, nv = self.frames()
        s = self.slot_world(obs["truth"]["objects"])
        p = s[:2] - SLOT_PELVIS[0] * fv - SLOT_PELVIS[1] * nv
        p = self.clear_of_cart(obs, p, f"{DRINK_ORDER[self.k]} place stand")
        return (float(p[0]), float(p[1]), f)

    def goal_to(self, obs, target, why):
        """base_goal (pelvis frame) to a world pose; remembers the target for go_check"""
        bp, yaw = obs["base_pose"], self.yaw_of(obs)
        dx, dy = target[0] - bp[0], target[1] - bp[1]
        delta = [math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy, wrap(target[2] - yaw)]
        self.target, self.base_tries = target, 0
        print(f"[DRINK] {why}: base_goal {np.round(delta, 3).tolist()} -> ({target[0]:.3f}, {target[1]:.3f}, "
              f"{math.degrees(target[2]):.0f} deg)", flush=True)
        return {"base_goal": [float(v) for v in delta]}

    def target_err(self, obs):
        bp, yaw = obs["base_pose"], self.yaw_of(obs)
        dx, dy = self.target[0] - bp[0], self.target[1] - bp[1]
        return [math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy, wrap(self.target[2] - yaw)]

    def go_check(self, obs, el, tol, timeout):
        """None while walking; else (ok, cmd): ok = within tol (m, rad) of the target; cmd = a one-axis retry"""
        if not (((obs.get("goal_done") or obs.get("goal_blocked")) and el > 0.5) or el > timeout):
            return None
        e = self.target_err(obs)
        if math.hypot(e[0], e[1]) <= tol[0] and abs(e[2]) <= tol[1]:
            return True, None
        if self.base_tries >= STAND_TRIES:
            print(f"[DRINK] {self.phase}: still off by {np.round(e, 3).tolist()} after {self.base_tries} retries, "
                  f"going on", flush=True)
            return False, None
        self.base_tries += 1
        self.t_phase = float(obs["t"])
        print(f"[DRINK] {self.phase}: off by {np.round(e, 3).tolist()}, retry {self.base_tries}", flush=True)
        return None, {"base_goal": one_axis(e)}

    def drift(self, obs):
        return float(np.linalg.norm(self.base_T(obs)[:2, 3] - self.plan_k["Tb"][:2, 3]))

    def home_rows(self, obs, waist_to=None):
        names = [f"right_{j}" for j in ("shoulder_pitch_joint", "shoulder_roll_joint", "shoulder_yaw_joint",
                                        "elbow_joint", "wrist_roll_joint", "wrist_pitch_joint", "wrist_yaw_joint")]
        jn = list(obs["joint_names"])
        if waist_to is not None:
            names = names + ["waist_yaw_joint"]
        home = np.array(HOME_RIGHT + ([waist_to] if waist_to is not None else []))
        q0 = np.array([float(obs["q"][jn.index(n)]) for n in names])
        n = max(1, int(HOME_S * 25))
        return {"joint_names": names, "q": [(q0 + (home - q0) * (i + 1) / n).tolist() for i in range(n)]}

    def drink_step(self, obs, el, nxt):
        from tools.g1.arm_ik import T_to_pose7, pose7_to_T
        objs = obs["truth"]["objects"]
        name = DRINK_ORDER[self.k]
        ph = self.phase

        def go(p, out):
            nxt(p)
            return out

        if ph == "d_back":                               # world back-off from the counter, facing it
            r = self.go_check(obs, el, (0.06, math.radians(8)), 8.0)
            if r is None or r[0] is None:
                return {} if r is None else r[1]
            return go("d_side", self.goal_to(obs, self.grasp_stand(obs, back=BACK_OFF), f"{name}: aisle point"))
        if ph == "d_side":
            r = self.go_check(obs, el, (0.06, math.radians(8)), 15.0)
            if r is None or r[0] is None:
                return {} if r is None else r[1]
            return go("d_base", self.goal_to(obs, self.grasp_stand(obs), f"{name}: grasp stand"))
        if ph == "d_base":
            r = self.go_check(obs, el, STAND_TOL, 15.0)
            if r is None or r[0] is None:
                return {} if r is None else r[1]
            self.base_stop = True                        # explicit zero base_vel from here: no goal walks on
            c = self.pelvis(obs, objs[name][:3])
            cost, (w, yw), Ts = self.grasp_targets(c)
            self.plan_k = {"grasp": T_to_pose7(Ts[0]), "pre": T_to_pose7(Ts[1]), "lift": T_to_pose7(Ts[2]),
                           "waist": w, "cost": cost, "Tb": self.base_T(obs), "z0": float(objs[name][2])}
            print(f"[DRINK] {name}: attempt {self.tries + 1}, centre (pelvis) {np.round(c, 3).tolist()} waist "
                  f"{math.degrees(w):.0f} palm yaw {yw} IK cost {cost:.3f}", flush=True)
            if cost > MAX_IK_COST:
                print(f"[DRINK] {name}: IK cost {cost:.3f} > {MAX_IK_COST}: out of reach, re-planning the stand", flush=True)
                return go("d_rec_home", self.home_rows(obs, 0.0))
            n = 30
            return go("d_gwaist", {"joint_names": ["waist_yaw_joint"], "q": [[w * (i + 1) / n] for i in range(n)]})
        if ph in ("d_gwaist", "d_raise", "d_pre", "d_grasp") and self.drift(obs) > DRIFT_MAX:
            print(f"[DRINK] {name}: base drifted {self.drift(obs):.3f} m during {ph}, aborting the grasp", flush=True)
            self.servo = None
            return go("d_rec_open", {"gripper": [[0.0, 0.0]]})
        if ph == "d_gwaist" and el > 1.4:
            from tools.g1.arm_ik import T_to_pose7 as t2p
            Tv = pose7_to_T(np.asarray(self.plan_k["pre"], dtype=float))
            Tv[0, 3] = min(Tv[0, 3], RAISE_X)
            Tv[2, 3] += RAISE_UP
            return go("d_raise", {**self.servo_to(obs, t2p(Tv), 1.2, self.plan_k["Tb"]), "gripper": [[0.0, 0.0]]})
        if ph == "d_raise" and el > 1.5:
            return go("d_pre", {**self.servo_to(obs, self.plan_k["pre"], 1.5, self.plan_k["Tb"]), "gripper": [[0.0, 0.0]]})
        if ph == "d_pre" and el > 2.0:
            return go("d_grasp", self.servo_to(obs, self.plan_k["grasp"], 1.0, self.plan_k["Tb"]))
        if ph == "d_grasp" and el > 1.5:
            Tw_meas = self.base_T(obs) @ pose7_to_T(np.asarray(obs["ee_pose"]["right"], dtype=float))
            gc = Tw_meas[:3, :3] @ GRIP_CENTRE + Tw_meas[:3, 3]
            err = gc - np.asarray(objs[name][:3])
            print(f"[G1] {name}: grip centre vs drink {np.round(err, 3).tolist()} base drift {self.drift(obs):.3f}", flush=True)
            if math.hypot(err[0], err[1]) > GRASP_TOL:
                print(f"[DRINK] {name}: grip centre {math.hypot(err[0], err[1]):.3f} m off the drink, not closing", flush=True)
                self.servo = None
                return go("d_rec_up", self.servo_up(obs, 0.06))
            return go("d_close", {"gripper": [[0.0, 1.0]]})
        if ph == "d_close" and el > 1.2:
            return go("d_lift", self.servo_to(obs, self.plan_k["lift"], 1.2, self.plan_k["Tb"]))
        if ph == "d_lift" and el > 1.6:
            dz = float(objs[name][2]) - self.plan_k["z0"]
            g = (obs.get("gripper") or {}).get("right", 0.0)
            ok = dz > LIFT_MIN and 0.05 < g < 0.95       # judge lifted_k: holding + 3 cm (a held Cola rose 5.6 cm)
            print(f"[DRINK] {name}: lifted {dz:.3f} m, gripper {g:.2f} -> {'held' if ok else 'NOT held'}", flush=True)
            if not ok:
                self.servo = None
                return go("d_rec_open", {"gripper": [[0.0, 0.0]]})
            self.servo = None
            if self.grasp_only:                          # sub-test G1: grasp + lift only
                return go("d_end", {})
            return go("d_toslot", self.goal_to(obs, self.place_stand(obs), f"{name}: place stand"))
        if ph == "d_toslot":
            r = self.go_check(obs, el, STAND_TOL, 12.0)
            if r is None or r[0] is None:
                return {} if r is None else r[1]
            a, b = self.plan_k["waist"], PLACE_WAIST
            n = 40
            return go("d_waist", {"joint_names": ["waist_yaw_joint"], "q": [[a + (b - a) * (i + 1) / n] for i in range(n)]})
        if ph == "d_waist" and el > 1.9:
            slot = self.slot_world(objs)
            c = self.pelvis(obs, slot)
            cost, yw, Ts = self.place_targets(c)
            self.plan_k["place"] = T_to_pose7(Ts[0])
            up = Ts[0].copy()
            up[2, 3] += PLACE_UP
            self.plan_k["up"] = T_to_pose7(up)
            print(f"[DRINK] {name}: slot (pelvis) {np.round(c, 3).tolist()} palm yaw {yw} IK cost {cost:.3f}", flush=True)
            return go("d_place", self.servo_to(obs, self.plan_k["place"], 1.6))
        if ph == "d_place" and el > 2.2:
            return go("d_release", {"gripper": [[0.0, 0.0]]})
        if ph == "d_release" and el > 1.2:
            return go("d_up", self.servo_to(obs, self.plan_k["up"], 0.8))
        if ph == "d_up" and el > 1.2:
            self.servo = None
            n = 40
            return go("d_waist_back", {"joint_names": ["waist_yaw_joint"],
                                       "q": [[PLACE_WAIST * (1 - (i + 1) / n)] for i in range(n)]})
        if ph == "d_waist_back" and el > 1.9:
            return go("d_away", self.goal_to(obs, self.away_target(obs), f"{name}: step away from the cart"))
        if ph == "d_away":
            r = self.go_check(obs, el, (0.06, math.radians(10)), AWAY_S)
            if r is None or r[0] is None:
                return {} if r is None else r[1]
            return go("d_home", self.home_rows(obs))
        if ph == "d_home" and el > 1.6:
            return go("d_verify", {})
        if ph == "d_verify" and el > 0.5:
            c, Rc = self.cart_pose(obs)
            loc = Rc.T @ (np.asarray(objs[name][:3]) - c)
            inside = abs(loc[0]) < CART_HALF[0] and abs(loc[2]) < CART_HALF[1] and objs[name][2] > 0.3
            print(f"[DRINK] {name}: {'IN the cart' if inside else 'NOT in the cart'} (cart local "
                  f"{np.round(loc, 3).tolist()})", flush=True)
            return self.next_drink(obs, nxt)
        # recovery after a failed / aborted grasp: open, hand up, arm home + waist straight, try the drink again
        if ph == "d_rec_open" and el > 0.8:
            return go("d_rec_up", self.servo_up(obs, 0.08))
        if ph == "d_rec_up" and el > 1.0:
            self.servo = None
            return go("d_rec_home", self.home_rows(obs, 0.0))
        if ph == "d_rec_home" and el > 1.6:
            self.tries += 1
            self.base_stop = False
            if self.tries >= GRASP_TRIES:
                print(f"[DRINK] {name}: given up after {self.tries} attempts", flush=True)
                return self.next_drink(obs, nxt)
            return go("d_back", self.goal_to(obs, self.back_target(obs), f"{name}: back off, attempt {self.tries + 1}"))
        return {}

    def servo_up(self, obs, dz):
        from tools.g1.arm_ik import T_to_pose7, pose7_to_T
        T = pose7_to_T(np.asarray(obs["ee_pose"]["right"], dtype=float))
        T[2, 3] += dz
        T[0, 3] -= 0.04
        return self.servo_to(obs, T_to_pose7(T), 0.8)

    def back_target(self, obs):
        f, fv, nv = self.frames()
        bp = obs["base_pose"]
        p = np.asarray(bp[:2]) - BACK_OFF * fv
        return (float(p[0]), float(p[1]), f)

    def away_target(self, obs):
        f, fv, nv = self.frames()
        bp = obs["base_pose"]
        c, _ = self.cart_pose(obs)
        away = nv if float(np.dot(np.asarray(bp[:2]) - c[:2], nv)) >= 0 else -nv
        p = np.asarray(bp[:2]) + AWAY_Y * away
        return (float(p[0]), float(p[1]), f)

    def next_drink(self, obs, nxt):
        self.k += 1
        self.tries, self.base_stop = 0, False
        if self.k < len(DRINK_ORDER):
            nxt("d_back")
            return self.goal_to(obs, self.back_target(obs), f"back off before {DRINK_ORDER[self.k]}")
        nxt("d_end")
        return {}

    def act(self, obs):
        t = float(obs["t"])
        bp = obs["base_pose"]
        x, y = bp[0], bp[1]
        yaw = math.atan2(2 * (bp[3] * bp[6] + bp[4] * bp[5]), 1 - 2 * (bp[5] ** 2 + bp[6] ** 2))
        if self.t_phase is None:
            self.t_phase, self.lane_x = t, x
        el = t - self.t_phase
        bars, cart_c = self.handle_in_pelvis(obs)
        out = {"done": False}
        want = np.zeros(3)

        def bar_in_palm():
            """D2: in the pelvis frame, bar centre minus the grip centre predicted from the measured palm
            (FK ee_pose, which equals the simulator's hand_base_link: sub-test D1); ideal = 0"""
            res = {}
            for sd in ("left", "right"):
                e = obs["ee_pose"][sd]
                gc = np.asarray(e[:3]) + qmat(*e[3:7]) @ GRIP_CENTRE
                res[sd] = np.round(bars[sd] - gc, 3).tolist()
            return res

        def nxt(p):
            print(f"[CART] bar - grip centre (pelvis frame, want 0): {bar_in_palm()}", flush=True)
            print(f"[CART] t={t:6.2f} {self.phase} -> {p}: robot=({x:.3f},{y:.3f},{math.degrees(yaw):.1f}) "
                  f"cart=({cart_c[0]:.3f},{cart_c[1]:.3f}) gripper={obs.get('gripper')} ee_ik={obs.get('ee_ik')}",
                  flush=True)
            self.phase, self.t_phase = p, t

        if self.phase == "open":
            out["gripper"] = [[0.0, 0.0]]
            if el > 1.0:
                # the task's start arm pose has the hands ABOVE and BEYOND the bar: a straight move to the pre-grasp
                # hooks the bar from the far side and drags the cart (sub-test D2). Go up and back over it first.
                nxt("clear")
                out["ee"] = {s: [self.palm(bars[s] + np.array([0, 0, CLEAR_UP]), s, PRE_BACK)] for s in ("left", "right")}
                out["ee_duration_s"] = 1.6
        elif self.phase == "clear":
            if el > 2.0:
                nxt("pre")
                out["ee"] = {s: [self.palm(bars[s], s, PRE_BACK)] for s in ("left", "right")}
                out["ee_duration_s"] = 1.0
        elif self.phase == "pre":
            if el > 1.6:
                # closed loop on the measured palm (ee_pose = FK of the measured joints): add the sag
                for sd in ("left", "right"):
                    self.offset[sd] = self.offset[sd] + (self.sent[sd] - np.asarray(obs["ee_pose"][sd][:3]))
                print("[CART] palm sag correction", {sd: np.round(v, 3).tolist() for sd, v in self.offset.items()},
                      flush=True)
                nxt("pre2")
                out["ee"] = {s: [self.palm(bars[s], s, PRE_BACK)] for s in ("left", "right")}
                out["ee_duration_s"] = 0.6
        elif self.phase == "pre2":
            if el > 1.2:
                for sd in ("left", "right"):
                    self.offset[sd] = self.offset[sd] + 0.5 * (self.sent[sd] - np.asarray(obs["ee_pose"][sd][:3]))
                nxt("reach")
                out["ee"] = {s: [self.palm(bars[s], s, 0.0)] for s in ("left", "right")}
                out["ee_duration_s"] = 1.2
        elif self.phase == "reach":
            if el > 1.6:
                # closed loop on the bar: shift each palm by (bar - predicted grip centre), along the bar too
                for sd in ("left", "right"):
                    e = obs["ee_pose"][sd]
                    gc = np.asarray(e[:3]) + qmat(*e[3:7]) @ GRIP_CENTRE
                    err = bars[sd] - gc
                    err[1] = 0.0                       # along the bar: no need
                    self.offset[sd] = self.offset[sd] + err
                nxt("reach2")
                out["ee"] = {s: [self.palm(bars[s], s, 0.0)] for s in ("left", "right")}
                out["ee_duration_s"] = 0.6
        elif self.phase == "reach2":
            if el > 1.0:
                nxt("close")
                out["gripper"] = [[1.0, 1.0]]
        elif self.phase == "close":
            if el > 1.2:
                if self.stop_after == "close":
                    nxt("done")
                    out["done"] = True
                else:
                    nxt("push")
        elif self.phase == "push":
            park = self.L["park"]
            if self.lane_dir is None:      # +1 / -1: the lane runs along world y (all K03 layouts)
                self.lane_dir = math.copysign(1.0, park[1] - y)
            # pure pursuit: aim at a point 1 m ahead on the lane x = lane_x (straight towards the parking point)
            e = wrap(math.atan2(self.lane_dir * 1.0, self.lane_x - x) - yaw)
            remain = (park[1] - y) * self.lane_dir
            # slow down into the parking point: the cart + robot coast ~0.3 m from 0.4 m/s (run d4a), and the
            # cart must stay under 0.3 m/s along the counter (K03 tag cart_hit_counter)
            v = self.vx      # no slow-down: at <= 0.25 m/s the gripped cart stalls (runs cart5, k03a); coast instead
            want = np.array([v, 0.0, np.clip(1.2 * e, -0.3, 0.3)])
            if remain <= STOP_EARLY:
                nxt("hold")
        elif self.phase == "hold":
            if el > 2.0:
                nxt("release")
                out["gripper"] = [[0.0, 0.0]]
        elif self.phase == "release":
            if el > 1.0:
                # straight back off the bar along the fingers, then to a fixed pose in front of the hips: the old
                # "back + up over the bar" pose was unreachable this close to the cart and the tuck from it hit the
                # cart (run k03a, robot spun 45 deg in 0.1 s)
                nxt("retract")
                out["ee"] = {s: [self.palm(bars[s], s, 0.08)] for s in ("left", "right")}
                out["ee_duration_s"] = 0.8
        elif self.phase == "retract":
            if el > 1.1:
                nxt("lift")
                out["ee"] = {s: [[0.12, 0.20 if s == "left" else -0.20, -0.05, *roll_quat(90.0 if s == "left" else -90.0)]]
                             for s in ("left", "right")}
                out["ee_duration_s"] = 1.2
        elif self.phase == "lift":
            if el > 1.6:
                nxt("tuck")
                # arms back to SONIC's default pose (shoulder pitch / roll 0.2, elbow 0.6)
                names = [f"{s}_{j}" for s in ("left", "right") for j in
                         ("shoulder_pitch_joint", "shoulder_roll_joint", "shoulder_yaw_joint", "elbow_joint",
                          "wrist_roll_joint", "wrist_pitch_joint", "wrist_yaw_joint")]
                vals = [0.2, 0.2, 0, 0.6, 0, 0, 0, 0.2, -0.2, 0, 0.6, 0, 0, 0]
                out["joint_names"], out["q"] = names, [vals]
        elif self.phase == "tuck":
            if el > 1.5:
                nxt("turn")
        elif self.phase == "turn":
            e = wrap(math.radians(self.L["face"]) - yaw)
            want = np.array([0.0, 0.0, 0.5 if e > 0 else -0.5])
            if abs(e) < math.radians(6):
                nxt("step")
        elif self.phase == "step":
            st = self.L["stand"]
            dx, dy = st[0] - x, st[1] - y
            d = math.hypot(dx, dy)
            ex, ey = math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy   # body frame
            e = wrap(math.radians(self.L["face"]) - yaw)
            want = np.array([float(np.clip(1.5 * ex, -0.2, 0.3)) if abs(ex) > 0.03 else 0.0,
                             float(np.clip(1.5 * ey, -0.2, 0.2)) if abs(ey) > 0.03 else 0.0, np.clip(1.2 * e, -0.3, 0.3)])
            if d < 0.05 or el > 8.0:
                nxt("final")
        elif self.phase == "final":
            if not getattr(self, "tucked", False) and self.grasp_only:   # G1 starts in the task's arms-forward pose
                self.tucked = True
                out["joint_names"] = [f"{sd}_{j}" for sd in ("left", "right") for j in
                                      ("shoulder_pitch_joint", "shoulder_roll_joint", "shoulder_yaw_joint", "elbow_joint",
                                       "wrist_roll_joint", "wrist_pitch_joint", "wrist_yaw_joint")]
                out["q"] = [[0.2, 0.2, 0, 0.6, 0, 0, 0, 0.2, -0.2, 0, 0.6, 0, 0, 0]]
            e = wrap(math.radians(self.L["face"]) - yaw)
            if abs(e) > math.radians(6):
                want = np.array([0.0, 0.0, 0.5 if e > 0 else -0.5])
            if el > 2.0:
                if self.drinks:
                    self.k = 0
                    nxt("d_back")       # also before the first drink (run k03f: side move at the counter -> fell)
                    out.update(self.goal_to(obs, self.back_target(obs), f"back off before {DRINK_ORDER[0]}"))
                else:
                    nxt("done")
                    out["done"] = True
        elif self.phase == "d_end":
            if el > 3.0:
                nxt("done")
                out["done"] = True
        elif self.phase.startswith("d_"):
            r = self.drink_step(obs, el, nxt)
            out.update(r)
        if self.base_stop and self.phase.startswith("d_") and self.phase not in ("d_base", "d_back", "d_side", "d_toslot", "d_away"):
            want = np.zeros(3)
        if self.servo is not None and self.phase in SERVO_PHASES and "ee" not in out:
            out.update(self.servo_cmd(obs))
        # command rate limit
        lim = np.array([0.5, 0.5, 1.0]) * 0.04
        self.cmd = self.cmd + np.clip(want - self.cmd, -lim, lim)
        if self.phase in ("d_base", "d_back", "d_side", "d_toslot", "d_away"):
            # the runner's base_goal is walking: an explicit base_vel would cancel it (bug in runs k03c / g1a-b:
            # the goal was cancelled one step after it was sent and the robot never moved to the stand point)
            self.cmd = np.zeros(3)
        else:
            out["base_vel"] = [float(v) for v in self.cmd]
        if obs["step"] % 25 == 0:
            print(f"t={t:6.2f} {self.phase:8s} robot=({x:.3f},{y:.3f},{math.degrees(yaw):6.1f}) cart=({cart_c[0]:.3f},"
                  f"{cart_c[1]:.3f}) cmd={np.round(self.cmd, 2).tolist()} grip={obs.get('gripper')}", flush=True)
            if self.phase in ("d_base", "d_side", "d_back", "d_toslot"):
                print(f"   goal active={obs.get('goal_active')} done={obs.get('goal_done')} blocked={obs.get('goal_blocked')} "
                      f"err={obs.get('goal_err')} base_vel={np.round(obs.get('base_vel', [0, 0, 0]), 3).tolist()} "
                      f"wait_waist={obs.get('base_waiting_waist')} waist_lim={obs.get('waist_limited')}", flush=True)
        return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=18990)
    ap.add_argument("--level", default="L0")
    ap.add_argument("--vx", type=float, default=0.4)
    ap.add_argument("--z-off", type=float, default=0.0, help="palm height correction (m)")
    ap.add_argument("--stop-after", default="", help="close: end after the grasp (sub-test D2)")
    ap.add_argument("--start", default="open", help="first phase: open (push first) | final (at the stand point, drinks)")
    ap.add_argument("--grasp-only", action="store_true", help="sub-test G1: grasp, lift, put back (no cart)")
    ap.add_argument("--servo-gain", type=float, default=0.0, help="integral palm correction (use with --sonic-arms sonic)")
    a = ap.parse_args()
    global SERVO_GAIN
    SERVO_GAIN = a.servo_gain

    def handler(ws):
        c = Cart(a.level, a.vx, a.z_off, a.stop_after, start=a.start, grasp_only=a.grasp_only)
        for msg in ws:
            ws.send(msgpack.packb(c.act(msgpack.unpackb(msg, raw=False)), use_bin_type=True))

    with serve(handler, "0.0.0.0", a.port, max_size=None) as server:
        print(f"cart_push_policy on :{a.port} level={a.level}", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
