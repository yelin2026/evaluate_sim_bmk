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
SERVO_PHASES = ("d_raise", "d_pre", "d_grasp", "d_close", "d_lift", "d_putback", "d_place", "d_release", "d_up")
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


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Cart:
    def __init__(self, level, vx, z_off, stop_after="", drinks=True, start="open", grasp_only=False):
        self.stop_after, self.grasp_only = stop_after, grasp_only
        self.drinks, self.kin, self.plan_k, self.k, self.skip = drinks, None, None, 0, False
        self.servo = None
        self.base_stop = False
        self.base_tries = 0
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

    def drink_cmd(self, obs, phase, back=0.0):
        from tools.g1.arm_ik import T_to_pose7
        objs = obs["truth"]["objects"]
        name = DRINK_ORDER[self.k]
        if phase == "d_side":     # same as d_base, BACK_OFF further from the counter
            r = self.drink_cmd(obs, "d_base", back=BACK_OFF)
            return r
        if phase == "d_base":
            self.base_stop = False
            # stand so the drink is DRINK_AHEAD in front, facing the counter: closed-loop runner base_goal
            bp = obs["base_pose"]
            yaw = math.atan2(2 * (bp[3] * bp[6] + bp[4] * bp[5]), 1 - 2 * (bp[5] ** 2 + bp[6] ** 2))
            fy = math.radians(self.L["face"])
            d = np.asarray(objs[name][:2])
            # the drink straight ahead of the RIGHT shoulder: pelvis = drink - AHEAD * facing + RIGHT_SHIFT * left-normal
            # (one fixed stand point made the outer drinks 0.2-0.4 m to the side: extreme arm + waist poses, the
            # robot stepped 0.16 m and fell; sub-test G1)
            gx = d[0] - (DRINK_AHEAD + back) * math.cos(fy) - RIGHT_SHIFT * math.sin(fy)
            gy = d[1] - (DRINK_AHEAD + back) * math.sin(fy) + RIGHT_SHIFT * math.cos(fy)
            dx, dy = gx - bp[0], gy - bp[1]
            delta = [math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy, wrap(fy - yaw)]
            print(f"[DRINK] {name}: base_goal {np.round(delta, 3).tolist()} -> stand ({gx:.3f}, {gy:.3f})", flush=True)
            return {"base_goal": [float(v) for v in delta]}
        if phase == "d_gwaist":
            # stand still while the arm works: an explicit zero base_vel cancels the base goal (a goal still being
            # walked to moved the robot 0.13 m during the grasp and it fell; sub-test G1b)
            self.base_stop = True
            c = self.pelvis(obs, objs[name][:3])
            cost, (w, yw), Ts = self.grasp_targets(c)
            self.plan_k = {"grasp": T_to_pose7(Ts[0]), "pre": T_to_pose7(Ts[1]), "lift": T_to_pose7(Ts[2]),
                           "waist": w, "cost": cost, "Tb": self.base_T(obs)}
            print(f"[DRINK] {name}: centre (pelvis) {np.round(c, 3).tolist()} waist {math.degrees(w):.0f} palm yaw {yw} "
                  f"IK cost {cost:.3f}", flush=True)
            n = 30
            return {"joint_names": ["waist_yaw_joint"], "q": [[w * (i + 1) / n] for i in range(n)]}
        if phase == "d_raise":
            if self.plan_k["cost"] > MAX_IK_COST:      # out of reach: skip this drink rather than ram the counter
                print(f"[DRINK] {name}: IK cost {self.plan_k['cost']:.3f} > {MAX_IK_COST}, skipped", flush=True)
                self.skip = True
                return {}
            # via point: palm straight up near the body to above the pre-grasp height, then forward (a straight line
            # from the low default arm pose to the pre-grasp crossed the counter edge and knocked the drink over;
            # sub-test G1c)
            from tools.g1.arm_ik import pose7_to_T, T_to_pose7 as t2p
            Tv = pose7_to_T(np.asarray(self.plan_k["pre"], dtype=float))
            Tv[0, 3] = min(Tv[0, 3], RAISE_X)
            Tv[2, 3] += RAISE_UP
            return {**self.servo_to(obs, t2p(Tv), 1.2, self.plan_k["Tb"]), "gripper": [[0.0, 0.0]]}
        if phase == "d_pre":
            return {**self.servo_to(obs, self.plan_k["pre"], 1.5, self.plan_k["Tb"]), "gripper": [[0.0, 0.0]]}
        if phase in ("d_grasp", "d_lift"):
            return self.servo_to(obs, self.plan_k[phase[2:]], 1.0 if phase == "d_grasp" else 1.2, self.plan_k["Tb"])
        if phase == "d_close":
            # G1 evidence: palm (world) vs the planned grasp pose (world) at the moment the gripper closes
            from tools.g1.arm_ik import pose7_to_T
            Tw_meas = self.base_T(obs) @ pose7_to_T(np.asarray(obs["ee_pose"]["right"], dtype=float))
            Tw_plan = self.plan_k["Tb"] @ pose7_to_T(np.asarray(self.plan_k["grasp"], dtype=float))
            d = obs["truth"]["objects"][DRINK_ORDER[self.k]][:3]
            gc = Tw_meas[:3, :3] @ GRIP_CENTRE + Tw_meas[:3, 3]
            print(f"[G1] {DRINK_ORDER[self.k]}: palm vs planned (world) {np.round(Tw_meas[:3, 3] - Tw_plan[:3, 3], 3).tolist()} "
                  f"grip centre vs drink {np.round(gc - np.asarray(d), 3).tolist()} base moved "
                  f"{np.round(self.base_T(obs)[:2, 3] - self.plan_k['Tb'][:2, 3], 3).tolist()}", flush=True)
            return {"gripper": [[0.0, 1.0]]}
        if phase in ("d_waist", "d_waist_back", "d_home", "d_base", "d_gwaist"):
            self.servo = None
        if phase in ("d_waist", "d_waist_back"):
            a, b = (self.plan_k["waist"], PLACE_WAIST) if phase == "d_waist" else (PLACE_WAIST, 0.0)
            n = 40
            return {"joint_names": ["waist_yaw_joint"], "q": [[a + (b - a) * (i + 1) / n] for i in range(n)]}
        if phase == "d_place":
            cart = objs[next(k for k in objs if "cart" in k.lower())]
            u = np.array([0.0, self.lane_dir, 0.0])
            v = np.array([-u[1], u[0], 0.0])
            a_, b_ = SLOT_AB[self.k]
            slot = np.asarray(cart[:3]) + a_ * u + b_ * v
            slot[2] = DROP_Z
            c = self.pelvis(obs, slot)
            cost, yw, Ts = self.place_targets(c)
            self.plan_k["place"] = T_to_pose7(Ts[0])
            up = Ts[0].copy()
            up[2, 3] += 0.08
            self.plan_k["up"] = T_to_pose7(up)
            print(f"[DRINK] {name}: slot (pelvis) {np.round(c, 3).tolist()} palm yaw {yw} IK cost {cost:.3f}", flush=True)
            return self.servo_to(obs, self.plan_k["place"], 1.6)
        if phase == "d_putback":
            from tools.g1.arm_ik import pose7_to_T, T_to_pose7 as t2p
            up = pose7_to_T(np.asarray(self.plan_k["grasp"], dtype=float))
            up[2, 3] += 0.005
            self.plan_k["up"] = self.plan_k["pre"]
            return self.servo_to(obs, t2p(up), 1.2, self.plan_k["Tb"])
        if phase == "d_release":
            return {"gripper": [[0.0, 0.0]]}
        if phase == "d_up":
            return self.servo_to(obs, self.plan_k["up"], 0.6)
        if phase == "d_home":
            names = [f"right_{j}" for j in ("shoulder_pitch_joint", "shoulder_roll_joint", "shoulder_yaw_joint",
                                            "elbow_joint", "wrist_roll_joint", "wrist_pitch_joint", "wrist_yaw_joint")]
            return {"joint_names": names, "q": [[0.2, -0.2, 0.0, 0.6, 0.0, 0.0, 0.0]]}
        return {}

    def drink_step(self, obs, el, nxt):
        seq = [("d_base", 0.0), ("d_gwaist", 1.4), ("d_raise", 1.5), ("d_pre", 2.0), ("d_grasp", 1.5), ("d_close", 1.2), ("d_lift", 1.6), ("d_waist", 1.9), ("d_place", 2.2),
               ("d_release", 1.2), ("d_up", 0.9), ("d_waist_back", 1.9), ("d_home", 1.6)]
        if self.grasp_only:     # sub-test G1: grasp + lift, put it back where it was, no cart
            seq = [("d_base", 0.0), ("d_gwaist", 1.4), ("d_raise", 1.5), ("d_pre", 2.0), ("d_grasp", 1.5), ("d_close", 1.2), ("d_lift", 1.6),
                   ("d_putback", 1.6), ("d_release", 1.2), ("d_up", 0.9), ("d_waist_back", 1.9), ("d_home", 1.6)]
        names = [p for p, _ in seq]
        i = names.index(self.phase) if self.phase in names else -1
        if self.phase == "d_back":
            if (obs.get("goal_done") and el > 0.5) or el > 8.0:
                nxt("d_side")
                return self.drink_cmd(obs, "d_side")
            return {}
        if self.phase == "d_side":
            if (obs.get("goal_done") and el > 0.5) or el > 15.0:
                nxt("d_base")
                return self.drink_cmd(obs, "d_base")
            return {}
        if self.phase == "d_base":
            if not (obs.get("goal_done") and el > 0.5) and el < 15.0:
                return {}
            # the runner's goal counts as done within its hold band (0.15 m / 15 deg); manipulation needs the stand
            # point within 3 cm / 4 deg (run g1f: 6 cm short sideways -> the drink at the reach limit, missed): re-send
            e = obs.get("goal_err") or [0, 0, 0]
            if (math.hypot(e[0], e[1]) > 0.03 or abs(e[2]) > math.radians(4)) and self.base_tries < 3:
                self.base_tries += 1
                self.t_phase = float(obs["t"])
                print(f"[DRINK] stand point off by {np.round(e, 3).tolist()}, base_goal again ({self.base_tries})", flush=True)
                return self.drink_cmd(obs, "d_base")
            self.base_tries = 0
        elif el < seq[i][1]:
            return {}
        if self.phase == "d_raise" and self.skip:        # skipped drink: waist back, next one
            self.skip = False
            i = names.index("d_up")
        if i + 1 < len(seq):
            nxt(names[i + 1])
            return self.drink_cmd(obs, names[i + 1])
        self.k += 1
        if self.k < len(DRINK_ORDER):
            # side moves happen away from the counter: back off first (turning / walking next to it put a limb into
            # the counter collider and the robot was launched; run g1h)
            nxt("d_back")
            print(f"[DRINK] back off {BACK_OFF} m before moving to {DRINK_ORDER[self.k]}", flush=True)
            return {"base_goal": [-BACK_OFF, 0.0, 0.0]}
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
                    out["base_goal"] = [-BACK_OFF, 0.0, 0.0]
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
        if self.base_stop and self.phase.startswith("d_") and self.phase not in ("d_base", "d_back", "d_side"):
            want = np.zeros(3)
        if self.servo is not None and self.phase in SERVO_PHASES and "ee" not in out:
            out.update(self.servo_cmd(obs))
        # command rate limit
        lim = np.array([0.5, 0.5, 1.0]) * 0.04
        self.cmd = self.cmd + np.clip(want - self.cmd, -lim, lim)
        if self.phase in ("d_base", "d_back", "d_side"):
            # the runner's base_goal is walking: an explicit base_vel would cancel it (bug in runs k03c / g1a-b:
            # the goal was cancelled one step after it was sent and the robot never moved to the stand point)
            self.cmd = np.zeros(3)
        else:
            out["base_vel"] = [float(v) for v in self.cmd]
        if obs["step"] % 25 == 0:
            print(f"t={t:6.2f} {self.phase:8s} robot=({x:.3f},{y:.3f},{math.degrees(yaw):6.1f}) cart=({cart_c[0]:.3f},"
                  f"{cart_c[1]:.3f}) cmd={np.round(self.cmd, 2).tolist()} grip={obs.get('gripper')}", flush=True)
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
