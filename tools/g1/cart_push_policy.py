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
STOP_EARLY = 0.30                               # stop commanding this far before the parking point (coasting)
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
    def __init__(self, level, vx, z_off, stop_after=""):
        self.stop_after = stop_after
        self.L = LAYOUTS[level]
        self.vx, self.z_off = vx, z_off
        self.phase, self.t_phase, self.lane_x, self.cmd = "open", None, None, np.zeros(3)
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
            v = float(np.clip(0.5 * remain, PUSH_MIN_V, self.vx))   # below ~0.2 the gripped cart stalls (run cart5)
            want = np.array([v, 0.0, np.clip(1.2 * e, -0.3, 0.3)])
            if remain <= STOP_EARLY:
                nxt("hold")
        elif self.phase == "hold":
            if el > 2.0:
                nxt("release")
                out["gripper"] = [[0.0, 0.0]]
        elif self.phase == "release":
            if el > 1.0:
                nxt("retract")
                out["ee"] = {s: [self.palm(bars[s], s, PRE_BACK + 0.06)] for s in ("left", "right")}
                out["ee_duration_s"] = 1.0
        elif self.phase == "retract":
            if el > 1.4:
                nxt("lift")
                out["ee"] = {s: [self.palm(bars[s] + np.array([0, 0, 0.10]), s, PRE_BACK + 0.12)] for s in ("left", "right")}
                out["ee_duration_s"] = 1.0
        elif self.phase == "lift":
            if el > 1.4:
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
            d = math.hypot(st[0] - x, st[1] - y)
            e = wrap(math.radians(self.L["face"]) - yaw)
            want = np.array([float(np.clip(1.5 * d, 0.15, 0.3)), 0.0, np.clip(1.2 * e, -0.3, 0.3)])
            if d < 0.05 or el > 4.0:
                nxt("final")
        elif self.phase == "final":
            e = wrap(math.radians(self.L["face"]) - yaw)
            if abs(e) > math.radians(6):
                want = np.array([0.0, 0.0, 0.5 if e > 0 else -0.5])
            if el > 4.0:
                nxt("done")
                out["done"] = True
        # command rate limit
        lim = np.array([0.5, 0.5, 1.0]) * 0.04
        self.cmd = self.cmd + np.clip(want - self.cmd, -lim, lim)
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
    a = ap.parse_args()

    def handler(ws):
        c = Cart(a.level, a.vx, a.z_off, a.stop_after)
        for msg in ws:
            ws.send(msgpack.packb(c.act(msgpack.unpackb(msg, raw=False)), use_bin_type=True))

    with serve(handler, "0.0.0.0", a.port, max_size=None) as server:
        print(f"cart_push_policy on :{a.port} level={a.level}", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
