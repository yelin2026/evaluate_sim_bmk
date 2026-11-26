"""Scripted walking "policy" for tools/g1/run_episode.py --base floating: drives the G1 through waypoints with
base_vel commands (closed loop on obs["base_pose"]) while holding the arms at a fixed carry pose.
It is a reference / test client for the walking integration, not an evaluation model.

  python3 tools/g1/loco_nav_policy.py --port 18990 --route thermos          # start -> in front of T11
  python3 tools/g1/loco_nav_policy.py --port 18990 --route stand --hold-s 30 # zero command (stand test)
  python3 tools/g1/loco_nav_policy.py --port 18990 --seq '[[2,0,0,0],[3,0.3,0,0]]'   # open loop [seconds, vx, vy, wz]

Each waypoint is (x, y, yaw_deg or None). Per waypoint: turn towards it, walk (heading kept on the line), then turn
to the final yaw. The commands follow what the walking policy actually responds to (README_loco.md, sub-tests H/I):
it walks forward (vx 0.3 -> ~0.18 m/s) and steers while walking (wz +-0.5), but barely steps for vx < 0.2, backwards,
sideways alone, or in-place turns (pure yaw commands are erratic). A tight right turn works with (0.1, 0, -0.8)
(~-0.2 rad/s, ~0.2 m forward per 90 deg). So: right turns use that, left turns are walked as an arc (vx 0.3,
wz +0.5), translation is always forward at vx 0.3.
Commands are rate limited. Sends "done" after --hold-s of standing at the end.
"""
import argparse
import json
import math

import msgpack
import numpy as np
from websockets.sync.server import serve

ROUTES = {
    # Kosmo thermos task L0: robot at (-4.15, -3.113) facing +x (the water counter); T11 table top
    # x[-4.6, -3.95] y[-7.95, -6.8]; booth seats on both long sides, so approach the table's +y end.
    "thermos": [(-4.28, -6.45, -90.0)],
    "stand": [],
}
# Arm poses held while walking. "default" = the walking policy's default arm pose (shoulder pitch 20 deg, roll +-10,
# elbow 50 deg): the policy observes the arms, and far from this pose it barely steps (README_loco.md, sub-test K).
# "task" = the thermos task's initial arm pose (elbows ~83 deg, forearms forward).
POLICY_DEFAULT_DEG = {"left_shoulder_pitch_joint": 20.05, "left_shoulder_roll_joint": 10.31, "left_elbow_joint": 49.85,
                      "right_shoulder_pitch_joint": 20.05, "right_shoulder_roll_joint": -10.31,
                      "right_elbow_joint": 49.85}
SONIC_DEFAULT_DEG = {"left_shoulder_pitch_joint": 11.46, "left_shoulder_roll_joint": 11.46, "left_elbow_joint": 34.38,
                     "right_shoulder_pitch_joint": 11.46, "right_shoulder_roll_joint": -11.46,
                     "right_elbow_joint": 34.38}     # GEAR-SONIC default arm pose (tools/g1/sonic.py DEFAULT)
CARRY_DEG = {"left_shoulder_pitch_joint": 8.6, "left_shoulder_roll_joint": 6.9, "left_elbow_joint": 83.1,
             "right_shoulder_pitch_joint": 8.6, "right_shoulder_roll_joint": -6.9, "right_elbow_joint": 83.1}
for s in ("left", "right"):
    for j in ("shoulder_yaw_joint", "wrist_roll_joint", "wrist_pitch_joint", "wrist_yaw_joint"):
        CARRY_DEG[f"{s}_{j}"] = 0.0
ARMS = "default"
RAMP_SCALE = 1.0             # --no-ramp sets 1e6: step commands
GRIPPER = None               # --gripper g: send gripper [[g, g]] every step (interface check)
VWALK, WWALK = 0.3, 0.5      # forward speed command and steering limit while walking
SPOT_RIGHT = (0.0, 0.0, -0.5)   # policy1: right turn on the spot, ~-0.45 rad/s in Kosmo (sub-test Q2)
ARC_LEFT = (0.3, 0.0, 0.5)   # left turns are walked as an arc
SPOT_LEFT = None             # --ctrl sonic: GEAR-SONIC turns on the spot both ways, (0, 0, +0.5)
TURN_ENTER, TURN_EXIT = math.radians(35), math.radians(12)
STOP_DIST = 0.15             # stop this far before a waypoint (the robot coasts ~0.1 m)
ACC, WACC = 0.5, 1.0          # m/s^2, rad/s^2 command rate limits


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Nav:
    def __init__(self, route, seq, hold_s, pos_tol, yaw_tol_deg):
        self.wps = list(route)
        self.seq = seq
        self.hold_s, self.pos_tol, self.yaw_tol = hold_s, pos_tol, math.radians(yaw_tol_deg)
        self.i, self.phase, self.cmd, self.t_prev, self.t_done = 0, "turn", np.zeros(3), None, None
        self.log = []

    def target_cmd(self, t, x, y, yaw):
        if self.seq is not None:
            t0 = 0.0
            for dur, vx, vy, wz in self.seq:
                if t < t0 + dur:
                    return np.array([vx, vy, wz]), False
                t0 += dur
            return np.zeros(3), t >= t0 + self.hold_s
        if self.i >= len(self.wps):
            if self.t_done is None:
                self.t_done = t
            done = t - self.t_done >= self.hold_s
            gyaw = self.wps[-1][2] if self.wps else None
            if SPOT_LEFT is not None and gyaw is not None and not done:   # sonic: keep the final heading closed loop
                e = wrap(math.radians(gyaw) - yaw)
                if abs(e) > math.radians(6):
                    return (np.array(SPOT_LEFT) if e > 0 else np.array(SPOT_RIGHT)), False
            return np.zeros(3), done
        gx, gy, gyaw = self.wps[self.i]
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)
        bearing = math.atan2(dy, dx)
        if self.phase == "turn":
            e = wrap(bearing - yaw)
            if dist < STOP_DIST or abs(e) < TURN_EXIT:
                self.phase = "walk"
            else:
                return (np.array(SPOT_RIGHT) if e < 0 else np.array(SPOT_LEFT or ARC_LEFT)), False
        if self.phase == "walk":
            if dist < STOP_DIST:
                self.phase = "align"
            else:
                e = wrap(bearing - yaw)
                if abs(e) > TURN_ENTER:
                    self.phase = "turn"
                    return np.zeros(3), False
                return np.array([VWALK, 0.0, np.clip(1.5 * e, -WWALK, WWALK)]), False
        if self.phase == "align":
            e = 0.0 if gyaw is None else wrap(math.radians(gyaw) - yaw)
            if abs(e) < self.yaw_tol:
                self.i, self.phase = self.i + 1, "turn"
                return np.zeros(3), False
            if e < 0:
                return np.array(SPOT_RIGHT), False
            if SPOT_LEFT is not None:
                return np.array(SPOT_LEFT), False
            self.yaw_tol = max(self.yaw_tol, abs(e) + 1e-3)   # no reliable in-place left turn: accept
            return np.zeros(3), False
        return np.zeros(3), False

    def act(self, obs):
        t = float(obs["t"])
        x, y = obs["base_pose"][0], obs["base_pose"][1]
        qw, qx, qy, qz = obs["base_pose"][3:7]
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        want, done = self.target_cmd(t, x, y, yaw)
        dt = 0.04 if self.t_prev is None else max(1e-3, t - self.t_prev)
        self.t_prev = t
        lim = np.array([ACC, ACC, WACC]) * dt * RAMP_SCALE
        self.cmd = self.cmd + np.clip(want - self.cmd, -lim, lim)
        if obs["step"] % 25 == 0:
            print(f"t={t:6.2f} pose=({x:.3f},{y:.3f},{math.degrees(yaw):7.1f}) wp={self.i} {self.phase} "
                  f"cmd={np.round(self.cmd, 3).tolist()}", flush=True)
        if obs["step"] == 0 or (GRIPPER is not None and obs["step"] % 25 == 0):
            info = {k: (v if not isinstance(v, (list, dict)) or k in ("base_vel", "gripper", "imu") else
                        ({c: {kk: vv for kk, vv in d.items() if kk != "data"} for c, d in v.items()} if k in
                         ("images", "depth", "cameras") else f"<{type(v).__name__} {len(v)}>"))
                    for k, v in obs.items() if k not in ("q", "dq", "joint_names", "truth")}
            print("OBS", json.dumps(info, ensure_ascii=False, default=str)[:1500], flush=True)
            for c, d in (obs.get("depth") or {}).items():
                dm = np.frombuffer(d["data"], dtype=np.uint16)
                print(f"DEPTH {c}: valid {np.mean(dm > 0):.2f}, median {np.median(dm[dm > 0]) if np.any(dm > 0) else 0:.0f} mm",
                      flush=True)
        pose = dict(CARRY_DEG, **({"default": POLICY_DEFAULT_DEG, "sonic": SONIC_DEFAULT_DEG}.get(ARMS, {})))
        names = list(pose)
        extra = {"gripper": [[GRIPPER, GRIPPER]]} if GRIPPER is not None else {}
        return {**extra, "joint_names": names, "q": [[math.radians(pose[n]) for n in names]],
                "base_vel": [float(v) for v in self.cmd], "done": bool(done)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=18990)
    ap.add_argument("--route", default="thermos", help="|".join(ROUTES))
    ap.add_argument("--waypoints", default="", help="JSON [[x, y, yaw_deg|null], ...] instead of --route")
    ap.add_argument("--seq", default="", help="JSON [[seconds, vx, vy, wz], ...]: open-loop sequence")
    ap.add_argument("--gripper", type=float, default=None, help="send gripper [[g, g]] (0 open .. 1 closed)")
    ap.add_argument("--no-ramp", action="store_true", help="step commands instead of rate-limited ones")
    ap.add_argument("--arms", default="sonic", help="default (policy1 default pose) | sonic (SONIC default pose) | task (thermos task pose)")
    ap.add_argument("--ctrl", default="sonic", help="sonic (in-place turns both ways, runner default) | policy1")
    ap.add_argument("--hold-s", type=float, default=3.0, help="stand still this long at the end, then done")
    ap.add_argument("--pos-tol", type=float, default=STOP_DIST)
    ap.add_argument("--yaw-tol-deg", type=float, default=10.0)
    a = ap.parse_args()
    global ARMS, RAMP_SCALE, GRIPPER, SPOT_LEFT
    if a.ctrl == "sonic":
        SPOT_LEFT = (0.0, 0.0, 0.5)
    ARMS = a.arms
    GRIPPER = a.gripper
    RAMP_SCALE = 1e6 if a.no_ramp else 1.0
    route = json.loads(a.waypoints) if a.waypoints else ROUTES[a.route]
    seq = json.loads(a.seq) if a.seq else None

    def handler(ws):
        nav = Nav(route, seq, a.hold_s, a.pos_tol, a.yaw_tol_deg)
        for msg in ws:
            ws.send(msgpack.packb(nav.act(msgpack.unpackb(msg, raw=False)), use_bin_type=True))

    with serve(handler, "0.0.0.0", a.port, max_size=None) as server:
        print(f"loco_nav_policy on :{a.port} route={a.route if not a.waypoints else route} seq={seq}", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
