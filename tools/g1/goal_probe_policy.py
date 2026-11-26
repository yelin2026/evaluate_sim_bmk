"""Test client for the runner's closed-loop "base_goal" (run_episode.py --base floating, tools/g1/base_goal.py).

  python3 tools/g1/goal_probe_policy.py --port 18990

Sends each goal [dx, dy, dyaw_deg] once (relative to the pelvis when it is sent), then waits for obs goal_done
(or --timeout), holds --hold-s, and prints a [GOAL] line: time to done, goal_err, odom, max fall_risk / tilt.
--bridge-rows N: send like the Agent2FootAct bridge: the goal comes with N arm + waist q rows (in chunks of 50,
holding the measured pose, or --arm-q), then 5 empty q rows per reply while waiting.
"""
import argparse
import json
import math

import msgpack
from websockets.sync.server import serve

ARM_WAIST = [f"{s}_{j}_joint" for s in ("left", "right") for j in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw",
              "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")] + ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"]
GOALS = [[1.0, 0.0, 0.0], [0.0, 0.0, 90.0], [0.5, 0.3, -90.0], [-0.3, 0.0, 0.0]]


class Probe:
    def __init__(self, goals, timeout, hold_s, bridge_rows=0, arm_q=None):
        self.goals, self.timeout, self.hold_s = goals, timeout, hold_s
        self.bridge_rows, self.arm_q, self.queue = bridge_rows, arm_q, []
        self.waist_yaw = None
        self.i, self.t_sent, self.t_done, self.risk, self.tilt = -1, None, None, 0.0, 0.0

    def act(self, obs):
        a = self._act(obs)
        if not self.bridge_rows or a.get("done"):
            return a
        if "base_goal" in a:
            idx = {n: i for i, n in enumerate(obs["joint_names"])}
            row = [float(obs["q"][idx[n]]) for n in ARM_WAIST]
            if self.arm_q:
                row = list(self.arm_q) + row[14:]
            if self.waist_yaw is not None:
                row[14] = self.waist_yaw
            self.queue = [row] * self.bridge_rows
        if self.queue:
            part, self.queue = self.queue[:50], self.queue[50:]
            a.update(joint_names=ARM_WAIST, q=part)
        else:
            a.update(joint_names=[], q=[[] for _ in range(5)])
        return a

    def _act(self, obs):
        t = float(obs["t"])
        self.risk = max(self.risk, obs.get("fall_risk", 0.0))
        self.tilt = max(self.tilt, obs.get("tilt_deg", 0.0))
        if obs["step"] % 25 == 0:
            print(f"t={t:6.2f} goal#{self.i} done={obs.get('goal_done')} err={obs.get('goal_err')} odom={obs.get('odom')} "
                  f"base_vel={[round(v, 2) for v in obs['base_vel']]} tilt={obs.get('tilt_deg')} risk={obs.get('fall_risk')}",
                  flush=True)
        if self.i >= 0 and self.t_done is None and (obs.get("goal_done") or t - self.t_sent > self.timeout):
            self.t_done = t
        if self.i < 0 or (self.t_done is not None and t - self.t_done >= self.hold_s):
            if self.i >= 0:
                e = obs.get("goal_err") or [0, 0, 0]
                print(f"[GOAL] #{self.i} {self.goals[self.i]} done={obs.get('goal_done')} in {self.t_done - self.t_sent:.1f} s "
                      f"err=({e[0]:+.3f}, {e[1]:+.3f}, {math.degrees(e[2]):+.1f} deg) odom={obs.get('odom')} "
                      f"max fall_risk={self.risk:.2f} max tilt={self.tilt:.1f}", flush=True)
            self.i += 1
            self.risk = self.tilt = 0.0
            if self.i >= len(self.goals):
                return {"done": True}
            g = self.goals[self.i]
            self.t_sent, self.t_done = t, None
            return {"base_goal": [g[0], g[1], math.radians(g[2])]}
        return {}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=18990)
    ap.add_argument("--goals", default="", help='JSON [[dx, dy, dyaw_deg], ...]')
    ap.add_argument("--timeout", type=float, default=25.0)
    ap.add_argument("--hold-s", type=float, default=2.0)
    ap.add_argument("--bridge-rows", type=int, default=0)
    ap.add_argument("--waist-yaw", type=float, default=None, help="waist yaw target (rad) in the --bridge-rows q rows")
    ap.add_argument("--arm-q", default="", help="JSON 14 arm joint targets (left 7, right 7) for --bridge-rows")
    a = ap.parse_args()
    goals = json.loads(a.goals) if a.goals else GOALS

    def handler(ws):
        p = Probe(goals, a.timeout, a.hold_s, a.bridge_rows, json.loads(a.arm_q) if a.arm_q else None)
        p.waist_yaw = a.waist_yaw
        for msg in ws:
            ws.send(msgpack.packb(p.act(msgpack.unpackb(msg, raw=False)), use_bin_type=True))

    with serve(handler, "0.0.0.0", a.port, max_size=None) as server:
        print(f"goal_probe_policy on :{a.port} goals={goals}", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
