"""Test client for the runner's closed-loop "base_goal" (run_episode.py --base floating, tools/g1/base_goal.py).

  python3 tools/g1/goal_probe_policy.py --port 18990

Sends each goal [dx, dy, dyaw_deg] once (relative to the pelvis when it is sent), then waits for obs goal_done
(or --timeout), holds --hold-s, and prints a [GOAL] line: time to done, goal_err, odom, max fall_risk / tilt.
"""
import argparse
import json
import math

import msgpack
from websockets.sync.server import serve

GOALS = [[1.0, 0.0, 0.0], [0.0, 0.0, 90.0], [0.5, 0.3, -90.0], [-0.3, 0.0, 0.0]]


class Probe:
    def __init__(self, goals, timeout, hold_s):
        self.goals, self.timeout, self.hold_s = goals, timeout, hold_s
        self.i, self.t_sent, self.t_done, self.risk, self.tilt = -1, None, None, 0.0, 0.0

    def act(self, obs):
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
    a = ap.parse_args()
    goals = json.loads(a.goals) if a.goals else GOALS

    def handler(ws):
        p = Probe(goals, a.timeout, a.hold_s)
        for msg in ws:
            ws.send(msgpack.packb(p.act(msgpack.unpackb(msg, raw=False)), use_bin_type=True))

    with serve(handler, "0.0.0.0", a.port, max_size=None) as server:
        print(f"goal_probe_policy on :{a.port} goals={goals}", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
