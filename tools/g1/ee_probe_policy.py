"""Test client for the runner's end-effector action ("ee") on the walking G1 (--base floating --loco-ctrl sonic).

  python3 tools/g1/ee_probe_policy.py --port 18990

Phases (each a list of (seconds, palm offsets, base_vel)); palm offsets are added to both palms' start poses
(pelvis frame, left mirrored in y), reached along a straight line in --move-s seconds via "ee_duration_s".
At the end of every phase it prints [EE] lines: target vs measured palm position (pelvis frame), the IK residual,
and the base pose, so tracking can be judged while standing and while walking / turning.
"""
import argparse
import json
import math

import msgpack
import numpy as np
from websockets.sync.server import serve

PHASES = [  # name, seconds, (dx, dy, dz) for the right palm (left: dy mirrored), base_vel
    ("settle", 2.0, (0.0, 0.0, 0.0), (0, 0, 0)),
    ("reach_fwd", 2.5, (0.12, 0.0, 0.0), (0, 0, 0)),
    ("reach_up", 2.5, (0.12, 0.0, 0.12), (0, 0, 0)),
    ("reach_in", 2.5, (0.15, 0.08, 0.05), (0, 0, 0)),
    ("walk_hold", 4.0, (0.15, 0.08, 0.05), (0.3, 0, 0)),
    ("turn_hold", 4.0, (0.15, 0.08, 0.05), (0, 0, 0.5)),
    ("back", 2.5, (0.0, 0.0, 0.0), (0, 0, 0)),
]


class Probe:
    def __init__(self, move_s):
        self.move_s, self.start, self.phase, self.t0, self.sent = move_s, None, -1, None, False

    def act(self, obs):
        t = float(obs["t"])
        if self.start is None:
            self.start = {s: np.asarray(obs["ee_pose"][s], float) for s in ("left", "right")}
            self.t0 = t
            print("START palms", json.dumps({s: np.round(v, 3).tolist() for s, v in self.start.items()}), flush=True)
        el, k = t - self.t0, 0
        acc = 0.0
        for k, (_, dur, _, _) in enumerate(PHASES):
            if el < acc + dur:
                break
            acc += dur
        else:
            return {"done": True}
        new_phase = k != self.phase
        if new_phase and self.phase >= 0:
            self.report(obs)
        self.phase = k
        name, dur, d, bv = PHASES[k]
        tg = {}
        for s in ("left", "right"):
            p = self.start[s].copy()
            p[:3] += np.array([d[0], d[1] if s == "right" else -d[1], d[2]])
            tg[s] = p
        self.target = tg
        out = {"base_vel": [float(v) for v in bv], "done": False}
        if new_phase:
            out["ee"] = {s: [tg[s].tolist()] for s in tg}
            out["ee_duration_s"] = self.move_s
        return out

    def report(self, obs):
        name = PHASES[self.phase][0]
        bp = obs["base_pose"]
        yaw = math.degrees(math.atan2(2 * (bp[3] * bp[6] + bp[4] * bp[5]), 1 - 2 * (bp[5] ** 2 + bp[6] ** 2)))
        tr = (obs.get("truth") or {}).get("hands") or {}
        if tr:     # D1: FK palm (obs ee_pose, from the measured joints) vs the simulator's hand_base_link (truth)
            bpos = np.asarray(bp[:3])
            w, x, y, z = bp[3:7]
            Rb = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                           [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                           [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
            for s in ("left", "right"):
                t_pel = Rb.T @ (np.asarray(tr[s][:3]) - bpos)
                fk = np.asarray(obs["ee_pose"][s][:3])
                print(f"[D1] {name:10s} {s:5s} fk={np.round(fk, 3).tolist()} truth={np.round(t_pel, 3).tolist()} "
                      f"diff={np.round(fk - t_pel, 3).tolist()} |d|={np.linalg.norm(fk - t_pel) * 1000:.0f} mm", flush=True)
        for s in ("left", "right"):
            m = np.asarray(obs["ee_pose"][s][:3])
            e = m - self.target[s][:3]
            print(f"[EE] {name:10s} {s:5s} target={np.round(self.target[s][:3], 3).tolist()} meas={np.round(m, 3).tolist()} "
                  f"err={np.linalg.norm(e) * 1000:.0f} mm ik={obs.get('ee_ik', {}).get(s)} base=({bp[0]:.2f},{bp[1]:.2f},"
                  f"{yaw:.0f}deg)", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=18990)
    ap.add_argument("--move-s", type=float, default=1.5)
    a = ap.parse_args()

    def handler(ws):
        pr = Probe(a.move_s)
        for msg in ws:
            ws.send(msgpack.packb(pr.act(msgpack.unpackb(msg, raw=False)), use_bin_type=True))

    with serve(handler, "0.0.0.0", a.port, max_size=None) as server:
        print(f"ee_probe_policy on :{a.port}", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
