"""Sub-test client: replay recorded K03 arm / waist targets (run_episode.py UPPER_REC=*.npz) in the eval runner while
the reach policy holds a 'stay here' base_goal - the eval-side twin of the Isaac Lab G1-Reach-*-Replay drift test.

  python3 tools/g1/replay_upper_policy.py --port 18975 --rec $SIM/g1rec/sonic_L1.npz

1) base_goal --pre (default: turn 180 deg, away from the table; the reach policy takes the last part and, with
REACH_KEEP=1, keeps holding), wait for goal_done (max 20 s), 2) settle --settle-s,
3) stream every recorded control row (arm + waist targets) in chunks of 50, 4) print [REPLAY] drift / tilt summary.
Pelvis drift is measured from obs base_pose once per reply (run the runner with UPPER_REC for control-rate data).
"""
import argparse
import math

import msgpack
import numpy as np
from websockets.sync.server import serve

ARM_WAIST = [f"{s}_{j}_joint" for s in ("left", "right") for j in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw",
              "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")] + ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"]


def yaw_of(bp):
    qw, qx, qy, qz = bp[3:7]
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


class Replay:
    def __init__(self, rows, settle_s, pre):
        self.rows, self.settle_s, self.pre = rows, settle_s, pre
        self.state, self.t0, self.i = "goal", None, 0
        self.p0 = self.y0 = None
        self.dmax = self.ymax = self.tilt = 0.0
        self.t_fall = None

    def act(self, obs):
        t, bp = float(obs["t"]), obs["base_pose"]
        tilt = float(obs.get("tilt_deg") or 0.0)
        if self.state == "goal":
            self.state, self.t0 = "reach", t
            return {"base_goal": [self.pre[0], self.pre[1], math.radians(self.pre[2])]}
        if self.state == "reach":
            if not obs.get("goal_done") and t - self.t0 < 20.0:
                return {"joint_names": [], "q": [[] for _ in range(5)]}
            print(f"[REPLAY] goal done={obs.get('goal_done')} err={obs.get('goal_err')} in {t - self.t0:.1f} s", flush=True)
            self.state, self.t0 = "settle", t
        if self.state == "settle":
            if t - self.t0 < self.settle_s:
                return {"joint_names": [], "q": [[] for _ in range(5)]}
            self.state, self.p0, self.y0 = "play", np.array(bp[:2], dtype=float), yaw_of(bp)
            print(f"[REPLAY] start t={t:.2f} goal_done={obs.get('goal_done')} rows={len(self.rows)}", flush=True)
        d = float(np.linalg.norm(np.array(bp[:2], dtype=float) - self.p0))
        dy = abs((yaw_of(bp) - self.y0 + math.pi) % (2 * math.pi) - math.pi)
        self.dmax, self.ymax, self.tilt = max(self.dmax, d), max(self.ymax, dy), max(self.tilt, tilt)
        if obs["step"] % 50 == 0:
            print(f"t={t:6.2f} row {self.i}/{len(self.rows)} drift={d * 100:.2f} cm yaw={math.degrees(dy):.2f} "
                  f"tilt={tilt:.1f} z={obs.get('base_height')}", flush=True)
        if tilt > 45 and self.t_fall is None:
            self.t_fall = t
        if self.i >= len(self.rows) or self.t_fall is not None:
            print(f"[REPLAY] done rows={self.i} drift_max_cm={self.dmax * 100:.2f} drift_end_cm={d * 100:.2f} "
                  f"yaw_max_deg={math.degrees(self.ymax):.2f} tilt_max={self.tilt:.1f} fell={self.t_fall is not None} "
                  f"t_fell={self.t_fall}", flush=True)
            return {"done": True}
        part = self.rows[self.i:self.i + 50]
        self.i += len(part)
        return {"joint_names": ARM_WAIST, "q": part}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=18990)
    ap.add_argument("--rec", required=True)
    ap.add_argument("--settle-s", type=float, default=3.0)
    ap.add_argument("--pre", default="0,0,180", help="first base_goal dx,dy,dyaw_deg")
    a = ap.parse_args()
    d = np.load(a.rec)
    names = [str(n) for n in d["names"]]
    rows = d["tgt"][:, [names.index(n) for n in ARM_WAIST]].astype(float).tolist()

    def handler(ws):
        p = Replay(rows, a.settle_s, [float(v) for v in a.pre.split(",")])
        for msg in ws:
            ws.send(msgpack.packb(p.act(msgpack.unpackb(msg, raw=False)), use_bin_type=True))

    with serve(handler, "0.0.0.0", a.port, max_size=None) as server:
        print(f"replay_upper_policy on :{a.port} rec={a.rec} rows={len(rows)}", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
