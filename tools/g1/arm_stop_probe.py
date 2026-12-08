"""Probe client for the runner's ARM_CONTACT_STOP (run_episode.py): squat, then push the right palm into the furniture
in front of the stance and measure the pelvis drift.

  python3 tools/g1/arm_stop_probe.py --port 23360 --squat 0.567 --push-z 0.20 --out probe.json

Sequence (all palm targets in the pelvis frame, runner "ee" rows with ee_duration_s, fingers forward):
  squat (base_height, 4 s, skipped with --squat 0) -> raise to [0.22, Y, push_z + 0.10] (1.5 s) -> back to
  [0.20, Y, push_z] (1.0 s) -> push to [push_x, Y, push_z] (2.0 s) -> hold 2 s -> "arm_release": "right" and the
  palm back to [0.20, -0.20, push_z] (1.5 s) -> settle 1.5 s -> done.
Prints one [PROBE] JSON line: drift_push (max pelvis xy displacement from the pose before the raise, until the
release), drift_end, yaw_deg, arm_blocked (obs), squat height.
"""
import argparse
import json
import math

import msgpack
from websockets.sync.server import serve


def yaw_of(bp):
    qw, qx, qy, qz = bp[3:7]
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


class Probe:
    def __init__(self, a):
        self.a = a
        self.i, self.t_ph = -1, None
        self.ref, self.d, self.yaw, self.blocked, self.d_push = None, 0.0, 0.0, None, None
        y, z = a.y, a.push_z
        P = lambda x, yy, zz: [[x, yy, zz, 1.0, 0.0, 0.0, 0.0]]   # noqa: E731
        self.phases = []
        if a.squat > 0:
            self.phases.append(("squat", {"base_height": a.squat}, 4.0))
        if a.enable_by_action:          # runner started without ARM_CONTACT_STOP: switch it on by the action field
            self.phases.insert(0, ("enable", {"arm_contact_stop": True}, 0.1))
        self.phases += [("raise", {"ee": {"right": P(0.22, y, z + 0.10)}, "ee_duration_s": 1.5}, 0.3),
                        ("back", {"ee": {"right": P(0.20, y, z)}, "ee_duration_s": 1.0}, 0.3),
                        ("push", {"ee": {"right": P(a.push_x, y, z)}, "ee_duration_s": 2.0}, 0.3),
                        ("hold", {}, 2.0),
                        ("release", {"arm_release": "right", "ee": {"right": P(0.20, -0.20, z)}, "ee_duration_s": 1.5}, 0.3),
                        ("settle", {}, 1.5)]

    def act(self, obs):
        t = float(obs["t"])
        bp = obs["base_pose"]
        ab = (obs.get("arm_blocked") or {}).get("right")
        if ab and self.blocked is None:
            self.blocked = ab
        if self.ref is not None:
            d = math.hypot(bp[0] - self.ref[0], bp[1] - self.ref[1])
            self.d = max(self.d, d)
            self.yaw = max(self.yaw, abs(math.degrees(yaw_of(bp) - self.ref[2])))
        if obs["step"] % 25 == 0:
            print(f"t={t:6.2f} phase={self.phases[self.i][0] if self.i >= 0 else '-'} z={obs.get('base_height')} "
                  f"drift={self.d:.3f} blocked={ab}", flush=True)
        if self.i >= 0 and t - self.t_ph < self.phases[self.i][2]:
            return {}
        self.i += 1
        if self.i < len(self.phases) and self.phases[self.i][0] == "raise":
            self.ref = (bp[0], bp[1], yaw_of(bp))
        if self.i < len(self.phases) and self.phases[self.i][0] == "release":
            self.d_push = self.d
        if self.i >= len(self.phases):
            end = math.hypot(bp[0] - self.ref[0], bp[1] - self.ref[1]) if self.ref else None
            print("[PROBE] " + json.dumps(dict(squat=self.a.squat, push_x=self.a.push_x, push_z=self.a.push_z,
                                                pelvis_z=obs.get("base_height"), drift_push=round(self.d_push or 0, 3),
                                                drift_all=round(self.d, 3), drift_end=round(end or 0, 3),
                                                yaw_deg=round(self.yaw, 1), arm_blocked=self.blocked,
                                                tilt=obs.get("tilt_deg"))), flush=True)
            return {"done": True}
        self.t_ph = t
        return dict(self.phases[self.i][1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=23360)
    ap.add_argument("--squat", type=float, default=0.567, help="pelvis height (base_height); 0 = stay standing")
    ap.add_argument("--push-x", type=float, default=0.50)
    ap.add_argument("--push-z", type=float, default=0.20, help="palm height over the pelvis during the push")
    ap.add_argument("--y", type=float, default=-0.18)
    ap.add_argument("--enable-by-action", action="store_true", help='send "arm_contact_stop": true first')
    a = ap.parse_args()

    def handler(ws):
        p = Probe(a)
        for msg in ws:
            ws.send(msgpack.packb(p.act(msgpack.unpackb(msg, raw=False)), use_bin_type=True))

    with serve(handler, "0.0.0.0", a.port, max_size=None) as server:
        print(f"arm_stop_probe on :{a.port}", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
