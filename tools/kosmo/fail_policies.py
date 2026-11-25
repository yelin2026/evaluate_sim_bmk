"""Deliberately failing G1 policies for checking the judge's failure tags (BMK7 test validation, item 1).

Speaks the tools/g1/run_episode.py websocket protocol (g1-bmk/0.1, msgpack). Modes:
  hold   arms hold their start pose for the whole episode (like --policy none, but through the policy link)
         -> K01: timeout, never_touched; K03: timeout, nothing picked
  flail  big sinusoidal sweeps of both arms + waist yaw (no aim) -> contacts with whatever is in reach:
         expected others_disturbed / microwave_moved / knock-over style tags, or never_touched if nothing is in reach
  done   sends {"done": true} on the first decision -> episode ends at once (end_reason from the policy)

  python3 tools/kosmo/fail_policies.py --mode flail --port 18950 &
  python3 tools/g1/run_episode.py --task open_microwave --level L0 --policy localhost:18950
The server exits when the runner closes the connection.
"""
import argparse
import math

import msgpack
from websockets.sync.server import serve

ap = argparse.ArgumentParser()
ap.add_argument("--mode", choices=["hold", "flail", "done"], required=True)
ap.add_argument("--port", type=int, default=18950)
ap.add_argument("--rows", type=int, default=15, help="control rows per chunk")
ap.add_argument("--hz", type=float, default=30.0, help="runner control rate (rows per second)")
a = ap.parse_args()
S = {"n": 0, "q0": None}

# flail: (joint, amplitude rad, period s, phase); centred on the start pose, clipped by the runner's limits
FLAIL = [("right_shoulder_pitch_joint", 1.0, 3.0, 0.0), ("right_shoulder_roll_joint", 0.6, 4.1, 1.0),
         ("right_elbow_joint", 0.8, 2.3, 0.5), ("left_shoulder_pitch_joint", 1.0, 3.4, 2.0),
         ("left_shoulder_roll_joint", 0.6, 3.7, 0.3), ("left_elbow_joint", 0.8, 2.9, 1.5),
         ("waist_yaw_joint", 0.6, 5.0, 0.0)]


def act(o):
    names = o["joint_names"]
    if S["q0"] is None:
        S["q0"] = dict(zip(names, o["q"]))
    n = S["n"]
    S["n"] += 1
    if a.mode == "done":
        return {"done": True}
    if a.mode == "hold":
        js = [j for j in names if "hand" not in j]
        return {"joint_names": js, "q": [[S["q0"][j] for j in js]] * a.rows}
    js = [j for j, *_ in FLAIL if j in S["q0"]]
    rows = []
    for k in range(a.rows):
        t = (n * a.rows + k) / a.hz
        ramp = min(1.0, t / 2.0)
        rows.append([S["q0"][j] + ramp * amp * math.sin(2 * math.pi * t / per + ph)
                     for j, amp, per, ph in FLAIL if j in S["q0"]])
    return {"joint_names": js, "q": rows, "gripper": [[1.0 if (n // 4) % 2 else 0.0] * 2]}


def handler(ws):
    try:
        for msg in ws:
            ws.send(msgpack.packb(act(msgpack.unpackb(msg, raw=False)), use_bin_type=True))
    finally:
        print(f"[fail_policies] {a.mode}: {S['n']} decisions", flush=True)
        srv.shutdown()


with serve(handler, "0.0.0.0", a.port, max_size=None) as srv:
    srv.serve_forever()
