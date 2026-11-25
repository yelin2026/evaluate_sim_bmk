"""Check that the Agent2Act G1 URDF (configs/agent2act/g1_dex1_fixed.urdf) matches the simulator.

Policy server for tools/g1/run_episode.py --truth: moves both arms and the waist through a few poses and compares,
after each move, the URDF FK of {side}_hand_base_link (in base_link = pelvis) with the simulator's hand pose
(obs truth.hands, world -> pelvis frame via obs base_pose). Also checks the camera pose of the head against
nothing (only printed). Writes a JSON report and prints PASS/FAIL (position < 15 mm, rotation < 3 deg; arms sag
under gravity, so a few mm are expected).
  python3.12 fk_check_server.py --port 18985 --urdf configs/agent2act/g1_dex1_fixed.urdf --out report.json
"""
import argparse
import json
import math
import os
import sys

import msgpack
import numpy as np
from websockets.sync.server import serve

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, required=True)
ap.add_argument("--urdf", required=True)
ap.add_argument("--out", required=True)
args = ap.parse_args()
sys.path.insert(0, os.environ.get("A2A_SRC", "/workspace/source/agent2act/src"))
from agent2act.adapters.kinematics.urdf import UrdfKinematics  # noqa: E402
from agent2act.domain.models import RobotSpec  # noqa: E402

ARM = {s: [f"{s}_{j}_joint" for j in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
                                      "wrist_roll", "wrist_pitch", "wrist_yaw")] for s in ("left", "right")}
WAIST = ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"]
SPEC = RobotSpec(robot_type="g1_dex1", left_joints=ARM["left"], right_joints=ARM["right"], dt_s=1 / 30,
                 gripper_bounds=[[0, 1], [0, 1]], body_joints=WAIST,
                 body_limits=[[-2.618, 2.618], [-0.52, 0.52], [-0.52, 0.52]], body_speed_limits=[1, 1, 1])
FK = UrdfKinematics(SPEC, {"path": args.urdf, "frame": "base_link", "left_link": "left_hand_base_link",
                           "right_link": "right_hand_base_link"})
POSES = [  # (waist yaw, roll, pitch), left arm, right arm
    ([0, 0, 0], [0.15, 0.1, 0, 1.4, 0, 0, 0], [0.15, -0.1, 0, 1.4, 0, 0, 0]),
    ([0.4, 0, 0.2], [-0.6, 0.3, 0.2, 0.8, 0.3, -0.4, 0.2], [-0.8, -0.3, -0.3, 0.5, -0.5, 0.3, -0.3]),
    ([-0.5, 0.1, 0.3], [-1.0, 0.5, -0.4, 0.2, 1.0, 0.6, -0.6], [-0.3, -0.6, 0.6, 1.2, 0.8, -0.8, 0.9]),
]


def R_wxyz(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_xyzw(q):
    x, y, z, w = q
    return R_wxyz([w, x, y, z])


def handler(ws):
    report, k, phase = [], 0, 0
    for msg in ws:
        obs = msgpack.unpackb(msg, raw=False)
        idx = {n: i for i, n in enumerate(obs["joint_names"])}
        q = obs["q"]
        if phase > 0:       # compare after the previous move settled
            arms = [q[idx[n]] for n in ARM["left"] + ARM["right"]]
            waist = [q[idx[n]] for n in WAIST]
            fk = FK.poses(arms, waist)
            bp = obs["base_pose"]
            Rb, pb = R_wxyz(bp[3:7]), np.array(bp[:3])
            row = {"pose": k - 1, "t": obs["t"]}
            for s in ("left", "right"):
                h = obs["truth"]["hands"][s]
                p_sim = Rb.T @ (np.array(h[:3]) - pb)
                R_sim = Rb.T @ R_wxyz(h[3:7])
                p_fk, R_fk = np.array(fk[s][:3]), R_xyzw(fk[s][3:])
                ang = math.degrees(math.acos(max(-1, min(1, (np.trace(R_fk.T @ R_sim) - 1) / 2))))
                row[s] = {"pos_err_mm": round(float(np.linalg.norm(p_fk - p_sim)) * 1000, 1), "rot_err_deg": round(ang, 2),
                          "fk": [round(float(v), 4) for v in p_fk], "sim": [round(float(v), 4) for v in p_sim]}
            report.append(row)
            print(json.dumps(row), flush=True)
        if k >= len(POSES):
            ok = all(r[s]["pos_err_mm"] < 15 and r[s]["rot_err_deg"] < 3 for r in report for s in ("left", "right"))
            json.dump({"pass": ok, "rows": report}, open(args.out, "w"), indent=1)
            print("PASS" if ok else "FAIL", flush=True)
            ws.send(msgpack.packb({"done": True}, use_bin_type=True))
            continue
        w, la, ra = POSES[k]
        names = WAIST + ARM["left"] + ARM["right"]
        cur = np.array([q[idx[n]] for n in names])
        tgt = np.array(w + la + ra, dtype=float)
        rows = [list(cur + (tgt - cur) * min(1.0, (i + 1) / 40)) for i in range(50)]
        ws.send(msgpack.packb({"joint_names": names, "q": rows}, use_bin_type=True))
        k += 1
        phase = 1


with serve(handler, "0.0.0.0", args.port, max_size=None) as s:
    s.serve_forever()
