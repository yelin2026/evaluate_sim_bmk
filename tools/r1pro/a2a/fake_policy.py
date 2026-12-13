"""A scripted r1pro-bmk/0.1 policy: no model, no Agent2Act — it exercises the runner, the robot build and the judge.

It replies with a fixed script (open both hands, lift both arms, close both hands, bend the torso, drive the base),
and prints what each observation holds, so a smoke run shows whether the two-hand build, the cameras and the
closure read-back actually work:

    python3 tools/r1pro/a2a/fake_policy.py --port 18941 --script wave
    BMK_OUT=... python3 tools/r1pro/run_episode.py --task <t> --scene <usd> --policy 127.0.0.1:18941 \
        --robot-usd .../r1pro_wuji_dual.usda --hand-cfg configs/r1pro_dual_wuji.json --cams head,right_wrist
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import msgpack
from websockets.sync.server import serve

sys.path.insert(0, str(Path(__file__).resolve().parent))
import r1pro as R  # noqa: E402

JOINTS = R.ARM["left"] + R.ARM["right"] + R.TORSO


def rows(q0, n, **sets):
    """n copies of the start row with the named joints ramped to their target"""
    out = []
    for i in range(n):
        f = (i + 1) / n
        r = list(q0)
        for j, tgt in sets.items():
            k = JOINTS.index(j)
            r[k] = q0[k] + f * (tgt - q0[k])
        out.append(r)
    return out


SCRIPTS = {
    # (label, hand closure, joint targets, base target or None)
    "wave": [("open hands", 0.0, {}, None),
             ("lift both arms", 0.0, {"left_arm_joint2": -0.6, "right_arm_joint2": -0.6}, None),
             ("close hands", 1.0, {}, None),
             ("bend the torso", 1.0, {"torso_joint1": 0.7, "torso_joint2": -1.4, "torso_joint3": -0.9}, None),
             ("open hands", 0.0, {}, None)],
    "base": [("open hands", 0.0, {}, None),
             ("forward 0.4 m", 0.0, {}, (0.4, 0.0, 0.0)),
             ("turn 45 deg", 0.0, {}, (0.0, 0.0, 45.0)),
             ("back 0.4 m", 0.0, {}, (-0.4, 0.0, 0.0))],
    "still": [("hold", 0.0, {}, None)],
}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--script", default="wave", choices=sorted(SCRIPTS))
    ap.add_argument("--chunk", type=int, default=45, help="rows per step (45 = 1.5 s at 30 Hz)")
    ap.add_argument("--grasp", default="power")
    a = ap.parse_args(argv)
    steps = SCRIPTS[a.script]

    def handler(ws):
        i = 0
        for raw in ws:
            obs = msgpack.unpackb(raw, raw=False)
            if i == 0:
                print(f"[fake] obs keys: {sorted(obs)}", flush=True)
                print(f"[fake] joints {len(obs['joint_names'])}, ee_pose {sorted(obs.get('ee_pose') or {})}, "
                      f"hand {obs.get('hand')}, images {sorted((obs.get('images') or {}))}, "
                      f"cameras {json.dumps({c: {k: v for k, v in d.items() if k != 'K'} for c, d in (obs.get('cameras') or {}).items()})}",
                      flush=True)
            if i >= len(steps):
                ws.send(msgpack.packb({"done": True}, use_bin_type=True))
                print("[fake] done", flush=True)
                continue
            label, closure, sets, base = steps[i]
            q0 = [obs["q"][obs["joint_names"].index(j)] for j in JOINTS]
            act = {"joint_names": JOINTS, "q": rows(q0, a.chunk, **sets),
                   "hand": [{"left": closure, "right": closure}] * a.chunk, "grasp_type": a.grasp}
            if base:
                bp = obs["base_pose"]
                import math
                c, s = math.cos(math.radians(bp[2])), math.sin(math.radians(bp[2]))
                act["base"] = [[bp[0] + c * base[0] - s * base[1], bp[1] + s * base[0] + c * base[1], bp[2] + base[2]]]
            print(f"[fake] step {i} {label}: hand {closure}, base {act.get('base')}, "
                  f"measured hand {obs.get('hand')}, ee {obs.get('ee_pose')}", flush=True)
            ws.send(msgpack.packb(act, use_bin_type=True))
            i += 1

    print(f"[fake] listening on {a.port}, script {a.script} ({len(steps)} steps)", flush=True)
    with serve(handler, "0.0.0.0", a.port, max_size=256 * 1024 * 1024) as srv:
        srv.serve_forever()


if __name__ == "__main__":
    main()
