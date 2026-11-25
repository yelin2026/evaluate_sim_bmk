"""Policy server that checks the runner's G1 interface (g1-bmk/0.1) end to end.

Connect tools/g1/run_episode.py to it. On every request it checks the obs packet against
configs/g1_interface.yaml (fields, types, image / depth shapes, K, gripper range). It also drives a short
scripted chunk to check the action side:
  decision 0: right elbow +0.3 rad, right gripper closed (1.0), base_vel (0.6, 0, -1.2) (clipped, or ignored in base-fix)
  decision 1..: hold; at decision 2 checks that the elbow moved and the gripper obs > 0.8, then sends done.
Saves the decoded camera images of decision 0 and 2 as stills, plus report.json, in --out.

  python3 tools/g1/interface_probe_server.py --port 18995 --out out/g1_probe &
  python3 tools/g1/run_episode.py --task open_microwave --policy localhost:18995 --cams head,right_wrist --depth --max-s 3
Exit code 0 when every check passed (the server exits after the episode's connection closes).
"""
import argparse
import json
import sys
from pathlib import Path

import msgpack
import numpy as np
import yaml
from websockets.sync.server import serve

ROOT = Path(__file__).resolve().parents[2]
ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=18995)
ap.add_argument("--config", default=str(ROOT / "configs/g1_interface.yaml"))
ap.add_argument("--out", default=str(ROOT / "out/g1_probe"))
ap.add_argument("--rows", type=int, default=10, help="rows per action chunk")
a = ap.parse_args()
CFG = yaml.safe_load(Path(a.config).read_text(encoding="utf-8"))
OUT = Path(a.out)
OUT.mkdir(parents=True, exist_ok=True)
checks, state = [], {"n": 0, "q0": None}


def check(name, ok, detail=""):
    checks.append({"check": name, "ok": bool(ok), "detail": str(detail)})
    print(f"[probe] {'PASS' if ok else 'FAIL'} {name} {detail}", flush=True)


def check_obs(o, n):
    need = ["interface", "t", "step", "task", "level", "instruction", "instruction_en", "joint_names", "q", "dq",
            "base_pose", "base_vel", "imu", "gripper"]
    missing = [k for k in need if k not in o]
    check(f"obs[{n}] has all proprio fields", not missing, f"missing {missing}")
    check(f"obs[{n}] interface version", o.get("interface") == CFG["interface"], o.get("interface"))
    nj = len(o.get("joint_names", []))
    check(f"obs[{n}] q/dq length", len(o.get("q", [])) == nj == len(o.get("dq", [])), nj)
    check(f"obs[{n}] base_pose/base_vel/imu shapes", len(o.get("base_pose", [])) == 7 and len(o.get("base_vel", [])) == 3
          and len(o.get("imu", {}).get("quat", [])) == 4 and len(o.get("imu", {}).get("gyro", [])) == 3)
    g = o.get("gripper", {})
    check(f"obs[{n}] gripper in 0..1", all(0.0 <= g.get(s, -1) <= 1.0 for s in ("left", "right")), g)
    imgs = o.get("images", {})
    for c, im in imgs.items():
        spec = CFG["cameras"][c]
        if "same_as" in spec:
            spec = {**CFG["cameras"][spec["same_as"]], **{k: v for k, v in spec.items() if k != "same_as"}}
        arr = np.frombuffer(im["data"], np.uint8)
        ok = (im.get("encoding") == "raw_rgb8" and im["shape"] == [spec["height"], spec["width"], 3]
              and arr.size == int(np.prod(im["shape"])))
        check(f"obs[{n}] image {c}", ok, f"shape {im['shape']} enc {im.get('encoding')}")
        cam = o.get("cameras", {}).get(c, {})
        check(f"obs[{n}] camera {c} K/pose", cam.get("K") == spec["K"] and len(cam.get("pose_pelvis", [])) == 7,
              cam.get("pose_pelvis"))
        if n in (0, 2) and ok:
            from PIL import Image
            Image.fromarray(arr.reshape(im["shape"])).save(OUT / f"d{n}_{c}_rgb.png")
    for c, d in o.get("depth", {}).items():
        arr = np.frombuffer(d["data"], np.uint16)
        ok = d.get("dtype") == "uint16" and d.get("unit") == "mm" and arr.size == int(np.prod(d["shape"]))
        check(f"obs[{n}] depth {c}", ok, f"shape {d['shape']}, nonzero {(arr > 0).mean():.2f}")


def act(o):
    n = state["n"]
    check_obs(o, n)
    names = o["joint_names"]
    ie = names.index("right_elbow_joint")
    if n == 0:
        state["q0"] = o["q"][ie]
        state["names"] = names
    target = state["q0"] + 0.3
    out = {"joint_names": ["right_elbow_joint"], "q": [[target]] * a.rows, "gripper": [[0.0, 1.0]],
           "base_vel": [[0.6, 0.0, -1.2]]}
    if n == 2:
        moved = o["q"][ie] - state["q0"]
        check("action: right elbow followed q", abs(moved - 0.3) < 0.05, f"moved {moved:+.3f} rad")
        check("action: gripper command -> obs", o["gripper"]["right"] > 0.8 and o["gripper"]["left"] < 0.2, o["gripper"])
        check("chunk length = max rows (step counter)", o["step"] == 2 * a.rows, f"step {o['step']}")
        out["done"] = True
    state["n"] += 1
    return out


def handler(ws):
    try:
        for msg in ws:
            ws.send(msgpack.packb(act(msgpack.unpackb(msg, raw=False)), use_bin_type=True))
    finally:
        ok = state["n"] >= 3 and all(c["ok"] for c in checks)
        (OUT / "report.json").write_text(json.dumps({"ok": ok, "decisions": state["n"], "checks": checks},
                                                    ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"[probe] {'ALL PASS' if ok else 'SOME CHECKS FAILED'} ({state['n']} decisions) -> {OUT}", flush=True)
        srv.shutdown()


with serve(handler, "0.0.0.0", a.port, max_size=None) as srv:
    srv.serve_forever()
sys.exit(0 if json.loads((OUT / "report.json").read_text())["ok"] else 1)
