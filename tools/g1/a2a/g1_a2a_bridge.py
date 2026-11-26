"""G1 policy server (g1-bmk/0.1) that drives the Unitree G1 with genie_sim's Agent2Act (Opus 5.5 planner).

    run_episode.py  --ws g1-bmk/0.1-->  this bridge  --ws CoRobot msgpack-->  Agent2Act serve_llm.py

Agent2Act already contains everything a G1 needs once it is configured for it
(configs/agent2act/g1_dex1_opus55.json): its urdf_joint motion compiler solves IK on the G1 URDF
(configs/agent2act/g1_dex1_fixed.urdf, generated from the Dex1 USD by make_g1_urdf.py) for both arms and the
waist yaw, and its codec speaks CoRobot. This bridge only translates the two wire formats:

observation (g1-bmk/0.1 -> CoRobot request)
  arm_joint_states   = q of left arm 7 + right arm 7 (Agent2Act joint order)
  waist_joint_states = q of waist yaw, roll, pitch
  gripper_states     = obs gripper {left, right} (0 open .. 1 closed, Dex1 normalised travel)
  end_pose.base_link = FK of {side}_ee_link with Agent2Act's own URDF kinematics (base_link = pelvis),
                       i.e. proprioception, like the G2 simulator's FK end_pose
  images             = head (+ hand_left / hand_right from the wrist cameras) as JPEG; head depth RAW_UINT16 mm;
                       per-frame calibration in the genie_sim camera_calibration format (intrinsics from the
                       interface K, optical_to_frame from cameras[cam].pose_pelvis), one snapshot_id per frame
  prompt             = instruction_en (or instruction with --prompt zh)
action (CoRobot result -> g1-bmk/0.1 action)
  left_arm / right_arm JOINT_ABS rows -> q rows for the 14 arm joints; waist JOINT_ABS rows -> waist q;
  left/right_effector -> gripper rows [l, r] (0..1).
  Agent2Act chunks can be longer than the runner's 50-row limit (complete/abandon holds 1000 steps): rows are
  queued and handed out <= 50 per observation; the planner is called again only when the queue is empty.
errors (planning exhausted, transient backend, invalid action) -> hold the current targets for --hold-steps rows
  and ask again; after --max-errors consecutive errors the bridge sends done (the judge still decides).
  LLM backend errors (HTTP 429/5xx from the Messages bridge, e.g. the usage quota is used up) are different: the
  bridge waits (60 s .. 10 min backoff, up to --backend-wait-s) and re-asks with the same observation, so the
  episode pauses instead of ending (2026-11-25: 9 of 10 episodes ended early on 502s during a quota outage).

Every decision is logged to --log (jsonl): t, step, rows, error, Agent2Act metadata summary, wall time.
Runs with the Agent2Act python (genie_sim container: /usr/bin/python3.12, A2A_SRC=/workspace/source/agent2act/src).
"""
import argparse
import io
import json
import re
import xml.etree.ElementTree as ET
import math
import os
import sys
import time
import uuid

import msgpack
import numpy as np
from PIL import Image
from websockets.sync.client import connect
from websockets.sync.server import serve

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, required=True, help="g1-bmk/0.1 policy port the runner connects to")
ap.add_argument("--a2a", required=True, help="host:port of the Agent2Act CoRobot server")
ap.add_argument("--urdf", required=True)
ap.add_argument("--robot-type", default="g1_dex1")
ap.add_argument("--prompt", default="en", choices=["en", "zh"])
ap.add_argument("--task-name", default="")
ap.add_argument("--log", default="")
ap.add_argument("--max-rows", type=int, default=50, help="runner chunk limit (g1-bmk/0.1)")
ap.add_argument("--hold-steps", type=int, default=15, help="rows held after an Agent2Act error before asking again")
ap.add_argument("--max-errors", type=int, default=8, help="consecutive Agent2Act errors before the bridge sends done")
ap.add_argument("--backend-wait-s", type=float, default=8 * 3600,
                help="LLM backend errors (HTTP 429/5xx, e.g. usage quota used up): keep re-asking the same observation for "
                     "up to this many wall seconds (sim time does not move: the runner waits for the reply); they do not "
                     "count toward --max-errors")
ap.add_argument("--jpeg-quality", type=int, default=95)
ap.add_argument("--limit-tol", type=float, default=0.02,
                help="measured joints at most this far (rad) past a URDF limit are reported at the limit: PhysX lets a "
                     "joint driven into its limit overshoot slightly (2026-11-26: right elbow 2.0950 vs 2.0944), and "
                     "Agent2Act then rejects every motion ('local IK start is outside joint bounds')")
args = ap.parse_args()

sys.path.insert(0, os.environ.get("A2A_SRC", "/workspace/source/agent2act/src"))
from agent2act.adapters.kinematics.urdf import UrdfKinematics  # noqa: E402
from agent2act.domain.models import RobotSpec  # noqa: E402

ARM = {s: [f"{s}_{j}_joint" for j in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
                                      "wrist_roll", "wrist_pitch", "wrist_yaw")] for s in ("left", "right")}
WAIST = ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"]
CAMS = {"head": "head", "left_wrist": "hand_left", "right_wrist": "hand_right"}
SPEC = RobotSpec(robot_type=args.robot_type, left_joints=ARM["left"], right_joints=ARM["right"], dt_s=1 / 30,
                 gripper_bounds=[[0.0, 1.0], [0.0, 1.0]], body_joints=WAIST,
                 body_limits=[[-2.618, 2.618], [-0.52, 0.52], [-0.52, 0.52]], body_speed_limits=[1.0, 1.0, 1.0])
FK = UrdfKinematics(SPEC, {"path": args.urdf, "frame": "base_link", "left_link": "left_ee_link",
                           "right_link": "right_ee_link"})
LIMITS = {j.get("name"): (float(j.find("limit").get("lower")), float(j.find("limit").get("upper")))
          for j in ET.parse(args.urdf).getroot().iter("joint") if j.find("limit") is not None}
LOG = open(args.log, "a", encoding="utf-8") if args.log else None


def log(rec):
    rec = {"wall": round(time.time(), 3), **rec}
    if LOG:
        LOG.write(json.dumps(rec, ensure_ascii=False) + "\n")
        LOG.flush()
    print("[g1a2a] " + json.dumps(rec, ensure_ascii=False)[:400], flush=True)


def quat_wxyz_to_R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def jpeg(img):
    out = io.BytesIO()
    Image.fromarray(img).save(out, "JPEG", quality=args.jpeg_quality)
    return out.getvalue()


CLAMPED = {}


def clamp(name, v):
    lo, hi = LIMITS.get(name, (-math.inf, math.inf))
    if lo - args.limit_tol <= v < lo or hi < v <= hi + args.limit_tol:
        CLAMPED[name] = round(v, 4)
        return min(hi, max(lo, v))
    return v


def to_request(obs, episode_idx):
    CLAMPED.clear()
    idx = {n: i for i, n in enumerate(obs["joint_names"])}
    q = obs["q"]
    arms = [clamp(n, float(q[idx[n]])) for n in ARM["left"] + ARM["right"]]
    waist = [clamp(n, float(q[idx[n]])) for n in WAIST]
    fk = FK.poses(arms, waist)
    end_pose = {"base_link": {f"{s}_arm": {"position": fk[s][:3], "orientation": fk[s][3:]} for s in ("left", "right")}}
    snap = uuid.uuid4().hex
    images = {}
    for cam, key in CAMS.items():
        im = (obs.get("images") or {}).get(cam)
        if not im:
            continue
        h, w = im["shape"][:2]
        arr = np.frombuffer(im["data"], dtype=np.uint8).reshape(h, w, 3)
        item = {"encoding": "JPEG", "image_data": jpeg(arr), "height": h, "width": w, "snapshot_id": snap}
        cm = (obs.get("cameras") or {}).get(cam)
        if cm:
            K = cm["K"]
            p = cm["pose_pelvis"]
            T = np.eye(4)
            T[:3, :3] = quat_wxyz_to_R(p[3:7])
            T[:3, 3] = p[:3]
            item["calibration"] = {
                "available": True, "snapshot_id": snap, "source": "G1 runner camera spec + render-time camera pose (g1-bmk/0.1 cameras)",
                "model": "pinhole", "width": int(cm["width"]), "height": int(cm["height"]),
                "fx": float(K[0][0]), "fy": float(K[1][1]), "cx": float(K[0][2]), "cy": float(K[1][2]),
                "distortion": [0.0] * 8, "frame": "base_link", "units": "m",
                "optical_to_frame": T.tolist(), "optical_to_base_link": T.tolist(),
                "depth_kind": "distance_to_image_plane", "depth_scale_m": 0.001, "rgb_depth_aligned": True,
                "pixel_convention": "u right, v down; intrinsics at source resolution",
                "optical_axes": "+x right, +y down, +z forward",
                "transform_convention": "column vectors: p_base = optical_to_frame @ [x,y,z,1]"}
        images[key] = item
        d = (obs.get("depth") or {}).get(cam)
        if d:
            dh, dw = d["shape"][:2]
            images[key + "_depth"] = {"encoding": "RAW_UINT16", "image_data": bytes(d["data"]), "height": dh,
                                      "width": dw, "snapshot_id": snap}
    prompt = obs.get("instruction_en") if args.prompt == "en" else obs.get("instruction")
    prompt = prompt or obs.get("instruction") or obs.get("instruction_en") or ""
    ts = time.time_ns()
    return {"method": "infer", "params": {
        "timestamps": {"head": ts, "states": ts}, "images": images,
        "states": {"head_joint_states": [], "arm_joint_states": arms, "waist_joint_states": waist,
                   "gripper_states": [float(obs["gripper"]["left"]), float(obs["gripper"]["right"])],
                   "end_pose": end_pose},
        "prompt": prompt, "robot_type": args.robot_type, "ee_type": "dex1",
        "task_name": args.task_name or obs.get("task", ""), "episode_idx": episode_idx, "episode_done": False}}


def to_rows(result):
    la, ra = result["left_arm"], result["right_arm"]
    if la.get("kind") != "JOINT_ABS" or ra.get("kind") != "JOINT_ABS":
        raise ValueError(f"bridge needs JOINT_ABS arm actions, got {la.get('kind')}/{ra.get('kind')}")
    n = len(la["values"])
    waist = (result.get("waist") or {}).get("values") or []
    le, re_ = result.get("left_effector") or [], result.get("right_effector") or []
    rows = []
    for i in range(n):
        q = list(la["values"][i]) + list(ra["values"][i]) + (list(waist[i]) if waist else [])
        g = [le[i][0] if i < len(le) else le[-1][0], re_[i][0] if i < len(re_) else re_[-1][0]]
        rows.append((q, [min(1.0, max(0.0, float(v))) for v in g]))
    names = ARM["left"] + ARM["right"] + (WAIST if waist else [])
    return names, rows


def summary(meta):
    keys = ("decision", "instruction", "status", "mode", "reason", "compiler", "motion_steps", "planner_status",
            "issued_steps", "episode_terminal", "error")
    out = {k: meta[k] for k in keys if k in meta}
    for k, v in list(out.items()):
        if isinstance(v, str) and len(v) > 300:
            out[k] = v[:300]
        elif isinstance(v, (dict, list)):
            out[k] = json.dumps(v, ensure_ascii=False, default=str)[:300]
    return out


BACKEND_ERR = re.compile(r"LLM HTTP status (429|5\d\d)|overloaded|rate.?limit", re.I)


def handler(ws):
    a2a = connect(f"ws://{args.a2a}", max_size=None, open_timeout=60, close_timeout=5, ping_interval=None)
    queue, names, errors, done_after, n_dec = [], None, 0, False, 0
    try:
        for msg in ws:
            obs = msgpack.unpackb(msg, raw=False)
            act = {}
            if not queue and not done_after:
                t0 = time.time()
                req = to_request(obs, 0)
                waited, backoff = 0.0, 60.0
                while True:
                    a2a.send(msgpack.packb(req, use_bin_type=True))
                    resp = msgpack.unpackb(a2a.recv(), raw=False)
                    err = str(resp.get("error") or "") if (resp.get("error") or "result" not in resp) else ""
                    if not BACKEND_ERR.search(err) or waited >= args.backend_wait_s:
                        break
                    log({"backend_wait": round(backoff), "waited_s": round(waited), "t": obs.get("t"), "error": err[:200]})
                    time.sleep(backoff)
                    waited += backoff
                    backoff = min(600.0, backoff * 2)
                n_dec += 1
                rec = {"decision": n_dec, "t": obs.get("t"), "step": obs.get("step"), "wall_s": round(time.time() - t0, 1)}
                if waited:
                    rec["backend_waited_s"] = round(waited)
                if CLAMPED:
                    rec["clamped_to_limit"] = dict(CLAMPED)
                if resp.get("error") or "result" not in resp:
                    errors += 1
                    rec.update(error=str(resp.get("error"))[:500], error_code=resp.get("error_code"), consecutive=errors)
                    log(rec)
                    if errors >= args.max_errors:
                        log({"end": "too_many_errors", "decision": n_dec})
                        ws.send(msgpack.packb({"done": True}, use_bin_type=True))
                        continue
                    queue = [None] * args.hold_steps
                else:
                    errors = 0
                    res = resp["result"]
                    names, rows = to_rows(res)
                    queue = rows
                    done_after = bool(res.get("episode_done"))
                    meta = res.get("agent2act") or {}
                    rec.update(rows=len(rows), waist=bool(res.get("waist")), grippers_end=rows[-1][1] if rows else None,
                               episode_done=done_after, **summary(meta))
                    log(rec)
            if queue:
                part, queue = queue[: args.max_rows], queue[args.max_rows:]
                if part[0] is None:      # hold after an error: empty q rows keep the runner's last targets
                    act = {"joint_names": [], "q": [[] for _ in part]}
                else:
                    act = {"joint_names": names, "q": [r[0] for r in part], "gripper": [r[1] for r in part]}
            if done_after and not queue:
                act["done"] = True
                log({"end": "agent2act_episode_done", "decision": n_dec})
            ws.send(msgpack.packb(act, use_bin_type=True))
    finally:
        try:
            a2a.close()
        except Exception:
            pass
        log({"end": "runner_disconnected", "decisions": n_dec})


with serve(handler, "0.0.0.0", args.port, max_size=None, ping_interval=None) as server:
    log({"start": True, "port": args.port, "a2a": args.a2a, "urdf": args.urdf})
    server.serve_forever()
