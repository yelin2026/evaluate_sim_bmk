"""R1 Pro policy server (r1pro-bmk/0.1) that drives the Galaxea R1 Pro + two Wuji Hand 2.2 hands with Agent2Act.

    tools/r1pro/run_episode.py  --ws r1pro-bmk/0.1-->  this bridge  --ws CoRobot msgpack-->  Agent2Act (serve_llm.py)

Same shape as the G1 bridge (Agent2FootAct agent2footact.bridge), with the two differences a wheeled dual-arm robot
brings: the base is holonomic and commanded in absolute world poses, and each arm ends in a 20-joint hand that the
runner drives from one closure number.

observation (r1pro-bmk/0.1 -> CoRobot request)
  arm_joint_states   = left arm 7 + right arm 7 (Agent2Act joint order)
  waist_joint_states = torso_joint1..4 (Agent2Act's "body": knee, hip, waist pitch, waist yaw)
  gripper_states     = [left, right] hand closure, 0 open .. 1 closed (obs hand, else from the index MCP joint)
  end_pose.base_link = FK of {side}_ee_link (the Wuji TCPs) with Agent2Act's own URDF kinematics
  images             = head / wrist JPEG + per-frame calibration; head depth RAW_UINT16 mm
  base               = base_odom / base_goal_err / base_goal_done, so the planner can see where the base went
  prompt             = instruction_en (--prompt zh for the Chinese one)
action (CoRobot result -> r1pro-bmk/0.1 action)
  left_arm / right_arm / waist JOINT_ABS rows -> q rows (arm and torso joint targets)
  left_effector / right_effector              -> hand rows {left, right} with the grasp type (--grasp)
  wheels POSE_DELTA [forward_m, left_m, yaw_rad], relative to the base pose when the chunk starts
                                              -> one absolute world base target [x, y, yaw_deg]; the runner drives
                                                 there rate limited, the bridge holds the arms until it arrives
                                                 (--base-wait-s) before asking the planner again
  Arm and torso targets are rate limited (--arm-max-speed rad/s) by inserting interpolated rows, and kept
  --arm-limit-margin rad inside the URDF limits.
errors (planning exhausted, invalid action) -> hold for --hold-steps rows and ask again; --max-errors in a row ->
  done. LLM backend errors (HTTP 429/5xx) -> wait (60 s .. 10 min backoff, up to --backend-wait-s) and re-ask the
  same observation; the runner waits, sim time does not move.

Every decision is logged to --log (jsonl). Runs with the Agent2Act python (genie_sim container /usr/bin/python3.12),
PYTHONPATH = <agent2act>/src (or A2A_SRC).
"""
from __future__ import annotations

import argparse
import io
import json
import math
import os
import re
import sys
import time
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

# msgpack / websockets / Pillow only exist in the Agent2Act python; the conversions below are importable without
# them (tests/test_r1pro_a2a.py runs offline), so they are imported where they are used.
sys.path.insert(0, str(Path(__file__).resolve().parent))
import r1pro as R  # noqa: E402
import torso as TB  # noqa: E402
from arm_rate import keep_off_limits, limit_rows  # noqa: E402
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tracks"))
import a2a_arc as ARC  # noqa: E402

BACKEND_ERR = re.compile(r"LLM HTTP status (429|5\d\d)|overloaded|rate.?limit", re.I)
INTERFACE = "r1pro-bmk/0.1"


def parse_args(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, required=True, help="r1pro-bmk/0.1 policy port the runner connects to")
    ap.add_argument("--a2a", required=True, help="host:port of the Agent2Act CoRobot server")
    ap.add_argument("--urdf", default=str(R.URDF), help="kinematics URDF with the two ee links (make_r1pro_urdf.py)")
    ap.add_argument("--robot-type", default="r1pro_wuji")
    ap.add_argument("--control-hz", type=float, default=30.0, help="runner control rate = Agent2Act 1/dt_s")
    ap.add_argument("--grasp", default="power", choices=sorted(R.TCP_XYZ),
                    help="hand preset the closure interpolates towards (power = whole hand, pinch = thumb + index)")
    ap.add_argument("--prompt", default="en", choices=["en", "zh"])
    ap.add_argument("--task-name", default="")
    ap.add_argument("--log", default="")
    ap.add_argument("--max-rows", type=int, default=50, help="rows handed to the runner per observation")
    ap.add_argument("--hold-steps", type=int, default=15, help="rows held after an Agent2Act error")
    ap.add_argument("--max-errors", type=int, default=8)
    ap.add_argument("--backend-wait-s", type=float, default=8 * 3600)
    ap.add_argument("--arm-max-speed", type=float, default=1.5,
                    help="max arm / torso target speed, rad/s (0 = off); applied by interpolating rows")
    ap.add_argument("--arm-limit-margin", type=float, default=0.05,
                    help="arm joint targets are kept this far (rad) inside the URDF limits (0 = off)")
    ap.add_argument("--arc-rows", type=int, default=10,
                    help="rows per reply while an arc (a2a_arc.py) is played: between them the arm and the gripper are checked")
    ap.add_argument("--base-wait-s", type=float, default=15.0,
                    help="after a base target, hold until it is reached or this many sim seconds")
    ap.add_argument("--base-wait-rows", type=int, default=5, help="rows per hold reply while waiting for the base")
    ap.add_argument("--torso-ready", default="", choices=["", *R.TORSO_POSES],
                    help="bend the torso to this posture (r1pro.py TORSO_POSES) before the first decision (default: start as the "
                         "task does; the model bends with the torso field, torso.py)")
    ap.add_argument("--base-stall-s", type=float, default=1.0,
                    help="base moved less than 5 mm / 0.5 deg for this long before the goal: blocked by something. Stop "
                         "waiting, hold the base where it is and tell the planner (state base_blocked)")
    ap.add_argument("--carry-v", type=float, default=0.2, help="base speed (m/s) while a gripper is closed")
    ap.add_argument("--carry-w", type=float, default=25.0, help="base turn rate (deg/s) while a gripper is closed")
    ap.add_argument("--arm-stall-rad", type=float, default=0.01,
                    help="an arm joint this far from its target after the rows were played: the arm presses against something, "
                         "tell the planner (state arm_blocked). 12-16, 250 decisions: free arm 95 % < 0.0001, carrying max 0.012, "
                         "pressing with > 100 N median 0.016 (0.12 missed a gripper pushed onto the handbag with 370 N)")
    ap.add_argument("--base-tol-m", type=float, default=0.05)
    ap.add_argument("--base-tol-deg", type=float, default=5.0)
    ap.add_argument("--jpeg-quality", type=int, default=95)
    ap.add_argument("--limit-tol", type=float, default=0.02,
                    help="measured joints at most this far (rad) past a URDF limit are reported at the limit "
                         "(PhysX overshoot; Agent2Act rejects an IK start outside the bounds)")
    return ap.parse_args(argv)


def quat_wxyz_to_R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def compose(pose, delta):
    """world [x, y, yaw_deg] + body-frame [forward_m, left_m, yaw_rad] -> world [x, y, yaw_deg]"""
    x, y, yaw_deg = pose
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return [x + c * delta[0] - s * delta[1], y + s * delta[0] + c * delta[1],
            yaw_deg + math.degrees(delta[2])]


def relative(pose, target):
    """target seen from pose: [forward_m, left_m, yaw_rad]"""
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    c, s = math.cos(math.radians(pose[2])), math.sin(math.radians(pose[2]))
    dyaw = (target[2] - pose[2] + 180.0) % 360.0 - 180.0
    return [c * dx + s * dy, -s * dx + c * dy, math.radians(dyaw)]


class Bridge:
    def __init__(self, args):
        self.args = args
        sys.path.insert(0, os.environ.get("A2A_SRC", "/workspace/source/agent2act/src"))
        from agent2act.adapters.kinematics.urdf import UrdfKinematics

        self.spec = R.robot_spec(args.robot_type, 1.0 / args.control_hz)
        self.fk = UrdfKinematics(self.spec, {"path": args.urdf, "frame": "base_link",
                                             "left_link": R.EE_LINK["left"], "right_link": R.EE_LINK["right"]})
        self.limits = {j.get("name"): (float(j.find("limit").get("lower")), float(j.find("limit").get("upper")))
                       for j in ET.parse(args.urdf).getroot().iter("joint") if j.find("limit") is not None}
        m = args.arm_limit_margin          # measured arm joints inside the margin are reported at the IK's own limit
        self.ik_limits = {n: (lo + m, hi - m) if n in R.ARM["left"] + R.ARM["right"] else (lo, hi)
                          for n, (lo, hi) in self.limits.items()}
        self.logf = open(args.log, "a", encoding="utf-8") if args.log else None
        self.clamped = {}

    def log(self, rec):
        rec = {"wall": round(time.time(), 3), **rec}
        if self.logf:
            self.logf.write(json.dumps(rec, ensure_ascii=False) + "\n")
            self.logf.flush()
        print("[r1pro-a2a] " + json.dumps(rec, ensure_ascii=False)[:400], flush=True)

    def clamp(self, name, v):
        lo, hi = self.ik_limits.get(name, (-math.inf, math.inf))
        raw = self.limits.get(name, (lo, hi))
        tol = self.args.limit_tol + max(lo - raw[0], 0.0)
        if lo - tol <= v < lo or hi < v <= hi + tol:
            self.clamped[name] = round(v, 4)
            return min(hi, max(lo, v))
        return v

    def jpeg(self, img):
        from PIL import Image
        out = io.BytesIO()
        Image.fromarray(img).save(out, "JPEG", quality=self.args.jpeg_quality)
        return out.getvalue()

    @staticmethod
    def closure(obs, side):
        """measured hand closure 0..1: the runner's `hand`, else the index MCP joint between the presets"""
        h = obs.get("hand")
        if isinstance(h, dict) and side in h:
            return float(h[side])
        if isinstance(h, (int, float)):
            return float(h)
        return 0.0

    def to_request(self, obs, base_state, episode_idx=0):
        self.clamped.clear()
        idx = {n: i for i, n in enumerate(obs["joint_names"])}
        q = obs["q"]
        arms = [self.clamp(n, float(q[idx[n]])) for n in R.ARM["left"] + R.ARM["right"]]
        torso = [self.clamp(n, float(q[idx[n]])) for n in R.TORSO if n in idx]
        fk = self.fk.poses(arms, torso)
        end_pose = {"base_link": {f"{s}_arm": {"position": fk[s][:3], "orientation": fk[s][3:]}
                                  for s in R.SIDES}}
        snap = uuid.uuid4().hex
        images = {}
        for cam, key in R.CAMS.items():
            im = (obs.get("images") or {}).get(cam)
            if not im:
                continue
            h, w = im["shape"][:2]
            arr = np.frombuffer(im["data"], dtype=np.uint8).reshape(h, w, 3)
            item = {"encoding": "JPEG", "image_data": self.jpeg(arr), "height": h, "width": w, "snapshot_id": snap}
            cm = (obs.get("cameras") or {}).get(cam)
            if cm:
                K, p = cm["K"], cm["pose_base"]
                T = np.eye(4)
                T[:3, :3] = quat_wxyz_to_R(p[3:7])
                T[:3, 3] = p[:3]
                item["calibration"] = {
                    "available": True, "snapshot_id": snap,
                    "source": "R1 Pro runner camera spec + render-time camera pose (r1pro-bmk/0.1 cameras)",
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
        prompt = obs.get("instruction_en") if self.args.prompt == "en" else obs.get("instruction")
        prompt = prompt or obs.get("instruction") or obs.get("instruction_en") or ""
        states = {"head_joint_states": [], "arm_joint_states": arms, "waist_joint_states": torso,
                  "gripper_states": [self.closure(obs, "left"), self.closure(obs, "right")],
                  "end_pose": end_pose}
        states.update(base_state)
        if len(torso) == len(R.TORSO):
            states["torso_posture"] = [round(v, 3) for v in TB.measured(torso)]     # [lower_m, lean_rad] (torso.py)
        ts = time.time_ns()
        return {"method": "infer", "params": {
            "timestamps": {"head": ts, "states": ts}, "images": images, "states": states,
            "prompt": prompt, "robot_type": self.args.robot_type, "ee_type": "r1pro_gripper" if self.args.grasp == "gripper" else "wuji_hand2_2",
            "task_name": self.args.task_name or obs.get("task", ""), "episode_idx": episode_idx,
            "episode_done": False}}

    @staticmethod
    def to_rows(result):
        """CoRobot result -> (joint names, [(q row, [left closure, right closure])])"""
        la, ra = result["left_arm"], result["right_arm"]
        if la.get("kind") != "JOINT_ABS" or ra.get("kind") != "JOINT_ABS":
            raise ValueError(f"bridge needs JOINT_ABS arm actions, got {la.get('kind')}/{ra.get('kind')}")
        n = len(la["values"])
        torso = (result.get("waist") or {}).get("values") or []
        le, re_ = result.get("left_effector") or [], result.get("right_effector") or []
        rows = []
        for i in range(n):
            q = list(la["values"][i]) + list(ra["values"][i]) + (list(torso[i]) if torso else [])
            g = [le[i][0] if i < len(le) else (le[-1][0] if le else 0.0),
                 re_[i][0] if i < len(re_) else (re_[-1][0] if re_ else 0.0)]
            rows.append((q, [min(1.0, max(0.0, float(v))) for v in g]))
        names = R.ARM["left"] + R.ARM["right"] + (R.TORSO if torso else [])
        return names, rows

    @staticmethod
    def wheels_to_base_goal(result, base_pose):
        """wheels POSE_DELTA (body frame, relative to the chunk start) -> absolute world [x, y, yaw_deg]"""
        w = result.get("wheels")
        if not w or w.get("kind") != "POSE_DELTA" or not w.get("values"):
            return None
        return compose(base_pose, [float(v) for v in w["values"][-1]])

    def base_states(self, obs, goal, start, blocked=False):
        """CoRobot states that tell the planner where the base is (Agent2Act passes list states to the model)"""
        pose = list(obs.get("base_pose") or [0.0, 0.0, 0.0])
        st = {"base_odom": [round(v, 4) for v in relative(start, pose)] if start else [0.0, 0.0, 0.0]}
        if goal:
            err = relative(pose, goal)
            st["base_goal_err"] = [round(v, 4) for v in err]
            st["base_goal_done"] = [1 if self.arrived(err) else 0]
            st["base_blocked"] = [1 if blocked else 0]      # 1 = the last base_move was stopped by an obstacle
        return st

    @staticmethod
    def next_base(path, n):
        """(n rows of the paced path, the rest)"""
        rows = [[round(v, 5) for v in p] for p in path[:n]]
        return rows + [rows[-1]] * (n - len(rows)), path[n:]

    @staticmethod
    def carry_path(start, goal, v, w, hz):
        """world [x, y, yaw_deg] targets, one per row, at v m/s and w deg/s: the runner alone turns at up to 90 deg/s, which
        throws a held object out of the gripper"""
        dyaw = (goal[2] - start[2] + 180.0) % 360.0 - 180.0
        n = max(1, math.ceil(max(math.hypot(goal[0] - start[0], goal[1] - start[1]) / v, abs(dyaw) / w) * hz))
        return [[start[0] + (goal[0] - start[0]) * i / n, start[1] + (goal[1] - start[1]) * i / n,
                 start[2] + dyaw * i / n] for i in range(1, n)] + [list(goal)]

    @staticmethod
    def arm_lag(obs, last_cmd):
        """[left, right] largest |target - measured| arm joint angle (rad) once the issued rows have been played"""
        idx = {n: i for i, n in enumerate(obs["joint_names"])}
        return [max((abs(last_cmd[n] - float(obs["q"][idx[n]])) for n in R.ARM[s] if n in idx and n in last_cmd),
                    default=0.0) for s in R.SIDES]

    def arrived(self, err):
        return math.hypot(err[0], err[1]) <= self.args.base_tol_m and \
            abs(math.degrees(err[2])) <= self.args.base_tol_deg

    def check_rate(self, obs):
        """None if obs t / step matches --control-hz (or cannot be told yet), else an error string"""
        t, step = obs.get("t"), obs.get("step")
        if not t or not step or step < 10:
            return None
        hz = step / t
        if abs(hz - self.args.control_hz) > 0.02 * self.args.control_hz:
            return (f"runner runs at {hz:.2f} Hz (step {step} at t {t}), bridge / Agent2Act configured for "
                    f"{self.args.control_hz} Hz")
        return None

    def handler(self, ws):
        import msgpack
        from websockets.sync.client import connect

        a = self.args
        a2a = connect(f"ws://{a.a2a}", max_size=None, open_timeout=60, close_timeout=5, ping_interval=None)
        queue, names, errors, done_after, n_dec = [], None, 0, False, 0
        last_cmd = {}              # joint -> last target sent to the runner (rate limit reference)
        base_goal, base_sent, base_wait_until, start_pose, rate_checked = None, None, None, None, False
        base_path, base_last, stopped = [], None, False      # paced base targets still to send (carrying something)
        arc, arc_side, arc_code = None, None, None           # arc being watched (StopRule), its arm, result for the planner
        last_move, blocked, unblock = None, False, None      # (t, pose) of the last base motion; stall flag; hold pose
        try:
            for msg in ws:
                obs = msgpack.unpackb(msg, raw=False)
                act = {}
                if start_pose is None:
                    start_pose = list(obs.get("base_pose") or [0.0, 0.0, 0.0])
                if not last_cmd:       # first observation: the runner holds the measured pose
                    idx = {n: i for i, n in enumerate(obs["joint_names"])}
                    last_cmd = {n: float(obs["q"][idx[n]]) for n in R.ARM["left"] + R.ARM["right"] + R.TORSO
                                if n in idx}
                    if a.torso_ready:
                        q0 = [last_cmd[n] for n in R.TORSO]
                        q1 = R.TORSO_POSES[a.torso_ready]
                        k = max(1, math.ceil(max(abs(u - v) for u, v in zip(q0, q1)) / 0.8 * a.control_hz))
                        ramp = [[u + (v - u) * (3 * (i / k) ** 2 - 2 * (i / k) ** 3) for u, v in zip(q0, q1)]
                                for i in range(1, k + 1)] + [list(q1)] * round(0.5 * a.control_hz)
                        last_cmd.update(zip(R.TORSO, q1))
                        self.log({"torso_ready": a.torso_ready, "q": q1, "rows": len(ramp)})
                        ws.send(msgpack.packb({"joint_names": R.TORSO, "q": ramp}, use_bin_type=True))
                        continue
                if not rate_checked and (obs.get("step") or 0) >= 10:
                    rate_checked = True
                    bad = self.check_rate(obs)
                    if bad:
                        self.log({"end": "dt_mismatch", "error": bad})
                        ws.send(msgpack.packb({"done": True}, use_bin_type=True))
                        continue
                if not queue and base_wait_until is not None:
                    pose, t_now = list(obs["base_pose"]), obs.get("t") or 0
                    err = relative(pose, base_sent)
                    step = relative(last_move[1], pose) if last_move else None
                    if step is None or math.hypot(step[0], step[1]) > 0.005 or abs(math.degrees(step[2])) > 0.5:
                        last_move = (t_now, pose)
                    blocked = not self.arrived(err) and (stopped or t_now - last_move[0] >= a.base_stall_s)
                    if not self.arrived(err) and not blocked and t_now < base_wait_until:
                        ws.send(msgpack.packb({"joint_names": [], "q": [[] for _ in range(a.base_wait_rows)]},
                                              use_bin_type=True))
                        continue
                    if blocked:                 # stop pushing against the obstacle
                        unblock = [round(v, 5) for v in pose]
                    self.log({"base_arrived" if self.arrived(err) else "base_blocked" if blocked else "base_wait_timeout": True,
                              "t": obs.get("t"), "goal_err": [round(v, 4) for v in err],
                              "base_pose": obs.get("base_pose")})
                    base_wait_until = None
                if arc is not None:
                    k = R.SIDES.index(arc_side)
                    stop = arc.check(self.arm_lag(obs, last_cmd)[k], self.closure(obs, arc_side))
                    if stop:                    # hold the arm where it is, gripper command unchanged
                        idx = {n: i for i, n in enumerate(obs["joint_names"])}
                        hold = [float(obs["q"][idx[n]]) if n in R.ARM[arc_side] else last_cmd[n] for n in names]
                        left, queue = len(queue), [(hold, last_grip)] * a.arc_rows
                        arc_code = ARC.STOP[stop]
                    if stop or not queue:
                        self.log({"arc": stop or "done", "t": obs.get("t"), "rows_left": left if stop else 0,
                                  "max_lag": round(arc.max_lag, 3), "hand": round(self.closure(obs, arc_side), 3)})
                        arc = None
                if not queue and not done_after:
                    t0 = time.time()
                    idx = {n: i for i, n in enumerate(obs["joint_names"])}
                    lag = self.arm_lag(obs, last_cmd)
                    st = self.base_states(obs, base_sent, start_pose, blocked)
                    st["arm_blocked"] = [1 if v > a.arm_stall_rad else 0 for v in lag]
                    if arc_code is not None:
                        st["arc_stopped"] = [arc_code]          # a2a_arc.py turns it into states.arc_stop
                    req = self.to_request(obs, st)
                    waited, backoff = 0.0, 60.0
                    while True:
                        a2a.send(msgpack.packb(req, use_bin_type=True))
                        resp = msgpack.unpackb(a2a.recv(), raw=False)
                        err = str(resp.get("error") or "") if (resp.get("error") or "result" not in resp) else ""
                        if not BACKEND_ERR.search(err) or waited >= a.backend_wait_s:
                            break
                        self.log({"backend_wait": round(backoff), "waited_s": round(waited), "t": obs.get("t"),
                                  "error": err[:200]})
                        time.sleep(backoff)
                        waited += backoff
                        backoff = min(600.0, backoff * 2)
                    n_dec += 1
                    rec = {"decision": n_dec, "t": obs.get("t"), "step": obs.get("step"),
                           "wall_s": round(time.time() - t0, 1),
                           "base_pose": [round(v, 3) for v in (obs.get("base_pose") or [])],
                           "hand": {s: round(self.closure(obs, s), 2) for s in R.SIDES}}
                    if any(st["arm_blocked"]):
                        rec["arm_blocked"] = {s: round(v, 3) for s, v in zip(R.SIDES, lag) if v > a.arm_stall_rad}
                    if waited:
                        rec["backend_waited_s"] = round(waited)
                    if self.clamped:
                        rec["clamped_to_limit"] = dict(self.clamped)
                    if resp.get("error") or "result" not in resp:
                        errors += 1
                        rec.update(error=str(resp.get("error"))[:500], error_code=resp.get("error_code"),
                                   consecutive=errors)
                        self.log(rec)
                        if errors >= a.max_errors:
                            self.log({"end": "too_many_errors", "decision": n_dec})
                            ws.send(msgpack.packb({"done": True}, use_bin_type=True))
                            continue
                        queue = [None] * a.hold_steps
                    else:
                        errors = 0
                        res = resp["result"]
                        names, rows = self.to_rows(res)
                        n_plan = len(rows)
                        base_goal = self.wheels_to_base_goal(res, list(obs["base_pose"]))
                        rows, off_lim = keep_off_limits(names, rows, self.limits, a.arm_limit_margin,
                                                        set(R.ARM["left"] + R.ARM["right"]))
                        rows, n_ins = limit_rows(last_cmd, names, rows, a.arm_max_speed / a.control_hz)
                        if off_lim:
                            rec["arm_target_off_limit"] = off_lim
                        queue = rows
                        done_after = bool(res.get("episode_done"))
                        meta = res.get("agent2act") or {}
                        rec.update(rows=len(rows), planned_rows=n_plan, rate_limit_rows=n_ins,
                                   waist=bool(res.get("waist")), grippers_end=rows[-1][1] if rows else None,
                                   episode_done=done_after, **summary(meta))
                        if base_goal is not None:
                            rec["base_goal"] = [round(v, 4) for v in base_goal]
                            if queue and max(queue[-1][1]) > 0.5:
                                base_path = self.carry_path(list(obs["base_pose"]), base_goal, a.carry_v, a.carry_w,
                                                            a.control_hz)
                                queue = queue + [queue[-1]] * (len(base_path) - len(queue))
                                rec["carry_rows"] = len(base_path)
                        arc_code = None
                        if meta.get("compiler") == ARC.COMPILER:
                            arc_side, arc_code = meta["arc"]["arm"], 0
                            arc = ARC.StopRule(closed=rows[0][1][R.SIDES.index(arc_side)] > 0.5)
                            rec["arc"] = meta["arc"]
                        self.log(rec)
                if base_path and base_sent is not None and base_goal is None:      # on the paced path: still following?
                    off = relative(list(obs["base_pose"]), base_last)
                    if math.hypot(off[0], off[1]) > 0.15 or abs(math.degrees(off[2])) > 20.0:
                        base_path, queue = [], queue[:1]                           # no: stop here, report below
                        unblock = [round(v, 5) for v in obs["base_pose"]]
                        stopped = True
                if queue:
                    n_part = a.max_rows if arc is None else a.arc_rows
                    part, queue = queue[:n_part], queue[n_part:]
                    if part[0] is None:      # hold after an error: empty q rows keep the runner's last targets
                        act = {"joint_names": [], "q": [[] for _ in part]}
                    else:
                        act = {"joint_names": names, "q": [r[0] for r in part],
                               "hand": [{"left": r[1][0], "right": r[1][1]} for r in part],
                               "grasp_type": "power" if a.grasp == "gripper" else a.grasp}
                        last_cmd.update(zip(names, part[-1][0]))
                        last_grip = part[-1][1]
                    if base_goal is not None:
                        act["base"] = [[round(v, 5) for v in base_goal]] * len(part)
                        if base_path:
                            act["base"], base_path = self.next_base(base_path, len(part))
                            base_last = act["base"][-1]
                        base_sent, base_goal = base_goal, None
                        base_wait_until = (obs.get("t") or 0) + a.base_wait_s
                        last_move, blocked, unblock, stopped = None, False, None, False
                    elif base_path:
                        act["base"], base_path = self.next_base(base_path, len(part))
                        base_last = act["base"][-1]
                        base_wait_until = (obs.get("t") or 0) + a.base_wait_s
                    elif unblock is not None:
                        act["base"], unblock = [unblock] * len(part), None
                if done_after and not queue:
                    act["done"] = True
                    self.log({"end": "agent2act_episode_done", "decision": n_dec})
                ws.send(msgpack.packb(act, use_bin_type=True))
        finally:
            try:
                a2a.close()
            except Exception:
                pass
            self.log({"end": "runner_disconnected", "decisions": n_dec})

    def serve_forever(self):
        from websockets.sync.server import serve

        with serve(self.handler, "0.0.0.0", self.args.port, max_size=None, ping_interval=None) as server:
            self.log({"start": True, "interface": INTERFACE, "port": self.args.port, "a2a": self.args.a2a,
                      "urdf": self.args.urdf, "control_hz": self.args.control_hz, "grasp": self.args.grasp,
                      "arm_max_speed": self.args.arm_max_speed})
            server.serve_forever()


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


def main(argv=None):
    Bridge(parse_args(argv)).serve_forever()


if __name__ == "__main__":
    main()
