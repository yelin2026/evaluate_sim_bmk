"""Run one evaluation episode of a generated task (generative-sim-bmk robot.preset r1pro) with the Galaxea R1 Pro +
Wuji Hand 2.2 in plain Isaac Sim, judged online by BmkJudgeHook (bmk/adapters/geniesim_hook.py), like
tools/g1/run_episode.py does for the Unitree G1.

  python3 tools/r1pro/run_episode.py --task <name> --scene <task USD> --policy 127.0.0.1:<port> [--truth] [--video dir]

Scene: the task USD written by bmkgen/robots/r1pro_task.py: /World/Robot references robot/galaxea_r1pro/r1pro_wuji.usda
placed at the layout start; foreground objects under /World/Objects; root layer customLayerData
init_joint_positions_deg {joint: deg}.

Episode loop (synchronous; physics paused while the policy thinks): obs -> policy -> action chunk -> each row held for
one control step (physics_hz / control_hz physics steps). Policy protocol r1pro-bmk/0.1 (websocket, msgpack):
  obs    = {"interface", "t", "step", "task", "instruction", "instruction_en", "joint_names", "q", "dq",
            "base_pose": [x, y, yaw_deg] (world), "ee_pose": {"right": [x,y,z,qw,qx,qy,qz]} (right_arm_link7, world),
            "base_link_pose": [x,y,z,qw,qx,qy,qz] (world),
            "images" (--cams), "truth" (--truth only: objects, hand)}
  action = {"joint_names": [...], "q": [[...], ...]}   absolute joint targets (torso / arms / hand), one row per step
           optional "base": rows of [x, y, yaw_deg] world base targets (rate-limited: BASE_V m/s, BASE_W deg/s)
           optional "hand": rows of closure 0..1 between the hand presets of configs/r1pro_hand.json
           ("grasp_type": power | pinch), optional "done": true
  chunk length = max rows over the fields; a shorter field holds its last row.
"""
import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

ap = argparse.ArgumentParser()
ap.add_argument("--task", required=True)
ap.add_argument("--level", default="L0")
ap.add_argument("--scene", required=True, help="task USD (bmkgen robots/r1pro_task.py)")
ap.add_argument("--policy", default="none", help="host:port of the policy websocket server, or none (hold pose)")
ap.add_argument("--max-s", type=float, default=60.0)
ap.add_argument("--physics-hz", type=float, default=120.0)
ap.add_argument("--control-hz", type=float, default=30.0)
ap.add_argument("--settle-s", type=float, default=0.5)
ap.add_argument("--base-v", type=float, default=0.6, help="base speed limit m/s")
ap.add_argument("--base-w", type=float, default=90.0, help="base turn rate limit deg/s")
ap.add_argument("--base-a", type=float, default=0.6, help="base acceleration limit m/s^2 (0 = none)")
ap.add_argument("--base-aw", type=float, default=180.0, help="base turn acceleration limit deg/s^2 (0 = none)")
ap.add_argument("--no-interp", action="store_true", help="hold each control target for all physics substeps (old behaviour: "
                "the 1e7 body drives jump to it in one substep -> 30 Hz jerk that shakes held objects loose)")
ap.add_argument("--hand-cfg", default=str(ROOT / "configs/r1pro_hand.json"),
                help="end effector config: configs/r1pro_hand.json (Wuji Hand 2.2) | configs/r1pro_gripper.json (R1 Pro gripper)")
ap.add_argument("--init-arms", default="tucked", choices=["tucked", "task"],
                help="tucked (default): both arms at zero (OmniGibson r1pro 'tucked', links inside the base footprint) "
                     "instead of the task file's arm posture; task: as the task USD says")
ap.add_argument("--truth", action="store_true")
ap.add_argument("--cams", default="")
ap.add_argument("--video", default="")
ap.add_argument("--video-fps", type=float, default=10.0)
ap.add_argument("--physics-settings", default="canonical", choices=["canonical", "scene"])
args = ap.parse_args()

os.environ.setdefault("BMK_OUT", str(ROOT / "out/runs_r1pro"))
os.environ.setdefault("BMK_SNAPSHOT", "0")
os.environ.setdefault("BMK_REACH", "0")
os.environ.setdefault("BMK_CONTROL_HZ", str(args.control_hz))
HAND_CFG = json.loads(Path(args.hand_cfg).read_text()) if Path(args.hand_cfg).exists() else {}
# the hook's open / closed joint and its open end: Wuji index MCP flexion (open = lower limit side, the default) or the
# R1 Pro gripper finger (configs/r1pro_gripper.json: open = upper limit 0.05 m)
os.environ.setdefault("BMK_GRIP_OPEN", HAND_CFG.get("grip_open", "lower"))
os.environ.setdefault("BMK_GRIP_DELTA", str(HAND_CFG.get("grip_delta", 0.45)))
if HAND_CFG.get("ee_offset"):
    os.environ.setdefault("BMK_EE_OFFSET", json.dumps({"right": HAND_CFG["ee_offset"]}))
if HAND_CFG.get("ee_approach"):
    os.environ.setdefault("BMK_EE_APPROACH", HAND_CFG["ee_approach"])
if HAND_CFG.get("grip_joint"):
    os.environ.setdefault("BMK_R1_GRIP_JOINT", HAND_CFG["grip_joint"])
from bmk.adapters.isaac_r1pro import (BASE_JOINTS, EE_LINKS, LOCKED_JOINTS, OBJECTS_ROOT, ROBOT_ROOT,  # noqa: E402
                                      R1Api, R1Env, yaw_of)
os.environ.setdefault("BMK_EE_LINKS", json.dumps(EE_LINKS))

from isaacsim import SimulationApp  # noqa: E402

need_render = bool(args.video or args.cams)
_cfg = {"headless": True, "renderer": "RayTracedLighting", "width": 640, "height": 480}
if os.environ.get("BMK_GPU", "").strip():
    _g = int(os.environ["BMK_GPU"])
    _cfg.update(active_gpu=_g, physics_gpu=_g, multi_gpu=False)
app = SimulationApp(_cfg)
from bmk import sim_settings  # noqa: E402
SIM_SETTINGS = None
if args.physics_settings == "canonical":
    SIM_SETTINGS = dict(sim_settings.canonical("fixed"), physics_dt=1.0 / args.physics_hz,
                        rendering_dt=1.0 / args.control_hz)
    sim_settings.apply_carb_settings(SIM_SETTINGS)

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from pxr import PhysxSchema, Usd, UsdGeom, UsdPhysics  # noqa: E402
from isaacsim.core.api import SimulationContext  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402


def log(msg):
    print(f"[r1pro] {msg}", flush=True)


usd = Path(args.scene)
if not usd.exists():
    sys.exit(f"no task scene {usd}")
omni.usd.get_context().open_stage(str(usd))
for _ in range(10):
    app.update()
stage = omni.usd.get_context().get_stage()
layer_data = stage.GetRootLayer().customLayerData
init_deg = dict(layer_data.get("init_joint_positions_deg", {}))
if args.init_arms == "tucked":
    # 12-07 NAV-1 L0: the task files' parked left arm (|y| 0.58 m) touched a shelf from t = 0 and snagged the base
    init_deg.update({f"{s_}_arm_joint{k}": 0.0 for s_ in ("left", "right") for k in range(1, 8)})
task_info = dict(stage.GetPrimAtPath("/World/Task").GetCustomDataByKey("task") or {}) \
    if stage.GetPrimAtPath("/World/Task").IsValid() else {}
instr = task_info.get("instruction_en") or args.task

# start pose = the /World/Robot Xform (the base joints are relative to it)
_m = UsdGeom.Xformable(stage.GetPrimAtPath(ROBOT_ROOT)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
_t = _m.ExtractTranslation()
START = (float(_t[0]), float(_t[1]), math.degrees(math.atan2(_m[0][1], _m[0][0])))

n_contact = 0
for root in (ROBOT_ROOT, OBJECTS_ROOT):
    rp = stage.GetPrimAtPath(root)
    for prim in (Usd.PrimRange(rp) if rp and rp.IsValid() else []):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            if not prim.HasAPI(PhysxSchema.PhysxContactReportAPI):
                PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.0)
            n_contact += 1
art_root = next((str(p.GetPath()) for p in Usd.PrimRange(stage.GetPrimAtPath(ROBOT_ROOT))
                 if p.HasAPI(UsdPhysics.ArticulationRootAPI)), None)
if art_root is None:
    sys.exit("no articulation root under /World/Robot (is r1pro_wuji.usda referenced?)")
log(f"scene {usd}, start {np.round(START, 3).tolist()}, articulation {art_root}, contact reports on {n_contact} bodies")

dt = 1.0 / args.physics_hz
per_ctrl = max(1, int(round(args.physics_hz / args.control_hz)))
sim = SimulationContext(physics_dt=dt, rendering_dt=dt * per_ctrl, stage_units_in_meters=1.0)
if SIM_SETTINGS is not None:
    log(f"physics settings canonical: {sim_settings.apply_physics_settings(stage, SIM_SETTINGS)}")
sim.initialize_physics()
sim.play()
robot = SingleArticulation(art_root)
robot.initialize()
names = list(robot.dof_names)
idx = {n: i for i, n in enumerate(names)}
missing = [j for j in list(BASE_JOINTS.values()) if j not in idx]
if missing:
    sys.exit(f"base joints missing from the articulation: {missing}")
ENV_CONTACTS = {}
from omni.physx import get_physx_simulation_interface as _gpsi  # noqa: E402
from pxr import PhysicsSchemaTools as _PST  # noqa: E402


def _on_contacts(headers, data):
    for h in headers:
        a, b = str(_PST.intToSdfPath(h.actor0)), str(_PST.intToSdfPath(h.actor1))
        ra, rb = a.startswith(ROBOT_ROOT), b.startswith(ROBOT_ROOT)
        if ra == rb:
            continue
        other, link = (b, a) if ra else (a, b)
        if other.startswith(OBJECTS_ROOT) or "wheel" in link:
            continue
        rec = ENV_CONTACTS.setdefault("/".join(other.split("/")[:5]), {"n": 0, "first_t": round(sim_time, 2), "links": []})
        rec["n"] += 1
        ln = link.split("/")[-1]
        if ln not in rec["links"] and len(rec["links"]) < 6:
            rec["links"].append(ln)


_SUB = _gpsi().subscribe_contact_report_events(_on_contacts)

sim_time = 0.0
q0 = robot.get_joint_positions().copy()
for jn, deg in init_deg.items():
    if jn in idx:
        q0[idx[jn]] = math.radians(float(deg))
for jn in list(BASE_JOINTS.values()) + list(LOCKED_JOINTS):
    if jn in idx:
        q0[idx[jn]] = 0.0
robot.set_joint_positions(q0)
target = q0.copy()


def physics_step(api=None):
    global sim_time
    sim.step(render=False)
    sim_time += dt
    if api is not None:
        api.tick(dt, sim_time)


robot.apply_action(ArticulationAction(joint_positions=target))
for _ in range(int(args.settle_s / dt)):
    physics_step()
sim_time = 0.0

api = R1Api(stage, robot)
env = R1Env(api, args.task)
from bmk.adapters.geniesim_hook import BmkJudgeHook  # noqa: E402

hook = BmkJudgeHook()
hook.start_callback(env, None)


# ---------------------------------------------------------------- base (virtual joints, relative to START)
def base_world():
    q = robot.get_joint_positions()
    jx, jy, jw = (float(q[idx[BASE_JOINTS[k]]]) for k in ("x", "y", "yaw"))
    c, s = math.cos(math.radians(START[2])), math.sin(math.radians(START[2]))
    return [START[0] + c * jx - s * jy, START[1] + s * jx + c * jy, START[2] + math.degrees(jw)]


def world_to_joint(b):
    dx, dy = b[0] - START[0], b[1] - START[1]
    c, s = math.cos(math.radians(START[2])), math.sin(math.radians(START[2]))
    return c * dx + s * dy, -s * dx + c * dy, math.radians(b[2] - START[2])


PREV_TGT = [None]                         # last control target (substep interpolation)
BASE_CMD = [list(base_world())]          # rate-limited commanded world pose
BASE_GOAL = [list(BASE_CMD[0])]


BASE_VEL = [np.zeros(2), 0.0]            # commanded world velocity (m/s) and yaw rate (deg/s)


def base_rate_step(dt_c):
    """move the commanded base pose toward the goal: speed <= base_v, |accel| <= base_a, and slowing down in time to stop
    at the goal (v <= sqrt(2 a d)); same for yaw with base_w / base_aw"""
    cur, goal = BASE_CMD[0], BASE_GOAL[0]
    d = np.array(goal[:2]) - np.array(cur[:2])
    n = float(np.linalg.norm(d))
    v_old = BASE_VEL[0]
    if args.base_a > 0:
        v_des = (d / n * min(args.base_v, math.sqrt(2 * args.base_a * n))) if n > 1e-6 else np.zeros(2)
        dv = v_des - v_old; dvn = float(np.linalg.norm(dv)); amax = args.base_a * dt_c
        v_new = v_old + (dv / dvn * amax if dvn > amax else dv)
        step_xy = v_new * dt_c
        if n <= 0.002 or float(np.linalg.norm(step_xy)) >= n:
            xy, v_new = np.array(goal[:2]), np.zeros(2) if n <= 0.002 else v_new
        else:
            xy = np.array(cur[:2]) + step_xy
        BASE_VEL[0] = v_new
    else:
        vmax = args.base_v * dt_c
        xy = np.array(goal[:2]) if n <= vmax else np.array(cur[:2]) + d / n * vmax
    dyaw = (goal[2] - cur[2] + 180.0) % 360.0 - 180.0
    if args.base_aw > 0:
        w_des = math.copysign(min(args.base_w, math.sqrt(2 * args.base_aw * abs(dyaw))), dyaw)
        w_new = BASE_VEL[1] + max(-args.base_aw * dt_c, min(args.base_aw * dt_c, w_des - BASE_VEL[1]))
        if abs(dyaw) <= 0.1 or abs(w_new * dt_c) >= abs(dyaw):
            yaw = goal[2] if abs(dyaw) <= 0.1 or abs(w_new * dt_c) >= abs(dyaw) else cur[2] + w_new * dt_c
            w_new = 0.0 if abs(dyaw) <= 0.1 else w_new
        else:
            yaw = cur[2] + w_new * dt_c
        BASE_VEL[1] = w_new
    else:
        wmax = args.base_w * dt_c
        yaw = cur[2] + max(-wmax, min(wmax, dyaw))
    BASE_CMD[0] = [float(xy[0]), float(xy[1]), yaw]
    return BASE_CMD[0]


def hand_targets(closure, gtype):
    pre = (HAND_CFG.get("types") or {}).get(gtype or HAND_CFG.get("default_type", "power")) or {}
    o, c = pre.get("open") or {}, pre.get("closed") or {}
    out = {}
    for j in set(o) | set(c):
        a_, b_ = float(o.get(j, c.get(j, 0.0))), float(c.get(j, o.get(j, 0.0)))
        out[j] = a_ + float(np.clip(closure, 0, 1)) * (b_ - a_)
    return out


# ---------------------------------------------------------------- cameras / video
annots, cams = {}, {}
if need_render:
    import omni.replicator.core as rep
    from pxr import Gf
    cam = UsdGeom.Camera.Define(stage, "/World/EvalCams/third")
    cam.CreateFocalLengthAttr(14.0)
    cam.CreateHorizontalApertureAttr(20.955)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.02, 200))
    third_op = UsdGeom.Xformable(cam.GetPrim()).AddTransformOp()
    hcam = UsdGeom.Camera.Define(stage, "/World/EvalCams/hand")
    hcam.CreateFocalLengthAttr(12.0)
    hcam.CreateHorizontalApertureAttr(20.955)
    hcam.CreateClippingRangeAttr(Gf.Vec2f(0.02, 50))
    hand_op = UsdGeom.Xformable(hcam.GetPrim()).AddTransformOp()
    from bmk.adapters.isaac_r1pro import find_link as _fl
    _L7 = _fl(stage, ROBOT_ROOT, "right_arm_link7")

    def api_link(_n):
        return _L7

    # fixed third-person cameras by robot x: [{"x": [lo, hi], "eye": [...], "tgt": [...]}] (else a follow camera)
    VIDEO_CAMS = json.loads(os.environ.get("BMK_R1_VIDEO_CAMS") or "[]")

    def place_third_cam():
        x, y, yw = base_world()
        f = np.array([math.cos(math.radians(yw)), math.sin(math.radians(yw)), 0.0])
        l_ = np.array([-f[1], f[0], 0.0])
        eye = np.array([x, y, 0.0]) - 1.2 * f + 0.7 * l_ + np.array([0, 0, 2.6])
        tgt = np.array([x, y, 0.0]) + 0.6 * f + np.array([0, 0, 0.7])
        for c_ in VIDEO_CAMS:
            if c_["x"][0] <= x < c_["x"][1]:
                eye, tgt = np.array(c_["eye"], float), np.array(c_["tgt"], float)
                break
        third_op.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*tgt), Gf.Vec3d(0, 0, 1)).GetInverse())
        from isaacsim.core.utils.xforms import get_world_pose as _gwp
        hp = np.asarray(_gwp(api_link("right_arm_link7"))[0], dtype=float)
        heye = hp - 0.45 * f + 0.35 * l_ + np.array([0, 0, 0.45])
        hand_op.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*heye), Gf.Vec3d(*hp), Gf.Vec3d(0, 0, 1)).GetInverse())

    place_third_cam()
    cams["third"] = "/World/EvalCams/third"
    cams["hand"] = "/World/EvalCams/hand"
    for name, path in cams.items():
        rp_ = rep.create.render_product(path, (640, 480))
        annots[name] = rep.AnnotatorRegistry.get_annotator("rgb")
        annots[name].attach([rp_])


def render_frames():
    import carb
    import omni.replicator.core as rep
    if "third" in annots:
        place_third_cam()
    st = carb.settings.get_settings()
    st.set_bool("/app/player/playSimulations", False)
    try:
        rep.orchestrator.step(rt_subframes=1, delta_time=0.0, pause_timeline=False)
    finally:
        st.set_bool("/app/player/playSimulations", True)
    out = {}
    for name, a in annots.items():
        img = a.get_data()
        if img is not None and getattr(img, "size", 0):
            out[name] = np.asarray(img)[..., :3].astype(np.uint8)
    return out


client = None
if args.policy != "none":
    import msgpack
    from websockets.sync.client import connect
    client = connect(f"ws://{args.policy}", max_size=None, open_timeout=30)
    log(f"policy server {args.policy}")


def truth():
    from isaacsim.core.utils.xforms import get_world_pose
    t = {"objects": {}, "hands": {}}
    for oid, root in hook.reader.objects.items():
        try:
            p, q = api.get_obj_world_pose(root)
            t["objects"][oid] = [*map(float, p), *map(float, q)]
        except Exception:
            pass
    for side, link in EE_LINKS.items():
        p, q = get_world_pose(api.link_path(link))
        t["hands"][side] = [*map(float, p), *map(float, q)]
    for oid, a in api.articulat_objects.items():
        t.setdefault("joints", {})[oid] = [float(v) for v in a.get_joint_positions()]
    return t


def observe(step, frames):
    from isaacsim.core.utils.xforms import get_world_pose
    q = robot.get_joint_positions()
    dq = robot.get_joint_velocities()
    obs = {"interface": "r1pro-bmk/0.1", "t": round(hook._t_now or 0.0, 4), "step": step, "task": args.task,
           "instruction": instr, "instruction_en": instr, "joint_names": names,
           "q": [float(v) for v in q], "dq": [float(v) for v in dq], "base_pose": [round(v, 5) for v in base_world()],
           "ee_pose": {}}
    for side, link in EE_LINKS.items():
        p, qq = get_world_pose(api.link_path(link))
        obs["ee_pose"][side] = [*map(float, p), *map(float, qq)]
    p, qq = get_world_pose(api.link_path("base_link"))
    obs["base_link_pose"] = [*map(float, p), *map(float, qq)]     # IK chain base (URDF base_link), world
    if frames and args.cams:
        obs["images"] = {c: {"shape": list(frames[c].shape), "encoding": "raw_rgb8", "data": frames[c].tobytes()}
                         for c in args.cams.split(",") if c in frames}
    if args.truth:
        obs["truth"] = truth()
    return obs


video_dir = Path(args.video) if args.video else None
frame_log = []
vid_every = max(1, int(round(args.control_hz / args.video_fps)))


def save_video(frames):
    from PIL import Image
    for name, img in frames.items():
        d = video_dir / name
        d.mkdir(parents=True, exist_ok=True)
        Image.fromarray(img).save(d / f"{len(frame_log):05d}.png")
    frame_log.append(round(hook._t_now or 0.0, 4))


step, done, end_reason, t_wall = 0, False, "max_s", time.time()
TRACE = [n for n in names if n.startswith(("torso_joint", "right_arm_joint", "base_footprint")) or n in (
    "r_index_finger_mcp_flex", "r_thumb_mcp", "r_middle_finger_mcp_flex")]
STATES = open(hook.out_dir / "r1_states.jsonl", "w") if os.environ.get("R1_STATES", "1") == "1" else None
log(f"init targets: " + json.dumps({n: round(float(target[idx[n]]), 3) for n in TRACE if not n.startswith("base")}))
n_ctrl_max = int(args.max_s * args.control_hz)
dt_c = 1.0 / args.control_hz
try:
    while step < n_ctrl_max and not done:
        frames = render_frames() if (args.cams or (video_dir and step % vid_every == 0)) else {}
        if video_dir and frames and step % vid_every == 0:
            save_video(frames)
        rows, base_rows = [target.copy()], [None]
        if client is not None:
            client.send(msgpack.packb(observe(step, frames), use_bin_type=True))
            act = msgpack.unpackb(client.recv(), raw=False)
            if act.get("done"):
                done, end_reason = True, "policy_done"
            jn = act.get("joint_names") or names
            fields = {k: act[k] for k in ("q", "base", "hand") if act.get(k) is not None and len(act[k])}
            n_rows = max([len(v) for v in fields.values()], default=0)
            if n_rows:
                rows, base_rows, row = [], [], target.copy()
                for r in range(n_rows):
                    row = row.copy()
                    if "q" in fields:
                        for n, v in zip(jn, fields["q"][min(r, len(fields["q"]) - 1)]):
                            if n in idx:
                                row[idx[n]] = float(v)
                    if "hand" in fields:
                        hv = fields["hand"][min(r, len(fields["hand"]) - 1)]
                        for n, v in hand_targets(float(hv if np.isscalar(hv) else hv[-1]), act.get("grasp_type")).items():
                            if n in idx:
                                row[idx[n]] = v
                    rows.append(row)
                    base_rows.append(fields["base"][min(r, len(fields["base"]) - 1)] if "base" in fields else None)
        for row, brow in zip(rows, base_rows):
            target = row
            if brow is not None:
                BASE_GOAL[0] = [float(v) for v in brow]
            bx, by, bw = world_to_joint(base_rate_step(dt_c))
            target[idx[BASE_JOINTS["x"]]], target[idx[BASE_JOINTS["y"]]], target[idx[BASE_JOINTS["yaw"]]] = bx, by, bw
            for jn_ in LOCKED_JOINTS:
                if jn_ in idx:
                    target[idx[jn_]] = 0.0
            target = np.asarray(target, float)
            if PREV_TGT[0] is None or args.no_interp:
                robot.apply_action(ArticulationAction(joint_positions=target))
                for _ in range(per_ctrl):
                    physics_step(api)
            else:                                   # ramp every joint target across the substeps (no 30 Hz jerk)
                t0_ = PREV_TGT[0]
                for k_ in range(per_ctrl):
                    robot.apply_action(ArticulationAction(joint_positions=t0_ + (target - t0_) * ((k_ + 1) / per_ctrl)))
                    physics_step(api)
            PREV_TGT[0] = target.copy()
            hook.step_callback(env, None)
            env.current_step += 1
            step += 1
            if STATES is not None and step % max(1, int(args.control_hz / 10)) == 0:
                qa = robot.get_joint_positions()
                STATES.write(json.dumps({"t": round(sim_time, 2), "base": [round(v, 4) for v in base_world()],
                                         "q": {n: round(float(qa[idx[n]]), 4) for n in TRACE},
                                         "cmd": {n: round(float(target[idx[n]]), 4) for n in TRACE}}) + "\n")
            if video_dir and step % vid_every == 0 and row is not rows[-1]:
                save_video(render_frames())
            if hook.judge is not None and hook.judge.done:
                done, end_reason = True, "judge_done"
                break
            if step >= n_ctrl_max:
                break
except Exception as e:
    import traceback
    end_reason = f"error: {type(e).__name__}: {e}"
    log(end_reason)
    traceback.print_exc()
finally:
    hook.end_callback(env, None, reason=None if not end_reason.startswith("error") else end_reason)
    res = json.loads((hook.out_dir / "result.json").read_text(encoding="utf-8"))
    res["runner"] = {"robot": "r1pro_wuji", "task": args.task, "scene": str(usd), "policy": args.policy, "end": end_reason,
                     "control_steps": step, "sim_s": round(sim_time, 3), "wall_s": round(time.time() - t_wall, 1),
                     "physics_hz": args.physics_hz, "control_hz": args.control_hz, "start": START,
                     "base_end": [round(v, 4) for v in base_world()], "video": str(video_dir) if video_dir else None,
                     "physics_settings": SIM_SETTINGS or "scene", "env_contacts": ENV_CONTACTS}
    (hook.out_dir / "result.json").write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
    if video_dir:
        (video_dir / "frames.json").write_text(json.dumps({"t": frame_log, "fps": args.video_fps}), encoding="utf-8")
    r = res.get("result") or {}
    log(f"done: {end_reason}, {step} control steps, sim {sim_time:.2f} s; judge success={r.get('success')} "
        f"end_reason={r.get('end_reason')} tags={r.get('failure_tags')}; env contacts {list(ENV_CONTACTS)[:5]}")
    log(f"RESULT_DIR {hook.out_dir}")
    if client is not None:
        client.close()
    app.close()
