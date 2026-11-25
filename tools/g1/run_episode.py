"""Run one evaluation episode of a Kosmo task scene with the Unitree G1 (Dex1 gripper) in plain Isaac Sim,
judged online by the same BmkJudgeHook that runs inside Genie Sim (bmk/adapters/geniesim_hook.py).

Run inside the geniesim4 container with the system python (it has isaacsim + msgpack + jsonschema):
  python3 $MSS_CTR/tools/g1/run_episode.py --task open_microwave --level L0 --policy localhost:18994
Host-side wrapper: tools/g1/bench.sh (syncs the code, starts a policy server, prints the verdict).

Scene: <kosmo>/tasks/<task>/<level>.usda (built by kosmo/build_tasks.py with the Dex3 hand); the robot reference is
swapped to the Dex1 base-fix USD in the session layer, so the task files stay untouched.

Episode loop (synchronous: physics is paused while the policy thinks):
  obs -> policy -> action chunk -> each row is held for one control step (physics_hz / control_hz physics steps)
The hook gets every physics step (contacts, judge at 20 Hz) and every control step (time limits count control steps).
The episode ends at --max-s simulated seconds, when the judge is done, or when the policy sends {"done": true}.

Policy protocol (websocket, msgpack; one request per control decision):
  obs    = {"t", "step", "task", "instruction", "joint_names", "q", "dq", "base_pose": [x,y,z,qw,qx,qy,qz],
            "images": {cam: {"shape": [h,w,3], "data": bytes}} (with --cams),
            "truth": {...} (only with --truth: object / hand poses; for reference solutions, never for a model)}
  action = {"joint_names": [...], "q": [[...], ...]}   absolute position targets, one row per control step
           optional "done": true
           optional "base_vel": [vx, vy, wz] or one such row per control step (body frame, m/s and rad/s;
           only with --base floating; rows without "q" hold the arms). See tools/g1/README_loco.md.
With --base floating the robot is the floating-base Dex1 G1 and the legs / waist belong to the walking policy
(tools/g1/loco.py, 50 Hz policy on 200 Hz physics); leg and waist entries in "q" are ignored, arms work as before.
With --policy none the robot holds its initial pose (the "robot does nothing" failure case).

Hook configuration is the usual BMK_* environment (BMK_SPEC, BMK_BINDINGS, BMK_SELFTEST, BMK_OUT, ...);
this runner only fills in G1 defaults: contract contracts/kosmo_g1.yaml, Dex1 open/closed calibration, hand links,
control rate, and turns off the Genie-Sim-only parts (Hard IK reachability, snapshots).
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
ap.add_argument("--task", required=True, help="open_microwave | move_thermos_to_table | cart_drinks_to_cart")
ap.add_argument("--level", default="L0", help="layout level L0..L4 (tasks/<task>/<level>.usda)")
ap.add_argument("--kosmo", default="/geniesim_assets/background/kosmo_appliances")
ap.add_argument("--robot-usd", default="", help="default: Dex1 base-fix USD, or the floating Dex1 USD with --base floating")
ap.add_argument("--base", default="fixed", choices=["fixed", "floating"], help="floating = walking G1 (needs --loco)")
ap.add_argument("--loco", default="/geniesim_assets/robot/unitree_g1/loco_policy/policy1.npz",
                help="walking policy weights (.npz exported from Unitree's whole-body policy.onnx), used with --base floating")
ap.add_argument("--start-pose", default="", help='floating base: "x,y,yaw_deg" instead of the task file\'s robot pose')
ap.add_argument("--policy", default="none", help="host:port of the policy websocket server, or none (hold pose)")
ap.add_argument("--max-s", type=float, default=40.0, help="episode limit in simulated seconds")
ap.add_argument("--physics-hz", type=float, default=None, help="default 120 (fixed) / 200 (floating, the walking policy's rate)")
ap.add_argument("--control-hz", type=float, default=None, help="default 30 (fixed) / 25 (floating: 200 Hz / 8)")
ap.add_argument("--settle-s", type=float, default=0.5, help="physics settling before the episode clock starts")
ap.add_argument("--grip-open", default="lower", help="which finger-joint limit is open (upper|lower); Dex1: lower (probe 2026-11-24: lower 0.12 m apart, upper 0.045 m)")
ap.add_argument("--cams", default="", help="comma list of cameras sent to the policy (head)")
ap.add_argument("--truth", action="store_true", help="send ground truth in obs (reference solutions only)")
ap.add_argument("--video", default="", help="directory: save third-person + head frames (png) for an mp4")
ap.add_argument("--video-fps", type=float, default=15.0)
ap.add_argument("--physics-settings", default="canonical", choices=["canonical", "scene"],
                help="canonical = bmk.sim_settings.CANONICAL (BMK 6; physics_dt from --physics-hz); scene = as the USD says")
ap.add_argument("--manifest", default=str(Path(__file__).resolve().parents[2] / "configs/bmk_manifest.json"),
                help="BMK 6 asset manifest checked before the stage loads (mismatch is recorded in result.json); none = skip")
ap.add_argument("--probe-gripper", action="store_true", help="print finger gap at both joint limits and exit")
ap.add_argument("--init-pose", default="", help='JSON {joint: deg} overriding the task file\'s init_joint_positions_deg, '
                '"arms_down" = both arms hanging at the sides')
args = ap.parse_args()
FLOATING = args.base == "floating"
args.robot_usd = args.robot_usd or (
    "/geniesim_assets/robot/unitree_g1/g1-29dof_wholebody_dex1/g1_29dof_with_dex1_rev_1_0.usd" if FLOATING else
    "/geniesim_assets/robot/unitree_g1/g1-29dof-dex1-base-fix-usd/g1_29dof_with_dex1_base_fix1.usd")
args.physics_hz = args.physics_hz or (200.0 if FLOATING else 120.0)
args.control_hz = args.control_hz or (25.0 if FLOATING else 30.0)
ARMS_DOWN = {f"{s}_{j}": v * (1 if s == "left" else -1 if j in ("shoulder_roll_joint",) else 1)
             for s in ("left", "right") for j, v in (("shoulder_pitch_joint", 0.0), ("shoulder_roll_joint", 12.0),
                                                     ("shoulder_yaw_joint", 0.0), ("elbow_joint", 0.0),
                                                     ("wrist_roll_joint", 0.0), ("wrist_pitch_joint", 0.0),
                                                     ("wrist_yaw_joint", 0.0))}

# ---- hook defaults for the G1 (anything already set in the environment wins) ----
os.environ.setdefault("BMK_CONTRACT", str(ROOT / "contracts/kosmo_g1.yaml"))
os.environ.setdefault("BMK_OUT", str(ROOT / "out/runs_g1"))
os.environ.setdefault("BMK_SNAPSHOT", "0")        # snapshot / restore talk to Genie Sim's robot API
os.environ.setdefault("BMK_REACH", "0")           # reachability uses Genie Sim's Hard IK
os.environ.setdefault("BMK_CONTROL_HZ", str(args.control_hz))
os.environ.setdefault("BMK_GRIP_OPEN", args.grip_open)
os.environ.setdefault("BMK_GRIP_DELTA", "0.008")  # metres of finger travel away from the open limit = closed
from bmk.adapters.isaac_g1 import (ARM_JOINTS, EE_LINKS, FINGER_JOINTS, OBJECTS_ROOT, ROBOT_ROOT,  # noqa: E402
                                   WAIST_JOINTS, G1Api, G1Env)
os.environ.setdefault("BMK_EE_LINKS", json.dumps(EE_LINKS))

from isaacsim import SimulationApp  # noqa: E402

need_render = bool(args.video or args.cams)
app = SimulationApp({"headless": True, "renderer": "RayTracedLighting", "width": 640, "height": 480})
from bmk import sim_settings  # noqa: E402
SIM_SETTINGS = None
if args.physics_settings == "canonical":
    # BMK 6 canonical PhysX settings; dt follows the runner (200 Hz with --base floating: the walking policy's rate)
    SIM_SETTINGS = dict(sim_settings.canonical(args.base), physics_dt=1.0 / args.physics_hz,
                        rendering_dt=1.0 / args.control_hz)   # same dt as canonical(base) unless --physics-hz says otherwise
    sim_settings.apply_carb_settings(SIM_SETTINGS)

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from pxr import PhysxSchema, Sdf, Usd, UsdPhysics  # noqa: E402

from isaacsim.core.api import SimulationContext  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402


def log(msg):
    print(f"[g1] {msg}", flush=True)


# ---------------------------------------------------------------- scene
usd = Path(args.kosmo) / "tasks" / args.task / f"{args.level}.usda"
if not usd.exists():
    sys.exit(f"no task scene {usd}")
manifest_report = None
if args.manifest != "none" and Path(args.manifest).exists():
    from bmk import manifest as bmk_manifest
    assets_root = str(Path(args.kosmo).parents[1])         # .../geniesim_assets
    rel = os.path.relpath(str(usd), assets_root)
    ok_m, rep_m = bmk_manifest.verify(args.manifest, assets_root, tasks=[rel])
    manifest_report = {"ok": ok_m, "task": rel, **{k: v for k, v in rep_m.items() if v}}
    log(f"manifest {args.manifest}: ok={ok_m} " + ("" if ok_m else json.dumps(rep_m, ensure_ascii=False)[:300]))
omni.usd.get_context().open_stage(str(usd))
for _ in range(10):
    app.update()
stage = omni.usd.get_context().get_stage()
layer_data = stage.GetRootLayer().customLayerData
init_deg = dict(layer_data.get("init_joint_positions_deg", {}))
if args.init_pose:
    init_deg.update(ARMS_DOWN if args.init_pose == "arms_down" else json.loads(args.init_pose))
task_info = dict(stage.GetPrimAtPath("/World/Task").GetCustomDataByKey("task") or {}) \
    if stage.GetPrimAtPath("/World/Task").IsValid() else {}

# Dex3 -> Dex1: an explicit reference list in the (strongest) session layer replaces the task file's prepend.
with Usd.EditContext(stage, stage.GetSessionLayer()):
    stage.GetPrimAtPath(ROBOT_ROOT).GetReferences().SetReferences([Sdf.Reference(args.robot_usd)])
for _ in range(5):
    app.update()

# Contact reports must be on before physics starts: adding the API later rebuilds the articulations.
n_contact = 0
for root in ((OBJECTS_ROOT,) if os.environ.get("LOCO_NO_CONTACT") == "1" else (ROBOT_ROOT, OBJECTS_ROOT)):
    rp = stage.GetPrimAtPath(root)
    for prim in (Usd.PrimRange(rp) if rp and rp.IsValid() else []):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            if not prim.HasAPI(PhysxSchema.PhysxContactReportAPI):
                PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.0)
            n_contact += 1
if FLOATING:
    from tools.g1 import loco as loco_mod
    FOOT_PRIMS = loco_mod.configure_usd(stage, ROBOT_ROOT)
    log(f"foot friction material (1.0 / 1.0, combine max) bound to {FOOT_PRIMS} only")
    if os.environ.get("LOCO_DEBUG") == "1":
        log(f"[loco] scene floor colliders: {loco_mod.describe_colliders(stage)}")
    if os.environ.get("LOCO_FLAT_FLOOR"):    # debug (sub-test N): flat collider above the scanned floor
        log(f"[loco] debug flat floor {loco_mod.add_flat_floor(stage, float(os.environ['LOCO_FLAT_FLOOR']))}")
log(f"scene {usd} (layout {layer_data.get('layout_json', '')[:80]}), contact reports on {n_contact} bodies")

# ---------------------------------------------------------------- physics
dt = 1.0 / args.physics_hz
per_ctrl = max(1, int(round(args.physics_hz / args.control_hz)))
sim = SimulationContext(physics_dt=dt, rendering_dt=dt * per_ctrl, stage_units_in_meters=1.0)
if SIM_SETTINGS is not None:
    log(f"physics settings (BMK 6 canonical, dt 1/{args.physics_hz:g}) on {sim_settings.apply_physics_settings(stage, SIM_SETTINGS)}")
sim.initialize_physics()
sim.play()
robot = SingleArticulation(ROBOT_ROOT)
robot.initialize()
names = list(robot.dof_names)
idx = {n: i for i, n in enumerate(names)}
lim = robot._articulation_view.get_dof_limits()
lim = lim.cpu().numpy() if hasattr(lim, "cpu") else lim
lim = np.asarray(lim[0] if getattr(lim, "ndim", 2) == 3 else lim, dtype=float)


def finger_open_value(j):
    lo, hi = lim[idx[j]]
    return hi if args.grip_open == "upper" else lo


q0 = np.zeros(len(names))
for n, deg in init_deg.items():
    if n in idx:
        q0[idx[n]] = math.radians(float(deg))
for side in ("left", "right"):
    for j in FINGER_JOINTS[side]:
        q0[idx[j]] = finger_open_value(j)
loco, loco_every, ctrl = None, 0, {"target": None, "base_vel": np.zeros(3)}
LOCO_DEBUG, LOCO_OFF = os.environ.get("LOCO_DEBUG") == "1", os.environ.get("LOCO_OFF") == "1"
LOCO_WARMUP_S = float(os.environ.get("LOCO_WARMUP_S", 0.3))  # first 0.3 s of the settle phase: feet land under PD before the policy takes over
if FLOATING:
    from tools.g1 import loco as loco_mod
    gains = loco_mod.configure_gains(robot)
    loco = loco_mod.G1Loco(args.loco, names)
    loco_every = int(round(loco_mod.POLICY_DT * args.physics_hz))
    if abs(1.0 / args.physics_hz - loco_mod.PHYSICS_DT) > 1e-9:
        log(f"WARNING: the walking policy was trained at {1 / loco_mod.PHYSICS_DT:.0f} Hz physics, not {args.physics_hz}")
    for n in loco_mod.LEGS + loco_mod.WAIST:
        q0[idx[n]] = loco.default[idx[n]]
    for n in loco_mod.ARMS:      # arms the task file does not set start at the policy's default pose
        if n not in init_deg:
            q0[idx[n]] = loco.default[idx[n]]
    p_start, r_start = robot.get_world_pose()
    if args.start_pose:
        sx, sy, syaw = (float(v) for v in args.start_pose.split(","))
        p_start = np.array([sx, sy, 0.0])
        r_start = np.array([math.cos(math.radians(syaw) / 2), 0.0, 0.0, math.sin(math.radians(syaw) / 2)])
    robot.set_world_pose(position=np.array([p_start[0], p_start[1], loco_mod.ROOT_Z]), orientation=r_start)
    log(f"floating base: walking policy {args.loco}, every {loco_every} physics steps; "
        f"gains hip_pitch {gains['left_hip_pitch_joint']}, ankle {gains['left_ankle_pitch_joint']}")
robot.set_joint_positions(q0)
robot.apply_action(ArticulationAction(joint_positions=q0))
ctrl["target"] = q0.copy()
if FLOATING:                 # spawn at rest: residual velocities (seen 19.7 rad/s on a wrist) made the robot stumble
    robot.set_joint_velocities(np.zeros(len(names)))
    robot.set_linear_velocity(np.zeros(3))
    robot.set_angular_velocity(np.zeros(3))

sim_time = 0.0
n_physics = 0


def loco_tick():
    """One walking-policy step: legs / waist from the policy, arms from the current control target."""
    target = ctrl["target"]
    pos, quat = robot.get_world_pose()
    if LOCO_DEBUG and n_physics == int(3.0 * args.physics_hz):
        kp, kd = (np.asarray(v.cpu() if hasattr(v, "cpu") else v).reshape(-1) for v in robot._articulation_view.get_gains())
        log("[loco] runtime gains " + ", ".join(f"{n}={kp[idx[n]]:.1f}/{kd[idx[n]]:.1f}" for n in
                                               ("left_hip_pitch_joint", "left_knee_joint", "left_ankle_pitch_joint",
                                                "waist_yaw_joint", "left_elbow_joint")))
    if os.environ.get("LOCO_TRACK") == "1" and n_physics % int(0.5 * args.physics_hz) == 0:
        log(f"t={n_physics / args.physics_hz:5.2f} " + loco_mod.tracking_report(robot, loco, target))
    if LOCO_DEBUG and n_physics % (5 * loco_every) == 0:
        qn, dqn = robot.get_joint_positions(), robot.get_joint_velocities()
        g = loco_mod.quat_rotate_inverse(np.asarray(quat, dtype=float), [0, 0, -1.0])
        log(f"[loco] t={n_physics / args.physics_hz:6.2f} z={float(pos[2]):.3f} tilt={math.degrees(math.acos(min(1, -g[2]))):5.1f} "
            f"max|dq|={np.abs(dqn).max():7.2f} ({names[int(np.abs(dqn).argmax())]}) max|raw|={np.abs(loco.raw).max():6.2f} "
            f"legs={np.round(qn[loco.i_leg], 2).tolist()}")
    warmup = n_physics < LOCO_WARMUP_S * args.physics_hz
    if LOCO_OFF or warmup:   # landing (and debug): no policy, legs PD-held at the default pose
        target[loco.i_leg], target[loco.i_waist] = loco.default_leg, 0.0
        robot.apply_action(ArticulationAction(joint_positions=target))
        loco.reset()         # the policy starts with a fresh history once the feet are down
        return
    leg, waist = loco.step(np.asarray(quat, dtype=float), np.asarray(robot.get_angular_velocity(), dtype=float),
                           robot.get_joint_positions(), robot.get_joint_velocities(), ctrl["base_vel"],
                           target[loco.i_arm])
    target[loco.i_leg] = leg
    target[loco.i_waist] = waist
    robot.apply_action(ArticulationAction(joint_positions=target))


def physics_step(api=None):
    global sim_time, n_physics
    if loco is not None and n_physics % loco_every == 0:
        loco_tick()
    n_physics += 1
    sim.step(render=False)
    sim_time += dt
    if api is not None:
        api.tick(dt, sim_time)


if args.probe_gripper:
    from isaacsim.core.utils.xforms import get_world_pose
    for which in ("lower", "upper"):
        q = robot.get_joint_positions().copy()
        for j in FINGER_JOINTS["right"]:
            q[idx[j]] = lim[idx[j]][0 if which == "lower" else 1]
        robot.apply_action(ArticulationAction(joint_positions=q))
        for _ in range(int(1.0 / dt)):
            physics_step()
        a = np.asarray(get_world_pose(f"{ROBOT_ROOT}/right_hand_Link1_1")[0])
        b = np.asarray(get_world_pose(f"{ROBOT_ROOT}/right_hand_Link2_1")[0])
        qq = robot.get_joint_positions()
        log(f"fingers at {which} limit: q={[round(float(qq[idx[j]]), 4) for j in FINGER_JOINTS['right']]}, "
            f"Link1_1-Link2_1 distance {np.linalg.norm(a - b):.4f} m")
    app.close()
    sys.exit(0)

for _ in range(int(args.settle_s / dt)):
    physics_step()
sim_time = 0.0

api = G1Api(stage, robot)
env = G1Env(api, args.task)
from bmk.adapters.geniesim_hook import BmkJudgeHook  # noqa: E402

hook = BmkJudgeHook()
hook.start_callback(env, None)


def geom_report(tag):
    """Where the hands are relative to the objects they touch (for checking task layouts)."""
    from isaacsim.core.utils.bounds import compute_aabb, create_bbox_cache
    from isaacsim.core.utils.xforms import get_world_pose
    cache = create_bbox_cache()
    for link in ("left_hand_base_link", "right_hand_base_link", "left_hand_Link1_1", "left_hand_Link2_1",
                 "left_wrist_yaw_link", "left_elbow_link"):
        p = get_world_pose(f"{ROBOT_ROOT}/{link}")[0]
        log(f"[{tag}] {link}: {np.round(np.asarray(p, dtype=float), 3).tolist()}")
    for path in ("/World/Aligned/Collision/WallCounterSurface", "/World/Objects/Microwave",
                 "/World/Objects/Microwave/Model/Links/door"):
        if stage.GetPrimAtPath(path).IsValid():
            bb = compute_aabb(cache, prim_path=path)
            log(f"[{tag}] aabb {path}: lo {np.round(bb[:3], 3).tolist()} hi {np.round(bb[3:], 3).tolist()}")


if os.environ.get("G1_GEOM"):
    geom_report("start")

# ---------------------------------------------------------------- cameras / video
annots = {}
if need_render:
    import omni.replicator.core as rep
    from pxr import Gf, UsdGeom
    cams = {}
    head = f"{ROBOT_ROOT}/d435_link/head_cam"
    if stage.GetPrimAtPath(head).IsValid():
        cams["head"] = head
    if args.video:
        cam = UsdGeom.Camera.Define(stage, "/World/EvalCams/third")
        cam.CreateFocalLengthAttr(16.0)
        cam.CreateHorizontalApertureAttr(20.955)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.02, 200))
        third_op = UsdGeom.Xformable(cam.GetPrim()).AddTransformOp()

        def place_third_cam():
            """1.6 m behind-left of the robot, looking at a point 0.8 m in front of it (follows a walking robot)."""
            from isaacsim.core.utils.xforms import get_world_pose
            p, qw = get_world_pose(f"{ROBOT_ROOT}/pelvis")
            yaw = 2 * math.atan2(float(qw[3]), float(qw[0]))
            fwd = np.array([math.cos(yaw), math.sin(yaw), 0.0])
            left = np.array([-fwd[1], fwd[0], 0.0])
            if FLOATING:     # straight behind and above: a side offset puts the camera inside walls in corridors
                eye = np.asarray(p) - 1.6 * fwd + np.array([0, 0, 1.0])
            else:
                eye = np.asarray(p) - 1.3 * fwd + 0.9 * left + np.array([0, 0, 0.9])
            tgt = np.asarray(p) + 0.8 * fwd + np.array([0, 0, 0.1])
            third_op.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*tgt), Gf.Vec3d(0, 0, 1)).GetInverse())

        place_third_cam()
        cams["third"] = "/World/EvalCams/third"
    for name, path in cams.items():
        rp = rep.create.render_product(path, (640, 480))
        an = rep.AnnotatorRegistry.get_annotator("rgb")
        an.attach([rp])
        annots[name] = an
    log(f"cameras {list(cams)}")


def render_frames():
    """Render without stepping physics, return {cam: HxWx3 uint8}."""
    import omni.replicator.core as rep
    t_before = sim.current_time
    if FLOATING and "third" in annots:
        place_third_cam()
    # Render without stepping physics. pause -> rep.orchestrator.step -> play advanced physics by one rendering_dt
    # behind the hook; SimulationContext.render() steps nothing but left the replicator annotators empty in the
    # BMK5 3-camera check. With playSimulations off, orchestrator.step(delta_time=0) renders fresh frames and
    # steps 0 physics (BMK5 measurement, tools/g1/interface_check.py --render-mode, 2026-11-24).
    import carb
    st = carb.settings.get_settings()
    st.set_bool("/app/player/playSimulations", False)
    try:
        rep.orchestrator.step(rt_subframes=1, delta_time=0.0, pause_timeline=False)
    finally:
        st.set_bool("/app/player/playSimulations", True)
    if abs(sim.current_time - t_before) > 1e-9:
        log(f"WARNING: rendering advanced physics time {t_before:.4f} -> {sim.current_time:.4f}")
    out = {}
    for name, an in annots.items():
        img = an.get_data()
        if img is not None and getattr(img, "size", 0):
            out[name] = np.asarray(img)[..., :3].astype(np.uint8)
    return out


# ---------------------------------------------------------------- policy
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
        p, q = get_world_pose(f"{ROBOT_ROOT}/{link}")
        t["hands"][side] = [*map(float, p), *map(float, q)]
    for oid, art in api.articulat_objects.items():
        t.setdefault("joints", {})[oid] = [float(v) for v in art.get_joint_positions()]
    return t


def observe(step, frames):
    p, q = api._get_articulation().get_world_pose()
    obs = {"t": round(hook._t_now or 0.0, 4), "step": step, "task": args.task, "level": args.level,
           "instruction": task_info.get("instruction_zh") or task_info.get("instruction_en", ""),
           "joint_names": names, "q": [float(v) for v in robot.get_joint_positions()],
           "dq": [float(v) for v in robot.get_joint_velocities()],
           "base_pose": [*map(float, p), *map(float, q)]}
    if args.cams:
        obs["images"] = {c: {"shape": list(frames[c].shape), "data": frames[c].tobytes()}
                         for c in args.cams.split(",") if c in frames}
    if args.truth:
        obs["truth"] = truth()
    return obs


# ---------------------------------------------------------------- episode
video_dir = Path(args.video) if args.video else None
frame_log = []
vid_every = max(1, int(round(args.control_hz / args.video_fps)))
target = ctrl["target"].copy() if FLOATING else robot.get_joint_positions().copy()
step, done, end_reason, t_wall = 0, False, "max_s", time.time()
n_ctrl_max = int(args.max_s * args.control_hz)
try:
    while step < n_ctrl_max and not done:
        frames = render_frames() if (args.cams or (video_dir and step % vid_every == 0)) else {}
        if video_dir and frames:
            from PIL import Image
            for name, img in frames.items():
                d = video_dir / name
                d.mkdir(parents=True, exist_ok=True)
                Image.fromarray(img).save(d / f"{len(frame_log):05d}.png")
            frame_log.append(round(hook._t_now or 0.0, 4))
        rows = [target]
        if client is not None:
            client.send(msgpack.packb(observe(step, frames), use_bin_type=True))
            act = msgpack.unpackb(client.recv(), raw=False)
            if act.get("done"):
                done, end_reason = True, "policy_done"
            if act.get("q"):
                jn = act.get("joint_names") or names
                rows = []
                for r in act["q"]:
                    row = target.copy()
                    for n, v in zip(jn, r):
                        if n in idx:
                            row[idx[n]] = float(v)
                    rows.append(row)
            bv = act.get("base_vel")
            if bv is not None and FLOATING:
                bv = np.atleast_2d(np.asarray(bv, dtype=float))
                if not act.get("q"):
                    rows = [target.copy() for _ in range(len(bv))]
                bv_rows = [bv[min(k, len(bv) - 1)] for k in range(len(rows))]
            else:
                bv_rows = [ctrl["base_vel"]] * len(rows)
        else:
            bv_rows = [ctrl["base_vel"]]
        for row, bvel in zip(rows, bv_rows):
            target = row
            if FLOATING:             # legs / waist stay with the walking policy
                target[loco.i_leg] = ctrl["target"][loco.i_leg]
                target[loco.i_waist] = ctrl["target"][loco.i_waist]
                ctrl["target"], ctrl["base_vel"] = target, np.asarray(bvel, dtype=float)
            robot.apply_action(ArticulationAction(joint_positions=target))
            for _ in range(per_ctrl):
                physics_step(api)
            hook.step_callback(env, None)
            env.current_step += 1
            step += 1
            if hook.judge is not None and hook.judge.done:
                done, end_reason = True, "judge_done"
                break
            if step >= n_ctrl_max:
                break
except Exception as e:  # keep the verdict even if the policy link dies
    end_reason = f"error: {type(e).__name__}: {e}"
    log(end_reason)
finally:
    if os.environ.get("G1_GEOM"):
        geom_report("end")
    hook.end_callback(env, None, reason=None if not end_reason.startswith("error") else end_reason)
    res = json.loads((hook.out_dir / "result.json").read_text(encoding="utf-8"))
    res["runner"] = {"task": args.task, "level": args.level, "robot_usd": args.robot_usd, "policy": args.policy,
                     "end": end_reason, "control_steps": step, "sim_s": round(sim_time, 3),
                     "wall_s": round(time.time() - t_wall, 1), "physics_hz": args.physics_hz,
                     "control_hz": args.control_hz, "video": str(video_dir) if video_dir else None,
                     "base": args.base, "loco": args.loco if FLOATING else None,
                     "foot_material_prims": FOOT_PRIMS if FLOATING else None,
                     "physics_settings": SIM_SETTINGS or "scene", "manifest": manifest_report}
    (hook.out_dir / "result.json").write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
    if video_dir:
        (video_dir / "frames.json").write_text(json.dumps({"t": frame_log, "fps": args.video_fps}), encoding="utf-8")
    r = res.get("result") or {}
    log(f"done: {end_reason}, {step} control steps, sim {sim_time:.2f} s; judge success={r.get('success')} "
        f"end_reason={r.get('end_reason')} tags={r.get('failure_tags')}; errors={res.get('errors', [])[:3]}")
    log(f"RESULT_DIR {hook.out_dir}")
    if client is not None:
        client.close()
    app.close()
