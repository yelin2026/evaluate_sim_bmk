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
            "base_pose": [x, y, yaw_deg] (world), "ee_pose": {"left"/"right": [x,y,z,qw,qx,qy,qz]} ({side}_arm_link7,
            world), "hand": {"left"/"right": closure 0..1 measured from the index MCP joint},
            "base_link_pose": [x,y,z,qw,qx,qy,qz] (world),
            "images" (--cams), "depth" (--depth, uint16 mm), "cameras" (K, width, height, pose_base = the optical
            frame in base_link), "truth" (--truth only: objects, hands)}
  action = {"joint_names": [...], "q": [[...], ...]}   absolute joint targets (torso / arms / hand), one row per step
           optional "base": rows of [x, y, yaw_deg] world base targets (rate-limited: BASE_V m/s, BASE_W deg/s)
           optional "hand": rows of closure 0..1 between the hand presets of the --hand-cfg file; a row is a number
           (every hand) or {"left": c, "right": c} ("grasp_type": power | pinch, or {"left": .., "right": ..}),
           optional "done": true
  chunk length = max rows over the fields; a shorter field holds its last row.

Hands: with configs/r1pro_dual_wuji.json (tools/r1pro/make_dual_hand_cfg.py) both Wuji Hand 2.2 hands are driven,
with configs/r1pro_hand.json only the right one, with configs/r1pro_gripper.json the R1 Pro's own parallel gripper.
The Agent2Act policy for this robot is tools/r1pro/a2a/ (bridge + configs), the way tools/g1/a2a/ does it for the G1.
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
ap.add_argument("--robot-usd", default="", help="replace /World/Robot's reference, e.g. the two-hand build "
                                                "r1pro_wuji_dual.usda in a task file written for one hand")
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
ap.add_argument("--cams", default="", help="comma list of robot cameras sent to the policy: head, left_wrist, right_wrist")
ap.add_argument("--depth", action="store_true", help="also send depth (uint16 mm) for cameras whose spec has depth")
ap.add_argument("--interface", default=str(ROOT / "configs/r1pro_interface.yaml"),
                help="policy interface spec (camera mounts and intrinsics)")
ap.add_argument("--video", default="")
ap.add_argument("--video-fps", type=float, default=10.0)
ap.add_argument("--video-cams", default="third,hand",
                help="recorded views: third, hand (follow view of the right hand) and / or robot cameras (head, ...). A robot "
                     "camera that is not in --cams is only recorded, the policy never gets it")
ap.add_argument("--video-size", default="640x480", help="WxH of the recorded views (policy cameras keep their own size)")
ap.add_argument("--physics-settings", default="canonical", choices=["canonical", "scene"])
args = ap.parse_args()

os.environ.setdefault("BMK_OUT", str(ROOT / "out/runs_r1pro"))
os.environ.setdefault("BMK_SNAPSHOT", "0")
os.environ.setdefault("BMK_REACH", "0")
os.environ.setdefault("BMK_CONTROL_HZ", str(args.control_hz))
HAND_CFG = json.loads(Path(args.hand_cfg).read_text()) if Path(args.hand_cfg).exists() else {}
CAM_SPECS = {}
if Path(args.interface).exists():
    import yaml
    _iface = yaml.safe_load(Path(args.interface).read_text(encoding="utf-8")) or {}
    for _k, _v in (_iface.get("cameras") or {}).items():
        CAM_SPECS[_k] = {**(_iface["cameras"][_v["same_as"]] if "same_as" in _v else {}),
                         **{kk: vv for kk, vv in _v.items() if kk != "same_as"}}
POLICY_CAMS = [c for c in args.cams.split(",") if c]
REC_CAMS = [c for c in args.video_cams.split(",") if c] if args.video else []
REC_ROBOT = [c for c in REC_CAMS if c not in ("third", "hand") and c not in POLICY_CAMS]


def cam_spec(name):
    """spec of a robot camera; "<camera>_hd" = the same camera recorded at --video-size next to the policy's own image"""
    return CAM_SPECS.get(name) or CAM_SPECS.get(name.removesuffix("_hd"))


REC_SIZE = tuple(int(v) for v in args.video_size.lower().split("x"))
# the hook's open / closed joint and its open end: Wuji index MCP flexion (open = lower limit side, the default) or the
# R1 Pro gripper finger (configs/r1pro_gripper.json: open = upper limit 0.05 m)
os.environ.setdefault("BMK_GRIP_OPEN", HAND_CFG.get("grip_open", "lower"))
os.environ.setdefault("BMK_GRIP_DELTA", str(HAND_CFG.get("grip_delta", 0.45)))
# configs/r1pro_gripper_both.json: the left gripper is driven and judged too (room_sweep: the left hand holds the dustpan)
LEFT = HAND_CFG.get("left") or {}
if LEFT:
    os.environ.setdefault("BMK_R1_GRIP_JOINT_L", LEFT["grip_joint"])
if HAND_CFG.get("ee_offset"):
    os.environ.setdefault("BMK_EE_OFFSET", json.dumps({"right": HAND_CFG["ee_offset"],
                                                       **({"left": LEFT["ee_offset"]} if LEFT else {})}))
if HAND_CFG.get("ee_approach"):
    os.environ.setdefault("BMK_EE_APPROACH", HAND_CFG["ee_approach"])
if HAND_CFG.get("grip_joint"):
    os.environ.setdefault("BMK_R1_GRIP_JOINT", HAND_CFG["grip_joint"])
sys.path.insert(0, str(Path(__file__).resolve().parent))
from hand_reading import closure  # noqa: E402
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
if args.robot_usd:        # swap the robot build (one hand / two hands / gripper) without rewriting the task file
    _rp = stage.GetPrimAtPath(ROBOT_ROOT)
    _refs = _rp.GetMetadata("references")
    _old = [r.assetPath for r in (_refs.prependedItems if _refs else [])] + \
           [r.assetPath for r in (_refs.explicitItems if _refs else [])]
    _rp.GetReferences().ClearReferences()
    _rp.GetReferences().AddReference(str(Path(args.robot_usd).resolve()))
    for _ in range(5):
        app.update()
    log(f"robot USD {_old} -> {args.robot_usd}")
with Usd.EditContext(stage, stage.GetSessionLayer()):     # the vendor model carries a 1 cm TCP marker ball: it showed up in the wrist image
    for _p in Usd.PrimRange(stage.GetPrimAtPath(ROBOT_ROOT)):
        if _p.GetName() == "VisualSphere" and _p.IsA(UsdGeom.Imageable):
            UsdGeom.Imageable(_p).MakeInvisible()
layer_data = stage.GetRootLayer().customLayerData
init_deg = dict(layer_data.get("init_joint_positions_deg", {}))
if args.init_arms == "tucked":
    # 12-07 NAV-1 L0: the task files' parked left arm (|y| 0.58 m) touched a shelf from t = 0 and snagged the base
    init_deg.update({f"{s_}_arm_joint{k}": 0.0 for s_ in ("left", "right") for k in range(1, 8)})
task_info = dict(stage.GetPrimAtPath("/World/Task").GetCustomDataByKey("task") or {}) \
    if stage.GetPrimAtPath("/World/Task").IsValid() else {}
instr = task_info.get("instruction_en") or args.task

if LEFT.get("finger_kp"):
    # the robot USD gives only the right gripper its tuned finger drives and friction (generative-sim-bmk
    # tools/build_r1pro_wuji.py); the left one keeps OmniGibson's 1e7 N/m position drive, which shot the dustpan's handle
    # out of the jaw (12-16 room_sweep v5). Same values on both
    from pxr import UsdShade
    mat = UsdShade.Material.Define(stage, "/World/PhysicsMaterials/left_gripper")
    pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    pm.CreateStaticFrictionAttr().Set(LEFT["finger_mu"])
    pm.CreateDynamicFrictionAttr().Set(LEFT["finger_mu"])
    _n = [0, 0]
    for prim in Usd.PrimRange(stage.GetPrimAtPath(ROBOT_ROOT)):
        if prim.GetName().startswith("left_gripper_finger_joint"):
            d = UsdPhysics.DriveAPI.Apply(prim, "linear")
            d.CreateStiffnessAttr().Set(LEFT["finger_kp"])
            d.CreateDampingAttr().Set(LEFT["finger_kd"])
            d.CreateMaxForceAttr().Set(LEFT["finger_force"])
            _n[0] += 1
        elif prim.GetName().startswith("left_gripper_finger_link"):
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.strongerThanDescendants, "physics")
            _n[1] += 1
    log(f"left gripper: finger drives {_n[0]}, friction on {_n[1]} links")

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

# liquid (bmkgen pour / liq_carry: a PhysxParticleSystem in the task USD). PBD particles only simulate with GPU dynamics,
# and they go through their container's bottom unless (12-16 hotel lobby, cola bottle; generative-sim-bmk docs/FLUID.md):
#   - the scene's solver iterations are capped at the particle system's own count: the GPU solver runs the whole scene at
#     the largest count of any body (the robot's 32), 50 % of a standing bottle's cola leaked in 4 s;
#   - physics runs at 240 Hz (genie's own pour tasks do): at 120 Hz a bottle held by this arm lost 25 % on the way to the
#     cup, whatever the lift speed, iterations or CCD; 0 at 240 Hz;
# The fingers keep the robot's own 60 N: at 20 N a filled cup held by its handle sagged from 5 to 17 deg on the way (12-16).
# (At 120 Hz 60 N pressed the bottle 4 mm into the table; at 240 Hz it does not.) Cost of 240 Hz: 1.8 x the wall time of 120 Hz
FLUID = [p for p in stage.Traverse() if p.GetTypeName() == "PhysxParticleSystem"]
FLUID_HZ, FLUID_FINGER_N = 240.0, float(os.environ.get("BMK_R1_FINGER_N", "0"))      # > 0: override (N per finger)
if FLUID and args.physics_hz < FLUID_HZ:
    args.physics_hz = FLUID_HZ
    if SIM_SETTINGS is not None:
        SIM_SETTINGS["physics_dt"] = 1.0 / args.physics_hz

dt = 1.0 / args.physics_hz
per_ctrl = max(1, int(round(args.physics_hz / args.control_hz)))
sim = SimulationContext(physics_dt=dt, rendering_dt=dt * per_ctrl, stage_units_in_meters=1.0)
if SIM_SETTINGS is not None:
    log(f"physics settings canonical: {sim_settings.apply_physics_settings(stage, SIM_SETTINGS)}")
from bmk.adapters import liquid_visual  # noqa: E402
LIQUIDS = liquid_visual.build_all(stage, OBJECTS_ROOT, ROBOT_ROOT, log) if need_render else []      # for the pictures only
from bmk.adapters import render_lights  # noqa: E402
from bmk.adapters.render_hold import RenderHold  # noqa: E402
if need_render:
    render_lights.apply(stage, log)      # BMK_RENDER_LIGHTS: the room's real lights and mirror, pictures only
HOLD = RenderHold(stage, OBJECTS_ROOT, log) if need_render else None      # an object at rest is drawn still (no flashing)
n_phys = 0
if FLUID:
    import carb
    _it = min(int(p.GetAttribute("solverPositionIterationCount").Get() or 20) for p in FLUID)
    for _sp in [p for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)]:
        _px = PhysxSchema.PhysxSceneAPI.Apply(_sp)
        _px.CreateEnableGPUDynamicsAttr().Set(True)
        _px.CreateBroadphaseTypeAttr().Set("GPU")
        _px.CreateEnableEnhancedDeterminismAttr().Set(False)      # CPU-only option
        _px.CreateTimeStepsPerSecondAttr().Set(int(round(args.physics_hz)))
        _px.CreateMaxPositionIterationCountAttr().Set(_it)
        _px.CreateGpuMaxParticleContactsAttr().Set(4194304)
        _px.CreateGpuMaxRigidContactCountAttr().Set(8388608)
        _px.CreateGpuMaxRigidPatchCountAttr().Set(163840)
        _px.CreateGpuFoundLostPairsCapacityAttr().Set(2097152)
        _px.CreateGpuFoundLostAggregatePairsCapacityAttr().Set(33554432)
        _px.CreateGpuTotalAggregatePairsCapacityAttr().Set(2097152)
    # a scanned room is one mesh: PhysX's automatic contact offset grows with its size, so every wall box of the bottle got
    # contact points with the table scan below it, 2300 a step with no force in any (90 % of the episode time went into
    # reading them, 12-16)
    _n = 0
    for _p in stage.Traverse():
        if _p.HasAPI(UsdPhysics.CollisionAPI) and not str(_p.GetPath()).startswith((ROBOT_ROOT, OBJECTS_ROOT)):
            _c = PhysxSchema.PhysxCollisionAPI.Apply(_p)
            if not _c.GetContactOffsetAttr().HasAuthoredValue():
                _c.CreateContactOffsetAttr().Set(0.004)
                _c.CreateRestOffsetAttr().Set(0.0)
                _n += 1
    log(f"liquid: contact offset 4 mm on {_n} scene colliders")
    for _p in Usd.PrimRange(stage.GetPrimAtPath(ROBOT_ROOT)):
        if FLUID_FINGER_N > 0 and _p.GetName().startswith("right_gripper_finger_joint") and _p.IsA(UsdPhysics.Joint):
            UsdPhysics.DriveAPI(_p, "linear").GetMaxForceAttr().Set(FLUID_FINGER_N)
    _cs = carb.settings.get_settings()
    _cs.set_bool("/physics/suppressReadback", False)              # the judge reads the particles from USD
    _cs.set_bool("/physics/updateToUsd", True)
    _cs.set_bool("/physics/updateParticlesToUsd", True)
    if SIM_SETTINGS is not None:
        SIM_SETTINGS.update(device="cpu+gpu_dynamics", enhanced_determinism=False, pos_iters=f"max {_it}")
    log(f"liquid: GPU dynamics, {args.physics_hz:.0f} Hz, position iterations <= {_it}")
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
        # a report also comes for a pair within the contact offset that does not touch: count a touch only with an impulse
        cd_ = data[h.contact_data_offset:h.contact_data_offset + h.num_contact_data] if h.num_contact_data else ()
        imp = max((math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z) for v in (c.impulse for c in cd_)), default=0.0) / dt      # N
        rec = ENV_CONTACTS.setdefault("/".join(other.split("/")[:5]), {"n": 0, "first_t": round(sim_time, 2), "links": [],
                                                                      "touch_n": 0, "touch_t": None, "max_n": 0.0, "min_sep_m": 9.9})
        rec["n"] += 1
        rec["min_sep_m"] = round(min(rec["min_sep_m"], min((float(c.separation) for c in cd_), default=9.9)), 4)
        if imp > 0.5:
            rec["touch_n"] += 1
            rec["touch_t"] = rec["touch_t"] or [round(sim_time, 2), link.split("/")[-1]]
            rec["max_n"] = round(max(rec["max_n"], imp), 1)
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
    global sim_time, n_phys
    sim.step(render=False)
    sim_time += dt
    n_phys += 1
    for q_ in LIQUIDS:
        q_.follow(n_phys * dt, draw=n_phys % per_ctrl == 0)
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
LAST_GRASP = [None]                       # grasp type of the last action (used to read the closure back)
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


def _side_of(joint):
    """which hand a preset joint belongs to: l_/r_ are the Wuji hands, left_/right_ the R1 Pro gripper"""
    if joint.startswith(("l_", "left_")):
        return "left"
    if joint.startswith(("r_", "right_")):
        return "right"
    return "right"


def _preset(gtype, side=None):
    g = gtype if isinstance(gtype, str) else (gtype or {}).get(side) if isinstance(gtype, dict) else None
    return (HAND_CFG.get("types") or {}).get(g or HAND_CFG.get("default_type", "power")) or {}


def hand_targets(closures, gtype=None):
    """closures: one number for every hand, or {side: closure}. Returns {joint: target} for the hands in the config."""
    if np.isscalar(closures):
        closures = {s: float(closures) for s in ("left", "right")}
    out = {}
    for side, c in closures.items():
        if c is None:
            continue
        pre = _preset(gtype, side)
        o, cl = pre.get("open") or {}, pre.get("closed") or {}
        for j in set(o) | set(cl):
            if _side_of(j) != side:
                continue
            a_, b_ = float(o.get(j, cl.get(j, 0.0))), float(cl.get(j, o.get(j, 0.0)))
            out[j] = a_ + float(np.clip(c, 0, 1)) * (b_ - a_)
    return out


GRIP_JOINTS = {s: j for s, j in (HAND_CFG.get("grip_joints") or {}).items()} or \
    ({_side_of(HAND_CFG["grip_joint"]): HAND_CFG["grip_joint"]} if HAND_CFG.get("grip_joint") else {})
HAND_SIDES = sorted({_side_of(j) for t in (HAND_CFG.get("types") or {}).values()
                     for j in ((t.get("open") or {}) | (t.get("closed") or {}))})


def hand_closure(q, gtype=None):
    """measured closure 0..1 per hand: from the config's `read_joints` (the gripper: both fingers), else its grip joint"""
    out = {}
    pos = {n_: float(q[i_]) for n_, i_ in idx.items()}
    for side, j in GRIP_JOINTS.items():
        pre = _preset(gtype, side)
        c = closure((HAND_CFG.get("read_joints") or {}).get(side) or [j], pos, pre.get("open") or {}, pre.get("closed") or {})
        if c is not None:
            out[side] = c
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
    for _c in ("third", "hand"):
        if _c in REC_CAMS:
            cams[_c] = f"/World/EvalCams/{_c}"
    # robot cameras the policy sees (configs/r1pro_interface.yaml): head on the torso, one per wrist
    with Usd.EditContext(stage, stage.GetSessionLayer()):     # the task files stay untouched
        for name in POLICY_CAMS + REC_ROBOT:
            cs = cam_spec(name)
            if not cs:
                log(f"WARNING: no camera {name} in {args.interface}")
                continue
            parent = _fl(stage, ROBOT_ROOT, cs["parent_link"])
            if parent is None:
                log(f"WARNING: camera {name}: no link {cs['parent_link']} on this robot")
                continue
            path = f"{parent}/{name}_cam"
            c_ = UsdGeom.Camera.Define(stage, path)
            UsdGeom.Xformable(c_.GetPrim()).ClearXformOpOrder()
            pos, look, up = (Gf.Vec3d(*map(float, cs[k])) for k in ("mount_pos", "look_at", "up"))
            UsdGeom.Xformable(c_.GetPrim()).AddTransformOp().Set(
                Gf.Matrix4d().SetLookAt(pos, look, up).GetInverse())
            c_.GetFocalLengthAttr().Set(float(cs["focal_length_mm"]))
            c_.GetHorizontalApertureAttr().Set(float(cs["horizontal_aperture_mm"]))
            c_.GetVerticalApertureAttr().Set(float(cs["horizontal_aperture_mm"]) * cs["height"] / cs["width"])
            # scanned rooms are half-transparent points: cut at the sensor's 20 m, the environment light shone through them as
            # white (or black) grain on curtains and floor. The picture reaches 200 m like the third view's
            c_.GetClippingRangeAttr().Set(Gf.Vec2f(float(cs["clipping_m"][0]), max(200.0, float(cs["clipping_m"][1]))))
            cams[name] = path
    # extra views of the video: {"name": {"eye": [...], "tgt": [...], "f": 14, "size": [w, h]}} fixed in the world, or
    # {"name": {"link": "zed_link", "pos": [x, y, z], "f": ..}} riding on a robot link whose frame is optical (+z forward,
    # +y down: the head ZED)
    LINK_CAMS = []

    def place_link_cams():
        from isaacsim.core.utils.xforms import get_world_pose as _gwp
        for op_, link, off in LINK_CAMS:
            p_, q_ = _gwp(link)
            m_ = Gf.Matrix4d().SetRotate(Gf.Quatd(*[float(v) for v in q_]))
            d_ = lambda v: np.array(m_.TransformDir(Gf.Vec3d(*v)))
            eye = np.asarray(p_, dtype=float) + d_([float(v) for v in off])
            op_.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*(eye + d_((0.0, 0.0, 1.0)))), Gf.Vec3d(*d_((0.0, -1.0, 0.0)))).GetInverse())

    EXTRA_CAMS = json.loads(os.environ.get("BMK_R1_EXTRA_CAMS") or "{}")
    for name, c_ in EXTRA_CAMS.items():
        xc_ = UsdGeom.Camera.Define(stage, f"/World/EvalCams/{name}")
        xc_.CreateFocalLengthAttr(float(c_.get("f", 14)))
        xc_.CreateHorizontalApertureAttr(20.955)
        xc_.CreateClippingRangeAttr(Gf.Vec2f(0.02, 200))
        op_ = UsdGeom.Xformable(xc_.GetPrim()).AddTransformOp()
        if c_.get("link"):
            LINK_CAMS.append((op_, _fl(stage, ROBOT_ROOT, c_["link"]), np.array(c_.get("pos") or [0, 0, 0], float)))
        else:
            op_.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*c_["eye"]), Gf.Vec3d(*c_["tgt"]), Gf.Vec3d(0, 0, 1)).GetInverse())
        cams[name] = f"/World/EvalCams/{name}"
    for name, path in cams.items():
        cs = cam_spec(name) or {}
        if name not in POLICY_CAMS:           # recorded only: same field of view across, at the recording size
            cs = {**cs, "width": REC_SIZE[0], "height": REC_SIZE[1]}
        rp_ = rep.create.render_product(path, tuple(EXTRA_CAMS.get(name, {}).get("size") or (cs["width"], cs["height"])))
        annots[name] = {"rgb": rep.AnnotatorRegistry.get_annotator("rgb")}
        if args.depth and cs.get("depth") and name in POLICY_CAMS:
            annots[name]["depth"] = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
        for an_ in annots[name].values():
            an_.attach([rp_])
    log(f"cameras {list(cams)} (policy: {[c for c in POLICY_CAMS if c in cams]})")


TIMING = {"render": 0.0, "video_save": 0.0, "policy_wait": 0.0}      # wall seconds, into result.json runner.timing


def render_frames():
    t0 = time.time()
    try:
        return _render_frames()
    finally:
        TIMING["render"] += time.time() - t0


def _render_frames():
    import carb
    import omni.replicator.core as rep
    if HOLD is not None:
        HOLD.update()
    if "third" in annots:
        place_third_cam()
        place_link_cams()
    st = carb.settings.get_settings()
    st.set_bool("/app/player/playSimulations", False)
    try:
        rep.orchestrator.step(rt_subframes=1, delta_time=0.0, pause_timeline=False)
    finally:
        st.set_bool("/app/player/playSimulations", True)
    out = {}
    LAST_DEPTH.clear()
    for name, a in annots.items():
        img = a["rgb"].get_data()
        if img is not None and getattr(img, "size", 0):
            out[name] = np.asarray(img)[..., :3].astype(np.uint8)
        if "depth" in a:
            d = a["depth"].get_data()
            if d is not None and getattr(d, "size", 0):
                d = np.asarray(d, dtype=np.float32)
                far = float((cam_spec(name) or {}).get("clipping_m", (0, 20.0))[1])
                LAST_DEPTH[name] = np.where(d > far, np.inf, d)       # the picture reaches further than the depth sensor
    return out


LAST_DEPTH = {}
OPTICAL = np.diag([1.0, -1.0, -1.0])      # USD camera (looks along -z, +y up) -> optical (+x right, +y down, +z fwd)


def _T(pos, quat_wxyz):
    w, x, y, z = (float(v) for v in quat_wxyz)
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, np.asarray(pos, float)
    return T


def camera_states():
    """{cam: {K, width, height, pose_base}} for the policy cameras; pose_base = optical frame in base_link"""
    from isaacsim.core.utils.xforms import get_world_pose
    out = {}
    if not cams:
        return out
    Tb = _T(*get_world_pose(api.link_path("base_link")))
    Tb_inv = np.eye(4)
    Tb_inv[:3, :3] = Tb[:3, :3].T
    Tb_inv[:3, 3] = -Tb[:3, :3].T @ Tb[:3, 3]
    for name in POLICY_CAMS:
        cs, path = CAM_SPECS.get(name), cams.get(name)
        if not cs or not path:
            continue
        Tc = Tb_inv @ _T(*get_world_pose(path))
        Tc[:3, :3] = Tc[:3, :3] @ OPTICAL
        q = _quat_of(Tc[:3, :3])
        out[name] = {"K": cs["K"], "width": int(cs["width"]), "height": int(cs["height"]),
                     "pose_base": [*map(float, Tc[:3, 3]), *q]}
    return out


def _quat_of(R):
    """rotation matrix -> quaternion w, x, y, z"""
    t = float(np.trace(R))
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return [0.25 * s, float(R[2][1] - R[1][2]) / s, float(R[0][2] - R[2][0]) / s, float(R[1][0] - R[0][1]) / s]
    i = int(np.argmax([R[0][0], R[1][1], R[2][2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(max(1e-12, 1.0 + R[i][i] - R[j][j] - R[k][k])) * 2
    q = [0.0] * 4
    q[0] = float(R[k][j] - R[j][k]) / s
    q[i + 1], q[j + 1], q[k + 1] = 0.25 * s, float(R[j][i] + R[i][j]) / s, float(R[k][i] + R[i][k]) / s
    return q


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
        if not api.has_link(link):
            continue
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
        if not api.has_link(link):
            continue
        p, qq = get_world_pose(api.link_path(link))
        obs["ee_pose"][side] = [*map(float, p), *map(float, qq)]
    p, qq = get_world_pose(api.link_path("base_link"))
    obs["base_link_pose"] = [*map(float, p), *map(float, qq)]     # IK chain base (URDF base_link), world
    obs["hand"] = hand_closure(q, LAST_GRASP[0])
    if frames and POLICY_CAMS:
        obs["images"] = {c: {"shape": list(frames[c].shape), "encoding": "raw_rgb8", "data": frames[c].tobytes()}
                         for c in POLICY_CAMS if c in frames}
        obs["cameras"] = camera_states()
        if args.depth and LAST_DEPTH:
            obs["depth"] = {c: {"shape": list(d.shape), "encoding": "raw_uint16_mm",
                                "data": np.clip(d * 1000.0, 0, 65535).astype(np.uint16).tobytes()}
                            for c, d in LAST_DEPTH.items() if c in POLICY_CAMS}
    if args.truth:
        obs["truth"] = truth()
    return obs


video_dir = Path(args.video) if args.video else None
frame_log = []
vid_every = max(1, int(round(args.control_hz / args.video_fps)))


# PNG encoding + the shared file system take as long as the physics: done by a few threads next to the simulation
VIDEO_POOL, VIDEO_JOBS = None, []
VIDEO_PENDING_MAX = 64


def _write_png(img, path):
    from PIL import Image
    Image.fromarray(img).save(path, compress_level=1)


def save_video(frames):
    global VIDEO_POOL
    t0 = time.time()
    if VIDEO_POOL is None:
        from concurrent.futures import ThreadPoolExecutor
        VIDEO_POOL = ThreadPoolExecutor(4)
    for name, img in frames.items():
        d = video_dir / name
        d.mkdir(parents=True, exist_ok=True)
        VIDEO_JOBS.append(VIDEO_POOL.submit(_write_png, img, d / f"{len(frame_log):05d}.png"))
    while len(VIDEO_JOBS) > VIDEO_PENDING_MAX:
        VIDEO_JOBS.pop(0).result()
    frame_log.append(round(hook._t_now or 0.0, 4))
    TIMING["video_save"] += time.time() - t0


def finish_video():
    """wait for the frames still being written; the first write error is raised"""
    t0 = time.time()
    while VIDEO_JOBS:
        VIDEO_JOBS.pop(0).result()
    TIMING["video_save"] += time.time() - t0


step, done, end_reason, t_wall = 0, False, "max_s", time.time()
TRACE = [n for n in names if n.startswith(("torso_joint", "left_arm_joint", "right_arm_joint", "base_footprint"))
         or n in set(GRIP_JOINTS.values()) | {"r_thumb_mcp", "l_thumb_mcp"}
         | {j for js in (HAND_CFG.get("read_joints") or {}).values() for j in js}]
STATES = open(hook.out_dir / "r1_states.jsonl", "w", buffering=1) if os.environ.get("R1_STATES", "1") == "1" else None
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
            t0_ = time.time()
            act = msgpack.unpackb(client.recv(), raw=False)
            TIMING["policy_wait"] += time.time() - t0_
            if act.get("done"):
                done, end_reason = True, "policy_done"
            if act.get("grasp_type") is not None:
                LAST_GRASP[0] = act["grasp_type"]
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
                        cl = ({s: float(v) for s, v in hv.items()} if isinstance(hv, dict)
                              else float(hv) if np.isscalar(hv) else float(hv[-1]))
                        for n, v in hand_targets(cl, act.get("grasp_type")).items():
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
    try:
        finish_video()
    except Exception as e:
        log(f"WARNING: video frames not written: {type(e).__name__}: {e}")
    hook.end_callback(env, None, reason=None if not end_reason.startswith("error") else end_reason)
    res = json.loads((hook.out_dir / "result.json").read_text(encoding="utf-8"))
    res["runner"] = {"robot": "r1pro_gripper" if HAND_CFG.get("end_effector") == "gripper" else "r1pro_wuji", "task": args.task, "scene": str(usd), "policy": args.policy, "end": end_reason,
                     "control_steps": step, "sim_s": round(sim_time, 3), "wall_s": round(time.time() - t_wall, 1), "timing": {k: round(v, 1) for k, v in TIMING.items()},
                     "physics_hz": args.physics_hz, "control_hz": args.control_hz, "start": START,
                     "base_end": [round(v, 4) for v in base_world()], "video": str(video_dir) if video_dir else None,
                     "physics_settings": SIM_SETTINGS or "scene", "env_contacts": ENV_CONTACTS}
    (hook.out_dir / "result.json").write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
    if video_dir:
        (video_dir / "frames.json").write_text(json.dumps({"t": frame_log, "fps": args.video_fps}), encoding="utf-8")
        if os.environ.get("BMK_FLICKER_CHECK", "1") != "0":
            try:
                from tools.flicker_check import check_recording
                check_recording(video_dir, args.video_fps, log)
            except Exception as e:      # a check of the pictures never costs the episode's result
                log(f"WARNING: flicker check failed: {type(e).__name__}: {e}")
    r = res.get("result") or {}
    log(f"done: {end_reason}, {step} control steps, sim {sim_time:.2f} s; judge success={r.get('success')} "
        f"end_reason={r.get('end_reason')} tags={r.get('failure_tags')}; env contacts {list(ENV_CONTACTS)[:5]}")
    log(f"RESULT_DIR {hook.out_dir}")
    if client is not None:
        client.close()
    app.close()
