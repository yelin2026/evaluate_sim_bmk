"""Run one evaluation episode of a Kosmo task scene with the Unitree G1 (Dex1 gripper) in plain Isaac Sim,
judged online by the same BmkJudgeHook that runs inside Genie Sim (bmk/adapters/geniesim_hook.py).

Run inside the geniesim4 container with the system python (it has isaacsim + msgpack + jsonschema):
  python3 $MSS_CTR/tools/g1/run_episode.py --task open_microwave --level L0 --policy localhost:18994
Host-side wrapper: tools/g1/bench.sh (syncs the code, starts a policy server, prints the verdict).

Scene: <kosmo>/tasks/<task>/<level>.usda (built by kosmo/build_tasks.py with the Dex3 hand) or --scene <usd> (same
layout, e.g. a generative-sim-bmk G1 task); the robot reference is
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
           only with --base floating, clipped to the interface limits). See tools/g1/README_loco.md.
           optional "gripper": rows of [left, right], 0 open .. 1 closed (overrides finger entries of "q")
           optional "ee": {"left"/"right": rows of [x, y, z, qw, qx, qy, qz]} palm poses in the pelvis frame (IK
           per row, tools/g1/arm_ik.py), optional "ee_duration_s": straight-line palm move to the first row
           chunk length = max rows over q / gripper / base_vel / ee; a shorter field holds its last row
Interface g1-bmk/0.1 (configs/g1_interface.yaml, docs/g1_interface.md) adds to obs: interface, instruction_en,
base_vel, imu, gripper, images[cam].encoding, depth (--depth), cameras[cam] = {K, width, height, pose_pelvis}.
With --base floating the robot is the floating-base Dex1 G1. Default --loco-ctrl sonic: NVIDIA GEAR-SONIC
(tools/g1/sonic.py, planner + encoder + decoder at 50 Hz on 200 Hz physics) walks and balances, waist / arm entries of
"q" are its upper-body reference and the arms are PD-driven to them (--sonic-arms direct); see tools/g1/README_sonic.md.
--loco-ctrl policy1: Unitree's lower-body policy (tools/g1/loco.py, README_loco.md); leg / waist entries are ignored.
Obs then adds ee_pose (palm poses, pelvis frame) and ee_ik; a fall (tilt > 60 deg, 0.4 s) ends the episode.
Floating base also: action "base_goal" [dx, dy, dyaw] relative to the pelvis pose when it arrives (genie_sim wheels
POSE_DELTA semantics; closed loop until reached, then held; an explicit base_vel cancels it), obs goal_active,
goal_done, goal_err (goal - pose, current pelvis frame), odom (pose relative to the last goal's anchor or the start),
tilt_deg, fall_risk (tools/g1/base_goal.py).
ARM_CONTACT_STOP=1 (default off; action "arm_contact_stop": true | false | side | [sides] switches it per episode): an
arm link (shoulder .. hand / fingers) touching furniture (a static or kinematic collider, or a rigid body heavier than
ARM_CONTACT_KG, default 2 kg; static / kinematic ones only from ARM_CONTACT_MIN_SIZE, 0.3 m, so the light objects being
grasped and the small frozen store props do not count) with a contact force of at least ARM_CONTACT_N (60 N; grazing
the table top while grasping an item on it does not count) freezes that arm's 7 joints at the measured
pose, ignoring the client's rows for them, until the action "arm_release": true | side | [sides]; the side re-arms after
ARM_CONTACT_CLEAR_S (0.2 s) without contact. ARM_LAG_STOP=<rad> (default off) also freezes an arm whose joint lags its
target by more than that for 0.08 s. obs "arm_blocked": {side: null | {"t", "with", "how"}}; result.json
runner.arm_stops. Why: a hand pushing on a shelf / table drove the SONIC pelvis 15-19 cm (squatting or standing);
frozen on contact it stays at 1-2 cm (tools/g1/squat_reach_bench.py, 12-08).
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
ap.add_argument("--scene", default="", help="task scene USD (e.g. a generative-sim-bmk G1 task, same layout as "
                "kosmo/build_tasks.py writes); default <kosmo>/tasks/<task>/<level>.usda. --task / --level stay the names")
ap.add_argument("--assets-root", default="", help="genie_sim assets root for the manifest check (default: two levels "
                "above --kosmo, i.e. /geniesim_assets)")
ap.add_argument("--robot-usd", default="", help="default: Dex1 base-fix USD, or the floating Dex1 USD with --base floating")
ap.add_argument("--base", default="fixed", choices=["fixed", "floating"], help="floating = walking G1 (needs --loco)")
ap.add_argument("--loco", default="/geniesim_assets/robot/unitree_g1/loco_policy/policy1.npz",
                help="walking policy weights (.npz exported from Unitree's whole-body policy.onnx), used with --base floating")
ap.add_argument("--loco-ctrl", default="sonic", choices=["policy1", "sonic"],
                help="floating base controller: policy1 (Unitree lower-body policy, --loco) | sonic (NVIDIA GEAR-SONIC "
                     "whole-body controller + kinematic planner, tools/g1/sonic.py)")
ap.add_argument("--sonic-models", default="/geniesim_assets/robot/unitree_g1/sonic", help="GEAR-SONIC onnx directory")
ap.add_argument("--sonic-gains", default="rax", help="rax | train (tools/g1/sonic.py GAIN_SETS)")
ap.add_argument("--sonic-armature", default="train", help="train | zero")
ap.add_argument("--sonic-arms", default="direct", choices=["sonic", "direct"],
                help="arm targets: sonic (SONIC tracks the arm reference) | direct (joint PD on the policy's arm targets)")
ap.add_argument("--sonic-walk-mode", type=int, default=1,
                help="planner mode while moving: 1 slowWalk (target_vel = |v| clipped 0.2-0.8), 2 walk, 21 objectCarrying")
ap.add_argument("--sonic-arm-kp-scale", type=float, default=6.0, help="scale of the arm PD stiffness (damping by sqrt)")
ap.add_argument("--start-pose", default="", help='"x,y,yaw_deg" instead of the task file\'s robot pose (floating: '
                "set at spawn; fixed: the robot root and its world-fixed root_joint are moved in the session layer)")
ap.add_argument("--policy", default="none", help="host:port of the policy websocket server, or none (hold pose)")
ap.add_argument("--max-s", type=float, default=40.0, help="episode limit in simulated seconds")
ap.add_argument("--physics-hz", type=float, default=None, help="default 120 (fixed) / 200 (floating, the walking policy's rate)")
ap.add_argument("--control-hz", type=float, default=None, help="default 30 (fixed) / 25 (floating: 200 Hz / 8)")
ap.add_argument("--settle-s", type=float, default=0.5, help="physics settling before the episode clock starts")
ap.add_argument("--grip-open", default="lower", help="which finger-joint limit is open (upper|lower); Dex1: lower (probe 2026-11-24: lower 0.12 m apart, upper 0.045 m)")
ap.add_argument("--cams", default="", help="comma list of cameras sent to the policy: head, left_wrist, right_wrist")
ap.add_argument("--depth", action="store_true", help="also send depth for cameras whose interface spec has depth (head)")
ap.add_argument("--interface", default=str(Path(__file__).resolve().parent.parent.parent / "configs/g1_interface.yaml"),
                help="policy interface spec (cameras, limits)")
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
import yaml  # noqa: E402
IFACE = yaml.safe_load(Path(args.interface).read_text(encoding="utf-8"))
CAM_SPECS = {k: dict(v) for k, v in IFACE["cameras"].items()}
for _k, _v in CAM_SPECS.items():
    if "same_as" in _v:
        CAM_SPECS[_k] = {**IFACE["cameras"][_v["same_as"]], **{kk: vv for kk, vv in _v.items() if kk != "same_as"}}
BASE_VEL_LIM = IFACE["action"]["limits"]["base_vel"]
POLICY_CAMS = [c for c in args.cams.split(",") if c]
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
_app_cfg = {"headless": True, "renderer": "RayTracedLighting", "width": 640, "height": 480}
if os.environ.get("BMK_GPU", "").strip():   # host mode with several GPUs visible (mm-dev4): pin Isaac to one card
    _g = int(os.environ["BMK_GPU"])         # (CUDA_VISIBLE_DEVICES breaks RTX there; same as bmk/adapters/geniesim_launch)
    _app_cfg.update(active_gpu=_g, physics_gpu=_g, multi_gpu=False)
    print(f"[g1] Isaac pinned to GPU {_g}", flush=True)
if os.environ.get("BMK_KIT_ARGS", "").split():    # Kit 追加设置（本机 Kit 缓存等，tools/kosmo/local_kit_cache.sh）
    _app_cfg["extra_args"] = os.environ["BMK_KIT_ARGS"].split()
    print(f"[g1] Kit 追加参数 {_app_cfg['extra_args']}", flush=True)
if os.environ.get("HUB__ARGS__DETECT_ONLY", "").lower() == "true" and os.environ.get("BMK_OMNI_HUB") != "1":
    from bmk.adapters.geniesim_launch import _skip_omni_hub  # 每回合省 10.3 s（见该函数说明）  # noqa: E402
    _skip_omni_hub()
app = SimulationApp(_app_cfg)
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
usd = Path(args.scene) if args.scene else Path(args.kosmo) / "tasks" / args.task / f"{args.level}.usda"
if not usd.exists():
    sys.exit(f"no task scene {usd}")
manifest_report = None
if args.manifest != "none" and Path(args.manifest).exists():
    from bmk import manifest as bmk_manifest
    assets_root = args.assets_root or str(Path(args.kosmo).parents[1])         # .../geniesim_assets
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
if os.environ.get("BMK_INSTRUCTION"):     # 指令替换（扰动集的指令改写、语言变体；tools/g1/a2a/batch_episode.sh 设）
    task_info["instruction_zh"] = task_info["instruction_en"] = os.environ["BMK_INSTRUCTION"]
    log(f"instruction override: {os.environ['BMK_INSTRUCTION'][:120]}")

# Dex3 -> Dex1: an explicit reference list in the (strongest) session layer replaces the task file's prepend.
with Usd.EditContext(stage, stage.GetSessionLayer()):
    stage.GetPrimAtPath(ROBOT_ROOT).GetReferences().SetReferences([Sdf.Reference(args.robot_usd)])
for _ in range(5):
    app.update()
if args.start_pose and not FLOATING:
    # fixed base: the pelvis is welded to the world by root_joint (localPos0 = world position); move both in the
    # session layer before physics starts, keep the task file's height. Task files stay untouched.
    from pxr import Gf
    sx, sy, syaw = (float(v) for v in args.start_pose.split(","))
    rp = stage.GetPrimAtPath(ROBOT_ROOT)
    op = rp.GetAttribute("xformOp:transform:pose")
    z0 = float(op.Get().ExtractTranslation()[2]) if op and op.Get() is not None else 0.793
    rot = Gf.Rotation(Gf.Vec3d(0, 0, 1), syaw)
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        op.Set(Gf.Matrix4d().SetRotate(rot) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(sx, sy, z0)))
        rj = stage.GetPrimAtPath(f"{ROBOT_ROOT}/root_joint")
        rj.GetAttribute("physics:localPos0").Set(Gf.Vec3f(sx, sy, z0))
        rj.GetAttribute("physics:localRot0").Set(Gf.Quatf(rot.GetQuat()))
    for _ in range(3):
        app.update()
    log(f"fixed base moved to start pose x={sx:.3f} y={sy:.3f} yaw={syaw:.1f} deg (z {z0:.3f}, session layer)")

# Contact reports must be on before physics starts: adding the API later rebuilds the articulations.
n_contact = 0
for root in ((OBJECTS_ROOT,) if os.environ.get("LOCO_NO_CONTACT") == "1" else (ROBOT_ROOT, OBJECTS_ROOT)):
    rp = stage.GetPrimAtPath(root)
    for prim in (Usd.PrimRange(rp) if rp and rp.IsValid() else []):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            if not prim.HasAPI(PhysxSchema.PhysxContactReportAPI):
                PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.0)
            n_contact += 1
OBJ_VEL_ITERS = int(os.environ.get("OBJ_VEL_ITERS", 4))   # floating base, see below
if FLOATING:
    from tools.g1 import loco as loco_mod
    FOOT_PRIMS = loco_mod.configure_usd(stage, ROBOT_ROOT)
    if args.loco_ctrl == "sonic":
        from tools.g1 import sonic as sonic_mod
        sonic_mod.configure_usd(stage, ROBOT_ROOT)
    log(f"foot friction material (1.0 / 1.0, combine max) bound to {FOOT_PRIMS} only")
    # Scene articulations at 200 Hz: the free-standing microwave (velocity iterations 1, the PhysX default) twists
    # on the counter and swings its door to 32.7 deg during the 0.5 s settle, before the episode starts (K01 L0;
    # fixed base at 200 Hz too, not the robot). 4 -> 1.0 deg (8 -> 0.02 deg, but PhysX warns that TGS changed how
    # more than 4 velocity iterations behave; the kettles already use 4). Only raised, floating only:
    # the fixed-base 120 Hz baseline stays as it is.
    raised = []
    rp = stage.GetPrimAtPath(OBJECTS_ROOT)
    for prim in (Usd.PrimRange(rp) if rp and rp.IsValid() else []):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            pa = PhysxSchema.PhysxArticulationAPI.Apply(prim)
            v = pa.GetSolverVelocityIterationCountAttr().Get()
            if v is None or v < OBJ_VEL_ITERS:
                pa.CreateSolverVelocityIterationCountAttr().Set(OBJ_VEL_ITERS)
                raised.append(f"{prim.GetPath()} {v}")
    log(f"scene articulations: velocity iterations raised to {OBJ_VEL_ITERS}: {raised}")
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
# Dex1 mimic compliance (sub-test): DEX1_MIMIC_NF > 0 makes the Joint2_1 -> Joint1_1 mimic a spring-damper instead
# of a hard constraint (PhysxMimicJointAPI naturalFrequency / dampingRatio).
DEX1_MIMIC_NF = float(os.environ.get("DEX1_MIMIC_NF", 0.0))
if DEX1_MIMIC_NF > 0:
    for _side in ("left", "right"):
        _jp = stage.GetPrimAtPath(f"{ROBOT_ROOT}/joints/{_side}_hand_Joint2_1")
        _jp.CreateAttribute("physxMimicJoint:rotX:naturalFrequency", Sdf.ValueTypeNames.Float).Set(DEX1_MIMIC_NF)
        _jp.CreateAttribute("physxMimicJoint:rotX:dampingRatio", Sdf.ValueTypeNames.Float).Set(
            float(os.environ.get("DEX1_MIMIC_DR", 1.0)))
    log(f"Dex1 mimic compliant: naturalFrequency {DEX1_MIMIC_NF}, dampingRatio {os.environ.get('DEX1_MIMIC_DR', 1.0)}")
sim.initialize_physics()
sim.play()
robot = SingleArticulation(ROBOT_ROOT)
# NAV_CONTACTS=1: every contact between a robot link and anything else above ENV_CONTACT_Z (feet on the floor do not
# count): shelves, walls, obstacles. Summary in result.json runner.env_contacts (nav / obstacle benchmarks).
ENV_CONTACTS, ENV_CONTACT_Z = {}, 0.08
if os.environ.get("NAV_CONTACTS") == "1":
    from omni.physx import get_physx_simulation_interface as _gpsi
    from pxr import PhysicsSchemaTools as _PST

    def _on_env_contacts(headers, data):
        for h in headers:
            a, b = str(_PST.intToSdfPath(h.actor0)), str(_PST.intToSdfPath(h.actor1))
            ra, rb = a.startswith(ROBOT_ROOT), b.startswith(ROBOT_ROOT)
            if ra == rb:
                continue
            zs = [float(data[k].position[2]) for k in range(h.contact_data_offset,
                                                            h.contact_data_offset + h.num_contact_data)]
            if not zs or max(zs) < ENV_CONTACT_Z:
                continue
            other, link = (b, a) if ra else (a, b)
            if "ankle" in link or "foot" in link:      # feet: stepping (the Kosmo shell mesh is floor + counters)
                continue
            rec = ENV_CONTACTS.setdefault(other, {"n": 0, "first_t": round(sim_time, 2), "z_max": 0.0, "links": []})
            rec["n"] += 1
            rec["z_max"] = round(max(rec["z_max"], max(zs)), 3)
            ln = link.split("/")[-1]
            if ln not in rec["links"] and len(rec["links"]) < 6:
                rec["links"].append(ln)
    _ENV_SUB = _gpsi().subscribe_contact_report_events(_on_env_contacts)
# ARM_CONTACT_STOP: arm / hand links touching furniture freeze that arm (see the module doc)
ARM_STOP = {"on": {s: os.environ.get("ARM_CONTACT_STOP") == "1" for s in ("left", "right")},
            "kg": float(os.environ.get("ARM_CONTACT_KG", 2.0)),
            "min_size": float(os.environ.get("ARM_CONTACT_MIN_SIZE", 0.3)),
            "min_n": float(os.environ.get("ARM_CONTACT_N", 60.0)), "peak_n": {"left": 0.0, "right": 0.0}, "clear_s": float(os.environ.get("ARM_CONTACT_CLEAR_S", 0.2)),
            "lag": float(os.environ.get("ARM_LAG_STOP", 0) or 0), "lag_s": 0.08,
            "last": {"left": -1.0, "right": -1.0}, "with": {"left": None, "right": None},
            "blocked": {"left": None, "right": None}, "q": {"left": None, "right": None},
            "armed": {"left": True, "right": True}, "lag_t": {"left": 0.0, "right": 0.0}, "events": [], "heavy": {}}
ARM_LINK_KEYS = ("shoulder", "elbow", "wrist", "hand", "rubber")
ARM_JOINTS_ALL = [f"{s}_{j}_joint" for s in ("left", "right") for j in ("shoulder_pitch", "shoulder_roll",
                  "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")]


def _arm_side(link):
    n = link.split("/")[-1]
    for s in ("left", "right"):
        if n.startswith(s + "_") and any(k in n for k in ARM_LINK_KEYS):
            return s
    return None


def _furniture(path):
    """static / kinematic collider at least ARM_STOP["min_size"] m along its longest side (shelf, table, counter; not
    the frozen store props: 12-08 GRS-3 the fingers brushing neighbour products froze the arm every raise), or a
    dynamic rigid body heavier than ARM_STOP["kg"] (cart; not the item being grasped). Cached per body."""
    if path in ARM_STOP["heavy"]:
        return ARM_STOP["heavy"][path]
    from pxr import UsdGeom
    prim, body = stage.GetPrimAtPath(path), None
    while prim and prim.IsValid() and not prim.IsPseudoRoot():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            body = prim
            break
        prim = prim.GetParent()
    def _size(pr):
        bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_]).ComputeWorldBound(pr).ComputeAlignedRange()
        return None if bb.IsEmpty() else bb.GetSize()

    heavy = True
    if body is None or bool(UsdPhysics.RigidBodyAPI(body).GetKinematicEnabledAttr().Get()):
        sz = _size(body if body is not None else stage.GetPrimAtPath(path))
        heavy = sz is None or max(sz[0], sz[1], sz[2]) >= ARM_STOP["min_size"]
    else:
        mass = 0.0
        for p_ in Usd.PrimRange(body):
            if p_.HasAPI(UsdPhysics.MassAPI):
                m_ = UsdPhysics.MassAPI(p_).GetMassAttr().Get()
                mass += float(m_ or 0.0)
        if mass <= 0.0:          # no authored mass: bounding-box volume x 1000 kg/m3 (a bottle ~1 kg, a cart >> 2 kg)
            sz = _size(body)
            mass = 1000.0 * float(sz[0] * sz[1] * sz[2]) if sz is not None else 0.0
        heavy = mass > ARM_STOP["kg"]
    ARM_STOP["heavy"][path] = heavy
    return heavy


if True:                     # always subscribed: the client can switch it on mid-episode ("arm_contact_stop")
    from omni.physx import get_physx_simulation_interface as _gpsi2
    from pxr import PhysicsSchemaTools as _PST2

    def _on_arm_contacts(headers, data):
        if not any(ARM_STOP["on"].values()):
            return
        force = {}                       # per side and furniture body: |sum of impulses| / physics dt this step
        for h in headers:
            a, b = str(_PST2.intToSdfPath(h.actor0)), str(_PST2.intToSdfPath(h.actor1))
            ra, rb = a.startswith(ROBOT_ROOT), b.startswith(ROBOT_ROOT)
            if ra == rb:
                continue
            link, other = (a, b) if ra else (b, a)
            side = _arm_side(link)
            if side is None or not _furniture(other):
                continue
            imp = sum((abs(float(data[k].impulse[0])) + abs(float(data[k].impulse[1])) + abs(float(data[k].impulse[2])))
                      for k in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data))
            f = force.setdefault(side, [0.0, None])
            f[0] += imp * args.physics_hz
            f[1] = f[1] or ("/".join(other.split("/")[-3:]), link.split("/")[-1])
        for side, (fn, w) in force.items():
            ARM_STOP["peak_n"][side] = max(ARM_STOP["peak_n"][side], fn)
            if fn < ARM_STOP["min_n"]:   # grazing (fingers along the table top while grasping an item on it)
                continue
            ARM_STOP["last"][side] = sim_time
            ARM_STOP["with"][side] = w + (round(fn, 1),)
    _ARM_SUB = _gpsi2().subscribe_contact_report_events(_on_arm_contacts)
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
SONIC = FLOATING and args.loco_ctrl == "sonic"
if SONIC:
    for _p in (os.environ.get("SONIC_PYLIBS", "/workspace/output/pylibs_sonic"),):   # onnxruntime (README_sonic.md)
        if os.path.isdir(_p) and _p not in sys.path:
            sys.path.append(_p)
    from tools.g1 import loco as loco_mod
    from tools.g1 import sonic as sonic_mod
    gains = sonic_mod.configure_gains(robot, args.sonic_gains, args.sonic_armature, args.sonic_arm_kp_scale)
    gains.update(loco_mod.finger_drive(robot))
    loco = sonic_mod.SonicLoco(args.sonic_models, names, arm_mode=args.sonic_arms, walk_mode=args.sonic_walk_mode)
    loco.bend_gain_hook = sonic_mod.bend_gain_hook(robot)
    loco_every = int(round(sonic_mod.CONTROL_DT * args.physics_hz))
    if abs(1.0 / args.physics_hz - sonic_mod.PHYSICS_DT) > 1e-9:
        log(f"WARNING: SONIC runs at {1 / sonic_mod.PHYSICS_DT:.0f} Hz physics, not {args.physics_hz}")
    for k, n in enumerate(sonic_mod.SONIC_ORDER):   # task-file arm / waist angles stay, the rest at SONIC's default
        if n not in init_deg or k not in sonic_mod.UPPER:
            q0[idx[n]] = float(sonic_mod.DEFAULT[k])
elif FLOATING:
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
if FLOATING:
    p_start, r_start = robot.get_world_pose()
    if args.start_pose:
        sx, sy, syaw = (float(v) for v in args.start_pose.split(","))
        p_start = np.array([sx, sy, 0.0])
        r_start = np.array([math.cos(math.radians(syaw) / 2), 0.0, 0.0, math.sin(math.radians(syaw) / 2)])
    robot.set_world_pose(position=np.array([p_start[0], p_start[1], loco_mod.ROOT_Z]), orientation=r_start)
    log(f"floating base: {'GEAR-SONIC ' + args.sonic_models + ' gains ' + args.sonic_gains + '/' + args.sonic_armature + ' arms ' + args.sonic_arms + ' x' + str(args.sonic_arm_kp_scale) if SONIC else 'walking policy ' + args.loco}, every {loco_every} physics steps; "
        f"gains hip_pitch {gains['left_hip_pitch_joint']}, ankle {gains['left_ankle_pitch_joint']}; "
        f"Dex1 (kp, kd, max force) from USD: J1 {gains.get('right_hand_Joint1_1')}, J2 {gains.get('right_hand_Joint2_1')}")
robot.set_joint_positions(q0)
robot.apply_action(ArticulationAction(joint_positions=q0))
ctrl["target"] = q0.copy()
if FLOATING:                 # spawn at rest: residual velocities (seen 19.7 rad/s on a wrist) made the robot stumble
    robot.set_joint_velocities(np.zeros(len(names)))
    robot.set_linear_velocity(np.zeros(3))
    robot.set_angular_velocity(np.zeros(3))

# REACH_POLICY=1 (bundled unitree_g1_loco tools/g1/policies/reach_v3.onnx) or =<onnx>: SONIC walks a base_goal until
# REACH_NEAR m / REACH_YAW_NEAR_DEG from it, then the legs switch to the trained point-reaching policy
# (tools/g1/reach_policy.py; Isaac Lab task G1-Reach-Point, unitree_g1_loco rl/g1_reach) that closes the rest; done
# within REACH_TOL / REACH_YAW_DEG for REACH_HOLD_S (or after REACH_MAX_S) the goal is done. The policy then keeps
# holding the stance (REACH_KEEP=1, default; handing back right away let SONIC step the pelvis back ~4-5 cm within 1 s)
# until a new goal, an explicit base_vel or a push beyond REACH_NEAR; then SONIC restarts from the measured pose
# (loco.started = False -> a fresh idle plan). The waist keeps SONIC's last waist output while the policy has the legs
# (a client that holds the measured pose otherwise ratchets the waist: 0.5 rad -> base_goal blocked). Off by default.
REACH_POLICY = os.environ.get("REACH_POLICY", "")
REACH_NEAR = float(os.environ.get("REACH_NEAR", 0.15))
REACH_SETTLE_S = float(os.environ.get("REACH_SETTLE_S", 0.0))  # REACH_KEEP=0: SONIC stands this long before goal_done
REACH_ENGAGE_V = float(os.environ.get("REACH_ENGAGE_V", 0.0))   # >0: take over only below this pelvis speed (m/s)
REACH_YAW_NEAR = math.radians(float(os.environ.get("REACH_YAW_NEAR_DEG", 20.0)))
REACH_TOL, REACH_YAW = float(os.environ.get("REACH_TOL", 0.02)), math.radians(float(os.environ.get("REACH_YAW_DEG", 2.0)))
REACH_HOLD_S, REACH_MAX_S = 0.5, float(os.environ.get("REACH_MAX_S", 8.0))
REACH_KEEP = os.environ.get("REACH_KEEP", "1") == "1"
# DWBC=1 (SONIC mode): legs + waist from NVIDIA GR00T Decoupled WBC (tools/g1/dwbc.py; velocity command = base_vel,
# torso rpy command = the client's waist roll / pitch / yaw targets), arms from the client target as with SONIC's
# direct arms. DWBC_ARM_GAINS=dwbc also sets the arms to DWBC's simulation gains (default: keep SONIC's arm gains).
DW = None
DW_ARM = {"prev": None}
if SONIC and os.environ.get("DWBC", "0") == "1":
    from tools.g1.dwbc import DecoupledWBC
    DW = DecoupledWBC(names)
    DW.configure_gains(robot, arms=os.environ.get("DWBC_ARM_GAINS", "sonic") == "dwbc")
    log(f"DWBC: legs + waist from GR00T Decoupled WBC ({os.environ.get('DWBC_DIR', 'default dir')}), "
        f"arm gains {os.environ.get('DWBC_ARM_GAINS', 'sonic')}")
REACH_WAIST = os.environ.get("REACH_WAIST", "client")   # client: waist follows the (guarded) client target; sonic: SONIC's last output
REACH = {"on": False, "pol": None, "rel": (0.0, 0.0, 0.0), "ok_t": 0.0, "t": 0.0, "goal": None, "done": False,
         "waist": None, "sonic_out": None}

sim_time = 0.0
n_physics = 0


def arm_slew(out):
    """Arm targets rate-limited to sonic.ARM_SLEW (as SonicLoco.tick) for the non-SONIC leg controllers (DWBC, reach
    policy). The state restarts from the measured arm q after a gap (another controller had the arms)."""
    ia = loco.arm_full
    if DW_ARM["prev"] is None or n_physics - DW_ARM.get("n", -10 ** 9) > 2 * loco_every:
        DW_ARM["prev"] = np.asarray(robot.get_joint_positions(), dtype=float)[ia].copy()
    DW_ARM["n"] = n_physics
    stp = sonic_mod.ARM_SLEW * sonic_mod.CONTROL_DT
    DW_ARM["prev"] = DW_ARM["prev"] + np.clip(out[ia] - DW_ARM["prev"], -stp, stp)
    out[ia] = DW_ARM["prev"]
    return out


def loco_tick():
    """One walking-policy step: legs / waist from the policy, arms from the current control target.
    SONIC: all 29 body joints from the controller (arms / waist track the control target), fingers from the target."""
    target = ctrl["target"]
    pos, quat = robot.get_world_pose()
    if SONIC:
        if LOCO_OFF or n_physics < LOCO_WARMUP_S * args.physics_hz:
            robot.apply_action(ArticulationAction(joint_positions=loco.hold(target)))
            return
        if DW is not None:       # DWBC=1: legs + waist from Decoupled WBC, arms at the client target
            out = arm_slew(np.array(target, dtype=float).copy())
            iw = [idx[n] for n in ("waist_roll_joint", "waist_pitch_joint", "waist_yaw_joint")]
            lw, i_lw = DW.step(np.asarray(quat, dtype=float), np.asarray(robot.get_angular_velocity(), dtype=float),
                               robot.get_joint_positions(), robot.get_joint_velocities(), ctrl["base_vel"],
                               rpy_cmd=[float(target[i]) for i in iw])
            out[i_lw] = lw
            robot.apply_action(ArticulationAction(joint_positions=out))
            return
        if REACH["on"]:          # REACH_POLICY: legs from the point-reaching policy, arms at the client target
            # arm slew as SONIC: K03 'tuck' row jumps 1.1 rad; without it the replay sub-test fell every time (12-08)
            out = arm_slew(np.array(target, dtype=float).copy())
            if REACH_WAIST == "sonic" and REACH["waist"] is not None:
                out[REACH["waist"][0]] = REACH["waist"][1]
            wc = [float(target[idx[n]]) for n in ("waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint")]
            leg, i_leg = REACH["pol"].step(np.asarray(quat, dtype=float), np.asarray(robot.get_angular_velocity(), dtype=float),
                                           robot.get_joint_positions(), robot.get_joint_velocities(), REACH["rel"],
                                           waist_cmd=wc)
            out[i_leg] = leg
            robot.apply_action(ArticulationAction(joint_positions=out))
            return
        out = loco.tick(quat, robot.get_angular_velocity(), robot.get_joint_positions(), robot.get_joint_velocities(),
                        ctrl["base_vel"], target)
        robot.apply_action(ArticulationAction(joint_positions=out))
        if REACH_POLICY:
            REACH["sonic_out"] = out
        if LOCO_DEBUG and n_physics % (25 * loco_every) == 0:
            g = sonic_mod.qrot_inv(np.asarray(quat, dtype=float), [0, 0, -1.0])
            rp, ry = loco.wbc.ref_now()
            log(f"[sonic] t={n_physics / args.physics_hz:6.2f} z={float(pos[2]):.3f} "
                f"tilt={math.degrees(math.acos(min(1, -g[2]))):5.1f} ref_yaw={math.degrees(ry):+.1f} "
                f"max|raw|={np.abs(loco.raw).max():5.2f} plans={loco.wbc.n_plans} cmd={np.round(ctrl['base_vel'], 2).tolist()}")
        return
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
    with Usd.EditContext(stage, stage.GetSessionLayer()):     # interface cameras; the task files stay untouched
        for name, cs in CAM_SPECS.items():
            if name == "head":
                cam = UsdGeom.Camera(stage.GetPrimAtPath(cs["prim"]))
                if not cam:
                    continue
                path = cs["prim"]
            elif name in POLICY_CAMS:
                path = f"{ROBOT_ROOT}/{cs['parent_link']}/{name}_cam"
                pos, look, up = (Gf.Vec3d(*map(float, cs[k])) for k in ("mount_pos_hand", "look_at_hand", "up_hand"))
                cam = UsdGeom.Camera.Define(stage, path)
                UsdGeom.Xformable(cam.GetPrim()).ClearXformOpOrder()
                UsdGeom.Xformable(cam.GetPrim()).AddTransformOp().Set(Gf.Matrix4d().SetLookAt(pos, look, up).GetInverse())
            else:
                continue
            cam.GetFocalLengthAttr().Set(float(cs["focal_length_mm"]))
            cam.GetHorizontalApertureAttr().Set(float(cs["horizontal_aperture_mm"]))
            cam.GetVerticalApertureAttr().Set(float(cs["horizontal_aperture_mm"]) * cs["height"] / cs["width"])
            cam.GetClippingRangeAttr().Set(Gf.Vec2f(*map(float, cs["clipping_m"])))
            cams[name] = path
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
        cs = CAM_SPECS.get(name, {"width": 640, "height": 480})
        rp = rep.create.render_product(path, (cs["width"], cs["height"]))
        annots[name] = {"rgb": rep.AnnotatorRegistry.get_annotator("rgb")}
        if args.depth and cs.get("depth") and name in POLICY_CAMS:
            annots[name]["depth"] = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
        for an in annots[name].values():
            an.attach([rp])
    log(f"cameras {list(cams)}")
cams_paths = cams if need_render else {}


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
    LAST_DEPTH.clear()
    for name, a in annots.items():
        img = a["rgb"].get_data()
        if img is not None and getattr(img, "size", 0):
            out[name] = np.asarray(img)[..., :3].astype(np.uint8)
        if "depth" in a:
            d = a["depth"].get_data()
            if d is not None and getattr(d, "size", 0):
                LAST_DEPTH[name] = np.asarray(d, dtype=np.float32)
    return out


LAST_DEPTH = {}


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


FINGER_OPEN = {j: finger_open_value(j) for side in ("left", "right") for j in FINGER_JOINTS[side]}
FINGER_SHUT = {j: lim[idx[j]][0] + lim[idx[j]][1] - FINGER_OPEN[j] for j in FINGER_OPEN}   # the other limit
CV_FROM_USD = None


def grip_norm(side, q):
    vals = [(q[idx[j]] - FINGER_OPEN[j]) / (FINGER_SHUT[j] - FINGER_OPEN[j]) for j in FINGER_JOINTS[side]]
    return float(np.clip(np.mean(vals), 0.0, 1.0))


ARMKIN, EE_IK = None, {}
# SONIC_TARGET=1: a base_goal's last TARGET_NEAR m (and any shorter goal) uses the planner's target mode
# (tools/g1/sonic.py TARGET_REPLAN_S): the goal pose relative to the robot goes to the planner each replan, instead of
# base_vel. Done when within TARGET_TOL / TARGET_YAW for TARGET_HOLD_S, or accepted after TARGET_MAX_S.
SONIC_TARGET = os.environ.get("SONIC_TARGET", "0") == "1"
TARGET_NEAR = float(os.environ.get("TARGET_NEAR", 0.4))
TARGET_TOL, TARGET_YAW = float(os.environ.get("TARGET_TOL", 0.02)), math.radians(float(os.environ.get("TARGET_YAW_DEG", 2.0)))
TARGET_HOLD_S, TARGET_MAX_S = 0.5, 10.0
TGT = {"on": False, "ok_t": 0.0, "t": 0.0, "goal": None}


def target_goal_step(dt):
    """SONIC_TARGET: drive GOAL (a base_goal) with the planner target mode near the goal. Returns True when it handled
    this control step (base_vel 0, wbc.target_rel set), False to let GOAL.step run (far away / not active)."""
    from tools.g1.base_goal import rel
    if GOAL is None or GOAL is not BGOAL or GOAL.goal is None:
        loco.wbc.target_rel = None
        return False
    if TGT["goal"] is not GOAL.goal:
        TGT.update(on=False, ok_t=0.0, t=0.0, goal=GOAL.goal)
    if not GOAL.active:
        loco.wbc.target_rel = None
        return False
    ex, ey, eyaw = rel(base_pose2d(), GOAL.goal)
    d = math.hypot(ex, ey)
    if not TGT["on"] and d > TARGET_NEAR:
        return False
    if not TGT["on"]:
        log(f"base_goal: target mode at {d:.3f} m / {math.degrees(eyaw):.1f} deg from the goal")
    TGT["on"] = True
    TGT["t"] += dt
    GOAL.err, GOAL.cmd[:] = [ex, ey, eyaw], 0.0
    if GOAL.done:
        if d > 3 * TARGET_TOL or abs(eyaw) > 3 * TARGET_YAW:      # pushed off: go again
            GOAL.done, GOAL.mode, TGT["t"], TGT["ok_t"] = False, "walk", 0.0, 0.0
        else:
            loco.wbc.target_rel = None
            return True
    loco.wbc.target_rel = (ex, ey, eyaw)
    TGT["ok_t"] = TGT["ok_t"] + dt if d <= TARGET_TOL and abs(eyaw) <= TARGET_YAW else 0.0
    if TGT["ok_t"] >= TARGET_HOLD_S or TGT["t"] >= TARGET_MAX_S:
        GOAL.done, GOAL.mode = True, "hold"
        loco.wbc.target_rel = None
        log(f"base_goal: target mode done in {TGT['t']:.1f} s, err ({ex:+.3f}, {ey:+.3f}, {math.degrees(eyaw):+.1f} deg)"
            + ("" if TGT["ok_t"] >= TARGET_HOLD_S else " (time limit)"))
    return True


def reach_goal_step(dt):
    """REACH_POLICY: hand the last part of a base_goal to the point-reaching policy. Returns True when it handled this
    control step (base_vel 0 for SONIC), False to let GOAL.step run."""
    from tools.g1.base_goal import rel
    if GOAL is None or GOAL is not BGOAL or GOAL.goal is None or not GOAL.active:
        REACH["settle"] = None
        if REACH["on"]:
            reach_off("goal gone")
        return False
    if REACH["goal"] is not GOAL.goal:
        if REACH["on"]:
            reach_off("new goal")
        REACH.update(ok_t=0.0, t=0.0, goal=GOAL.goal, settle=None)
    ex, ey, eyaw = rel(base_pose2d(), GOAL.goal)
    d = math.hypot(ex, ey)
    if REACH.get("settle") is not None:   # REACH_KEEP=0: SONIC has the legs again and stands; goal_done after settling
        REACH["settle"] -= dt
        GOAL.err, GOAL.cmd[:] = [ex, ey, eyaw], 0.0
        if REACH["settle"] <= 0:
            REACH["settle"] = None
            GOAL.done, GOAL.mode = True, "hold"
            log(f"base_goal: SONIC settled after the reach policy, err ({ex:+.3f}, {ey:+.3f}, {math.degrees(eyaw):+.1f} deg)")
        return True
    if REACH["on"] and (d > 1.2 * REACH_NEAR or abs(eyaw) > 1.2 * REACH_YAW_NEAR):
        reach_off(f"pushed away: {d:.3f} m / {math.degrees(eyaw):.1f} deg")
        GOAL.done, GOAL.mode = False, "walk"
        return False
    if not REACH["on"]:
        if GOAL.done or d > REACH_NEAR or abs(eyaw) > REACH_YAW_NEAR:
            REACH["calm"] = 0.0
            return False
        if REACH_ENGAGE_V > 0:   # REACH_ENGAGE_V: SONIC stops first; take over once the pelvis is calm for 0.3 s
            v = np.asarray(robot.get_linear_velocity(), dtype=float)[:2]
            w = abs(float(np.asarray(robot.get_angular_velocity(), dtype=float)[2]))
            calm = float(np.linalg.norm(v)) < REACH_ENGAGE_V and w < 0.2
            REACH["calm"] = REACH.get("calm", 0.0) + dt if calm else 0.0
            if REACH["calm"] < 0.3:
                return True      # base_vel 0: SONIC stands still meanwhile
        if REACH["pol"] is None:
            from tools.g1.reach_policy import ReachPolicy
            REACH["pol"] = ReachPolicy(None if REACH_POLICY == "1" else REACH_POLICY, names)
        # REACH_SEED=1: last action = SONIC's last leg targets (what the PD was tracking; measured q if none yet)
        seed = None
        if os.environ.get("REACH_SEED") == "1":
            seed = REACH["sonic_out"] if REACH["sonic_out"] is not None else robot.get_joint_positions()
        REACH["pol"].reset(seed)
        iw = [idx[n] for n in ("waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint")]
        so = REACH["sonic_out"]
        REACH.update(on=True, ok_t=0.0, t=0.0, done=False,
                     waist=None if so is None else (iw, np.array([so[i] for i in iw], dtype=float)))
        log(f"base_goal: reach policy at {d:.3f} m / {math.degrees(eyaw):.1f} deg from the goal")
    REACH["t"] += dt
    REACH["rel"] = (ex, ey, eyaw)
    GOAL.err, GOAL.cmd[:] = [ex, ey, eyaw], 0.0
    REACH["ok_t"] = REACH["ok_t"] + dt if d <= REACH_TOL and abs(eyaw) <= REACH_YAW else 0.0
    if not REACH["done"] and (REACH["ok_t"] >= REACH_HOLD_S or REACH["t"] >= REACH_MAX_S):
        GOAL.done, GOAL.mode, REACH["done"] = True, "hold", True
        log(f"base_goal: reach policy done in {REACH['t']:.1f} s, err ({ex:+.3f}, {ey:+.3f}, {math.degrees(eyaw):+.1f} deg)"
            + ("" if REACH["ok_t"] >= REACH_HOLD_S else " (time limit)") + ("; holding" if REACH_KEEP else ""))
        if not REACH_KEEP:
            reach_off(None)
            if REACH_SETTLE_S > 0:      # report goal_done only once SONIC stood REACH_SETTLE_S with the legs back
                GOAL.done, GOAL.mode = False, "walk"
                REACH["settle"] = REACH_SETTLE_S
    return True


REACH_DEBUG = os.environ.get("REACH_DEBUG", "0") == "1"
RDBG = {"t": 0.0, "off_t": None, "next": 0.0, "feet": None, "goal": None}


UPPER_REC = os.environ.get("UPPER_REC", "")     # path.npz: record the control-rate body targets (K03 replay)
_REC = {"t": [], "tgt": [], "q": [], "pos": [], "quat": [], "bv": [], "reach": []}


def upper_rec(target, bvel):
    """UPPER_REC: one row per control step - joint targets / positions, pelvis pose, base_vel, reach-policy flag.
    Saved every 200 rows and at exit (names in 'names')."""
    if not UPPER_REC:
        return
    p, q = robot.get_world_pose()
    _REC["t"].append(sim_time)
    _REC["tgt"].append(np.asarray(target, dtype=np.float32).copy())
    _REC["q"].append(np.asarray(robot.get_joint_positions(), dtype=np.float32).copy())
    _REC["pos"].append(np.asarray(p, dtype=np.float32))
    _REC["quat"].append(np.asarray(q, dtype=np.float32))
    _REC["bv"].append(np.asarray(bvel, dtype=np.float32))
    _REC["reach"].append(bool(REACH_POLICY and REACH["on"]))
    if len(_REC["t"]) % 200 == 0:
        upper_rec_save()


def upper_rec_save():
    if UPPER_REC and _REC["t"]:
        np.savez(UPPER_REC, names=np.array(names), **{k: np.asarray(v) for k, v in _REC.items()})


def reach_debug(dt):
    """REACH_DEBUG=1: every 0.25 s while the reach policy has the legs and for 3 s after it hands back, log pelvis and
    feet midpoint (ankle roll links) in the goal frame and the tilt: does the policy reach the goal by stepping or by
    leaning the pelvis over planted feet?"""
    from tools.g1.base_goal import rel
    RDBG["t"] += dt
    if REACH["on"]:
        RDBG["off_t"], RDBG["goal"] = None, GOAL.goal
    elif RDBG["goal"] is not None and RDBG["off_t"] is None:
        RDBG["off_t"] = RDBG["t"]
    if RDBG["goal"] is None or RDBG["t"] < RDBG["next"]:
        return
    if RDBG["off_t"] is not None and RDBG["t"] - RDBG["off_t"] > 3.0:
        RDBG["goal"] = None
        return
    RDBG["next"] = RDBG["t"] + 0.25
    av = robot._articulation_view
    try:
        if RDBG["feet"] is None:
            bn = list(av.body_names)
            RDBG["feet"] = [bn.index("left_ankle_roll_link"), bn.index("right_ankle_roll_link")]
        tf = av._physics_view.get_link_transforms()
        tf = tf.numpy() if hasattr(tf, "numpy") else np.asarray(tf)
        tf = np.asarray(tf).reshape(-1, len(av.body_names), 7)[0]
        fm = 0.5 * (tf[RDBG["feet"][0], :2] + tf[RDBG["feet"][1], :2])
        fw = float(np.linalg.norm(tf[RDBG["feet"][0], :2] - tf[RDBG["feet"][1], :2]))
    except Exception as e:                          # noqa: BLE001
        log(f"[reach_dbg] feet unavailable: {e}")
        RDBG["feet"], fm, fw = [], None, float("nan")
    px, py, pyaw = base_pose2d()
    g = RDBG["goal"]
    pe = rel(g, (px, py, pyaw))
    fe = rel(g, (float(fm[0]), float(fm[1]), pyaw)) if fm is not None else (float("nan"),) * 3
    _, q = robot.get_world_pose()
    w, x, y, z = (float(v) for v in q)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))
    st = "reach" if REACH["on"] else f"sonic+{RDBG['t'] - RDBG['off_t']:.2f}"
    log(f"[reach_dbg] {st} pelvis ({pe[0]:+.3f}, {pe[1]:+.3f}, {math.degrees(pe[2]):+.1f}) feet_mid ({fe[0]:+.3f}, "
        f"{fe[1]:+.3f}) feet_w {fw:.3f} pelvis-feet ({pe[0] - fe[0]:+.3f}, {pe[1] - fe[1]:+.3f}) tilt {tilt:.1f}")


def reach_hold_zero(fields):
    """REACH_POLICY: the client sent only zero base_vel rows while the reach policy holds a goal."""
    if not (REACH_POLICY and REACH["on"]) or "base_vel" not in fields:
        return False
    return float(np.abs(np.asarray(fields["base_vel"], dtype=float)).max()) < 1e-3


def reach_off(why):
    if why:
        log(f"base_goal: reach policy off ({why})")
    REACH["on"], REACH["done"] = False, False
    loco.started = False     # SONIC replans from the measured pose


# Comparison config C (fixed base + whole-body IK, README_sonic.md "三种运控对比"): EE_WHOLE=1 solves the "ee" palm
# targets with the waist in the IK (tools/g1/arm_ik.py ik_whole); KIN_BASE=1 on the fixed base moves the robot by
# base_vel kinematically (teleport each control row, not physical walking).
EE_WHOLE = os.environ.get("EE_WHOLE", "0") == "1"
# EE_WAIST=1 (walking G1, SONIC): while the base stands, "ee" palm targets are solved with the waist in the IK
# (ik_whole) inside EE_WAIST_BOUNDS; the waist pitch goes through the waist_bend path (direct PD + integral, SONIC
# alone keeps the torso upright), yaw / roll as SONIC's upper-body reference. Walking straightens the waist as before
# (bend_guard / waist_guard). Reach (offline, 228 palm targets): arm-only IK 20, waist + arm 103.
EE_WAIST = os.environ.get("EE_WAIST", "0") == "1"
EE_WAIST_MIN = 0.02          # m: arm-only IK residual above which the waist joins in
# the waist the client asked for (q rows with waist joints; start pose): the waist IK leans away from it only while the
# arms fall short and returns to it after (not to upright: the K03 reference turns the waist itself and plans the arm
# for that turn; returning to 0 moved its drink placements, K03 L0 2/3)
WAIST_BASE = {}
EE_WAIST_BOUNDS = {"waist_yaw_joint": (-0.5, 0.5), "waist_roll_joint": (-0.15, 0.15), "waist_pitch_joint": (0.0, 0.45)}
KIN_BASE = os.environ.get("KIN_BASE", "0") == "1"
KIN_POSE = []
GOAL = None                  # tools/g1/base_goal.py BaseGoal (floating base)
# Waist guard (SONIC): SONIC walks / turns only with a straight torso. Agent2Act "looked around" with the waist
# (waist yaw 1.3 -> 2.25 rad, K01 a2f_walk_float_L0_r2): a base_goal [0, 0, 0.85] then swung the robot around and
# 1.3 m away; goal probe: waist yaw 2.25 -> all turn goals fail (0.5-1.4 m drift), 1.0 -> turns fine, 0.5 -> a
# 0.5 m walk drifts 25 deg. So while the base is commanded to move, the waist targets are straight (0) and the base
# waits until the measured waist is within WAIST_MOVE_OK; standing, waist yaw is limited to +-WAIST_YAW_STAND.
WAIST_YAW_STAND = float(os.environ.get("WAIST_YAW_STAND", 1.0))
WAIST_MOVE_OK = float(os.environ.get("WAIST_MOVE_OK", 0.25))   # test: 0 forces the wait (release path)
# K01 a2f_k01_float L1: the torso leaned over the counter could not straighten (arm / torso against the table), so a
# base_goal [-0.15, 0, 0] waited for the waist 20 s and timed out. Stepping away is what frees it: after
# WAIST_WAIT_S of waiting the base moves anyway (waist target stays 0), once per goal -- but only for a short pure
# step back (RETREAT_*). Any other move with a bent torso stops instead: diag_20261130b K03_L0 (waist bend 0.52 rad
# released after 2 s, the cart handle slipped out of the hand) and K02_L0 (a turn while reaching jammed the robot into
# the counter) fell after such a release. The goal is then goal_blocked, goal_block_reason "waist_not_upright",
# waist_abs = |waist| (rad); the waist target stays 0, and the next base_goal / nav_goal / base_vel waits again.
WAIST_WAIT_S = 2.0
RETREAT_DX, RETREAT_DY, RETREAT_DYAW = 0.30, 0.05, 0.10      # pure step back: -dx <= 0.30 m, |dy|, |dyaw| small
WAIST_STATE = {"limited": False, "base_waiting": False, "wait_n": 0, "released": False, "blocked": False,
               "block_reason": None, "waist_abs": None, "last": None, "arms_out": []}
# The step back is released only with the arms in a normal pose. A2A K03_L2 g1a2a_dev4_v0113 (2026-11-30): the arm IK
# parked the left arm overhead (shoulder pitch -2.3..-2.97) with shoulder yaw at its limit (-2.52); the waist yaw then
# held at +0.26 rad however long it waited (SONIC keeps it there against the arm), two -0.25 m step backs were
# released and the robot fell in the second one. Arms "out": shoulder pitch outside ARM_PITCH_OK (above the shoulder /
# far behind the back) or a shoulder joint within ARM_LIMIT_MARGIN of its limit. Then the goal is blocked like any
# other bent-torso move and obs "arms_out" lists those joints: the client lowers the arms, then sends the move again.
ARM_PITCH_OK = (-1.75, 1.2)       # rad, shoulder pitch (-1.57 = arm straight forward)
ARM_LIMIT_MARGIN = 0.10           # rad
# The straightening itself moves at most WAIST_STRAIGHT_V: a one-step 0.87 -> 0 rad waist target swung the torso, the
# pelvis turned 0.6 rad back while the base_goal 'waited' and a folded arm at its wrist limit flicked the left Dex1
# finger through its limit (A2A K03_L2 g1a2a_dev4_v0112, 2026-11-30).
WAIST_STRAIGHT_V = float(os.environ.get("WAIST_STRAIGHT_V", 0.6))     # rad/s


def arms_out():
    """Shoulder joints in an extreme pose (overhead, far back or at a limit): no bent-torso release then."""
    q = robot.get_joint_positions()
    out = []
    for side in ("left", "right"):
        for j in ("shoulder_pitch_joint", "shoulder_roll_joint", "shoulder_yaw_joint"):
            n = f"{side}_{j}"
            if n not in idx:
                continue
            v, (lo, hi) = float(q[idx[n]]), lim[idx[n]]
            bad = v < lo + ARM_LIMIT_MARGIN or v > hi - ARM_LIMIT_MARGIN
            if j == "shoulder_pitch_joint":
                bad = bad or not (ARM_PITCH_OK[0] <= v <= ARM_PITCH_OK[1])
            if bad:
                out.append(n)
    return out


def is_retreat(bvel):
    """The current move is a short pure step back (the one way out when the torso leans against furniture)."""
    if GOAL is not None and GOAL.active and GOAL.goal is not None and GOAL.anchor is not None:
        from tools.g1.base_goal import rel
        dx, dy, dyaw = rel(GOAL.anchor, GOAL.goal)
        return -RETREAT_DX <= dx < 0 and abs(dy) <= RETREAT_DY and abs(dyaw) <= RETREAT_DYAW
    return bvel[0] < 0 and abs(bvel[1]) <= 0.01 and abs(bvel[2]) <= 0.01


# Dex1 finger speed limit. Joint2_1 follows Joint1_1 through a soft PhysX mimic joint (kosmo physics layer, its own
# limits catch it); a fast finger move overruns the pair and the solver flings the finger far out of its 0.07 m travel,
# the whole robot thrashes and falls with no contact (K01 a2f_k01_float L2: opening from the closed limit at
# 0.4 m/s -> Joint1_1 -1.07; probe: a one-row close on empty air, even to 0.8, falls every time). Safe moves peak
# at 0.09 m/s (Agent2FootAct) and 0.22 m/s (K03 grasp, stopped by the bar after 2.7 cm), so finger targets move at
# most FINGER_V. Not tried with success: targets 5 mm inside the limits, a solver velocity cap (maxJointVelocity
# 0.25), freeing Joint2_1's limits (falls at once). Fast arm swings can flick a finger the same way (K03 tuck), so
# clients should not snap the arms either (cart_push_policy tuck is interpolated).
FINGER_V = float(os.environ.get("FINGER_V", 0.1))      # m/s, 0 = off (full Dex1 travel 0.07 m in 0.7 s)
FINGER_PREV, FINGER_DES = {}, {}
# Dex1 closed-contact point: the finger pads meet at q = 0.0245 (s1b bench, create_bmk 2026-11-30: 90.1 mm open at
# -0.02, 0.1 mm at 0.025). The floating-base USD (g1_29dof_with_dex1_rev_1_0) has the limit at 0.05, so gripper = 1
# drove an empty hand through itself (fingers do not collide with each other). The target stays 0.05 while something
# is held (thin parts need the error for the 60 N cap: target 0.0245 on a 12 mm bar gave 16.7 N and it slipped 36 mm),
# and drops to the contact point once the measured finger passes it (nothing in the hand). base_fix1: limit 0.0245.
# Past the contact point the target moves at most FINGER_V_OVER even with FINGER_V = 0: an unlimited jump to 0.05 on an
# empty hand flung finger 1 from 0.0255 to the limit within one 5 ms physics step and the mimic pair blew up
# (s1b T6: 0.42 -> 0.34); ramped at 0.1 m/s it stopped at 0.0246 (max 0.0286), held parts unaffected.
FINGER_CONTACT = float(os.environ.get("FINGER_CONTACT", 0.0245))
FINGER_V_OVER = 0.1
FINGER_EMPTY, FINGER_OVER = {}, {}


def arm_stop_guard(target):
    """ARM_CONTACT_STOP / ARM_LAG_STOP: freeze an arm at its measured joints on furniture contact (module doc)"""
    qm = None
    for side in ("left", "right"):
        st = ARM_STOP
        jn = [n for n in ARM_JOINTS_ALL if n.startswith(side + "_")]
        if st["blocked"][side] is None and st["on"][side]:
            touching = sim_time - st["last"][side] <= 1.5 / args.control_hz
            if not st["armed"][side]:
                if sim_time - st["last"][side] >= st["clear_s"]:
                    st["armed"][side] = True
                continue
            how = "contact" if touching else None
            if how is None and st["lag"] > 0:
                if qm is None:
                    qm = robot.get_joint_positions()
                lag = max(abs(float(target[idx[n]]) - float(qm[idx[n]])) for n in jn)
                st["lag_t"][side] = st["lag_t"][side] + 1.0 / args.control_hz if lag > st["lag"] else 0.0
                how = f"lag {lag:.3f} rad" if st["lag_t"][side] >= st["lag_s"] else None
            if how is not None:
                if qm is None:
                    qm = robot.get_joint_positions()
                st["q"][side] = {n: float(qm[idx[n]]) for n in jn}
                w = st["with"][side] if how == "contact" else None
                st["blocked"][side] = {"t": round(sim_time, 2), "with": w[0] if w else None,
                                       "link": w[1] if w else None, "how": how,
                                       "force_n": w[2] if w and len(w) > 2 else None}
                st["events"].append(dict(side=side, **st["blocked"][side]))
                if SONIC and getattr(loco, "arm_prev", None) is not None:   # restart the upper-body slew there
                    for k, i in enumerate(loco.upper_full):
                        if names[i] in st["q"][side]:
                            loco.arm_prev[k] = st["q"][side][names[i]]
                log(f"arm stop: {side} arm frozen at t={sim_time:.2f} ({how}{' with ' + w[0] + ' / ' + w[1] + f' {w[2]} N' if w else ''})")
        if st["blocked"][side] is not None:
            for n, v in st["q"][side].items():
                target[idx[n]] = v
    return target


def arm_stop_action(act):
    for key, on in (("arm_contact_stop", None), ("arm_release", None)):
        v = act.get(key)
        if v is None:
            continue
        sides = ["left", "right"] if v is True or v is False or v == "both" else ([v] if isinstance(v, str) else list(v))
        for s_ in sides:
            if s_ not in ("left", "right"):
                continue
            if key == "arm_contact_stop":
                ARM_STOP["on"][s_] = v is not False
                if v is False:
                    ARM_STOP["blocked"][s_] = None
            elif ARM_STOP["blocked"][s_] is not None:
                log(f"arm stop: {s_} arm released at t={sim_time:.2f}")
                ARM_STOP["blocked"][s_], ARM_STOP["armed"][s_], ARM_STOP["lag_t"][s_] = None, False, 0.0
        if key == "arm_contact_stop":
            log(f"arm stop: on {ARM_STOP['on']}")


def finger_rate_guard(target):
    """Move finger targets toward the commanded value (FINGER_DES) at <= FINGER_V."""
    t = target.copy()
    step = FINGER_V / args.control_hz
    for side in ("left", "right"):
        for j in FINGER_JOINTS[side]:
            i = idx[j]
            FINGER_DES[i] = float(t[i])
            p = FINGER_PREV.get(i)
            if p is not None and FINGER_V > 0:
                t[i] = p + float(np.clip(t[i] - p, -step, step))
            FINGER_PREV[i] = float(t[i])
    if FINGER_CONTACT > 0:
        qm = robot.get_joint_positions()
        for side in ("left", "right"):
            for j in FINGER_JOINTS[side]:
                i = idx[j]
                if FINGER_SHUT[j] < FINGER_OPEN[j] or lim[i][1] <= FINGER_CONTACT + 1e-4 or t[i] <= FINGER_CONTACT:
                    FINGER_EMPTY[i], FINGER_OVER[i] = False, FINGER_CONTACT   # limit at the contact point, or opening
                    continue
                if FINGER_EMPTY.get(i) or float(qm[i]) > FINGER_CONTACT - 0.001:
                    FINGER_EMPTY[i] = True           # nothing between the pads
                    t[i] = FINGER_CONTACT
                else:                                # holding something: ramp the target on towards the limit
                    t[i] = min(float(t[i]), FINGER_OVER.get(i, FINGER_CONTACT) + FINGER_V_OVER / args.control_hz)
                FINGER_OVER[i] = float(t[i])
    return t


def with_finger_des(target):
    """Rows start from the last applied (speed-limited) target: put the last commanded finger values back."""
    t = target.copy()
    for i, v in FINGER_DES.items():
        t[i] = v
    return t


def waist_guard(target, bvel):
    iw = [idx[n] for n in ("waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint")]
    t = target.copy()
    # an unfinished base_goal counts as moving even while its command is small (near the goal): letting the waist
    # swing back there turned the pelvis and the goal never settled (probe, waist 2.25: 0.5 m goal 19 deg off)
    moving = float(np.abs(bvel).max()) > 0.01 or (GOAL is not None and GOAL.active and not GOAL.done)
    waiting = False
    if moving:
        last = WAIST_STATE["last"]
        if last is None or WAIST_STRAIGHT_V <= 0:
            t[iw] = 0.0
        else:
            step = WAIST_STRAIGHT_V / args.control_hz
            t[iw] = np.asarray(last) - np.clip(np.asarray(last), -step, step)
        wmax = float(np.abs(robot.get_joint_positions()[iw]).max())
        WAIST_STATE["waist_abs"] = round(wmax, 3)
        if WAIST_STATE["blocked"] and (wmax <= WAIST_MOVE_OK or (GOAL is not None and GOAL.active)):
            # torso up again, or a new base_goal / nav_goal (GOAL.set re-activates it): wait for the torso afresh
            WAIST_STATE.update(blocked=False, block_reason=None, wait_n=0, released=False, arms_out=[])
        if wmax > WAIST_MOVE_OK and not WAIST_STATE["released"] and not WAIST_STATE["blocked"]:
            WAIST_STATE["wait_n"] += 1
            if WAIST_STATE["wait_n"] <= WAIST_WAIT_S * args.control_hz:
                waiting = True
            elif is_retreat(bvel) and not arms_out():
                WAIST_STATE["released"] = True
                print(f"[g1] waist did not straighten in {WAIST_WAIT_S:.0f} s (|waist| {wmax:.2f} rad): "
                      f"short step back, base moves anyway", flush=True)
            else:
                ao = arms_out()
                WAIST_STATE.update(blocked=True, block_reason="waist_not_upright", arms_out=ao)
                print(f"[g1] waist did not straighten in {WAIST_WAIT_S:.0f} s (|waist| {wmax:.2f} rad): base does "
                      f"not move, goal_blocked (waist_not_upright)" + (f", arms out: {ao}" if ao else ""), flush=True)
                if GOAL is not None and GOAL.active:
                    GOAL.blocked, GOAL.active, GOAL.done = True, False, False
        if waiting or WAIST_STATE["blocked"]:
            bvel = np.zeros(3)
            if GOAL is not None:
                GOAL.cmd[:] = 0.0        # the goal command ramps up again once the torso is straight
    else:
        WAIST_STATE["wait_n"], WAIST_STATE["released"] = 0, False
        t[iw[0]] = float(np.clip(t[iw[0]], -WAIST_YAW_STAND, WAIST_YAW_STAND))
    WAIST_STATE["last"] = [float(v) for v in t[iw]]
    WAIST_STATE["limited"] = bool(np.abs(t[iw] - target[iw]).max() > 1e-6)
    WAIST_STATE["base_waiting"] = waiting
    return t, bvel


# Squat (action "base_height", SONIC): pelvis target height -> planner squat height. Bench (loco_cap_bench squat_*,
# 2026-11-27): planner height 0.6 / 0.5 / 0.4 / default -> pelvis 0.640 / 0.567 / 0.519 / 0.496 m, stand 0.787 m,
# back up in ~1 s. A walking command while squatting first stands the robot up (base waits until STAND_Z_OK).
SQUAT_Z_MIN, SQUAT_Z_MAX, STAND_Z_OK = 0.50, 0.70, 0.74
SQUAT_TABLE = [(0.519, 0.4), (0.567, 0.5), (0.640, 0.6)]          # pelvis z -> planner height
POSTURE = {"z": None, "rising": False}


def squat_planner_height(z):
    if z <= SQUAT_TABLE[0][0]:
        return -1.0                       # the planner's default squat (pelvis ~0.50 m)
    for (z0, h0), (z1, h1) in zip(SQUAT_TABLE, SQUAT_TABLE[1:]):
        if z <= z1:
            return h0 + (h1 - h0) * (z - z0) / (z1 - z0)
    (z0, h0), (z1, h1) = SQUAT_TABLE[-2], SQUAT_TABLE[-1]
    return min(0.66, h1 + (h1 - h0) * (z - z1) / (z1 - z0))


def set_base_height(z):
    if z is None or float(z) >= SQUAT_Z_MAX:
        if POSTURE["z"] is not None:
            loco.wbc.set_posture(sonic_mod.IDLE, -1.0)
            log("base_height: stand up")
        POSTURE.update(z=None)
        return
    z = float(np.clip(float(z), SQUAT_Z_MIN, SQUAT_Z_MAX))
    h = squat_planner_height(z)
    loco.wbc.set_posture(4, h)            # planner V2 mode 4 = squat
    POSTURE.update(z=z, rising=False)
    log(f"base_height {z:.3f} m: squat (planner height {h:.3f})")


# Bend (action "waist_bend", SONIC): waist pitch in rad (0.05-0.52, forward; null / <= 0.05 = straight). SONIC alone
# keeps the torso upright (30 deg asked -> 2-7 deg), so while bending the waist pitch goes to the joint directly with an
# integral term and a stiffer waist-pitch PD (SonicLoco.waist_direct, sonic.bend_gain_hook; bench bend_*: 15 deg ->
# 15.3, 30 deg -> 29.8 = joint limit, standing / squatting / kneeling, no fall, drift <= 0.16 m; lowest palm 0.84 m
# standing, 0.50 m in a 0.5 squat, 0.40 m kneeling). A walking command straightens it first (the waist guard then waits
# for the torso as for any waist pose). Task-file waist pitches (K03 starts at 0.108 rad) stay with SONIC as before.
BEND = {"p": None}


# Carry stabiliser (action "carry_level", SONIC direct arms): true / "both" / "left" / "right" / [sides]; false or
# null = off. Palms held level and at a steady height while walking (tools/g1/carry_level.py; bench carry: palm z
# range 7.7-11.6 -> 2.9 cm, see README_sonic.md). Explicit only: it re-solves the arm joints every control step.
CARRY = {"sides": ()}


def set_carry_level(v):
    global CARRY_LEVEL
    sides = (("left", "right") if v is True or v == "both" else (v,) if isinstance(v, str)
             else tuple(v) if isinstance(v, (list, tuple)) else ())
    if CARRY_LEVEL is None and sides:
        from tools.g1.carry_level import CarryLevel
        CARRY_LEVEL = CarryLevel(armkin(), names, sonic_mod.CONTROL_DT, lambda: (
            *robot.get_world_pose(), robot.get_linear_velocity(), robot.get_angular_velocity()), stage, ROBOT_ROOT)
        loco.arm_post = CARRY_LEVEL
    if CARRY_LEVEL is not None:
        CARRY_LEVEL.set(sides)
    if tuple(CARRY_LEVEL.sides if CARRY_LEVEL is not None else ()) != CARRY["sides"]:
        CARRY["sides"] = tuple(CARRY_LEVEL.sides) if CARRY_LEVEL is not None else ()
        log(f"carry_level {list(CARRY['sides']) or 'off'}")


CARRY_LEVEL = None


def set_waist_bend(p, why=""):
    BEND["ee"] = False
    if p is None or float(p) <= sonic_mod.BEND_MIN:
        if BEND["p"] is not None:
            log(f"waist_bend: straighten{why}")
        BEND["p"] = None
        loco.waist_direct = False
        return
    BEND["p"] = float(np.clip(float(p), sonic_mod.BEND_MIN + 0.01, 0.52))
    loco.waist_direct = True
    log(f"waist_bend {BEND['p']:.3f} rad")


def bend_guard(target, bvel):
    if BEND["p"] is None:
        return target
    moving = float(np.abs(bvel).max()) > 0.01 or (GOAL is not None and GOAL.active and not GOAL.done)
    if moving:
        set_waist_bend(None, " (base moves)")
        return target
    t = target.copy()
    t[idx["waist_pitch_joint"]] = BEND["p"]
    return t


def posture_guard(bvel):
    """walking while squatting: stand up first, the base waits until the pelvis is back above STAND_Z_OK"""
    if POSTURE["z"] is None and not POSTURE["rising"]:
        return bvel
    moving = float(np.abs(bvel).max()) > 0.01 or (GOAL is not None and GOAL.active and not GOAL.done)
    if not moving:
        return bvel
    if POSTURE["z"] is not None:
        loco.wbc.set_posture(sonic_mod.IDLE, -1.0)
        POSTURE.update(z=None, rising=True)
        log("base moves while squatting: stand up first")
    if float(robot.get_world_pose()[0][2]) < STAND_Z_OK:
        if GOAL is not None:
            GOAL.cmd[:] = 0.0
        return np.zeros(3)
    POSTURE["rising"] = False
    return bvel


def base_pose2d():
    p, q = robot.get_world_pose()
    w, x, y, z = (float(v) for v in q)
    return (float(p[0]), float(p[1]), math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def armkin():
    """Both-arm kinematics from the stage's joint frames (tools/g1/arm_ik.py), built on first use."""
    global ARMKIN
    if ARMKIN is None:
        from tools.g1.arm_ik import ArmKin
        ARMKIN = ArmKin(stage, ROBOT_ROOT)
    return ARMKIN


def ee_targets(act, start_row):
    """Action "ee": {"left"/"right": rows of [x, y, z, qw, qx, qy, qz]} palm poses in the pelvis frame, optional
    "ee_duration_s": the first row is reached along a straight line (slerped orientation) from the current target
    palm pose over that many seconds of control rows. Returns {side: [4x4 per row]}."""
    from tools.g1.arm_ik import interp_T, pose7_to_T
    out = {}
    for side, rows in (act.get("ee") or {}).items():
        if side not in ("left", "right") or not rows:
            continue
        Ts = [pose7_to_T(np.asarray(r, dtype=float)) for r in rows]
        dur = float(act.get("ee_duration_s") or 0.0)
        n = int(round(dur * args.control_hz))
        if n > 1:
            qd = {jn: float(start_row[idx[jn]]) for jn in armkin().jp}
            T0 = armkin().fk(side, qd)
            Ts = [interp_T(T0, Ts[0], (k + 1) / n) for k in range(n)] + Ts[1:]
        out[side] = Ts
    return out


def observe(step, frames):
    global CV_FROM_USD
    from pxr import Gf, UsdGeom
    art = api._get_articulation()
    p, q = (np.asarray(v, dtype=float) for v in art.get_world_pose())
    qj = robot.get_joint_positions()
    w, x, y, z = q
    Rwb = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    v_b = Rwb.T @ np.asarray(art.get_linear_velocity(), dtype=float)
    w_b = Rwb.T @ np.asarray(art.get_angular_velocity(), dtype=float)
    obs = {"interface": IFACE["interface"], "t": round(hook._t_now or 0.0, 4), "step": step, "task": args.task,
           "level": args.level,
           "instruction": task_info.get("instruction_zh") or task_info.get("instruction_en", ""),
           "instruction_en": task_info.get("instruction_en", ""),
           "joint_names": names, "q": [float(v) for v in qj],
           "dq": [float(v) for v in robot.get_joint_velocities()],
           "base_pose": [*map(float, p), *map(float, q)],
           "base_vel": [float(v_b[0]), float(v_b[1]), float(w_b[2])],
           "imu": {"quat": [*map(float, q)], "gyro": [*map(float, w_b)]},
           "gripper": {s: grip_norm(s, qj) for s in ("left", "right")}}
    if FLOATING:             # tilt / fall risk, base goal status, odometry since the last base_goal (or the start)
        from tools.g1.base_goal import fall_risk
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))
        obs["tilt_deg"] = round(tilt, 2)
        obs["fall_risk"] = round(fall_risk(tilt, math.hypot(w_b[0], w_b[1])), 3)
        if GOAL is not None:
            pose2 = base_pose2d()
            obs["odom"] = [round(v, 4) for v in GOAL.odom(pose2)]
            obs["goal_active"] = bool(GOAL.active)
            obs["goal_done"] = bool(GOAL.done) if GOAL.goal is not None else None
            # blocked: walking without getting closer (base_goal.py), or nav_goal without a path / still stuck after
            # replanning (nav.py); the goal stopped, goal_done stays false
            obs["goal_blocked"] = bool(GOAL.blocked) if GOAL.goal is not None else None
            if GOAL is NAVG and GOAL.goal is not None:
                obs["nav"] = {"state": GOAL.state, "path_m": round(nav_mod.path_length(GOAL.path), 3),
                              "replans": GOAL.replans, "events": GOAL.events[-3:]}
            if GOAL.goal is not None:
                from tools.g1.base_goal import rel
                obs["goal_err"] = [round(v, 4) for v in rel(pose2, GOAL.goal)]
        if SONIC:
            obs["waist_limited"] = WAIST_STATE["limited"]          # waist target changed by the waist guard
            obs["base_waiting_waist"] = WAIST_STATE["base_waiting"]
            # goal stopped by the waist guard: bent torso (|waist| rad) that did not straighten in WAIST_WAIT_S
            obs["goal_block_reason"] = WAIST_STATE["block_reason"] if WAIST_STATE["blocked"] else None
            obs["waist_abs"] = WAIST_STATE["waist_abs"]
            # with goal_block_reason: shoulder joints in an extreme pose (lower the arms, then move again)
            obs["arms_out"] = WAIST_STATE["arms_out"] if WAIST_STATE["blocked"] else []
            obs["base_height"] = round(float(p[2]), 3)            # pelvis height (m)
            obs["posture"] = {"squat_z": POSTURE["z"], "rising": POSTURE["rising"], "waist_bend": BEND["p"],
                              "carry_level": list(CARRY["sides"])}
    try:                     # palm poses (pelvis frame) from the measured joints, and the last "ee" IK residuals
        from tools.g1.arm_ik import T_to_pose7
        qd = {jn: float(qj[idx[jn]]) for jn in armkin().jp}
        obs["ee_pose"] = {s: T_to_pose7(armkin().fk(s, qd)) for s in ("left", "right")}
        if EE_IK:
            obs["ee_ik"] = dict(EE_IK)
        if any(ARM_STOP["on"].values()) or ARM_STOP["events"]:
            obs["arm_blocked"] = {s: (dict(ARM_STOP["blocked"][s]) if ARM_STOP["blocked"][s] else None)
                                  for s in ("left", "right")}
    except Exception as e:   # noqa: BLE001  (a robot USD without the joint frames: no ee fields)
        obs["ee_pose_error"] = f"{type(e).__name__}: {e}"
    if POLICY_CAMS:
        if CV_FROM_USD is None:
            CV_FROM_USD = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), 180))  # usd cam -> OpenCV axes
        pel = Gf.Matrix4d().SetRotate(Gf.Quatd(*map(float, q))) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(*map(float, p)))
        obs["images"], obs["depth"], obs["cameras"] = {}, {}, {}
        for c in POLICY_CAMS:
            if c not in frames:
                continue
            obs["images"][c] = {"shape": list(frames[c].shape), "encoding": "raw_rgb8", "data": frames[c].tobytes()}
            if c in LAST_DEPTH:
                d = LAST_DEPTH[c]
                dm = np.where(np.isfinite(d) & (d > 0), np.clip(d * 1000.0, 0, 65535), 0).astype(np.uint16)
                obs["depth"][c] = {"shape": list(dm.shape), "dtype": "uint16", "unit": "mm", "data": dm.tobytes()}
            cs = CAM_SPECS[c]
            cam_w = UsdGeom.Xformable(stage.GetPrimAtPath(cams_paths[c])).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            m = CV_FROM_USD * cam_w * pel.GetInverse()
            t_, r_ = m.ExtractTranslation(), m.ExtractRotationQuat()
            obs["cameras"][c] = {"K": cs["K"], "width": cs["width"], "height": cs["height"],
                                 "pose_pelvis": [*map(float, t_), float(r_.GetReal()), *map(float, r_.GetImaginary())]}
    if args.truth:
        obs["truth"] = truth()
    return obs


# ---------------------------------------------------------------- episode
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

target = ctrl["target"].copy() if FLOATING else robot.get_joint_positions().copy()
step, done, end_reason, t_wall = 0, False, "max_s", time.time()
WALL_DL = float(os.environ.get("BMK_WALL_DEADLINE") or 0)
# 被测方宣布完成 / 放弃（12-09 G1 A 轨；同 G2 的 bmk/adapters/geniesim_launch._policy_done）：技能服务写 BMK_POLICY_DONE_FILE
# （JSON，status = complete / abandon）后再给判定 BMK_POLICY_DONE_GRACE_S 仿真秒（缺省 5）；到点还没判成功就判失败、结束回合，
# end_reason = policy_complete_unverified / policy_abandon，不空转到 t_max
POLICY_DONE = {"path": os.environ.get("BMK_POLICY_DONE_FILE") or "", "grace": float(os.environ.get("BMK_POLICY_DONE_GRACE_S") or 5),
               "t0": None, "status": None}


def policy_done_check(now):
    """返回结束原因（到点没判成功）或 None。"""
    pd = POLICY_DONE
    if not pd["path"] or hook.judge is None or hook.judge.done or not os.path.exists(pd["path"]):
        return None
    if pd["t0"] is None:
        try:
            pd["status"] = json.load(open(pd["path"])).get("status") or "complete"
        except Exception:
            pd["status"] = "complete"
        pd["t0"] = now
        log(f"policy declared {pd['status']} at t={now:.1f} s; judging for {pd['grace']} more s")
        return None
    if now - pd["t0"] >= pd["grace"]:
        reason = "policy_abandon" if pd["status"] == "abandon" else "policy_complete_unverified"
        hook.judge._finish(False, reason)
        log(f"judge not passed {pd['grace']} s after the policy declared {pd['status']}: {reason}, episode ended")
        return reason
    return None
fall_steps = 0
if FLOATING:
    from tools.g1.base_goal import BaseGoal
    GOAL = BaseGoal([BASE_VEL_LIM[k][0] for k in ("vx", "vy", "wz")], [BASE_VEL_LIM[k][1] for k in ("vx", "vy", "wz")])
    GOAL.start(base_pose2d())
    BGOAL = GOAL             # base_goal: straight closed loop; nav_goal: tools/g1/nav.py Navigator (path around obstacles)
    from tools.g1 import nav as nav_mod
    NAV_MB = [None]          # nav.MapBuilder of this episode (built on the first nav_goal)
    # debug: NAV_DUMP_T="2,40" -> at those sim times build the map around the robot, save NAV_DUMP_DIR/map_<t>.png and
    # log every moving body's map position against its physics and USD position
    NAV_DUMP_T = sorted(float(v) for v in os.environ.get("NAV_DUMP_T", "").split(",") if v.strip())
    NAVG = nav_mod.Navigator([BASE_VEL_LIM[k][0] for k in ("vx", "vy", "wz")], [BASE_VEL_LIM[k][1] for k in ("vx", "vy", "wz")])
n_ctrl_max = int(args.max_s * args.control_hz)
try:
    while step < n_ctrl_max and not done:
        frames = render_frames() if (args.cams or (video_dir and step % vid_every == 0)) else {}
        if video_dir and frames and step % vid_every == 0:
            save_video(frames)
        rows = [with_finger_des(target)]
        explicit_bv = False
        if client is not None:
            client.send(msgpack.packb(observe(step, frames), use_bin_type=True))
            act = msgpack.unpackb(client.recv(), raw=False)
            if act.get("done"):
                done, end_reason = True, "policy_done"
            arm_stop_action(act)
            jn = act.get("joint_names") or names
            fields = {k: act[k] for k in ("q", "gripper", "base_vel") if act.get(k) is not None and len(act[k])}
            if "base_vel" in fields:
                fields["base_vel"] = np.atleast_2d(np.asarray(fields["base_vel"], dtype=float))
                lo = np.array([BASE_VEL_LIM[k][0] for k in ("vx", "vy", "wz")])
                hi = np.array([BASE_VEL_LIM[k][1] for k in ("vx", "vy", "wz")])
                fields["base_vel"] = np.clip(fields["base_vel"], lo, hi)
                if not FLOATING and not KIN_BASE:
                    fields.pop("base_vel")          # base-fix: ignored
            if SONIC and act.get("step_ref"):      # EXPERIMENT: one scaled single-step reference (sonic.inject_step)
                sr = act["step_ref"]
                n_sr = loco.wbc.inject_step(float(sr.get("alpha", 1.0)), tuple(sr.get("dir", (1.0, 0.0))),
                                            sr.get("joints", "stride"), float(sr.get("speed", 0.3)))
                log(f"step_ref alpha {float(sr.get('alpha', 1.0)):.2f} {sr.get('joints', 'stride')}: {n_sr} frames")
            if SONIC and "base_height" in act:
                set_base_height(act["base_height"])
            if SONIC and args.sonic_arms == "direct" and "carry_level" in act:
                set_carry_level(act["carry_level"])
            if SONIC and "waist_bend" in act:
                set_waist_bend(act["waist_bend"])
            if FLOATING and GOAL is not None:
                if act.get("nav_goal") is not None and len(act["nav_goal"]):
                    t_map = time.time()
                    pose_now = base_pose2d()
                    gx, gy, _ = nav_mod.compose(pose_now, list(np.asarray(act["nav_goal"], dtype=float).reshape(-1, 3)[-1]))
                    if NAV_MB[0] is None:      # colliders listed and the static layer sampled once per episode
                        NAV_MB[0] = nav_mod.MapBuilder(stage, skip_prefixes=(ROBOT_ROOT,))
                    span = nav_mod.NAV_MARGIN
                    nav_bounds = (min(pose_now[0], gx) - span, min(pose_now[1], gy) - span,
                                  max(pose_now[0], gx) + span, max(pose_now[1], gy) + span)
                    grid = NAV_MB[0].grid(nav_bounds, sim_time)
                    GOAL.cancel()
                    GOAL = NAVG
                    GOAL.set(pose_now, act["nav_goal"], grid,
                             remap=lambda b=nav_bounds: NAV_MB[0].grid(b, sim_time))
                    log(f"nav_goal {np.round(np.asarray(act['nav_goal'], dtype=float).reshape(-1, 3)[-1], 3).tolist()} "
                        f"from {np.round(pose_now, 3).tolist()} -> goal {np.round(GOAL.goal, 3).tolist()}: {GOAL.state}, "
                        f"path {nav_mod.path_length(GOAL.path):.2f} m / {len(GOAL.path)} waypoints, start clearance "
                        f"{grid.clearance(*pose_now[:2]):.2f} m, map + plan {time.time() - t_map:.2f} s")
                elif act.get("base_goal") is not None and len(act["base_goal"]):
                    GOAL.cancel()
                    GOAL = BGOAL
                    GOAL.set(base_pose2d(), act["base_goal"])
                    log(f"base_goal {np.round(np.asarray(act['base_goal'], dtype=float).reshape(-1, 3)[-1], 3).tolist()} "
                        f"from {np.round(GOAL.anchor, 3).tolist()} -> goal {np.round(GOAL.goal, 3).tolist()}")
                elif "base_vel" in fields and not reach_hold_zero(fields):
                    GOAL.cancel()                   # an explicit velocity overrides the goal
            # a zero base_vel ("stand still", K03 sends it every row while grasping) keeps the reach policy holding;
            # before, it handed back to SONIC, which stepped the pelvis 5-8 cm and the client aborted the grasp
            explicit_bv = "base_vel" in fields and not reach_hold_zero(fields)
            ee = ee_targets(act, target) if act.get("ee") else {}
            n_rows = max([len(v) for v in fields.values()] + [len(v) for v in ee.values()], default=0)
            if n_rows:
                rows, bv_rows, row = [], [], with_finger_des(target)
                for r in range(n_rows):
                    row = row.copy()
                    if "q" in fields:
                        for n, v in zip(jn, fields["q"][min(r, len(fields["q"]) - 1)]):
                            if n in idx:
                                row[idx[n]] = float(v)
                    waist_ik = EE_WAIST and SONIC and ee and float(np.abs(ctrl["base_vel"]).max()) < 0.01 and not (
                        GOAL is not None and GOAL.active and not GOAL.done)
                    if EE_WAIST and "q" in fields and any(w_ in jn for w_ in
                                                           ("waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint")):
                        for w_ in ("waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"):
                            WAIST_BASE[w_] = float(row[idx[w_]])
                    if waist_ik:      # arms alone first, the waist (back towards the client's waist) only if short
                        from tools.g1.arm_ik import WAIST as _W
                        qd = {jn: float(row[idx[jn]]) for jn in armkin().jp}
                        if not WAIST_BASE:
                            WAIST_BASE.update({w_: qd[w_] for w_ in _W})
                        q_up = dict(qd)
                        for w_ in _W:
                            q_up[w_] = qd[w_] + float(np.clip(WAIST_BASE[w_] - qd[w_], -0.05, 0.05))
                        arm_res, arm_q = {}, dict(q_up)
                        for s_, Ts in ee.items():
                            qs_, pe_, re_ = armkin().ik(s_, Ts[min(r, len(Ts) - 1)], q_up)
                            arm_res[s_] = (pe_, re_)
                            arm_q.update({k: v for k, v in qs_.items() if s_ in k})
                        if max(v[0] for v in arm_res.values()) <= EE_WAIST_MIN:
                            for jn_, v in arm_q.items():
                                row[idx[jn_]] = v
                            for s_, (pe, re_) in arm_res.items():
                                EE_IK[s_] = {"pos_err_m": round(pe, 4), "rot_err_deg": round(re_, 2)}
                            if BEND["p"] is not None and q_up["waist_pitch_joint"] <= sonic_mod.BEND_MIN + 0.01 \
                                    and BEND.get("ee"):
                                set_waist_bend(None, " (ee waist IK upright)")
                            elif BEND["p"] is not None and BEND.get("ee"):
                                BEND["p"] = float(q_up["waist_pitch_joint"])
                            waist_ik = False
                            ee_done = True
                        else:
                            ee_done = False
                    else:
                        ee_done = False
                    if (EE_WHOLE or waist_ik) and ee:    # config C / EE_WAIST: waist + arms in one IK
                        from tools.g1.arm_ik import ik_whole
                        qd = {jn: float(row[idx[jn]]) for jn in armkin().jp}
                        qs, res = ik_whole(armkin(), {s_: Ts[min(r, len(Ts) - 1)] for s_, Ts in ee.items()}, qd,
                                           bounds=EE_WAIST_BOUNDS if waist_ik else None,
                                           waist_home=0.3 if waist_ik else 0.0,
                                           waist_ref=dict(WAIST_BASE) if waist_ik else None)
                        for jn_, v in qs.items():
                            row[idx[jn_]] = v
                        for s_, (pe, re_) in res.items():
                            EE_IK[s_] = {"pos_err_m": round(pe, 4), "rot_err_deg": round(re_, 2)}
                        if waist_ik:                 # pitch through the bend path (else SONIC keeps it upright)
                            wp = float(qs["waist_pitch_joint"])
                            if wp > sonic_mod.BEND_MIN + 0.01:
                                if BEND["p"] is None or abs(BEND["p"] - wp) > 1e-3:
                                    BEND["p"] = float(np.clip(wp, sonic_mod.BEND_MIN + 0.01, 0.52))
                                    BEND["ee"] = True            # bend owned by the ee waist IK (not waist_bend)
                                    loco.waist_direct = True
                            elif BEND["p"] is not None:
                                set_waist_bend(None, " (ee waist IK upright)")
                    for side, Ts in (ee.items() if not (EE_WHOLE or waist_ik or ee_done) else ()):   # arm IK
                        qd = {jn: float(row[idx[jn]]) for jn in armkin().jp}
                        qs, pe, re_ = armkin().ik(side, Ts[min(r, len(Ts) - 1)], qd)
                        for jn in qs:
                            if side in jn:
                                row[idx[jn]] = qs[jn]
                        EE_IK[side] = {"pos_err_m": round(pe, 4), "rot_err_deg": round(re_, 2)}
                    if "gripper" in fields:
                        g = fields["gripper"][min(r, len(fields["gripper"]) - 1)]
                        for side, gv in zip(("left", "right"), g):
                            for j in FINGER_JOINTS[side]:
                                row[idx[j]] = FINGER_OPEN[j] + float(np.clip(gv, 0, 1)) * (FINGER_SHUT[j] - FINGER_OPEN[j])
                    rows.append(row)
                    bv_rows.append(fields["base_vel"][min(r, len(fields["base_vel"]) - 1)]
                                   if "base_vel" in fields else ctrl["base_vel"])
            else:
                bv_rows = [ctrl["base_vel"]]
        else:
            bv_rows = [ctrl["base_vel"]]
        for row, bvel in zip(rows, bv_rows):
            target = row
            if FLOATING and NAV_DUMP_T and sim_time >= NAV_DUMP_T[0]:
                td = NAV_DUMP_T.pop(0)
                if NAV_MB[0] is None:
                    NAV_MB[0] = nav_mod.MapBuilder(stage, skip_prefixes=(ROBOT_ROOT,))
                pz = base_pose2d()
                gd = NAV_MB[0].grid((pz[0] - 5, pz[1] - 5, pz[0] + 5, pz[1] + 5), sim_time)
                marks = [(pz[0], pz[1], (0, 160, 0))]
                for b, kind, c, ph, us in nav_mod.body_report(NAV_MB[0]):
                    log(f"[navmap] t={sim_time:.2f} {b} ({kind}): map centre {np.round(c, 3).tolist()}, physics "
                        f"{None if ph is None else np.round(ph, 3).tolist()}, usd {np.round(us, 3).tolist()}")
                    marks.append((c[0], c[1], (220, 0, 0)))
                d = Path(os.environ.get("NAV_DUMP_DIR", "/tmp"))
                d.mkdir(parents=True, exist_ok=True)
                nav_mod.grid_png(gd, str(d / f"map_{td:g}.png"), marks)
            if SONIC and SONIC_TARGET and explicit_bv:
                loco.wbc.target_rel = None          # an explicit base_vel overrides the goal (and its target)
            if SONIC and REACH_POLICY and explicit_bv and REACH["on"]:
                reach_off("explicit base_vel")
            if SONIC and REACH_POLICY and not explicit_bv and reach_goal_step(1.0 / args.control_hz):
                bvel = np.zeros(3)
            elif SONIC and SONIC_TARGET and not explicit_bv and target_goal_step(1.0 / args.control_hz):
                bvel = np.zeros(3)
            elif FLOATING and GOAL is not None and GOAL.active and not explicit_bv:
                bvel = GOAL.step(base_pose2d(), 1.0 / args.control_hz)
                if GOAL.blocked:
                    log(f"{'nav_goal ' + GOAL.state if GOAL is NAVG else 'base_goal blocked (no progress)'}, stopped; "
                        f"goal_err {[round(float(v), 3) for v in GOAL.err]}")
            if REACH_DEBUG and REACH_POLICY:
                reach_debug(1.0 / args.control_hz)
            target = arm_stop_guard(target) if (any(ARM_STOP["on"].values()) or any(ARM_STOP["blocked"].values())) \
                else target
            target = finger_rate_guard(target)
            if SONIC:                # SONIC applies every body joint at its own tick (same physics step)
                target = bend_guard(target, np.asarray(bvel, dtype=float))
                target, bvel = waist_guard(target, np.asarray(bvel, dtype=float))
                bvel = posture_guard(bvel)
                ctrl["target"], ctrl["base_vel"] = target, bvel
                upper_rec(target, bvel)
            elif FLOATING:           # legs / waist stay with the walking policy
                target[loco.i_leg] = ctrl["target"][loco.i_leg]
                target[loco.i_waist] = ctrl["target"][loco.i_waist]
                ctrl["target"], ctrl["base_vel"] = target, np.asarray(bvel, dtype=float)
            if not SONIC:
                robot.apply_action(ArticulationAction(joint_positions=target))
            if KIN_BASE and not FLOATING:    # config C: teleport the fixed base along base_vel (body frame)
                bp, bq = robot.get_world_pose()
                if not KIN_POSE:
                    KIN_POSE[:] = [float(bp[0]), float(bp[1]), float(bp[2]),
                                   math.atan2(2 * (bq[0] * bq[3] + bq[1] * bq[2]), 1 - 2 * (bq[2] ** 2 + bq[3] ** 2))]
                bv = np.asarray(bvel, dtype=float)
                if np.abs(bv).max() > 1e-6:
                    dt_c = 1.0 / args.control_hz
                    yw = KIN_POSE[3]
                    KIN_POSE[0] += (math.cos(yw) * bv[0] - math.sin(yw) * bv[1]) * dt_c
                    KIN_POSE[1] += (math.sin(yw) * bv[0] + math.cos(yw) * bv[1]) * dt_c
                    KIN_POSE[3] += bv[2] * dt_c
                    robot.set_world_pose(position=np.array(KIN_POSE[:3]),
                                         orientation=np.array([math.cos(KIN_POSE[3] / 2), 0, 0, math.sin(KIN_POSE[3] / 2)]))
            for _ in range(per_ctrl):
                physics_step(api)
            hook.step_callback(env, None)
            env.current_step += 1
            step += 1
            # video at --video-fps also inside a chunk (the loop top renders only once per policy decision);
            # the row that ends the chunk is rendered at the next loop top
            if video_dir and step % vid_every == 0 and row is not rows[-1]:
                save_video(render_frames())
            if hook.judge is not None and hook.judge.done:
                done, end_reason = True, "judge_done"
                break
            # 墙钟截止（BMK_WALL_DEADLINE，统一流程的每回合墙钟上限；12-09）：到点正常结束、照常出判定结果（报告记“未完成”），
            # 不等外层 timeout 杀进程（杀掉就没有 result.json，回合判无效）
            pd_end = policy_done_check(hook._t_now or sim_time)
            if pd_end:
                done, end_reason = True, pd_end
                break
            if WALL_DL and time.time() >= WALL_DL:
                done, end_reason = True, "wall_deadline"
                log(f"wall deadline BMK_WALL_DEADLINE reached at t={sim_time:.2f} s: episode ended")
                break
            if FLOATING:             # fallen (pelvis tilt > 60 deg for 0.4 s): end, do not let the controller flail on
                _, bq = robot.get_world_pose()
                gz = 1 - 2 * (float(bq[1]) ** 2 + float(bq[2]) ** 2)     # world z of the pelvis z axis
                fall_steps = fall_steps + 1 if gz < 0.5 else 0
                if fall_steps >= int(0.4 * args.control_hz):
                    done, end_reason = True, "robot_fallen"
                    log(f"robot fallen at t={sim_time:.2f} s (pelvis tilt > 60 deg for 0.4 s): episode ended")
                    break
            if step >= n_ctrl_max:
                break
except Exception as e:  # keep the verdict even if the policy link dies
    end_reason = f"error: {type(e).__name__}: {e}"
    log(end_reason)
finally:
    upper_rec_save()
    if os.environ.get("G1_GEOM"):
        geom_report("end")
    hook.end_callback(env, None, reason=None if not end_reason.startswith("error") else end_reason)
    res = json.loads((hook.out_dir / "result.json").read_text(encoding="utf-8"))
    res["runner"] = {"task": args.task, "level": args.level, "robot_usd": args.robot_usd, "policy": args.policy,
                     "end": end_reason, "control_steps": step, "sim_s": round(sim_time, 3),
                     "wall_s": round(time.time() - t_wall, 1), "physics_hz": args.physics_hz,
                     "control_hz": args.control_hz, "video": str(video_dir) if video_dir else None,
                     "base": args.base, "start_pose": args.start_pose or None,
                     "loco": (args.sonic_models + "/planner_sonic.onnx" if SONIC else args.loco) if FLOATING else None,
                     "loco_ctrl": args.loco_ctrl if FLOATING else None,
                     "foot_material_prims": FOOT_PRIMS if FLOATING else None,
                     "physics_settings": SIM_SETTINGS or "scene", "manifest": manifest_report,
                     "env_contacts": ENV_CONTACTS if os.environ.get("NAV_CONTACTS") == "1" else None,
                     "arm_stops": ARM_STOP["events"] if (any(ARM_STOP["on"].values()) or ARM_STOP["events"]) else None,
                     "arm_contact_peak_n": ARM_STOP["peak_n"] if any(ARM_STOP["on"].values()) else None}
    (hook.out_dir / "result.json").write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
    if video_dir:
        (video_dir / "frames.json").write_text(json.dumps({"t": frame_log, "fps": args.video_fps}), encoding="utf-8")
    r = res.get("result") or {}
    log(f"done: {end_reason}, {step} control steps, sim {sim_time:.2f} s; judge success={r.get('success')} "
        f"end_reason={r.get('end_reason')} tags={r.get('failure_tags')}; errors={res.get('errors', [])[:3]}")
    if os.environ.get("NAV_CONTACTS") == "1":
        log(f"env contacts (robot vs anything above {ENV_CONTACT_Z} m): " + (json.dumps(ENV_CONTACTS)[:600] or "none"))
    log(f"RESULT_DIR {hook.out_dir}")
    if client is not None:
        client.close()
    app.close()
