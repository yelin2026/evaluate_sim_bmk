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
ap.add_argument("--robot-usd", default="/geniesim_assets/robot/unitree_g1/g1-29dof-dex1-base-fix-usd/g1_29dof_with_dex1_base_fix1.usd")
ap.add_argument("--policy", default="none", help="host:port of the policy websocket server, or none (hold pose)")
ap.add_argument("--max-s", type=float, default=40.0, help="episode limit in simulated seconds")
ap.add_argument("--physics-hz", type=float, default=120.0)
ap.add_argument("--control-hz", type=float, default=30.0)
ap.add_argument("--settle-s", type=float, default=0.5, help="physics settling before the episode clock starts")
ap.add_argument("--grip-open", default="lower", help="which finger-joint limit is open (upper|lower); Dex1: lower (probe 2026-11-24: lower 0.12 m apart, upper 0.045 m)")
ap.add_argument("--cams", default="", help="comma list of cameras sent to the policy (head)")
ap.add_argument("--truth", action="store_true", help="send ground truth in obs (reference solutions only)")
ap.add_argument("--video", default="", help="directory: save third-person + head frames (png) for an mp4")
ap.add_argument("--video-fps", type=float, default=15.0)
ap.add_argument("--probe-gripper", action="store_true", help="print finger gap at both joint limits and exit")
ap.add_argument("--init-pose", default="", help='JSON {joint: deg} overriding the task file\'s init_joint_positions_deg, '
                '"arms_down" = both arms hanging at the sides')
args = ap.parse_args()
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
for root in (ROBOT_ROOT, OBJECTS_ROOT):
    rp = stage.GetPrimAtPath(root)
    for prim in (Usd.PrimRange(rp) if rp and rp.IsValid() else []):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            if not prim.HasAPI(PhysxSchema.PhysxContactReportAPI):
                PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.0)
            n_contact += 1
log(f"scene {usd} (layout {layer_data.get('layout_json', '')[:80]}), contact reports on {n_contact} bodies")

# ---------------------------------------------------------------- physics
dt = 1.0 / args.physics_hz
per_ctrl = max(1, int(round(args.physics_hz / args.control_hz)))
sim = SimulationContext(physics_dt=dt, rendering_dt=dt * per_ctrl, stage_units_in_meters=1.0)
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
robot.set_joint_positions(q0)
robot.apply_action(ArticulationAction(joint_positions=q0))

sim_time = 0.0


def physics_step(api=None):
    global sim_time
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
        # third-person view: 1.6 m behind-left of the robot, looking at a point 0.8 m in front of it
        from isaacsim.core.utils.xforms import get_world_pose
        p, qw = get_world_pose(f"{ROBOT_ROOT}/pelvis")
        yaw = 2 * math.atan2(float(qw[3]), float(qw[0]))
        fwd = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        left = np.array([-fwd[1], fwd[0], 0.0])
        eye = np.asarray(p) - 1.3 * fwd + 0.9 * left + np.array([0, 0, 0.9])
        tgt = np.asarray(p) + 0.8 * fwd + np.array([0, 0, 0.1])
        cam = UsdGeom.Camera.Define(stage, "/World/EvalCams/third")
        cam.CreateFocalLengthAttr(16.0)
        cam.CreateHorizontalApertureAttr(20.955)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.02, 200))
        m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*tgt), Gf.Vec3d(0, 0, 1)).GetInverse()
        UsdGeom.Xformable(cam.GetPrim()).AddTransformOp().Set(m)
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
    sim.pause()                      # with the timeline playing, a render update also steps physics behind the hook
    rep.orchestrator.step(rt_subframes=1, pause_timeline=False)
    sim.play()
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
target = robot.get_joint_positions().copy()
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
        for row in rows:
            target = row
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
                     "control_hz": args.control_hz, "video": str(video_dir) if video_dir else None}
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
