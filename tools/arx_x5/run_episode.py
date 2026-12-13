"""Run one evaluation episode of a generated task (generative-sim-bmk robot.preset arx_x5) with two ARX X5 arms fixed at
a table edge (RoboDojo dual_x5) in plain Isaac Sim, judged online by BmkJudgeHook (bmk/adapters/geniesim_hook.py), like
tools/r1pro/run_episode.py does for the Galaxea R1 Pro.

  python3 tools/arx_x5/run_episode.py --task <name> --scene <task USD> --policy 127.0.0.1:<port> [--truth] [--video dir]

Scene: the task USD written by bmk-robot-arx-x5 bmk_robot_arx_x5/x5_task.py: /World/Robot references
robot/arx_x5/arx_x5_dual.usd at the table-edge mount (x, y, table top, yaw); foreground objects under /World/Objects;
root layer customLayerData init_joint_positions_deg {joint: deg (arm) | m (fingers)}.

Episode loop (synchronous; physics paused while the policy thinks): obs -> policy -> action chunk -> each row held for
one control step (physics_hz / control_hz physics steps, targets ramped across the substeps). Policy protocol
arx-x5-bmk/0.1 (websocket, msgpack):
  obs    = {"interface", "t", "step", "task", "instruction", "instruction_en", "joint_names", "q", "dq",
            "mount": [x, y, z, yaw_deg] (world pose of the robot frame base_link), "base_link_pose": [x,y,z,qw,qx,qy,qz],
            "ee_pose": {"left" | "right": [x,y,z,qw,qx,qy,qz]} (<side>_link6, world; TCP = +0.145 m along its x),
            "gripper": {"left" | "right": finger joint7 (m)}, "images" (--cams), "truth" (--truth only: objects, hands)}
  action = {"joint_names": [...], "q": [[...], ...]}   absolute joint targets (rad) of the arm joints, one row per step
           optional "gripper": rows of [left, right] closure 0 (open, 0.044 m) .. 1 (closed, squeezing), or a dict
           {"left": rows, "right": rows}; optional "done": true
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
ap.add_argument("--scene", required=True, help="task USD (bmk-robot-arx-x5 x5_task.py)")
ap.add_argument("--policy", default="none", help="host:port of the policy websocket server, or none (hold pose)")
ap.add_argument("--max-s", type=float, default=60.0)
ap.add_argument("--physics-hz", type=float, default=120.0)
ap.add_argument("--control-hz", type=float, default=30.0)
ap.add_argument("--settle-s", type=float, default=0.5)
ap.add_argument("--finger-v", type=float, default=0.08, help="finger target speed limit m/s (0 = none)")
ap.add_argument("--grip-cfg", default=str(ROOT / "configs/arx_x5_gripper.json"))
ap.add_argument("--truth", action="store_true")
ap.add_argument("--cams", default="")
ap.add_argument("--video", default="")
ap.add_argument("--video-fps", type=float, default=10.0)
ap.add_argument("--physics-settings", default="canonical", choices=["canonical", "scene"])
args = ap.parse_args()

os.environ.setdefault("BMK_OUT", str(ROOT / "out/runs_arx_x5"))
os.environ.setdefault("BMK_SNAPSHOT", "0")
os.environ.setdefault("BMK_REACH", "0")
os.environ.setdefault("BMK_CONTROL_HZ", str(args.control_hz))
GRIP_CFG = json.loads(Path(args.grip_cfg).read_text()) if Path(args.grip_cfg).exists() else {}
os.environ.setdefault("BMK_GRIP_OPEN", GRIP_CFG.get("grip_open", "upper"))
os.environ.setdefault("BMK_GRIP_DELTA", str(GRIP_CFG.get("grip_delta", 0.006)))
from bmk.adapters.isaac_arx_x5 import (ARM_JOINTS, EE_LINKS, FINGER_JOINTS, OBJECTS_ROOT, ROBOT_ROOT, SIDES,  # noqa: E402
                                       ArxApi, ArxEnv, finger_q)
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
    print(f"[arx_x5] {msg}", flush=True)


usd = Path(args.scene)
if not usd.exists():
    sys.exit(f"no task scene {usd}")
omni.usd.get_context().open_stage(str(usd))
for _ in range(10):
    app.update()
stage = omni.usd.get_context().get_stage()
layer_data = stage.GetRootLayer().customLayerData
init_deg = dict(layer_data.get("init_joint_positions_deg", {}))
task_info = dict(stage.GetPrimAtPath("/World/Task").GetCustomDataByKey("task") or {}) \
    if stage.GetPrimAtPath("/World/Task").IsValid() else {}
instr = task_info.get("instruction_en") or args.task

_m = UsdGeom.Xformable(stage.GetPrimAtPath(ROBOT_ROOT)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
_t = _m.ExtractTranslation()
MOUNT = (float(_t[0]), float(_t[1]), float(_t[2]), math.degrees(math.atan2(_m[0][1], _m[0][0])))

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
    sys.exit("no articulation root under /World/Robot (is arx_x5_dual.usd referenced?)")
log(f"scene {usd}, mount {np.round(MOUNT, 3).tolist()}, articulation {art_root}, contact reports on {n_contact} bodies")

dt = 1.0 / args.physics_hz
per_ctrl = max(1, int(round(args.physics_hz / args.control_hz)))
sim = SimulationContext(physics_dt=dt, rendering_dt=dt * per_ctrl, stage_units_in_meters=1.0)
if SIM_SETTINGS is not None:
    log(f"physics settings canonical: {sim_settings.apply_physics_settings(stage, SIM_SETTINGS)}")
sim.initialize_physics()
sim.play()
# the articulation root may sit on the fixed joint: SingleArticulation wants the prim of the first link it holds
robot = SingleArticulation(art_root)
try:
    robot.initialize()
except Exception:  # noqa: BLE001
    robot = SingleArticulation(f"{ROBOT_ROOT}")
    robot.initialize()
names = list(robot.dof_names)
idx = {n: i for i, n in enumerate(names)}
missing = [j for s in SIDES for j in ARM_JOINTS[s] + FINGER_JOINTS[s] if j not in idx]
if missing:
    sys.exit(f"ARX X5 joints missing from the articulation: {missing} (dofs {names})")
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
        if other.startswith(OBJECTS_ROOT):
            continue
        rec = ENV_CONTACTS.setdefault("/".join(other.split("/")[:5]), {"n": 0, "first_t": round(sim_time, 2), "links": []})
        rec["n"] += 1
        ln = link.split("/")[-1]
        if ln not in rec["links"] and len(rec["links"]) < 6:
            rec["links"].append(ln)


_SUB = _gpsi().subscribe_contact_report_events(_on_contacts)

sim_time = 0.0
q0 = robot.get_joint_positions().copy()
for jn, v in init_deg.items():
    if jn in idx:
        q0[idx[jn]] = float(v) if jn.endswith(("joint7", "joint8")) else math.radians(float(v))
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

api = ArxApi(stage, robot)
env = ArxEnv(api, args.task)
from bmk.adapters.geniesim_hook import BmkJudgeHook  # noqa: E402

hook = BmkJudgeHook()
hook.start_callback(env, None)


def mount_pose():
    from isaacsim.core.utils.xforms import get_world_pose
    p, q = get_world_pose(api.link_path("base_link"))
    return [*map(float, p), *map(float, q)]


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
    tcam = UsdGeom.Camera.Define(stage, "/World/EvalCams/top")
    tcam.CreateFocalLengthAttr(12.0)
    tcam.CreateHorizontalApertureAttr(20.955)
    tcam.CreateClippingRangeAttr(Gf.Vec2f(0.02, 50))
    top_op = UsdGeom.Xformable(tcam.GetPrim()).AddTransformOp()

    def place_cams():
        x, y, z, yw = MOUNT
        f = np.array([math.cos(math.radians(yw)), math.sin(math.radians(yw)), 0.0])
        l_ = np.array([-f[1], f[0], 0.0])
        # over the table from the robot's left front (behind the robot there is often a shelf / wall)
        eye = np.array([x, y, z]) + 0.55 * f + 0.85 * l_ + np.array([0, 0, 0.55])
        tgt = np.array([x, y, z]) + 0.30 * f + np.array([0, 0, 0.08])
        third_op.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*tgt), Gf.Vec3d(0, 0, 1)).GetInverse())
        teye = np.array([x, y, z]) + 0.42 * f + np.array([0, 0, 1.0])
        ttgt = np.array([x, y, z]) + 0.45 * f
        top_op.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*teye), Gf.Vec3d(*ttgt), Gf.Vec3d(*f)).GetInverse())

    place_cams()
    cams["third"] = "/World/EvalCams/third"
    cams["top"] = "/World/EvalCams/top"
    for name, path in cams.items():
        rp_ = rep.create.render_product(path, (640, 480))
        annots[name] = rep.AnnotatorRegistry.get_annotator("rgb")
        annots[name].attach([rp_])


def render_frames():
    import carb
    import omni.replicator.core as rep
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
    return t


def observe(step, frames):
    from isaacsim.core.utils.xforms import get_world_pose
    q = robot.get_joint_positions()
    dq = robot.get_joint_velocities()
    obs = {"interface": "arx-x5-bmk/0.1", "t": round(hook._t_now or 0.0, 4), "step": step, "task": args.task,
           "instruction": instr, "instruction_en": instr, "joint_names": names,
           "q": [float(v) for v in q], "dq": [float(v) for v in dq], "mount": [round(v, 5) for v in MOUNT],
           "base_link_pose": mount_pose(), "ee_pose": {},
           "gripper": {s: float(q[idx[FINGER_JOINTS[s][0]]]) for s in SIDES}}
    for side, link in EE_LINKS.items():
        p, qq = get_world_pose(api.link_path(link))
        obs["ee_pose"][side] = [*map(float, p), *map(float, qq)]
    if frames and args.cams:
        obs["images"] = {c: {"shape": list(frames[c].shape), "encoding": "raw_rgb8", "data": frames[c].tobytes()}
                         for c in args.cams.split(",") if c in frames}
    if args.truth:
        obs["truth"] = truth()
    return obs


def grip_rows(g, n):
    """action gripper field -> n rows of {side: closure}"""
    if isinstance(g, dict):
        out = []
        for r in range(n):
            row = {}
            for s in SIDES:
                v = g.get(s)
                if v is not None and len(v):
                    x = v[min(r, len(v) - 1)]
                    row[s] = float(x if np.isscalar(x) else x[-1])
            out.append(row)
        return out
    out = []
    for r in range(n):
        x = g[min(r, len(g) - 1)]
        out.append({"left": float(x[0]), "right": float(x[1])} if not np.isscalar(x) else {"left": float(x), "right": float(x)})
    return out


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


FINGER_IDX = {s: [idx[j] for j in FINGER_JOINTS[s]] for s in SIDES}
FINGER_CMD = {s: float(target[FINGER_IDX[s][0]]) for s in SIDES}   # commanded (ramped) finger target per side
FINGER_GOAL = dict(FINGER_CMD)
step, done, end_reason, t_wall = 0, False, "max_s", time.time()
TRACE = [j for s in SIDES for j in ARM_JOINTS[s] + FINGER_JOINTS[s][:1]]
STATES = open(hook.out_dir / "arx_states.jsonl", "w") if os.environ.get("ARX_STATES", "1") == "1" else None
n_ctrl_max = int(args.max_s * args.control_hz)
dt_c = 1.0 / args.control_hz
PREV_TGT = [None]
try:
    while step < n_ctrl_max and not done:
        frames = render_frames() if (args.cams or (video_dir and step % vid_every == 0)) else {}
        if video_dir and frames and step % vid_every == 0:
            save_video(frames)
        rows, grows = [target.copy()], [{}]
        if client is not None:
            client.send(msgpack.packb(observe(step, frames), use_bin_type=True))
            act = msgpack.unpackb(client.recv(), raw=False)
            if act.get("done"):
                done, end_reason = True, "policy_done"
            jn = act.get("joint_names") or names
            qs = act.get("q") or []
            g = act.get("gripper")
            n_g = (max((len(v) for v in g.values() if v), default=0) if isinstance(g, dict) else len(g)) if g else 0
            n_rows = max(len(qs), n_g)
            if n_rows:
                rows, row = [], target.copy()
                for r in range(n_rows):
                    row = row.copy()
                    if qs:
                        for n, v in zip(jn, qs[min(r, len(qs) - 1)]):
                            if n in idx and not n.endswith(("joint7", "joint8")):
                                row[idx[n]] = float(v)
                    rows.append(row)
                grows = grip_rows(g, n_rows) if n_g else [{}] * n_rows
        for row, grow in zip(rows, grows):
            for s, c in grow.items():
                FINGER_GOAL[s] = finger_q(c)
            target = np.asarray(row, float)
            t0_ = PREV_TGT[0] if PREV_TGT[0] is not None else target
            for k_ in range(per_ctrl):
                cur = t0_ + (target - t0_) * ((k_ + 1) / per_ctrl)
                for s in SIDES:                         # fingers: rate-limited toward the goal (both joints)
                    v = FINGER_CMD[s]
                    if args.finger_v > 0:
                        st_ = args.finger_v * dt
                        v = float(np.clip(FINGER_GOAL[s], v - st_, v + st_))
                    else:
                        v = FINGER_GOAL[s]
                    FINGER_CMD[s] = v
                    cur[FINGER_IDX[s]] = v
                robot.apply_action(ArticulationAction(joint_positions=cur))
                physics_step(api)
            for s in SIDES:
                target[FINGER_IDX[s]] = FINGER_CMD[s]
            PREV_TGT[0] = target.copy()
            hook.step_callback(env, None)
            env.current_step += 1
            step += 1
            if STATES is not None and step % max(1, int(args.control_hz / 10)) == 0:
                qa = robot.get_joint_positions()
                STATES.write(json.dumps({"t": round(sim_time, 2), "q": {n: round(float(qa[idx[n]]), 4) for n in TRACE},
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
    res["runner"] = {"robot": "arx_x5", "task": args.task, "scene": str(usd), "policy": args.policy, "end": end_reason,
                     "control_steps": step, "sim_s": round(sim_time, 3), "wall_s": round(time.time() - t_wall, 1),
                     "physics_hz": args.physics_hz, "control_hz": args.control_hz, "mount": MOUNT,
                     "video": str(video_dir) if video_dir else None,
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
