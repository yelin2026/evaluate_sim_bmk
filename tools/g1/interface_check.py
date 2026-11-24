"""Check the G1 policy interface (configs/g1_interface.yaml, docs/g1_interface.md) on one kosmo task scene.

Loads <kosmo>/tasks/<task>/<level>.usda, swaps the robot to the Dex1 base-fix G1 (as tools/g1/run_episode.py does),
sets the cameras up as the spec says, builds ONE observation packet, saves the camera images as stills,
applies ONE action chunk (right arm + right gripper) and checks that the robot followed it.
No policy server, no judge, no video. Exit code 0 = all checks passed.

Inside the geniesim4 container (system python has isaacsim + msgpack + yaml):
  python3 $MSS_CTR/tools/g1/interface_check.py --task open_microwave --level L0 --out $MSS_CTR/out/g1_interface
From the host (one Isaac process at a time):
  . tools/_env.sh && mss_sync && GPU_SLOTS=1 tools/gpu_slot.sh docker exec -u isaac-sim geniesim4 bash -lc \
      "python3 $MSS_CTR/tools/g1/interface_check.py --task open_microwave"
Outputs in --out: obs_meta.json (packet without image bytes), obs.msgpack (the exact packet), action.json,
<cam>_rgb.png / <cam>_depth.png before the action, after_<cam>_rgb.png after it, report.json.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

ap = argparse.ArgumentParser()
ap.add_argument("--task", default="open_microwave")
ap.add_argument("--level", default="L0")
ap.add_argument("--kosmo", default="/geniesim_assets/background/kosmo_appliances")
ap.add_argument("--config", default=str(ROOT / "configs/g1_interface.yaml"))
ap.add_argument("--out", default=str(ROOT / "out/g1_interface"))
ap.add_argument("--render-mode", default="settings", choices=["settings", "sim"],
                help="settings: playSimulations off around orchestrator.step; sim: SimulationContext.render() (runner wip/g1-fix-2)")
ap.add_argument("--debug-hand", action="store_true", help="also save a close-up still of the right hand")
ap.add_argument("--no-wrist", action="store_true", help="skip the wrist cameras")
args = ap.parse_args()

import yaml  # noqa: E402

CFG = yaml.safe_load(Path(args.config).read_text(encoding="utf-8"))
OUT = Path(args.out) / f"{args.task}_{args.level}"
OUT.mkdir(parents=True, exist_ok=True)
RATES = CFG["rates"]["base_fix"]
PHYS_HZ, CTRL_HZ = float(RATES["physics_hz"]), float(RATES["control_hz"])
ROBOT_ROOT = CFG["robot"]["root"]
J = CFG["joints"]

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "renderer": "RayTracedLighting", "width": 640, "height": 480})

import msgpack  # noqa: E402
import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom  # noqa: E402

from isaacsim.core.api import SimulationContext  # noqa: E402
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402


def log(msg):
    print(f"[g1if] {msg}", flush=True)


checks = []


def check(name, ok, detail=""):
    checks.append({"check": name, "ok": bool(ok), "detail": detail})
    log(f"{'PASS' if ok else 'FAIL'} {name} {detail}")


# ------------------------------------------------------------------ scene (same as run_episode.py)
usd = Path(args.kosmo) / "tasks" / args.task / f"{args.level}.usda"
omni.usd.get_context().open_stage(str(usd))
for _ in range(10):
    app.update()
stage = omni.usd.get_context().get_stage()
layer_data = stage.GetRootLayer().customLayerData
init_deg = dict(layer_data.get("init_joint_positions_deg", {}))
tp = stage.GetPrimAtPath("/World/Task")
task_info = dict(tp.GetCustomDataByKey("task") or {}) if tp.IsValid() else {}
check("instruction in /World/Task customData", task_info.get("instruction_zh") and task_info.get("instruction_en"),
      repr(task_info.get("instruction_en", ""))[:90])

with Usd.EditContext(stage, stage.GetSessionLayer()):
    stage.GetPrimAtPath(ROBOT_ROOT).GetReferences().SetReferences([Sdf.Reference(CFG["robot"]["usd_base_fix"])])
for _ in range(5):
    app.update()


def world_mat(path):
    return UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())


# ------------------------------------------------------------------ cameras per spec (session layer only)
cam_specs = {k: dict(v) for k, v in CFG["cameras"].items()}
for k, v in cam_specs.items():
    if "same_as" in v:
        base = dict(cam_specs[v["same_as"]])
        base.update({kk: vv for kk, vv in v.items() if kk != "same_as"})
        cam_specs[k] = base
if args.no_wrist:
    cam_specs = {k: v for k, v in cam_specs.items() if "wrist" not in k}

cam_paths = {}
from isaacsim.core.utils.bounds import compute_aabb, create_bbox_cache  # noqa: E402
bbox_cache = create_bbox_cache()
with Usd.EditContext(stage, stage.GetSessionLayer()):
    for name, cs in cam_specs.items():
        if name == "head":
            path = cs["prim"]
            cam = UsdGeom.Camera(stage.GetPrimAtPath(path))
            if not cam:
                check("head camera prim exists", False, path)
                continue
        else:
            side = name.split("_")[0]
            link = f"{ROBOT_ROOT}/{cs['parent_link']}"
            path = f"{link}/{name}_cam"
            # mount given in the hand-base frame (config: mount_pos_hand / look_at_hand / up_hand)
            pos, tgt_, upv = (Gf.Vec3d(*map(float, cs[k])) for k in ("mount_pos_hand", "look_at_hand", "up_hand"))
            cam_local = Gf.Matrix4d().SetLookAt(pos, tgt_, upv).GetInverse()
            cam = UsdGeom.Camera.Define(stage, path)
            UsdGeom.Xformable(cam.GetPrim()).ClearXformOpOrder()
            UsdGeom.Xformable(cam.GetPrim()).AddTransformOp().Set(cam_local)
        ap_h = float(cs["horizontal_aperture_mm"])
        cam.GetFocalLengthAttr().Set(float(cs["focal_length_mm"]))
        cam.GetHorizontalApertureAttr().Set(ap_h)
        cam.GetVerticalApertureAttr().Set(ap_h * cs["height"] / cs["width"])
        cam.GetClippingRangeAttr().Set(Gf.Vec2f(*map(float, cs["clipping_m"])))
        cam_paths[name] = path
        fx_usd = cam.GetFocalLengthAttr().Get() * cs["width"] / cam.GetHorizontalApertureAttr().Get()
        check(f"{name} intrinsics match spec", abs(fx_usd - cs["K"][0][0]) < 1.0, f"fx usd {fx_usd:.1f} spec {cs['K'][0][0]}")
for _ in range(3):
    app.update()

# ------------------------------------------------------------------ physics, initial pose
dt = 1.0 / PHYS_HZ
per_ctrl = int(round(PHYS_HZ / CTRL_HZ))
sim = SimulationContext(physics_dt=dt, rendering_dt=dt * per_ctrl, stage_units_in_meters=1.0)
sim.initialize_physics()
sim.play()
robot = SingleArticulation(ROBOT_ROOT)
robot.initialize()
pelvis = SingleRigidPrim(f"{ROBOT_ROOT}/{CFG['robot']['pelvis_link']}")
pelvis.initialize()
names = list(robot.dof_names)
idx = {n: i for i, n in enumerate(names)}
lim = robot._articulation_view.get_dof_limits()
lim = lim.cpu().numpy() if hasattr(lim, "cpu") else lim
lim = np.asarray(lim[0] if getattr(lim, "ndim", 2) == 3 else lim, dtype=float)
all_spec_joints = J["legs"] + J["waist"] + J["left_arm"] + J["right_arm"] + J["fingers"]["left"] + J["fingers"]["right"]
missing = [n for n in all_spec_joints if n not in idx]
check("spec joint names exist in the articulation", not missing, f"{len(names)} dofs, missing {missing}")

OPEN = {n: lim[idx[n]][0] for side in ("left", "right") for n in J["fingers"][side]}    # open = lower limit
SHUT = {n: lim[idx[n]][1] for side in ("left", "right") for n in J["fingers"][side]}

q0 = np.zeros(len(names))
for n, deg in init_deg.items():
    if n in idx:
        q0[idx[n]] = math.radians(float(deg))
for n, v in OPEN.items():
    q0[idx[n]] = v
robot.set_joint_positions(q0)
robot.apply_action(ArticulationAction(joint_positions=q0))
sim_time = 0.0
for _ in range(int(0.5 / dt)):
    sim.step(render=False)

import omni.replicator.core as rep  # noqa: E402

if args.debug_hand:
    from isaacsim.core.utils.xforms import get_world_pose as _gwp
    hp = Gf.Vec3d(*map(float, _gwp(f"{ROBOT_ROOT}/right_hand_base_link")[0]))
    pp, pq = _gwp(f"{ROBOT_ROOT}/pelvis")
    yaw = 2 * math.atan2(float(pq[3]), float(pq[0]))
    fwd, left = Gf.Vec3d(math.cos(yaw), math.sin(yaw), 0), Gf.Vec3d(-math.sin(yaw), math.cos(yaw), 0)
    eye = hp + fwd * 0.35 - left * 0.25 + Gf.Vec3d(0, 0, 0.15)
    dc = UsdGeom.Camera.Define(stage, "/World/EvalCams/hand_debug")
    dc.CreateFocalLengthAttr(18.0)
    dc.CreateHorizontalApertureAttr(20.955)
    dc.CreateClippingRangeAttr(Gf.Vec2f(0.01, 20))
    UsdGeom.Xformable(dc.GetPrim()).AddTransformOp().Set(Gf.Matrix4d().SetLookAt(eye, hp, Gf.Vec3d(0, 0, 1)).GetInverse())
    cam_specs["hand_debug"] = {"width": 640, "height": 480, "K": [[550, 0, 320], [0, 550, 240], [0, 0, 1]]}
    cam_paths["hand_debug"] = "/World/EvalCams/hand_debug"

annots = {}
for name, path in cam_paths.items():
    cs = cam_specs[name]
    rp = rep.create.render_product(path, (cs["width"], cs["height"]))
    a = {"rgb": rep.AnnotatorRegistry.get_annotator("rgb")}
    if cs.get("depth"):
        a["depth"] = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
    for an in a.values():
        an.attach([rp])
    annots[name] = a


def render():
    """Render every camera without stepping physics: with /app/player/playSimulations off, an app update
    (the orchestrator step) renders but does not run PhysX (same trick as SimulationContext.render())."""
    import carb
    st = carb.settings.get_settings()
    t0 = sim.current_time
    if args.render_mode == "sim":
        sim.render()
    else:
        st.set_bool("/app/player/playSimulations", False)
        try:
            rep.orchestrator.step(rt_subframes=1, delta_time=0.0, pause_timeline=False)
        finally:
            st.set_bool("/app/player/playSimulations", True)
    t1 = sim.current_time
    out = {}
    for name, a in annots.items():
        out[name] = {k: an.get_data() for k, an in a.items()}
    return out, (t0, t1)


def debug_wrist():
    from isaacsim.core.utils.xforms import get_world_pose
    for name, path in cam_paths.items():
        if "wrist" not in name:
            continue
        side = name.split("_")[0]
        cp, _ = get_world_pose(path)
        hp, _ = get_world_pose(f"{ROBOT_ROOT}/{side}_hand_base_link")
        fp, _ = get_world_pose(f"{ROBOT_ROOT}/{side}_hand_Link1_1")
        log(f"{name}: cam {np.round(np.asarray(cp, float), 3).tolist()} hand {np.round(np.asarray(hp, float), 3).tolist()} "
            f"finger1 {np.round(np.asarray(fp, float), 3).tolist()} usd cam {[round(v, 3) for v in world_mat(path).ExtractTranslation()]}")


# ------------------------------------------------------------------ observation packet
def pose7(m):
    t = m.ExtractTranslation()
    q = m.ExtractRotationQuat()
    return [float(t[0]), float(t[1]), float(t[2]), float(q.GetReal()), *map(float, q.GetImaginary())]


CV_FROM_USD = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), 180))   # usd cam (-z fwd, +y up) -> opencv


def grip_norm(side):
    vals = [(robot.get_joint_positions()[idx[n]] - OPEN[n]) / (SHUT[n] - OPEN[n]) for n in J["fingers"][side]]
    return float(np.clip(np.mean(vals), 0, 1))


def observe(frames, step):
    p, q = pelvis.get_world_pose()
    p, q = np.asarray(p, float), np.asarray(q, float)
    w, x, y, z = q
    Rwb = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    v_b = Rwb.T @ np.asarray(pelvis.get_linear_velocity(), float)
    w_b = Rwb.T @ np.asarray(pelvis.get_angular_velocity(), float)
    obs = {"interface": CFG["interface"], "t": 0.0, "step": step, "task": args.task, "level": args.level,
           "instruction": task_info.get("instruction_zh", ""), "instruction_en": task_info.get("instruction_en", ""),
           "joint_names": names, "q": [float(v) for v in robot.get_joint_positions()],
           "dq": [float(v) for v in robot.get_joint_velocities()],
           "base_pose": [*map(float, p), *map(float, q)],
           "base_vel": [float(v_b[0]), float(v_b[1]), float(w_b[2])],
           "imu": {"quat": [*map(float, q)], "gyro": [*map(float, w_b)]},
           "gripper": {s: grip_norm(s) for s in ("left", "right")},
           "images": {}, "depth": {}, "cameras": {}}
    pel = Gf.Matrix4d().SetRotate(Gf.Quatd(*map(float, q))) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(*map(float, p)))
    for name, fr in frames.items():
        cs = cam_specs[name]
        rgb = np.asarray(fr["rgb"])[..., :3].astype(np.uint8)
        obs["images"][name] = {"shape": list(rgb.shape), "encoding": "raw_rgb8", "data": rgb.tobytes()}
        if rgb.ndim != 3 or rgb.size == 0:
            continue
        if "depth" in fr:
            d = np.asarray(fr["depth"], dtype=np.float32)
            dm = np.where(np.isfinite(d) & (d > 0), np.clip(d * 1000.0, 0, 65535), 0).astype(np.uint16)
            obs["depth"][name] = {"shape": list(dm.shape), "dtype": "uint16", "unit": "mm", "data": dm.tobytes()}
        cam_pel = CV_FROM_USD * world_mat(cam_paths[name]) * pel.GetInverse()
        obs["cameras"][name] = {"K": cs["K"], "width": cs["width"], "height": cs["height"], "pose_pelvis": pose7(cam_pel)}
    return obs


def save_stills(frames, prefix=""):
    for name, fr in frames.items():
        if np.asarray(fr["rgb"]).ndim != 3:
            continue
        Image.fromarray(np.asarray(fr["rgb"])[..., :3].astype(np.uint8)).save(OUT / f"{prefix}{name}_rgb.png")
        if "depth" in fr:
            d = np.asarray(fr["depth"], dtype=np.float32)
            ok = np.isfinite(d) & (d > 0)
            vis = np.zeros(d.shape, np.uint8)
            if ok.any():
                vis[ok] = (255 * (1 - np.clip(d[ok] / 5.0, 0, 1))).astype(np.uint8)   # near = bright, 0..5 m
            Image.fromarray(vis).save(OUT / f"{prefix}{name}_depth.png")


debug_wrist()
t0 = time.time()
render()                                   # warm-up (first frames can be black)
q_before = robot.get_joint_positions().copy()
frames, (ta, tb) = render()
render_s = time.time() - t0
check("rendering does not advance physics", abs(tb - ta) < 1e-9,
      f"sim.current_time {ta:.4f} -> {tb:.4f}, max |dq| over render {np.abs(robot.get_joint_positions() - q_before).max():.2e}")
for name, fr in frames.items():
    if name == "hand_debug":
        continue
    rgb = np.asarray(fr["rgb"])
    if rgb.ndim != 3 or rgb.size == 0:
        check(f"{name} rgb shape/content", False, f"no image from the annotator (shape {list(rgb.shape)})")
        continue
    check(f"{name} rgb shape/content", rgb.shape[:2] == (cam_specs[name]["height"], cam_specs[name]["width"])
          and rgb[..., :3].std() > 5 and (rgb[..., :3].max(-1) < 10).mean() < 0.5,
          f"shape {list(rgb.shape)}, std {rgb[..., :3].std():.1f}, black {(rgb[..., :3].max(-1) < 10).mean():.2f}")
    if "depth" in fr:
        d = np.asarray(fr["depth"], dtype=np.float32)
        ok = np.isfinite(d) & (d > 0)
        # the scanned store is a NuRec Gaussian splat and gets no depth; only meshes (objects, robot) do
        check(f"{name} depth present on mesh objects", ok.mean() > 0.02 and np.isfinite(np.median(d[ok])) if ok.any() else False,
              f"valid {ok.mean():.2f}, median {np.median(d[ok]) if ok.any() else -1:.2f} m")
save_stills(frames)
obs = observe(frames, 0)
packet = msgpack.packb(obs, use_bin_type=True)
(OUT / "obs.msgpack").write_bytes(packet)
back = msgpack.unpackb(packet, raw=False)
check("packet msgpack round trip", back["joint_names"] == names and back["images"].keys() == obs["images"].keys(),
      f"{len(packet) / 1e6:.2f} MB")
meta = json.loads(json.dumps(obs, default=lambda b: f"<{len(b)} bytes>"))
(OUT / "obs_meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=1), encoding="utf-8")

# head mount vs the real G1 (follow demo calibration: 1.29 m above the floor, pitched down 34 deg)
if "head" in cam_paths:
    m = world_mat(cam_paths["head"])
    fwd = -Gf.Vec3d(m[2][0], m[2][1], m[2][2])          # usd camera looks along its -z
    pitch_down = math.degrees(math.asin(max(-1, min(1, -fwd[2]))))
    h = m.ExtractTranslation()[2]
    log(f"head cam: {h:.3f} m above z=0, pitched down {pitch_down:.1f} deg (real G1 standing: 1.29 m, 34 deg)")

# ------------------------------------------------------------------ one action chunk (spec semantics)
q_now = robot.get_joint_positions().copy()
n_rows = int(CTRL_HZ * 1.0)                                  # 1 s chunk
tgt = {"right_shoulder_pitch_joint": q_now[idx["right_shoulder_pitch_joint"]] - 0.3,
       "right_elbow_joint": q_now[idx["right_elbow_joint"]] + 0.3}
action = {"joint_names": list(tgt), "q": [[float(v) for v in tgt.values()]] * n_rows,
          "gripper": [[0.0, 1.0]] * n_rows, "base_vel": [[0.0, 0.0, 0.0]]}
(OUT / "action.json").write_text(json.dumps(action, indent=1), encoding="utf-8")


def apply_chunk(act, target):
    """Interpret an action message exactly as the spec says (base-fix mode: base_vel is ignored)."""
    jn = act.get("joint_names") or names
    fields = {k: act[k] for k in ("q", "gripper", "base_vel") if act.get(k) is not None}
    rows = max(len(v) for v in fields.values())
    for r in range(rows):
        row = target.copy()
        if "q" in fields:
            for n, v in zip(jn, fields["q"][min(r, len(fields["q"]) - 1)]):
                if n in idx:
                    row[idx[n]] = float(v)
        if "gripper" in fields:
            g = fields["gripper"][min(r, len(fields["gripper"]) - 1)]
            for side, gv in zip(("left", "right"), g):
                for n in J["fingers"][side]:
                    row[idx[n]] = OPEN[n] + float(np.clip(gv, 0, 1)) * (SHUT[n] - OPEN[n])
        target = row
        robot.apply_action(ArticulationAction(joint_positions=target))
        for _ in range(per_ctrl):
            sim.step(render=False)
    return target, rows


target, rows = apply_chunk(action, q_now)
q_after = robot.get_joint_positions()
for n, v in tgt.items():
    err = abs(q_after[idx[n]] - v)
    check(f"{n} reached target", err < 0.05, f"moved {q_after[idx[n]] - q_now[idx[n]]:+.3f} rad, err {err:.3f}")
g_after = grip_norm("right")
check("right gripper closed by command", g_after > 0.8, f"gripper obs {g_after:.2f} (left {grip_norm('left'):.2f})")
gap = np.linalg.norm(np.asarray(world_mat(f"{ROBOT_ROOT}/right_hand_Link1_1").ExtractTranslation())
                     - np.asarray(world_mat(f"{ROBOT_ROOT}/right_hand_Link2_1").ExtractTranslation()))
log(f"right finger link distance after close: {gap:.3f} m (usd xform, may lag physics)")
q_b2 = robot.get_joint_positions().copy()
frames2, (ta2, tb2) = render()
check("second render does not advance physics", abs(tb2 - ta2) < 1e-9,
      f"{ta2:.4f} -> {tb2:.4f}, max |dq| {np.abs(robot.get_joint_positions() - q_b2).max():.2e}")
save_stills(frames2, "after_")
if "right_wrist" in frames2 and np.asarray(frames2["right_wrist"]["rgb"]).ndim == 3 \
        and np.asarray(frames["right_wrist"]["rgb"]).ndim == 3:
    diff = np.abs(np.asarray(frames2["right_wrist"]["rgb"], float)[..., :3]
                  - np.asarray(frames["right_wrist"]["rgb"], float)[..., :3]).mean()
    check("frames are fresh (right wrist view changed after the arm moved)", diff > 2.0, f"mean |diff| {diff:.1f}")
obs2 = observe(frames2, rows)

report = {"task": args.task, "level": args.level, "render_mode": args.render_mode, "interface": CFG["interface"], "physics_hz": PHYS_HZ,
          "control_hz": CTRL_HZ, "rows_applied": rows, "render_s_two_frames": round(render_s, 2),
          "packet_bytes": len(packet), "gripper_after": obs2["gripper"], "cameras": obs["cameras"],
          "checks": checks, "ok": all(c["ok"] for c in checks)}
(OUT / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
log(f"{'ALL PASS' if report['ok'] else 'SOME CHECKS FAILED'} -> {OUT}")
app.close()
sys.exit(0 if report["ok"] else 1)
