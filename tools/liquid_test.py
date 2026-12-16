"""Look test of bmk/adapters/liquid_visual.py without a robot: the cup of a task scene is carried, stopped, turned, put on
a table and knocked over; close-up frames + the share of the liquid left in the cup over time."""
import argparse, json, math, os, sys, time
from pathlib import Path
R = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(R))
ap = argparse.ArgumentParser()
ap.add_argument("--scene", required=True); ap.add_argument("--out", required=True); ap.add_argument("--table", default="", help="x,y,z of the cup standing on the table to spill on (default: where it starts)")
ap.add_argument("--noliq", action="store_true"); ap.add_argument("--end", type=float, default=12); ap.add_argument("--hz", type=float, default=120); ap.add_argument("--statics", default="/World/Aligned/Collision")
a = ap.parse_args(); out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
from isaacsim import SimulationApp
g = int(os.environ.get("BMK_GPU", "0"))
app = SimulationApp({"headless": True, "renderer": "RayTracedLighting", "width": 640, "height": 480, "active_gpu": g, "physics_gpu": g, "multi_gpu": False})
import numpy as np, omni.usd, carb
from pxr import Gf, Usd, UsdGeom, UsdPhysics
from isaacsim.core.api import SimulationContext
from bmk import sim_settings
from bmk.adapters import liquid_visual as lv
S = dict(sim_settings.canonical("fixed"), physics_dt=1 / a.hz, rendering_dt=1 / 30); sim_settings.apply_carb_settings(S)
omni.usd.get_context().open_stage(a.scene)
for _ in range(10): app.update()
stage = omni.usd.get_context().get_stage()
with Usd.EditContext(stage, stage.GetSessionLayer()):
    stage.GetPrimAtPath("/World/Robot").SetActive(False)
found = lv.find(stage, "/World/Objects"); print("[liq] found", [(str(x.GetPath()), str(y.GetPath())) for x, y, _ in found], flush=True)
surf, body, cfg = found[0]
W = UsdGeom.Xformable(body).ComputeLocalToWorldTransform(0); p0 = np.array(W.ExtractTranslation())
T = np.array([float(v) for v in a.table.split(",")]) if a.table else p0
with Usd.EditContext(stage, stage.GetSessionLayer()):
    UsdPhysics.RigidBodyAPI(body).CreateKinematicEnabledAttr(True)
    xf = UsdGeom.Xformable(body); par = xf.ComputeParentToWorldTransform(0)
    xf.ClearXformOpOrder(); op = xf.AddTransformOp(UsdGeom.XformOp.PrecisionDouble, "liqtest")
Z = np.array([0, 0, 0.25])
ease = lambda s: s * s * (3 - 2 * s)
def pose(t):
    """lift 0-1 s, walk 1.2 m at 0.6 m/s with 0.6 m/s2 (1-4), stop, quarter turn about an axis 0.6 m away (5-6.5), down (7-8), knocked over 9-9.35, lies"""
    s = min(max(t - 1, 0), 3); v, acc = 0.6, 0.6
    ta = v / acc; d = 0.5 * acc * s * s if s < ta else (0.6 - 0.3 + v * (s - ta) if s < 2 else 0.9 + v * (s - 2) - 0.5 * acc * (s - 2) ** 2)
    start = T + Z + np.array([-1.2, 0, 0]); p = start + np.array([d, 0, 0]); yaw = 0.0
    if 5 < t: yaw = math.sin(math.pi * min((t - 5) / 1.5, 1)) ** 2 * 25 ; c = T + Z + np.array([0, -0.6, 0]); r = math.radians(yaw); p = c + 0.6 * np.array([-math.sin(r), math.cos(r), 0])
    if t > 7: p = p - Z * ease(min(t - 7, 1.0)); 
    tilt = 90 * min(max(t - 9, 0) / 0.35, 1) ** 2
    th = math.radians(tilt); rb = 0.0247
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw) ; m = Gf.Matrix4d(1.0)
    if tilt: m = Gf.Matrix4d().SetTranslate(Gf.Vec3d(-rb, 0, 0)) * Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 1, 0), tilt)) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(rb, 0, 0.006 * min(1, tilt / 90)))
    m = m * Gf.Matrix4d().SetRotate(q) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(*p))
    return m
def pq(m):
    q = m.ExtractRotationQuat(); return list(m.ExtractTranslation()), [q.GetReal(), *q.GetImaginary()]
sim = SimulationContext(physics_dt=1 / a.hz, rendering_dt=1 / 30, stage_units_in_meters=1.0)
sim_settings.apply_physics_settings(stage, S)
op.Set(pose(0) * par.GetInverse())
t0 = time.time(); liq = None if a.noliq else lv.CupLiquid(stage, surf, body, cfg, pq(pose(0)), path=[T]); print("[liq] particles", liq and liq.count, "boxes", liq and liq.boxes, "build s", round(time.time() - t0, 2), flush=True)
sim.initialize_physics(); sim.play(); print("[liq] scenes", [str(p.GetPath()) for p in stage.Traverse() if p.GetTypeName() == "PhysicsScene"], flush=True)
import omni.replicator.core as rep
cams = {}
for n, f in (("close", 22), ("top", 18)):
    c = UsdGeom.Camera.Define(stage, f"/World/EvalCams/{n}"); c.CreateFocalLengthAttr(f); c.CreateHorizontalApertureAttr(20.955); c.CreateClippingRangeAttr(Gf.Vec2f(0.02, 200))
    an = rep.AnnotatorRegistry.get_annotator("rgb"); an.attach([rep.create.render_product(str(c.GetPath()), (640, 480))]); cams[n] = (UsdGeom.Xformable(c).AddTransformOp(), an)
from PIL import Image
st = carb.settings.get_settings(); n = int(a.end * a.hz); log = []; tp = 0; PR = {}
for i in range(n + 1):
    t = i / a.hz
    if i % int(a.hz / 30) == 0:
        c = np.array(pose(t).ExtractTranslation()) + [0, 0, 0.04]
        if t > 9: c = np.array(pose(9).ExtractTranslation()) + [0.04, 0, 0.01]
        k = 0.30 if t < 9 else 0.42
        for name, off in (("close", [-0.25 * k / .3, -0.6 * k, 0.75 * k]), ("top", [0.15 * k, -0.35 * k, 1.1 * k])):
            cams[name][0].Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*(c + off)), Gf.Vec3d(*c), Gf.Vec3d(0, 0, 1)).GetInverse())
        st.set_bool("/app/player/playSimulations", False); rep.orchestrator.step(rt_subframes=1, delta_time=0.0, pause_timeline=False); st.set_bool("/app/player/playSimulations", True)
        for name, (_, an) in cams.items():
            im = an.get_data()
            if im is not None and im.size: (out / name).mkdir(exist_ok=True); Image.fromarray(im[..., :3]).save(out / name / f"{i // int(a.hz / 30):05d}.png")
        if i % int(a.hz / 2) == 0: log.append([round(t, 2), liq.level() if liq else None]); P = liq.points() if liq else np.zeros((0, 3)); print("[liq]", log[-1], len(P), "z", (P[:, 2].min().round(3), np.median(P[:, 2]).round(3), P[:, 2].max().round(3)) if len(P) else None, "xy", P[:, :2].min(0).round(2).tolist() + P[:, :2].max(0).round(2).tolist() if len(P) else None, flush=True)
    m = pose(t + 1 / a.hz); ts = time.time()
    op.Set(m * par.GetInverse()); sim.step(render=False); t1 = time.time()
    if liq: liq.step(*pq(m), t + 1 / a.hz, draw=(i + 1) % int(a.hz / 30) == 0)
    t2 = time.time(); tp += t2 - ts
    for k, v in (("main", t1 - ts), ("liq", t2 - t1)): PR.setdefault(k, []).append(v)
liq and print("[liq] liquid steps", liq.steps, "ms each", round(1000 * liq.spent / max(liq.steps, 1), 1)); print("[liq] physics ms/step", round(1000 * tp / n, 2), {k: [len(v), round(1000 * float(np.mean(v)), 2)] for k, v in PR.items()}, flush=True)
json.dump({"inside": log, "ms_per_step": 1000 * tp / n, "n": liq.count}, open(out / "log.json", "w")); app.close()
