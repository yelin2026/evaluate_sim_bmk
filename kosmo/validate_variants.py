"""Physics check of variant USDs (BMK 3): settle, then test that the objects stay put and nothing starts interpenetrating.

Run in geniesim4 with the system python3 (it has isaacsim), always inside the GPU slot lock:
    tools/gpu_slot.sh docker exec -u isaac-sim geniesim4 python3 <code>/kosmo/validate_variants.py \
        --manifest <variants manifest.json> --out <report.json> [--base]
    ... --usd <a.usda> <b.usda> ...            # explicit files instead of a manifest

Per scene (robot as in the runner: base fixed, joints set to init_joint_positions_deg at t=0):
  - interpenetration: PhysX contact reports during the first 0.1 s; a pair object<->anything (or robot<->scene)
    with separation < -pen_mm counts (objects resting on a surface report ~0)
  - stability over --settle-s after a --presettle-s (0.5 s, as the runner) per object (task objects, other kettles, cart, distractors): its root rigid body moved
    < drift_mm and rotated < tilt_deg, its tilt from vertical changed < upright_deg, and its child links (door, lid,
    turntable) moved < joint_deg relative to the root
A scene passes when there is no interpenetration and every object is stable and upright.
The unperturbed L*.usda of each layout is checked first; an object that already moves there (the cart settles 5-14 mm,
the L0 microwave 5 mm) gets the limit max(absolute, base + rel). Distractors have no base -> absolute limits.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--manifest", default="", help="JSON list from variants.py --manifest (entries with ok and usd)")
ap.add_argument("--usd", nargs="*", default=[])
ap.add_argument("--base", action="store_true", help="(always on with --manifest) also check the layouts' own L*.usda")
ap.add_argument("--rel-mm", type=float, default=3.0, help="an object the hand layout itself lets drift by d mm may drift "
                "max(drift_mm, d + rel_mm) in its variants (the cart settles 5-14 mm on its wheels in every layout)")
ap.add_argument("--rel-deg", type=float, default=2.0, help="same margin for tilt / joint motion")
ap.add_argument("--kosmo", default="/geniesim_assets/background/kosmo_appliances")
ap.add_argument("--out", required=True)
ap.add_argument("--settle-s", type=float, default=2.0)
ap.add_argument("--presettle-s", type=float, default=0.5, help="settling before the start poses are taken (the runner "
                "also settles 0.5 s before the episode clock starts); interpenetration is checked from t=0")
ap.add_argument("--hz", type=float, default=120.0)
ap.add_argument("--drift-mm", type=float, default=5.0)
ap.add_argument("--tilt-deg", type=float, default=3.0)
ap.add_argument("--upright-deg", type=float, default=5.0)
ap.add_argument("--joint-deg", type=float, default=5.0, help="max joint motion of child links (door, lid)")
ap.add_argument("--pen-mm", type=float, default=5.0)
ap.add_argument("--override", nargs="*", default=[], help="extra layers appended to the session layer, e.g. "
                "BMK1's kosmo/physics/physics_overrides.usda (same way the runner would apply them)")
ap.add_argument("--resume", action="store_true", help="keep the results already in --out and skip those scenes; a scene "
                "that was running when the process died stays recorded as a crash (= reject). Loop until done:\n"
                "  for i in 1 2 3 4 5; do python3 validate_variants.py ... --resume && break; done")
ap.add_argument("--limit", type=int, default=0, help="only the first N scenes (timing tests)")
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from omni.physx import get_physx_interface, get_physx_simulation_interface  # noqa: E402
from pxr import PhysicsSchemaTools, PhysxSchema, Sdf, Usd, UsdPhysics  # noqa: E402
from scipy.spatial.transform import Rotation as Rot  # noqa: E402

from isaacsim.core.api import SimulationContext  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402

TRACKED = ["Microwave", "Orange", "KettleFrontLeft", "KettleFrontRight", "KettleRearLeft", "KettleRearRight",
           "GrapeJuice", "OrangeJuice", "Cola", "ShoppingCart"]


def log(m):
    print(f"[validate] {m}", flush=True)


def scenes():
    """[(base layout usd, variant usd or None)], grouped by base so each layout is loaded once"""
    out = []
    for u in args.usd:
        u = Path(u)
        if u.parent.name == "variants":
            out.append((u.parent.parent / f"{u.name.split('_s')[0]}.usda", u))
        else:
            out.append((u, None))
    if args.manifest:
        man = json.load(open(args.manifest))
        for r in man:
            if not r.get("ok") or not r.get("usd"):
                continue
            base = Path(args.kosmo) / "tasks" / r["task"] / f"{r['layout']}.usda"
            if (base, None) not in out:
                out.append((base, None))
            out.append((base, Path(r["usd"])))
    out = out[:args.limit] if args.limit else out
    order = []
    for b_, _ in out:
        if b_ not in order:
            order.append(b_)
    return sorted(out, key=lambda x: (order.index(x[0]), x[1] is not None, str(x[1])))


def body_pose(path):
    t = get_physx_interface().get_rigidbody_transformation(path)
    if not t or not t.get("ret_val", False):
        return None
    p = np.array(t["position"], dtype=float)
    q = np.array(t["rotation"], dtype=float)  # x, y, z, w
    return p, Rot.from_quat(q)


def tilt_deg(R):
    z = R.apply([0, 0, 1.0])
    return math.degrees(math.acos(max(-1.0, min(1.0, z[2]))))


_loaded = {"base": None}
_base_obj = {}  # (layout usd, object) -> its result in the unperturbed layout


def check(base, variant):
    """base: layout usd (opened once per layout); variant: its variant layer, copied into an anonymous session
    sublayer so the composed stage is exactly what opening the variant file gives (variant opinions over the base)"""
    t0 = time.time()
    ctx = omni.usd.get_context()
    if _loaded["base"] != base:
        ctx.open_stage(str(base))
        for ov in args.override:
            ctx.get_stage().GetSessionLayer().subLayerPaths.append(str(Path(ov).resolve()))
        for _ in range(10):
            app.update()
        _loaded["base"] = base
    stage = ctx.get_stage()
    session = stage.GetSessionLayer()
    vl = None
    data = stage.GetRootLayer().customLayerData
    if variant is not None:
        src = Sdf.Layer.FindOrOpen(str(variant))
        src.Reload()
        vl = Sdf.Layer.CreateAnonymous("variant")
        Sdf.CopySpec(src, "/World", vl, "/World")

        def absolutize(spec):  # references are relative to the variant file; the anonymous layer has no directory
            refs = list(spec.referenceList.prependedItems)
            if refs:
                spec.referenceList.prependedItems = [Sdf.Reference(src.ComputeAbsolutePath(r.assetPath), r.primPath)
                                                     for r in refs]
            for c in spec.nameChildren:
                absolutize(c)
        absolutize(vl.GetPrimAtPath("/World"))
        session.subLayerPaths.insert(0, vl.identifier)
        data = src.customLayerData
        for _ in range(3):
            app.update()
    init_deg = dict(data.get("init_joint_positions_deg", {}))
    t_load = time.time() - t0
    # tracked objects: task objects present in this scene + distractors
    objs = {}
    root = stage.GetPrimAtPath("/World/Objects")
    for child in root.GetChildren():
        n = child.GetName()
        if n not in TRACKED and not n.startswith("Distractor"):
            continue
        bodies = [str(p.GetPath()) for p in Usd.PrimRange(child) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
        if bodies:
            objs[n] = bodies
    obj_of = {b: n for n, bs in objs.items() for b in bs}
    for rp in ("/World/Robot", "/World/Objects"):
        for prim in Usd.PrimRange(stage.GetPrimAtPath(rp)):
            if prim.HasAPI(UsdPhysics.RigidBodyAPI) and not prim.HasAPI(PhysxSchema.PhysxContactReportAPI):
                PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.0)

    sim = SimulationContext.instance() or SimulationContext(physics_dt=1.0 / args.hz, rendering_dt=1.0 / args.hz,
                                                            stage_units_in_meters=1.0)
    sim.initialize_physics()
    sim.play()
    robot = SingleArticulation("/World/Robot")
    robot.initialize()
    names = list(robot.dof_names)
    q0 = np.zeros(len(names))
    for jn, deg in init_deg.items():
        if jn in names:
            q0[names.index(jn)] = math.radians(float(deg))
    robot.set_joint_positions(q0)
    from isaacsim.core.utils.types import ArticulationAction
    robot.apply_action(ArticulationAction(joint_positions=q0))

    pen = {}  # (a, b) -> min separation (m)
    n_pre = int(round(args.presettle_s * args.hz))
    n_steps = int(round(args.settle_s * args.hz))
    n_contact = max(1, int(round(0.1 * args.hz)))
    start = None
    start0 = {b: body_pose(b) for bs in objs.values() for b in bs}  # as authored: door closed, lid on
    for i in range(n_pre + n_steps):
        if i == n_pre:
            start = {b: body_pose(b) for bs in objs.values() for b in bs}
        sim.step(render=False)
        if i < n_contact:
            headers, cdata = get_physx_simulation_interface().get_contact_report()
            for h in headers:
                a = str(PhysicsSchemaTools.intToSdfPath(h.actor0))
                b = str(PhysicsSchemaTools.intToSdfPath(h.actor1))
                ra, rb_ = a.startswith("/World/Robot"), b.startswith("/World/Robot")
                if not (a in obj_of or b in obj_of or ra != rb_):
                    continue
                if ra and rb_:
                    continue
                if h.num_contact_data == 0:
                    continue
                sep = min(cdata[k].separation for k in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data))
                key = tuple(sorted((obj_of.get(a, a), obj_of.get(b, b))))
                pen[key] = min(pen.get(key, 1e9), float(sep))
    end = {b: body_pose(b) for b in start}

    res = {"usd": str(variant or base), "objects": {}, "penetrations": [], "ok": True}
    data_v = json.loads(data.get("variant_json", "{}") or "{}")
    res["task"], res["layout"], res["seed"] = data_v.get("task"), data_v.get("layout"), data_v.get("seed")
    for n, bs in objs.items():
        # verdict on the root body (cabinet / vessel / entity); child links (door, lid, turntable) are judged by
        # how far their joint moved relative to the root
        root_b = bs[0]
        o = {"root": root_b.rsplit("/", 1)[-1], "drift_mm": None, "dtilt_deg": None, "tilt_change_deg": None,
             "joint_motion_deg": 0.0, "joint_drift_mm": 0.0}
        if start[root_b] is not None and end[root_b] is not None:
            (p0, R0), (p1, R1) = start[root_b], end[root_b]
            o["drift_mm"] = float(np.linalg.norm(p1 - p0) * 1000)
            o["dtilt_deg"] = float(math.degrees((R1 * R0.inv()).magnitude()))
            o["tilt_change_deg"] = abs(tilt_deg(R1) - tilt_deg(R0))
            for b in bs[1:]:  # joints: from the authored state (t=0), so a door kicked open while settling counts
                if start0[b] is None or end[b] is None or start0[root_b] is None:
                    continue
                (c0, Q0), (c1, Q1) = start0[b], end[b]
                p0, R0 = start0[root_b]
                rel0, rel1 = R0.inv() * Q0, R1.inv() * Q1
                o["joint_motion_deg"] = max(o["joint_motion_deg"], float(math.degrees((rel1 * rel0.inv()).magnitude())))
                o["joint_drift_mm"] = max(o["joint_drift_mm"], float(np.linalg.norm(
                    R1.inv().apply(c1 - p1) - R0.inv().apply(c0 - p0)) * 1000))
        # limits: absolute, or relative to the same object in the unperturbed layout (checked first in this run)
        b0 = _base_obj.get((str(base), n)) if variant is not None else None
        lim_mm = max(args.drift_mm, b0["drift_mm"] + args.rel_mm) if b0 and b0["drift_mm"] is not None else args.drift_mm
        lim_tilt = max(args.tilt_deg, b0["dtilt_deg"] + args.rel_deg) if b0 and b0["dtilt_deg"] is not None else args.tilt_deg
        lim_joint = max(args.joint_deg, b0["joint_motion_deg"] + args.rel_deg) if b0 else args.joint_deg
        o["limits"] = [round(lim_mm, 2), round(lim_tilt, 2), round(lim_joint, 2)]
        o["stable"] = o["drift_mm"] is not None and o["drift_mm"] < lim_mm and o["dtilt_deg"] < lim_tilt \
            and o["joint_motion_deg"] < lim_joint
        o["upright"] = o["tilt_change_deg"] is not None and o["tilt_change_deg"] < args.upright_deg
        if variant is None:
            _base_obj[(str(base), n)] = dict(o)
        o = {k: (round(v, 2) if isinstance(v, float) else v) for k, v in o.items()}
        res["objects"][n] = o
        res["ok"] &= o["stable"] and o["upright"]
    for (a, b), sep in sorted(pen.items()):
        if sep < -args.pen_mm / 1000:
            res["penetrations"].append({"a": a, "b": b, "sep_mm": round(sep * 1000, 1)})
    res["ok"] &= not res["penetrations"]
    res["max_pen_mm"] = round(min([0.0] + [s * 1000 for s in pen.values()]), 1)
    res["sec"] = round(time.time() - t0, 1)
    res["sec_load"] = round(t_load, 1)
    sim.stop()
    for _ in range(2):
        app.update()
    if vl is not None:
        session.subLayerPaths.remove(vl.identifier)
        for _ in range(2):
            app.update()
    return res


results = []
if args.resume and Path(args.out).exists():
    results = json.load(open(args.out))
done_usd = {r["usd"] for r in results}
for r in results:  # base-layout results of an earlier process: needed for the relative limits
    if Path(r["usd"]).parent.name != "variants":
        for n, o in r.get("objects", {}).items():
            _base_obj[(r["usd"], n)] = o
todo = scenes()
log(f"{len(todo)} scenes, {sum(str(v or b) in done_usd for b, v in todo)} already done")


def save():
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    tmp = Path(str(args.out) + ".tmp")
    json.dump(results, open(tmp, "w"), indent=1)
    tmp.replace(args.out)


for k, (b, v) in enumerate(todo):
    u = v or b
    if str(u) in done_usd:
        continue
    # recorded before running: if Isaac dies on this scene (seen once: RTX out of resource descriptors) it stays a reject
    results.append({"usd": str(u), "ok": False, "error": "crashed (process died while checking this scene)"})
    save()
    try:
        r = check(b, v)
    except Exception as e:  # keep going; an exception counts as a reject
        import traceback
        traceback.print_exc()
        r = {"usd": str(u), "ok": False, "error": repr(e)}
    results[-1] = r
    bad = [] if r.get("ok") else ([f"{n}:drift {o['drift_mm']}mm tilt {o['dtilt_deg']} joint {o['joint_motion_deg']}" for n, o in r.get("objects", {}).items()
                                   if not (o["stable"] and o["upright"])] + [str(p) for p in r.get("penetrations", [])]
                                  + ([r["error"]] if "error" in r else []))
    log(f"{k + 1}/{len(todo)} {Path(u).parent.name}/{Path(u).name} {'OK' if r.get('ok') else 'REJECT'} "
        f"{r.get('sec', '')}s (load {r.get('sec_load', '')}s) {' '.join(bad)}")
    save()
n_ok = sum(r.get("ok", False) for r in results)
log(f"done: {n_ok}/{len(results)} pass")
app.close()
