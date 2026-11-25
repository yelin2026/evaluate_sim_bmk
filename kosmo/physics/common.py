"""Shared helpers for the kosmo/physics tests (Isaac Sim 6.2, geniesim4 container, headless, no rendering).

Every test builds a small stage (or opens a task USD), puts physics_overrides.usda into the session layer (the
strongest layer, so it wins over the asset and over the task file's own opinions), runs physics only and writes
a JSON result to $PHYS_OUT/<name>.json. Run them through kosmo/physics/run.sh, which holds a shared GPU slot.
"""
import json
import math
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))  # kosmo/ (g1_kin)

ASSETS = Path(os.environ.get("GS_ASSETS", "/geniesim_assets"))
KOSMO = ASSETS / "background/kosmo_appliances"
DEX1_USD = ASSETS / "robot/unitree_g1/g1-29dof-dex1-base-fix-usd/g1_29dof_with_dex1_base_fix1.usd"
OVERRIDES = HERE / "physics_overrides.usda"
OUT = Path(os.environ.get("PHYS_OUT", HERE / "results"))
PELVIS_Z = 0.793
PHYSICS_HZ = 120.0  # same as tools/g1/run_episode.py

# test objects: key -> (prim name under /World/Objects as in the task USDs, asset path, rigid body / articulation root)
OBJECTS = {
    "grape": ("GrapeJuice", ASSETS / "objects/genie/beverage_bottle/genie_beverage_bottle_009/Aligned.usda", "entity"),
    "orange": ("OrangeJuice", ASSETS / "objects/genie/juice/Aligned.usda", "entity"),
    "cola": ("Cola", ASSETS / "objects/benchmark/beverage_bottle/benchmark_beverage_bottle_001/Aligned.usda", "entity"),
    "thermos": ("KettleFrontLeft", KOSMO / "assets/kettle/asset.usda", "Model/Links/vessel"),
    "orange_fruit": ("Orange", KOSMO / "assets/fruit/orange/orange.usd", ""),  # K02 v0.2: asset root is the body
    "cart": ("ShoppingCart", ASSETS / "objects/benchmark/shopping_cart/benchmark_shopping_cart_000/Aligned.usda", "entity"),
}

_app = None


def log(msg):
    print(f"[phys] {msg}", flush=True)


def start_app():
    global _app
    from isaacsim import SimulationApp
    _app = SimulationApp({"headless": True, "renderer": "RayTracedLighting", "width": 320, "height": 240})
    return _app


def close_app():
    if _app is not None:
        _app.close()


def update(n=5):
    for _ in range(n):
        _app.update()


def new_stage(overrides=True):
    """Empty z-up stage with /World and a physics scene like the task USDs (gravity -Z 9.81)."""
    import omni.usd
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics
    ctx = omni.usd.get_context()
    ctx.new_stage()
    update(3)
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    if overrides:
        add_overrides(stage)
    return stage


def open_stage(path, overrides=True):
    import omni.usd
    omni.usd.get_context().open_stage(str(path))
    update(10)
    stage = omni.usd.get_context().get_stage()
    if overrides:
        add_overrides(stage)
    return stage


def add_overrides(stage, layer=OVERRIDES):
    stage.GetSessionLayer().subLayerPaths.append(str(layer))
    update(3)
    log(f"session sublayer {layer}")


def ground(stage, path="/World/Ground", z=0.0, size=20.0):
    """static box floor, PhysX default material (like the scanned scene's collision mesh: no material bound)"""
    from pxr import Gf, UsdGeom, UsdPhysics
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    c.AddTranslateOp().Set(Gf.Vec3d(0, 0, z - 0.05))
    c.AddScaleOp().Set(Gf.Vec3f(size, size, 0.1))
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    return c


def static_box(stage, path, center, size, kinematic=False):
    from pxr import Gf, UsdGeom, UsdPhysics
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    c.AddTranslateOp().Set(Gf.Vec3d(*center))
    c.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    if kinematic:
        rb = UsdPhysics.RigidBodyAPI.Apply(c.GetPrim())
        rb.CreateKinematicEnabledAttr(True)
    return c


def add_object(stage, key, xyz=(0, 0, 0), yaw_deg=0.0):
    """Reference an object asset at /World/Objects/<Name> with a single transform op (same as build_tasks.py)."""
    from pxr import Gf, UsdGeom
    name, asset, _ = OBJECTS[key]
    o = UsdGeom.Xform.Define(stage, f"/World/Objects/{name}")
    o.GetPrim().GetReferences().AddReference(str(asset))
    set_xform(o.GetPrim(), xyz, yaw_deg)
    return f"/World/Objects/{name}"


def set_xform(prim, xyz, yaw_deg=0.0):
    from pxr import Gf, UsdGeom
    x = UsdGeom.Xformable(prim)
    x.ClearXformOpOrder()
    m = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw_deg)) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(*xyz))
    x.AddTransformOp(opSuffix="pose").Set(m)


def add_robot(stage, xy=(0.0, 0.0), yaw_deg=0.0, usd=DEX1_USD):
    """G1 29DoF + Dex1 base-fix at /World/Robot, pelvis pinned at (x, y, PELVIS_Z) like build_tasks.py."""
    from pxr import Gf, UsdGeom, UsdPhysics
    r = UsdGeom.Xform.Define(stage, "/World/Robot")
    r.GetPrim().GetReferences().AddReference(str(usd))
    r.ClearXformOpOrder()
    pose = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw_deg)) * \
        Gf.Matrix4d().SetTranslate(Gf.Vec3d(xy[0], xy[1], PELVIS_Z))
    r.AddTransformOp(opSuffix="pose").Set(pose)
    rj = UsdPhysics.Joint(stage.OverridePrim("/World/Robot/root_joint"))
    rj.CreateLocalPos0Attr().Set(Gf.Vec3f(xy[0], xy[1], PELVIS_Z))
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw_deg).GetQuat()
    rj.CreateLocalRot0Attr().Set(Gf.Quatf(q.GetReal(), *[float(v) for v in q.GetImaginary()]))
    return "/World/Robot"


def world_aabb(stage, path):
    from pxr import Usd, UsdGeom
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "proxy", "guide"])
    r = cache.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()
    return [list(r.GetMin()), list(r.GetMax())]


def collision_points(stage, root, rel_to=None):
    """All collision-mesh / cube vertices under root, in the frame of prim rel_to (default root), as Nx3."""
    import numpy as np
    from pxr import Gf, Usd, UsdGeom, UsdPhysics
    T_rel = UsdGeom.Xformable(stage.GetPrimAtPath(rel_to or root)).ComputeLocalToWorldTransform(
        Usd.TimeCode.Default()).GetInverse()
    pts = []
    for p in Usd.PrimRange(stage.GetPrimAtPath(root), Usd.TraverseInstanceProxies()):
        if not p.IsA(UsdGeom.Gprim):
            continue
        # a gprim collides if it or an ancestor up to root has CollisionAPI
        q, coll = p, False
        while q and q.IsValid():
            if q.HasAPI(UsdPhysics.CollisionAPI):
                coll = True
                break
            if q.GetPath() == root:
                break
            q = q.GetParent()
        if not coll:
            continue
        M = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default()) * T_rel
        if p.IsA(UsdGeom.Mesh):
            vs = p.GetAttribute("points").Get() or []
        elif p.IsA(UsdGeom.Cube):
            s = (p.GetAttribute("size").Get() or 2.0) / 2
            vs = [Gf.Vec3f(a, b, c) for a in (-s, s) for b in (-s, s) for c in (-s, s)]
        else:
            continue
        pts += [list(M.Transform(Gf.Vec3d(*v))) for v in vs]
    return np.asarray(pts, dtype=float)


def quat_to_mat(q_wxyz):
    import numpy as np
    w, x, y, z = [float(v) for v in q_wxyz]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def mat_to_quat(R):
    from scipy.spatial.transform import Rotation as Rot
    x, y, z, w = Rot.from_matrix(R).as_quat()
    return [w, x, y, z]


def tilt_deg(q_wxyz, up_local=(0, 0, 1)):
    """angle between the body's up axis and world +Z"""
    import numpy as np
    u = quat_to_mat(q_wxyz) @ np.asarray(up_local, dtype=float)
    return math.degrees(math.acos(max(-1.0, min(1.0, u[2] / np.linalg.norm(u)))))


def write_result(name, data):
    OUT.mkdir(parents=True, exist_ok=True)
    data = dict(data, test=name, written=time.strftime("%Y-%m-%d %H:%M:%S"))
    p = OUT / f"{name}.json"
    p.write_text(json.dumps(data, ensure_ascii=False, indent=2, default=float), encoding="utf-8")
    log(f"RESULT {p}")
    verdict = data.get("pass")
    log(f"PASS={verdict} " + json.dumps(data.get("criteria", {}), ensure_ascii=False, default=float))
    return p
