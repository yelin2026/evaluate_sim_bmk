"""Build the two Kosmo task scenes (scene.usda + G2 robot) as standalone USD layers.

Runs with plain python3 (pxr) inside geniesim4:
    python3 build_tasks.py /geniesim_assets/background/kosmo_appliances
Writes <root>/tasks/{open_microwave,move_orange_to_table,cart_drinks_to_cart}.usda
"""
import json
import math
import os
import sys
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from layouts import KETTLE_OFF, TASKS as LAYOUTS, WALL_Z  # noqa: E402

ROOT = Path(sys.argv[1] if len(sys.argv) > 1 else "/geniesim_assets/background/kosmo_appliances")
ROBOT_USD_FROM_ROOT = "../../robot/unitree_g1/g1-29dof-dex3-base-fix-usd/g1_29dof_with_dex3_base_fix.usd"
ROBOT_ROOT_JOINT = "root_joint"  # fixed joint world->pelvis (base-fix variant)
PELVIS_Z = 0.793  # feet (ankle_roll bottom) at z=0 when pelvis is here

# Unitree G1 29DoF + Dex3 initial arm poses (degrees).
# READY (arms forward) is used for pushing the cart; at the counter it put both hands on the counter edge
# (reported by the G1 eval runner), so tasks that start at the counter use TUCKED (forearms folded up at the chest).
TUCKED_DEG = {f"{s}_{j}_joint": v * (sg if j == "shoulder_roll" else 1) for s, sg in (("left", 1), ("right", -1))
              for j, v in (("shoulder_pitch", 8.6), ("shoulder_roll", 6.9), ("shoulder_yaw", 0.0), ("elbow", 83.1),
                           ("wrist_roll", 0.0), ("wrist_pitch", 0.0), ("wrist_yaw", 0.0))}
READY_DEG = {
    "left_shoulder_pitch_joint": -40.0, "left_shoulder_roll_joint": 12.0, "left_shoulder_yaw_joint": 0.0,
    "left_elbow_joint": 45.0, "left_wrist_roll_joint": 0.0, "left_wrist_pitch_joint": 0.0, "left_wrist_yaw_joint": 0.0,
    "right_shoulder_pitch_joint": -40.0, "right_shoulder_roll_joint": -12.0, "right_shoulder_yaw_joint": 0.0,
    "right_elbow_joint": 45.0, "right_wrist_roll_joint": 0.0, "right_wrist_pitch_joint": 0.0, "right_wrist_yaw_joint": 0.0,
}

TASKS = {
    "open_microwave": {
        "instruction_zh": "把微波炉的门完全打开",
        "instruction_en": "Open the microwave door fully.",
        # aisle in front of the wall counter, facing +X (counter / microwave)
        "robot_xy": (-4.15, -2.75), "robot_yaw_deg": 0.0,
        "target": "/World/Objects/Microwave",
        "success": "joint door_hinge (Microwave/Model/Joints/door_hinge) >= 60 deg (limit 0..106 deg)",
    },
    "move_orange_to_table": {
        "instruction_zh": "把水吧台上的橘子拿到桌子上",
        "instruction_en": "Move the orange from the counter to the table.",
        "robot_xy": (-4.15, -3.11), "robot_yaw_deg": 0.0,
        "target": "/World/Objects/Orange",
        "goal_surface": "T11 WallBoothRightSurface, top z=0.723 m, x[-4.6,-3.95] y[-7.95,-6.8]",
        "success": "orange bottom within 2 cm of the table top, xy inside the goal table top, released, 2 s",
    },
    "cart_drinks_to_cart": {
        "instruction_zh": "推购物车到水吧台前，把葡萄汁、橙汁、可乐逐个放进购物车",
        "instruction_en": "Push the shopping cart to the bar counter, then put the grape juice, orange juice and cola into the cart one by one.",
        # start pose: aisle along the wall counter, facing -Y, cart in front; it walks to y=-0.40 and turns to the counter
        "robot_xy": (-4.15, 1.20), "robot_yaw_deg": -90.0,
        "target": "/World/Objects/GrapeJuice,/World/Objects/OrangeJuice,/World/Objects/Cola",
        "goal": "/World/Objects/ShoppingCart",
        "success": "all three drinks inside the cart basket bbox (xy inside, z between basket floor and rim)",
    },
}

CART_L0 = LAYOUTS["cart_drinks_to_cart"][0]


def add_cart_colliders(stage, ent_path):
    """The asset's convex decomposition fills the wire basket, so nothing can go inside it.
    Replace it by a simple compound: basket floor + 4 thin walls + chassis block (invisible boxes).
    Entity-local frame is y-up: x = length (+-0.41), y = height (+-0.41, rim at +0.41), z = width (+-0.22)."""
    vis = stage.OverridePrim(f"{ent_path}/body/visual")
    vis.CreateAttribute("physics:collisionEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    # geometry fitted to the wire basket by BMK1 (kosmo/physics, 352b6aa): +x = handle end, the basket
    # is shorter on the handle side (wall_f at +0.30, wall_b at -0.40); the chassis is lifted off the floor
    # (the skid wheels, handle bar and their friction materials come from physics/physics_overrides.usda)
    boxes = {
        "floor": ((-0.045, 0.035, 0.0), (0.69, 0.07, 0.37)),
        "wall_l": ((-0.05, 0.19, 0.2), (0.72, 0.26, 0.02)),
        "wall_r": ((-0.05, 0.19, -0.2), (0.72, 0.26, 0.02)),
        "wall_f": ((0.3, 0.19, 0.0), (0.02, 0.26, 0.42)),
        "wall_b": ((-0.4, 0.19, 0.0), (0.02, 0.26, 0.42)),
        "chassis": ((-0.05, -0.29, 0.0), (0.7, 0.08, 0.36)),
    }
    for n, (c, size) in boxes.items():
        cube = UsdGeom.Cube.Define(stage, f"{ent_path}/simple_collision/{n}")
        cube.CreateSizeAttr(1.0)
        cube.CreatePurposeAttr(UsdGeom.Tokens.guide)
        cube.AddTranslateOp().Set(Gf.Vec3d(*c))
        cube.AddScaleOp().Set(Gf.Vec3f(*size))
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())


def rel(path_from_root, out):
    """path (relative to the kosmo_appliances root) as seen from the layer file `out`"""
    return os.path.relpath(str(ROOT / path_from_root), str(out.parent))


def xform_pose(prim, x, y, z, yaw):
    o = UsdGeom.Xformable(prim)
    o.ClearXformOpOrder()
    m = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw)) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(x, y, z))
    o.AddTransformOp(opSuffix="pose").Set(m)


ORANGE_USD_FROM_ROOT = "assets/fruit/orange/orange.usd"  # K02 v0.2, from fruit_261124.zip

OBJ_ASSETS = {
    "GrapeJuice": ("objects/genie/beverage_bottle/genie_beverage_bottle_009/Aligned.usda", 0.45),  # BMK1 masses
    "OrangeJuice": ("objects/genie/juice/Aligned.usda", 0.45),
    "Cola": ("objects/benchmark/beverage_bottle/benchmark_beverage_bottle_001/Aligned.usda", 0.35),
    "ShoppingCart": ("objects/benchmark/shopping_cart/benchmark_shopping_cart_000/Aligned.usda", 12.0),
}
CART_AHEAD = 0.66  # cart centre ahead of the pelvis while pushing (handle at the hands)


def build(name, cfg, out=None, layout=None):
    out = out or ROOT / "tasks" / f"{name}.usda"
    if layout:
        cfg = dict(cfg, robot_xy=layout["robot_xy"], robot_yaw_deg=layout["robot_yaw_deg"], layout=layout["name"],
                   layout_note=layout["note"])
    out.parent.mkdir(parents=True, exist_ok=True)
    layer = Sdf.Layer.CreateNew(str(out)) if not out.exists() else Sdf.Layer.FindOrOpen(str(out))
    layer.Clear()
    # BMK1 contact-physics layer (drinks, cart wheels/handle, Dex1 finger pads, CCD) is copied next to the
    # scene and sublayered BEFORE scene.usda so it is stronger than the scene, weaker than this layer
    layer.subLayerPaths.append(rel("physics/physics_overrides.usda", out))
    layer.subLayerPaths.append(rel("scene.usda", out))
    stage = Usd.Stage.Open(layer)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(stage.OverridePrim("/World"))

    task = stage.DefinePrim("/World/Task", "Scope")
    task.SetCustomDataByKey("task", {k: (str(v) if isinstance(v, (tuple, list, dict)) else v) for k, v in cfg.items()})

    robot = UsdGeom.Xform.Define(stage, "/World/Robot")
    robot.GetPrim().GetReferences().AddReference(rel(ROBOT_USD_FROM_ROOT, out))
    x, y = cfg["robot_xy"]
    yaw = float(cfg["robot_yaw_deg"])
    robot.ClearXformOpOrder()  # the referenced asset carries translate/orient/scale ops; replace them
    pose = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw)) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(x, y, PELVIS_Z))
    robot.AddTransformOp(opSuffix="pose").Set(pose)
    # base-fix: the root fixed joint has no body0, so its frame0 is in world coords -> pin it at the robot pose
    rj = UsdPhysics.Joint(stage.OverridePrim(f"/World/Robot/{ROBOT_ROOT_JOINT}"))
    rj.CreateLocalPos0Attr().Set(Gf.Vec3f(x, y, PELVIS_Z))
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw).GetQuat()
    rj.CreateLocalRot0Attr().Set(Gf.Quatf(q.GetReal(), *[float(v) for v in q.GetImaginary()]))
    init_deg = READY_DEG if name == "cart_drinks_to_cart" else TUCKED_DEG
    for jn, deg in init_deg.items():
        j = stage.OverridePrim(f"/World/Robot/joints/{jn}")
        j.CreateAttribute("drive:angular:physics:targetPosition", Sdf.ValueTypeNames.Float).Set(float(deg))
    # head camera on the D435 mount (link +X forward, +Z up)
    cam = UsdGeom.Camera.Define(stage, "/World/Robot/d435_link/head_cam")
    cam.CreateFocalLengthAttr(11.0)
    cam.CreateHorizontalApertureAttr(20.955)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.02, 50))
    cam.AddTransformOp().Set(Gf.Matrix4d(0, -1, 0, 0, 0, 0, 1, 0, -1, 0, 0, 0, 0, 0, 0, 1))

    objs = []  # (name, x, y, z, yaw)
    if name == "move_orange_to_table":
        L = layout or LAYOUTS["move_orange_to_table"][0]
        o = UsdGeom.Xform.Define(stage, "/World/Objects/Orange")  # the asset root /orange is the rigid body
        o.GetPrim().GetReferences().AddReference(rel(ORANGE_USD_FROM_ROOT, out))
        xform_pose(o.GetPrim(), L["orange_xy"][0], L["orange_xy"][1], L["orange_z"], 0.0)
    if name == "cart_drinks_to_cart":
        L = layout or CART_L0
        objs = [(n, dx, dy, dz, dyaw) for n, dx, dy, dz, dyaw in L["drinks"]]
        wy = math.radians(L["walk_yaw"])
        cx, cy = L["start"][0] + CART_AHEAD * math.cos(wy), L["start"][1] + CART_AHEAD * math.sin(wy)
        objs.append(("ShoppingCart", cx, cy, 0.4135, L["walk_yaw"] + 180.0))  # handle towards the robot
    for oname, ox, oy, oz, oyaw in objs:
        asset, mass = OBJ_ASSETS[oname]
        o = UsdGeom.Xform.Define(stage, f"/World/Objects/{oname}")
        o.GetPrim().GetReferences().AddReference(rel("../../" + asset, out))
        xform_pose(o.GetPrim(), ox, oy, oz, oyaw)
        ent = stage.OverridePrim(f"/World/Objects/{oname}/entity")
        ent.CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(float(mass))
        if oname == "ShoppingCart":
            add_cart_colliders(stage, f"/World/Objects/{oname}/entity")
    if name == "open_microwave":
        # hold the door closed: the asset's 0.654 N*m static friction let it drift 4-9 deg when the cabinet
        # sits slightly tilted on the scanned counter (BMK3); 1.5 still opens with a few N at the handle (BMK1)
        hinge = stage.OverridePrim("/World/Objects/Microwave/Model/Joints/door_hinge")
        hinge.CreateAttribute("physxJointAxis:angular:staticFrictionEffort", Sdf.ValueTypeNames.Float).Set(1.5)
    if layout and name == "open_microwave":
        m = layout["microwave"]
        xform_pose(stage.OverridePrim("/World/Objects/Microwave"), m["xy"][0], m["xy"][1], m["z"], m["yaw"])
    if layout and name == "move_thermos_to_table" and layout["thermos_xy"]:
        kx, ky = layout["thermos_xy"]
        xform_pose(stage.OverridePrim(f"/World/Objects/{layout['thermos']}"), kx, ky, WALL_Z + KETTLE_OFF, 15.6)
    layer.customLayerData = {"init_joint_positions_deg": init_deg,
                             "layout_json": json.dumps(layout or {}, ensure_ascii=False)}
    layer.Save()
    print("wrote", out)


def install_physics_layer():
    import shutil
    src = Path(__file__).resolve().parent / "physics" / "physics_overrides.usda"
    dst = ROOT / "physics" / "physics_overrides.usda"
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(src, dst)
    print("installed", dst)


if __name__ == "__main__":
    install_physics_layer()
    only = sys.argv[2:]  # optional task names
    for n, c in TASKS.items():
        if only and n not in only:
            continue
        build(n, c)
        for L in LAYOUTS[n]:
            build(n, c, out=ROOT / "tasks" / n / f"{L['name']}.usda", layout=L)
