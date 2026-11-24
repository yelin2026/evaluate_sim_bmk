"""Build the two Kosmo task scenes (scene.usda + G2 robot) as standalone USD layers.

Runs with plain python3 (pxr) inside geniesim4:
    python3 build_tasks.py /geniesim_assets/background/kosmo_appliances
Writes <root>/tasks/{open_microwave,move_thermos_to_table}.usda
"""
import math
import sys
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

ROOT = Path(sys.argv[1] if len(sys.argv) > 1 else "/geniesim_assets/background/kosmo_appliances")
ROBOT_USD = "../../../robot/unitree_g1/g1-29dof-dex3-base-fix-usd/g1_29dof_with_dex3_base_fix.usd"
ROBOT_ROOT_JOINT = "root_joint"  # fixed joint world->pelvis (base-fix variant)
PELVIS_Z = 0.793  # feet (ankle_roll bottom) at z=0 when pelvis is here

# Unitree G1 29DoF + Dex3: legs straight, arms in a forward "ready" pose (radians -> stored in degrees).
INIT_JOINTS_DEG = {
    "left_shoulder_pitch_joint": -40.0, "left_shoulder_roll_joint": 12.0, "left_shoulder_yaw_joint": 0.0,
    "left_elbow_joint": 45.0, "left_wrist_roll_joint": 0.0, "left_wrist_pitch_joint": 0.0, "left_wrist_yaw_joint": 0.0,
    "right_shoulder_pitch_joint": -40.0, "right_shoulder_roll_joint": -12.0, "right_shoulder_yaw_joint": 0.0,
    "right_elbow_joint": 45.0, "right_wrist_roll_joint": 0.0, "right_wrist_pitch_joint": 0.0, "right_wrist_yaw_joint": 0.0,
}

TASKS = {
    "open_microwave": {
        "instruction_zh": "打开微波炉的门",
        "instruction_en": "Open the microwave door.",
        # aisle in front of the wall counter, facing +X (counter / microwave)
        "robot_xy": (-4.15, -2.75), "robot_yaw_deg": 0.0,
        "target": "/World/Objects/Microwave",
        "success": "joint door_hinge (Microwave/Model/Joints/door_hinge) >= 60 deg (limit 0..106 deg)",
    },
    "move_thermos_to_table": {
        "instruction_zh": "把保温杯从水台上拿到桌子上",
        "instruction_en": "Move the thermos from the counter to the table.",
        "robot_xy": (-4.15, -3.12), "robot_yaw_deg": 0.0,
        "target": "/World/Objects/KettleFrontLeft",
        "goal_surface": "T11 WallBoothRightSurface, top z=0.723 m, x[-4.6,-3.95] y[-7.95,-6.8]",
        "success": "thermos upright (tilt<15 deg), bottom within 2 cm of z=0.723, xy inside T11 table top",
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

COUNTER_Z = 0.837  # wall counter (水吧台) top near y=-0.4, from the scene's SimReady report (T01)
OBJ = "../../../objects/"
EXTRA_OBJECTS = {
    "cart_drinks_to_cart": [
        # name, asset, (x, y, z_center), yaw_deg, mass_kg
        ("GrapeJuice", OBJ + "genie/beverage_bottle/genie_beverage_bottle_009/Aligned.usda", (-3.70, -0.24, COUNTER_Z + 0.0855), 0.0, 0.55),
        ("OrangeJuice", OBJ + "genie/juice/Aligned.usda", (-3.70, -0.44, COUNTER_Z + 0.0855), 0.0, 0.55),
        ("Cola", OBJ + "benchmark/beverage_bottle/benchmark_beverage_bottle_001/Aligned.usda", (-3.70, -0.64, COUNTER_Z + 0.0580), 0.0, 0.35),
        ("ShoppingCart", OBJ + "benchmark/shopping_cart/benchmark_shopping_cart_000/Aligned.usda", (-4.15, 0.54, 0.4135), 90.0, 12.0),
    ],
}


def add_cart_colliders(stage, ent_path):
    """The asset's convex decomposition fills the wire basket, so nothing can go inside it.
    Replace it by a simple compound: basket floor + 4 thin walls + chassis block (invisible boxes).
    Entity-local frame is y-up: x = length (+-0.41), y = height (+-0.41, rim at +0.41), z = width (+-0.22)."""
    vis = stage.OverridePrim(f"{ent_path}/body/visual")
    vis.CreateAttribute("physics:collisionEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    floor_y = 0.47 - 0.41  # basket floor ~0.47 m above ground
    boxes = {
        "floor": ((0.0, floor_y, 0.0), (0.74, 0.02, 0.40)),
        "wall_l": ((0.0, (floor_y + 0.41) / 2, 0.205), (0.76, 0.41 - floor_y, 0.012)),
        "wall_r": ((0.0, (floor_y + 0.41) / 2, -0.205), (0.76, 0.41 - floor_y, 0.012)),
        "wall_f": ((0.375, (floor_y + 0.41) / 2, 0.0), (0.012, 0.41 - floor_y, 0.40)),
        "wall_b": ((-0.375, (floor_y + 0.41) / 2, 0.0), (0.012, 0.41 - floor_y, 0.40)),
        "chassis": ((0.0, -0.36, 0.0), (0.70, 0.10, 0.40)),
    }
    for n, (c, size) in boxes.items():
        cube = UsdGeom.Cube.Define(stage, f"{ent_path}/simple_collision/{n}")
        cube.CreateSizeAttr(1.0)
        cube.CreatePurposeAttr(UsdGeom.Tokens.guide)
        cube.AddTranslateOp().Set(Gf.Vec3d(*c))
        cube.AddScaleOp().Set(Gf.Vec3f(*size))
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())


def build(name, cfg):
    out = ROOT / "tasks" / f"{name}.usda"
    out.parent.mkdir(parents=True, exist_ok=True)
    layer = Sdf.Layer.CreateNew(str(out)) if not out.exists() else Sdf.Layer.FindOrOpen(str(out))
    layer.Clear()
    layer.subLayerPaths.append("../scene.usda")
    stage = Usd.Stage.Open(layer)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(stage.OverridePrim("/World"))

    task = stage.DefinePrim("/World/Task", "Scope")
    task.SetCustomDataByKey("task", {k: (str(v) if isinstance(v, tuple) else v) for k, v in cfg.items()})

    robot = UsdGeom.Xform.Define(stage, "/World/Robot")
    robot.GetPrim().GetReferences().AddReference(ROBOT_USD)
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
    for jn, deg in INIT_JOINTS_DEG.items():
        j = stage.OverridePrim(f"/World/Robot/joints/{jn}")
        j.CreateAttribute("drive:angular:physics:targetPosition", Sdf.ValueTypeNames.Float).Set(float(deg))
    # head camera on the D435 mount (link +X forward, +Z up)
    cam = UsdGeom.Camera.Define(stage, "/World/Robot/d435_link/head_cam")
    cam.CreateFocalLengthAttr(11.0)
    cam.CreateHorizontalApertureAttr(20.955)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.02, 50))
    cam.AddTransformOp().Set(Gf.Matrix4d(0, -1, 0, 0, 0, 0, 1, 0, -1, 0, 0, 0, 0, 0, 0, 1))
    for oname, asset, (ox, oy, oz), oyaw, mass in EXTRA_OBJECTS.get(name, []):
        o = UsdGeom.Xform.Define(stage, f"/World/Objects/{oname}")
        o.GetPrim().GetReferences().AddReference(asset)
        o.ClearXformOpOrder()
        m = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), oyaw)) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(ox, oy, oz))
        o.AddTransformOp(opSuffix="pose").Set(m)
        ent = stage.OverridePrim(f"/World/Objects/{oname}/entity")
        ent.CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(float(mass))
        if oname == "ShoppingCart":
            add_cart_colliders(stage, f"/World/Objects/{oname}/entity")
    layer.customLayerData = {"init_joint_positions_deg": INIT_JOINTS_DEG}
    layer.Save()
    print("wrote", out)


if __name__ == "__main__":
    for n, c in TASKS.items():
        build(n, c)
