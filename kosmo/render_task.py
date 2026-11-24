"""Render a showcase of a Kosmo task scene in Isaac Sim (headless, PhysX running).

    /isaac-sim/python.sh render_task.py <task_usda> <out_dir> [--mode stills|video]

stills: settle physics, save one PNG per camera (layout check)
video : scripted showcase (see PHASES below), PNG sequence per camera -> out_dir/<cam>/%05d.png
"""
import argparse
import math
import os
import sys

ap = argparse.ArgumentParser()
ap.add_argument("task_usda")
ap.add_argument("out_dir")
ap.add_argument("--mode", default="stills")
ap.add_argument("--w", type=int, default=960)
ap.add_argument("--h", type=int, default=540)
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "renderer": "RayTracedLighting", "width": args.w, "height": args.h})

import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics  # noqa: E402

from isaacsim.core.api import SimulationContext  # noqa: E402
from isaacsim.core.prims import SingleArticulation, SingleXFormPrim  # noqa: E402

TASK = os.path.splitext(os.path.basename(args.task_usda))[0]
if TASK.startswith("L") and TASK[1:].isdigit():  # tasks/<task>/L<k>.usda
    TASK = os.path.basename(os.path.dirname(args.task_usda))
os.makedirs(args.out_dir, exist_ok=True)

omni.usd.get_context().open_stage(args.task_usda)
for _ in range(30):
    app.update()
stage = omni.usd.get_context().get_stage()
init_deg = stage.GetRootLayer().customLayerData.get("init_joint_positions_deg", {})
import json  # noqa: E402
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from layouts import TASKS as LAYOUTS  # noqa: E402
LAYOUT = json.loads(stage.GetRootLayer().customLayerData.get("layout_json", "{}")) or LAYOUTS[TASK][0]


def look_at_cam(path, eye, target, focal=18.0):
    cam = UsdGeom.Camera.Define(stage, path)
    cam.CreateFocalLengthAttr(focal)
    cam.CreateHorizontalApertureAttr(20.955)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.02, 200))
    set_look(path, eye, target)
    return path


def set_look(path, eye, target):
    xf = UsdGeom.Xformable(stage.GetPrimAtPath(path))
    m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse()
    xf.ClearXformOpOrder()
    xf.AddTransformOp().Set(m)


# ---------------------------------------------------------------- cameras
CAMS = {}
if TASK == "open_microwave":
    MW = (*LAYOUT["microwave"]["xy"], LAYOUT["microwave"]["z"])
    _dx, _dy = LAYOUT["robot_xy"][0] - MW[0], LAYOUT["robot_xy"][1] - MW[1]
    _n = math.hypot(_dx, _dy)
    D = (_dx / _n, _dy / _n)        # microwave -> robot
    SIDE = (-D[1], D[0])

    def mw_pt(a, b, z):            # a along D, b along SIDE, from the microwave centre
        return (MW[0] + a * D[0] + b * SIDE[0], MW[1] + a * D[1] + b * SIDE[1], z)
    CAMS["third"] = look_at_cam("/World/ShowCams/third", mw_pt(1.52, -1.0, MW[2] + 0.78), mw_pt(0.12, 0.105, MW[2] - 0.02))
else:
    TH = LAYOUT["thermos"]
    _k = LAYOUT["thermos_xy"] or {"KettleFrontLeft": (-3.494, -3.113), "KettleFrontRight": (-3.479, -3.248),
                                  "KettleRearLeft": (-3.339, -3.110), "KettleRearRight": (-3.326, -3.261)}[TH]
    GOAL = (*LAYOUT["goal_xy"], LAYOUT["goal_z"])
    CAM0 = ((-5.0, _k[1] + 1.11, 1.8), (_k[0] - 0.1, _k[1] - 0.09, 0.9))
    CAM1 = (tuple(LAYOUT["table_cam"]), (GOAL[0], GOAL[1] - 0.15 * np.sign(GOAL[1] - LAYOUT["table_cam"][1]), GOAL[2]))
    CAMS["third"] = look_at_cam("/World/ShowCams/third", *CAM0)
head = "/World/Robot/d435_link/head_cam"
if stage.GetPrimAtPath(head).IsValid():
    CAMS["head"] = head

rps, annots = {}, {}
for name, path in CAMS.items():
    rp = rep.create.render_product(path, (args.w, args.h))
    an = rep.AnnotatorRegistry.get_annotator("rgb")
    an.attach([rp])
    rps[name], annots[name] = rp, an

# microwave door drive so we can open it smoothly through physics
door = stage.GetPrimAtPath("/World/Objects/Microwave/Model/Joints/door_hinge")
if door.IsValid():
    d = UsdPhysics.DriveAPI.Apply(door, "angular")
    d.CreateStiffnessAttr(5.0)
    d.CreateDampingAttr(0.5)
    d.CreateMaxForceAttr(20.0)
    d.CreateTargetPositionAttr(0.0)

sim = SimulationContext(physics_dt=1 / 120, rendering_dt=1 / 30, stage_units_in_meters=1.0)
sim.initialize_physics()
sim.play()
robot = SingleArticulation("/World/Robot")
robot.initialize()
names = robot.dof_names
q = np.zeros(len(names))
for i, n in enumerate(names):
    if n in init_deg:
        q[i] = math.radians(init_deg[n])
robot.set_joint_positions(q)
print("robot dofs", len(names), flush=True)

frame_i = {"n": 0}


def grab(save=True, only=None):
    sim.render()  # refresh cameras without stepping physics (orchestrator.step advanced physics an extra rendering_dt; found by BMK6)
    if not save:
        return
    for name, an in annots.items():
        if only and name not in only:
            continue
        img = an.get_data()
        if img is None or img.size == 0:
            continue
        d = os.path.join(args.out_dir, name)
        os.makedirs(d, exist_ok=True)
        Image.fromarray(np.asarray(img)[..., :3]).save(os.path.join(d, f"{frame_i['n']:05d}.png"))
    frame_i["n"] += 1


def step(nframes, save=True, on_frame=None):
    for k in range(nframes):
        if on_frame:
            on_frame(k)
        for _ in range(4):  # 120 Hz physics, 30 fps video
            sim.step(render=False)
        grab(save)


def log_state(tag):
    base = SingleXFormPrim("/World/Robot/pelvis").get_world_pose()[0]
    msg = f"[{tag}] robot base {np.round(base, 3)}"
    for h in ("left_hand_palm_link", "right_hand_palm_link"):
        msg += f" {h[:1]}palm {np.round(SingleXFormPrim(f'/World/Robot/{h}').get_world_pose()[0], 3)}"
    if door.IsValid():
        mw = SingleArticulation("/World/Objects/Microwave/Model/Links/cabinet")
        try:
            mw.initialize()
            msg += f" door_deg={np.degrees(mw.get_joint_positions()).round(1)}"
        except Exception as e:  # noqa: BLE001
            msg += f" door? {e}"
    for k in ([LAYOUT["thermos"]] if TASK != "open_microwave" else []):
        p = stage.GetPrimAtPath(f"/World/Objects/{k}/Model/Links/vessel")
        if p.IsValid():
            pos, quat = SingleXFormPrim(str(p.GetPath())).get_world_pose()
            msg += f" {k} {np.round(pos, 3)} q{np.round(quat, 3)}"
    print(msg, flush=True)


# warm-up: first frames compile shaders / stream the splat
step(45, save=False)
log_state("settled")

if args.mode == "stills":
    grab(True)
    log_state("stills")
else:
    if TASK == "open_microwave":
        step(90)  # 3 s idle
        drive = UsdPhysics.DriveAPI(door, "angular")
        drive.GetStiffnessAttr().Set(5.0)

        def opening(k):
            drive.GetTargetPositionAttr().Set(float(min(1.0, k / 150) * 95.0))

        step(210, on_frame=opening)  # 7 s: door swings to 95 deg
        log_state("open")
        step(60)
        cam_path = CAMS["third"]

        def orbit(k):
            a = math.radians(-35 + 70 * k / 180)
            r = 1.6
            set_look(cam_path, mw_pt(r * math.cos(a), -r * math.sin(a), MW[2] + 0.58), mw_pt(0, 0, MW[2] - 0.02))

        step(180, on_frame=orbit)  # 6 s orbit around open microwave
        log_state("end")
    else:
        step(120)  # 4 s start state
        log_state("start")
        third = CAMS["third"]

        def pan(k):  # camera travels from the counter to the target table
            t = k / 149
            t = t * t * (3 - 2 * t)
            eye = tuple(a + (b - a) * t for a, b in zip(CAM0[0], CAM1[0]))
            tgt = tuple(a + (b - a) * t for a, b in zip(CAM0[1], CAM1[1]))
            set_look(third, eye, tgt)

        step(150, on_frame=pan)
        # goal-state physics check: drop the thermos 1 cm above the table and let PhysX settle it
        th = SingleArticulation(f"/World/Objects/{TH}/Model/Links/vessel")
        th.initialize()
        th.set_world_pose(position=np.array([GOAL[0], GOAL[1], GOAL[2] + 0.008]),
                          orientation=np.array([1.0, 0.0, 0.0, 0.0]))
        step(150)
        log_state("on_table")
        step(60)

for name in CAMS:
    print("frames", name, len(os.listdir(os.path.join(args.out_dir, name))) if os.path.isdir(os.path.join(args.out_dir, name)) else 0)
sim.stop()
app.close()
