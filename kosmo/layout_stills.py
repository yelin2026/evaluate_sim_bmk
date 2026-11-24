"""Render check stills for every layout USD (no physics; objects at their authored poses).

    /isaac-sim/python.sh layout_stills.py <kosmo_root> <out_dir> [glob under tasks/]
Writes <out_dir>/<task>_<L>_<view>.png
"""
import glob
import json
import math
import os
import sys

from isaacsim import SimulationApp

app = SimulationApp({"headless": True, "renderer": "RayTracedLighting", "width": 960, "height": 540})
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, UsdGeom  # noqa: E402

ROOT, OUT = sys.argv[1], sys.argv[2]
os.makedirs(OUT, exist_ok=True)


def views(task, L):
    """name -> (eye, target)"""
    if task == "open_microwave":
        mx, my = L["microwave"]["xy"]
        mz = L["microwave"]["z"]
        rx, ry = L["robot_xy"]
        dx, dy = rx - mx, ry - my
        n = math.hypot(dx, dy)
        dx, dy = dx / n, dy / n
        side = (-dy, dx)
        v = {"main": ((mx + 2.0 * dx + 1.0 * side[0], my + 2.0 * dy + 1.0 * side[1], 1.9), (mx, my, mz - 0.1))}
        if L["name"] != "L0":  # ghost check at the scan's original spot
            v["orig_spot"] = ((-4.9, -2.0, 1.7), (-3.43, -2.75, 0.95))
        return v
    if task == "move_thermos_to_table":
        k = L["thermos_xy"] or {"KettleFrontLeft": (-3.494, -3.113), "KettleFrontRight": (-3.479, -3.248),
                                "KettleRearLeft": (-3.339, -3.110), "KettleRearRight": (-3.326, -3.261)}[L["thermos"]]
        gx, gy = L["goal_xy"]
        return {"start": ((-5.0, k[1] + 1.0, 1.8), (k[0], k[1], 0.9)),
                "table": (tuple(L["table_cam"]), (gx, gy, L["goal_z"]))}
    # cart task: look along the aisle from behind the start, and at the counter from the side
    xs = [d[1] for d in L["drinks"]]
    ys = [d[2] for d in L["drinks"]]
    zs = [d[3] for d in L["drinks"]]
    c = (sum(xs) / 3, sum(ys) / 3, sum(zs) / 3)
    fy = math.radians(L["face_yaw"])
    back = (-math.cos(fy), -math.sin(fy))
    sx, sy = L["start"]
    wy = math.radians(L["walk_yaw"])
    return {"aisle": ((sx - 1.2 * math.cos(wy) + 0.5 * back[0], sy - 1.2 * math.sin(wy) + 0.5 * back[1], 1.9),
                      ((sx + c[0]) / 2, (sy + c[1]) / 2, 0.7)),
            "counter": ((c[0] + 2.0 * back[0], c[1] + 2.0 * back[1] + 0.6, 1.9), (c[0], c[1], c[2] - 0.1))}


PATTERN = sys.argv[3] if len(sys.argv) > 3 else "*/L*.usda"   # e.g. "open_microwave/L[34].usda"
files = sorted(glob.glob(os.path.join(ROOT, "tasks", PATTERN)))
for f in files:
    task = os.path.basename(os.path.dirname(f))
    lname = os.path.splitext(os.path.basename(f))[0]
    omni.usd.get_context().open_stage(f)
    for _ in range(20):
        app.update()
    stage = omni.usd.get_context().get_stage()
    L = json.loads(stage.GetRootLayer().customLayerData.get("layout_json", "{}"))
    rps = []
    for vname, (eye, tgt) in views(task, L).items():
        p = f"/World/ShowCams/{vname}"
        cam = UsdGeom.Camera.Define(stage, p)
        cam.CreateFocalLengthAttr(14.0)
        cam.CreateHorizontalApertureAttr(20.955)
        m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*tgt), Gf.Vec3d(0, 0, 1)).GetInverse()
        UsdGeom.Xformable(cam).AddTransformOp().Set(m)
        rp = rep.create.render_product(p, (960, 540))
        an = rep.AnnotatorRegistry.get_annotator("rgb")
        an.attach([rp])
        rps.append((vname, rp, an))
    for _ in range(25):  # let the splat / textures stream in
        rep.orchestrator.step(rt_subframes=1)
    for vname, rp, an in rps:
        Image.fromarray(np.asarray(an.get_data())[..., :3]).save(os.path.join(OUT, f"{task}_{lname}_{vname}.png"))
        an.detach()
        rp.destroy()
    print("done", task, lname, L.get("note"), flush=True)
app.close()
