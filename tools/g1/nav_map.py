"""Isaac: draw the nav map of a scene (blocked cells, R_BLOCK / R_SOFT bands, raised walkable surfaces), optionally plan
start -> goals over it, save a PNG and print the scene's free-space extent.
  /isaac-sim/python.sh tools/g1/nav_map.py <scene.usda> out.png [--bounds x0,y0,x1,y1] [--start x,y] [--goals "[[x,y],...]"]
"""
import argparse
import json
import sys
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("usd")
ap.add_argument("out")
ap.add_argument("--bounds", default="")
ap.add_argument("--start", default="")
ap.add_argument("--goals", default="[]")
ap.add_argument("--skip", default="/World/Robot")
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({"headless": True})
import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from PIL import ImageDraw, Image  # noqa: E402,F401
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.g1 import nav as N  # noqa: E402

omni.usd.get_context().open_stage(args.usd)
for _ in range(10):
    app.update()
stage = omni.usd.get_context().get_stage()
mb = N.MapBuilder(stage, skip_prefixes=tuple(s for s in args.skip.split(",") if s))
S = mb.static
print(f"static samples {len(S)}, moving bodies {len(set(str(b.GetPath()) for _, b, _ in mb.moving))}")
if len(S):
    print("sample extent x %.2f .. %.2f, y %.2f .. %.2f" % (S[:, 0].min(), S[:, 0].max(), S[:, 1].min(), S[:, 1].max()))
if args.bounds:
    b = tuple(float(v) for v in args.bounds.split(","))
else:
    b = (S[:, 0].min() - 0.5, S[:, 1].min() - 0.5, S[:, 0].max() + 0.5, S[:, 1].max() + 0.5)
g = mb.grid(b, 0.0)
free = (~g.occ) & (g.dist >= N.R_BLOCK) & (g.top < 0.01)
print(f"grid {g.nx} x {g.ny}, navigable floor (clearance >= {N.R_BLOCK} m) {free.sum() * N.RES ** 2:.1f} m^2")
marks = []
goals = json.loads(args.goals)
if args.start:
    cur = tuple(float(v) for v in args.start.split(","))
    marks.append((cur[0], cur[1], (0, 160, 0)))
    for gl in goals:
        p = g.plan(cur[:2], tuple(gl[:2]))
        print("plan", cur[:2], "->", gl[:2], "no path" if p is None else
              f"{N.path_length(p):.2f} m {[tuple(round(v, 2) for v in q) for q in p]}")
        marks.append((gl[0], gl[1], (0, 90, 220)))
        if p:
            cur = tuple(gl[:2])
N.grid_png(g, args.out, marks, scale=3)
print("saved", args.out)
app.close()
