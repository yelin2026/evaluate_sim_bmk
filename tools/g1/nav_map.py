"""Isaac: draw the nav map of a task scene (occupancy, R_BLOCK / R_SOFT bands), plan start -> goals, save a PNG.
  /isaac-sim/python.sh tools/g1/nav_map.py <task.usda> out.png "[x,y,yaw]" "[[x,y,yaw],...]" ["[[x,y],...] robot track"]
"""
import json, math, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import numpy as np
import omni.usd
from PIL import Image, ImageDraw
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2]))
from tools.g1 import nav as N
usd, out, start, goals = sys.argv[1], sys.argv[2], json.loads(sys.argv[3]), json.loads(sys.argv[4])
track = json.loads(sys.argv[5]) if len(sys.argv) > 5 else []
omni.usd.get_context().open_stage(usd)
for _ in range(10): app.update()
stage = omni.usd.get_context().get_stage()
polys, names, pts = N.footprints_from_stage(stage, skip_prefixes=("/World/Robot",))
g = N.Grid.from_footprints(polys, points=pts, bounds=(-12, -9, 1, 6))
print("polys", len(polys), "mesh pts", len(pts), "start clearance", round(g.clearance(*start[:2]), 3))
for n, P in zip(names, polys):
    c = P.mean(0)
    if -8 < c[0] < -1.5 and -5 < c[1] < 3.5:
        print("  poly", n[-70:], np.round(P.min(0), 2).tolist(), np.round(P.max(0), 2).tolist())
S = 4
img = np.zeros((g.nx, g.ny, 3), np.uint8)
d = g.dist
img[..., :] = 255
img[d < N.R_SOFT] = (235, 235, 200)
img[d < N.R_BLOCK] = (240, 180, 120)
img[g.occ] = (60, 60, 60)
im = Image.fromarray(np.transpose(img, (1, 0, 2))[::-1]).resize((g.nx * S, g.ny * S), Image.NEAREST)
dr = ImageDraw.Draw(im)
def px(x, y):
    return ((x - g.x0) / N.RES * S, (g.ny - 1 - (y - g.y0) / N.RES) * S)
cur = start
for gl in goals:
    p = g.plan(cur[:2], gl[:2])
    print("plan", cur, "->", gl, None if p is None else [tuple(round(v, 2) for v in q) for q in p],
          None if p is None else round(N.path_length(p), 2))
    if p:
        dr.line([px(*q) for q in p], fill=(0, 90, 220), width=3)
        for q in p:
            x, y = px(*q); dr.ellipse([x - 4, y - 4, x + 4, y + 4], outline=(0, 90, 220))
    cur = gl
if track:
    dr.line([px(*q[:2]) for q in track], fill=(220, 0, 0), width=2)
x, y = px(*start[:2]); dr.ellipse([x - 6, y - 6, x + 6, y + 6], fill=(0, 160, 0))
im.save(out)
print("saved", out, im.size)
app.close()
