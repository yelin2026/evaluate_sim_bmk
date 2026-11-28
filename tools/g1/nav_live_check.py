"""Isaac: open a task scene, run physics 1 s, build the nav map as the runner does, plan, dump PNG + diagnostics"""
import json, sys
from pathlib import Path
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import numpy as np
import omni.usd
from isaacsim.core.api import SimulationContext
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.g1 import nav as N
usd, out, pts = sys.argv[1], sys.argv[2], json.loads(sys.argv[3])     # [[x, y], ...]: start, goal 1, goal 2 ...
omni.usd.get_context().open_stage(usd)
for _ in range(10): app.update()
stage = omni.usd.get_context().get_stage()
sim = SimulationContext(physics_dt=1 / 200, rendering_dt=1 / 25, stage_units_in_meters=1.0)
sim.initialize_physics(); sim.play()
for _ in range(200): sim.step(render=False)
mb = N.MapBuilder(stage, skip_prefixes=("/World/Robot",))
for prim, body, kind in mb.moving[:40]:
    print("moving", kind, str(body.GetPath())[-70:])
xs, ys = [p[0] for p in pts], [p[1] for p in pts]
b = (min(xs) - 6, min(ys) - 6, max(xs) + 6, max(ys) + 6)
g = mb.grid(b, 1.0)
marks = []
for a, c in zip(pts, pts[1:]):
    p = g.plan(tuple(a), tuple(c))
    print(f"leg {a} -> {c}: clearance {g.clearance(*a):.2f} / {g.clearance(*c):.2f}, "
          + ("NO PATH" if p is None else f"{N.path_length(p):.2f} m, {len(p)} waypoints"))
    marks += [(a[0], a[1], (0, 160, 0)), (c[0], c[1], (0, 90, 220))]
N.grid_png(g, out, marks, scale=3)
app.close()
