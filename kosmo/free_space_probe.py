"""Ray-cast the Kosmo scene collision from above to find free, flat spots on the surfaces.

    /isaac-sim/python.sh free_space_probe.py <scene.usda> <out.json>

For each region a grid of downward rays (2 cm) is cast; a cell is "free" when the hit height is
within 6 mm of the region's surface height (so clutter from the scan, appliances, assets = occupied).
"""
import json
import sys

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})
import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from omni.physx import get_physx_scene_query_interface  # noqa: E402
from isaacsim.core.api import SimulationContext  # noqa: E402

omni.usd.get_context().open_stage(sys.argv[1])
for _ in range(20):
    app.update()
sim = SimulationContext(physics_dt=1 / 60, stage_units_in_meters=1.0)
sim.initialize_physics()
sim.play()
sim.step(render=False)
sq = get_physx_scene_query_interface()

# name: (xmin, xmax, ymin, ymax, surface_z) - boxes from the SimReady report probe points, generous
REGIONS = {
    "wall_counter": (-3.95, -3.30, -3.70, 2.20, None),
    "island_wing": (-6.20, -4.40, -4.00, -2.60, 1.092),
    "island_sink": (-6.10, -5.20, -0.70, 3.90, 1.094),
    "T07": (-9.30, -7.60, -2.70, -1.70, 0.750),
    "T08": (-9.30, -7.60, 1.90, 3.20, 0.757),
    "T09": (-9.00, -7.90, -8.20, -6.50, 0.7385),
    "T10": (-6.90, -5.90, -8.20, -6.40, 0.733),
    "T11": (-4.80, -3.80, -8.20, -6.50, 0.723),
}
out = {}
for name, (x0, x1, y0, y1, zs) in REGIONS.items():
    xs = np.arange(x0, x1, 0.02)
    ys = np.arange(y0, y1, 0.02)
    H = np.full((len(xs), len(ys)), np.nan)
    for i, x in enumerate(xs):
        for j, y in enumerate(ys):
            hit = sq.raycast_closest((float(x), float(y), 2.6), (0.0, 0.0, -1.0), 3.0)
            if hit["hit"]:
                H[i, j] = hit["position"][2]
    if zs is None:  # most common height in the region between 0.7 and 1.2 m
        v = H[(H > 0.7) & (H < 1.2)]
        zs = float(np.median(np.round(v, 3))) if v.size else float("nan")
    free = np.abs(H - zs) < 0.006
    out[name] = {"x0": x0, "y0": y0, "step": 0.02, "z": zs, "shape": list(free.shape),
                 "free": free.astype(int).tolist(), "hits": np.nan_to_num(H, nan=-1).round(3).tolist()}
    print(name, "surface z", round(zs, 3), "free cells", int(free.sum()), "of", free.size, flush=True)
json.dump(out, open(sys.argv[2], "w"))
sim.stop()
app.close()
