"""Isaac: clearance profile across the aisle at the BMK stand points (static map, same lattice as the runner)"""
import sys
from pathlib import Path
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import numpy as np
import omni.usd
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.g1 import nav as N
omni.usd.get_context().open_stage(sys.argv[1])
for _ in range(10): app.update()
mb = N.MapBuilder(omni.usd.get_context().get_stage(), skip_prefixes=("/World/Robot",))
g = mb.grid((-4, -4, 4, 4.5), 0.0)
for name, x, y, axis in (("bakery", -0.97, 2.7, "y"), ("drinks", 0.55, 2.7, "y"), ("checkout", 2.6, -1.3, "x"), ("daily", -1.75, -0.7, "x")):
    row = []
    for d in np.arange(-0.4, 0.41, 0.05):
        px, py = (x, y + d) if axis == "y" else (x + d, y)
        row.append(f"{d:+.2f}:{g.clearance(px, py):.2f}")
    print(name, f"stand clearance {g.clearance(x, y):.2f}", " ".join(row))
app.close()
