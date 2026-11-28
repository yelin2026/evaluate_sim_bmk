"""离线单步看一个用例：打印每个决策周期的导航事件（规划、跳步、等待）。python3 tools/nav/debug_case.py <用例 id> [最多周期数] [用例文件]"""
import json
import math
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
from navigation.footprint import Footprint  # noqa: E402
from navigation.grid import OccupancyGrid  # noqa: E402
from navigation.kinesim import KineObstacles, KinePose, Walker  # noqa: E402
from navigation.navigator import Navigator  # noqa: E402
from navigation.sources import compose  # noqa: E402

cid = sys.argv[1]
N = int(sys.argv[2]) if len(sys.argv) > 2 else 60
CF = sys.argv[3] if len(sys.argv) > 3 else "configs/nav/store_cases.json"
doc = json.load(open(REPO / CF))
c = {x["id"]: x for x in doc["cases"]}[cid]
g = OccupancyGrid.load(REPO / (c.get("map") or doc.get("map") or "configs/nav/maps/sandbox_store"))
boxes = [(x["pos"][0], x["pos"][1], x["half"][0], x["half"][1], math.radians(x.get("yaw_deg", 0)))
         for x in c.get("actors", []) if x.get("kind") == "box"]
walkers = [Walker([tuple(p) for p in x["path"]], x.get("speed", 0.8), x.get("radius", 0.2), x.get("t0", 0.0),
                  loop=x.get("mode", "once") != "once") for x in c.get("actors", []) if x.get("kind") == "human"]
if str(c.get("task", "")).startswith("g2m_manip_kosmo"):
    from navigation.arm_fk import UrdfFK, find_urdf
    fp = Footprint.from_arm(UrdfFK(find_urdf()), [2.328, -1.647, -2.401, -2.299, -0.222, -0.801, 0.001, -2.328, -1.447, 1.601,
                                                   -2.299, 0.222, -0.801, -0.001], [-0.85, 1.7, -0.85, 0.0, 0.0])
    if c.get("carry"):
        fp.held = [(fp.hands["right"][0], fp.hands["right"][1], 0.08, 0.08)]
        fp.held_z = [(fp.links_z["right"][-1] - 0.04, fp.links_z["right"][-1] + 0.04)]
else:
    fp = Footprint(hands={"right": (0.45, -0.2)}, held=[(0.47, -0.2, 0.07, 0.07)]) if c.get("carry") else Footprint()
s, gl = c["start"], c["goal"]
loc = KinePose((s[0], s[1], math.radians(s[2])))
obs = KineObstacles(boxes=boxes, walkers=walkers)
from navigation.navigator import NavParams
nav = Navigator(g, loc, fp, obs, NavParams(**doc["nav_params"]) if doc.get("nav_params") else None, log=lambda e: print("   ", {k: (round(v, 3) if isinstance(v, float) else v) for k, v in e.items() if k != "footprint"}))
print(nav.start((gl[0], gl[1], math.radians(gl[2]))))
for k in range(N):
    r = nav.step()
    print(k, round(obs.t, 1), r.status, r.reason, r.info if r.status != "moving" else "", [round(v, 3) for v in loc.p],
          [round(w.at(obs.t)[i], 2) for w in walkers for i in (0, 1)])
    if r.status in ("arrived", "failed"):
        break
    if r.delta is not None:
        loc.p = compose(loc.p, r.delta)
    obs.t += r.steps / 30
