"""离线回归：用运动学仿真（navigation/kinesim.py）在真实地图上跑导航测评用例，不开 Isaac Sim。

  python3 tools/nav/offline_check.py [--cases configs/nav/store_cases.json] [--map configs/nav/maps/sandbox_store] [--plot out.png]
检查规划能不能出路、外形能不能过窄道、和行人的距离、限速；Isaac Sim 里的结果见 tools/nav/run_case.py。
行人按道具配置走（运动学、不避让机器人）；带物用例按右手前伸 0.45 m 拿着 7 cm 的瓶子算外形。
"""
import argparse
import json
import math
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
from navigation.footprint import Footprint  # noqa: E402
from navigation.grid import OccupancyGrid  # noqa: E402
from navigation.arm_fk import UrdfFK, find_urdf  # noqa: E402
from navigation.kinesim import KineObstacles, Walker, run_episode  # noqa: E402
from navigation.navigator import NavParams  # noqa: E402

KOSMO_TUCK = [2.328, -1.647, -2.401, -2.299, -0.222, -0.801, 0.001, -2.328, -1.447, 1.601, -2.299, 0.222, -0.801, -0.001]
BODY = [-0.85, 1.7, -0.85, 0.0, 0.0]
_U = find_urdf()
FK = UrdfFK(_U) if _U else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cases", default=str(REPO / "configs/nav/store_cases.json"))
    ap.add_argument("--map", default="", help="缺省用用例文件里的 map，再缺省 configs/nav/maps/sandbox_store")
    ap.add_argument("--only", default="")
    ap.add_argument("--plot", default="")
    a = ap.parse_args()
    doc = json.load(open(a.cases))
    a.map = a.map or str(REPO / (doc.get("map") or "configs/nav/maps/sandbox_store"))
    grid = OccupancyGrid.load(a.map)
    params = NavParams(**doc["nav_params"]) if doc.get("nav_params") else None
    rows, tracks = [], {}
    for c in doc["cases"]:
        if a.only and c["id"] not in a.only.split(","):
            continue
        boxes = [(x["pos"][0], x["pos"][1], x["half"][0], x["half"][1], math.radians(x.get("yaw_deg", 0)))
                 for x in c.get("actors", []) if x.get("kind") == "box"]
        walkers = [Walker([tuple(p) for p in x["path"]], x.get("speed", 0.8), x.get("radius", 0.2), x.get("t0", 0.0),
                          loop=x.get("mode", "once") != "once") for x in c.get("actors", []) if x.get("kind") == "human"]
        if str(c.get("task", "")).startswith("g2m_manip_kosmo"):
            # kosmo G2m 任务：开局手臂是 kosmo 收手姿态（左手伸到 y = 0.46 m），带物时橘子在右手
            fp = Footprint.from_arm(FK, KOSMO_TUCK, BODY)
            if c.get("carry"):
                h = fp.hands["right"]
                fp.held = [(h[0], h[1], 0.08, 0.08)]
                hz = fp.links_z["right"][-1]
                fp.held_z = [(hz - 0.04, hz + 0.04)]
        elif c.get("carry"):
            fp = Footprint(hands={"right": (0.45, -0.2)}, held=[(0.47, -0.2, 0.07, 0.07)])
        else:
            fp = Footprint()
        s = c["start"]; g = c["goal"]
        log = run_episode(grid, (s[0], s[1], math.radians(s[2])), (g[0], g[1], math.radians(g[2])), fp,
                          KineObstacles(boxes=boxes, walkers=walkers), params=params, truth_grid=grid)
        st = getattr(log, "nav_stats", {})
        rows.append({"id": c["id"], "status": log.status, "reason": log.reason, "t_s": round(log.t, 1),
                     "planned_m": st.get("planned_length_m"), "hops": st.get("hops"), "waits": st.get("waits"),
                     "replans": st.get("replans"), "collisions": log.collisions, "min_clear": round(log.min_clear, 3),
                     "min_human": None if math.isinf(log.min_human) else round(log.min_human, 2),
                     "max_v": round(log.max_speed, 2)})
        print(json.dumps(rows[-1], ensure_ascii=False))
        tracks[c["id"]] = [list(p[:2]) for p in [(s[0], s[1])] + log.poses]
    if a.plot:
        tf = Path(a.plot).with_suffix(".tracks.json")
        tf.write_text(json.dumps(tracks))
        import subprocess
        subprocess.call([sys.executable, str(REPO / "tools/nav/plot.py"), a.map, a.plot, "--paths", str(tf), "--inflate", "0.368"])


if __name__ == "__main__":
    main()
