"""Walking evidence from run_episode.py result directories (states.jsonl + result.json).

  python3 tools/g1/loco_report.py out/runs_g1/<run> [...] [--every 2.0]

Per run: robot_fallen over the whole episode, minimum height ratio, base start / end, path length, max speed,
distance from the end pose to the thermos-task standing point in front of T11 and to the T11 table top,
and the runner settings (physics, rate, walking policy, foot material, manifest check). Plain python3, no Isaac.
"""
import argparse
import json
import math
from pathlib import Path

GOAL_PT = (-4.28, -6.45)                         # standing point at T11's +y end (README_loco.md)
T11_TOP = (-4.6, -3.95, -7.95, -6.8)             # x0, x1, y0, y1 of the T11 table top


def rect_dist(x, y, r=T11_TOP):
    x0, x1, y0, y1 = r
    return math.hypot(max(x0 - x, 0.0, x - x1), max(y0 - y, 0.0, y - y1))


def report(run, every):
    run = Path(run)
    rows = [json.loads(line) for line in open(run / "states.jsonl", encoding="utf-8")]
    runner = json.loads((run / "result.json").read_text(encoding="utf-8")).get("runner", {})
    base = [r["robot"]["base"] for r in rows]
    path = sum(math.hypot(base[i][0] - base[i - 1][0], base[i][1] - base[i - 1][1]) for i in range(1, len(base)))
    ps = runner.get("physics_settings")
    out = {
        "run": run.name,
        "sim_s": rows[-1]["t"],
        "robot_fallen_any": any(r.get("robot_fallen") for r in rows),
        "min_height_ratio": round(min(r["robot"]["height_ratio"] for r in rows), 3),
        "start": [round(v, 3) for v in base[0]],
        "end": [round(v, 3) for v in base[-1]],
        "drift_m": round(math.hypot(base[-1][0] - base[0][0], base[-1][1] - base[0][1]), 3),
        "path_m": round(path, 2),
        "max_speed": round(max(r["robot"]["speed"] for r in rows), 2),
        "end_to_goal_point_m": round(math.hypot(base[-1][0] - GOAL_PT[0], base[-1][1] - GOAL_PT[1]), 3),
        "end_to_T11_top_m": round(rect_dist(base[-1][0], base[-1][1]), 3),
        "physics": ps.get("device") if isinstance(ps, dict) else ps,
        "physics_hz": runner.get("physics_hz"),
        "control_hz": runner.get("control_hz"),
        "loco": (runner.get("loco") or "").split("/")[-1],
        "foot_material_prims": runner.get("foot_material_prims"),
        "manifest_ok": (runner.get("manifest") or {}).get("ok"),
        "runner_end": runner.get("end"),
    }
    print(json.dumps(out, ensure_ascii=False))
    next_t = 0.0
    for r in rows:
        if r["t"] + 1e-9 >= next_t:
            b = r["robot"]["base"]
            print(f"   t={r['t']:6.2f}  x={b[0]:+.3f} y={b[1]:+.3f} yaw={b[2]:+7.1f}  speed={r['robot']['speed']:.2f}  "
                  f"fallen={r['robot_fallen']}")
            next_t += every
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--every", type=float, default=2.0, help="trajectory print interval in seconds")
    a = ap.parse_args()
    for r in a.runs:
        report(r, a.every)
