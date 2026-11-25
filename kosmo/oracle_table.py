"""Pass table for the BMK-2 oracle runs: python3 oracle_table.py out/bmk2_oracles > summary.md"""
import glob
import json
import os
import sys
from collections import defaultdict

d = sys.argv[1]
rows = defaultdict(dict)
detail = []
for f in sorted(glob.glob(os.path.join(d, "*_L*_r*.json"))):
    short, L, r = os.path.basename(f)[:-5].split("_")
    try:
        j = json.load(open(f))
    except Exception as e:  # noqa: BLE001
        j = {"ok": False, "fail": f"bad json {e}"}
    rows[(short, L)][r] = j
    detail.append((short, L, r, j))
names = {"mw": "open_microwave", "th": "move_thermos_to_table", "or": "move_orange_to_table"}
print("| task | layout | " + " | ".join(f"run {k}" for k in (1, 2, 3)) + " | pass | key numbers |")
print("|---|---|---|---|---|---|---|")
for (short, L), runs in sorted(rows.items()):
    cells, n_ok = [], 0
    for k in ("r1", "r2", "r3"):
        j = runs.get(k)
        if j is None:
            cells.append("–")
            continue
        n_ok += bool(j.get("ok"))
        cells.append("✅" if j.get("ok") else "❌")
    j = runs.get("r1", next(iter(runs.values())))
    if short == "mw":
        doors = "/".join(str(r.get("door_end", "?")) for r in runs.values())
        key = (f"door end {doors}°, lag≤{max(r.get('door_lag_max', 0) for r in runs.values())}°, "
               f"cabinet≤{max(r.get('cabinet_disp', 0) for r in runs.values()) * 100:.1f} cm, "
               f"door–robot ≥{min(r.get('robot_door_clearance', 9) for r in runs.values()):.2f} m")
    elif short == "or":
        R = list(runs.values())
        key = (f"steps at {'/'.join(str(r.get('steps', {}).get('placed', '?')) for r in R)} s, "
               f"held {min(r.get('goal_hold_s', 0) for r in R)} s, dz {'/'.join(str(r.get('bottom_dz', '?')) for r in R)} m, "
               f"edge ≥{min(r.get('edge_dist', 0) for r in R):.2f} m, roll 2 s ≤{max((r.get('roll_2s') or 0) for r in R) * 1000:.1f} mm, "
               f"pre-grasp push ≤{max(r.get('pre_grasp_push', 0) for r in R) * 1000:.1f} mm, "
               f"others ≤{max(r.get('max_other_disp', 0) for r in R) * 100:.1f} cm, pelvis–furniture ≥{min(r.get('pelvis_furniture_min', 9) for r in R):.2f} m")
    else:
        key = (f"tilt {'/'.join(str(r.get('tilt_deg', '?')) for r in runs.values())}°, "
               f"dz {'/'.join(str(r.get('bottom_dz', '?')) for r in runs.values())} m, "
               f"others moved ≤{max(r.get('max_other_disp', 0) for r in runs.values()) * 100:.1f} cm")
    fails = sorted({r.get("fail", "") for r in runs.values() if not r.get("ok")})
    if fails:
        key += "; fail: " + " | ".join(fails)
    print(f"| {names[short]} | {L} | " + " | ".join(cells) + f" | {n_ok}/{len(runs)} | {key} |")
