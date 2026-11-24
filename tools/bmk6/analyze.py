"""Summarise det_study.py result files into a spread-vs-setting table (markdown).

    python3 tools/bmk6/analyze.py ~/bmk6/*.json [--ref base] > table.md

Per variant: runs, PhysX steps per run, wall time, final-pose spread (max pairwise distance
across repeats, per object and max over objects), first trajectory sample (1 s of sim time)
where repeats diverge by > 1 mm, the in-cart count per run, and the offset of the variant's
mean final pose from the reference variant (bias, e.g. render on vs off).
"""
import argparse
import itertools
import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
from bmk.kosmo_layout import BASKET_HI, BASKET_LO  # noqa: E402  (BMK 4 judge geometry, entity frame, y up)

OBJS = ["GrapeJuice", "OrangeJuice", "Cola", "ShoppingCart"]
DRINKS = OBJS[:3]


def dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a[:3], b[:3])))


def quat_angle_deg(a, b):  # wxyz
    if a[3:7] == b[3:7]:
        return 0.0
    d = abs(sum(x * y for x, y in zip(a[3:7], b[3:7])))
    return math.degrees(2 * math.acos(min(1.0, d)))


def _rot_inv(q, v):
    """rotate v by the inverse of the unit quaternion q = (w, x, y, z)."""
    w, x, y, z = q[0], -q[1], -q[2], -q[3]
    tx, ty, tz = 2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])
    return [v[0] + w * tx + (y * tz - z * ty), v[1] + w * ty + (z * tx - x * tz), v[2] + w * tz + (x * ty - y * tx)]


def in_cart(drink, cart):
    """BMK 4 rule (bmk/kosmo_layout.py BASKET_LO/HI): drink centre inside the basket box, expressed in
    the cart entity's local frame (y up)."""
    local = _rot_inv(cart[3:7], [drink[i] - cart[i] for i in range(3)])
    return all(BASKET_LO[i] <= local[i] <= BASKET_HI[i] for i in range(3))


def spread(runs, key):
    if len(runs) < 2:
        return 0.0
    return max(dist(a[key], b[key]) for a, b in itertools.combinations(runs, 2))


def rot_spread(runs, key):
    if len(runs) < 2:
        return 0.0
    return max(quat_angle_deg(a[key], b[key]) for a, b in itertools.combinations(runs, 2))


def divergence_s(runs, tol=1e-3):
    """first trajectory sample index (≈ seconds of sim time) where any repeat differs from run 0."""
    if len(runs) < 2:
        return None
    t0 = runs[0]["traj"]
    for i in range(len(t0)):
        for r in runs[1:]:
            if i >= len(r["traj"]):
                return i
            if any(dist(t0[i][o], r["traj"][i][o]) > tol for o in OBJS):
                return i + 1
    return None


def mean_pose(runs, key):
    return [sum(r[key][i] for r in runs) / len(runs) for i in range(3)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--ref", default="base")
    a = ap.parse_args()
    variants = []
    for f in a.files:
        d = json.load(open(f))
        for v in d["variants"]:
            v["file"] = f.rsplit("/", 1)[-1]
            v["ok_runs"] = [r for r in v["runs"] if r.get("final")]
            variants.append(v)
    ref = next((v for v in variants if v["name"] == a.ref and v["ok_runs"]), None)
    print("| variant | file | runs | PhysX steps/run | wall s/run | max spread mm | per-object spread mm (G/O/C/cart) "
          "| max rot spread ° | diverge after s | in-cart per run | bias vs ref mm |")
    print("|---|---|---|---|---|---|---|---|---|---|---|")
    for v in variants:
        runs = v["ok_runs"]
        if not runs:
            print(f"| {v['name']} | {v['file']} | 0/{len(v['runs'])} | | | | | | | | |")
            continue
        finals = [r["final"] for r in runs]
        per = [spread(finals, o) * 1000 for o in OBJS]
        rot = max(rot_spread(finals, o) for o in DRINKS)
        steps = sorted({r["physx_steps"] for r in runs})
        wall = sum(r["wall_s"] for r in runs) / len(runs)
        incart = [sum(in_cart(f[d], f["ShoppingCart"]) for d in DRINKS) for f in finals]
        bias = ""
        if ref is not None and v is not ref:
            bias = f"{max(dist(mean_pose(finals, o), mean_pose([r['final'] for r in ref['ok_runs']], o)) for o in OBJS) * 1000:.1f}"
        div = divergence_s(runs)
        print(f"| {v['name']} | {v['file']} | {len(runs)}/{len(v['runs'])} | {'/'.join(map(str, steps))} | {wall:.0f} "
              f"| {max(per):.3f} | {' / '.join(f'{x:.3f}' for x in per)} | {rot:.2f} | {div if div is not None else '-'} "
              f"| {','.join(map(str, incart))} | {bias} |")


if __name__ == "__main__":
    main()
