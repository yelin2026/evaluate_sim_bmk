"""Offline tests of tools/g1/nav.py (no Isaac, no physics): height map, planning, following with a unicycle robot
(commands realised at 80 %), map updates and movers.   PYTHONPATH=. python tools/g1/test_nav.py"""
import math
import time

import numpy as np

from tools.g1 import nav as N

L = ([-0.3, -0.3, -0.8], [0.8, 0.3, 0.8])
BOUNDS = (-2, -4, 9, 4)


def box(cx, cy, sx, sy, h=1.2, z0=0.0, pitch_deg=0.0):
    lo, hi = np.array([-sx / 2, -sy / 2, 0.0]), np.array([sx / 2, sy / 2, h])
    T = N.box_triangles(lo, hi)
    a = math.radians(pitch_deg)               # rotate about y (x axis tilted up by pitch)
    R = np.array([[math.cos(a), 0, -math.sin(a)], [0, 1, 0], [math.sin(a), 0, math.cos(a)]])
    return T @ R.T + np.array([cx, cy, z0])


def ramp(x0, length, deg, width=1.6, th=0.1):
    a = math.radians(deg)
    H = length * math.tan(a)
    T = box(0, 0, length / math.cos(a), width, th, pitch_deg=deg)
    T = T - np.array([0, 0, th])              # top surface through the origin
    T = T + np.array([x0 + length / 2, 0, H / 2])
    return T, H


def grid_of(tris, extra=None):
    S = np.concatenate([N.sample_triangles(T) for T in tris])
    return N.Grid.from_samples(S, BOUNDS)


def run(name, g, start, goal, T=60, movers=None, expect="done"):
    nv = N.Navigator(*L)
    pose = list(start)
    t, state = 0.0, {"t": 0.0}

    def remap():
        if movers is None:
            return g
        tris, xy = movers(state["t"])
        S = np.concatenate([N.sample_triangles(t_) for t_ in tris])
        g2 = N.Grid.from_samples(S, BOUNDS, dyn_xy=xy)
        return g2
    t0 = time.time()
    nv.set(tuple(pose), N.rel(tuple(pose), goal), g if movers is None else remap(), remap if movers else None)
    tp = time.time() - t0
    minclr, min_mover = 9.0, 9.0
    while nv.active and not nv.done and t < T:
        state["t"] = t
        c = nv.step(tuple(pose), 0.04)
        vx, vy, wz = 0.8 * c
        pose[0] += (vx * math.cos(pose[2]) - vy * math.sin(pose[2])) * 0.04
        pose[1] += (vx * math.sin(pose[2]) + vy * math.cos(pose[2])) * 0.04
        pose[2] += wz * 0.04
        minclr = min(minclr, nv.grid.clearance(pose[0], pose[1]))
        if movers:
            _, xy = movers(t)
            if xy is not None and len(xy):
                min_mover = min(min_mover, float(np.hypot(*(xy - pose[:2]).T).min()))
        t += 0.04
    e = N.rel(tuple(pose), goal)
    end = "done" if nv.done else nv.state
    ok = end == expect
    print(f"{'PASS' if ok else 'FAIL'} {name:16s} plan {tp * 1000:5.0f} ms {len(nv.path)} wp {N.path_length(nv.path):5.2f} m | "
          f"{end:8s} t {t:5.1f} s err {math.hypot(e[0], e[1]):.3f} m clearance {minclr:.2f} m"
          + (f" closest mover {min_mover:.2f} m" if movers else "") + (f" events {nv.events[:4]}" if nv.events else ""))
    return ok


res = []
door = [box(2.0, 0.4 + 1.5, 0.1, 3.0, 2.0), box(2.0, -0.4 - 1.5, 0.1, 3.0, 2.0)]
res.append(run("door_offset", grid_of(door), (0, 0.5, 0), (4, 0, 0)))
res.append(run("obstacle", grid_of([box(2.0, 0, 0.6, 0.6, 1.0)]), (0, 0, 0), (4, 0, 0)))
res.append(run("table", grid_of([box(2.0, 0, 1.2, 0.8, 0.75)]), (0, 0, 0), (4, 0, 0)))
res.append(run("sill_4cm", grid_of([box(1.5, 0, 0.1, 1.6, 0.04)]), (0, 0, 0), (3, 0, 0)))
r8, H8 = ramp(1.0, 3.0, 8)
plat8 = box(1.0 + 3.0 + 1.5, 0, 3.0, 1.6, H8)
g8 = grid_of([r8, plat8])
print(f"     ramp 8 deg: top at mid-ramp {g8.top[g8.cell(2.5, 0)]:.3f} m, blocked there {g8.occ[g8.cell(2.5, 0)]}, "
      f"platform {g8.top[g8.cell(5.0, 0)]:.3f} m")
res.append(run("ramp_8", g8, (0, 0, 0), (5.2, 0, 0)))
r12, H12 = ramp(1.0, 3.0, 12)
res.append(run("ramp_12", grid_of([r12, box(5.5, 0, 3.0, 1.6, H12)]), (0, 0, 0), (5.2, 0, 0), expect="no_path"))
res.append(run("corridor_0.8", grid_of([box(2.8, 0.45, 5, 0.1), box(2.8, -0.45, 5, 0.1)]), (0, 0, 0), (5, 0, 0)))


def crossing(t):                              # a person (0.5 m) crossing the path at x = 2 from y = -2.5 at 0.8 m/s
    y = -2.5 + 0.8 * max(0.0, t - 1.0)
    T = box(2.0, y, 0.5, 0.5, 1.7)
    xy = N.sample_triangles(T)[:, :2]
    return [T], xy


res.append(run("person_crossing", None, (0, 0, 0), (4, 0, 0), movers=crossing))


def parked_later(t):                          # a cart rolls into the aisle at t = 2 and stays
    x = 2.5 if t > 2.0 else 2.5
    y = 0.0 if t > 2.0 else 3.0
    T = box(x, y, 0.6, 1.0, 1.0)
    return [T, box(4.5, 1.3, 6, 0.1), box(4.5, -1.3, 6, 0.1)], None


res.append(run("cart_arrives", None, (0, 0, 0), (5, 0, 0), T=90, movers=parked_later))
g_shelf = grid_of([box(1.0, 0, 0.4, 2.0, 1.2)])   # shelf face at x = 0.8; start 0.35 m in front of it, goal behind us
res.append(run("start_at_shelf", g_shelf, (0.45, 0, 0), (-1.5, 1.0, 90)))
aisle = grid_of([box(0, 1.15, 6, 0.6, 1.2), box(0, -1.15, 6, 0.6, 1.2)])   # 1.7 m aisle, start 0.15 m off its centre
res.append(run("start_off_centre", aisle, (0, 0.17, 90), (2.5, 0, 0)))
res.append(run("arrive_facing", grid_of([box(3.0, 0, 0.4, 2.0, 1.2)]), (0, 1.0, -90), (2.45, 0, 0)))
print(f"SUMMARY {sum(res)}/{len(res)}")
