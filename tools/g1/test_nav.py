"""offline: plan + follow with a unicycle robot (vx, wz realised at 80 %), no physics"""
import math, sys, time
import numpy as np
from tools.g1 import nav as N

def box(cx, cy, sx, sy):
    return np.array([[cx-sx/2, cy-sy/2], [cx+sx/2, cy-sy/2], [cx+sx/2, cy+sy/2], [cx-sx/2, cy+sy/2]])

L = ([-0.3, -0.3, -0.8], [0.8, 0.3, 0.8])
def run(name, polys, start, goal_world, T=60):
    g = N.Grid.from_footprints(polys, bounds=(-2, -4, 7, 4))
    nv = N.Navigator(*L)
    pose = list(start)
    t0 = time.time()
    nv.set(tuple(pose), N.rel(tuple(pose), goal_world), g)
    tp = time.time() - t0
    minclr, t = 9.0, 0.0
    while nv.active and not nv.done and t < T:
        c = nv.step(tuple(pose), 0.04)
        vx, vy, wz = 0.8 * c
        pose[0] += (vx * math.cos(pose[2]) - vy * math.sin(pose[2])) * 0.04
        pose[1] += (vx * math.sin(pose[2]) + vy * math.cos(pose[2])) * 0.04
        pose[2] += wz * 0.04
        minclr = min(minclr, g.clearance(pose[0], pose[1]))
        t += 0.04
    e = N.rel(tuple(pose), goal_world)
    print(f"{name:14s} plan {tp*1000:5.0f} ms, {len(nv.path)} wp, path {N.path_length(nv.path):.2f} m | state {nv.state} t {t:5.1f} s "
          f"err ({math.hypot(e[0], e[1]):.3f} m, {math.degrees(e[2]):+.1f} deg) min clearance {minclr:.2f} m")

door = [box(2.0, 0.4 + 1.5, 0.1, 3.0), box(2.0, -0.4 - 1.5, 0.1, 3.0)]
run("door_aligned", door, (0, 0, 0), (4, 0, 0))
run("door_offset", door, (0, 0.5, 0), (4, 0, 0))
run("door_angled", door, (0.6, -1.0, math.radians(40)), (4, 0, 0))
run("obstacle", [box(2.0, 0, 0.6, 0.6)], (0, 0, 0), (4, 0, 0))
run("corridor_1.0", [box(2.8, 0.55, 5, 0.1), box(2.8, -0.55, 5, 0.1)], (0, 0, 0), (5, 0, 0))
run("corridor_0.6", [box(2.8, 0.35, 5, 0.1), box(2.8, -0.35, 5, 0.1)], (0, 0, 0), (5, 0, 0))
run("goal_in_wall", [box(2.0, 0, 0.6, 0.6)], (0, 0, 0), (2.0, 0, 0))
run("u_turn", [box(1.5, 0, 0.2, 2.4)], (0, 0, 0), (3, 0, math.pi))
