"""K02 orange: does it stay where it is put on the goal booth table? (move_orange_to_table/L<i>.usda, robot deactivated)

  kosmo/physics/run.sh place_test.py --level L0            # all drop cases on that layout's goal table
  kosmo/physics/run.sh place_test.py --level L0 --ang-damp 0.05 --tag asset_damping

The orange is teleported to the layout's goal point on the scanned booth table (goal_xy, top goal_z) and let go:
  rest   : 2 mm above the top, no velocity (shows the table's own slope over 10 s)
  drop3  : 3 cm above the top (fingers opened a little high)
  slide  : 1 cm above, 0.10 m/s horizontal (hand still moving when it opens), towards the nearest table edge
  fast   : 1 cm above, 0.25 m/s horizontal, towards the nearest table edge
  roll   : on the top, 0.25 m/s towards the nearest edge and already rolling (spin = v / r)
Pass per case: displacement 2 s after release < 3 cm, and the orange is still on the table top (inside the polygon
from specs/kosmo/surfaces.json, bottom within 2 cm of the top) after 10 s.
"""
import argparse
import json
import math

import numpy as np

import common as C

ap = argparse.ArgumentParser()
ap.add_argument("--level", default="L0")
ap.add_argument("--cases", default="rest,drop3,slide,fast,roll")
ap.add_argument("--ang-damp", type=float, default=None, help="override physxRigidBody:angularDamping on the orange")
ap.add_argument("--no-overrides", action="store_true")
ap.add_argument("--tag", default="")
args = ap.parse_args()

app = C.start_app()
from pxr import PhysxSchema, Usd, UsdPhysics  # noqa: E402

import importlib.util  # noqa: E402
spec = importlib.util.spec_from_file_location("layouts", C.HERE.parent / "layouts.py")
LY = importlib.util.module_from_spec(spec)
spec.loader.exec_module(LY)
L = {l["name"]: l for l in LY.MOVE_ORANGE}[args.level]
surf = json.loads((C.HERE.parent.parent / "specs/kosmo/surfaces.json").read_text(encoding="utf-8"))[L["table"]]
poly = np.asarray(surf["polygon"], dtype=float)
top_z = float(surf["top_z"])

usd = C.KOSMO / "tasks/move_orange_to_table" / f"{args.level}.usda"
stage = C.open_stage(usd, overrides=not args.no_overrides)
stage.GetPrimAtPath("/World/Robot").SetActive(False)
OR = "/World/Objects/Orange"
with Usd.EditContext(stage, stage.GetSessionLayer()):
    if args.ang_damp is not None:
        PhysxSchema.PhysxRigidBodyAPI.Apply(stage.GetPrimAtPath(OR)).CreateAngularDampingAttr(float(args.ang_damp))
C.update(3)
op = stage.GetPrimAtPath(OR)
rb = PhysxSchema.PhysxRigidBodyAPI(op)
phys = {a.GetName(): a.Get() for a in op.GetAttributes() if a.GetName().startswith(("physxRigidBody:", "physics:mass"))}
pts = C.collision_points(stage, OR, rel_to=OR)
half_lo = -float(pts[:, 2].min())  # centre above the bottom
C.log(f"{args.level}: table {L['table']} top {top_z} (layout goal_z {L['goal_z']}), goal {L['goal_xy']}; orange {phys}")


def in_poly(x, y):
    inside = False
    n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def edge_dir(x, y):
    """unit vector to the nearest table edge and the distance to it"""
    best = (1e9, None)
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        ab = b - a
        t = np.clip(((np.array([x, y]) - a) @ ab) / (ab @ ab), 0, 1)
        q = a + t * ab
        d = np.linalg.norm(q - [x, y])
        if d < best[0]:
            best = (d, (q - [x, y]) / max(d, 1e-9))
    return best


from isaacsim.core.api import SimulationContext  # noqa: E402
from isaacsim.core.prims import RigidPrim  # noqa: E402

dt = 1.0 / C.PHYSICS_HZ
sim = SimulationContext(physics_dt=dt, rendering_dt=dt, stage_units_in_meters=1.0)
sim.initialize_physics()
sim.play()
v = RigidPrim(OR)
v.initialize()
gx, gy = L["goal_xy"]
d_edge, u_edge = edge_dir(gx, gy)
C.log(f"goal is {d_edge * 100:.1f} cm from the nearest table edge (direction {np.round(u_edge, 2)})")
CASES = {"rest": (0.002, 0.0), "drop3": (0.03, 0.0), "slide": (0.01, 0.10), "fast": (0.01, 0.25), "roll": (0.002, 0.25)}
res = {}
for cname in [c for c in args.cases.split(",") if c]:
    h, sp = CASES[cname]
    p0 = np.array([gx, gy, top_z + half_lo + h])
    v.set_world_poses(positions=np.asarray([p0]), orientations=np.asarray([[1.0, 0, 0, 0]]))
    vel = np.zeros((1, 6))
    vel[0, :2] = sp * u_edge
    if cname == "roll":  # already rolling without slip: w = z x v / r
        vel[0, 3:] = np.cross([0, 0, 1.0], np.r_[sp * u_edge, 0]) / half_lo
    v.set_velocities(vel)
    tr = []
    for i in range(int(10.0 / dt)):
        sim.step(render=False)
        if i % 6 == 0:
            p, _ = v.get_world_poses()
            tr.append((i * dt + dt, np.asarray(p, dtype=float).reshape(3)))
    pts_t = np.array([p for _, p in tr])
    ts = np.array([t for t, _ in tr])
    land = p0.copy()
    land[2] = top_z + half_lo
    d2 = float(np.linalg.norm((pts_t[ts <= 2.0][-1] - land)[:2]))
    d10 = float(np.linalg.norm((pts_t[-1] - land)[:2]))
    pe = pts_t[-1]
    on = bool(in_poly(pe[0], pe[1]) and abs(pe[2] - half_lo - top_z) < 0.02)
    sp_end = float(np.linalg.norm(pts_t[-1] - pts_t[-2]) / (ts[-1] - ts[-2]))
    res[cname] = dict(drop_cm=h * 100, v0_mps=sp, disp_2s_cm=round(d2 * 100, 2), disp_10s_cm=round(d10 * 100, 2),
                      on_table_10s=on, speed_end_mps=round(sp_end, 4), pass_=bool(d2 < 0.03 and on))
    C.log(f"  {cname}: drop {h * 100:.1f} cm, v0 {sp:.2f} m/s -> moved {d2 * 100:.1f} cm by 2 s, {d10 * 100:.1f} cm by 10 s, "
          f"on table {on}, still moving {sp_end:.4f} m/s")
crit = {f"{k}_moved_lt_3cm_and_stays": {"pass": r.pop("pass_"), **r} for k, r in res.items()}
C.write_result(f"place_orange_{args.level}{('_' + args.tag) if args.tag else ''}", {
    "pass": all(c["pass"] for c in crit.values()), "criteria": crit,
    "setup": dict(level=args.level, table=L["table"], top_z=top_z, goal_xy=L["goal_xy"], goal_to_edge_cm=round(d_edge * 100, 1),
                  orange_phys={k: (float(v_) if isinstance(v_, (int, float)) else str(v_)) for k, v_ in phys.items()},
                  overrides=not args.no_overrides)})
C.close_app()
