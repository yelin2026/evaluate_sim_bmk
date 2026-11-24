"""Offline (no simulator): can a base-fix G1 right hand (Dex1) follow the microwave handle from 0 to 95 deg?

  docker exec -u isaac-sim geniesim4 python3 <repo>/kosmo/physics/mw_reach.py [--level L0]
(plain python3 with pxr + scipy; no GPU slot needed). Writes results/mw_reach_<level>.json:
 - reach from the layout's own robot stance (the task file's robot pose)
 - the best stance found by a grid search in front of the door (used by microwave_test.py --mode gripper)
Hand pose along the arc: fingers point into the door (door normal rotated with the door), closing axis along the
door plane (horizontal), pad centre 1.5 cm proud of the handle bar centre (the fingertips clear the door).
"""
import argparse
import json
import math
import os
import sys
from pathlib import Path

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics
from scipy.spatial.transform import Rotation as Rot

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import g1_kin  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--level", default="L0")
ap.add_argument("--kosmo", default="/geniesim_assets/background/kosmo_appliances")
ap.add_argument("--dex1", default="/geniesim_assets/robot/unitree_g1/g1-29dof-dex1-base-fix-usd/g1_29dof_with_dex1_base_fix1.usd")
ap.add_argument("--out", default=os.environ.get("PHYS_OUT", str(HERE / "results")))
args = ap.parse_args()
PELVIS_Z = 0.793
MW = "/World/Objects/Microwave/Model"

st = Usd.Stage.Open(f"{args.kosmo}/tasks/open_microwave/{args.level}.usda")


def mesh_points(stage, root, rel=None):
    T_rel = np.linalg.inv(np.array(UsdGeom.Xformable(stage.GetPrimAtPath(rel)).ComputeLocalToWorldTransform(0)).T) \
        if rel else np.eye(4)
    out = []
    for p in Usd.PrimRange(stage.GetPrimAtPath(root), Usd.TraverseInstanceProxies()):
        if p.IsA(UsdGeom.Mesh):
            M = T_rel @ np.array(UsdGeom.Xformable(p).ComputeLocalToWorldTransform(0)).T
            v = np.asarray(p.GetAttribute("points").Get(), dtype=float)
            out.append((M[:3, :3] @ v.T).T + M[:3, 3])
    return np.concatenate(out)


handle = mesh_points(st, f"{MW}/Links/door/Collisions/silver_pull")
j = UsdPhysics.RevoluteJoint(st.GetPrimAtPath(f"{MW}/Joints/door_hinge"))
cab = np.array(UsdGeom.Xformable(st.GetPrimAtPath(f"{MW}/Links/cabinet")).ComputeLocalToWorldTransform(0)).T
r0 = j.GetLocalRot0Attr().Get()
Rj = Rot.from_quat([*r0.GetImaginary(), r0.GetReal()]).as_matrix()
hinge = cab[:3, :3] @ np.array(j.GetLocalPos0Attr().Get(), dtype=float) + cab[:3, 3]
axis = cab[:3, :3] @ Rj @ np.array([1.0, 0, 0])
zc = (handle[:, 2].min() + handle[:, 2].max()) / 2
mid = handle[np.abs(handle[:, 2] - zc) < 0.03]
g0 = (mid.min(0) + mid.max(0)) / 2
r = g0 - hinge
r -= axis * (r @ axis)
n_out = np.cross(axis, r)
n_out /= np.linalg.norm(n_out)      # door opening direction at 0 deg = outward normal of the door
u = r / np.linalg.norm(r)           # along the door, hinge -> handle
g0 = g0 + 0.015 * n_out             # pad centre 1.5 cm proud of the bar centre: the 5 cm pads must not touch the door (bar is 1.6 cm in front of it)
print(f"hinge {np.round(hinge, 3)} axis {np.round(axis, 3)}, handle centre {np.round(g0, 3)}, lever {np.linalg.norm(r):.3f} m, "
      f"outward {np.round(n_out, 3)}")

# pad centre in the hand_base_link frame (robot USD default pose; fingers move only along the closing axis)
rs = Usd.Stage.Open(args.dex1)
root = rs.GetDefaultPrim().GetPath()
pads = np.concatenate([mesh_points(rs, f"{root}/right_hand_Link{k}_3", rel=f"{root}/right_hand_base_link") for k in (1, 2)])
pad_off = (pads.min(0) + pads.max(0)) / 2
pad_off[0] = 0.0
print(f"pad centre in hand frame {np.round(pad_off, 4)}")

jp = g1_kin.load(rs, str(root))
RZ90 = Rot.from_euler("z", 90, degrees=True).as_matrix()


def hand_targets(theta_deg, stance, wrap=0.0):
    """world hand pose for the door at theta -> palm target in the pelvis frame.
    wrap: extra rotation of the hand about the (vertical) handle bar, deg - the pinch on a vertical bar allows it"""
    x, y, yaw = stance
    Rd = Rot.from_rotvec(axis * math.radians(theta_deg)).as_matrix()
    g = hinge + Rd @ (g0 - hinge)
    Rw = Rot.from_rotvec(axis * math.radians(wrap)).as_matrix() @ Rd
    d = -(Rw @ n_out)               # fingers into the door
    out = []
    for s in (1, -1):
        cx = s * (Rw @ u)
        Rh = np.c_[cx, d, np.cross(cx, d)]
        p = g - Rh @ pad_off
        Tw = np.eye(4)
        Tw[:3, :3], Tw[:3, 3] = Rh, p
        Tp = np.eye(4)
        Tp[:3, :3] = Rot.from_euler("z", yaw, degrees=True).as_matrix()
        Tp[:3, 3] = [x, y, PELVIS_Z]
        T = np.linalg.inv(Tp) @ Tw
        T[:3, :3] = T[:3, :3] @ RZ90  # hand_base = palm . Rz(-90)
        out.append((s, T))
    return out


THETAS = list(range(0, 105, 5))


def follow(stance, s_fixed=None, tol=(0.012, 6.0), waist=0.0):
    best = None
    for s in ((1, -1) if s_fixed is None else (s_fixed,)):
        q = None
        path = []
        for th in THETAS:
            seeds = [q] if q is not None else [dict(x, waist_yaw_joint=waist) for x in g1_kin.SEEDS]
            cands = []
            for wr in (0.0, -15.0, 15.0, -30.0, 30.0):
                T = [t for ss, t in hand_targets(th, stance, wr) if ss == s][0]
                c_ = min((g1_kin.ik(jp, T, dict(sd), iters=120) for sd in seeds), key=lambda c: c[1] + c[2] / 300)
                cands.append((c_[1] + c_[2] / 300 + abs(wr) / 3000, wr, c_))
                if c_[1] < tol[0] / 3 and c_[2] < 1.0:
                    break
            _, wr, (q2, pe, re) = min(cands, key=lambda c: c[0])
            if pe > tol[0] or re > tol[1]:
                break
            q = q2
            path.append({"theta": th, "wrap_deg": wr, "q": q2, "err_mm": round(pe * 1000, 1), "err_deg": round(re, 1)})
        if best is None or len(path) > len(best[1]):
            best = (s, path)
    return best


res = {"level": args.level, "hinge": hinge.tolist(), "axis": axis.tolist(), "handle_centre": g0.tolist(),
       "lever_m": float(np.linalg.norm(r)), "outward": n_out.tolist(), "pad_offset_hand": pad_off.tolist()}
lay = json.loads(st.GetRootLayer().customLayerData.get("layout_json") or "{}")
if lay.get("robot_xy"):
    stance = (*lay["robot_xy"], lay["robot_yaw_deg"])
    s, path = follow(stance)
    res["layout_stance"] = {"stance": stance, "max_theta_deg": path[-1]["theta"] if path else None,
                            "handle_dist_m": float(np.linalg.norm((g0 - np.array([*stance[:2], PELVIS_Z]))[:2]))}
    print(f"layout stance {stance}: reachable up to {res['layout_stance']['max_theta_deg']} deg "
          f"(handle {res['layout_stance']['handle_dist_m']:.2f} m from the pelvis)")
best = None
face = math.degrees(math.atan2(-n_out[1], -n_out[0]))
grid = [(d_, l_, y_, w_) for w_ in (0.0, 0.4) for d_ in (0.36, 0.40, 0.44) for l_ in (-0.45, -0.4, -0.35, -0.3)
        for y_ in (25.0, 10.0, 40.0, 0.0)]
for dist, lat, dyaw, waist in grid:
    c = g0 + n_out * dist + u * lat
    stance = (float(c[0]), float(c[1]), face + dyaw)
    s, path = follow(stance, waist=waist)
    reach = path[-1]["theta"] if path else -1
    score = reach - 0.01 * dist * 100
    if best is None or score > best[0]:
        best = (score, stance, s, path, dist, lat, dyaw, waist)
        print(f"  {reach} deg at dist {dist} lat {lat} yaw {dyaw} waist {waist}", flush=True)
    if reach >= THETAS[-1]:
        break
_, stance, s, path, dist, lat, dyaw, waist = best
print(f"best stance {np.round(stance, 3)} (dist {dist}, lateral {lat}, yaw offset {dyaw}): reaches {path[-1]['theta'] if path else None} deg")
res["gripper_stance"] = {"stance": list(stance), "closing_sign": s, "dist": dist, "lateral": lat, "yaw_offset": dyaw, "waist_yaw": waist,
                         "max_theta_deg": path[-1]["theta"] if path else None, "path": path}
Path(args.out).mkdir(parents=True, exist_ok=True)
p = Path(args.out) / f"mw_reach_{args.level}.json"
p.write_text(json.dumps(res, indent=1), encoding="utf-8")
print("wrote", p)
