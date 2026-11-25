"""Offline planning for the BMK-2 reference solutions (pure numpy/pxr, no simulator).

Used by oracle_open_microwave.py / oracle_move_thermos.py, and runnable alone as a feasibility report:
    python3 -I oracle_plan.py <kosmo_dir> mw|th [L0 ...]

Arm model = g1_kin (USD joint frames). On top of g1_kin.ik (arm only) this adds an IK that also moves
waist yaw + waist pitch, with a palm-orientation constraint that can leave yaw about the vertical free.
"""
import json
import math
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import g1_kin as K  # noqa: E402

PELVIS_Z = 0.793
WAIST = ["waist_yaw_joint", "waist_pitch_joint"]
ARM = K.ARM
VARS = WAIST + ARM
# soft joint ranges used by the planner (inside the USD limits; waist pitch forward = +, see probe)
SOFT = {"waist_yaw_joint": (-1.2, 1.2), "waist_pitch_joint": (0.0, 0.45)}
REST = {**K.TUCK, "waist_yaw_joint": 0.0, "waist_pitch_joint": 0.0}


def Rz(deg):
    return Rot.from_euler("z", deg, degrees=True).as_matrix()


def ik_full(jp, p_target, q0, R_target=None, yaw_free=False, vars_=VARS, iters=200, lam=0.02, w_rot=0.4,
            q_pref=None, w_pref=0.002):
    """DLS IK over waist yaw/pitch + right arm.
    R_target: palm rotation target; yaw_free -> only the palm z axis is constrained to R_target[:,2]
    (rotation about world vertical left free). q_pref: soft posture pull (null-space-like damping)."""
    q = dict(q0)
    lo = {j: max(jp[j]["lo"], SOFT.get(j, (-9, 9))[0]) for j in vars_}
    hi = {j: min(jp[j]["hi"], SOFT.get(j, (-9, 9))[1]) for j in vars_}

    def err(T):
        ep = p_target - T[:3, 3]
        if R_target is None:
            return ep
        if yaw_free:
            er = np.cross(T[:3, 2], R_target[:3, 2]) * w_rot
            return np.r_[ep, er[:2]]
        er = Rot.from_matrix(R_target @ T[:3, :3].T).as_rotvec() * w_rot
        return np.r_[ep, er]
    for _ in range(iters):
        T = K.fk(jp, q)
        e = err(T)
        if np.linalg.norm(e[:3]) < 2e-4 and np.linalg.norm(e[3:]) < 2e-3:
            break
        J = np.zeros((len(e), len(vars_)))
        for k, jn in enumerate(vars_):
            dq = dict(q)
            dq[jn] += 1e-4
            J[:, k] = (err(K.fk(jp, dq)) - e) / -1e-4
        # minimise |J dq - e|^2 + lam^2 |dq|^2 + w_pref |q + dq - q_pref|^2
        A = J.T @ J + (lam ** 2 + w_pref) * np.eye(len(vars_))
        b = J.T @ e
        if q_pref is not None:
            b += w_pref * np.array([q_pref.get(j, q[j]) - q[j] for j in vars_])
        dqv = np.linalg.solve(A, b)
        for k, jn in enumerate(vars_):
            q[jn] = float(np.clip(q[jn] + dqv[k], lo[jn], hi[jn]))
    T = K.fk(jp, q)
    e = err(T)
    return q, float(np.linalg.norm(e[:3])), T


def palm_yaw(T):
    x = T[:3, 0]
    return math.degrees(math.atan2(x[1], x[0]))


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


# ----------------------------------------------------------------------------- microwave
def mw_geometry(stage):
    """hinge point / handle point / door frame in world, from the task stage"""
    from pxr import UsdGeom
    W = lambda p: np.array(UsdGeom.Xformable(stage.GetPrimAtPath(p)).ComputeLocalToWorldTransform(0)).T  # noqa: E731
    D = W("/World/Objects/Microwave/Model/Links/door")
    cache = UsdGeom.BBoxCache(0, ["default", "render", "proxy", "guide"])
    r = cache.ComputeWorldBound(stage.GetPrimAtPath(
        "/World/Objects/Microwave/Model/Links/door/Collisions/silver_pull/Geom/mesh")).ComputeAlignedRange()
    handle = (np.array(r.GetMin()) + np.array(r.GetMax())) / 2
    hinge = D[:3, 3]  # door link origin sits on the hinge axis (joint localPos1 = 0)
    L = json.loads(stage.GetRootLayer().customLayerData["layout_json"])
    yaw = math.radians(L["microwave"]["yaw"] + 90.0)
    n = np.array([-math.cos(yaw), -math.sin(yaw), 0.0])  # door outward normal (layouts.mw_front)
    e = handle - hinge
    e[2] = 0
    e -= n * (e @ n)
    r_h = float(np.linalg.norm(e))
    e /= r_h
    out = float((handle - hinge) @ n)
    def aabb(p):
        rr = cache.ComputeWorldBound(stage.GetPrimAtPath(p)).ComputeAlignedRange()
        return np.array(rr.GetMin()), np.array(rr.GetMax())
    cab = aabb("/World/Objects/Microwave/Model/Links/cabinet")
    dlo, dhi = aabb("/World/Objects/Microwave/Model/Links/door")
    return dict(hinge=hinge, handle=handle, n=n, e=e, r=r_h, out=out, handle_z=float(handle[2]),
                layout=L, door_T=D, cab_box=cab, door_z=(float(dlo[2]), float(dhi[2])))


def mw_handle_at(g, th_deg):
    """handle centre and door 'outward normal' when the door is open by th"""
    t = math.radians(th_deg)
    e_t = math.cos(t) * g["e"] + math.sin(t) * g["n"]   # hinge -> handle direction
    n_t = -math.sin(t) * g["e"] + math.cos(t) * g["n"]  # door outward normal
    p = g["hinge"] + g["r"] * e_t + g["out"] * n_t
    p[2] = g["handle_z"]
    return p, e_t, n_t


# grasp: palm frame fingers +X, palm normal +Y (g1_kin convention). Palm flat on the door bar from the front,
# fingers pointing UP along the bar (Dex3 finger links reach ~12 cm past the palm origin; a hook grasp from the
# free edge slid the fingers round the door edge, pried the door and pushed the control panel).
MW_PALM_OUT = 0.10    # palm origin in front of the bar centre: the Dex3 thumb sticks out ~5 cm towards the door
# (0.065 still touched the bar and pushed the microwave ~3 cm on the approach; the grasp needs no contact)
MW_PALM_DZ = -0.05    # palm origin below the bar centre (fingers run up the bar)
MW_PRE = 0.08         # pre-grasp: palm backed off along the door normal


MW_TILT = 45.0        # fingers in the door plane, tilted from vertical towards the hinge (reachable all along)


def mw_palm_target(g, th_deg, back=0.0, yaw_off=0.0, tilt=MW_TILT):
    """palm flat on the bar, facing the door. yaw_off = roll of the hand about its finger axis (keeps the
    fingers in the door plane; a roll about the world vertical swung horizontal fingers into the door)"""
    p, e_t, n_t = mw_handle_at(g, th_deg)
    t = math.radians(tilt)
    fx = math.cos(t) * np.array([0.0, 0.0, 1.0]) - math.sin(t) * e_t   # fingers up / towards the hinge
    fy = -n_t                                                           # palm faces the door
    R = Rot.from_rotvec(fx * math.radians(yaw_off)).as_matrix() @ np.stack([fx, fy, np.cross(fx, fy)], 1)
    P = p + n_t * (MW_PALM_OUT + back) + np.array([0, 0, MW_PALM_DZ])
    return P, R


def mw_doorline_dist(g, th_deg, pt):
    """2D distance from a point to the door slab segment (hinge -> free end, 0.345 m)"""
    _, e_t, _ = mw_handle_at(g, th_deg)
    a, b = g["hinge"][:2], (g["hinge"] + 0.345 * e_t)[:2]
    t = np.clip((pt[:2] - a) @ (b - a) / ((b - a) @ (b - a)), 0, 1)
    return float(np.linalg.norm(pt[:2] - (a + t * (b - a))))


def mw_frame(g, d, s):
    base = g["hinge"] + d * g["n"] + s * g["e"]
    base[2] = PELVIS_Z
    ryaw = math.degrees(math.atan2(-g["n"][1], -g["n"][0]))
    Tb = np.eye(4)
    Tb[:3, :3] = Rz(ryaw)
    Tb[:3, 3] = base
    return base, ryaw, np.linalg.inv(Tb)


YAW_OFFS = list(range(-30, 31, 15))


def mw_plan_stance(jp, g, d, s, th_list, verbose=False, max_off=60, tilt=MW_TILT, q_init=None, off_init=0):
    """pelvis at hinge + d*n + s*e facing the door; IK along the arc with the palm yaw allowed to deviate
    from the door-following grasp by up to max_off deg (hand rolling about the bar).
    Returns base, robot yaw, [(th, q, res, yaw_off, T)]"""
    base, ryaw, Wi = mw_frame(g, d, s)
    out = []
    q = dict(q_init) if q_init else {**REST, **K.SEEDS[1]}
    prev_off = off_init
    first = q_init is None
    step = float(th_list[1] - th_list[0]) if len(th_list) > 1 else 3.0
    max_jump = 0.15 + 0.04 * step  # rad per keyframe (3 deg: 0.27, 10 deg coarse screen: 0.55)
    for th in th_list:
        cands = []
        for off in YAW_OFFS:
            if abs(off) > max_off:
                continue
            P, R = mw_palm_target(g, th, yaw_off=off, tilt=tilt)
            pl = Wi[:3, :3] @ P + Wi[:3, 3]
            Rl = Wi[:3, :3] @ R
            for seed in (q, {**REST, **K.SEEDS[1]}, {**REST, **K.SEEDS[1], "waist_yaw_joint": 0.5}):
                qq, res, T = ik_full(jp, pl, seed, Rl, iters=120)
                if res < 0.004:
                    break
            jump = sum(abs(qq[j] - q[j]) for j in VARS)
            # an IK branch switch between neighbouring keyframes makes the executed joint interpolation
            # sweep the hand through the door: treat it like an unreachable pose
            bad = res > 0.004 or (not first and max(abs(qq[j] - q[j]) for j in VARS) > max_jump)
            cands.append((bad, abs(off - prev_off) / 15 + jump, off, qq, res, T))
        cands.sort(key=lambda c: (c[0], c[1]))
        bad, _, off, q, res, T = cands[0]
        if bad:
            res = max(res, 0.05)  # report as unreachable
        first = False
        prev_off = off
        out.append((th, dict(q), res, off, T))
        if verbose:
            print(f"   th {th:5.1f} res {res:.4f} yaw_off {off:4d} waist y/p {math.degrees(q['waist_yaw_joint']):6.1f}"
                  f" {math.degrees(q['waist_pitch_joint']):5.1f} palm(pelvis) {T[:3, 3].round(3)}")
    return base, ryaw, out


MW_STANCES = [(0.55, 0.25), (0.50, 0.25), (0.50, 0.35), (0.55, 0.35), (0.45, 0.30), (0.50, 0.30),
              (0.60, 0.30), (0.60, 0.25), (0.60, 0.35), (0.65, 0.30)]
MW_TILTS = [45.0, 70.0, 90.0]
MW_CLEAR = 0.24  # pelvis axis to door slab, 2D


def _ik_local(jp, Wi, P, R, q):
    return ik_full(jp, Wi[:3, :3] @ P + Wi[:3, 3], q, Wi[:3, :3] @ R, iters=150)


def _arc_ok(g, base, out):
    return not [th for th, q, r, off, T in out if r > 0.005 or mw_doorline_dist(g, th, base) < MW_CLEAR]


MW_FAR = 0.25        # reach first to a point this far in front of the bar, then approach in a straight line
MW_ARM_CLEAR = 0.08  # arm (upper-arm mid, elbow, forearm mid, wrist) to the door slab
MW_BOX_MARGIN = 0.012


def _door_seg_dist(g, th, p):
    if not (g["door_z"][0] - 0.05 < p[2] < g["door_z"][1] + 0.05):
        return 9.0
    return mw_doorline_dist(g, th, p)


def arm_points(jp, Tb, q):
    """upper-arm mid, elbow, forearm mid, wrist (world) - the parts that can touch the swinging door"""
    T = np.eye(4)
    out = {}
    for jn in K.CHAIN:
        Rr = np.eye(4)
        Rr[:3, :3] = Rot.from_rotvec(jp[jn]["axis"] * q.get(jn, 0.0)).as_matrix()
        T = T @ jp[jn]["T0"] @ Rr
        out[jn] = (Tb @ T)[:3, 3]
    sh, el, wr = out["right_shoulder_pitch_joint"], out["right_elbow_joint"], out["right_wrist_roll_joint"]
    return [(sh + el) / 2, el, (el + wr) / 2, wr]


def mw_sweep(jp, Tb, g, qs, th, sub=4, arm_only_door=True):
    """first collision along the executed joint interpolation: any hand point inside the cabinet box,
    elbow/wrist closer than MW_ARM_CLEAR to the door slab at angle th. Returns (what, point) or None"""
    lo, hi = g["cab_box"][0] - MW_BOX_MARGIN, g["cab_box"][1] + MW_BOX_MARGIN
    for qa, qb in zip(qs[:-1], qs[1:]):
        for k in range(sub + 1):
            q = {j: qa[j] + (qb[j] - qa[j]) * k / sub for j in qb}
            pts = hand_points(jp, Tb, q)   # wrist side, palm, mid finger, fingertip, elbow
            for p in pts:
                if np.all(p > lo) and np.all(p < hi):
                    return ("cabinet", p.round(3).tolist())
                c = (g["cab_box"][0] + g["cab_box"][1]) / 2
                v = p - c
                half = (g["cab_box"][1] - g["cab_box"][0]) / 2
                a_n, a_e = float(v @ g["n"]), float(v @ g["e"])
                h_n, h_e = float(abs(half @ g["n"])), float(abs(half @ g["e"]))
                # surface under the microwave: 30 cm to the sides/back, only 5 cm out in front of the door
                near = -h_n - 0.30 < a_n < h_n + 0.05 and abs(a_e) < h_e + 0.30
                if near and p[2] < g["cab_box"][0][2] + 0.02:   # the counter / table under the microwave
                    return ("table", p.round(3).tolist())
            for p in arm_points(jp, Tb, q):
                if _door_seg_dist(g, th, p) < MW_ARM_CLEAR:
                    return ("door", p.round(3).tolist())
    return None


def mw_plan(jp, g, target=70.0, step=3.0, stances=MW_STANCES, tilts=MW_TILTS, verbose=False):
    """first (tilt, stance) whose whole motion is reachable and collision-checked offline:
    tuck -> far point (MW_FAR in front of the bar) -> straight approach -> arc 0..target (every 3 deg) ->
    retreat straight out of the door and down. Returns dict(d, s, tilt, base, yaw, Wi, q_far, approach,
    arc=[(deg, q)], offs, retreat, max_res) or None"""
    ths = list(np.arange(0.0, target + 1e-6, step))
    coarse = list(np.arange(0.0, target + 1e-6, 10.0))
    for tilt in tilts:
        for d, s in stances:
            base, ryaw, out = mw_plan_stance(jp, g, d, s, coarse, tilt=tilt)
            if not _arc_ok(g, base, out):
                continue
            _, _, Wi = mw_frame(g, d, s)
            Tb = np.linalg.inv(Wi)
            off0, q0 = out[0][3], out[0][1]
            P_far, R0 = mw_palm_target(g, 0.0, back=MW_FAR, yaw_off=off0, tilt=tilt)
            P_g, _ = mw_palm_target(g, 0.0, yaw_off=off0, tilt=tilt)
            q_far, r_far, _ = _ik_local(jp, Wi, P_far, R0, q0)
            approach, q, r_app = [], dict(q_far), 0.0
            for P, R in lerp_targets((P_far, R0), (P_g, R0), 0.02):
                q, r, _ = _ik_local(jp, Wi, P, R, q)
                approach.append(dict(q))
                r_app = max(r_app, r)
            base, ryaw, out = mw_plan_stance(jp, g, d, s, ths, tilt=tilt, q_init=approach[-1], off_init=off0)
            if not _arc_ok(g, base, out) or max(r_far, r_app) > 0.005:
                continue
            plan = dict(d=d, s=s, tilt=tilt, base=base, yaw=ryaw, Wi=Wi, q_far=q_far, approach=approach,
                        arc=[(float(th), q) for th, q, *_ in out], offs=[o[3] for o in out])
            hit = mw_sweep(jp, Tb, g, [dict(REST), q_far] + approach, 0.0)
            if hit is None:
                for (th_a, qa), (th_b, qb) in zip(plan["arc"][:-1], plan["arc"][1:]):
                    hit = mw_sweep(jp, Tb, g, [qa, qb], th_b)
                    if hit:
                        hit = (f"arc {th_b:.0f}",) + hit
                        break
            if hit is None:  # retreat: first variant that is clear (with the tuck if possible)
                hit = ("retreat", "no clear variant")
                for tuck in (True, False):
                    for back, down in MW_RETREATS:  # (out, along)
                        rq = mw_retreat(jp, g, plan, out[-1][1], back, down)
                        seq = [out[-1][1]] + rq + ([dict(REST)] if tuck else [])
                        if mw_sweep(jp, Tb, g, seq, ths[-1]) is None:
                            plan.update(retreat=rq, tuck_after=tuck, retreat_bd=(back, down))
                            hit = None
                            break
                    if hit is None:
                        break
            if verbose:
                print(f"   tilt {tilt} stance ({d}, {s}): hit {hit}", flush=True)
            if hit:
                continue
            plan["max_res"] = max([o[2] for o in out] + [r_far, r_app])
            return plan
    return None


MW_RETREATS = [(0.03, 0.12), (0.03, 0.20), (0.06, 0.15), (0.02, 0.28)]


def mw_retreat(jp, g, plan, q_now, out=0.03, along=0.12):
    """after releasing at the last arc angle. The arm wraps round the door's free edge (hand on the outer
    face, elbow on the robot side), so a straight pull-out drags the elbow into the slab: lift the palm off
    the face by `out`, then slide it past the free edge along the door (towards the robot) by `along`."""
    th, off, Wi, tilt = plan["arc"][-1][0], plan["offs"][-1], plan["Wi"], plan.get("tilt", MW_TILT)
    _, e_t, n_t = mw_handle_at(g, th)
    P0, R = mw_palm_target(g, th, yaw_off=off, tilt=tilt)
    P1 = P0 + n_t * out
    P2 = P1 + e_t * along
    qs, q = [], dict(q_now)
    for P, RR in lerp_targets((P0, R), (P1, R), 0.015) + lerp_targets((P1, R), (P2, R), 0.02):
        q, r, _ = _ik_local(jp, Wi, P, RR, q)
        qs.append(dict(q))
    return qs


def mw_report(kosmo, names):
    from pxr import Usd
    for name in names:
        path = f"{kosmo}/tasks/open_microwave/{name}.usda"
        stage = Usd.Stage.Open(path)
        jp = K.load(stage)
        g = mw_geometry(stage)
        L = g["layout"]
        rb = np.array([*L["robot_xy"], 0.0]) - g["hinge"]
        print(f"== {name}: r={g['r']:.3f} out={g['out']:.3f} handle_z={g['handle_z']:.3f} "
              f"layout stance d={rb @ g['n']:.3f} s={rb @ g['e']:.3f}")
        best = None
        for d in np.arange(0.50, 0.66, 0.05):
            for s in np.arange(0.20, 0.41, 0.05):
                base, _, out = mw_plan_stance(jp, g, d, s, list(range(0, 91, 10)))
                ok_th = 0
                for th, q, res, yd, T in out:
                    clear = mw_doorline_dist(g, th, base)
                    if res > 0.005 or clear < 0.24:
                        break
                    ok_th = th
                key = (ok_th, -abs(d - 0.55))
                if best is None or key > best[0]:
                    best = (key, d, s)
                print(f"   d {d:.2f} s {s:.2f}: ok up to {ok_th}")
        print(f"  best stance d={best[1]:.2f} s={best[2]:.2f} reaches {best[0][0]} deg")


# ----------------------------------------------------------------------------- thermos
KETTLES = ("KettleFrontLeft", "KettleFrontRight", "KettleRearLeft", "KettleRearRight")
# table tops from the scene collision (points within 6 mm of the top height), world xy
TABLE_RECT = {"T07": (-9.284, -7.847, -2.698, -1.815), "T08": (-9.248, -7.810, 2.238, 2.962),
              "T09": (-8.820, -8.114, -8.069, -6.755), "T10": (-6.795, -6.090, -8.038, -6.630),
              "T11": (-4.646, -3.953, -8.038, -6.741)}
# open end of each booth table: wall booths (T09-11) from +y, free-standing booths (T07/08) from +x
TABLE_OPEN = {"T07": "+x", "T08": "+x", "T09": "+y", "T10": "+y", "T11": "+y"}
COUNTER_FRONT_X = -3.85     # wall counter front edge
TH_R = 0.077                # thermos body radius
GRASP_H = 0.085             # palm height above the thermos bottom (below the handle, which starts at +0.11)
G_TH = np.array([0.045, 0.135, 0.0])  # body axis in the palm frame (fingers +X, palm normal +Y);
# the Dex3 thumb sticks out ~5 cm on the palm side: 0.100/0.115 pushed the thermos 6-9 cm before the attach
PRE_BACK = 0.08             # pre-grasp: palm backed off along -palm normal


def th_geometry(stage):
    from pxr import UsdGeom
    L = json.loads(stage.GetRootLayer().customLayerData["layout_json"])
    cache = UsdGeom.BBoxCache(0, ["default", "render", "proxy", "guide"])
    ks = {}
    for k in KETTLES:
        base = f"/World/Objects/{k}/Model/Links/vessel"
        T = np.array(UsdGeom.Xformable(stage.GetPrimAtPath(base)).ComputeLocalToWorldTransform(0)).T
        r = cache.ComputeWorldBound(stage.GetPrimAtPath(base + "/Collisions/shell_and_pour_lip/Geom/mesh")).ComputeAlignedRange()
        h = cache.ComputeWorldBound(stage.GetPrimAtPath(base + "/Collisions/fixed_handle/Geom/mesh")).ComputeAlignedRange()
        c = (np.array(r.GetMin()) + np.array(r.GetMax())) / 2
        ks[k] = dict(T=T, bottom=float(T[2, 3]), axis=np.array([c[0], c[1]]),
                     handle=(np.array(h.GetMin()) + np.array(h.GetMax())) / 2, handle_zmin=float(h.GetMin()[2]))
    mw = cache.ComputeWorldBound(stage.GetPrimAtPath("/World/Objects/Microwave")).ComputeAlignedRange()
    return dict(layout=L, kettles=ks, target=L["thermos"], mw_box=(np.array(mw.GetMin()), np.array(mw.GetMax())))


def base_T(xy, yaw_deg):
    T = np.eye(4)
    T[:3, :3] = Rz(yaw_deg)
    T[:3, 3] = [xy[0], xy[1], PELVIS_Z]
    return T


def to_local(Tb, P, R):
    Wi = np.linalg.inv(Tb)
    return Wi[:3, :3] @ P + Wi[:3, 3], Wi[:3, :3] @ R


def solve_chain(jp, Tb, targets, q0):
    """targets: list of (P_world, R_world). IK chained (warm start). Returns qs, max residual"""
    qs, worst, q = [], 0.0, dict(q0)
    for P, R in targets:
        pl, Rl = to_local(Tb, P, R)
        best = None
        for seed in (q, {**q0}, {**REST, **K.SEEDS[1], "waist_pitch_joint": 0.2}):
            qq, res, _ = ik_full(jp, pl, seed, Rl, iters=150)
            if best is None or res < best[1]:
                best = (qq, res)
            if res < 0.002:
                break
        q = best[0]
        qs.append(dict(q))
        worst = max(worst, best[1])
    return qs, worst


def th_grasp_targets(axis_xy, bottom, yaw_world):
    """keyframes: home_up (raised over the counter edge, not over the kettles), pre_high (above the
    neighbouring kettles' tops), pre, grasp, lift (thermos above the neighbours), back (pulled straight back)"""
    R = Rz(yaw_world)
    c = np.array([axis_xy[0], axis_xy[1], bottom + GRASP_H])
    P = c - R @ G_TH
    pre = P - R[:, 1] * PRE_BACK
    pre_high = pre + [0, 0, 0.26]
    home_up = np.array([COUNTER_FRONT_X - 0.05, pre_high[1], pre_high[2]])
    lift = P + [0, 0, 0.30]
    back = lift + [-0.20, 0, 0]
    return R, [(home_up, R), (pre_high, R), (pre, R), (P, R), (lift, R), (back, R)]


def lerp_targets(a, b, step=0.025):
    n = max(1, int(np.ceil(np.linalg.norm(b[0] - a[0]) / step)))
    return [(a[0] + (b[0] - a[0]) * k / n, b[1]) for k in range(1, n + 1)]


def elbow_T(jp, q):
    T = np.eye(4)
    for jn in K.CHAIN[:7]:
        Rr = np.eye(4)
        Rr[:3, :3] = Rot.from_rotvec(jp[jn]["axis"] * q.get(jn, 0.0)).as_matrix()
        T = T @ jp[jn]["T0"] @ Rr
    return T


def hand_points(jp, Tb, q):
    """palm, mid-finger, fingertip, wrist and elbow points in world"""
    T = Tb @ K.fk(jp, q)
    pts = [(T @ np.r_[x, 0, 0, 1])[:3] for x in (-0.05, 0.0, 0.07, 0.15)]
    pts.append((Tb @ elbow_T(jp, q))[:3, 3])
    return pts


def sweep_hits(jp, Tb, qs, obstacles, sub=4, boxes=()):
    """obstacles: list of (axis_xy, radius, z_top) vertical cylinders; boxes: list of (lo, hi) AABBs.
    Checks the joint-linear interpolation between consecutive keyframes (what the sim executes).
    Returns the first hit or None"""
    for qa, qb in zip(qs[:-1], qs[1:]):
        for k in range(sub + 1):
            q = {j: qa[j] + (qb[j] - qa[j]) * k / sub for j in qb}
            for p in hand_points(jp, Tb, q):
                for ax, r, ztop in obstacles:
                    if p[2] < ztop + 0.02 and np.linalg.norm(p[:2] - ax) < r + 0.025:
                        return (p.round(3).tolist(), list(np.round(ax, 3)))
                for lo, hi in boxes:
                    if np.all(p > lo - 0.03) and np.all(p < hi + 0.03):
                        return (p.round(3).tolist(), "box")
    return None


def th_clear(g, P_list, R):
    """min horizontal clearance of the hand (palm point + fingertip point) to the other kettles' bodies"""
    worst = 9.0
    for k, kk in g["kettles"].items():
        if k == g["target"]:
            continue
        for P in P_list:
            for pt in (P, P + R[:, 0] * 0.08):
                worst = min(worst, float(np.linalg.norm(pt[:2] - kk["axis"])) - TH_R)
    return worst


def th_obstacles(g):
    """other kettles (body cylinders) + the target's own handle (it sticks out ~6 cm; the hand caught it on the
    way down in L4 and tipped the thermos over). The microwave is a box: see th_boxes"""
    obs = [(kk["axis"], TH_R, kk["bottom"] + 0.29) for k, kk in g["kettles"].items() if k != g["target"]]
    t = g["kettles"][g["target"]]
    obs.append((t["handle"][:2], 0.035, t["bottom"] + 0.29))
    return obs


def th_boxes(g):
    return [g["mw_box"]]


def th_dense_paths(jp, Tb, tg):
    """IK along straight palm lines: in = home_up -> pre_high -> pre -> grasp, out = grasp -> lift -> back"""
    home_up, pre_high, pre, P, lift, back = tg
    q_home, r0 = solve_chain(jp, Tb, [home_up], {**REST, **K.SEEDS[1]})
    seq_in = lerp_targets(home_up, pre_high) + lerp_targets(pre_high, pre) + lerp_targets(pre, P, 0.015)
    qs_in, r1 = solve_chain(jp, Tb, seq_in, q_home[0])
    seq_out = lerp_targets(P, lift) + lerp_targets(lift, back)
    qs_out, r2 = solve_chain(jp, Tb, seq_out, qs_in[-1])
    return q_home[0], qs_in, qs_out, max(r0, r1, r2)


def th_plan_grasp(jp, g, verbose=False):
    kk = g["kettles"][g["target"]]
    ax, bottom = kk["axis"], kk["bottom"]
    obst = th_obstacles(g)
    cands = []
    for bx in (-4.06, -4.02, -3.98):
        for dy in (-0.20, -0.15, -0.10, -0.05, 0.0, 0.05, 0.10, 0.15, 0.20, 0.25):
            Tb = base_T((bx, ax[1] + dy), 0.0)
            for yaw in range(-100, 61, 10):
                R, tg = th_grasp_targets(ax, bottom, yaw)
                clear = th_clear(g, [t[0] for t in tg[2:4]], R)
                if clear < 0.035:
                    continue
                qs, res = solve_chain(jp, Tb, tg[1:4], {**REST, **K.SEEDS[1]})  # quick screen
                if res > 0.006:
                    continue
                cands.append((res + max(0.0, 0.06 - clear) + 0.02 * abs(bx + 4.02), (bx, ax[1] + dy), yaw, clear))
    cands.sort(key=lambda c: c[0])
    for score, base, yaw, clear in cands[:40]:
        Tb = base_T(base, 0.0)
        R, tg = th_grasp_targets(ax, bottom, yaw)
        q_home, qs_in, qs_out, res = th_dense_paths(jp, Tb, tg)
        if res > 0.006:
            continue
        # the approach must miss the target's handle too; the final grasp (below the handle, on the body)
        # is checked against the other obstacles only
        hit = (sweep_hits(jp, Tb, [dict(REST), q_home] + qs_in[:-3], obst, boxes=th_boxes(g))
               or sweep_hits(jp, Tb, qs_in[-4:], obst[:-1], boxes=th_boxes(g))
               or sweep_hits(jp, Tb, qs_out, obst[:-1], boxes=th_boxes(g)))
        if verbose:
            print(f"   cand base {np.round(base, 2)} yaw {yaw} res {res:.4f} hit {hit}")
        if hit is None:
            return dict(base=list(base), yaw=yaw, clear=clear, res=res, q_home=q_home, path_in=qs_in, path_out=qs_out,
                            palm=tg[3][0].tolist())
    return None


def table_stand(table, depth=0.15, standoff=0.25, lat=0.0):
    """robot stand pose and place point at the open end of a booth table.
    depth: body axis distance inside the table edge; lat: place point offset to the robot's right"""
    x0, x1, y0, y1 = TABLE_RECT[table]
    if TABLE_OPEN[table] == "+y":
        cx = (x0 + x1) / 2
        place = np.array([cx - lat, y1 - depth])   # robot faces -y: its right is -x
        stand = np.array([cx, y1 + standoff])
        yaw = -90.0
    else:
        cy = (y0 + y1) / 2
        place = np.array([x1 - depth, cy + lat])   # robot faces -x: its right is +y
        stand = np.array([x1 + standoff, cy])
        yaw = 180.0
    return stand, yaw, place


def th_place_targets(place_xy, table_z, yaw_world):
    R = Rz(yaw_world)
    c = np.array([place_xy[0], place_xy[1], table_z + 0.004 + GRASP_H])
    P = c - R @ G_TH
    above = P + [0, 0, 0.10]
    retreat = P - R[:, 1] * PRE_BACK
    retreat_up = retreat + [0, 0, 0.10]
    return [(above, R), (P, R), (retreat, R), (retreat_up, R)]


def th_plan_place(jp, table, table_z, verbose=False):
    best = None
    for standoff in (0.22, 0.27, 0.32):
        for depth in (0.12, 0.16, 0.20):
            for lat in (0.0, 0.08, 0.16, 0.22):
                stand, ryaw, place = table_stand(table, depth, standoff, lat)
                Tb = base_T(stand, ryaw)
                for yrel in range(-90, 31, 15):
                    tg = th_place_targets(place, table_z, ryaw + yrel)
                    qs, res = solve_chain(jp, Tb, tg, {**REST, **K.SEEDS[1]})
                    score = res + 0.01 * abs(standoff - 0.27)
                    if best is None or score < best[0]:
                        best = (score, stand, ryaw, place, yrel, qs, res, dict(standoff=standoff, depth=depth, lat=lat))
                    if verbose:
                        print(f"   standoff {standoff} depth {depth} lat {lat} yrel {yrel}: res {res:.4f}")
    return best


def th_carry_q(jp):
    """carry pose: held thermos in front of the right hip, bottom ~0.95 m, upright"""
    Tb = base_T((0, 0), 0.0)
    R = Rz(-30)
    c = np.array([0.30, -0.12, PELVIS_Z + 0.16 + GRASP_H])
    P = c - R @ G_TH
    qs, res = solve_chain(jp, Tb, [(P, R)], {**REST, **K.SEEDS[1]})
    return qs[0], res


AISLE_X = -4.20      # walking line in the counter aisle (counter front -3.85, island wing -4.60)
SOUTH_Y = -4.70      # cross-corridor south of the island
WEST_X = -7.05       # aisle in front of the free-standing booths (T07/T08), island west side -6.25


def th_route(table, stand):
    """waypoints (after backing off the counter onto AISLE_X) to the table stand point"""
    sx, sy = float(stand[0]), float(stand[1])
    if table == "T11":
        return [(AISLE_X, -6.0), (sx, -6.0), (sx, sy)]
    if table in ("T10", "T09"):
        return [(AISLE_X, -5.30), (sx, -5.30), (sx, sy)]
    return [(AISLE_X, SOUTH_Y), (WEST_X, SOUTH_Y), (WEST_X, sy), (sx, sy)]


def th_plan(jp, g):
    L = g["layout"]
    gb = th_plan_grasp(jp, g)
    if gb is None:
        return None, "no reachable grasp with a collision-free hand path"
    pb = th_plan_place(jp, L["table"], L["goal_z"])
    if pb[6] > 0.006:
        return None, f"place IK residual {pb[6]:.3f} m"
    qc, rc = th_carry_q(jp)
    _, stand, ryaw, place, yrel, qp, rp, prm = pb
    plan = dict(grasp_base=gb["base"], grasp_yaw=gb["yaw"], grasp_res=gb["res"], grasp_clear=gb["clear"],
                palm_grasp=gb["palm"], q_home=gb["q_home"], path_in=gb["path_in"], path_out=gb["path_out"], q_carry=qc,
                stand=[float(stand[0]), float(stand[1])], stand_yaw=ryaw, place_xy=[float(place[0]), float(place[1])],
                place_yrel=yrel, place_res=rp, place_prm=prm,
                q_place=dict(zip(("above", "place", "retreat", "retreat_up"), qp)),
                route=[list(map(float, p)) for p in th_route(L["table"], stand)])
    return plan, ""


# ====================================================================== move_orange_to_table (K02 0.2.0)
# The orange (7.4 x 7.4 x 6.4 cm, origin at its centre) sits on the wall counter in front of the kettles.
# Grasp from above: palm facing down, the orange under the palm between the open fingers and the thumb, so the
# hand comes straight down past nothing and leaves straight up after placing (a ball pushed sideways rolls).
OR_HALF = 0.0325                        # centre to bottom
G_OR = np.array([0.10, 0.115, 0.0])     # orange centre in the palm frame (fingers +X, palm normal +Y): under the
                                        # middle of the fingers. The thumb hangs ~10 cm below the heel of the palm:
                                        # with the orange at x=0.05 it pushed the orange sideways on the way down
OR_PRE_UP = 0.15                        # pre-grasp: straight above
OR_LIFT = 0.20
FURN_MIN = 0.12                         # pelvis to furniture polygons (K02 robot_hit_furniture: 0.10)


def R_down(yaw_world):
    """palm normal down, fingers horizontal at yaw_world"""
    c, s = math.cos(math.radians(yaw_world)), math.sin(math.radians(yaw_world))
    return np.array([[c, 0.0, -s], [s, 0.0, c], [0.0, -1.0, 0.0]])


def or_geometry(stage, usda):
    from pxr import UsdGeom
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    from bmk.kosmo_layout import bindings_for_usda
    g = th_geometry_kettles(stage)
    T = np.array(UsdGeom.Xformable(stage.GetPrimAtPath("/World/Objects/Orange")).ComputeLocalToWorldTransform(0)).T
    g.update(orange=T[:3, 3].copy(), geo=bindings_for_usda(usda)["bindings"]["geo"])
    return g


def th_geometry_kettles(stage):
    from pxr import UsdGeom
    L = json.loads(stage.GetRootLayer().customLayerData["layout_json"])
    cache = UsdGeom.BBoxCache(0, ["default", "render", "proxy", "guide"])
    ks = {}
    for k in KETTLES:
        base = f"/World/Objects/{k}/Model/Links/vessel"
        T = np.array(UsdGeom.Xformable(stage.GetPrimAtPath(base)).ComputeLocalToWorldTransform(0)).T
        r = cache.ComputeWorldBound(stage.GetPrimAtPath(base + "/Collisions/shell_and_pour_lip/Geom/mesh")).ComputeAlignedRange()
        h = cache.ComputeWorldBound(stage.GetPrimAtPath(base + "/Collisions/fixed_handle/Geom/mesh")).ComputeAlignedRange()
        c = (np.array(r.GetMin()) + np.array(r.GetMax())) / 2
        ks[k] = dict(T=T, bottom=float(T[2, 3]), axis=np.array([c[0], c[1]]),
                     handle=(np.array(h.GetMin()) + np.array(h.GetMax())) / 2, handle_zmin=float(h.GetMin()[2]))
    mw = cache.ComputeWorldBound(stage.GetPrimAtPath("/World/Objects/Microwave")).ComputeAlignedRange()
    return dict(layout=L, kettles=ks, mw_box=(np.array(mw.GetMin()), np.array(mw.GetMax())))


def or_obstacles(g):
    """all kettles: body cylinders + handles"""
    obs = []
    for kk in g["kettles"].values():
        obs.append((kk["axis"], TH_R, kk["bottom"] + 0.29))
        obs.append((kk["handle"][:2], 0.035, kk["bottom"] + 0.29))
    return obs


def or_grasp_targets(c, yaw_world):
    R = R_down(yaw_world)
    P = c - R @ G_OR
    pre = P + [0, 0, OR_PRE_UP]
    home_up = np.array([COUNTER_FRONT_X - 0.05, pre[1], pre[2]])
    lift = P + [0, 0, OR_LIFT]
    back = lift + [-0.20, 0, 0]
    return R, [(home_up, R), (pre, R), (P, R), (lift, R), (back, R)]


def or_plan_grasp(jp, g, verbose=False):
    c = g["orange"]
    obst = or_obstacles(g)
    furn = g["geo"]["furniture"]
    from bmk.kosmo_layout import polygon_dist
    cands = []
    for bx in (-4.06, -4.02, -3.98):
        for dy in (-0.25, -0.20, -0.15, -0.10, -0.05, 0.0, 0.05, 0.10, 0.15):
            base = (bx, c[1] + dy)
            if min(polygon_dist(base[0], base[1], f) for f in furn) < FURN_MIN:
                continue
            Tb = base_T(base, 0.0)
            for yaw in range(-150, 91, 15):
                R, tg = or_grasp_targets(c, yaw)
                qs, res = solve_chain(jp, Tb, tg[1:3], {**REST, **K.SEEDS[1]})
                if res > 0.006:
                    continue
                cands.append((res + 0.02 * abs(bx + 4.02) + 0.01 * abs(dy + 0.10), base, yaw))
    cands.sort(key=lambda x: x[0])
    # the orange itself is an obstacle until the last descent frames (thumb ~5 cm under the palm)
    orange_obs = [(c[:2], 0.04, c[2] + OR_HALF + 0.05)]
    for score, base, yaw in cands[:40]:
        Tb = base_T(base, 0.0)
        R, tg = or_grasp_targets(c, yaw)
        home_up, pre, P, lift, back = tg
        # raise the hand next to the body first (a joint-space swing from the tuck went through the orange)
        P0 = (Tb @ K.fk(jp, REST))[:3, 3]
        up = (np.array([P0[0], P0[1], home_up[0][2]]), R)
        q_up, r0 = solve_chain(jp, Tb, [up], {**REST, **K.SEEDS[1]})
        qs_reach, r3 = solve_chain(jp, Tb, lerp_targets(up, home_up), q_up[0])
        qs_in, r1 = solve_chain(jp, Tb, lerp_targets(home_up, pre) + lerp_targets(pre, P, 0.015), qs_reach[-1])
        qs_out, r2 = solve_chain(jp, Tb, lerp_targets(P, lift) + lerp_targets(lift, back), qs_in[-1])
        res = max(r0, r1, r2, r3)
        if res > 0.006:
            continue
        n_desc = int(np.ceil(OR_PRE_UP / 0.015))
        hit = (sweep_hits(jp, Tb, [dict(REST), q_up[0]] + qs_reach + qs_in, obst, boxes=th_boxes(g))
               or sweep_hits(jp, Tb, [dict(REST), q_up[0]] + qs_reach + qs_in[:-n_desc], orange_obs)
               or sweep_hits(jp, Tb, qs_out, obst, boxes=th_boxes(g)))
        if verbose:
            print(f"   cand base {np.round(base, 2)} yaw {yaw} res {res:.4f} hit {hit}")
        if hit is None:
            return dict(base=list(base), yaw=yaw, res=res, q_up=q_up[0], path_reach=qs_reach, q_home=qs_reach[-1],
                        path_in=qs_in, path_out=qs_out, palm=P[0].tolist())
    return None


def edge_dist(x, y, poly):
    """distance from a point inside the polygon to its boundary (0 outside)"""
    from bmk.kosmo_layout import _seg_dist, point_in_polygon
    if not point_in_polygon(x, y, poly):
        return 0.0
    n = len(poly)
    return min(_seg_dist(x, y, *poly[i], *poly[(i + 1) % n]) for i in range(n))


def or_place_targets(place_xy, top_z, yaw_world):
    R = R_down(yaw_world)
    c = np.array([place_xy[0], place_xy[1], top_z + OR_HALF + 0.004])
    P = c - R @ G_OR
    return [(P + [0, 0, 0.12], R), (P, R), (P + [0, 0, 0.12], R)]   # above, place, retreat straight up


def or_plan_place(jp, g, verbose=False):
    from bmk.kosmo_layout import point_in_polygon, polygon_dist
    geo, table = g["geo"], g["layout"]["table"]
    poly, top = geo["goal_polygon"], geo["goal_top_z"]
    best = None
    for standoff in (0.22, 0.27, 0.32):
        for depth in (0.12, 0.16, 0.20, 0.25):
            for lat in (0.0, 0.08, 0.16, 0.22):
                stand, ryaw, place = table_stand(table, depth, standoff, lat)
                if edge_dist(place[0], place[1], poly) < 0.08:
                    continue   # the place point must be 8 cm inside the table top (room to roll)
                if polygon_dist(stand[0], stand[1], poly) < FURN_MIN:
                    continue
                Tb = base_T(stand, ryaw)
                for yrel in range(-120, 61, 30):
                    tg = or_place_targets(place, top, ryaw + yrel)
                    qs, res = solve_chain(jp, Tb, tg, {**REST, **K.SEEDS[1]})
                    score = res + 0.01 * abs(standoff - 0.27) - 0.002 * edge_dist(place[0], place[1], poly)
                    if best is None or score < best[0]:
                        best = (score, stand, ryaw, place, yrel, qs, res, dict(standoff=standoff, depth=depth, lat=lat))
    return best


def or_carry_q(jp):
    """carry pose: orange under the palm in front of the right hip, ~0.95 m"""
    Tb = base_T((0, 0), 0.0)
    R = R_down(0.0)
    c = np.array([0.32, -0.15, PELVIS_Z + 0.16])
    qs, res = solve_chain(jp, Tb, [(c - R @ G_OR, R)], {**REST, **K.SEEDS[1]})
    return qs[0], res


GRASP_KEYS = ("base", "yaw", "res", "q_home", "path_in", "path_out", "palm")


def or_plan(jp, g, gb=None):
    """gb: grasp part of an earlier plan (the grasp search takes ~2 min per layout)"""
    gb = gb or or_plan_grasp(jp, g)
    if gb is None:
        return None, "no reachable top-down grasp with a collision-free hand path"
    pb = or_plan_place(jp, g)
    if pb is None or pb[6] > 0.006:
        why = "place IK residual " + ("none (no stand/place point passes the table checks)" if pb is None else f"{pb[6]:.3f} m")
        return None, why
    qc, rc = or_carry_q(jp)
    _, stand, ryaw, place, yrel, qp, rp, prm = pb
    plan = dict(grasp_base=gb["base"], grasp_yaw=gb["yaw"], grasp_res=gb["res"], palm_grasp=gb["palm"],
                q_up=gb["q_up"], path_reach=gb["path_reach"],
                q_home=gb["q_home"], path_in=gb["path_in"], path_out=gb["path_out"], q_carry=qc, carry_res=rc,
                stand=[float(stand[0]), float(stand[1])], stand_yaw=ryaw, place_xy=[float(place[0]), float(place[1])],
                place_yrel=yrel, place_res=rp, place_prm=prm, geo=g["geo"],
                q_place=dict(zip(("above", "place", "retreat"), qp)),
                route=[list(map(float, p)) for p in th_route(g["layout"]["table"], stand)])
    return plan, ""


def plan_cached(path, fn):
    if path and os.path.exists(path):
        return json.load(open(path))
    p = fn()
    if path:
        json.dump(p, open(path, "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    return p


def th_report(kosmo, names):
    from pxr import Usd
    for name in names:
        stage = Usd.Stage.Open(f"{kosmo}/tasks/move_thermos_to_table/{name}.usda")
        jp = K.load(stage)
        g = th_geometry(stage)
        L = g["layout"]
        kk = g["kettles"][g["target"]]
        print(f"== {name}: {g['target']} axis {kk['axis'].round(3)} bottom {kk['bottom']:.3f} -> {L['table']}")
        b = th_plan_grasp(jp, g, verbose=True)
        print("  grasp:", "none" if b is None else f"base {np.round(b['base'], 3)} yaw {b['yaw']} res {b['res']:.4f}")
        p = th_plan_place(jp, L["table"], L["goal_z"])
        print(f"  place: stand {np.round(p[1], 3)} yaw {p[2]} place {np.round(p[3], 3)} yrel {p[4]} res {p[6]:.4f} {p[7]}")
    q, res = th_carry_q(jp)
    print("carry res", round(res, 4))


if __name__ == "__main__":
    kosmo, which = sys.argv[1], sys.argv[2]
    names = sys.argv[3:] or [f"L{i}" for i in range(5)]
    if which == "mw":
        mw_report(kosmo, names)
    elif which == "th":
        th_report(kosmo, names)
    elif which == "or":   # orange reach report: grasp candidates per layout
        from pxr import Usd
        for name in names:
            u = f"{kosmo}/tasks/move_orange_to_table/{name}.usda"
            st = Usd.Stage.Open(u)
            g = or_geometry(st, u)
            print(f"== {name}: orange {g['orange'].round(3)} -> {g['layout']['table']}", flush=True)
            b = or_plan_grasp(K.load(st), g, verbose=True)
            print("  grasp:", "none" if b is None else f"base {np.round(b['base'], 3)} yaw {b['yaw']} res {b['res']:.4f}", flush=True)
    elif which == "plan":  # oracle_plan.py <kosmo> plan <out_dir> mw|th L0 ..: plan caches read by the oracles (--plan)
        from pxr import Usd
        out_dir, kind, names = names[0], names[1], names[2:] or [f"L{i}" for i in range(5)]
        os.makedirs(out_dir, exist_ok=True)
        task = {"mw": "open_microwave", "th": "move_thermos_to_table", "or": "move_orange_to_table"}[kind]
        for name in names:
            st = Usd.Stage.Open(f"{kosmo}/tasks/{task}/{name}.usda")
            jp = K.load(st)
            path = f"{out_dir}/{kind}_{name}.json"
            if os.path.exists(path):
                os.remove(path)
            if kind == "mw":
                g = mw_geometry(st)
                p = plan_cached(path, lambda: mw_plan(jp, g, 70.0) or mw_plan(jp, g, 65.0) or {"fail": "no stance reaches the arc"})
            elif kind == "or":
                g = or_geometry(st, f"{kosmo}/tasks/{task}/{name}.usda")
                gcache = f"{out_dir}/or_{name}_grasp.json"   # keep the slow grasp search across re-plans
                if os.path.exists(gcache):
                    gb = json.load(open(gcache))
                else:
                    gb = or_plan_grasp(jp, g)
                    if gb:
                        json.dump(gb, open(gcache, "w"), default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
                p = plan_cached(path, lambda: (lambda r: r[0] if r[0] else {"fail": r[1]})(or_plan(jp, g, gb)))
            else:
                g = th_geometry(st)
                p = plan_cached(path, lambda: (lambda r: r[0] if r[0] else {"fail": r[1]})(th_plan(jp, g)))
            print(kind, name, "FAIL " + p["fail"] if "fail" in p else "OK", flush=True)
    elif which == "th_plan":  # write plan json per layout: oracle_plan.py <kosmo> th_plan <out_dir> L0..
        from pxr import Usd
        out_dir, names = names[0], names[1:] or [f"L{i}" for i in range(5)]
        os.makedirs(out_dir, exist_ok=True)
        for name in names:
            st = Usd.Stage.Open(f"{kosmo}/tasks/move_thermos_to_table/{name}.usda")
            p, why = th_plan(K.load(st), th_geometry(st))
            json.dump(p if p else {"fail": why}, open(f"{out_dir}/th_{name}.json", "w"), indent=1)
            print(name, "OK" if p else why, flush=True)
