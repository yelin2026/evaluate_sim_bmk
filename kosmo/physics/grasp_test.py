"""Friction-grasp test: G1 (base-fix) + Dex1 gripper picks an object up by contact + friction only (no attach).

  kosmo/physics/run.sh grasp_test.py --obj cola            # grape | orange | cola | thermos
  options: --force N (grip force per finger, overrides the layer), --mass kg, --pad-mu s,d, --no-overrides (asset
           defaults), --lift 0.15, --hold 5, --tag name

Procedure (physics only, 120 Hz, CPU PhysX like tools/g1/run_episode.py):
 1. right arm posed by IK (kosmo/g1_kin.py) so the fingers point forward, closing axis horizontal; fingers open
 2. the pad midpoint is measured, then the object (standing on a kinematic pedestal) is teleported so its grasp
    point is between the pads: bottles/can at 45 % height on the axis, thermos at its handle bar
 3. close (finger targets = closed limit, force-limited drive), 1.2 s
 4. lift the hand straight up by IK joint targets (2 s), 5. hold 5 s
With --carry, afterwards: waist 0 -> +60 -> -60 -> 0 deg and a +-15 cm sideways hand sweep (arm gravity feed-forward on);
pass: object rotation in the hand < 15 deg, slip in the hand < 1 cm, still held (world tilt and hand tilt reported).
Criteria: object lifted >= 15 cm; slip during the 5 s hold < 1 cm (object COM in the hand frame);
not flung (object moved < 2 cm and < 0.3 m/s while the fingers close); not crushed (pad penetration < 3 mm).
"""
import argparse
import math
import sys

sys.path.insert(0, __import__("os").path.dirname(__import__("os").path.abspath(__file__)))
import common as C  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--obj", required=True, choices=["grape", "orange", "cola", "thermos", "orange_fruit", "box", "none"],
                help="box = 4x4x10 cm 0.3 kg test cube, none = close on nothing (gripper symmetry checks)")
ap.add_argument("--force", type=float, default=None, help="finger 1 drive cap (N; finger 2 is mimic-coupled, ~half each)")
ap.add_argument("--mass", type=float, default=None)
ap.add_argument("--pad-mu", default=None, help="static,dynamic friction of the finger pads")
ap.add_argument("--no-overrides", action="store_true")
ap.add_argument("--lift", type=float, default=0.15)
ap.add_argument("--hold", type=float, default=5.0)
ap.add_argument("--grip-frac", type=float, default=0.45, help="grasp height as a fraction of the object height")
ap.add_argument("--depth", type=float, default=0.0, help="shift the object along the approach axis (m, + = deeper)")
ap.add_argument("--grasp", choices=["auto", "side", "top"], default="auto",
                help="side (default): fingers horizontal, thermos pinched across its handle bar; top: fingers pointing down")
ap.add_argument("--carry", action="store_true",
                help="after the hold: turn the waist 0 -> +60 -> -60 -> 0 deg (90 deg/s peak) and sweep the hand +-15 cm "
                     "sideways (~0.45 m/s peak); pass: object tilt < 15 deg and slip in the hand < 1 cm")
ap.add_argument("--carry-slow", type=float, default=1.0, help="carry: stretch all carry motions by this factor (3 = 1/3 speed)")
ap.add_argument("--tag", default="")
args = ap.parse_args()
if args.grasp == "auto":
    args.grasp = "side"
if args.obj == "orange_fruit" and args.grip_frac == 0.45:
    args.grip_frac = 0.5  # pinch a sphere at its equator

app = C.start_app()
import numpy as np  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics  # noqa: E402
from scipy.spatial.transform import Rotation as Rot  # noqa: E402

import g1_kin  # noqa: E402

if args.obj in ("box", "none"):
    C.OBJECTS[args.obj] = ("TestBox", None, "entity")
name, asset, body_rel = C.OBJECTS[args.obj]
stage = C.new_stage(overrides=not args.no_overrides)
C.ground(stage)
C.add_robot(stage)
PARK = np.array([1.5, 0.8, 0.0])  # object + pedestal wait here until the hand is posed
PED_H = 0.6
ped_path = "/World/Pedestal"

# ---------------------------------------------------------------- IK for the start pose
jp = g1_kin.load(stage, "/World/Robot")
RZ90 = Rot.from_euler("z", 90, degrees=True).as_matrix()


def hand_to_palm(T_hand):
    T = T_hand.copy()
    T[:3, :3] = T_hand[:3, :3] @ RZ90  # hand_base = palm . Rz(-90)  (right_hand_palm_joint)
    return T


best = None
cands = []
if args.grasp == "side":
    for yaw_a in (0.0, -15.0, 15.0, -30.0):
        d = np.array([math.cos(math.radians(yaw_a)), math.sin(math.radians(yaw_a)), 0.0])
        for xs in (+1, -1):
            x = xs * np.array([-d[1], d[0], 0.0])
            for p in ([0.26, -0.20, 0.10], [0.28, -0.18, 0.05], [0.24, -0.22, 0.15]):
                cands.append((yaw_a, xs, np.c_[x, d, np.cross(x, d)], p))
else:  # fingers straight down, closing axis horizontal
    d = np.array([0.0, 0.0, -1.0])
    for yaw_a in (0.0, -20.0, 20.0, -40.0, 40.0, 90.0):
        for xs in (+1, -1):
            x = xs * np.array([math.cos(math.radians(yaw_a)), math.sin(math.radians(yaw_a)), 0.0])
            for p in ([0.30, -0.18, 0.10], [0.28, -0.20, 0.15], [0.32, -0.15, 0.05]):
                cands.append((yaw_a, xs, np.c_[x, d, np.cross(x, d)], p))
for yaw_a, xs, R, p in cands:
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    q, pe, re = min((g1_kin.ik(jp, hand_to_palm(T), dict(s_), iters=150) for s_ in g1_kin.SEEDS),
                    key=lambda c: c[1] + c[2] / 300)
    if best is None or pe + re / 300 < best[0]:
        best = (pe + re / 300, yaw_a, xs, p, q, pe, re, T)
_, yaw_a, xs, p_hand, q_ik, pe, re, T_hand0 = best
d_app = T_hand0[:3, 1]
C.log(f"IK start pose ({args.grasp} grasp): yaw {yaw_a}, closing sign {xs}, hand {p_hand}, residual {pe * 1000:.1f} mm {re:.1f} deg")
lift_q = []
for s in np.linspace(0, 1, 41):
    T = T_hand0.copy()
    T[2, 3] += s * (args.lift + 0.07)  # +7 cm: the arm (100 Nm/rad USD drives, no gravity feed-forward) sags under the load
    q, pe2, re2 = g1_kin.ik(jp, hand_to_palm(T), lift_q[-1] if lift_q else q_ik, iters=80)
    lift_q.append(q)
C.log(f"lift IK end residual {pe2 * 1000:.1f} mm {re2:.1f} deg")

# thermos: turn it so the handle points back along the approach axis (at the hand); from the handle's collision mesh
yaw = 0.0
if args.obj == "thermos":
    tmp = C.add_object(stage, args.obj, (0, 0, 0), 0.0)
    hp = C.collision_points(stage, f"{tmp}/Model/Links/vessel/Collisions/fixed_handle", rel_to=tmp)
    bp = C.collision_points(stage, f"{tmp}/Model/Links/vessel/Collisions/shell_and_pour_lip", rel_to=tmp)
    axis_xy = (bp[:, :2].min(0) + bp[:, :2].max(0)) / 2
    hdir = hp[:, :2].mean(0) - axis_xy
    if args.grasp == "side":
        want = -d_app  # handle points back at the hand
    else:  # handle radial direction perpendicular to the closing axis, pointing towards the robot
        cx = T_hand0[:3, 0]
        want = np.array([-cx[1], cx[0], 0.0])
        if want[:2] @ np.asarray(p_hand[:2]) > 0:
            want = -want
    yaw = math.degrees(math.atan2(want[1], want[0]) - math.atan2(hdir[1], hdir[0]))
    C.log(f"thermos handle direction {math.degrees(math.atan2(hdir[1], hdir[0])):.1f} deg -> yaw {yaw:.1f}")
    C.set_xform(stage.GetPrimAtPath(tmp), (0, 0, 0), yaw)
    obj_root = tmp
elif args.obj in ("box", "none"):
    obj_root = "/World/Objects/TestBox"
    UsdGeom.Xform.Define(stage, obj_root)
    cb = UsdGeom.Cube.Define(stage, obj_root + "/entity")
    cb.CreateSizeAttr(1.0)
    cb.AddScaleOp().Set(Gf.Vec3f(0.04, 0.04, 0.10))
    UsdPhysics.CollisionAPI.Apply(cb.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(cb.GetPrim())
    UsdPhysics.MassAPI.Apply(cb.GetPrim()).CreateMassAttr(0.3)
    C.set_xform(stage.GetPrimAtPath(obj_root), (0, 0, 0), 0.0)
else:
    obj_root = C.add_object(stage, args.obj, (0, 0, 0), yaw)
body_path = f"{obj_root}/{body_rel}" if body_rel else obj_root

# parameter overrides from the command line go into the session layer itself (stronger than its sublayers)
with Usd.EditContext(stage, stage.GetSessionLayer()):
    if args.force is not None:
        # finger 2 is coupled to finger 1 in the layer (mimic): the cap on finger 1 covers both fingers
        stage.GetPrimAtPath("/World/Robot/joints/right_hand_Joint1_1").GetAttribute(
            "drive:linear:physics:maxForce").Set(float(args.force))
    if args.mass is not None:
        stage.GetPrimAtPath(body_path).CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(float(args.mass))
    if args.pad_mu:
        s, d = [float(v) for v in args.pad_mu.split(",")]
        m = stage.GetPrimAtPath("/World/PhysicsMaterials/dex1_finger_pad")
        m.GetAttribute("physics:staticFriction").Set(s)
        m.GetAttribute("physics:dynamicFriction").Set(d)
C.update(3)

# object geometry in its rigid-body frame (z-up after the asset's own y-up fix)
pts_body = C.collision_points(stage, obj_root, rel_to=body_path)
T_body0 = np.array(UsdGeom.Xformable(stage.GetPrimAtPath(body_path)).ComputeLocalToWorldTransform(0)).T
pts_w0 = (T_body0[:3, :3] @ pts_body.T).T + T_body0[:3, 3]
lo, hi = pts_w0.min(0), pts_w0.max(0)
height = hi[2] - lo[2]
if args.obj == "thermos":
    hp = C.collision_points(stage, f"{body_path}/Collisions/fixed_handle", rel_to=body_path)
    hpw = (T_body0[:3, :3] @ hp.T).T + T_body0[:3, 3]
    if args.grip_frac != 0.45:
        zc = lo[2] + args.grip_frac * height
    elif args.grasp == "top":
        zc = hpw[:, 2].max() - 0.045  # pads (5 cm) along the bar, fingertips above the lower bend, palm above the top
    else:
        zc = (hpw[:, 2].min() + hpw[:, 2].max()) / 2
    band = hpw[np.abs(hpw[:, 2] - zc) < 0.01]
    grasp_w0 = np.array([*(band[:, :2].min(0) + band[:, :2].max(0)) / 2, zc])
    grip_pts_body = hp
else:
    zc = lo[2] + args.grip_frac * height
    grasp_w0 = np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, zc])
    grip_pts_body = pts_body
C.log(f"{name}: bbox lo {np.round(lo, 3)} hi {np.round(hi, 3)} (h {height:.3f}); grasp point {np.round(grasp_w0, 3)}")

# park the object on the pedestal
shift0 = PARK + np.array([0, 0, PED_H]) - np.array([grasp_w0[0], grasp_w0[1], lo[2]])
C.set_xform(stage.GetPrimAtPath(obj_root), shift0.tolist(), yaw)
foot = (lo + hi) / 2 + shift0  # pedestal under the object's footprint centre (the thermos handle is off-centre)
fw = float(min(0.08, 0.8 * min(hi[0] - lo[0], hi[1] - lo[1])))
C.static_box(stage, ped_path, (foot[0], foot[1], PED_H / 2 - 0.0005), (fw, fw, PED_H), kinematic=True)
grasp_park = grasp_w0 + shift0

# ---------------------------------------------------------------- physics
from isaacsim.core.api import SimulationContext  # noqa: E402
from isaacsim.core.prims import RigidPrim, SingleArticulation  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402

dt = 1.0 / C.PHYSICS_HZ
sim = SimulationContext(physics_dt=dt, rendering_dt=dt, stage_units_in_meters=1.0)
sim.initialize_physics()
sim.play()
robot = SingleArticulation("/World/Robot")
robot.initialize()
names = list(robot.dof_names)
idx = {n: i for i, n in enumerate(names)}
FING = ["right_hand_Joint1_1", "right_hand_Joint2_1"]
lim = robot._articulation_view.get_dof_limits()
lim = np.asarray(lim.cpu().numpy() if hasattr(lim, "cpu") else lim, dtype=float).reshape(-1, 2)


def view(path):
    v = RigidPrim(path)
    v.initialize()
    return v


v_hand = view("/World/Robot/right_hand_base_link")
v_p1 = view("/World/Robot/right_hand_Link1_3")
v_p2 = view("/World/Robot/right_hand_Link2_3")
v_ped = view(ped_path)
if args.obj == "thermos":
    obj = SingleArticulation(body_path)
    obj.initialize()
else:
    obj = view(body_path)


def pose(v):
    p, q = v.get_world_poses() if hasattr(v, "get_world_poses") else v.get_world_pose()
    p, q = np.asarray(p, dtype=float).reshape(-1, 3)[0], np.asarray(q, dtype=float).reshape(-1, 4)[0]
    return p, q


def set_pose(v, p, q):
    if hasattr(v, "set_world_poses"):
        v.set_world_poses(positions=np.asarray([p]), orientations=np.asarray([q]))
        if hasattr(v, "set_velocities") and v is not v_ped:
            v.set_velocities(np.zeros((1, 6)))
    else:
        v.set_world_pose(p, q)
        v.set_linear_velocity(np.zeros(3))
        v.set_angular_velocity(np.zeros(3))


# contact surfaces of each finger = the pad (Link*_3); the finger body (Link*_2) collision is off in the layer
pad_local = {k: C.collision_points(stage, f"/World/Robot/right_hand_Link{k}_3", rel_to=f"/World/Robot/right_hand_Link{k}_3")
             for k in (1, 2)}
pad3_local = {k: C.collision_points(stage, f"/World/Robot/right_hand_Link{k}_3", rel_to=f"/World/Robot/right_hand_Link{k}_3")
              for k in (1, 2)}
grip_pts_body_h = grip_pts_body


def pads(obj_band=None):
    """pad centre, closing axis, approach axis, pad gap (inner faces along the closing axis).
    obj_band = (z, dmin, dmax): only finger points at the object's height band and along-approach extent count
    (the finger-body hull also reaches inward near the palm, where it never meets the object)"""
    ph, qh = pose(v_hand)
    Rh = C.quat_to_mat(qh)
    c, d = Rh[:, 0], Rh[:, 1]
    w = []
    for k, v in ((1, v_p1), (2, v_p2)):
        p, q = pose(v)
        w.append((C.quat_to_mat(q) @ pad_local[k].T).T + p)
    if obj_band is not None:
        zb, d0, d1 = obj_band
        f = [x[(np.abs(x[:, 2] - zb) < 0.012) & (x @ d >= d0) & (x @ d <= d1)] for x in w]
        if all(len(x) >= 3 for x in f):
            w = f
    a, b = w[0] @ c, w[1] @ c
    gap = (b.min() - a.max()) if a.mean() < b.mean() else (a.min() - b.max())
    w3 = [(C.quat_to_mat(pose(v)[1]) @ pad3_local[k].T).T + pose(v)[0] for k, v in ((1, v_p1), (2, v_p2))]
    centre = (w3[0].mean(0) + w3[1].mean(0)) / 2  # pad (Link*_3) centre = where the object is put
    return centre, c, d, float(gap), (ph, Rh)


q = robot.get_joint_positions().copy()
for n, v in q_ik.items():
    q[idx[n]] = v
for j in FING:
    q[idx[j]] = lim[idx[j]][0]  # open = lower limit
robot.set_joint_positions(q)
target = q.copy()
robot.apply_action(ArticulationAction(joint_positions=target))
t = 0.0


PRE_STEP = []  # carry phase: arm gravity feed-forward


def step(n=1, rec=None):
    global t
    for _ in range(n):
        for f_ in PRE_STEP:
            f_()
        sim.step(render=False)
        t += dt
        if rec is not None:
            rec()


step(int(0.8 / dt))
centre, c_ax, d_ax, gap_open, _ = pads()
C.log(f"pads open: centre {np.round(centre, 3)}, closing axis {np.round(c_ax, 2)}, approach {np.round(d_ax, 2)}, "
      f"gap {gap_open * 1000:.1f} mm")

# teleport pedestal + object so the grasp point sits at the pad centre (optionally deeper along the approach)
goal = centre + args.depth * d_ax
delta = goal - grasp_park if args.obj != "none" else np.zeros(3)  # none: the box stays parked, fingers close on air
pp, pq = pose(v_ped)
set_pose(v_ped, pp + delta, pq)
op, oq = pose(obj)
set_pose(obj, op + delta, oq)
step(int(0.6 / dt))
op, oq = pose(obj)


def obj_in_hand():
    p, q_ = pose(obj)
    ph, qh = pose(v_hand)
    Rh = C.quat_to_mat(qh)
    return Rh.T @ (p - ph), Rh.T @ C.quat_to_mat(q_), p, q_


def width_along(c, zc_w, d=None):
    """object width along c in the height band at zc_w (and its extent along d, for pads())"""
    p, q_ = pose(obj)
    w = (C.quat_to_mat(q_) @ grip_pts_body_h.T).T + p
    band = w[np.abs(w[:, 2] - zc_w) < 0.012]
    if len(band) < 3:
        band = w
    pr = band @ c
    if d is not None:
        pd = band @ d
        return float(pr.max() - pr.min()), (zc_w, float(pd.min()), float(pd.max()))
    return float(pr.max() - pr.min())


obj_w = width_along(c_ax, centre[2])
C.log(f"object width along the closing axis at the pads: {obj_w * 1000:.1f} mm (open gap {gap_open * 1000:.1f} mm)")
if obj_w >= gap_open:
    C.log("WARNING: object wider than the open gripper")

# ---- close
trace = []


def rec_fn(phase):
    def f():
        rel, Rrel, p, q_ = obj_in_hand()
        qq = robot.get_joint_positions()
        trace.append((phase, t, rel.copy(), Rrel.copy(), p.copy(), [float(qq[idx[j]]) for j in FING]))
    return f


p_before_close = pose(obj)[0]
for j in FING:
    target[idx[j]] = lim[idx[j]][1]
robot.apply_action(ArticulationAction(joint_positions=target))
step(int(1.2 / dt), rec_fn("close"))
for r in [r for r in trace if r[0] == "close"][::12]:
    C.log(f"  close t={r[1]:.2f} finger q {np.round(r[5], 4)} obj {np.round(r[4], 3)}")
cl = [r for r in trace if r[0] == "close"]
pos_cl = np.array([r[4] for r in cl])
spd_cl = np.linalg.norm(np.diff(pos_cl, axis=0), axis=1) / dt
moved_close = float(np.linalg.norm(pos_cl[-1] - p_before_close))
obj_w, band_c = width_along(c_ax, centre[2], d_ax)
centre_c, c_ax, d_ax, gap_closed, _ = pads(band_c)
pen = obj_w - gap_closed
drv = stage.GetPrimAtPath("/World/Robot/joints/right_hand_Joint1_1")
k_ = drv.GetAttribute("drive:linear:physics:stiffness").Get()
fmax = drv.GetAttribute("drive:linear:physics:maxForce").Get()
qf = robot.get_joint_positions()
grip_n = [min(fmax, k_ * (lim[idx[j]][1] - qf[idx[j]])) for j in FING]
try:  # what PhysX reports for the finger drives (the estimate above assumes the drive is at rest)
    me = robot.get_measured_joint_efforts()
    me = np.asarray(me.cpu().numpy() if hasattr(me, "cpu") else me, dtype=float).reshape(-1)
    grip_meas = [round(float(me[idx[j]]), 2) for j in FING]
except Exception as e:  # noqa: BLE001
    grip_meas = f"n/a ({type(e).__name__})"
C.log(f"measured finger joint efforts {grip_meas}")
C.log(f"closed: gap {gap_closed * 1000:.1f} mm, penetration {pen * 1000:.1f} mm, finger q {[round(float(qf[idx[j]]), 4) for j in FING]}, "
      f"grip force ~{np.round(grip_n, 1)} N; object moved {moved_close * 1000:.1f} mm, max speed {spd_cl.max():.3f} m/s")

# ---- lift
z_before_lift = pose(obj)[0][2]
hand_z0 = pose(v_hand)[0][2]
rel_before_lift = obj_in_hand()[0]
n_lift = int(2.0 / dt)
for i in range(n_lift):
    s = (i + 1) / n_lift
    s = s * s * (3 - 2 * s)
    k = s * (len(lift_q) - 1)
    a, b = lift_q[int(math.floor(k))], lift_q[min(len(lift_q) - 1, int(math.floor(k)) + 1)]
    f = k - math.floor(k)
    for n in a:
        target[idx[n]] = a[n] * (1 - f) + b[n] * f
    robot.apply_action(ArticulationAction(joint_positions=target))
    step(1, rec_fn("lift"))
step(int(0.5 / dt), rec_fn("settle"))
lift_tr = [r for r in trace if r[0] in ("lift", "settle")][::24]
lift_trace = [{"t": round(r[1], 2), "obj_in_hand_mm": [round(float(v) * 1000, 1) for v in (r[2] - rel_before_lift)],
               "obj_z": round(float(r[4][2]), 4)} for r in lift_tr]
for r in lift_trace:
    C.log(f"  lift t={r['t']:.2f} obj z {r['obj_z']:.3f} obj-in-hand shift {r['obj_in_hand_mm']} mm")
rel0, R0, p0, _ = obj_in_hand()
lifted = float(p0[2] - z_before_lift)
hand_rise = float(pose(v_hand)[0][2] - hand_z0)
slip_close = float(np.linalg.norm(cl[-1][2] - cl[0][2]))
slip_lift = float(np.linalg.norm(rel0 - rel_before_lift))
C.log(f"hand rose {hand_rise * 100:.1f} cm; object slip in hand while closing {slip_close * 1000:.1f} mm (fingers centring it), "
      f"during lift {slip_lift * 1000:.1f} mm")
# ---- hold
step(int(args.hold / dt), rec_fn("hold"))
rel1, R1, p1, q1 = obj_in_hand()
hold = [r for r in trace if r[0] == "hold"]
slip_hold = float(max(np.linalg.norm(r[2] - rel0) for r in hold))
rot_hold = float(max(np.degrees(np.linalg.norm(Rot.from_matrix(r[3] @ R0.T).as_rotvec())) for r in hold))
rel_close_end = cl[-1][2]
slip_total = float(np.linalg.norm(rel1 - rel_before_lift))
_, c_h, d_h, _, _ = pads()
w_hold, band_h = width_along(c_h, centre[2] + (pose(obj)[0][2] - z_before_lift), d_h)
_, _, _, gap_hold, _ = pads(band_h)
pen_hold = w_hold - gap_hold
lifted_end = float(p1[2] - z_before_lift)
C.log(f"lifted {lifted * 100:.1f} cm (end of hold {lifted_end * 100:.1f} cm); slip during hold {slip_hold * 1000:.1f} mm, "
      f"rotation in hand {rot_hold:.1f} deg; slip lift start->end {slip_total * 1000:.1f} mm; penetration at hold {pen_hold * 1000:.1f} mm")

carry = None
if args.carry:
    # in-hand stability while the robot turns / carries (base-fix: waist yaw + a sideways hand sweep stand in for
    # turning on the spot and walking with the object)
    q_top = dict(lift_q[-1])
    T_top = g1_kin.fk(jp, q_top)
    side = {}
    for dy in (0.15, -0.15):
        T = T_top.copy()
        T[1, 3] += dy
        side[dy] = g1_kin.ik(jp, T, dict(q_top), iters=120)[0]
    wi = idx["waist_yaw_joint"]
    comp_idx = [i for i, n_ in enumerate(names) if ("shoulder" in n_ or "elbow" in n_ or "wrist" in n_ or "waist" in n_)]

    def _gcomp():  # gravity feed-forward like the real G1 controller (also used in microwave_test.py --mode gripper)
        g = robot._articulation_view.get_generalized_gravity_forces()
        g = np.asarray(g.cpu().numpy() if hasattr(g, "cpu") else g, dtype=float).reshape(-1)
        eff = np.zeros(len(names))
        eff[comp_idx] = g[comp_idx]
        robot.set_joint_efforts(eff)

    PRE_STEP.append(_gcomp)
    step(int(0.5 / dt))  # let the arm settle onto the feed-forward before measuring
    rel_c0, Rrel_c0, _, q_c0 = obj_in_hand()
    u_loc = C.quat_to_mat(q_c0).T @ np.array([0.0, 0.0, 1.0])  # object axis that is vertical at the start
    uh_loc = C.quat_to_mat(pose(v_hand)[1]).T @ np.array([0.0, 0.0, 1.0])
    ctr = {"tilt": 0.0, "slip": 0.0, "rot": 0.0, "hand_tilt": 0.0}

    def ang_up(R, ul):
        u = R @ ul
        return math.degrees(math.acos(max(-1.0, min(1.0, float(u[2])))))

    def crec():
        rel, Rrel, _, q_ = obj_in_hand()
        ctr["tilt"] = max(ctr["tilt"], ang_up(C.quat_to_mat(q_), u_loc))          # object vs world vertical
        ctr["hand_tilt"] = max(ctr["hand_tilt"], ang_up(C.quat_to_mat(pose(v_hand)[1]), uh_loc))  # the hand itself
        ctr["rot"] = max(ctr["rot"], float(np.degrees(np.linalg.norm(Rot.from_matrix(Rrel @ Rrel_c0.T).as_rotvec()))))
        ctr["slip"] = max(ctr["slip"], float(np.linalg.norm(rel - rel_c0)))

    def ramp(fn_set, a, b, secs):
        n = max(1, int(secs / dt))
        for i in range(n):
            s_ = (i + 1) / n
            s_ = s_ * s_ * (3 - 2 * s_)
            fn_set(a + (b - a) * s_ if not isinstance(a, dict) else {k: a[k] + (b[k] - a[k]) * s_ for k in a})
            robot.apply_action(ArticulationAction(joint_positions=target))
            step(1, crec)

    def set_waist(v):
        target[wi] = v

    def set_arm(qd):
        for k_n, v in qd.items():
            if k_n != "waist_yaw_joint":
                target[idx[k_n]] = v

    W = math.radians(60.0)
    ramp(set_waist, 0.0, W, 1.05 * args.carry_slow)   # smoothstep peak speed = 1.5 x mean = 86 deg/s
    step(int(0.3 / dt), crec)
    ramp(set_waist, W, -W, 2.1 * args.carry_slow)
    step(int(0.3 / dt), crec)
    ramp(set_waist, -W, 0.0, 1.05 * args.carry_slow)
    tilt_w, slip_w, rot_w = ctr["tilt"], ctr["slip"], ctr["rot"]
    ramp(set_arm, q_top, side[0.15], 0.5 * args.carry_slow)
    ramp(set_arm, side[0.15], side[-0.15], 1.0 * args.carry_slow)  # peak ~0.45 m/s
    ramp(set_arm, side[-0.15], q_top, 0.5 * args.carry_slow)
    step(int(1.0 / dt), crec)
    p_end = pose(obj)[0]
    carry = {"speed_scale": round(1.0 / args.carry_slow, 3), "waist_peak_dps": round(86.0 / args.carry_slow, 1),
             "tilt_max_deg": round(ctr["tilt"], 2), "in_hand_rotation_max_deg": round(ctr["rot"], 2),
             "hand_tilt_max_deg": round(ctr["hand_tilt"], 2), "slip_max_mm": round(ctr["slip"] * 1000, 2),
             "after_waist_turn": {"tilt_deg": round(tilt_w, 2), "in_hand_rotation_deg": round(rot_w, 2),
                                  "slip_mm": round(slip_w * 1000, 2)},
             "still_held": bool(p_end[2] > z_before_lift + 0.10)}
    C.log(f"carry: waist +-60 deg -> tilt {tilt_w:.1f} deg (in hand {rot_w:.1f}), slip {slip_w * 1000:.1f} mm; + hand sweep +-15 cm -> "
          f"tilt max {ctr['tilt']:.1f} deg (in hand {ctr['rot']:.1f}, hand itself {ctr['hand_tilt']:.1f}), slip max {ctr['slip'] * 1000:.1f} mm, still held {carry['still_held']}")

mass = stage.GetPrimAtPath(body_path).GetAttribute("physics:mass").Get()
pad_mat = stage.GetPrimAtPath("/World/PhysicsMaterials/dex1_finger_pad")
crit = {
    "lift_ge_15cm": {"value_cm": round(lifted_end * 100, 2), "pass": lifted_end >= 0.15 - 1e-3},
    "slip_hold_lt_1cm": {"value_mm": round(slip_hold * 1000, 2), "rotation_deg": round(rot_hold, 2),
                         "hold_s": args.hold, "pass": slip_hold < 0.01},
    "not_flung": {"moved_while_closing_mm": round(moved_close * 1000, 2), "max_speed_mps": round(float(spd_cl.max()), 3),
                  "pass": moved_close < 0.02 and spd_cl.max() < 0.3},
    "not_crushed": {"penetration_mm": round(max(pen, pen_hold) * 1000, 2), "pass": max(pen, pen_hold) < 0.003},
}
if carry is not None:
    # tilt criterion on the rotation IN THE HAND (grasp stability); the world tilt also contains the hand's own
    # swing (USD arm drives 100 N m/rad, no feed-forward) and is reported next to it
    crit["carry_tilt_lt_15deg"] = {"in_hand_deg": carry["in_hand_rotation_max_deg"], "world_deg": carry["tilt_max_deg"],
                                   "hand_itself_deg": carry["hand_tilt_max_deg"],
                                   "pass": carry["in_hand_rotation_max_deg"] < 15 and carry["still_held"]}
    crit["carry_slip_lt_1cm"] = {"value_mm": carry["slip_max_mm"], "pass": carry["slip_max_mm"] < 10}
ok = all(v["pass"] for v in crit.values())
C.write_result(f"grasp_{args.obj}{('_' + args.tag) if args.tag else ''}", {
    "object": name, "asset": str(asset), "overrides": not args.no_overrides, "mass_kg": mass,
    "grip_force_per_finger_n": [round(float(v), 2) for v in grip_n], "grip_force_measured_n": grip_meas, "drive": {"stiffness": k_, "maxForce": fmax},
    "pad_friction": [pad_mat.GetAttribute("physics:staticFriction").Get(), pad_mat.GetAttribute("physics:dynamicFriction").Get()]
    if pad_mat and pad_mat.IsValid() else None,
    "gap_open_mm": round(gap_open * 1000, 1), "object_width_mm": round(obj_w * 1000, 1),
    "hand_rise_cm": round(hand_rise * 100, 2), "slip_lift_mm": round(slip_lift * 1000, 2),
    "slip_lift_start_to_end_mm": round(slip_total * 1000, 2), "lift_trace": lift_trace,
    "ik": {"approach_yaw_deg": yaw_a, "residual_mm": round(pe * 1000, 1)},
    "carry": carry, "criteria": crit, "pass": ok, "args": vars(args),
})
sim.stop()
C.close_app()
