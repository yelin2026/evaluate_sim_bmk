"""G2 · 90d gripper (genie_sim G2_crsB_90d, gp_90d_gripper) pinching the thermos handle bar box — gripper held still.

  kosmo/physics/run.sh g2_gripper_test.py                     # straight pinch (delta 0), USD grip torque 15 N·m
  kosmo/physics/run.sh g2_gripper_test.py --delta 20          # oblique pinch like the G2 L0 plan
  kosmo/physics/run.sh g2_gripper_test.py --torque 40 --tag t40

What it does (no IK, no WBC, so only the gripper/handle contact is tested):
1. The whole G2 (robot_full_body_collision.usda, the genie_sim robot_usd) is pinned to the world and its gravity is
   off, arm joints held at their rest pose. The robot is turned so the right gripper's fingers point along world +X,
   closing horizontally (pads' 2.3 cm width vertical) — "fingers horizontal, closing horizontally" as in the G2 plan.
2. Air close: the finger joint is stepped 0 -> -0.91 rad and the pad inner faces are measured (the arc the
   fingertips run on, gap vs joint angle, d(gap)/dq for the grip-force estimate).
3. The thermos stands on a kinematic pedestal; it is turned so the fingers meet the handle_bar_box at angle
   --delta, at mid-height of the box, as deep as the vessel wall allows (fingertip --tip-clear from the wall).
4. Close (target -0.91 at once, like genie_sim's gripper command), 1.5 s.
5. "Lift": the pedestal drops 15 cm in 1.5 s (equivalent to lifting the gripper), hold 5 s.
6. Horizontal / vertical tug: the gripper's acceleration a is the same load on the thermos as gravity g - a in the
   gripper frame, so the scene gravity (the robot has none) gets a horizontal part a = 1, 2, 3 m/s^2 for 1 s each,
   along the finger axis (pull out / push in) and sideways along the pads.
Pass: grasp holds (joint stops short of -0.91), thermos pushed < 5 mm while closing, slip < 1 cm and tilt in hand
< 15 deg through lift + hold, and through the 1 m/s^2 tugs (the G2 base acceleration limit).
"""
import argparse
import math

import numpy as np

import common as C

ap = argparse.ArgumentParser()
ap.add_argument("--delta", type=float, default=0.0, help="deg between the finger axis and the box's radial axis (0 = pads parallel to the box faces)")
ap.add_argument("--torque", type=float, default=None, help="finger drive maxForce in N·m (USD 15)")
ap.add_argument("--mu", default=None, help="handle box static,dynamic friction (layer: molded_polymer)")
ap.add_argument("--tip-clear", type=float, default=0.003, help="fingertip distance from the vessel wall")
ap.add_argument("--depth", type=float, default=None, help="override: fingertip this far past the box's outer face (m)")
ap.add_argument("--dz", type=float, default=0.0, help="pinch height offset from the box middle (m)")
ap.add_argument("--no-overrides", action="store_true", help="asset as is (no handle_bar_box, no layer)")
ap.add_argument("--tugs", default="1,2,3")
ap.add_argument("--tag", default="")
ap.add_argument("--no-close", action="store_true", help="debug: leave the fingers open (thermos must fall when the pedestal drops)")
args = ap.parse_args()

app = C.start_app()
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics  # noqa: E402
from scipy.spatial.transform import Rotation as Rot  # noqa: E402

G2_USD = C.ASSETS / "robot/G2_crsB_90d/robot_full_body_collision.usda"
R = "/World/G2"
J_DRIVE = "idx72_gripper_r_outer_joint1"
Q_CLOSED = -0.91  # rad, joint lower limit -52.14 deg
GRIP_TARGET = np.array([0.0, 0.0, 1.00])  # pad centre at rest pose goes here (world)
PED_H = 0.70

stage = C.new_stage(overrides=not args.no_overrides)
g2 = UsdGeom.Xform.Define(stage, R)
g2.GetPrim().GetReferences().AddReference(str(G2_USD))
C.update(5)

# ---- turn / place the robot: centre-link frame (x pad width, y closing, z finger) -> world (z, -y, x)
cen = stage.GetPrimAtPath(f"{R}/gripper_r_center_link")
Tc0 = np.array(UsdGeom.Xformable(cen).ComputeLocalToWorldTransform(0)).T  # robot at identity
Rc0, pc0 = Tc0[:3, :3], Tc0[:3, 3]
R_des = np.array([[0, 0, 1], [0, -1, 0], [1, 0, 0]], dtype=float)  # columns: centre x,y,z in world
R_root = R_des @ Rc0.T
p_root = GRIP_TARGET - R_root @ pc0
M = np.eye(4)
M[:3, :3], M[:3, 3] = R_root, p_root
g2.ClearXformOpOrder()
g2.AddTransformOp(opSuffix="pose").Set(Gf.Matrix4d(M.T.tolist()))
C.update(2)

with Usd.EditContext(stage, stage.GetSessionLayer()):
    n_rb = 0
    for p in Usd.PrimRange(stage.GetPrimAtPath(R)):
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxRigidBodyAPI.Apply(p).CreateDisableGravityAttr(True)
            n_rb += 1
    base = stage.GetPrimAtPath(f"{R}/base_link")
    Tb = UsdGeom.Xformable(base).ComputeLocalToWorldTransform(0)
    fj = UsdPhysics.FixedJoint.Define(stage, "/World/G2_pin")
    fj.CreateBody1Rel().SetTargets([base.GetPath()])
    fj.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in Tb.ExtractTranslation()]))
    qb = Tb.ExtractRotationQuat()
    fj.CreateLocalRot0Attr(Gf.Quatf(float(qb.GetReal()), *[float(v) for v in qb.GetImaginary()]))
    fj.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    fj.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    drv = stage.GetPrimAtPath(f"{R}/joints/{J_DRIVE}")
    if args.torque is not None:
        drv.GetAttribute("drive:angular:physics:maxForce").Set(float(args.torque))
C.log(f"G2 pinned, gravity off on {n_rb} bodies; gripper drive k {drv.GetAttribute('drive:angular:physics:stiffness').Get()}"
      f" /deg, damping {drv.GetAttribute('drive:angular:physics:damping').Get()}, maxForce "
      f"{drv.GetAttribute('drive:angular:physics:maxForce').Get()} N·m")


def link_pts(name):
    return C.collision_points(stage, f"{R}/{name}", rel_to=f"{R}/{name}")


SUP = {1: "gripper_r_support_link1", 2: "gripper_r_support_link2"}
sup_local = {k: link_pts(n) for k, n in SUP.items()}
T_cen_in_gb = np.array(UsdGeom.Xformable(cen).ComputeLocalToWorldTransform(0)).T
T_gb = np.array(UsdGeom.Xformable(stage.GetPrimAtPath(f"{R}/gripper_r_base_link")).ComputeLocalToWorldTransform(0)).T
T_cen_in_gb = np.linalg.inv(T_gb) @ T_cen_in_gb

# ---- thermos
name, _, body_rel = C.OBJECTS["thermos"]
obj_root = C.add_object(stage, "thermos", (0, 0, 0), 0.0)
body = f"{obj_root}/{body_rel}"
C.update(2)
with Usd.EditContext(stage, stage.GetSessionLayer()):  # never sleep: a gravity change alone does not wake a body
    vb = stage.GetPrimAtPath(body)
    PhysxSchema.PhysxArticulationAPI.Apply(vb).CreateSleepThresholdAttr(0.0)
    for lk in ("vessel", "lid"):
        lp = stage.GetPrimAtPath(f"{obj_root}/Model/Links/{lk}")
        if lp.IsValid():
            PhysxSchema.PhysxRigidBodyAPI.Apply(lp).CreateSleepThresholdAttr(0.0)
if args.mu:
    s_, d_ = [float(v) for v in args.mu.split(",")]
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        m = stage.GetPrimAtPath(f"{obj_root}/Model/PhysicsMaterials/molded_polymer")
        m.GetAttribute("physics:staticFriction").Set(s_)
        m.GetAttribute("physics:dynamicFriction").Set(d_)
mat = stage.GetPrimAtPath(f"{obj_root}/Model/PhysicsMaterials/molded_polymer")
mu_box = (mat.GetAttribute("physics:staticFriction").Get(), mat.GetAttribute("physics:dynamicFriction").Get(),
          mat.GetAttribute("physxMaterial:frictionCombineMode").Get())
bar = f"{body}/Collisions/handle_bar_box" if not args.no_overrides else f"{body}/Collisions/fixed_handle"
Tbar = np.array(UsdGeom.Xformable(stage.GetPrimAtPath(bar)).ComputeLocalToWorldTransform(0)).T
bar_pts = C.collision_points(stage, bar, rel_to="/World")
shell = C.collision_points(stage, f"{body}/Collisions/shell_and_pour_lip", rel_to="/World")
axis_xy = (shell[:, :2].min(0) + shell[:, :2].max(0)) / 2
bc = bar_pts.mean(0)
if not args.no_overrides:
    ex = Tbar[:3, 0] / np.linalg.norm(Tbar[:3, 0])  # box x = radial (2.2 cm)
else:
    ex = np.r_[bc[:2] - axis_xy, 0]
    ex /= np.linalg.norm(ex)
ex[2] = 0
ex /= np.linalg.norm(ex)
if ex[:2] @ (bc[:2] - axis_xy) < 0:
    ex = -ex  # outward
d = math.radians(args.delta)
f0 = -(Rot.from_euler("z", d).apply(ex))  # finger direction (inward), turned by delta
yaw = -math.degrees(math.atan2(f0[1], f0[0]))  # turn the thermos so the finger axis is world +X
C.set_xform(stage.GetPrimAtPath(obj_root), (0, 0, 0), yaw)
C.update(2)
Rz = Rot.from_euler("z", yaw, degrees=True)
bar_w = Rz.apply(bar_pts)
shell_w = Rz.apply(shell)
lo_all = Rz.apply(C.collision_points(stage, f"{body}", rel_to="/World")).min(0)
hi_all = Rz.apply(C.collision_points(stage, f"{body}", rel_to="/World")).max(0)
zc = (bar_w[:, 2].min() + bar_w[:, 2].max()) / 2 + args.dz
w_close = float(bar_w[:, 1].max() - bar_w[:, 1].min())  # box width along the closing axis (world y)
yc = float((bar_w[:, 1].max() + bar_w[:, 1].min()) / 2)
s_face = float(bar_w[:, 0].min())  # outer face of the box along the finger axis (+X inward)
s_box_in = float(bar_w[:, 0].max())
# vessel wall in the fingers' lane: |y - yc| in [w/2, w/2 + 3.1 cm], z within 3 cm of the pinch
lane = shell_w[(np.abs(np.abs(shell_w[:, 1] - yc) - (w_close / 2 + 0.0155)) < 0.0155) & (np.abs(shell_w[:, 2] - zc) < 0.03)
               & (shell_w[:, 0] > s_face - 0.005)]
s_wall = float(lane[:, 0].min()) if len(lane) else s_face + 0.08
C.log(f"thermos yaw {yaw:.1f} (delta {args.delta}); box width along closing {w_close * 1000:.1f} mm, depth along fingers "
      f"{(s_box_in - s_face) * 1000:.1f} mm; vessel wall in the finger lane {(s_wall - s_face) * 1000:.1f} mm behind the box face; "
      f"box mu {mu_box}")

# ---------------------------------------------------------------- physics
from isaacsim.core.api import SimulationContext  # noqa: E402
from isaacsim.core.prims import RigidPrim, SingleArticulation  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402

# park thermos + pedestal away from the gripper first
PARK = np.array([0.0, 0.8, 0.0])
park_shift = PARK + np.array([0, 0, PED_H - lo_all[2]])
C.set_xform(stage.GetPrimAtPath(obj_root), park_shift.tolist(), yaw)
foot = (shell_w.min(0) + shell_w.max(0)) / 2 + park_shift
fw = float(0.8 * min(np.ptp(shell_w[:, 0]), np.ptp(shell_w[:, 1])))
ped = "/World/Pedestal"
C.static_box(stage, ped, (foot[0], foot[1], PED_H / 2 - 0.0005), (fw, fw, PED_H), kinematic=True)

dt = 1.0 / C.PHYSICS_HZ
sim = SimulationContext(physics_dt=dt, rendering_dt=dt, stage_units_in_meters=1.0)
sim.initialize_physics()
sim.play()
robot = SingleArticulation(R)
robot.initialize()
names = list(robot.dof_names)
idx = {n: i for i, n in enumerate(names)}
jd = idx[J_DRIVE]
v_gb = RigidPrim(f"{R}/gripper_r_base_link")
v_gb.initialize()
v_sup = {k: RigidPrim(f"{R}/{n}") for k, n in SUP.items()}
for v in v_sup.values():
    v.initialize()
v_ped = RigidPrim(ped)
v_ped.initialize()
obj = SingleArticulation(body)
obj.initialize()
masses = obj._articulation_view.get_body_masses()
m_obj = float(np.asarray(masses.cpu().numpy() if hasattr(masses, "cpu") else masses).sum())
C.log(f"thermos mass {m_obj:.3f} kg")


def pose(v):
    p, q = v.get_world_poses() if hasattr(v, "get_world_poses") else v.get_world_pose()
    return np.asarray(p, dtype=float).reshape(-1, 3)[0], np.asarray(q, dtype=float).reshape(-1, 4)[0]


def set_pose(v, p, q):
    if hasattr(v, "set_world_poses"):
        v.set_world_poses(positions=np.asarray([p]), orientations=np.asarray([q]))
    else:
        v.set_world_pose(p, q)
        v.set_linear_velocity(np.zeros(3))
        v.set_angular_velocity(np.zeros(3))


def centre_frame():
    p, q = pose(v_gb)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = C.quat_to_mat(q), p
    T = T @ T_cen_in_gb
    return T[:3, :3], T[:3, 3]


def pad_state():
    """per finger, in the centre frame: inner face |y|, flat-face z range, fingertip z"""
    Rc, pc = centre_frame()
    out = {}
    for k, v in v_sup.items():
        p, q = pose(v)
        w = (C.quat_to_mat(q) @ sup_local[k].T).T + p
        loc = (w - pc) @ Rc
        ay = np.abs(loc[:, 1])
        inner = ay.min()
        face = loc[(ay < inner + 0.0015) & (np.abs(loc[:, 0]) < 0.012)]
        out[k] = dict(inner=float(inner), z0=float(face[:, 2].min()), z1=float(face[:, 2].max()), tip=float(loc[:, 2].max()))
    return out


q0 = robot.get_joint_positions().copy()
q0[:] = 0.0
robot.set_joint_positions(q0)
target = q0.copy()
robot.apply_action(ArticulationAction(joint_positions=target))
t = 0.0


def step(n=1, rec=None):
    global t
    for _ in range(n):
        sim.step(render=False)
        t += dt
        if rec is not None:
            rec()


def set_finger(q):
    target[jd] = q
    robot.apply_action(ArticulationAction(joint_positions=target))


step(int(0.5 / dt))
Rc_rest, pc_rest = centre_frame()
C.log(f"centre frame at rest: pos {np.round(pc_rest, 4)}, finger axis {np.round(Rc_rest[:, 2], 3)}, closing axis {np.round(Rc_rest[:, 1], 3)}")

# ---- 2. air close: gap and pad position vs finger joint angle
table = []
for qd in np.linspace(0.0, Q_CLOSED, 14):
    set_finger(float(qd))
    step(int(0.25 / dt))
    qa = float(robot.get_joint_positions()[jd])
    ps = pad_state()
    table.append(dict(q=round(qa, 4), gap_mm=round((ps[1]["inner"] + ps[2]["inner"]) * 1000, 1),
                      face_z_mm=[round(ps[1]["z0"] * 1000, 1), round(ps[1]["z1"] * 1000, 1)], tip_z_mm=round(ps[1]["tip"] * 1000, 1)))
    C.log(f"  air q {qa:+.3f}: gap {table[-1]['gap_mm']} mm, pad flat face z {table[-1]['face_z_mm']} mm, tip {table[-1]['tip_z_mm']} mm")
set_finger(0.0)
step(int(0.8 / dt))
qs = np.array([r["q"] for r in table])
gaps = np.array([r["gap_mm"] for r in table]) / 1000
order = np.argsort(gaps)
q_contact = float(np.interp(w_close, gaps[order], qs[order]))
fz0 = float(np.interp(q_contact, qs[::-1], np.array([r["face_z_mm"][0] for r in table])[::-1])) / 1000
fz1 = float(np.interp(q_contact, qs[::-1], np.array([r["face_z_mm"][1] for r in table])[::-1])) / 1000
tipz = float(np.interp(q_contact, qs[::-1], np.array([r["tip_z_mm"] for r in table])[::-1])) / 1000
C.log(f"box width {w_close * 1000:.1f} mm -> contact at q {q_contact:+.3f}; pad flat face z {fz0 * 1000:.1f}..{fz1 * 1000:.1f} mm, tip {tipz * 1000:.1f} mm")

# ---- 3. place: fingertip (at contact) at the wall - tip_clear, or --depth past the box face
Rc, pc = centre_frame()
s_tip = (s_face + args.depth) if args.depth is not None else (s_wall - args.tip_clear)
# world X of the centre frame origin such that tip lands at s_tip:  x_c + tipz = s_tip (finger axis = +X)
x_c = s_tip - tipz
cover = (min(s_tip, s_box_in) - max(s_face, x_c + fz0), (x_c + fz0) - s_face, (x_c + fz1) - s_face)
C.log(f"placement: fingertip {(s_tip - s_face) * 1000:.1f} mm past the box face; flat pad face spans "
      f"{cover[1] * 1000:.1f}..{cover[2] * 1000:.1f} mm from the box face (box depth {(s_box_in - s_face) * 1000:.1f} mm); "
      f"pad/box overlap along fingers {cover[0] * 1000:.1f} mm")
# grasp point in thermos-at-yaw coordinates -> desired at (x_c, pc_y, pc_z) i.e. box (s_face..) shifted
# thermos translation (its coordinates above are at yaw, origin 0): x_c -> centre origin, box middle -> pad middle
shift = np.array([pc[0] - x_c, pc[1] - yc, pc[2] - zc])
op, oq = pose(obj)
pp, pq = pose(v_ped)
delta_move = shift - park_shift
set_pose(v_ped, pp + delta_move, pq)
set_pose(obj, op + delta_move, oq)
step(int(0.6 / dt))
p_placed, q_placed = pose(obj)
moved_place = float(np.linalg.norm(p_placed - (op + delta_move)))
C.log(f"placed; thermos settled {moved_place * 1000:.1f} mm from where it was put (0 = no finger/wall contact)")

# ---- 4. close
trace = []


def rec(phase):
    def f():
        Rc_, pc_ = centre_frame()
        p, q = pose(obj)
        trace.append((phase, t, Rc_.T @ (p - pc_), Rc_.T @ C.quat_to_mat(q), p.copy(), float(robot.get_joint_positions()[jd])))
    return f


set_finger(0.0 if args.no_close else Q_CLOSED)
step(int(1.5 / dt), rec("close"))
cl = [r for r in trace if r[0] == "close"]
push = float(np.linalg.norm(cl[-1][4] - p_placed))
q_end = cl[-1][5]
held_close = q_end > Q_CLOSED + 0.03
me = robot.get_measured_joint_efforts()
me = np.asarray(me.cpu().numpy() if hasattr(me, "cpu") else me, dtype=float).reshape(-1)
tau = float(me[jd])
# grip force per pad from virtual work: tau * dq = F * d(gap) (both pads move, gap = sum)
dgdq = float(np.interp(q_end, qs[::-1], np.gradient(gaps, qs)[::-1]))
f_grip = abs(tau / dgdq) if abs(dgdq) > 1e-6 else float("nan")
for r in cl[::18]:
    C.log(f"  close t={r[1]:.2f} q {r[5]:+.3f} thermos {np.round(r[4], 4)}")
C.log(f"closed: q {q_end:+.3f} (contact expected {q_contact:+.3f}, fully closed {Q_CLOSED}); thermos pushed {push * 1000:.1f} mm; "
      f"drive torque {tau:.2f} N·m -> ~{f_grip:.0f} N per pad")

# ---- 5. lift = pedestal drops 15 cm, then hold 5 s
rel0, Rrel0 = cl[-1][2], cl[-1][3]
pp, pq = pose(v_ped)
n = int(1.5 / dt)
for i in range(n):
    set_pose(v_ped, pp - np.array([0, 0, 0.15 * (i + 1) / n]), pq)
    step(1, rec("lift"))
step(int(5.0 / dt), rec("hold"))
C.log(f"after lift: pedestal z {pose(v_ped)[0][2]:.3f} (was {pp[2]:.3f}), thermos z {pose(obj)[0][2]:.4f}, thermos lin vel "
      f"{np.round(np.asarray(obj.get_linear_velocity()), 3)}, gravity view {getattr(sim, 'physics_sim_view', None) and sim.physics_sim_view.get_gravity()}")
lh = [r for r in trace if r[0] in ("lift", "hold")]
slip_lh = float(max(np.linalg.norm(r[2] - rel0) for r in lh))
rot_lh = float(max(np.degrees(np.linalg.norm(Rot.from_matrix(r[3] @ Rrel0.T).as_rotvec())) for r in lh))
z_drop = float(cl[-1][4][2] - lh[-1][4][2])
held_lift = held_close and z_drop < 0.05
C.log(f"lift+hold: thermos dropped {z_drop * 1000:.1f} mm, slip in gripper {slip_lh * 1000:.1f} mm, rotation in gripper {rot_lh:.1f} deg")

# ---- 6. tugs (scene gravity gets the gripper's acceleration, opposite sign)
G = np.array([0, 0, -9.81])
sv = getattr(sim, "physics_sim_view", None)


def set_g(gv):
    import carb
    if sv is not None and hasattr(sv, "set_gravity"):
        sv.set_gravity(carb.Float3(*[float(v) for v in gv]))
    else:
        sc = UsdPhysics.Scene(stage.GetPrimAtPath("/World/PhysicsScene"))
        mag = float(np.linalg.norm(gv))
        sc.GetGravityDirectionAttr().Set(Gf.Vec3f(*[float(v) for v in gv / mag]))
        sc.GetGravityMagnitudeAttr().Set(mag)


Rc, pc = centre_frame()
side = np.cross(Rc[:, 2], [0, 0, 1])
DIRS = {"pull_out": -Rc[:, 2], "push_in": Rc[:, 2], "side": side / np.linalg.norm(side)}
tugs = {}
alive = held_lift
for a in [float(v) for v in args.tugs.split(",") if v]:
    for dn, dv in DIRS.items():
        if not alive:
            tugs[f"{dn}_{a:g}"] = dict(skipped="dropped earlier")
            continue
        r0 = trace[-1]
        set_g(G - a * dv)  # gripper accelerating along dv
        if sv is not None and a == float(args.tugs.split(",")[0]) and dn == "pull_out":
            C.log(f"  gravity during tug: {sv.get_gravity()}")
        step(int(1.0 / dt), rec(f"tug_{dn}_{a:g}"))
        set_g(G)
        step(int(0.5 / dt), rec(f"rest_{dn}_{a:g}"))
        tr = [r for r in trace if r[0] in (f"tug_{dn}_{a:g}", f"rest_{dn}_{a:g}")]
        s_ = float(max(np.linalg.norm(r[2] - r0[2]) for r in tr))
        rr = float(max(np.degrees(np.linalg.norm(Rot.from_matrix(r[3] @ r0[3].T).as_rotvec())) for r in tr))
        dz = float(r0[4][2] - tr[-1][4][2])
        alive = dz < 0.05
        tugs[f"{dn}_{a:g}"] = dict(slip_mm=round(s_ * 1000, 1), rot_deg=round(rr, 1), held=bool(alive))
        C.log(f"  tug {dn} {a:g} m/s^2: slip {s_ * 1000:.1f} mm, rotation {rr:.1f} deg, held {alive}")

t1 = [tugs.get(f"{dn}_1", {}) for dn in DIRS]
crit = {
    "closes_on_box": {"pass": bool(held_close), "q_end": round(q_end, 3), "q_contact_expected": round(q_contact, 3)},
    "push_while_closing_lt_5mm": {"pass": push < 0.005, "mm": round(push * 1000, 1)},
    "lift_hold_slip_lt_1cm": {"pass": bool(held_lift and slip_lh < 0.01), "mm": round(slip_lh * 1000, 1)},
    "lift_hold_tilt_lt_15deg": {"pass": bool(held_lift and rot_lh < 15), "deg": round(rot_lh, 1)},
    "tug_1ms2_slip_lt_1cm": {"pass": bool(all(r.get("held") and r["slip_mm"] < 10 for r in t1)),
                             "slip_mm": {dn: tugs.get(f"{dn}_1", {}).get("slip_mm") for dn in DIRS}},
}
C.write_result(f"g2_gripper_thermos_d{args.delta:g}{('_' + args.tag) if args.tag else ''}", dict(
    **{"pass": all(c["pass"] for c in crit.values())}, criteria=crit,
    setup=dict(delta_deg=args.delta, torque_Nm=drv.GetAttribute("drive:angular:physics:maxForce").Get(),
               box_mu=list(mu_box)[:2], overrides=not args.no_overrides, thermos_kg=round(m_obj, 3),
               box_width_along_closing_mm=round(w_close * 1000, 1), box_depth_along_fingers_mm=round((s_box_in - s_face) * 1000, 1),
               wall_behind_box_face_mm=round((s_wall - s_face) * 1000, 1), pad_box_overlap_mm=round(cover[0] * 1000, 1),
               fingertip_past_box_face_mm=round((s_tip - s_face) * 1000, 1)),
    air_close=table, closed=dict(q=round(q_end, 4), torque_Nm=round(tau, 2), grip_N_per_pad=round(f_grip, 1)),
    lift_hold=dict(drop_mm=round(z_drop * 1000, 1), slip_mm=round(slip_lh * 1000, 1), rot_deg=round(rot_lh, 1)),
    tugs=tugs))
C.close_app()
