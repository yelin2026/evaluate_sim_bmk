"""Microwave door test on the task scene (open_microwave/<level>.usda, microwave standing free on the counter).

  kosmo/physics/run.sh microwave_test.py --mode force     # hand-like forces at the handle, robot deactivated
  kosmo/physics/run.sh microwave_test.py --mode gripper   # G1 + Dex1 pinches the handle and walks it along the arc
                                                          # (stance from mw_reach.py: results/mw_reach_<level>.json)
force:   for each F, door reset to 0 deg, F applied at the handle bar along the door's opening direction (re-aimed
         every step) until 90 deg or 4 s. Plus: breakaway (smallest F that moves the door > 2 deg in 1 s), coasting
         after letting go at 45 deg (pulled with 5 N), drift with no force.
         Pass: <= 10 N opens it to 90 deg within 4 s (not too stiff); 0.5 N does not open it and the door coasts < 30 deg
         after release (not too light / free-swinging); the microwave body slides < 1 cm and tilts < 2 deg at 20 N.
gripper: friction grasp only (no attach), arm gravity feed-forward. Pass: door >= 90 deg, the handle slips < 2 cm in the
         grip (hand frame, from closing until the door reaches 90 deg; the whole-arc slip is reported too), microwave body slides < 1 cm.
"""
import argparse
import json
import math
import sys

sys.path.insert(0, __import__("os").path.dirname(__import__("os").path.abspath(__file__)))
import common as C  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--mode", choices=["force", "gripper"], default="force")
ap.add_argument("--level", default="L0")
ap.add_argument("--forces", default="0.5,1,2,3,5,10,20")
ap.add_argument("--no-overrides", action="store_true")
ap.add_argument("--sweep-s", type=float, default=6.0, help="gripper mode: time to follow the arc 0 -> max angle")
ap.add_argument("--hinge-friction", default=None, help="static,dynamic friction effort of door_hinge (N m)")
ap.add_argument("--rest-s", type=float, default=40.0, help="force mode: untouched door drift test length (episode length)")
ap.add_argument("--gcomp", type=float, default=1.0, help="gripper mode: arm gravity feed-forward gain (0 = off, -1 = sign check)")
ap.add_argument("--tag", default="")
args = ap.parse_args()

app = C.start_app()
import numpy as np  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics  # noqa: E402
from scipy.spatial.transform import Rotation as Rot  # noqa: E402

usd = C.KOSMO / "tasks/open_microwave" / f"{args.level}.usda"
stage = C.open_stage(usd, overrides=not args.no_overrides)
MW = "/World/Objects/Microwave/Model"
DOOR, CAB = f"{MW}/Links/door", f"{MW}/Links/cabinet"

reach = None
with Usd.EditContext(stage, stage.GetSessionLayer()):
    if args.mode == "force":
        stage.GetPrimAtPath("/World/Robot").SetActive(False)
    else:
        rf = C.OUT / f"mw_reach_{args.level}.json"
        reach = json.loads((rf if rf.exists() else C.HERE / "results" / rf.name).read_text())
        gs = reach["gripper_stance"]
        x, y, yaw = gs["stance"]
        rp = stage.GetPrimAtPath("/World/Robot")
        rp.GetReferences().SetReferences([Sdf.Reference(str(C.DEX1_USD))])
    if args.hinge_friction:
        sf, df = [float(v) for v in args.hinge_friction.split(",")]
        hj = stage.GetPrimAtPath(f"{MW}/Joints/door_hinge")
        hj.GetAttribute("physxJointAxis:angular:staticFrictionEffort").Set(sf)
        hj.GetAttribute("physxJointAxis:angular:dynamicFrictionEffort").Set(df)
C.update(5)
if args.mode == "gripper":
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        xf = UsdGeom.Xformable(rp)
        xf.ClearXformOpOrder()
        m = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw)) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(x, y, C.PELVIS_Z))
        xf.AddTransformOp(opSuffix="pose").Set(m)
        rj = UsdPhysics.Joint(stage.GetPrimAtPath("/World/Robot/root_joint"))
        rj.CreateLocalPos0Attr().Set(Gf.Vec3f(x, y, C.PELVIS_Z))
        q = Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw).GetQuat()
        rj.CreateLocalRot0Attr().Set(Gf.Quatf(q.GetReal(), *[float(v) for v in q.GetImaginary()]))
    C.update(5)

# handle + hinge geometry (door link frame / world at t0)
T_door0 = np.array(UsdGeom.Xformable(stage.GetPrimAtPath(DOOR)).ComputeLocalToWorldTransform(0)).T
hp = C.collision_points(stage, f"{DOOR}/Collisions/silver_pull", rel_to=DOOR)
zc = (hp[:, 2].min() + hp[:, 2].max()) / 2
handle_local = (hp.min(0) + hp.max(0)) / 2
j = UsdPhysics.RevoluteJoint(stage.GetPrimAtPath(f"{MW}/Joints/door_hinge"))
T_cab0 = np.array(UsdGeom.Xformable(stage.GetPrimAtPath(CAB)).ComputeLocalToWorldTransform(0)).T
r0 = j.GetLocalRot0Attr().Get()
hinge_cab = np.array(j.GetLocalPos0Attr().Get(), dtype=float)
axis_cab = Rot.from_quat([*r0.GetImaginary(), r0.GetReal()]).as_matrix() @ np.array([1.0, 0, 0])
door_mass = stage.GetPrimAtPath(DOOR).GetAttribute("physics:mass").Get()
cab_mass = stage.GetPrimAtPath(CAB).GetAttribute("physics:mass").Get()
fr = {a: j.GetPrim().GetAttribute(a).Get() for a in ("physxJointAxis:angular:staticFrictionEffort",
                                                      "physxJointAxis:angular:dynamicFrictionEffort",
                                                      "drive:angular:physics:damping", "drive:angular:physics:maxForce")}
C.log(f"door {door_mass:.2f} kg, cabinet {cab_mass:.2f} kg, hinge {fr}")

from isaacsim.core.api import SimulationContext  # noqa: E402
from isaacsim.core.prims import RigidPrim, SingleArticulation  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402

dt = 1.0 / C.PHYSICS_HZ
sim = SimulationContext(physics_dt=dt, rendering_dt=dt, stage_units_in_meters=1.0)
sim.initialize_physics()
sim.play()
mw = SingleArticulation(CAB)
mw.initialize()
d_idx = list(mw.dof_names).index("door_hinge")
door = RigidPrim(DOOR)
door.initialize()

class _CabView:  # cabinet = articulation root: read its pose from the articulation (a 2nd view on it is rejected)
    def get_world_poses(self):
        p, q = mw.get_world_pose()
        return np.asarray([p]), np.asarray([q])


cabv = _CabView()


def pose(v):
    p, q = v.get_world_poses()
    return np.asarray(p, dtype=float).reshape(3), np.asarray(q, dtype=float).reshape(4)


def angle():
    return math.degrees(float(mw.get_joint_positions()[d_idx]))


def handle_world():
    p, q = pose(door)
    return C.quat_to_mat(q) @ handle_local + p


def hinge_world():
    p, q = pose(cabv)
    R = C.quat_to_mat(q)
    return R @ hinge_cab + p, R @ axis_cab


def open_dir():
    h = handle_world()
    hp_, ax = hinge_world()
    t = np.cross(ax, h - hp_)
    return t / np.linalg.norm(t), h


GRAVITY_COMP = []  # callables run before every physics step (gripper mode: arm gravity feed-forward)


def step(n=1, fn=None):
    for _ in range(n):
        for g in GRAVITY_COMP:
            g()
        if fn is not None:
            fn()
        sim.step(render=False)


a_start = None
rest_trace = []
if args.mode == "force":
    for i in range(int(args.rest_s / dt)):
        step(1)
        if i % int(5.0 / dt) == 0:
            rest_trace.append([round(i * dt, 1), round(angle(), 2)])
    rest_drift = angle()
    C.log(f"untouched door over {args.rest_s:.0f} s: {rest_drift:.2f} deg (trace {rest_trace})")
else:
    step(int(1.0 / dt))
cab_p0, cab_q0 = pose(cabv)
C.log(f"door angle at rest {angle():.2f} deg, handle {np.round(handle_world(), 3)}")


def reset_door(deg=0.0):
    mw.set_world_pose(cab_p0, cab_q0)
    qj = mw.get_joint_positions().copy()
    qj[:] = 0.0
    qj[d_idx] = math.radians(deg)
    mw.set_joint_positions(qj)
    mw.set_joint_velocities(np.zeros_like(qj))
    mw.set_linear_velocity(np.zeros(3))
    mw.set_angular_velocity(np.zeros(3))
    step(int(0.3 / dt))


def cab_motion():
    p, q = pose(cabv)
    return float(np.linalg.norm((p - cab_p0)[:2])), C.tilt_deg(q) if True else 0.0


res = {"door_mass_kg": door_mass, "cabinet_mass_kg": cab_mass, "hinge": fr, "lever_m": None}
hp_, ax_ = hinge_world()
h0 = handle_world()
lever = float(np.linalg.norm(np.cross(ax_, h0 - hp_)))
res["lever_m"] = round(lever, 3)
tilt0 = C.tilt_deg(cab_q0)

if args.mode == "force":
    pulls = {}
    for F in [float(v) for v in args.forces.split(",")]:
        reset_door(0.0)
        t, t90, max_slide, max_tilt = 0.0, None, 0.0, 0.0

        def pull():
            d, h = open_dir()
            door.apply_forces_and_torques_at_pos(forces=np.asarray([d * F]), positions=np.asarray([h]), is_global=True)

        while t < 4.0:
            step(1, pull)
            t += dt
            sl, tl = cab_motion()
            max_slide, max_tilt = max(max_slide, sl), max(max_tilt, abs(tl - tilt0))
            if angle() >= 90.0:
                t90 = t
                break
        a = angle()
        pulls[F] = {"force_n": F, "angle_deg": round(a, 1), "time_to_90_s": round(t90, 2) if t90 else None,
                    "cabinet_slide_mm": round(max_slide * 1000, 1), "cabinet_tilt_deg": round(max_tilt, 2)}
        C.log(f"pull {F} N: {a:.1f} deg after {t:.2f} s (90 deg at {t90}), cabinet slide {max_slide * 1000:.1f} mm, "
              f"tilt {max_tilt:.2f} deg")
    # breakaway: 1 s per force level
    brk = None
    for F in np.arange(0.25, 6.01, 0.25):
        reset_door(0.0)

        def pull():
            d, h = open_dir()
            door.apply_forces_and_torques_at_pos(forces=np.asarray([d * F]), positions=np.asarray([h]), is_global=True)

        step(int(1.0 / dt), pull)
        if angle() > 2.0:
            brk = float(F)
            break
    C.log(f"breakaway force at the handle: {brk} N (static friction effort {fr['physxJointAxis:angular:staticFrictionEffort']} N m"
          f" / lever {lever:.3f} m = {fr['physxJointAxis:angular:staticFrictionEffort'] / lever:.2f} N)")
    # coast: pull with 5 N to 45 deg, let go
    reset_door(0.0)

    def pull5():
        d, h = open_dir()
        door.apply_forces_and_torques_at_pos(forces=np.asarray([d * 5.0]), positions=np.asarray([h]), is_global=True)

    t = 0.0
    while angle() < 45.0 and t < 4.0:
        step(1, pull5)
        t += dt
    a_rel = angle()
    w_rel = math.degrees(float(mw.get_joint_velocities()[d_idx]))
    step(int(3.0 / dt))
    coast = angle() - a_rel
    C.log(f"released at {a_rel:.1f} deg moving {w_rel:.0f} deg/s -> coasted {coast:.1f} deg")
    # drift with no force from 45 deg
    reset_door(45.0)
    a0 = angle()
    step(int(3.0 / dt))
    drift = angle() - a0
    C.log(f"no force at 45 deg: drift {drift:.2f} deg in 3 s")
    res.update(pulls={str(k): v for k, v in pulls.items()}, breakaway_n=brk, coast={"release_deg": round(a_rel, 1),
               "speed_dps": round(w_rel, 1), "coast_deg": round(coast, 1)}, drift_45_deg=round(drift, 2))
    ok10 = [v for v in pulls.values() if v["force_n"] <= 10 and v["time_to_90_s"] is not None]
    crit = {
        "not_too_stiff_le10N_opens_90": {"pass": len(ok10) > 0, "min_force_n": min((v["force_n"] for v in ok10), default=None)},
        "stays_closed_untouched": {"pass": abs(rest_drift) < 2.0, "drift_deg": round(rest_drift, 2), "secs": args.rest_s,
                                   "trace": rest_trace},
        "not_too_light": {"pass": (pulls.get(0.5, {}).get("angle_deg", 0) < 90 and abs(coast) < 30 and abs(drift) < 2),
                          "angle_at_0.5N": pulls.get(0.5, {}).get("angle_deg"), "coast_deg": round(coast, 1),
                          "drift_deg": round(drift, 2), "breakaway_n": brk},
        "body_stays_at_20N": {"pass": all(v["cabinet_slide_mm"] < 10 and v["cabinet_tilt_deg"] < 2 for v in pulls.values()),
                              "max_slide_mm": max(v["cabinet_slide_mm"] for v in pulls.values()),
                              "max_tilt_deg": max(v["cabinet_tilt_deg"] for v in pulls.values())},
    }
else:
    import g1_kin
    robot = SingleArticulation("/World/Robot")
    robot.initialize()
    names = list(robot.dof_names)
    idx = {n: i for i, n in enumerate(names)}
    FING = ["right_hand_Joint1_1", "right_hand_Joint2_1"]
    lim = robot._articulation_view.get_dof_limits()
    lim = np.asarray(lim.cpu().numpy() if hasattr(lim, "cpu") else lim, dtype=float).reshape(-1, 2)
    hand = RigidPrim("/World/Robot/right_hand_base_link")
    hand.initialize()
    # Gravity feed-forward on the arm/waist joints, like the real G1 controller: the USD arm drives
    # (100 N m/rad, no feed-forward) otherwise sag 5-10 cm with the arm reaching out to the handle.
    comp_idx = [i for i, n_ in enumerate(names) if ("shoulder" in n_ or "elbow" in n_ or "wrist" in n_ or "waist" in n_)]

    def _gcomp():
        g = robot._articulation_view.get_generalized_gravity_forces()
        g = np.asarray(g.cpu().numpy() if hasattr(g, "cpu") else g, dtype=float).reshape(-1)
        eff = np.zeros(len(names))
        eff[comp_idx] = args.gcomp * g[comp_idx]
        robot.set_joint_efforts(eff)

    GRAVITY_COMP.append(_gcomp)
    path = gs["path"]
    pad_off = np.asarray(reach["pad_offset_hand"])
    jp = g1_kin.load(stage, "/World/Robot")
    # pre-grasp: 8 cm back along the approach axis from the first arc pose
    q_g = path[0]["q"]
    T = g1_kin.fk(jp, q_g)
    T_pre = T.copy()
    d_w = T[:3, :3] @ Rot.from_euler("z", -90, degrees=True).as_matrix()[:, 1]  # hand +Y in the pelvis frame
    T_pre[:3, 3] -= 0.08 * d_w
    q_pre, pe, re = g1_kin.ik(jp, T_pre, dict(q_g), iters=150)
    C.log(f"stance {gs['stance']}, arc reachable to {gs['max_theta_deg']} deg; pre-grasp IK {pe * 1000:.1f} mm {re:.1f} deg")
    q = robot.get_joint_positions().copy()
    q[:] = 0.0
    for n_, v in q_pre.items():
        q[idx[n_]] = v
    for jn in FING:
        q[idx[jn]] = lim[idx[jn]][0]
    robot.set_joint_positions(q)
    target = q.copy()
    robot.apply_action(ArticulationAction(joint_positions=target))
    reset_door(0.0)
    step(int(0.5 / dt))

    def move(q_from, q_to, secs, fn=None):
        n = max(1, int(secs / dt))
        for i in range(n):
            s = (i + 1) / n
            s = s * s * (3 - 2 * s)
            for k in q_to:
                target[idx[k]] = q_from[k] * (1 - s) + q_to[k] * s
            robot.apply_action(ArticulationAction(joint_positions=target))
            step(1, fn)

    def pad_centre():
        p, q_ = pose(hand)
        return C.quat_to_mat(q_) @ pad_off + p

    pel = RigidPrim("/World/Robot/pelvis")
    pel.initialize()
    pp_, pq_ = pose(pel)
    ph_, qh_ = pose(hand)
    Tfk = g1_kin.fk(jp, q_pre)
    Rs = Rot.from_euler("z", gs["stance"][2], degrees=True).as_matrix()
    fk_w = Rs @ Tfk[:3, 3] + np.array([gs["stance"][0], gs["stance"][1], C.PELVIS_Z])
    C.log(f"pelvis world {np.round(pp_, 3)} yaw {math.degrees(2 * math.atan2(pq_[3], pq_[0])):.1f}; "
          f"hand world {np.round(ph_, 3)} vs FK palm {np.round(fk_w, 3)}")
    # The arm drives (USD placeholder 100 N m/rad) sag under gravity, so the hand lands several cm below the IK
    # target. Correct like a visual-servo policy would: measure the pad-centre error, shift the IK targets, repeat.
    RZm90 = Rot.from_euler("z", -90, degrees=True).as_matrix()
    T_st = np.eye(4)
    T_st[:3, :3], T_st[:3, 3] = Rs, [gs["stance"][0], gs["stance"][1], C.PELVIS_Z]

    def pad_fk(qd):
        Th = g1_kin.fk(jp, qd)
        Th[:3, :3] = Th[:3, :3] @ RZm90
        return (T_st @ np.r_[Th[:3, :3] @ pad_off + Th[:3, 3], 1.0])[:3]

    def shifted(qd, off_p):
        T = g1_kin.fk(jp, qd)
        T[:3, 3] += off_p
        return g1_kin.ik(jp, T, dict(qd), iters=80)[0]

    q_pre_orig = dict(q_pre)
    # align the offline plan (mw_reach.py, USD at rest) with the handle as simulated: pad target = handle + 1.5 cm out
    n_w = open_dir()[0]
    want_pad = handle_world() + 0.015 * n_w
    off = Rs.T @ (want_pad - pad_fk(q_g))
    off_align = off.copy()
    C.log(f"plan vs simulated handle: {np.round((want_pad - pad_fk(q_g)) * 1000, 1)} mm")
    q_pre_c = shifted(q_pre, off)
    move(q_pre, q_pre_c, 0.6)
    step(int(0.4 / dt))
    q_pre = q_pre_c
    for it in range(3):
        err = pad_fk(q_pre) - pad_centre()
        C.log(f"pre-grasp correction {it}: pad error {np.round(err * 1000, 1)} mm")
        if np.linalg.norm(err) < 0.004:
            break
        off += Rs.T @ err
        q_new = shifted(q_pre_orig, off)
        move(q_pre_c, q_new, 0.6)
        q_pre_c = q_new
        step(int(0.4 / dt))
    q_g_c = shifted(q_g, off)
    move(q_pre_c, q_g_c, 1.0)
    err = pad_fk(q_g) + Rs @ off_align - pad_centre()
    off += Rs.T @ err
    q_g2 = shifted(q_g, off)
    move(q_g_c, q_g2, 0.4)
    step(int(0.3 / dt))
    C.log(f"plan check: FK pad(q_g) - handle {np.round((pad_fk(q_g) - handle_world()) * 1000, 1)} mm, "
          f"target pad - handle {np.round((pad_fk(q_g) + Rs @ off_align - handle_world()) * 1000, 1)} mm, "
          f"actual pad - FK pad(q_g2) {np.round((pad_centre() - pad_fk(q_g2)) * 1000, 1)} mm, "
          f"FK pad(q_g2) - FK pad(q_g) {np.round((pad_fk(q_g2) - pad_fk(q_g)) * 1000, 1)} mm vs offset {np.round(Rs @ off * 1000, 1)}")
    C.log(f"at the handle: pad centre - handle {np.round((pad_centre() - handle_world()) * 1000, 1)} mm "
          f"(target offset applied {np.round(off * 1000, 1)} mm)")
    path_c = []
    for p_ in path:
        qq = shifted(p_["q"], off)
        path_c.append(dict(p_, q=qq))
    path_c[0]["q"] = q_g2
    path = path_c
    for jn in FING:
        target[idx[jn]] = lim[idx[jn]][1]
    robot.apply_action(ArticulationAction(joint_positions=target))
    step(int(1.0 / dt))
    a_closed = angle()
    max_off, max_slide, log_ = 0.0, 0.0, []

    def handle_in_hand():
        p, q_ = pose(hand)
        return C.quat_to_mat(q_).T @ (handle_world() - p)

    h_ref = handle_in_hand()
    max_off_all = [0.0]  # handle position in the hand frame right after closing

    def track():
        global max_off, max_slide
        off = float(np.linalg.norm(handle_in_hand() - h_ref))  # slip of the handle between the pads
        if angle() < 90.0:  # task goal reached at 90 deg; past it the door nears its stop and the hand keeps pulling
            max_off = max(max_off, off)
        max_off_all[0] = max(max_off_all[0], off)
        max_slide = max(max_slide, cab_motion()[0])

    seg = gs["sweep_s"] if "sweep_s" in gs else args.sweep_s / max(1, len(path) - 1)
    for a, b in zip(path[:-1], path[1:]):
        move(a["q"], b["q"], seg, track)
        log_.append([b["theta"], round(angle(), 1)])
    step(int(1.0 / dt), track)
    final = angle()
    C.log(f"arc commanded to {path[-1]['theta']} deg -> door at {final:.1f} deg; handle slip in the grip max {max_off * 1000:.1f} mm up to 90 deg ({max_off_all[0] * 1000:.1f} mm over the whole arc); "
          f"cabinet slide {max_slide * 1000:.1f} mm; track (cmd, door) {log_[::3]}")
    res.update(stance=gs["stance"], arc_cmd_max_deg=path[-1]["theta"], door_final_deg=round(final, 1),
               door_after_close_deg=round(a_closed, 1), handle_slip_in_grip_max_mm=round(max_off * 1000, 1),
               handle_slip_whole_arc_mm=round(max_off_all[0] * 1000, 1),
               cabinet_slide_mm=round(max_slide * 1000, 1), track=log_)
    crit = {"door_ge_90": {"pass": final >= 90.0, "deg": round(final, 1)},
            "grip_kept": {"pass": max_off < 0.02, "handle_slip_to_90deg_mm": round(max_off * 1000, 1),
                          "handle_slip_whole_arc_mm": round(max_off_all[0] * 1000, 1)},
            "body_stays": {"pass": max_slide < 0.01, "slide_mm": round(max_slide * 1000, 1)}}
res["criteria"] = crit
res["pass"] = all(v["pass"] for v in crit.values())
C.write_result(f"microwave_{args.mode}_{args.level}{('_' + args.tag) if args.tag else ''}", dict(res, args=vars(args)))
sim.stop()
C.close_app()
