"""Shopping-cart test on the scanned scene floor: push at the handle, and drop the three drinks into the basket.

  kosmo/physics/run.sh cart_test.py                 # task scene cart_drinks_to_cart/L0, overrides on
  options: --level L0, --forces 10,20,30,40, --no-overrides, --caster-mu 0.08, --mass 12, --tag name

The task USD is opened as is (scene collision mesh = floor, default PhysX material), the robot is deactivated in the
session layer, physics_overrides.usda is the session sublayer. 120 Hz CPU PhysX.
 push:  for each force F, the cart is reset to its start pose and pushed by two "hands" on the handle bar (+-15 cm,
        0.80 m above the floor): F/2 each along the start heading, plus a spring-damper per hand that keeps the bar on the
        straight line and square to it (arms gripping the bar; one world-fixed force at the bar centre is unstable like
        pushing a rope), until it has rolled 1.0 m (max 6 s), then released.
        Pass: 20-40 N roll it 1 m within 5 s; straight (drift < 5 cm, yaw < 5 deg) with < 10 N lateral hand force;
        no tipping (tilt < 5 deg, wheels stay on the floor); coasting after release < 1.5 m.
 drop:  the cart stands still, each drink is dropped from 15 cm above the rim (upright, then lying) at three spots
        over the basket. Pass: all six drops end inside the basket (between the walls, above the floor, below the rim)
        and at rest; the cart moves < 2 cm.
"""
import argparse
import math
import sys

sys.path.insert(0, __import__("os").path.dirname(__import__("os").path.abspath(__file__)))
import common as C  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--level", default="L0")
ap.add_argument("--forces", default="10,20,30,40")
ap.add_argument("--no-overrides", action="store_true")
ap.add_argument("--caster-mu", type=float, default=None)
ap.add_argument("--mass", type=float, default=None)
ap.add_argument("--skip-drop", action="store_true")
ap.add_argument("--deactivate", default="", help="comma list of simple_collision children to switch off (bisecting)")
ap.add_argument("--chassis-y", type=float, default=None, help="move the chassis box centre (entity y, original -0.36)")
ap.add_argument("--box-floor", action="store_true", help="scene, but the scanned floor mesh replaced by a box at z=0")
ap.add_argument("--flat", action="store_true", help="flat ground box instead of the scene (isolates the cart itself)")
ap.add_argument("--tag", default="")
args = ap.parse_args()

app = C.start_app()
import numpy as np  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom  # noqa: E402

usd = C.KOSMO / "tasks/cart_drinks_to_cart" / f"{args.level}.usda"
if args.flat:
    import importlib.util
    stage = C.new_stage(overrides=False)
    C.ground(stage)
    C.add_robot(stage, xy=(5.0, 5.0))
    for k, xyz in (("cart", (0, 0, 0.4135)), ("grape", (3, 0, 0.1)), ("orange", (3, 0.3, 0.1)), ("cola", (3, 0.6, 0.1))):
        C.add_object(stage, k, xyz, 0.0)
    spec = importlib.util.spec_from_file_location("build_tasks", C.HERE.parent / "build_tasks.py")
    argv, sys.argv = sys.argv, [sys.argv[0]]
    bt = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(bt)
    sys.argv = argv
    bt.add_cart_colliders(stage, "/World/Objects/ShoppingCart/entity")
    if not args.no_overrides:
        C.add_overrides(stage)
    usd = "flat ground"
else:
    stage = C.open_stage(usd, overrides=not args.no_overrides)
CART = "/World/Objects/ShoppingCart/entity"
DRINKS = {"GrapeJuice": "/World/Objects/GrapeJuice/entity", "OrangeJuice": "/World/Objects/OrangeJuice/entity",
          "Cola": "/World/Objects/Cola/entity"}
with Usd.EditContext(stage, stage.GetSessionLayer()):
    stage.GetPrimAtPath("/World/Robot").SetActive(False) if stage.GetPrimAtPath("/World/Robot").IsValid() else None
    for n_ in [x for x in args.deactivate.split(",") if x]:
        stage.GetPrimAtPath(f"{CART}/simple_collision/{n_}").SetActive(False)
    if args.chassis_y is not None:
        stage.GetPrimAtPath(f"{CART}/simple_collision/chassis").GetAttribute("xformOp:translate").Set(
            Gf.Vec3d(-0.05, args.chassis_y, 0))
    if args.box_floor:
        stage.GetPrimAtPath("/World/Aligned/Collision/Mesh").CreateAttribute(
            "physics:collisionEnabled", Sdf.ValueTypeNames.Bool).Set(False)
        C.ground(stage, path="/World/BoxFloor")
    if args.caster_mu is not None:
        m = stage.GetPrimAtPath("/World/PhysicsMaterials/cart_caster")
        m.GetAttribute("physics:staticFriction").Set(args.caster_mu)
        m.GetAttribute("physics:dynamicFriction").Set(args.caster_mu)
    if args.mass is not None:
        stage.GetPrimAtPath(CART).GetAttribute("physics:mass").Set(args.mass)
C.update(5)

# geometry in the cart entity frame (y-up)
HANDLE_LOCAL = np.array([0.385, 0.385, 0.0])
FWD_LOCAL = np.array([-1.0, 0.0, 0.0])  # away from the handle
UP_LOCAL = np.array([0.0, 1.0, 0.0])
WHEELS_LOCAL = np.array([[-0.37, -0.36, 0.14], [-0.37, -0.36, -0.14], [0.17, -0.36, 0.2], [0.17, -0.36, -0.2]])  # 5 cm above the skid bottom
# basket interior (entity frame): x between the end walls, z between the side walls, y floor top .. rim
BASKET = {"x": (-0.39, 0.29), "z": (-0.19, 0.19), "y": (0.07, 0.32)}

from isaacsim.core.api import SimulationContext  # noqa: E402
from isaacsim.core.prims import RigidPrim  # noqa: E402

dt = 1.0 / C.PHYSICS_HZ
sim = SimulationContext(physics_dt=dt, rendering_dt=dt, stage_units_in_meters=1.0)
sim.initialize_physics()
sim.play()


def view(path):
    v = RigidPrim(path)
    v.initialize()
    return v


cart = view(CART)
drinks = {n: view(p) for n, p in DRINKS.items()}


def pose(v):
    p, q = v.get_world_poses()
    return np.asarray(p, dtype=float).reshape(3), np.asarray(q, dtype=float).reshape(4)


def set_pose(v, p, q):
    v.set_world_poses(positions=np.asarray([p]), orientations=np.asarray([q]))
    v.set_velocities(np.zeros((1, 6)))


def step(n=1, fn=None):
    for _ in range(n):
        if fn is not None:
            fn()
        sim.step(render=False)


for c_ in Usd.PrimRange(stage.GetPrimAtPath(CART + "/simple_collision")):
    if c_.IsA(UsdGeom.Gprim):
        xf_ = UsdGeom.Xformable(c_)
        C.log(f"collider {c_.GetName()} ops {xf_.GetXformOpOrderAttr().Get()} world aabb "
              f"{[[round(v, 3) for v in r] for r in C.world_aabb(stage, str(c_.GetPath()))]}")
hp = stage.GetPrimAtPath(CART + "/simple_collision/handle")
C.log(f"handle prim {hp.GetTypeName() if hp else None} defined={hp.IsDefined() if hp else None}")
for i in range(10):
    p, q = pose(cart)
    C.log(f"  settle t={i * 0.1:.1f} cart {np.round(p, 3)} tilt {C.tilt_deg(q, UP_LOCAL):.2f}")
    step(int(0.1 / dt))
p_start, q_start = pose(cart)
R0 = C.quat_to_mat(q_start)
fwd0 = R0 @ FWD_LOCAL
fwd0[2] = 0
fwd0 /= np.linalg.norm(fwd0)
left0 = np.array([-fwd0[1], fwd0[0], 0.0])
floor_z = float((R0 @ WHEELS_LOCAL.T).T[:, 2].min() + p_start[2] - 0.05)
C.log(f"cart at {np.round(p_start, 3)}, forward {np.round(fwd0, 3)}, wheel bottoms z~{floor_z:.3f}, "
      f"handle height {float((R0 @ HANDLE_LOCAL)[2] + p_start[2] - floor_z):.3f} m above the floor")
mass = stage.GetPrimAtPath(CART).GetAttribute("physics:mass").Get()


def yaw_of(q):
    f = C.quat_to_mat(q) @ FWD_LOCAL
    return math.atan2(f[1], f[0])


def wheel_heights(p, q):
    w = (C.quat_to_mat(q) @ WHEELS_LOCAL.T).T + p
    return w[:, 2] - 0.05 - floor_z


results = {}
# ---------------------------------------------------------------- push tests
for F in [float(v) for v in args.forces.split(",")]:
    set_pose(cart, p_start, q_start)
    step(int(0.5 / dt))
    t, d, done_t, v_at_1m = 0.0, 0.0, None, None
    max_tilt, max_lift, max_v = 0.0, 0.0, 0.0
    hist = []

    lat_max = [0.0]

    def push():
        """two hands on the handle bar (+-15 cm): each pushes F/2 forward and holds its point on the straight line
        with a spring-damper (600 N/m, 80 N s/m) sideways and, between the two hands, along the push (so the bar
        cannot turn), like arms gripping the bar; reports the largest such corrective hand force"""
        p, q = pose(cart)
        R = C.quat_to_mat(q)
        v = np.asarray(cart.get_velocities()).reshape(6)
        forces, points, hs, h0s, vhs = [], [], [], [], []
        for side in (-0.15, 0.15):
            hs.append(R @ (HANDLE_LOCAL + np.array([0.0, 0.0, side])) + p)
            h0s.append(R0 @ (HANDLE_LOCAL + np.array([0.0, 0.0, side])) + p_start)
            vhs.append(v[:3] + np.cross(v[3:], hs[-1] - p))
        hc, hc0, vc = np.mean(hs, 0), np.mean(h0s, 0), np.mean(vhs, 0)
        for h, h0, vh in zip(hs, h0s, vhs):
            lat = -600.0 * ((h - h0) @ left0) - 80.0 * (vh @ left0)
            # differential stiffness along the push: the two arms resist the bar turning (yaw)
            dfw = -600.0 * (((h - hc) - (h0 - hc0)) @ fwd0) - 80.0 * ((vh - vc) @ fwd0)
            lat_max[0] = max(lat_max[0], float(np.hypot(lat, dfw)))
            forces.append(fwd0 * (F / 2 + dfw) + left0 * lat)
            points.append(h)
        # one wrench per body: resultant force at the body origin + the hands' moment about that origin
        f_tot = np.sum(forces, axis=0)
        tau = np.sum([np.cross(h_ - p, f_) for h_, f_ in zip(points, forces)], axis=0)
        cart.apply_forces_and_torques_at_pos(forces=np.asarray([f_tot]), torques=np.asarray([tau]),
                                             positions=np.asarray([p]), is_global=True)

    while t < 6.0:
        step(1, push)
        t += dt
        p, q = pose(cart)
        d = float((p - p_start) @ fwd0)
        max_tilt = max(max_tilt, C.tilt_deg(q, UP_LOCAL))
        max_lift = max(max_lift, float(wheel_heights(p, q).max()))
        v = np.asarray(cart.get_linear_velocities()).reshape(3)
        max_v = max(max_v, float(np.linalg.norm(v[:2])))
        if int(t / dt) % 12 == 0:
            hist.append([round(t, 2), round(d, 3)])
        if d >= 1.0:
            done_t, v_at_1m = t, float(np.linalg.norm(v[:2]))
            break
    p1, q1 = pose(cart)
    lat = float((p1 - p_start) @ left0)
    dyaw = math.degrees(abs(((yaw_of(q1) - yaw_of(q_start)) + math.pi) % (2 * math.pi) - math.pi))
    # release and coast
    tc = 0.0
    while tc < 4.0:
        step(1)
        tc += dt
        p, q = pose(cart)
        max_tilt = max(max_tilt, C.tilt_deg(q, UP_LOCAL))
    coast = float((pose(cart)[0] - p1) @ fwd0)
    r = {"force_n": F, "distance_m": round(d, 3), "time_to_1m_s": round(done_t, 2) if done_t else None,
         "speed_at_1m_mps": round(v_at_1m, 3) if v_at_1m is not None else None, "max_speed_mps": round(max_v, 3),
         "lateral_drift_cm": round(lat * 100, 2), "yaw_change_deg": round(dyaw, 2), "max_tilt_deg": round(max_tilt, 2),
         "max_wheel_lift_mm": round(max_lift * 1000, 1), "coast_after_release_m": round(coast, 3),
         "max_lateral_hand_force_n": round(lat_max[0], 2), "trace": hist}
    C.log(f"push {F:.0f} N: {d:.3f} m in {done_t if done_t else 6.0:.2f} s, v@1m {v_at_1m}, drift {lat * 100:.1f} cm, "
          f"yaw {dyaw:.1f} deg, lateral hand force max {lat_max[0]:.1f} N, tilt {max_tilt:.2f} deg, wheel lift {max_lift * 1000:.1f} mm, coast {coast:.2f} m")
    results[f"push_{int(F)}N"] = r

# ---------------------------------------------------------------- drop tests
drop = []
if not args.skip_drop:
    set_pose(cart, p_start, q_start)
    step(int(1.0 / dt))
    pc, qc = pose(cart)
    Rc = C.quat_to_mat(qc)
    rim_z = float((Rc @ np.array([0, BASKET["y"][1], 0]))[2] + pc[2])
    spots = [-0.22, -0.05, 0.12]  # along the cart length (entity x)
    for pose_kind in ("upright", "lying"):
        parked = {}
        for k, (n, v) in enumerate(drinks.items()):
            p0, q0 = pose(v)
            parked[n] = (p0, q0)
            # drink half height from its collision points
            pts = C.collision_points(stage, DRINKS[n], rel_to=DRINKS[n])
            Rq = C.quat_to_mat(q0)
            if pose_kind == "lying":
                from scipy.spatial.transform import Rotation as Rot
                Rl = Rc @ Rot.from_euler("x", 90, degrees=True).as_matrix() @ Rc.T  # lie along the cart width
                Rq = Rl @ Rq
            w = (Rq @ pts.T).T
            bottom = float(w[:, 2].min())
            target = Rc @ np.array([spots[k], 0.0, 0.0]) + pc
            target[2] = rim_z + 0.15 - bottom
            set_pose(v, target, C.mat_to_quat(Rq))
            step(int(1.5 / dt))
        step(int(2.0 / dt))
        pc2, qc2 = pose(cart)
        Rc2 = C.quat_to_mat(qc2)
        for n, v in drinks.items():
            p, q = pose(v)
            loc = Rc2.T @ (p - pc2)
            inside = (BASKET["x"][0] < loc[0] < BASKET["x"][1] and BASKET["z"][0] < loc[2] < BASKET["z"][1]
                      and BASKET["y"][0] < loc[1] < BASKET["y"][1] + 0.05)
            spd = float(np.linalg.norm(np.asarray(v.get_linear_velocities()).reshape(3)))
            drop.append({"drink": n, "pose": pose_kind, "local_xyz": [round(float(x), 3) for x in loc],
                         "inside": bool(inside), "speed_mps": round(spd, 3), "at_rest": spd < 0.02})
            C.log(f"drop {pose_kind} {n}: cart-local {np.round(loc, 3)} inside={inside} speed {spd:.3f}")
        cart_moved = float(np.linalg.norm((pc2 - pc)[:2]))
        drop.append({"cart_moved_cm": round(cart_moved * 100, 2), "pose": pose_kind})
        C.log(f"cart moved {cart_moved * 100:.2f} cm during the {pose_kind} drops")
        # take the drinks out again
        for n, v in drinks.items():
            set_pose(v, *parked[n])
        set_pose(cart, p_start, q_start)
        step(int(1.0 / dt))

pushes = [r for r in results.values() if 20 <= r["force_n"] <= 40]
crit = {
    "push_20_40N_rolls_1m": {"pass": all(r["time_to_1m_s"] is not None and r["time_to_1m_s"] <= 5.0 for r in pushes),
                             "times_s": {r["force_n"]: r["time_to_1m_s"] for r in pushes}},
    "straight": {"pass": all(abs(r["lateral_drift_cm"]) < 5 and r["yaw_change_deg"] < 5
                             and r["max_lateral_hand_force_n"] < 10 for r in pushes),
                 "max_lateral_hand_force_n": max(r["max_lateral_hand_force_n"] for r in pushes),
                 "max_drift_cm": max(abs(r["lateral_drift_cm"]) for r in pushes),
                 "max_yaw_deg": max(r["yaw_change_deg"] for r in pushes)},
    "no_tipping": {"pass": all(r["max_tilt_deg"] < 5 and r["max_wheel_lift_mm"] < 10 for r in results.values()),
                   "max_tilt_deg": max(r["max_tilt_deg"] for r in results.values()),
                   "max_wheel_lift_mm": max(r["max_wheel_lift_mm"] for r in results.values())},
    "no_runaway": {"pass": all(r["coast_after_release_m"] < 1.5 for r in pushes),
                   "coast_m": {r["force_n"]: r["coast_after_release_m"] for r in pushes}},
}
if drop:
    ds = [d for d in drop if "drink" in d]
    crit["drops_land_inside"] = {"pass": all(d["inside"] and d["at_rest"] for d in ds),
                                 "inside": f"{sum(d['inside'] for d in ds)}/{len(ds)}"}
    crit["cart_still_on_drop"] = {"pass": all(d["cart_moved_cm"] < 2 for d in drop if "cart_moved_cm" in d),
                                  "moved_cm": [d["cart_moved_cm"] for d in drop if "cart_moved_cm" in d]}
cm = stage.GetPrimAtPath("/World/PhysicsMaterials/cart_caster")
C.write_result(f"cart_{args.level}{('_' + args.tag) if args.tag else ''}", {
    "scene": str(usd), "overrides": not args.no_overrides, "mass_kg": mass,
    "caster_mu": cm.GetAttribute("physics:staticFriction").Get() if cm and cm.IsValid() else None,
    "push": results, "drop": drop, "criteria": crit, "pass": all(v["pass"] for v in crit.values()), "args": vars(args)})
sim.stop()
C.close_app()
