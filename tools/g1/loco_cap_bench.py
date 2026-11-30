"""Locomotion capability bench for the walking G1 (GEAR-SONIC + the runner's base_goal), store / hotel situations.

One Isaac process, flat ground plus primitive obstacles; every test starts from a fresh standing robot, drives it with a
fixed script (no LLM, no perception) and prints a [CAP] line with its measurements and pass / fail against fixed
criteria. Same controller stack as tools/g1/run_episode.py --base floating: SonicLoco (direct arms, kp x6, 3 rad/s
upper-body slew), BaseGoal at the 25 Hz control rate, BMK 6 canonical physics at 200 Hz.

  python3 tools/g1/loco_cap_bench.py --tests all --out cap.jsonl

tests (ids, --tests is a comma list of ids or prefixes; "all"):
  corridor_W   walk 5 m down a corridor of inner width W (1.0 / 0.8 / 0.7 / 0.6 m)          pass: done, no wall contact
               (_tuck: same with the arms in the carry pose, hands inside the shoulder width)
  door_*       goal 2 m behind a wall with a 0.8 m opening, from aligned / offset / angled starts   pass: done, no contact
  obstacle     shelf block (0.6 x 0.6 m) on the straight line to a goal 4 m ahead              pass: done, no contact
  approach_*   short goals (side 0.3, back 0.3, forward 0.15, diagonal + 30 deg, turn 180)   pass: done <= 10 s
  squat_H / kneel   planner squat at height H (or default) / kneel, hold 6 s, stand up       pass: pelvis drop
                                                                                               (>= 0.10 m), no fall, back up <= 4 s
  bend_*       bend forward at the waist (pitch P deg) with the arms hanging, standing or squatting (planner
               squat height H), hold 5 s, straighten                    pass: no fall, tilt <= 30 deg, palm reach
               reported (lowest palm height above the floor, forward reach from the pelvis)
  ramp_D       walk up a D-degree ramp (5 / 8 / 12) onto a platform                           pass: done, no fall
  sill_H       cross a door sill H cm high (2 / 4)                                            pass: done, no fall
  push_*       lateral velocity kick 0.4 / 0.8 m/s while standing / walking                   pass: no fall
  carry        tray pose (forearms forward, palms 0.28 m ahead), walk 3 m then turn 90 deg,  pass: palm z range <= 4 cm,
               carry stabiliser on (carry_raw: same without it)                              palm tilt <= 10 deg
  carry_hang   the former carry pose (elbow 83 deg = arms hanging almost straight on the G1), no stabiliser:
               palm numbers reported only (no arm joint can raise a straight hanging palm)    pass: no fall
Contacts: PhysX contact reports on the obstacle colliders; only robot links touching walls / blocks / door frames
count (ramps and sills are walked on).
"""
import argparse
import json
import math
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
ap = argparse.ArgumentParser()
ap.add_argument("--usd", default="/geniesim_assets/robot/unitree_g1/g1-29dof_wholebody_dex1/g1_29dof_with_dex1_rev_1_0.usd")
ap.add_argument("--models", default="/geniesim_assets/robot/unitree_g1/sonic")
ap.add_argument("--tests", default="all")
ap.add_argument("--out", default="")
ap.add_argument("--arm-kp-scale", type=float, default=6.0)
ap.add_argument("--trace", action="store_true", help="posture tests: print pelvis z / reference z / tilt every 0.2 s")
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({"headless": True})
for _p in (os.environ.get("SONIC_PYLIBS", "/workspace/output/pylibs_sonic"),):
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.append(_p)
import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from omni.physx import get_physx_simulation_interface  # noqa: E402
from pxr import Gf, PhysicsSchemaTools, PhysxSchema, UsdGeom, UsdPhysics, UsdShade  # noqa: E402
from isaacsim.core.api import SimulationContext  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from bmk import sim_settings  # noqa: E402
from tools.g1 import sonic as S  # noqa: E402
from tools.g1.arm_ik import ArmKin, WAIST, arm_joints  # noqa: E402
from tools.g1.carry_level import CarryLevel  # noqa: E402
from tools.g1.base_goal import BaseGoal, compose, rel  # noqa: E402
from tools.g1 import nav as NAV  # noqa: E402

DEBUG = os.environ.get("CAP_DEBUG") == "1"
CTRL_EVERY = 2                       # BaseGoal at 25 Hz = every 2nd SONIC tick (50 Hz), like the runner
VEL_LO, VEL_HI = [-0.3, -0.3, -0.8], [0.8, 0.3, 0.8]    # overwritten from configs/g1_interface.yaml below
try:
    import yaml
    lim = yaml.safe_load(open(ROOT / "configs/g1_interface.yaml"))["action"]["limits"]["base_vel"]
    VEL_LO, VEL_HI = [lim[k][0] for k in ("vx", "vy", "wz")], [lim[k][1] for k in ("vx", "vy", "wz")]
except Exception as e:  # noqa: BLE001
    print(f"[CAP] interface limits not read ({e}); using {VEL_LO} .. {VEL_HI}", flush=True)

ZONE = 40.0                          # tests run in separate zones along y, every zone has its own obstacles

omni.usd.get_context().new_stage()
stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
scene = UsdPhysics.Scene.Define(stage, "/World/physics")
scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
scene.CreateGravityMagnitudeAttr(9.81)
mat = UsdShade.Material.Define(stage, "/World/ground_mat")
pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
pm.CreateStaticFrictionAttr(1.0)
pm.CreateDynamicFrictionAttr(1.0)
pm.CreateRestitutionAttr(0.0)
PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim()).CreateFrictionCombineModeAttr("max")
plane = UsdGeom.Mesh.Define(stage, "/World/ground")
plane.CreatePointsAttr([(-50, -50, 0), (50, -50, 0), (50, 1200, 0), (-50, 1200, 0)])
plane.CreateFaceVertexCountsAttr([4])
plane.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
UsdPhysics.CollisionAPI.Apply(plane.GetPrim())
UsdShade.MaterialBindingAPI.Apply(plane.GetPrim()).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")

N_BOX = [0]


def box(kind, center, size, pitch_deg=0.0, yaw_deg=0.0):
    """Static box collider. kind: 'hit' (touching it counts as a collision) or 'walk' (ramp / sill / platform)."""
    N_BOX[0] += 1
    c = UsdGeom.Cube.Define(stage, f"/World/obs/{kind}_{N_BOX[0]}")
    c.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(c)
    xf.AddTranslateOp().Set(Gf.Vec3d(*center))
    xf.AddRotateXYZOp().Set(Gf.Vec3f(0.0, -pitch_deg, yaw_deg))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")
    if kind == "hit":
        PhysxSchema.PhysxContactReportAPI.Apply(c.GetPrim()).CreateThresholdAttr().Set(0.0)


ACTORS = {}


def actor(name, size, start):
    """Kinematic box (a person / a cart rolling in) moved by the test through its translate op; touching it counts."""
    c = UsdGeom.Cube.Define(stage, f"/World/obs/hit_{name}")
    c.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(c)
    op = xf.AddTranslateOp()
    op.Set(Gf.Vec3d(*start))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    rb = UsdPhysics.RigidBodyAPI.Apply(c.GetPrim())
    rb.CreateKinematicEnabledAttr().Set(True)
    PhysxSchema.PhysxContactReportAPI.Apply(c.GetPrim()).CreateThresholdAttr().Set(0.0)
    ACTORS[name] = op
    return op


# ---------------------------------------------------------------- test definitions (zone index -> y offset)
TESTS = []


def test(tid, zone, kind, **kw):
    TESTS.append(dict(id=tid, zone=zone, kind=kind, y0=zone * ZONE, **kw))


z = 0
for W in (1.0, 0.8, 0.7, 0.6):
    y0 = z * ZONE
    for s in (-1, 1):
        box("hit", (2.8, y0 + s * (W / 2 + 0.05), 0.6), (5.0, 0.1, 1.2))
    test(f"corridor_{W:.1f}", z, "goal", start=(0, 0, 0), goal_world=(5.0, 0, 0), timeout=30.0, width=W)
    test(f"nav_corridor_{W:.1f}", z, "goal", start=(0, 0, 0), goal_world=(5.0, 0, 0), timeout=60.0, width=W, nav=True)
    if W <= 0.8:
        test(f"corridor_{W:.1f}_tuck", z, "goal", start=(0, 0, 0), goal_world=(5.0, 0, 0), timeout=30.0, width=W,
             arms="carry")
    z += 1
y0 = z * ZONE                     # door: wall at x = 2.0, opening 0.8 m centred on y = 0
for s in (-1, 1):
    box("hit", (2.0, y0 + s * (0.4 + 1.5), 1.0), (0.1, 3.0, 2.0))
for tid, st in (("door_aligned", (0, 0, 0)), ("door_offset", (0, 0.5, 0)), ("door_angled", (0.6, -1.0, 40))):
    test(tid, z, "goal", start=st, goal_world=(4.0, 0, 0), timeout=30.0)
    test("nav_" + tid, z, "goal", start=st, goal_world=(4.0, 0, 0), timeout=40.0, nav=True)
z += 1
y0 = z * ZONE
box("hit", (2.0, y0, 0.5), (0.6, 0.6, 1.0))
test("obstacle", z, "goal", start=(0, 0, 0), goal_world=(4.0, 0, 0), timeout=30.0)
test("nav_obstacle", z, "goal", start=(0, 0, 0), goal_world=(4.0, 0, 0), timeout=40.0, nav=True)
z += 1
y0 = z * ZONE                     # U-turn: a 2.4 m wall between the start and a goal behind it, facing back
box("hit", (1.5, y0, 0.6), (0.2, 2.4, 1.2))
test("nav_uturn", z, "goal", start=(0, 0, 0), goal_world=(3.0, 0, 180), timeout=50.0, nav=True)
z += 1
y0 = z * ZONE                     # a person (0.5 x 0.5 x 1.7 m) crosses the path at x = 2.2 at 0.8 m/s from t = 1.5 s
actor("person", (0.5, 0.5, 1.7), (2.2, y0 - 3.0, 0.86))
test("nav_person", z, "goal", start=(0, 0, 0), goal_world=(4.5, 0, 0), timeout=50.0, nav=True,
     move=("person", lambda t: (2.2, -3.0 + 0.8 * max(0.0, t - 1.5), 0.86)))
test("person_basegoal", z, "goal", start=(0, 0, 0), goal_world=(4.5, 0, 0), timeout=30.0,
     move=("person", lambda t: (2.2, -3.0 + 0.8 * max(0.0, t - 1.5), 0.86)))
z += 1
y0 = z * ZONE                     # 2.4 m aisle; a cart (0.6 x 1.0) rolls into its middle at t = 2-3 s and stays
for s_ in (-1, 1):
    box("hit", (3.0, y0 + s_ * 1.25, 0.6), (6.0, 0.1, 1.2))
actor("cart", (1.0, 0.6, 1.0), (2.8, y0 + 3.0, 0.5))
test("nav_cart_rolls_in", z, "goal", start=(0, 0, 0), goal_world=(5.5, 0, 0), timeout=50.0, nav=True,
     move=("cart", lambda t: (2.8, 3.0 - 3.0 * min(1.0, max(0.0, t - 2.0)), 0.5)))
z += 1
for tid, g in (("approach_side", (0, 0.3, 0)), ("approach_back", (-0.3, 0, 0)), ("approach_fwd15", (0.15, 0, 0)),
               ("approach_diag", (0.4, 0.2, 30)), ("approach_turn180", (0, 0, 180))):
    test(tid, z, "goal", start=(0, 0, 0), goal_rel=g, timeout=15.0, limit=10.0)
z += 1
for tid, mode, h in (("squat_default", 4, -1.0), ("squat_0.6", 4, 0.6), ("squat_0.5", 4, 0.5), ("squat_0.4", 4, 0.4),
                     ("kneel", 5, -1.0), ("kneel_one", 6, -1.0)):
    test(tid, z, "posture", mode=mode, height=h)
z += 1
for tid, P, h in (("bend_stand_15", 15, None), ("bend_stand_30", 30, None), ("bend_squat0.6_30", 30, 0.6),
                  ("bend_squat0.5_30", 30, 0.5), ("bend_kneel_30", 30, "kneel")):
    test(tid, z, "bend", pitch=P, height=h)
z += 1
for D in (5, 8, 12):
    y0 = z * ZONE
    a, L, th = math.radians(D), 3.0, 0.1
    H = L * math.tan(a)              # ramp from x = 1 (ground) to x = 1 + L (height H), top surface = walking surface
    box("walk", (1.0 + L / 2 + math.sin(a) * th / 2, y0, H / 2 - math.cos(a) * th / 2), (L / math.cos(a), 1.6, th),
        pitch_deg=D)
    box("walk", (1.0 + L + 1.5, y0, H / 2), (3.0, 1.6, H))     # platform, top at H
    test(f"ramp_{D}", z, "goal", start=(0, 0, 0), goal_world=(1.0 + L + 1.2, 0, 0), timeout=30.0)
    if D in (8, 12):
        test(f"nav_ramp_{D}", z, "goal", start=(0, 0, 0), goal_world=(1.0 + L + 1.2, 0, 0), timeout=40.0, nav=True,
             expect="done" if D == 8 else "no_path")
    z += 1
for Hc in (2, 4):
    y0 = z * ZONE
    box("walk", (1.5, y0, Hc / 200.0), (0.1, 1.6, Hc / 100.0))
    test(f"sill_{Hc}", z, "goal", start=(0, 0, 0), goal_world=(3.0, 0, 0), timeout=25.0)
    z += 1
for tid, v, walk in (("push_stand_0.4", 0.4, False), ("push_stand_0.8", 0.8, False),
                     ("push_walk_0.4", 0.4, True), ("push_walk_0.8", 0.8, True)):
    test(tid, z, "push", v=v, walk=walk)
z += 1
test("carry", z, "carry", level=True, pose="tray")
test("carry_raw", z, "carry", level=False, pose="tray")
test("carry_hang", z, "carry", level=False, pose="hang")

sel = [t for t in TESTS if args.tests == "all" or any(t["id"].startswith(p) for p in args.tests.split(","))]
print(f"[CAP] tests: {[t['id'] for t in sel]}", flush=True)

# ---------------------------------------------------------------- robot + physics
robot_prim = stage.DefinePrim("/World/Robot", "Xform")
robot_prim.GetReferences().AddReference(args.usd)
xf = UsdGeom.Xformable(robot_prim)
xf.ClearXformOpOrder()
xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble, "mount").Set(Gf.Vec3d(0, 0, S.ROOT_Z))
S.configure_usd(stage, "/World/Robot")
for _ in range(5):
    app.update()
SETTINGS = dict(sim_settings.canonical("floating"), physics_dt=S.PHYSICS_DT, rendering_dt=S.CONTROL_DT)
sim_settings.apply_carb_settings(SETTINGS)
sim = SimulationContext(physics_dt=S.PHYSICS_DT, rendering_dt=S.CONTROL_DT, stage_units_in_meters=1.0)
print("[CAP] physics", sim_settings.apply_physics_settings(stage, SETTINGS), flush=True)
sim.initialize_physics()
sim.play()
robot = SingleArticulation("/World/Robot")
robot.initialize()
names = list(robot.dof_names)
idx = {n: i for i, n in enumerate(names)}
S.configure_gains(robot, "rax", "train", args.arm_kp_scale)
loco = S.SonicLoco(args.models, names, arm_mode="direct")
loco.bend_gain_hook = S.bend_gain_hook(robot)
kin = ArmKin(stage, "/World/Robot")
sim_if = get_physx_simulation_interface()
CARRY = {"left_shoulder_pitch_joint": 8.6, "left_shoulder_roll_joint": 6.9, "left_elbow_joint": 83.1,
         "right_shoulder_pitch_joint": 8.6, "right_shoulder_roll_joint": -6.9, "right_elbow_joint": 83.1}


def yaw_of(q):
    return math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))


class Run:
    """One test episode: reset, then tick() = one SONIC step (4 physics steps) with contact / fall bookkeeping."""

    def __init__(self, x, y, yaw_deg, arms=None):
        self.q0 = robot.get_joint_positions().copy()
        for k, n in enumerate(S.SONIC_ORDER):
            self.q0[idx[n]] = float(S.DEFAULT[k])
        for n, d in (arms or {}).items():
            self.q0[idx[n]] = math.radians(d)
        h = math.radians(yaw_deg)
        robot.set_world_pose(position=np.array([x, y, S.ROOT_Z]),
                             orientation=np.array([math.cos(h / 2), 0, 0, math.sin(h / 2)]))
        robot.set_joint_positions(self.q0)
        robot.set_joint_velocities(np.zeros(len(names)))
        robot.set_linear_velocity(np.zeros(3))
        robot.set_angular_velocity(np.zeros(3))
        loco.wbc.set_posture(S.IDLE, -1.0)
        robot.apply_action(ArticulationAction(joint_positions=loco.hold(self.q0)))
        for _ in range(int(0.3 / S.PHYSICS_DT)):
            sim.step(render=False)
        sim_if.get_contact_report()
        self.t, self.n = 0.0, 0
        self.contacts, self.first_contact = {}, None
        self.max_tilt, self.min_z, self.fell = 0.0, 9.0, None
        self.mover, self.y0 = None, y
        self.z_fall = 0.40                # posture tests lower it for kneeling (pelvis ~0.4 m when kneeling)

    def pose(self):
        p, q = robot.get_world_pose()
        return float(p[0]), float(p[1]), float(p[2]), yaw_of(np.asarray(q, float)), np.asarray(q, float)

    def pose2(self):
        x, y, _, yaw, _ = self.pose()
        return (x, y, yaw)

    def tick(self, cmd):
        if self.mover is not None:
            name, f = self.mover
            px, py, pz = f(self.t)
            ACTORS[name].Set(Gf.Vec3d(px, self.y0 + py, pz))
        _, _, _, _, quat = self.pose()
        out = loco.tick(quat, robot.get_angular_velocity(), robot.get_joint_positions(), robot.get_joint_velocities(),
                        np.asarray(cmd, float), self.q0)
        robot.apply_action(ArticulationAction(joint_positions=out))
        for _ in range(4):
            sim.step(render=False)
            hdr, _ = sim_if.get_contact_report()
            for h in hdr:
                a, b = str(PhysicsSchemaTools.intToSdfPath(h.actor0)), str(PhysicsSchemaTools.intToSdfPath(h.actor1))
                if "/World/Robot" in a and "/World/obs/hit" in b:
                    a, b = b, a
                if "/World/obs/hit" in a and "/World/Robot" in b:
                    link = b.split("/")[-1]
                    self.contacts[link] = self.contacts.get(link, 0) + 1
                    if self.first_contact is None:
                        self.first_contact = round(self.t, 2)
        self.t += S.CONTROL_DT
        self.n += 1
        x, y, zz, yaw, q = self.pose()
        g = S.qrot_inv(q, [0, 0, -1.0])
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, -g[2]))))
        self.max_tilt, self.min_z = max(self.max_tilt, tilt), min(self.min_z, zz)
        if self.fell is None and (tilt > 45 or zz < self.z_fall):
            self.fell = round(self.t, 2)
        return tilt, zz

    def base(self):
        return dict(max_tilt=round(self.max_tilt, 1), fell_at=self.fell, contact_at=self.first_contact,
                    contact_links=dict(sorted(self.contacts.items(), key=lambda kv: -kv[1])[:5]))


MB = None


def run_goal(t):
    sx, sy, syaw = t["start"]
    r = Run(sx, t["y0"] + sy, syaw, arms=CARRY if t.get("arms") == "carry" else None)
    for name, op in ACTORS.items():            # actors of other tests parked out of the way
        op.Set(Gf.Vec3d(-30.0, -30.0 - 3 * list(ACTORS).index(name), 0.9))
    if t.get("move"):
        r.mover, r.y0 = t["move"], t["y0"]
        name, f = t["move"]
        ACTORS[name].Set(Gf.Vec3d(f(0.0)[0], t["y0"] + f(0.0)[1], f(0.0)[2]))
    gb = NAV.Navigator(VEL_LO, VEL_HI) if t.get("nav") else BaseGoal(VEL_LO, VEL_HI)
    p0 = r.pose2()
    if "goal_world" in t:
        gx, gy, gyaw = t["goal_world"]
        delta = rel(p0, (gx, t["y0"] + gy, math.radians(gyaw)))
    else:
        dx, dy, dyaw = t["goal_rel"]
        delta = [dx, dy, math.radians(dyaw)]
    nav_info = {}
    if t.get("nav"):
        import time as _time
        t0 = _time.time()
        global MB
        if MB is None:
            MB = NAV.MapBuilder(stage, skip_prefixes=("/World/Robot",))
        bnd = (-2.0, t["y0"] - 4.0, 8.0, t["y0"] + 4.0)
        grid = MB.grid(bnd, r.t)
        t1 = _time.time()
        gb.set(p0, delta, grid, remap=lambda: MB.grid(bnd, r.t))
        nav_info = dict(map_ms=round(1000 * (t1 - t0)), plan_ms=round(1000 * (_time.time() - t1)), nav_state=gb.state,
                        plan_m=round(NAV.path_length(gb.path), 2), waypoints=len(gb.path))
    else:
        gb.set(p0, delta)
    cmd, t_done, path, last = np.zeros(3), None, 0.0, p0[:2]
    stuck_s, stuck_max, hist = 0.0, 0.0, []
    max_dev = 0.0
    while r.t < t["timeout"] and r.fell is None:
        if r.n % CTRL_EVERY == 0:
            cmd = gb.step(r.pose2(), CTRL_EVERY * S.CONTROL_DT)
            if gb.done and t_done is None:
                t_done = round(r.t, 2)
            p = r.pose2()
            path += math.hypot(p[0] - last[0], p[1] - last[1])
            last = p[:2]
            hist.append((r.t, p))
            # stuck: commanding motion but < 5 cm progress over the last 2 s
            old = [h for h in hist if h[0] >= r.t - 2.0]
            moved = math.hypot(p[0] - old[0][1][0], p[1] - old[0][1][1])
            if np.abs(cmd[:2]).max() > 0.1 and r.t > 2.0 and moved < 0.05:
                stuck_s += CTRL_EVERY * S.CONTROL_DT
                stuck_max = max(stuck_max, stuck_s)
            else:
                stuck_s = 0.0
            if "width" in t:
                max_dev = max(max_dev, abs(p[1] - t["y0"]))
            if DEBUG and r.n % 25 == 0:
                print(f"[CAPD] {t['id']} t={r.t:5.2f} pose=({p[0]:+.2f},{p[1] - t['y0']:+.2f},{math.degrees(p[2]):+6.1f}) "
                      f"mode={gb.mode} err={[round(v, 3) for v in gb.err]} cmd={np.round(cmd, 2).tolist()}", flush=True)
            if (t_done is not None and r.t - t_done > 1.0) or gb.blocked:
                break
        r.tick(cmd)
    e = gb.err
    res = dict(r.base(), done=t_done is not None, t_done=t_done, err_xy=round(math.hypot(e[0], e[1]), 3),
               err_yaw_deg=round(math.degrees(e[2]), 1), path_m=round(path, 2), stuck_max_s=round(stuck_max, 1),
               blocked_at=round(r.t, 2) if gb.blocked else None, **nav_info)
    if t.get("nav"):
        res.update(nav_end=gb.state, replans=gb.replans, events=gb.events[:6])
    if "width" in t:
        res["max_lateral_dev"] = round(max_dev, 3)
    lim_t = t.get("limit", t["timeout"])
    res["pass"] = bool(res["done"] and t_done <= lim_t and r.fell is None and not r.contacts)
    if t.get("expect") == "no_path":
        res["pass"] = bool(t.get("nav") and gb.state == "no_path" and not r.contacts and r.fell is None)
    return res


def run_posture(t):
    r = Run(0.0, t["y0"], 0.0)
    if t["mode"] in S.KNEEL_MODES:
        r.z_fall = 0.25
    for _ in range(int(1.0 / S.CONTROL_DT)):
        r.tick((0, 0, 0))
    z_stand = r.pose()[2]
    loco.wbc.set_posture(t["mode"], t["height"])
    zs = []
    for k in range(int(6.0 / S.CONTROL_DT)):
        tilt, zz = r.tick((0, 0, 0))
        zs.append(zz)
        if args.trace and k % 5 == 0:
            print(f"[TR] {t['id']} t={r.t:.1f} z={zz:.3f} ref_z={float(loco.wbc.motion.pos[loco.wbc.cur][2]):.3f} "
                  f"tilt={tilt:.1f}", flush=True)
    tilt_hold = r.max_tilt
    z_low = float(np.mean(zs[-50:]))
    loco.wbc.set_posture(S.IDLE, -1.0)
    t_up = None
    for _ in range(int(5.0 / S.CONTROL_DT)):
        r.tick((0, 0, 0))
        if t_up is None and r.pose()[2] > z_stand - 0.03:
            t_up = round(r.t - 7.0, 2)
    x, y, _, _, _ = r.pose()
    drop = z_stand - z_low
    res = dict(r.base(), z_stand=round(z_stand, 3), z_low=round(z_low, 3), drop=round(drop, 3),
               z_min=round(min(zs), 3), tilt_hold=round(tilt_hold, 1), t_up=t_up,
               drift=round(math.hypot(x, y - t["y0"]), 3))
    res["pass"] = bool(r.fell is None and drop >= 0.10 and t_up is not None and t_up <= 4.0)
    return res


def run_push(t):
    r = Run(0.0, t["y0"], 0.0)
    cmd = (0.3, 0, 0) if t["walk"] else (0, 0, 0)
    for _ in range(int(3.0 / S.CONTROL_DT)):
        r.tick(cmd)
    v = np.asarray(robot.get_linear_velocity(), float)
    _, _, _, yaw, _ = r.pose()
    v = v + t["v"] * np.array([-math.sin(yaw), math.cos(yaw), 0.0])      # kick to the robot's left
    robot.set_linear_velocity(v)
    x0, y0_, _, _, _ = r.pose()
    r.max_tilt = 0.0
    for _ in range(int(4.0 / S.CONTROL_DT)):
        r.tick(cmd)
    x, y, _, _, _ = r.pose()
    res = dict(r.base(), side_step=round(abs(y - y0_), 3))
    res["pass"] = r.fell is None
    return res


def palm_world(r):
    x, y, zz, yaw, q = r.pose()
    R = np.array(S.quat_to_R(q)) if hasattr(S, "quat_to_R") else None
    if R is None:
        w, a, b, c = q
        R = np.array([[1 - 2 * (b * b + c * c), 2 * (a * b - c * w), 2 * (a * c + b * w)],
                      [2 * (a * b + c * w), 1 - 2 * (a * a + c * c), 2 * (b * c - a * w)],
                      [2 * (a * c - b * w), 2 * (b * c + a * w), 1 - 2 * (a * a + b * b)]])
    qj = robot.get_joint_positions()
    cz, sz = math.cos(-yaw), math.sin(-yaw)
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1.0]])
    out = []
    for side in ("left", "right"):
        T = kin.fk(side, {n: float(qj[idx[n]]) for n in WAIST + arm_joints(side)})
        out.append((R @ T[:3, 3] + np.array([x, y, zz]), Rz @ R @ T[:3, :3]))   # orientation in the heading frame
    return out


def palm_parts(r):
    """per side: (pelvis z, palm z with the commanded arm joints, palm z with the measured ones)"""
    x, y, zz, yaw, q = r.pose()
    w, a, b, c = q
    R = np.array([[1 - 2 * (b * b + c * c), 2 * (a * b - c * w), 2 * (a * c + b * w)],
                  [2 * (a * b + c * w), 1 - 2 * (a * a + c * c), 2 * (b * c - a * w)],
                  [2 * (a * c - b * w), 2 * (b * c + a * w), 1 - 2 * (a * a + b * b)]])
    qj = robot.get_joint_positions()
    out = []
    for side in ("left", "right"):
        jm = {n: float(qj[idx[n]]) for n in WAIST + arm_joints(side)}
        jc = dict(jm)
        for n in arm_joints(side):
            jc[n] = float(r.q0[idx[n]])
        out.append((zz, zz + (R @ kin.fk(side, jc)[:3, 3])[2], zz + (R @ kin.fk(side, jm)[:3, 3])[2]))
    return out


# tray: G1 elbow 0 is a right angle, so this has the forearms forward and slightly down, palms 0.28 m ahead of and
# 0.08 m above the pelvis (palm height 2.6 cm per 0.1 rad of shoulder pitch: the stabiliser can work)
TRAY = {"left_shoulder_pitch_joint": -11.5, "left_shoulder_roll_joint": 6.9, "left_elbow_joint": 17.2,
        "right_shoulder_pitch_joint": -11.5, "right_shoulder_roll_joint": -6.9, "right_elbow_joint": 17.2}


def run_carry(t):
    r = Run(0.0, t["y0"], 0.0, arms=TRAY if t["pose"] == "tray" else CARRY)
    cl = CarryLevel(kin, names, S.CONTROL_DT, lambda: (*robot.get_world_pose(), robot.get_linear_velocity(),
                                                         robot.get_angular_velocity()), stage)
    for _ in range(int(1.0 / S.CONTROL_DT)):
        r.tick((0, 0, 0))
    if t.get("level"):                       # on once standing (reference = the robot as it stands now)
        cl.set(("left", "right"))
        loco.arm_post = cl
        for _ in range(int(0.5 / S.CONTROL_DT)):
            r.tick((0, 0, 0))
    ref = palm_world(r)
    zs, tilts = [], []
    parts = []
    gb = BaseGoal(VEL_LO, VEL_HI)
    for leg in ((3.0, 0, 0), (0, 0, math.radians(90))):
        gb.set(r.pose2(), leg)
        cmd, t0 = np.zeros(3), r.t
        while r.t - t0 < 20 and r.fell is None:
            if r.n % CTRL_EVERY == 0:
                cmd = gb.step(r.pose2(), CTRL_EVERY * S.CONTROL_DT)
                if gb.done:
                    break
            r.tick(cmd)
            pw = palm_world(r)
            parts.append(palm_parts(r))
            if args.trace and r.n % 5 == 0:
                pp = parts[-1]
                print(f"[TR] carry t={r.t:.2f} pel={pp[0][0]:.3f} cmdL={pp[0][1]:.3f} meaL={pp[0][2]:.3f} "
                      f"cmdR={pp[1][1]:.3f} meaR={pp[1][2]:.3f} tiltL={tilts[-2] if tilts else 0:.1f}", flush=True)
            for k in range(2):
                zs.append(pw[k][0][2] - ref[k][0][2])
                # palm tilt: rotation angle of the palm (heading frame) relative to the start
                c = (np.trace(ref[k][1].T @ pw[k][1]) - 1.0) / 2.0
                tilts.append(math.degrees(math.acos(max(-1.0, min(1.0, float(c))))))
    loco.arm_post = None
    res = dict(r.base(), palm_z_range=round(float(np.ptp(zs)), 3), palm_tilt_max=round(float(np.max(tilts)), 1),
               done=bool(gb.done), t=round(r.t, 1))
    if parts:
        P = np.array(parts)          # N x 2 x 3
        res["ptp_pelvis"] = round(float(np.ptp(P[:, 0, 0])), 3)
        res["ptp_palm_cmd"] = [round(float(np.ptp(P[:, k, 1])), 3) for k in range(2)]
        res["ptp_palm_meas"] = [round(float(np.ptp(P[:, k, 2])), 3) for k in range(2)]
        res["ptp_track"] = [round(float(np.ptp(P[:, k, 2] - P[:, k, 1])), 3) for k in range(2)]
    if t["pose"] == "hang":
        res["pass"] = bool(r.fell is None and gb.done)
    else:
        res["pass"] = bool(r.fell is None and gb.done and res["palm_z_range"] <= 0.04 and res["palm_tilt_max"] <= 10)
    return res


HANG = {"left_shoulder_pitch_joint": -20.0, "right_shoulder_pitch_joint": -20.0,
        "left_elbow_joint": 0.0, "right_elbow_joint": 0.0}


def run_bend(t):
    """Arms hanging slightly forward; optional squat / kneel first, then the waist pitch reference goes to P deg
    (upper-body slew 3 rad/s), hold 5 s, back to 0, stand up. Palm = lowest of the two palms (world z, floor 0)."""
    r = Run(0.0, t["y0"], 0.0, arms=HANG)
    if t["height"] == "kneel":
        r.z_fall = 0.25
    for _ in range(int(1.0 / S.CONTROL_DT)):
        r.tick((0, 0, 0))
    x0, y0_, z_stand, _, _ = r.pose()
    if t["height"] is not None:
        loco.wbc.set_posture(*((5, -1.0) if t["height"] == "kneel" else (4, t["height"])))
        for _ in range(int(3.0 / S.CONTROL_DT)):
            r.tick((0, 0, 0))
    wp = idx["waist_pitch_joint"]
    loco.waist_direct = True
    r.q0[wp] = math.radians(t["pitch"])
    pz, px, tilt_hold, wq = [], [], 0.0, []
    for _ in range(int(5.0 / S.CONTROL_DT)):
        tilt, _ = r.tick((0, 0, 0))
        tilt_hold = max(tilt_hold, tilt)
        pw = palm_world(r)
        x, y, _, yaw, _ = r.pose()
        k = min(range(2), key=lambda s_: pw[s_][0][2])
        pz.append(float(pw[k][0][2]))
        px.append(float((pw[k][0][0] - x) * math.cos(yaw) + (pw[k][0][1] - y) * math.sin(yaw)))
        wq.append(float(robot.get_joint_positions()[wp]))
        if args.trace and r.n % 10 == 0:
            print(f"[TR] bend t={r.t:.1f} x={x - x0:+.3f} y={y - y0_:+.3f} tilt={tilt:.1f} "
                  f"wp={math.degrees(wq[-1]):.1f} int={math.degrees(loco.wp_int):.1f}", flush=True)
    r.q0[wp] = 0.0
    for _ in range(int(1.5 / S.CONTROL_DT)):
        r.tick((0, 0, 0))
    loco.waist_direct = False
    loco.wbc.set_posture(S.IDLE, -1.0)
    for _ in range(int(3.0 / S.CONTROL_DT)):
        r.tick((0, 0, 0))
    x, y, zz, _, _ = r.pose()
    res = dict(r.base(), palm_z_min=round(min(pz), 3), palm_z_hold=round(float(np.mean(pz[-25:])), 3),
               palm_fwd=round(float(np.mean(px[-25:])), 3), waist_pitch_deg=round(math.degrees(np.mean(wq[-25:])), 1),
               tilt_hold=round(tilt_hold, 1), stood_up=bool(zz > z_stand - 0.03),
               drift=round(math.hypot(x - x0, y - y0_), 3))
    res["pass"] = bool(r.fell is None and tilt_hold <= 30 and res["stood_up"])
    return res


RUN = dict(goal=run_goal, posture=run_posture, push=run_push, carry=run_carry, bend=run_bend)
results = []
outf = open(args.out, "a") if args.out else None
for t in sel:
    try:
        res = RUN[t["kind"]](t)
    except Exception as e:  # noqa: BLE001
        res = dict(error=repr(e), **{"pass": False})
    rec = dict(id=t["id"], **res)
    results.append(rec)
    print("[CAP] " + json.dumps(rec, ensure_ascii=False), flush=True)
    if outf:
        outf.write(json.dumps(rec, ensure_ascii=False) + "\n")
        outf.flush()
print(f"[CAP] SUMMARY {sum(r['pass'] for r in results)}/{len(results)} pass: "
      + ", ".join(f"{r['id']}={'P' if r['pass'] else 'F'}" for r in results), flush=True)
app.close()
