"""Squat + right-arm reach sub-test for the walking G1 (GEAR-SONIC, same stack as run_episode.py --base floating).

Question (12-08, g1-squat-loco): does SONIC itself drift when the G1 reaches with the right arm while squatting
(pelvis 0.55-0.75 m), or do the 34-40 cm seen in the G1 BMK reference runs come from something else (world-fixed
ee servo feedback, the hand pushing on furniture, re-plans)? Flat ground, no furniture, fixed script, deterministic.

Every test: fresh standing robot, settle 1 s, optional planner squat (runner table: planner 0.5 -> pelvis 0.567 m,
0.6 -> 0.640 m), settle 3 s, then the BMK oracle's arm sequence as joint moves planned once in the pelvis frame
(ORACLE_JOINT_GRASP): raise (via point 0.22 m ahead, 0.25 m up), pre (10 cm behind the grasp), grasp, close
(hold), lift 12 cm, hold, home. Cosine-interpolated joint rows, SONIC upper-body slew 3 rad/s, direct arms kp x6.
Variants: target distance, speed x2, a 1.0 kg payload at the palm, a wall the hand pushes 4 cm into (kinematic
box moved in after the plan), waist pitch instead of the squat.

  BMK_GPU=6 python3 tools/g1/squat_reach_bench.py --tests all --out reach.jsonl [--trace]

[REACH] line per test: drift_reach (max pelvis xy displacement from the plan pose until the arm is home),
drift_end (1 s after home), yaw_deg, max_tilt, palm_err (palm vs the planned world grasp point at the end of the
grasp move), contacts. pass: drift_reach < 0.05 m, no fall.
"""
import argparse
import json
import math
import os
import sys
from pathlib import Path

ROOT = Path(__file__).absolute().parents[2]
sys.path.insert(0, str(ROOT))
GENIE_ASSETS = "/geniesim_assets/robot/unitree_g1"
ap = argparse.ArgumentParser()
ap.add_argument("--usd", default=f"{GENIE_ASSETS}/g1-29dof_wholebody_dex1/g1_29dof_with_dex1_rev_1_0.usd")
ap.add_argument("--models", default=f"{GENIE_ASSETS}/sonic")
ap.add_argument("--tests", default="all")
ap.add_argument("--out", default="")
ap.add_argument("--arm-kp-scale", type=float, default=6.0)
ap.add_argument("--trace", action="store_true")
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402
_cfg = {"headless": True}
if os.environ.get("BMK_GPU", "").strip():
    _g = int(os.environ["BMK_GPU"])
    _cfg.update(active_gpu=_g, physics_gpu=_g, multi_gpu=False)
app = SimulationApp(_cfg)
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

ZONE = 20.0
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
plane.CreatePointsAttr([(-50, -50, 0), (50, -50, 0), (50, 1000, 0), (-50, 1000, 0)])
plane.CreateFaceVertexCountsAttr([4])
plane.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
UsdPhysics.CollisionAPI.Apply(plane.GetPrim())
UsdShade.MaterialBindingAPI.Apply(plane.GetPrim()).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")

# the wall the hand pushes into (push variants): kinematic, parked far away until the plan places it
wall = UsdGeom.Cube.Define(stage, "/World/obs/hit_wall")
wall.CreateSizeAttr(1.0)
_wxf = UsdGeom.Xformable(wall)
WALL_OP = _wxf.AddTranslateOp()
WALL_OP.Set(Gf.Vec3d(0, -40, -5))
_wxf.AddScaleOp().Set(Gf.Vec3f(0.2, 0.5, 0.4))
WALL_COL = UsdPhysics.CollisionAPI.Apply(wall.GetPrim()).CreateCollisionEnabledAttr(False)
UsdPhysics.RigidBodyAPI.Apply(wall.GetPrim()).CreateKinematicEnabledAttr().Set(True)
PhysxSchema.PhysxContactReportAPI.Apply(wall.GetPrim()).CreateThresholdAttr().Set(0.0)

# planner squat height -> pelvis (runner SQUAT_TABLE): 0.5 -> 0.567, 0.6 -> 0.640; None = standing (~0.77)
TESTS = []


def test(tid, height=None, x=0.40, y=-0.18, dz=0.05, speed=1.0, push=0.0, payload=0.0, bend=0.0, guard=False):
    TESTS.append(dict(id=tid, zone=len(TESTS), height=height, x=x, y=y, dz=dz, speed=speed, push=push,
                      payload=payload, bend=bend, guard=guard))


test("stand_near")
test("stand_far", x=0.50)
test("sq64_near", height=0.6)
test("sq57_near", height=0.5)
test("sq57_far", height=0.5, x=0.50)
test("sq57_side", height=0.5, x=0.30, y=-0.32)
test("sq57_fast", height=0.5, speed=2.0)
test("sq57_payload1kg", height=0.5, payload=1.0)
test("sq57_push4cm", height=0.5, push=0.04)
test("stand_push4cm", push=0.04)
test("sq57_bend15_far", height=0.5, x=0.50, bend=15.0)
test("sq57_near_rep", height=0.5)        # determinism check (same as sq57_near)
test("sq57_push4cm_guard", height=0.5, push=0.04, guard=True)
test("stand_push4cm_guard", push=0.04, guard=True)
test("sq64_push4cm_guard", height=0.6, push=0.04, guard=True)
test("sq57_payload1kg_guard", height=0.5, payload=1.0, guard=True)
test("sq57_far_guard", height=0.5, x=0.50, guard=True)
test("sq57_push4cm_b", height=0.5, push=0.04)
test("stand_push4cm_b", push=0.04)
test("sq64_push4cm", height=0.6, push=0.04)
# contact guard: freeze the arm on the first hand / arm contact with a non-robot body (the runner has these contact
# reports in sim, NAV_CONTACTS), plus the lag rule
test("sq57_push4cm_cguard", height=0.5, push=0.04, guard="contact")
test("sq64_push4cm_cguard", height=0.6, push=0.04, guard="contact")
test("stand_push4cm_cguard", push=0.04, guard="contact")
# blocked-arm guard (control side, no new policy): when an arm joint lags its target by > GUARD_ERR rad for
# GUARD_S, the remaining arm move is dropped and the arm target is frozen at the measured joints (stop pushing)
GUARD_ERR = float(os.environ.get("GUARD_ERR", "0.12"))
GUARD_S = float(os.environ.get("GUARD_S", "0.08"))

sel = [t for t in TESTS if args.tests == "all" or any(t["id"].startswith(p) for p in args.tests.split(","))]
print(f"[REACH] tests: {[t['id'] for t in sel]}", flush=True)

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
print("[REACH] physics", sim_settings.apply_physics_settings(stage, SETTINGS), flush=True)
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
ARM_R = arm_joints("right")
HOME = dict(zip(ARM_R, [0.2, -0.2, 0.0, 0.6, 0.0, 0.0, 0.0]))       # oracle HOME_Q
SEEDS = [dict(right_shoulder_pitch_joint=0.2, right_shoulder_roll_joint=-0.2, right_elbow_joint=0.6),
         dict(right_shoulder_pitch_joint=-0.6, right_shoulder_roll_joint=-0.3, right_shoulder_yaw_joint=0.3,
              right_elbow_joint=0.0)]
from pxr import Usd  # noqa: E402
PALM_BODY = None
for p in Usd.PrimRange(stage.GetPrimAtPath("/World/Robot")):
    if p.GetName() == "right_hand_base_link" and p.HasAPI(UsdPhysics.RigidBodyAPI):
        PALM_BODY = p
        break


def yaw_of(q):
    return math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))


def R_of(q):
    w, a, b, c = q
    return np.array([[1 - 2 * (b * b + c * c), 2 * (a * b - c * w), 2 * (a * c + b * w)],
                     [2 * (a * b + c * w), 1 - 2 * (a * a + c * c), 2 * (b * c - a * w)],
                     [2 * (a * c - b * w), 2 * (b * c + a * w), 1 - 2 * (a * a + b * b)]])


class Run:
    def __init__(self, t):
        self.y0 = t["zone"] * ZONE
        self.q0 = robot.get_joint_positions().copy()
        for k, n in enumerate(S.SONIC_ORDER):
            self.q0[idx[n]] = float(S.DEFAULT[k])
        for n, v in HOME.items():
            self.q0[idx[n]] = v
        robot.set_world_pose(position=np.array([0.0, self.y0, S.ROOT_Z]), orientation=np.array([1.0, 0, 0, 0]))
        robot.set_joint_positions(self.q0)
        robot.set_joint_velocities(np.zeros(len(names)))
        robot.set_linear_velocity(np.zeros(3))
        robot.set_angular_velocity(np.zeros(3))
        loco.wbc.set_posture(S.IDLE, -1.0)
        loco.waist_direct = False
        robot.apply_action(ArticulationAction(joint_positions=loco.hold(self.q0)))
        for _ in range(int(0.3 / S.PHYSICS_DT)):
            sim.step(render=False)
        sim_if.get_contact_report()
        self.t, self.n, self.contacts, self.first_contact = 0.0, 0, {}, None
        self.guard, self.g_t, self.frozen, self.frozen_at = t["guard"], 0.0, False, None
        self.measure, self.lag = False, 0.0
        self.max_tilt, self.fell = 0.0, None
        self.force = None

    def pose(self):
        p, q = robot.get_world_pose()
        q = np.asarray(q, float)
        return float(p[0]), float(p[1]), float(p[2]), yaw_of(q), q

    def tick(self):
        qj = robot.get_joint_positions()
        err = max(abs(float(loco.arm_prev[k]) - float(qj[i])) for k, i in GUARD_IDX) if loco.arm_prev is not None \
            else 0.0
        if self.measure:
            self.lag = max(self.lag, err)
        if self.guard and not self.frozen:
            self.g_t = self.g_t + S.CONTROL_DT if err > GUARD_ERR else 0.0
            if self.g_t >= GUARD_S or (self.guard == "contact" and self.contacts):
                self.frozen, self.frozen_at = True, round(self.t, 2)
                for n in ARM_R:
                    self.q0[idx[n]] = float(qj[idx[n]])
                loco.arm_prev = None                       # slew restarts from the measured arm
        _, _, _, _, quat = self.pose()
        out = loco.tick(quat, robot.get_angular_velocity(), robot.get_joint_positions(), robot.get_joint_velocities(),
                        np.zeros(3), self.q0)
        robot.apply_action(ArticulationAction(joint_positions=out))
        for _ in range(4):
            if self.force is not None and PALM_BODY is not None:
                self.force()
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
        self.max_tilt = max(self.max_tilt, tilt)
        if self.fell is None and (tilt > 45 or zz < 0.35):
            self.fell = round(self.t, 2)
        return tilt, zz


UPPER_NAMES = [names[i] for i in np.arange(len(names))[loco.upper_full]] if hasattr(loco, "upper_full") else []
GUARD_IDX = [(k, idx[n]) for k, n in enumerate(UPPER_NAMES) if n in ARM_R]


def arm_q(r):
    qj = robot.get_joint_positions()
    return {n: float(qj[idx[n]]) for n in WAIST + ARM_R}


def solve(r, T_pel):
    """oracle q_rows: IK from the current arm (preferred) and two seeds, 4 x 60 iterations, max step 0.6"""
    q_now = arm_q(r)
    best = None
    for sd in [{}] + SEEDS:
        q = dict(q_now)
        q.update(sd)
        for _ in range(4):
            q, pe, re = kin.ik("right", T_pel, q, iters=60, max_step=0.6)
        c = pe + re / 300
        if best is None or c < best[0] - 0.004:
            best = (c, q, pe, re)
    return best


def move(r, q_to, dur, rec):
    """cosine joint rows from the current target to q_to over dur seconds (25 Hz rows -> every SONIC tick here)"""
    q_from = {n: float(r.q0[idx[n]]) for n in ARM_R}
    n = max(1, int(dur / S.CONTROL_DT))
    for i in range(n):
        if r.frozen:
            rec(r.tick())
            continue
        s = 0.5 * (1 - math.cos(math.pi * (i + 1) / n))
        for j in ARM_R:
            r.q0[idx[j]] = q_from[j] + (q_to[j] - q_from[j]) * s
        rec(r.tick())


def hold(r, dur, rec):
    for _ in range(int(dur / S.CONTROL_DT)):
        rec(r.tick())


def T_at(x, y, z):
    T = np.eye(4)
    T[:3, 3] = (x, y, z)
    return T


def run(t):
    r = Run(t)
    hold(r, 1.0, lambda _: None)
    z_stand = r.pose()[2]
    if t["height"] is not None:
        loco.wbc.set_posture(4, t["height"])
        hold(r, 3.0, lambda _: None)
    if t["bend"]:
        loco.waist_direct = True
        r.q0[idx["waist_pitch_joint"]] = math.radians(t["bend"])
        hold(r, 2.5, lambda _: None)
    x0, y0, z0, yaw0, q0 = r.pose()
    squat_shift = math.hypot(x0, y0 - r.y0)
    Rb = R_of(q0)
    Tb = np.eye(4)
    Tb[:3, :3], Tb[:3, 3] = Rb, (x0, y0, z0)
    sp = t["speed"]
    g = T_at(t["x"], t["y"], t["dz"])                     # grasp target, pelvis frame at plan time
    plan = {}
    for k, T in (("raise", T_at(0.22, t["y"], t["dz"] + 0.25)), ("pre", T_at(t["x"] - 0.10, t["y"], t["dz"])),
                 ("grasp", g), ("lift", T_at(t["x"], t["y"], t["dz"] + 0.12))):
        c, q, pe, re = solve(r, T)
        plan[k] = (q, round(pe, 4), round(re, 2))
    gw = Tb @ g                                           # world grasp point
    if t["push"]:
        # wall face (near side) at the grasp point minus push along the heading: the hand's last push cm go into it
        hx, hy = math.cos(yaw0), math.sin(yaw0)
        face = gw[:3, 3] - np.array([hx, hy, 0]) * t["push"]
        WALL_OP.Set(Gf.Vec3d(float(face[0] + hx * 0.1), float(face[1] + hy * 0.1), float(face[2])))
        hold(r, 0.1, lambda _: None)
        WALL_COL.Set(True)
    stats = dict(d=0.0, yaw=0.0)

    def rec(_):
        x, y, _, yaw, _ = r.pose()
        stats["d"] = max(stats["d"], math.hypot(x - x0, y - y0))
        stats["yaw"] = max(stats["yaw"], abs(math.degrees(yaw - yaw0)))
        if args.trace and r.n % 10 == 0:
            print(f"[TR] {t['id']} t={r.t:.1f} dx={x - x0:+.3f} dy={y - y0:+.3f} yaw={math.degrees(yaw - yaw0):+.1f}",
                  flush=True)

    r.measure = True
    move(r, plan["raise"][0], 1.5 / sp, rec)
    move(r, plan["pre"][0], 2.0 / sp, rec)
    move(r, plan["grasp"][0], 1.5 / sp, rec)
    qj = robot.get_joint_positions()
    x, y, z, yaw, qb = r.pose()
    T_now = np.eye(4)
    T_now[:3, :3], T_now[:3, 3] = R_of(qb), (x, y, z)
    pw = (T_now @ kin.fk("right", {n: float(qj[idx[n]]) for n in WAIST + ARM_R}))[:3, 3]
    palm_err = float(np.linalg.norm(pw - gw[:3, 3]))
    if t["payload"] and PALM_BODY is not None:
        from pxr import UsdUtils
        sid = UsdUtils.StageCache.Get().Insert(stage).ToLongInt()
        bid = PhysicsSchemaTools.sdfPathToInt(PALM_BODY.GetPath())
        F = (0.0, 0.0, -9.81 * t["payload"])

        def force():
            qj_ = robot.get_joint_positions()
            x_, y_, z_, _, q_ = r.pose()
            Tn = np.eye(4)
            Tn[:3, :3], Tn[:3, 3] = R_of(q_), (x_, y_, z_)
            p_ = (Tn @ kin.fk("right", {n: float(qj_[idx[n]]) for n in WAIST + ARM_R}))[:3, 3]
            sim_if.apply_force_at_pos(sid, bid, carb_f(F), carb_f(tuple(float(v) for v in p_)))
        r.force = force
    hold(r, 1.2 / sp, rec)                                # close
    move(r, plan["lift"][0], 1.6 / sp, rec)
    hold(r, 1.0, rec)
    d_loaded = stats["d"]
    r.measure = False
    r.force = None
    if WALL_COL.Get():                                     # collisions off first: a kinematic teleport sweeps
        WALL_COL.Set(False)                                # through the robot (12-08 run 2 falls)
        hold(r, 0.1, lambda _: None)
        WALL_OP.Set(Gf.Vec3d(0, -40, -5))
    r.frozen = False                                       # going home is always allowed
    move(r, HOME, 1.6 / sp, rec)
    d_reach = stats["d"]
    hold(r, 1.0, lambda _: None)
    x, y, _, yaw, _ = r.pose()
    res = dict(height=t["height"], pelvis_z=round(z0, 3), z_stand=round(z_stand, 3), target=[t["x"], t["y"], t["dz"]],
               speed=sp, push=t["push"], payload=t["payload"], bend=t["bend"],
               squat_shift=round(squat_shift, 3), drift_reach=round(d_reach, 3), drift_loaded=round(d_loaded, 3),
               drift_end=round(math.hypot(x - x0, y - y0), 3), yaw_deg=round(stats["yaw"], 1),
               max_tilt=round(r.max_tilt, 1), fell_at=r.fell, palm_err=round(palm_err, 3),
               ik={k: v[1:] for k, v in plan.items()}, contact_at=r.first_contact,
               contacts=dict(sorted(r.contacts.items(), key=lambda kv: -kv[1])[:4]), guard=r.guard,
               frozen_at=r.frozen_at, arm_lag_max=round(r.lag, 3))
    res["pass"] = bool(r.fell is None and d_reach < 0.05)
    # back to standing for the next test
    loco.waist_direct = False
    r.q0[idx["waist_pitch_joint"]] = 0.0
    loco.wbc.set_posture(S.IDLE, -1.0)
    return res


def carb_f(v):
    import carb
    return carb.Float3(*v)


results = []
outf = open(args.out, "a") if args.out else None
for t in sel:
    try:
        res = run(t)
    except Exception as e:  # noqa: BLE001
        import traceback
        traceback.print_exc()
        res = dict(error=repr(e), **{"pass": False})
    rec_ = dict(id=t["id"], **res)
    results.append(rec_)
    print("[REACH] " + json.dumps(rec_, ensure_ascii=False), flush=True)
    if outf:
        outf.write(json.dumps(rec_, ensure_ascii=False) + "\n")
        outf.flush()
print(f"[REACH] SUMMARY {sum(r['pass'] for r in results)}/{len(results)} pass: "
      + ", ".join(f"{r['id']}={'P' if r['pass'] else 'F'}:{r.get('drift_reach')}" for r in results), flush=True)
app.close()
