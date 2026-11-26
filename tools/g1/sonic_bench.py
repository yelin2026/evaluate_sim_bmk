"""Flat-ground bench for tools/g1/sonic.py (GEAR-SONIC planner + encoder + decoder) on the floating Dex1 G1.
One Isaac process, several variants run one after another (robot reset in between).

  python3 tools/g1/sonic_bench.py --variants rax:train:cpp,train:train:cpp \
      --seq "3,0,0,0;4,0.3,0,0;4,0,0,0.5;4,-0.2,0,0;4,0,0.2,0;3,0,0,0"

variant = gains:armature:encoder_fill   (gains rax|train, armature train|zero, fill cpp|rax)
seq     = "seconds,vx,vy,wz;..." commands in the robot frame.
Prints per 0.5 s: pose, tilt; per segment: measured body-frame velocity and yaw rate ([S] lines);
a variant passes when it never tilts over 20 deg and the pelvis stays above 0.6 m.
--arms carry holds the thermos-task arm pose through the upper-body override.
"""
import argparse
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
ap = argparse.ArgumentParser()
ap.add_argument("--usd", default="/geniesim_assets/robot/unitree_g1/g1-29dof_wholebody_dex1/g1_29dof_with_dex1_rev_1_0.usd")
ap.add_argument("--models", default="/geniesim_assets/robot/unitree_g1/sonic")
ap.add_argument("--variants", default="rax:train:cpp")
ap.add_argument("--seq", default="3,0,0,0;5,0.3,0,0;4,0,0,0.5;4,0,0,-0.5;4,-0.2,0,0;4,0,0.2,0;3,0,0,0")
ap.add_argument("--arms", default="planner", help="planner (no override) | default (SONIC default arms) | carry")
ap.add_argument("--walk-mode", type=int, default=1, help="planner mode while moving: 1 slowWalk, 2 walk")
ap.add_argument("--canonical", action="store_true", help="bmk.sim_settings canonical physics (CPU PhysX, TGS...)")
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({"headless": True})
import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics, UsdShade  # noqa: E402
from isaacsim.core.api import SimulationContext  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from tools.g1 import sonic as S  # noqa: E402

omni.usd.get_context().new_stage()
stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
scene = UsdPhysics.Scene.Define(stage, "/World/physics")
scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
scene.CreateGravityMagnitudeAttr(9.81)
plane = UsdGeom.Mesh.Define(stage, "/World/ground")
plane.CreatePointsAttr([(-50, -50, 0), (50, -50, 0), (50, 50, 0), (-50, 50, 0)])
plane.CreateFaceVertexCountsAttr([4])
plane.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
UsdPhysics.CollisionAPI.Apply(plane.GetPrim())
mat = UsdShade.Material.Define(stage, "/World/ground_mat")
pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
pm.CreateStaticFrictionAttr(1.0)
pm.CreateDynamicFrictionAttr(1.0)
pm.CreateRestitutionAttr(0.0)
PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim()).CreateFrictionCombineModeAttr("max")
UsdShade.MaterialBindingAPI.Apply(plane.GetPrim()).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")
robot_prim = stage.DefinePrim("/World/Robot", "Xform")
robot_prim.GetReferences().AddReference(args.usd)
xf = UsdGeom.Xformable(robot_prim)
xf.ClearXformOpOrder()
xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble, "mount").Set(Gf.Vec3d(0, 0, S.ROOT_Z))
S.configure_usd(stage, "/World/Robot")
for _ in range(5):
    app.update()
sim = SimulationContext(physics_dt=S.PHYSICS_DT, rendering_dt=S.CONTROL_DT, stage_units_in_meters=1.0)
if args.canonical:
    from bmk import sim_settings
    st = sim_settings.settings(physics_dt=S.PHYSICS_DT)
    sim_settings.apply_carb_settings(st)
    print("[S] canonical physics on", sim_settings.apply_physics_settings(stage, st), flush=True)
sim.initialize_physics()
sim.play()
robot = SingleArticulation("/World/Robot")
robot.initialize()
names = list(robot.dof_names)
body = np.array([names.index(n) for n in S.SONIC_ORDER])
wbc = S.SonicWBC(args.models, walk_mode=args.walk_mode)
seq = [tuple(map(float, s.split(","))) for s in args.seq.split(";")]
CARRY = {"left_shoulder_pitch_joint": 8.6, "left_shoulder_roll_joint": 6.9, "left_elbow_joint": 83.1,
         "right_shoulder_pitch_joint": 8.6, "right_shoulder_roll_joint": -6.9, "right_elbow_joint": 83.1}


def yaw_of(q):
    return math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))


summary = []
for var in args.variants.split(","):
    gains, arm, fill = var.split(":")
    wbc.encoder_fill = fill
    g = S.configure_gains(robot, gains, arm)
    q0 = robot.get_joint_positions().copy()
    q0[body] = S.DEFAULT
    robot.set_world_pose(position=np.array([0, 0, S.ROOT_Z]), orientation=np.array([1.0, 0, 0, 0]))
    robot.set_joint_positions(q0)
    robot.set_joint_velocities(np.zeros(len(names)))
    robot.set_linear_velocity(np.zeros(3))
    robot.set_angular_velocity(np.zeros(3))
    target = q0.copy()
    robot.apply_action(ArticulationAction(joint_positions=target))
    for _ in range(int(0.3 / S.PHYSICS_DT)):        # land under PD at the default pose
        sim.step(render=False)
    pos, quat = robot.get_world_pose()
    wbc.reset(np.asarray(quat, float), robot.get_joint_positions()[body])
    upper = None
    if args.arms != "planner":
        up = S.DEFAULT[S.UPPER].copy()
        if args.arms == "carry":
            for j, n in enumerate(S.UPPER_NAMES):
                if n in CARRY:
                    up[j] = math.radians(CARRY[n])
        upper = up
    print(f"[S] variant {var} gains {g}", flush=True)
    worst_tilt, min_z, fell, t = 0.0, 9.0, None, 0.0
    for dur, vx, vy, wz in seq:
        p0, q_0 = robot.get_world_pose()
        y0 = yaw_of(q_0)
        n = int(round(dur / S.CONTROL_DT))
        for k in range(n):
            pos, quat = robot.get_world_pose()
            quat = np.asarray(quat, float)
            w_body = S.qrot_inv(quat, np.asarray(robot.get_angular_velocity(), float))
            q, dq = robot.get_joint_positions(), robot.get_joint_velocities()
            tgt = wbc.step(quat, w_body, q[body], dq[body], (vx, vy, wz), upper)
            target[body] = tgt
            robot.apply_action(ArticulationAction(joint_positions=target))
            for _ in range(4):
                sim.step(render=False)
            gvec = S.qrot_inv(quat, [0, 0, -1.0])
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, -gvec[2]))))
            worst_tilt, min_z = max(worst_tilt, tilt), min(min_z, float(pos[2]))
            if k % 25 == 0:
                rp, ry = wbc.ref_now()
                print(f"[S] {var} t={t:6.2f} cmd=({vx:+.1f},{vy:+.1f},{wz:+.1f}) pos=({pos[0]:+.2f},{pos[1]:+.2f},"
                      f"{pos[2]:.3f}) yaw={math.degrees(yaw_of(quat)):+7.1f} tilt={tilt:4.1f} "
                      f"ref_yaw={math.degrees(ry):+7.1f} max|raw|={np.abs(wbc.raw).max():.2f} plans={wbc.n_plans}",
                      flush=True)
            t += S.CONTROL_DT
            if tilt > 45 or pos[2] < 0.45:
                fell = round(t, 2)
                break
        p1, q_1 = robot.get_world_pose()
        d = np.asarray(p1)[:2] - np.asarray(p0)[:2]
        bx, by = math.cos(y0) * d[0] + math.sin(y0) * d[1], -math.sin(y0) * d[0] + math.cos(y0) * d[1]
        dyaw = (yaw_of(q_1) - y0 + math.pi) % (2 * math.pi) - math.pi
        print(f"[S] SEG {var} cmd=({vx:+.2f},{vy:+.2f},{wz:+.2f}) {dur:.0f}s: body dx={bx:+.3f} dy={by:+.3f} m "
              f"-> ({bx / dur:+.3f},{by / dur:+.3f}) m/s, yaw rate {dyaw / dur:+.3f} rad/s", flush=True)
        if fell is not None:
            break
    ok = fell is None and worst_tilt < 20 and min_z > 0.6
    summary.append((var, ok, fell, round(worst_tilt, 1), round(min_z, 3)))
    print(f"[S] RESULT {var}: pass={ok} fell_at={fell} worst_tilt={worst_tilt:.1f} min_z={min_z:.3f} "
          f"planner calls={wbc.n_plans} mean {1000 * wbc.plan_s / max(wbc.n_plans, 1):.0f} ms", flush=True)
print("[S] SUMMARY", summary, flush=True)
app.close()
