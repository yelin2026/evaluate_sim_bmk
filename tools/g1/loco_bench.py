"""Closed-loop bench for the G1 walking policy on a flat ground plane (no task scene), several variants in one
Isaac process. Debug sub-tests for tools/g1/loco.py (see README_loco.md):
  E  each variant stands 5 s (zero command) then walks vx=0.3 for 5 s; pass = tilt < 10 deg, pelvis z > 0.7 m
  F  prints whether the physics simulation view is still valid after each setup call
Run in the container:  python3 tools/g1/loco_bench.py [--variants policy:default,policy:zero,...]
"""
import argparse
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
ap = argparse.ArgumentParser()
ap.add_argument("--usd", default="/geniesim_assets/robot/unitree_g1/g1-29dof_wholebody_dex1/g1_29dof_with_dex1_rev_1_0.usd")
ap.add_argument("--weights", default="/geniesim_assets/robot/unitree_g1/loco_policy")
ap.add_argument("--variants", default="policy:default,policy:zero,policy1:default,policy1:zero")
ap.add_argument("--stand-s", type=float, default=5.0)
ap.add_argument("--walk-s", type=float, default=5.0)
ap.add_argument("--vx", type=float, default=0.3)
ap.add_argument("--cmds", default="", help='H: "vx,vy,wz;..." each run after --stand-s for --walk-s (policy:default only)')
ap.add_argument("--weights-name", default="policy", help="policy | policy1 for --cmds runs")
ap.add_argument("--track", action="store_true", help="P: print leg tracking every 0.5 s")
ap.add_argument("--ramp", type=float, default=0.0, help="L: command rate limit per second (0 = step command)")
ap.add_argument("--arms", default="default", help="default | zero | carry (thermos task pose) for --cmds runs")
ap.add_argument("--canonical", action="store_true", help="apply bmk.sim_settings CANONICAL (CPU PhysX...) at 200 Hz")
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({"headless": True})
import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics, UsdShade  # noqa: E402
from isaacsim.core.api import SimulationContext  # noqa: E402
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from tools.g1 import loco as L  # noqa: E402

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
px = PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim())
px.CreateFrictionCombineModeAttr("max")
px.CreateRestitutionCombineModeAttr("max")
UsdShade.MaterialBindingAPI.Apply(plane.GetPrim()).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")
robot_prim = stage.DefinePrim("/World/Robot", "Xform")
robot_prim.GetReferences().AddReference(args.usd)
xf = UsdGeom.Xformable(robot_prim)
xf.ClearXformOpOrder()
xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble, "mount").Set(Gf.Vec3d(0, 0, L.ROOT_Z))
L.configure_usd(stage, "/World/Robot")
for _ in range(5):
    app.update()

sim = SimulationContext(physics_dt=L.PHYSICS_DT, rendering_dt=L.POLICY_DT, stage_units_in_meters=1.0)
if args.canonical:
    from bmk import sim_settings
    S = sim_settings.settings(physics_dt=L.PHYSICS_DT)
    sim_settings.apply_carb_settings(S)
    print("[H] canonical physics settings on", sim_settings.apply_physics_settings(stage, S), flush=True)
sim.initialize_physics()
sim.play()


def view_valid(tag):
    try:
        from isaacsim.core.simulation_manager import SimulationManager
        v = SimulationManager.get_physics_sim_view()
        print(f"[F] after {tag}: sim view valid={getattr(v, 'is_valid', '?')}", flush=True)
    except Exception as e:
        print(f"[F] after {tag}: {type(e).__name__}: {e}", flush=True)


view_valid("play")
robot = SingleArticulation("/World/Robot")
robot.initialize()
view_valid("robot.initialize")
names = list(robot.dof_names)
idx = {n: i for i, n in enumerate(names)}
print("dof order:", names, flush=True)
L.configure_gains(robot)
view_valid("configure_gains")
print("[F] pelvis has ArticulationRootAPI:", stage.GetPrimAtPath("/World/Robot/pelvis").HasAPI(UsdPhysics.ArticulationRootAPI), flush=True)

results = []
specs = [(f"{args.weights_name}:{args.arms}", tuple(map(float, c.split(",")))) for c in args.cmds.split(";")] if args.cmds else \
    [(v, (args.vx, 0.0, 0.0)) for v in args.variants.split(",")]
for spec, walk_cmd in specs:
    wname, arms = spec.split(":")
    spec = f"{spec} cmd={walk_cmd}"
    loco = L.G1Loco(f"{args.weights}/{wname}.npz", names)
    q0 = loco.default.copy()
    if arms == "zero":
        q0[loco.i_arm] = 0.0
    elif arms == "carry":        # thermos task arm pose (kosmo task files, init_joint_positions_deg)
        for n, d in {"left_shoulder_pitch_joint": 8.6, "left_shoulder_roll_joint": 6.9, "left_elbow_joint": 83.1,
                     "right_shoulder_pitch_joint": 8.6, "right_shoulder_roll_joint": -6.9, "right_elbow_joint": 83.1,
                     "left_shoulder_yaw_joint": 0, "right_shoulder_yaw_joint": 0}.items():
            q0[idx[n]] = math.radians(d)
    robot.set_world_pose(position=np.array([0, 0, L.ROOT_Z]), orientation=np.array([1.0, 0, 0, 0]))
    robot.set_joint_positions(q0)
    robot.set_joint_velocities(np.zeros(len(names)))
    robot.set_linear_velocity(np.zeros(3))
    robot.set_angular_velocity(np.zeros(3))
    view_valid(f"reset {spec}")
    target = q0.copy()
    loco.reset()
    cmd_now = np.zeros(3)
    worst_tilt, min_z, fell_at = 0.0, 9.0, None
    n_pol = int((args.stand_s + args.walk_s) / L.POLICY_DT)
    for k in range(n_pol):
        t = k * L.POLICY_DT
        cmd = walk_cmd if t >= args.stand_s else (0.0, 0.0, 0.0)
        if args.ramp > 0:
            lim = args.ramp * L.POLICY_DT
            cmd_now = cmd_now + np.clip(np.asarray(cmd) - cmd_now, -lim, lim)
            cmd = tuple(cmd_now)
        if abs(t - args.stand_s) < 1e-6:
            p_walk, q_walk = robot.get_world_pose()
        pos, quat = robot.get_world_pose()
        leg, waist = loco.step(np.asarray(quat, float), np.asarray(robot.get_angular_velocity(), float),
                               robot.get_joint_positions(), robot.get_joint_velocities(), cmd,
                               target[loco.i_arm] if arms != "zero" else np.zeros(14))
        target[loco.i_leg], target[loco.i_waist] = leg, waist
        robot.apply_action(ArticulationAction(joint_positions=target))
        for _ in range(int(round(L.POLICY_DT / L.PHYSICS_DT))):
            sim.step(render=False)
        g = L.quat_rotate_inverse(np.asarray(quat, float), [0, 0, -1.0])
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, -g[2]))))
        worst_tilt, min_z = max(worst_tilt, tilt), min(min_z, float(pos[2]))
        if args.track and k % 25 == 0:
            print(f"t={t:5.2f} " + L.tracking_report(robot, loco, target), flush=True)
        if k > 0 and k % 25 == 0 and t > args.stand_s:   # J1: observed body yaw rate vs numerical yaw rate
            yaw_now = math.atan2(2 * (quat[0] * quat[3] + quat[1] * quat[2]), 1 - 2 * (quat[2] ** 2 + quat[3] ** 2))
            if "yaw_prev" in dir() and yaw_prev is not None:
                num = ((yaw_now - yaw_prev + math.pi) % (2 * math.pi) - math.pi) / (25 * L.POLICY_DT)
                obs_wz = L.quat_rotate_inverse(np.asarray(quat, float), np.asarray(robot.get_angular_velocity(), float))[2]
                print(f"[J1] {spec} t={t:5.2f} obs wz={obs_wz:+.3f} rad/s, numerical yaw rate (0.5 s mean)={num:+.3f}", flush=True)
            yaw_prev = yaw_now
        elif k % 25 == 0 and t <= args.stand_s:
            yaw_prev = None
        if k % 25 == 0:
            print(f"[E] {spec} t={t:5.2f} cmd={cmd[0]:.1f} pos=({pos[0]:.2f},{pos[1]:.2f},{pos[2]:.3f}) tilt={tilt:5.1f} "
                  f"max|raw|={np.abs(loco.raw).max():5.2f}", flush=True)
        if fell_at is None and (tilt > 45 or pos[2] < 0.4):
            fell_at = t
            break
    pos, qe = robot.get_world_pose()
    yaw = lambda q: math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
    if fell_at is None:
        y0, d = yaw(q_walk), np.asarray(pos)[:2] - np.asarray(p_walk)[:2]
        bx, by = math.cos(y0) * d[0] + math.sin(y0) * d[1], -math.sin(y0) * d[0] + math.cos(y0) * d[1]
        dyaw = math.degrees((yaw(qe) - y0 + math.pi) % (2 * math.pi) - math.pi)
        print(f"[H] {spec}: over {args.walk_s:.0f} s body-frame dx={bx:+.3f} dy={by:+.3f} m (={bx / args.walk_s:+.3f}, "
              f"{by / args.walk_s:+.3f} m/s), dyaw={dyaw:+.1f} deg (={math.radians(dyaw) / args.walk_s:+.3f} rad/s)", flush=True)
    ok = fell_at is None and worst_tilt < 10 and min_z > 0.7
    results.append((spec, ok, fell_at, round(worst_tilt, 1), round(min_z, 3), [round(float(v), 2) for v in pos]))
    print(f"[E] RESULT {spec}: pass={ok} fell_at={fell_at} worst_tilt={worst_tilt:.1f} min_z={min_z:.3f} "
          f"end=({pos[0]:.2f},{pos[1]:.2f},{pos[2]:.3f})", flush=True)
print("[E] SUMMARY", results, flush=True)
app.close()
