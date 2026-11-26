"""Lower-body walking controller for the Unitree G1 29-DoF (floating base, Dex1 gripper): a learned velocity-command
policy drives the 12 leg joints, the waist is held at zero, and the arms follow whatever targets the caller gives.

Policy: Unitree's whole-body lower-body policy from unitree_sim_isaaclab (HF dataset
unitreerobotics/unitree_sim_isaaclab_usds, assets/model/policy.onnx, sha256 d067b393...; policy1.onnx e6b44897...).
The ONNX graph is a plain MLP (910 -> 512 -> 256 -> 128 -> 12, ELU), so the weights are exported to an .npz and run
in numpy (the container has no onnxruntime); the numpy forward matches onnx.reference to 4e-6.

Everything below mirrors unitree_sim_isaaclab (main, 2026-11) exactly:
  action_provider/action_provider_wh_dds.py   observation, history, last action, action scale
  robots/unitree.py G129_CFG_WITH_DEX1_WHOLEBODY   default joint pose, actuator gains, solver iterations
  tasks/g1_tasks/move_cylinder_g1_29dof_dex1_wholebody/*_env_cfg.py   sim.dt 0.005, decimation 4 (policy at 50 Hz)
Robot USD: assets/robots/g1-29dof_wholebody_dex1/g1_29dof_with_dex1_rev_1_0.usd (byte-identical to the HF copy).

Observation per frame (91), 10 frames of history oldest -> newest (910), first frame repeated to fill at the start:
  root angular velocity in the pelvis frame (3), projected gravity in the pelvis frame (3),
  command [vx, vy, wz, height=0.8] (4),
  joint position - default for 12 legs (policy order) + 14 arms (26), joint velocity for the same joints (26),
  last action (29, "old action" order): legs = raw policy output, waist = 0, arms = absolute arm targets.
Action: leg target = clip(raw, +-100) * 0.25 + default leg pose; waist target = 0.
"""
import numpy as np

LEGS = ["left_hip_pitch_joint", "right_hip_pitch_joint", "left_hip_roll_joint", "right_hip_roll_joint",
        "left_hip_yaw_joint", "right_hip_yaw_joint", "left_knee_joint", "right_knee_joint",
        "left_ankle_pitch_joint", "right_ankle_pitch_joint", "left_ankle_roll_joint", "right_ankle_roll_joint"]
WAIST = ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"]
ARMS = [f"{s}_{j}" for s in ("left", "right") for j in
        ("shoulder_pitch_joint", "shoulder_roll_joint", "shoulder_yaw_joint", "elbow_joint",
         "wrist_roll_joint", "wrist_pitch_joint", "wrist_yaw_joint")]
OLD_ACTION = ["left_hip_pitch_joint", "right_hip_pitch_joint", "waist_yaw_joint", "left_hip_roll_joint",
              "right_hip_roll_joint", "waist_roll_joint", "left_hip_yaw_joint", "right_hip_yaw_joint",
              "waist_pitch_joint", "left_knee_joint", "right_knee_joint", "left_shoulder_pitch_joint",
              "right_shoulder_pitch_joint", "left_ankle_pitch_joint", "right_ankle_pitch_joint",
              "left_shoulder_roll_joint", "right_shoulder_roll_joint", "left_ankle_roll_joint",
              "right_ankle_roll_joint", "left_shoulder_yaw_joint", "right_shoulder_yaw_joint", "left_elbow_joint",
              "right_elbow_joint", "left_wrist_roll_joint", "right_wrist_roll_joint", "left_wrist_pitch_joint",
              "right_wrist_pitch_joint", "left_wrist_yaw_joint", "right_wrist_yaw_joint"]

# G129_CFG_WITH_DEX1_WHOLEBODY.init_state.joint_pos (= default_joint_pos the observation is relative to)
DEFAULT = {"left_hip_pitch_joint": -0.20, "right_hip_pitch_joint": -0.20, "left_knee_joint": 0.42,
           "right_knee_joint": 0.42, "left_ankle_pitch_joint": -0.23, "right_ankle_pitch_joint": -0.23,
           "left_elbow_joint": 0.87, "right_elbow_joint": 0.87, "left_shoulder_roll_joint": 0.18,
           "left_shoulder_pitch_joint": 0.35, "right_shoulder_roll_joint": -0.18, "right_shoulder_pitch_joint": 0.35,
           "left_hand_Joint1_1": 0.024, "left_hand_Joint2_1": 0.024, "right_hand_Joint1_1": 0.024,
           "right_hand_Joint2_1": 0.024}
ROOT_Z = 0.80          # init_state.pos z of the pelvis
HEIGHT_CMD = 0.8       # 4th command entry, constant in the reference provider
PHYSICS_DT = 0.005
POLICY_DT = 0.02       # decimation 4
ACTION_SCALE = 0.25
HISTORY = 10

# Implicit actuators of G129_CFG_WITH_DEX1_WHOLEBODY: joint -> (stiffness N m/rad, damping, effort limit, vel limit)
def _gains():
    g = {}
    for s in ("left", "right"):
        g[f"{s}_hip_yaw_joint"] = (150.0, 5.0, 88.0, 32.0)
        g[f"{s}_hip_roll_joint"] = (150.0, 5.0, 139.0, 20.0)
        g[f"{s}_hip_pitch_joint"] = (200.0, 5.0, 88.0, 32.0)
        g[f"{s}_knee_joint"] = (200.0, 5.0, 139.0, 20.0)
        g[f"{s}_ankle_pitch_joint"] = (20.0, 2.0, 35.0, 30.0)
        g[f"{s}_ankle_roll_joint"] = (20.0, 2.0, 35.0, 30.0)
        g[f"{s}_shoulder_pitch_joint"] = (100.0, 2.0, 25.0, 37.0)
        g[f"{s}_shoulder_roll_joint"] = (100.0, 2.0, 25.0, 37.0)
        g[f"{s}_shoulder_yaw_joint"] = (50.0, 2.0, 25.0, 37.0)
        g[f"{s}_elbow_joint"] = (50.0, 2.0, 25.0, 37.0)
        g[f"{s}_wrist_roll_joint"] = (40.0, 2.0, 25.0, 37.0)
        g[f"{s}_wrist_pitch_joint"] = (40.0, 2.0, 5.0, 22.0)
        g[f"{s}_wrist_yaw_joint"] = (40.0, 2.0, 5.0, 22.0)
        # Dex1 fingers are not set here: the kosmo physics layer (kosmo/physics/physics_overrides.usda, 3427b66)
        # drives *_hand_Joint1_1 (3000 N/m, damping 300, cap 60 N) and couples Joint2_1 to it (mimic, gearing -1,
        # no drive). Writing gains here would override that grasp tuning and fight the mimic coupling.
    g["waist_yaw_joint"] = (200.0, 5.0, 88.0, 32.0)
    g["waist_roll_joint"] = (200.0, 5.0, 35.0, 30.0)
    g["waist_pitch_joint"] = (200.0, 5.0, 35.0, 30.0)
    return g


GAINS = _gains()
ARMATURE = 0.01        # every body joint; fingers keep the USD value
SOLVER_ITERS = (4, 1)  # articulation position / velocity iterations, self collisions off
FRICTION = 1.0         # sim.physics_material static / dynamic friction, combine mode max
FOOT_LINKS = ("left_ankle_roll_link", "right_ankle_roll_link")   # foot material is bound here only


def quat_rotate_inverse(q_wxyz, v):
    """Rotate a world vector into the body frame of q (w, x, y, z)."""
    w, x, y, z = q_wxyz
    u = np.array([x, y, z])
    v = np.asarray(v, dtype=float)
    return v * (2 * w * w - 1) - np.cross(u, v) * 2 * w + u * 2 * np.dot(u, v)


class G1Loco:
    """Call reset() once the robot is spawned, then step() every POLICY_DT of sim time."""

    def __init__(self, weights_npz, dof_names):
        w = np.load(weights_npz)
        self.layers = [(w[f"actor_{i}_weight"].astype(np.float32), w[f"actor_{i}_bias"].astype(np.float32))
                       for i in (0, 2, 4, 6)]
        idx = {n: i for i, n in enumerate(dof_names)}
        missing = [n for n in LEGS + WAIST + ARMS if n not in idx]
        if missing:
            raise ValueError(f"robot lacks joints {missing}")
        self.i_leg = np.array([idx[n] for n in LEGS])
        self.i_waist = np.array([idx[n] for n in WAIST])
        self.i_arm = np.array([idx[n] for n in ARMS])
        self.i_obs = np.concatenate([self.i_leg, self.i_arm])
        self.default = np.array([DEFAULT.get(n, 0.0) for n in dof_names])
        self.default_leg = self.default[self.i_leg]
        # position of each OLD_ACTION entry in the (legs | waist | arms) blocks
        self.old_src = [("leg", LEGS.index(n)) if n in LEGS else ("waist", WAIST.index(n)) if n in WAIST
                        else ("arm", ARMS.index(n)) for n in OLD_ACTION]
        self.reset()

    def reset(self):
        self.hist = None
        self.last_action = np.zeros(len(OLD_ACTION), dtype=np.float32)
        self.raw = np.zeros(len(LEGS), dtype=np.float32)

    def forward(self, obs):
        h = obs.astype(np.float32)
        for k, (W, b) in enumerate(self.layers):
            h = h @ W.T + b
            if k < len(self.layers) - 1:
                h = np.where(h > 0, h, np.expm1(h))
        return h

    def step(self, base_quat_wxyz, base_ang_vel_world, q, dq, cmd_vel, arm_targets):
        """One policy step. q / dq: full dof vectors (robot.dof_names order); cmd_vel: (vx, vy, wz) in the body
        frame; arm_targets: 14 absolute arm targets (ARMS order) that the caller is applying.
        Returns (leg targets for LEGS, waist targets for WAIST)."""
        q, dq = np.asarray(q, dtype=float), np.asarray(dq, dtype=float)
        ang = quat_rotate_inverse(base_quat_wxyz, base_ang_vel_world)
        grav = quat_rotate_inverse(base_quat_wxyz, [0.0, 0.0, -1.0])
        cmd = np.array([*cmd_vel, HEIGHT_CMD], dtype=float)
        frame = np.concatenate([ang, grav, cmd, q[self.i_obs] - self.default[self.i_obs], dq[self.i_obs],
                                self.last_action]).astype(np.float32)
        if self.hist is None:
            self.hist = np.repeat(frame[None], HISTORY, axis=0)
        else:
            self.hist = np.concatenate([self.hist[1:], frame[None]], axis=0)
        obs = np.clip(self.hist.reshape(-1), -100.0, 100.0)
        self.raw = self.forward(obs)
        arm = np.asarray(arm_targets, dtype=np.float32)
        blocks = {"leg": self.raw, "waist": np.zeros(3, dtype=np.float32), "arm": arm}
        self.last_action = np.array([blocks[b][i] for b, i in self.old_src], dtype=np.float32)
        leg = np.clip(self.raw, -100.0, 100.0) * ACTION_SCALE + self.default_leg
        return leg.astype(float), np.zeros(3)


def configure_usd(stage, root_path):
    """Articulation solver settings of the reference config. Must run before physics starts (changing the USD
    afterwards invalidates the physics simulation view)."""
    from pxr import PhysxSchema, Usd, UsdPhysics
    n = 0
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root_path)):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            pa = PhysxSchema.PhysxArticulationAPI.Apply(prim)
            pa.CreateSolverPositionIterationCountAttr().Set(SOLVER_ITERS[0])
            pa.CreateSolverVelocityIterationCountAttr().Set(SOLVER_ITERS[1])
            pa.CreateEnabledSelfCollisionsAttr().Set(False)
            n += 1
    # Training used Isaac Lab's global physics material: friction 1.0 / 1.0, restitution 0, combine "max". Scenes
    # without a floor material give PhysX's default 0.5 / average and the feet slip (Kosmo, 2026-11-24: the robot
    # fell within 0.2 s). Binding the reference material to the feet reproduces the training foot contact on any
    # floor because the combine mode is max. Only the feet (ankle_roll links): on the hands, max combining would
    # raise the friction of everything they touch to >= 1 and distort grasp / drop judging.
    from pxr import UsdShade
    mat = UsdShade.Material.Define(stage, f"{root_path}/LocoPhysicsMaterial")
    pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    pm.CreateStaticFrictionAttr().Set(FRICTION)
    pm.CreateDynamicFrictionAttr().Set(FRICTION)
    pm.CreateRestitutionAttr().Set(0.0)
    px = PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim())
    px.CreateFrictionCombineModeAttr().Set("max")
    px.CreateRestitutionCombineModeAttr().Set("max")
    feet = []
    for link in FOOT_LINKS:
        prim = stage.GetPrimAtPath(f"{root_path}/{link}")
        if not prim.IsValid():
            raise ValueError(f"no foot link {prim.GetPath()}")
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.strongerThanDescendants, "physics")
        feet.append(str(prim.GetPath()))
    return feet


def configure_gains(robot):
    """Write the reference actuator gains / limits / armature through the physics view (the USD only has
    placeholders); call after robot.initialize()."""
    names = list(robot.dof_names)
    view = robot._articulation_view

    def as_np(x):
        x = x.numpy() if hasattr(x, "numpy") and not hasattr(x, "cpu") else x
        return np.array(x.cpu() if hasattr(x, "cpu") else x, dtype=float).reshape(-1)

    kp, kd = (as_np(v) for v in view.get_gains())
    eff = as_np(view.get_max_efforts())
    vel = as_np(view.get_joint_max_velocities())
    arm = as_np(view.get_armatures())
    for i, n in enumerate(names):
        if n in GAINS:
            p, d, e, v = GAINS[n]
            kp[i], kd[i] = p, d
            if e is not None:
                eff[i] = e
            if v is not None:
                vel[i] = v
            if "hand" not in n:
                arm[i] = ARMATURE
    view.set_gains(kps=kp[None], kds=kd[None])
    view.set_max_efforts(eff[None])
    view.set_max_joint_velocities(vel[None])
    view.set_armatures(arm[None])
    return {n: (float(kp[i]), float(kd[i]), float(eff[i])) for i, n in enumerate(names)}


def finger_drive(robot):
    """(kp, kd, max force) of the Dex1 finger joints as the physics view has them (set by the USD / kosmo layer)."""
    names = list(robot.dof_names)
    view = robot._articulation_view

    def as_np(x):
        x = x.numpy() if hasattr(x, "numpy") and not hasattr(x, "cpu") else x
        return np.array(x.cpu() if hasattr(x, "cpu") else x, dtype=float).reshape(-1)
    kp, kd = (as_np(v) for v in view.get_gains())
    eff = as_np(view.get_max_efforts())
    return {n: (float(kp[i]), float(kd[i]), float(eff[i])) for i, n in enumerate(names) if "hand_Joint" in n}


def describe_colliders(stage, root="/World/Aligned/Collision"):
    """Collision settings of the scene's scanned floor (debug for README_loco.md sub-test N)."""
    from pxr import PhysxSchema, Usd, UsdPhysics
    out = []
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            mc = UsdPhysics.MeshCollisionAPI(prim)
            pc = PhysxSchema.PhysxCollisionAPI(prim)
            out.append({"prim": str(prim.GetPath()),
                        "approximation": mc.GetApproximationAttr().Get() if mc else None,
                        "contactOffset": pc.GetContactOffsetAttr().Get() if pc else None,
                        "restOffset": pc.GetRestOffsetAttr().Get() if pc else None,
                        "apis": [str(a) for a in prim.GetAppliedSchemas()]})
    return out


def add_flat_floor(stage, z, half=20.0, path="/World/LocoFlatFloor"):
    """Debug: a flat two-triangle collider at height z (friction 1.0, combine max), above a scanned floor mesh."""
    from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics, UsdShade
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr([Gf.Vec3f(-half, -half, 0), Gf.Vec3f(half, -half, 0), Gf.Vec3f(half, half, 0),
                        Gf.Vec3f(-half, half, 0)])
    m.CreateFaceVertexCountsAttr([4])
    m.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    m.AddTranslateOp().Set(Gf.Vec3d(-4.2, -5.0, z))
    m.CreateVisibilityAttr("invisible")
    UsdPhysics.CollisionAPI.Apply(m.GetPrim())
    mat = UsdShade.Material.Define(stage, path + "_mat")
    pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    pm.CreateStaticFrictionAttr().Set(FRICTION)
    pm.CreateDynamicFrictionAttr().Set(FRICTION)
    PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim()).CreateFrictionCombineModeAttr().Set("max")
    UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mat, UsdShade.Tokens.strongerThanDescendants, "physics")
    return path


def tracking_report(robot, loco, target, tag=""):
    """Debug (sub-test P): leg target vs actual, applied effort and active limits."""
    v = robot._articulation_view

    def a(x):
        x = x.cpu() if hasattr(x, "cpu") else x
        return np.asarray(x, dtype=float).reshape(-1)
    q = a(robot.get_joint_positions())
    dq = a(robot.get_joint_velocities())
    try:
        eff = a(v.get_applied_joint_efforts())
    except Exception:
        eff = np.full(len(q), np.nan)
    emax, vmax = a(v.get_max_efforts()), a(v.get_joint_max_velocities())
    rows = []
    for k, i in enumerate(loco.i_leg):
        rows.append(f"{LEGS[k].replace('_joint', '')}: tgt {target[i]:+.2f} q {q[i]:+.2f} err {target[i] - q[i]:+.2f} "
                    f"dq {dq[i]:+.2f} tau {eff[i]:+.1f}/{emax[i]:.0f} vmax {vmax[i]:.1f}")
    return f"[P]{tag} " + " | ".join(rows)
