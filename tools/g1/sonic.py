"""NVIDIA GEAR-SONIC whole-body controller for the G1 in tools/g1/run_episode.py --base floating --loco-ctrl sonic.

The stack AA-Robotics-Sim and RAX/HumanoidArena use: a kinematic planner turns a velocity command into a 50 Hz
reference motion (root pose + 29 joints); the SONIC encoder turns ~1 s of that reference into a 64-d token; the
decoder turns the token + 10 frames of measured state into 29 joint-position targets (legs, waist and arms).
While walking, the arm and waist joints of the reference are replaced by the caller's targets (the deploy code's
upper-body override), so the evaluated model keeps the arms and SONIC keeps the balance.

Reference implementations this file follows (numbers and layouts copied from them, see README_sonic.md):
  * NVlabs/GR00T-WholeBodyControl gear_sonic_deploy/src/g1/g1_deploy_onnx_ref (C++ deploy: planner context,
    30 -> 50 Hz resampling, 8-frame blend, replan rules, heading alignment, action decode)
  * rax-humanoid-arena HumanoidArena/isaaclab_twist2_g1/action_provider/action_provider_sonic.py (Python/ONNX in
    Isaac Lab: encoder 1762 / decoder 994 layout, history order, PD gains used in Isaac)
Models: HF nvidia/GEAR-SONIC rev 6733128a (model_encoder.onnx, model_decoder.onnx, planner_sonic.onnx = V2 planner),
run with onnxruntime on CPU (encoder ~4 ms, decoder ~1 ms, planner ~0.2 s per replan).
Pure numpy + onnxruntime: no Isaac imports at module level.
"""
import math

import numpy as np

# 29 body joints in SONIC / IsaacLab order (encoder, decoder and action all use this order)
SONIC_ORDER = [
    "left_hip_pitch_joint", "right_hip_pitch_joint", "waist_yaw_joint", "left_hip_roll_joint", "right_hip_roll_joint",
    "waist_roll_joint", "left_hip_yaw_joint", "right_hip_yaw_joint", "waist_pitch_joint", "left_knee_joint",
    "right_knee_joint", "left_shoulder_pitch_joint", "right_shoulder_pitch_joint", "left_ankle_pitch_joint",
    "right_ankle_pitch_joint", "left_shoulder_roll_joint", "right_shoulder_roll_joint", "left_ankle_roll_joint",
    "right_ankle_roll_joint", "left_shoulder_yaw_joint", "right_shoulder_yaw_joint", "left_elbow_joint",
    "right_elbow_joint", "left_wrist_roll_joint", "right_wrist_roll_joint", "left_wrist_pitch_joint",
    "right_wrist_pitch_joint", "left_wrist_yaw_joint", "right_wrist_yaw_joint"]
# the planner's mujoco_qpos joint order (Unitree hardware / URDF order)
MUJOCO_ORDER = [f"{s}_{j}_joint" for s in ("left", "right") for j in
                ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")] + \
               ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"] + \
               [f"{s}_{j}_joint" for s in ("left", "right") for j in
                ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")]
S2M = np.array([MUJOCO_ORDER.index(n) for n in SONIC_ORDER])     # sonic index k -> mujoco index
# upper body (waist + arms) in sonic order: overridden by the caller's targets (deploy: upper_body_joint_isaaclab_order)
UPPER = np.array([2, 5, 8, 11, 12, 15, 16, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28])
UPPER_NAMES = [SONIC_ORDER[i] for i in UPPER]
ARMS = np.array([11, 12, 15, 16, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28])     # the 14 arm joints (sonic order)

DEFAULT = np.array([-0.312, -0.312, 0, 0, 0, 0, 0, 0, 0, 0.669, 0.669, 0.2, 0.2, -0.363, -0.363, 0.2, -0.2, 0, 0,
                    0, 0, 0.6, 0.6, 0, 0, 0, 0, 0, 0], np.float32)
# action_scale = 0.25 * effort_limit / stiffness (deploy policy_parameters.hpp)
ACTION_SCALE = np.array([0.3506614566, 0.3506614566, 0.5475464463, 0.3506614566, 0.3506614566, 0.4385773242,
                         0.5475464463, 0.5475464463, 0.4385773242, 0.3506614566, 0.3506614566] + [0.4385773242] * 14 +
                        [0.0745008737] * 4, np.float32)

# Actuator models of the training config (gear_sonic/envs/manager_env/robots/g1.py): stiffness = armature * w^2,
# damping = 2 * zeta * armature * w, w = 10 Hz * 2 pi, zeta = 2.
_W = 10.0 * 2.0 * math.pi
_ARM = {"7520_22": 0.025101925, "7520_14": 0.010177520, "5020": 0.003609725, "4010": 0.00425, "2x5020": 2 * 0.003609725}
_MOTOR = ["7520_22", "7520_22", "7520_14", "7520_22", "7520_22", "2x5020", "7520_14", "7520_14", "2x5020", "7520_22",
          "7520_22", "5020", "5020", "2x5020", "2x5020", "5020", "5020", "2x5020", "2x5020", "5020", "5020", "5020",
          "5020", "5020", "5020", "4010", "4010", "4010", "4010"]
ARMATURE = np.array([_ARM[m] for m in _MOTOR], np.float32)
KP_TRAIN = ARMATURE * _W ** 2
KD_TRAIN = 2.0 * 2.0 * ARMATURE * _W
# Gains RAX uses in Isaac Lab (action_provider_sonic.py SONIC_PD_KP/KD: deploy values, ankle pitch / shoulder roll /
# shoulder yaw / elbow kp raised by them).
KP_RAX = np.array([99.02755, 99.02755, 40.168964, 99.02755, 99.02755, 28.445627, 40.168964, 40.168964, 28.445627,
                   99.02755, 99.02755, 14.222814, 14.222814, 48.445627, 48.445627, 34.222814, 34.222814, 28.445627,
                   28.445627, 24.222814, 24.222814, 19.222814, 19.222814, 14.222814, 14.222814, 16.77876, 16.77876,
                   16.77876, 16.77876], np.float32)
KD_RAX = np.array([3.1559467, 3.1559467, 1.2792531, 3.1559467, 3.1559467, 0.90733415, 1.2792531, 1.2792531, 0.90733415,
                   3.1559467, 3.1559467, 0.45366707, 0.45366707, 0.90733415, 0.90733415, 0.45366707, 0.45366707,
                   0.90733415, 0.90733415, 0.45366707, 0.45366707, 0.45366707, 0.45366707, 0.45366707, 0.45366707,
                   0.53407073, 0.53407073, 0.53407073, 0.53407073], np.float32)
EFFORT = np.array([139, 139, 88, 139, 139, 50, 88, 88, 50, 139, 139, 25, 25, 50, 50, 25, 25, 50, 50, 25, 25, 25, 25,
                   25, 25, 5, 5, 5, 5], np.float32)
GAIN_SETS = {"rax": (KP_RAX, KD_RAX), "train": (KP_TRAIN, KD_TRAIN)}

PHYSICS_DT, CONTROL_DT = 0.005, 0.02       # 200 Hz physics, 50 Hz policy (deploy control_dt_ 0.02, sim 200 Hz)
PLAN_EVERY = 5                              # planner thread at 10 Hz
ROOT_Z = 0.80
PLANNER_HEIGHT = 0.788740                   # PlannerConfig default_height (context initialisation)
SOLVER_ITERS = (8, 4)                       # G129_CFG_WITH_DEX3_WHOLEBODY in HumanoidArena
# planner V2 modes used here
IDLE, SLOW_WALK, WALK, OBJECT_CARRYING = 0, 1, 2, 21
STATIC_MODES = {0, 4, 5, 6, 7, 9}
# planner_sonic with height -1 (its "default") in the kneel / lying modes 5, 6, 7 returns a broken reference (root z
# jumping 0.9 -> 8.5 m between frames; the robot fell in 2 s, capability bench 11-27); any explicit height gives the
# normal kneel (root 0.38 m two knees / 0.42 m one knee, same for 0.3-0.7). Squat (4) and idle are fine with -1.
KNEEL_MODES, KNEEL_HEIGHT = {5, 6, 7}, 0.5
BEND_MIN = 0.05                             # rad, waist pitch above which SonicLoco.waist_direct applies
BEND_KI, BEND_INT_MAX = 3.0, 0.45           # 1/s, rad: integral on the waist-pitch target while bending
# waist-pitch PD while bending (x the rax gains 28.4 / 0.91): with the plain gains a 15 deg bend oscillated 10-30 deg
# at ~2.5 Hz and SONIC stepped back 0.55-0.75 m; kd x6 alone sagged to 26 deg; x4 / x8: 15.3 deg, drift 0.09 m (bench)
BEND_KP_X, BEND_KD_X = 4.0, 8.0
# facing at most FACING_LEAD ahead of the measured heading while turning (10 deg: in-place turns crawl at 0.1 rad/s;
# 30 deg: 0.36-0.40 rad/s); with wz ~ 0 a facing more than FACING_SNAP off the heading is pulled back to it
# (bench S7: after an in-place LEFT turn the robot still swings back ~15 deg, clients close the loop on heading)
ARM_SLEW = 3.0                              # rad/s, direct arm targets
FACING_LEAD = math.radians(30)
FACING_SNAP = math.radians(5)
REPLAN_S = 1.0                              # periodic replan while moving (deploy replan_interval_)
BLEND_FRAMES = 8
LOOKAHEAD = 2                               # motion_look_ahead_steps
ENC_DIM, DEC_DIM = 1762, 994
# encoder input blocks (observation_config.yaml order); mode 0 ("g1") uses joint pos / vel / anchor step5
ENC_BLOCKS = [("encoder_mode_4", 4), ("motion_joint_positions_10frame_step5", 290),
              ("motion_joint_velocities_10frame_step5", 290), ("motion_root_z_position_10frame_step5", 10),
              ("motion_root_z_position", 1), ("motion_anchor_orientation", 6),
              ("motion_anchor_orientation_10frame_step5", 60), ("motion_joint_positions_lowerbody_10frame_step5", 120),
              ("motion_joint_velocities_lowerbody_10frame_step5", 120), ("vr_3point_local_target", 9),
              ("vr_3point_local_orn_target", 12), ("smpl_joints_10frame_step1", 720),
              ("smpl_anchor_orientation_10frame_step1", 60), ("motion_joint_positions_wrists_10frame_step1", 60)]
ENC_OFF = {}
_o = 0
for _n, _d in ENC_BLOCKS:
    ENC_OFF[_n] = (_o, _o + _d)
    _o += _d
assert _o == ENC_DIM


# ---------------------------------------------------------------- quaternions (w, x, y, z)
def qnorm(q):
    q = np.asarray(q, np.float64)
    return q / max(np.linalg.norm(q), 1e-12)


def qconj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def qrot_inv(q, v):
    """Rotate world vector v into the frame of q."""
    p = qmul(qmul(qconj(q), np.array([0.0, *v])), q)
    return p[1:]


def qheading(q):
    q = qnorm(q)
    yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
    return np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])


def qyaw(q):
    return math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))


def qslerp(a, b, t):
    a, b = qnorm(a), qnorm(b)
    d = float(np.dot(a, b))
    if d < 0:
        b, d = -b, -d
    if d > 0.9995:
        return qnorm(a + t * (b - a))
    th = math.acos(d)
    return (math.sin((1 - t) * th) * a + math.sin(t * th) * b) / math.sin(th)


def rot6d(q):
    """First two columns of the rotation matrix, row-major [r00, r01, r10, r11, r20, r21] (deploy convention)."""
    w, x, y, z = qnorm(q)
    return np.array([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z),
                     2 * (x * z - w * y), 2 * (y * z + w * x)], np.float32)


# ---------------------------------------------------------------- reference motion (50 Hz)
class Motion:
    def __init__(self, pos, quat, jp, jv):
        self.pos, self.quat, self.jp, self.jv = pos, quat, jp, jv     # (T,3) (T,4) (T,29 sonic) (T,29)

    @property
    def T(self):
        return len(self.pos)

    def sample(self, f):
        """Interpolated (pos, quat, joints) at fractional 50 Hz frame f."""
        f = min(max(f, 0.0), self.T - 1)
        i0 = int(math.floor(f))
        i1 = min(i0 + 1, self.T - 1)
        w = f - i0
        return ((1 - w) * self.pos[i0] + w * self.pos[i1], qslerp(self.quat[i0], self.quat[i1], w),
                (1 - w) * self.jp[i0] + w * self.jp[i1])


def resample_50hz(qpos30):
    """Planner output (N, 36) at 30 Hz -> Motion at 50 Hz (deploy ResampleGeneratedSequence50Hz)."""
    n = len(qpos30)
    T = int(math.floor(n / 30.0 * 50.0))
    pos, quat, jp = np.zeros((T, 3)), np.zeros((T, 4)), np.zeros((T, 29))
    for f in range(T):
        x = f / 50.0 * 30.0
        i0 = min(int(math.floor(x)), n - 1)
        i1 = min(i0 + 1, n - 1)
        w = x - i0
        a, b = qpos30[i0], qpos30[i1]
        pos[f] = (1 - w) * a[:3] + w * b[:3]
        quat[f] = qslerp(a[3:7], b[3:7], w)
        jm = (1 - w) * a[7:] + w * b[7:]
        jp[f] = jm[S2M]
    jv = np.zeros_like(jp)
    if T > 1:
        jv[:-1] = (jp[1:] - jp[:-1]) * 50.0
        jv[-1] = jv[-2]
    return Motion(pos, quat, jp, jv)


class SonicWBC:
    """Planner + encoder + decoder. step() once per 50 Hz control tick; returns 29 targets in SONIC order."""

    def __init__(self, model_dir, encoder_fill="cpp", walk_mode=SLOW_WALK):
        import onnxruntime as ort
        opts = ort.SessionOptions()
        opts.log_severity_level = 3
        prov = ["CPUExecutionProvider"]
        self.enc = ort.InferenceSession(f"{model_dir}/model_encoder.onnx", opts, providers=prov)
        self.dec = ort.InferenceSession(f"{model_dir}/model_decoder.onnx", opts, providers=prov)
        self.plan = ort.InferenceSession(f"{model_dir}/planner_sonic.onnx", opts, providers=prov)
        self.plan_inputs = {i.name for i in self.plan.get_inputs()}
        self.posture = (IDLE, -1.0)          # set_posture()
        self.encoder_fill = encoder_fill      # "cpp": zero the blocks mode 0 does not use; "rax": also fill
        self.walk_mode = walk_mode            # motion_anchor_orientation and the wrist block like RAX does
        self.n_plans, self.plan_s = 0, 0.0

    # ------------------------------------------------------------ planner
    def _run_planner(self, context, mode, speed, move_dir, facing):
        import time
        feed = dict(context_mujoco_qpos=context[None].astype(np.float32),
                    target_vel=np.array([speed], np.float32), mode=np.array([mode], np.int64),
                    movement_direction=np.array([move_dir], np.float32),
                    facing_direction=np.array([facing], np.float32),
                    height=np.array([self.posture[1] if mode == self.posture[0] else -1.0], np.float32),
                    random_seed=np.array([1234], np.int64), has_specific_target=np.zeros((1, 1), np.int64),
                    specific_target_positions=np.zeros((1, 4, 3), np.float32),
                    specific_target_headings=np.zeros((1, 4), np.float32),
                    allowed_pred_num_tokens=np.array([[0, 0, 0, 1, 1, 1, 0, 0, 0, 0, 0]], np.int64))
        t0 = time.perf_counter()
        out = self.plan.run(None, {k: v for k, v in feed.items() if k in self.plan_inputs})
        self.plan_s += time.perf_counter() - t0
        self.n_plans += 1
        n = int(np.asarray(out[1]).reshape(-1)[0])
        return resample_50hz(np.asarray(out[0])[0, :n].astype(np.float64))

    def _context(self, gen_frame):
        ctx = np.zeros((4, 36))
        for n in range(4):
            pos, quat, jp = self.motion.sample((gen_frame / 50.0 + n / 30.0) * 50.0)
            ctx[n, :3], ctx[n, 3:7] = pos, quat
            ctx[n, 7 + S2M] = jp
        return ctx

    def _blend_in(self, gen, fgen):
        """Deploy CurrentFrameAdvancement: cross-fade the new plan in over 8 frames starting at fgen."""
        old, cur = self.motion, self.cur
        blend_start = max(0, fgen - cur)
        L = fgen - cur + gen.T
        pos, quat, jp, jv = np.zeros((L, 3)), np.zeros((L, 4)), np.zeros((L, 29)), np.zeros((L, 29))
        for f in range(L):
            fo = min(max(f + cur, 0), old.T - 1)
            fn = min(max(f + cur - fgen, 0), gen.T - 1)
            w = min(max((f - blend_start) / BLEND_FRAMES, 0.0), 1.0)
            pos[f] = (1 - w) * old.pos[fo] + w * gen.pos[fn]
            quat[f] = qslerp(old.quat[fo], gen.quat[fn], w)
            jp[f] = (1 - w) * old.jp[fo] + w * gen.jp[fn]
            jv[f] = (1 - w) * old.jv[fo] + w * gen.jv[fn]
        self.motion, self.cur = Motion(pos, quat, jp, jv), 0

    def _movement_state(self, cmd):
        vx, vy, wz = (float(c) for c in cmd)
        v = math.hypot(vx, vy)
        fa = self.facing_angle
        facing = (math.cos(fa), math.sin(fa), 0.0)
        if v < 0.05:
            return (self.posture[0], -1.0, (0.0, 0.0, 0.0), facing)
        d = math.atan2(vy, vx) + fa
        speed = min(max(v, 0.2), 0.8) if self.walk_mode in (SLOW_WALK, OBJECT_CARRYING) else -1.0
        return (self.walk_mode, speed, (math.cos(d), math.sin(d), 0.0), facing)

    def _maybe_replan(self, cmd):
        st = self._movement_state(cmd)
        last = self.last_state
        self.replan_timer += PLAN_EVERY * CONTROL_DT
        timer_fired = self.replan_timer >= REPLAN_S - 1e-9
        if timer_fired:
            self.replan_timer = 0.0
        changed_hard = last is None or st[0] != last[0] or st[3] != last[3]
        changed_soft = st[0] not in STATIC_MODES and (st[1] != last[1] or st[2] != last[2] or
                                                      (timer_fired and st[1] != 0)) if last is not None else True
        if not (changed_hard or changed_soft):
            return
        fgen = self.cur + LOOKAHEAD
        gen = self._run_planner(self._context(fgen), *st)
        self._blend_in(gen, fgen)
        self.last_state = st

    def set_posture(self, mode=IDLE, height=-1.0):
        """Standing posture (planner V2 static mode: 0 idle, 4 squat, 5 / 6 kneel ...) and its planner height
        (-1 = the planner's default). Used while the base command is zero; forces a replan."""
        if int(mode) in KNEEL_MODES and height < 0:
            height = KNEEL_HEIGHT
        self.posture = (int(mode), float(height))
        self.last_state = None

    # ------------------------------------------------------------ episode
    def reset(self, base_quat, q29):
        """q29: measured body joints in SONIC order. Builds the first (idle) plan and aligns its heading."""
        ctx = np.zeros((4, 36))
        ctx[:, 2], ctx[:, 3] = PLANNER_HEIGHT, 1.0
        ctx[:, 7 + S2M] = q29
        self.facing_angle = 0.0
        self.last_state, self.replan_timer, self.tick = None, 0.0, 0
        st = (IDLE, -1.0, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
        self.motion, self.cur = self._run_planner(ctx, *st), 0
        self.last_state = st
        # heading alignment (deploy ComputeApplyDeltaHeading): planner yaw 0 <-> robot heading now
        self.delta_heading = qmul(qheading(base_quat), qconj(qheading(self.motion.quat[0])))
        self.hist_q = np.tile((q29 - DEFAULT)[None], (10, 1)).astype(np.float32)
        self.hist_dq = np.zeros((10, 29), np.float32)
        self.hist_w = np.zeros((10, 3), np.float32)
        self.hist_g = np.zeros((10, 3), np.float32)
        self.hist_a = np.zeros((10, 29), np.float32)
        self.raw = np.zeros(29, np.float32)

    def step(self, base_quat, ang_vel_body, q29, dq29, cmd, upper=None):
        """base_quat wxyz (world), ang_vel_body (pelvis frame), q29/dq29 measured (SONIC order), cmd (vx, vy, wz)
        in the robot frame, upper: 17 targets for UPPER (waist + arms) or None (follow the planner)."""
        # facing: integrate wz, but anchored to the measured heading (planner frame) so it cannot wind up: at most
        # FACING_LEAD ahead while turning, and snapped back to the actual heading once wz ~ 0 (otherwise the robot
        # keeps turning towards the integrated angle after it stops; sub-test S7)
        actual = qyaw(qnorm(base_quat)) - qyaw(self.delta_heading)
        wz = float(cmd[2])
        diff = (self.facing_angle - actual + math.pi) % (2 * math.pi) - math.pi
        if abs(wz) < 0.05:
            if abs(diff) > FACING_SNAP:
                self.facing_angle = actual
        else:
            diff = min(max(diff + wz * CONTROL_DT, -FACING_LEAD), FACING_LEAD)
            self.facing_angle = actual + diff
        if self.tick % PLAN_EVERY == 0:
            self._maybe_replan(cmd)
        self.tick += 1
        self.cur = min(self.cur + 1, self.motion.T - 1)
        frames = [min(self.cur + 5 * k, self.motion.T - 1) for k in range(10)]
        jp = self.motion.jp[frames].copy()
        jv = self.motion.jv[frames].copy()
        if upper is not None:
            jp[:, UPPER] = np.asarray(upper)[None]
            jv[:, UPPER] = 0.0
        bq = qnorm(base_quat)
        anchors = np.stack([rot6d(qmul(qconj(bq), qmul(self.delta_heading, self.motion.quat[f]))) for f in frames])
        x = np.zeros(ENC_DIM, np.float32)

        def put(name, v):
            a, b = ENC_OFF[name]
            x[a:b] = np.asarray(v, np.float32).reshape(-1)
        put("motion_joint_positions_10frame_step5", jp)
        put("motion_joint_velocities_10frame_step5", jv)
        put("motion_anchor_orientation_10frame_step5", anchors)
        if self.encoder_fill == "rax":
            put("motion_anchor_orientation", anchors[0])
            put("motion_joint_positions_wrists_10frame_step1", jp[:, [23, 24, 25, 26, 27, 28]])
        token = self.enc.run(None, {"obs_dict": x[None]})[0].reshape(-1)
        self.hist_q = np.roll(self.hist_q, -1, 0)
        self.hist_q[-1] = np.asarray(q29) - DEFAULT
        self.hist_dq = np.roll(self.hist_dq, -1, 0)
        self.hist_dq[-1] = dq29
        self.hist_w = np.roll(self.hist_w, -1, 0)
        self.hist_w[-1] = ang_vel_body
        self.hist_g = np.roll(self.hist_g, -1, 0)
        self.hist_g[-1] = qrot_inv(bq, [0.0, 0.0, -1.0])
        obs = np.concatenate([token, self.hist_w.reshape(-1), self.hist_q.reshape(-1), self.hist_dq.reshape(-1),
                              self.hist_a.reshape(-1), self.hist_g.reshape(-1)]).astype(np.float32)
        raw = self.dec.run(None, {"obs_dict": obs[None]})[0].reshape(-1)[:29].astype(np.float32)
        self.hist_a = np.roll(self.hist_a, -1, 0)
        self.hist_a[-1] = raw
        self.raw = raw
        return DEFAULT + raw * ACTION_SCALE

    def ref_now(self):
        """Current reference root pose (planner frame, heading-aligned yaw) for logging."""
        q = qmul(self.delta_heading, self.motion.quat[self.cur])
        return self.motion.pos[self.cur], qyaw(q)


class SonicLoco:
    """Adapter for run_episode.py: full-DOF arrays in the articulation's order.
    tick() returns the joint-position targets to apply: 29 body joints from SONIC, everything else (fingers) from the
    caller's target. The caller's waist + arm targets go to SONIC as the upper-body reference."""

    def __init__(self, model_dir, dof_names, encoder_fill="cpp", walk_mode=SLOW_WALK, arm_mode="sonic"):
        """arm_mode "sonic": SONIC outputs the arm targets (tracks the reference ~3-9 cm at the palm, sub-test S5);
        "direct": SONIC's arm outputs are replaced by the caller's arm targets (joint PD tracks them directly),
        SONIC keeps legs + waist and sees the arms in its observation."""
        self.wbc = SonicWBC(model_dir, encoder_fill=encoder_fill, walk_mode=walk_mode)
        self.body = np.array([list(dof_names).index(n) for n in SONIC_ORDER])
        self.upper_full = self.body[UPPER]
        self.arm_full = self.body[ARMS]
        self.arm_mode = arm_mode
        self.arm_prev = None
        self.started = False
        self.raw = np.zeros(29, np.float32)
        # bend at the waist: SONIC keeps the torso upright whatever waist-pitch reference it gets (bench bend_*: 30 deg
        # asked -> 2-7 deg); with waist_direct the caller's waist-pitch target goes straight to the joint PD (like the
        # direct arms, plus an integral term: the waist PD sags under the torso) while it asks for more than BEND_MIN,
        # SONIC balances the rest. Off unless the caller asks for a bend (runner action "waist_bend"): task files
        # start with small waist pitches (K03 0.108 rad) and executing those changed the K03 reference run.
        self.waist_direct = False
        self.wp_full = self.body[SONIC_ORDER.index("waist_pitch_joint")]
        self.wp_int = 0.0                     # integral correction (waist PD kp 28 N m/rad sags under the torso)
        self.bend_gain_hook = None            # fn(active): stiffer waist-pitch PD while bending (bend_gain_hook())
        self.bend_on = False
        self.arm_post = None                  # fn(out, q_full) -> out: direct-arm correction (carry_level.CarryLevel)

    def hold(self, target_full):
        """Before the controller starts (landing): body at the SONIC default, upper body at the caller's target."""
        out = np.array(target_full, dtype=float).copy()
        out[self.body] = DEFAULT
        out[self.upper_full] = np.asarray(target_full)[self.upper_full]
        self.started = False
        self.arm_prev = None
        return out

    def tick(self, base_quat, ang_vel_world, q_full, dq_full, cmd, target_full):
        base_quat = np.asarray(base_quat, dtype=float)
        q_full, dq_full = np.asarray(q_full, dtype=float), np.asarray(dq_full, dtype=float)
        if not self.started:
            self.wbc.reset(base_quat, q_full[self.body])
            self.started = True
        w_body = qrot_inv(base_quat, np.asarray(ang_vel_world, dtype=float))
        tf = np.asarray(target_full, dtype=float).copy()
        # slew limit on the arm targets (both what SONIC sees as the upper-body reference and, with direct arms,
        # what the arm PD gets): a one-row jump to another arm pose made SONIC throw the robot 0.35 m in 0.3 s
        # (README_sonic.md, K03 runs 1-2); <= ARM_SLEW rad/s per joint
        # (waist + arms: the whole upper-body reference; arm_prev keeps the 17 upper joints, sonic UPPER order)
        if self.arm_prev is None:
            self.arm_prev = q_full[self.upper_full].copy()
        step = ARM_SLEW * CONTROL_DT
        self.arm_prev = self.arm_prev + np.clip(tf[self.upper_full] - self.arm_prev, -step, step)
        tf[self.upper_full] = self.arm_prev
        upper = tf[self.upper_full]
        tgt = self.wbc.step(base_quat, w_body, q_full[self.body], dq_full[self.body], cmd, upper)
        self.raw = self.wbc.raw
        out = tf.copy()
        out[self.body] = tgt
        if self.arm_mode == "direct":
            out[self.arm_full] = tf[self.arm_full]
            if self.arm_post is not None:
                out = self.arm_post(out, q_full)
        if self.waist_direct and abs(tf[self.wp_full]) > BEND_MIN:
            des = float(tf[self.wp_full])
            self.wp_int = float(np.clip(self.wp_int + BEND_KI * (des - float(q_full[self.wp_full])) * CONTROL_DT,
                                        -BEND_INT_MAX, BEND_INT_MAX))
            out[self.wp_full] = des + self.wp_int
            bend = True
        else:
            self.wp_int = 0.0
            bend = False
        if bend != self.bend_on:
            self.bend_on = bend
            if self.bend_gain_hook is not None:
                self.bend_gain_hook(bend)
        return out



def bend_gain_hook(robot):
    """SonicLoco.bend_gain_hook for this articulation: waist-pitch kp x BEND_KP_X, kd x BEND_KD_X while bending, the
    gains read now (call after configure_gains) otherwise."""
    view = robot._articulation_view
    wp = list(robot.dof_names).index("waist_pitch_joint")

    def as_np(v):
        return np.array(v.cpu() if hasattr(v, "cpu") else v, dtype=float).reshape(-1)
    kp0, kd0 = (as_np(v) for v in view.get_gains())
    kp1, kd1 = kp0.copy(), kd0.copy()
    kp1[wp] *= BEND_KP_X
    kd1[wp] *= BEND_KD_X

    def hook(active):
        kp, kd = (kp1, kd1) if active else (kp0, kd0)
        view.set_gains(kps=kp[None], kds=kd[None])
    return hook

# ---------------------------------------------------------------- Isaac setup helpers
def configure_usd(stage, root_path):
    """Before physics starts: solver iterations, self-collisions off (HumanoidArena G1 wholebody config).
    (A cap on the links' depenetration speed was tried against counter contacts and removed: it broke the grip on
    the cart bar, runs k03d / k03e.)"""
    from pxr import PhysxSchema
    prim = stage.GetPrimAtPath(f"{root_path}/pelvis")
    api = PhysxSchema.PhysxArticulationAPI.Apply(prim)
    api.CreateSolverPositionIterationCountAttr().Set(SOLVER_ITERS[0])
    api.CreateSolverVelocityIterationCountAttr().Set(SOLVER_ITERS[1])
    api.CreateEnabledSelfCollisionsAttr().Set(False)


def configure_gains(robot, gains="rax", armature="train", arm_kp_scale=1.0):
    """After robot.initialize(): body-joint PD gains, effort limits and armature through the physics view.
    Fingers are left to the USD / kosmo physics layer."""
    names = list(robot.dof_names)
    view = robot._articulation_view

    def as_np(v):
        v = v.numpy() if hasattr(v, "numpy") and not hasattr(v, "cpu") else v
        return np.array(v.cpu() if hasattr(v, "cpu") else v, dtype=float).reshape(-1)
    kp, kd = (as_np(v) for v in view.get_gains())
    eff, arm = as_np(view.get_max_efforts()), as_np(view.get_armatures())
    KP, KD = GAIN_SETS[gains]
    for k, n in enumerate(SONIC_ORDER):
        i = names.index(n)
        sc = arm_kp_scale if k in ARMS else 1.0
        kp[i], kd[i], eff[i] = KP[k] * sc, KD[k] * math.sqrt(sc), EFFORT[k]
        arm[i] = ARMATURE[k] if armature == "train" else 0.0
    view.set_gains(kps=kp[None], kds=kd[None])
    view.set_max_efforts(eff[None])
    view.set_armatures(arm[None])
    return {n: (float(kp[names.index(n)]), float(kd[names.index(n)])) for n in ("left_hip_pitch_joint",
                                                                               "left_ankle_pitch_joint",
                                                                               "left_elbow_joint")}
