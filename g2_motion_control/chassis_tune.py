"""G2 移动版底盘运控外挂优化（从 bmk/adapters/geniesim_chassis_tune.py 拷贝，同步改动时两处一起改）。不改 genie_sim 源码，由 install.install_from_env 按环境变量挂上，缺省都不开。

1. BMK_CHASSIS_TUNE='{"max_speed": 0.6, "max_yaw_rate": 0.9, "max_accel": 0.6, "pace": 1.5}'
   底盘位姿伺服（benchmark/envs/chassis_pose.py 的 SwervePosePlanner）限速、限加速度、按段长走：
   - max_speed / max_yaw_rate：线速度 / 角速度上限（原来 1.0 m/s、1.57 rad/s）；
   - max_accel：轮子线加速度上限 m/s²（原来用资产驻车滤波的 maxWheelAcceleration，换算成线加速度约 1.4–2 m/s²）；
   - pace：按剩余时间走——每个伺服周期速度上限取 pace × 剩余距离 / 剩余时间（不低于 0.1 m/s、0.2 rad/s），
     段长给多久就大致用多久走完，不再“先冲到 1 m/s、过冲再退回”（2026-11-28 实测：1.2 m / 4.4 s 的一段冲到
     0.97 m/s、过冲 9 cm）。base_move（Agent2Act 按 0.5 m/s 算段长）和导航技能都受益。
   段长到点以后的保持伺服不受影响。

2. BMK_SETTLE_CHASSIS_TOL='0.02,1.0,0.005'（位置 m、朝向 °、线速度 m/s）
   按需等停稳：free_base 任务每次取观测前要等整机停稳（genie_sim pi_env._wait_robot_settled），其中底盘要求离目标
   < 2 mm、< 0.1°、速度 < 5 mm/s —— 推车、贴着柜台、手臂反作用推底盘时几乎达不到，每次白等满 2 仿真秒。这里把底盘
   这一项放宽到给定值（手臂 / 腰 / 头 / 夹爪的判据不变），停得够稳就开始下一步。
   速度阈值别放宽：2026-11-28 放到 3 cm/s 时，底盘还在漂就取观测，Agent2Act 的“末端位姿 vs 关节正解”一致性检查
   差 1.5 cm、五个候选全被拒（K02 L2 第一步就结束）。只放宽位置 / 朝向（被手臂反作用推开回不到 2 mm 以内的情况）。
   逻辑照搬 pi_env._wait_robot_settled（genie_sim a3995e9），只把三个底盘阈值换成参数。

3. BMK_ATOMIC_OBS=1（设了 BMK_SETTLE_CHASSIS_TOL 时自动打开）
   观测同一时刻取：pi_env.get_observation 在一次物理回调里读关节，之后再从另一个线程分两次读 base_link、
   arm_base_link 的世界位姿拼 arm_base_transform —— 底盘还在动时三次读数不在同一物理步，Agent2Act 用
   “末端（arm_base_transform 换到 base_link）vs 关节正解”做一致性检查就对不上（11-28 放宽速度阈值后差 1.5 cm、
   候选全拒的根因）。这里让那次 get_obs_bundle 顺带取这两个连杆位姿（同一物理回调），arm_base_transform 用它算。
   底盘静止时结果和原来一样。
"""
from __future__ import annotations

import json
import math
import time

ATOMIC_LINKS = ("base_link", "arm_base_link")
stats = {"atomic_obs": 0, "atomic_fallback": 0, "settle_calls": 0, "settle_ok": 0, "settle_timeout": 0, "settle_sim_s": 0.0}


def install_tune(cfg: dict) -> None:
    from geniesim_benchmark.benchmark.envs import chassis_pose

    vmax_env = cfg.get("max_speed")
    wmax_env = cfg.get("max_yaw_rate")
    amax = cfg.get("max_accel")
    pace = cfg.get("pace")
    orig_solve = chassis_pose.SwervePosePlanner.solve

    def solve(self, error, state, remaining, acceleration):
        if not hasattr(self, "_tune_v0"):
            self._tune_v0 = min(self.max_speed, float(vmax_env)) if vmax_env else self.max_speed
            self._tune_w0 = min(self.max_yaw_rate, float(wmax_env)) if wmax_env else self.max_yaw_rate
        v, w = self._tune_v0, self._tune_w0
        if pace and remaining > 0:
            d = math.hypot(float(error[0]), float(error[1]))
            v = min(v, max(0.1, float(pace) * d / remaining))
            w = min(w, max(0.2, float(pace) * abs(float(error[2])) / remaining))
        self.max_speed, self.max_yaw_rate = v, w
        if amax:
            acceleration = min(float(acceleration), float(amax) / self.radius)   # 轮子角加速度（rad/s²）
        return orig_solve(self, error, state, remaining, acceleration)

    chassis_pose.SwervePosePlanner.solve = solve
    print(f"[bmk] 底盘伺服调参：{json.dumps(cfg)}", flush=True)


def install_settle(pos_m: float, yaw_deg: float, speed: float) -> None:
    import numpy as np
    from geniesim_benchmark.benchmark.envs import pi_env

    yaw_tol = math.radians(yaw_deg)

    def _wait_robot_settled(self, *, arm=None, waist=None, head=None, gripper=None):
        eps = float(self.cfg.get("infer_settle_eps", 1e-2))
        timeout = float(self.cfg.get("infer_settle_timeout", 2.0))
        stable_for = float(self.cfg.get("infer_settle_stable_time", 0.1))
        targets = {}
        for group, values in (("arm", arm), ("waist", waist), ("head", head)):
            if values is not None:
                targets.update(zip(self.cfg[group + "_joints"], map(float, values)))
        fingers = self.cfg["gripper_joints"] if gripper is not None else []
        previous = None
        stable_since = None
        deadline = time.monotonic() + float(self.cfg.get("infer_settle_wall_timeout", 30.0))
        start_sim = None
        now = None
        stats["settle_calls"] += 1
        while time.monotonic() < deadline:
            self.api_core.check_chassis_servo()
            bundle = self.data_courier.get_obs_bundle(fetch_images=False, link_names=("base_link",))
            js = bundle.get("joint_state") or {}
            now = float(bundle["simulation_time"])
            if start_sim is None:
                start_sim = now
            if now - start_sim >= timeout:
                break
            names = list(targets) + list(fingers)
            ready = all(n in js and np.isfinite(js[n]) for n in names)
            if ready:
                ready = all(abs(js[n] - t) < eps for n, t in targets.items())
                current = np.array([js[n] for n in names])
                ready = ready and previous is not None and np.all(np.abs(current - previous) < eps * 0.1)
                previous = current
            motion = bundle.get("chassis_motion")
            target = self._chassis_prev_target
            if target is not None:
                if motion is None:
                    ready = False
                else:
                    xy = np.linalg.norm(np.asarray(target[:2]) - motion["position"][:2])
                    yaw = abs(pi_env._normalize_angle(target[2] - pi_env._quat_wxyz_to_yaw(motion["orientation"])))
                    ready = ready and xy < pos_m and yaw < yaw_tol
                    ready = ready and np.linalg.norm(motion["linear_velocity"][:2]) < speed
                    ready = ready and abs(motion["angular_velocity"][2]) < 0.005
            stable_since = (stable_since if stable_since is not None else now) if ready else None
            if stable_since is not None and now - stable_since >= stable_for:
                stats["settle_ok"] += 1
                stats["settle_sim_s"] += now - start_sim
                return True
            time.sleep(0.01)
        stats["settle_timeout"] += 1
        if now is not None and start_sim is not None:
            stats["settle_sim_s"] += now - start_sim
        return False

    pi_env.PiEnv._wait_robot_settled = _wait_robot_settled
    install_atomic_obs()
    print(f"[bmk] 按需等停稳：底盘阈值 {pos_m} m / {yaw_deg}° / {speed} m/s（原 0.002 / 0.1 / 0.005）", flush=True)


def install_atomic_obs() -> None:
    from geniesim_benchmark.benchmark.envs import pi_env

    if getattr(pi_env.PiEnv.get_observation, "_bmk_atomic", False):
        return
    orig_get = pi_env.PiEnv.get_observation

    def get_observation(self, fetch_images=True):
        courier, api = self.data_courier, self.api_core
        poses = {}
        had_bundle = "get_obs_bundle" in vars(courier)
        had_pose = "_get_link_world_pose" in vars(api)
        bundle_fn, pose_fn = courier.get_obs_bundle, api._get_link_world_pose

        def get_obs_bundle(*args, **kw):
            names = tuple(kw.get("link_names") or ())
            kw["link_names"] = names + tuple(n for n in ATOMIC_LINKS if n not in names)
            bundle = bundle_fn(*args, **kw)
            poses.update(bundle.get("link_poses") or {})
            return bundle

        def link_pose(name):
            if name in poses:
                stats["atomic_obs"] += name == "base_link"
                return poses[name]
            stats["atomic_fallback"] += 1
            return pose_fn(name)

        courier.get_obs_bundle, api._get_link_world_pose = get_obs_bundle, link_pose
        try:
            return orig_get(self, fetch_images)
        finally:
            for obj, key, had, fn in ((courier, "get_obs_bundle", had_bundle, bundle_fn),
                                      (api, "_get_link_world_pose", had_pose, pose_fn)):
                if had:
                    setattr(obj, key, fn)
                else:
                    vars(obj).pop(key, None)

    get_observation._bmk_atomic = True
    pi_env.PiEnv.get_observation = get_observation
    print("[bmk] 观测同一物理步取：关节 + base_link / arm_base_link 位姿", flush=True)
