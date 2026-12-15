"""把 BmkJudgeHook 挂进 Genie Sim 的回合循环，不改 Genie Sim 的任何文件。

Genie Sim 的钩子列表写死在 task_benchmark.get_hook_callbacks() 里。这里装一个导入钩子：
task_benchmark 模块第一次被导入、执行完之后，把 get_hook_callbacks 包一层，在列表末尾追加我们的钩子。
然后照常执行 app.py。

由 tools/bmk_python 调用（GENIESIM_PY_CMD 指向它）：
  bmk_python <app.py> [参数…]   → 打补丁后运行 app.py
  bmk_python <其他>              → 原样交给 python3.12（Genie Sim 的子进程也会继承 GENIESIM_PY_CMD）

环境变量：BMK_SOFT_IK（逆解不收敛改为保持不动）、BMK_STEPOUT_SCALE（StepOut / TimeOut 上限乘以倍数）、
BMK_SETTLE_TIMEOUT（观测前等落稳的上限，仿真秒）、BMK_CHASSIS_TUNE / BMK_SETTLE_CHASSIS_TOL / BMK_ATOMIC_OBS（底盘伺服限速限加速度按段长走 / 按需等停稳 / 观测同一物理步取，见 geniesim_chassis_tune.py）、BMK_NAV_FAST_FILE（这个文件存在时观测不取图、不等落稳：导航技能运行期间，见 geniesim_nav_fast.py）、BMK_WALL_DEADLINE（墙钟截止 epoch：到点 StepOut 判超时，回合正常结束）、BMK_POLICY_DONE_FILE / BMK_POLICY_DONE_GRACE_S（被测方宣布完成 / 放弃后再等几秒判定，没过就判失败结束）、
BMK_CARD_END（回合何时结束由判定卡决定：Genie Sim 各段 StepOut 不再自己截断，判定卡判完 —— 成功、致命违规或 t_max 到 —— 时结束回合）、
BMK_SIM_PACED_HZ（第 k 个控制步对应仿真 k/HZ 秒：步内等物理走满、步间暂停物理；按需渲染时恢复物理拿着渲染直到 timeline 在播放，
BMK_VIDEO_RENDER_EVERY=<N> 每 N 个控制步给录像渲染一次）、BMK_SYNC_PHYSICS_STEP（不渲染的步用 omni.physx 同步单步，按需渲染时必开）、
BMK_DEBUG_THREADS（调试：打印各回调所在线程、用 carb 日志打带毫秒的时间标记）、
BMK_RENDER_PROFILE（渲染档位 rt2 / pt，见 bmk/render_profiles.py；kosmo 茶水间资产按渲染优化报告设置）、
BMK_GPU（宿主机模式、多张卡都可见时把 Isaac 钉到这张卡：SimulationApp active_gpu = physics_gpu，multi_gpu 关；
CUDA_VISIBLE_DEVICES 不行，RTX 会找不到图形设备。站点配置 PIN_GPU=1 时由 p110_a2a_batch.sh 设）。
"""
import importlib.abc
import importlib.machinery
import os
import runpy
import sys

TARGET = "geniesim_benchmark.benchmark.task_benchmark"
BMK_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def _patch(mod):
    from bmk.adapters.geniesim_hook import BmkJudgeHook

    if os.environ.get("BMK_RENDER_PROFILE"):   # 此时 SimulationApp 已建好，carb 设置可直接改
        from bmk import render_profiles
        render_profiles.apply(os.environ["BMK_RENDER_PROFILE"])
        print(f"[bmk] 渲染档位 {os.environ['BMK_RENDER_PROFILE']}（bmk/render_profiles.py）", flush=True)

    orig = mod.get_hook_callbacks
    active = []

    def get_hook_callbacks(policy):
        starts, steps, ends, datas = orig(policy)
        hk = BmkJudgeHook()
        active.append(hk)
        return (starts + [hk.start_callback], steps + [hk.step_callback],
                ends + [hk.end_callback], datas + [hk.gather_results])

    mod.get_hook_callbacks = get_hook_callbacks

    # Genie Sim 回合抛异常时会跳过 end_callbacks（例如 IK 不收敛）。兜底：仍写出判定记录。
    orig_episode = mod.TaskBenchmark.evaluate_episode

    def evaluate_episode(self, *args, **kwargs):
        try:
            return orig_episode(self, *args, **kwargs)
        except BaseException as e:
            for hk in active:
                try:
                    hk.end_callback(self.env, None, reason=f"{type(e).__name__}: {e}")
                except Exception as e2:
                    print(f"[bmk] 兜底写结果失败：{e2}", flush=True)
            raise
        finally:
            active.clear()

    mod.TaskBenchmark.evaluate_episode = evaluate_episode
    print(f"[bmk] 已挂载评测钩子到 {TARGET}", flush=True)
    if os.environ.get("BMK_CLOTH"):         # 毛巾（FEM 布料）BMK：判定信号 + 夹布视图 / 设备补丁（bmk/adapters/bmkgen_cloth.py）
        from bmk.adapters import bmkgen_cloth
        bmkgen_cloth.install()
    _workaround_trash_pickup()
    if os.environ.get("BMK_STEPOUT_SCALE"):
        _scale_limits(float(os.environ["BMK_STEPOUT_SCALE"]))
    if os.environ.get("BMK_SOFT_IK"):
        _soft_ik(os.environ["BMK_SOFT_IK"])
    # 底盘运控外挂优化（adapters/geniesim_chassis_tune.py，缺省不开）。要在 _settle_timeout 之前装：它整个替换等停稳函数
    if os.environ.get("BMK_CHASSIS_TUNE"):
        import json as _json
        from bmk.adapters.geniesim_chassis_tune import install_tune
        install_tune(_json.loads(os.environ["BMK_CHASSIS_TUNE"]))
    if os.environ.get("BMK_SETTLE_CHASSIS_TOL"):
        from bmk.adapters.geniesim_chassis_tune import install_settle
        install_settle(*(float(v) for v in os.environ["BMK_SETTLE_CHASSIS_TOL"].split(",")))
    if os.environ.get("BMK_ATOMIC_OBS") not in (None, "", "0"):   # 观测同一物理步取关节和连杆位姿（等停稳放宽时自动开）
        from bmk.adapters.geniesim_chassis_tune import install_atomic_obs
        install_atomic_obs()
    if os.environ.get("BMK_SETTLE_TIMEOUT"):
        _settle_timeout(float(os.environ["BMK_SETTLE_TIMEOUT"]))
    if os.environ.get("BMK_NAV_FAST_FILE") or os.environ.get("BMK_IMAGE_SKIP_FILE"):
        # 导航期间不取图、不等落稳；技能序列执行期间只不取图（adapters/geniesim_nav_fast.py）
        from bmk.adapters.geniesim_nav_fast import install as _nav_fast
        _nav_fast(os.environ.get("BMK_NAV_FAST_FILE", ""), os.environ.get("BMK_IMAGE_SKIP_FILE", ""))
    if os.environ.get("BMK_WALL_DEADLINE"):
        _wall_deadline(float(os.environ["BMK_WALL_DEADLINE"]))
    if os.environ.get("BMK_CARD_END"):
        _card_end(active)
    if os.environ.get("BMK_POLICY_DONE_FILE"):   # 被测方说“完成 / 放弃”后不空转（tools/nav/a2a_nav_serve.py 写这个文件）
        _policy_done(active, os.environ["BMK_POLICY_DONE_FILE"], float(os.environ.get("BMK_POLICY_DONE_GRACE_S") or 5))
    if float(os.environ.get("BMK_SIM_PACED_HZ") or 0) > 0:
        _sim_paced(float(os.environ["BMK_SIM_PACED_HZ"]))
    if os.environ.get("BMK_SYNC_PHYSICS_STEP") not in (None, "", "0"):
        _sync_physics_step()
    if float(os.environ.get("BMK_RENDER_CALL_MIN_TIMEOUT_S", "300") or 0) > 0:   # 设 0 用 Genie Sim 原来的 120 s
        _render_call_min_timeout(float(os.environ.get("BMK_RENDER_CALL_MIN_TIMEOUT_S", "300")))
    if os.environ.get("BMK_DEBUG_THREADS"):
        _debug_threads()
    if os.environ.get("BMK_RPC_BATCH") == "1":
        _rpc_batch()
    if os.environ.get("BMK_RPC_STATS"):
        _rpc_stats()


def _rpc_batch():
    """BMK_RPC_BATCH=1（12-07，回合脚本缺省开）：物理线程调用合并到同一个 tick。
    Genie Sim 每个物理 tick 只执行一个排队的 run_on_physics_loop 调用；PiEnv.step 串行发“写关节 → 设底盘目标 → 读观测”
    三个调用，每个都要等一个 tick（BMK_RPC_STATS 实测每控制步 3.0–3.6 个 tick，全部由调用拖出来），于是每控制步实际走
    0.05–0.06 仿真秒，不是 BMK_SIM_PACED_HZ 设计的 1/30 s。这里：
      - 写关节、设底盘目标只排队不等（不用返回值；出错在下一次排队时抛出，不吞）；
      - 每个物理 tick 把队列里排着的调用按顺序全执行完（原来只执行一个）。
    于是三个调用在同一个 tick 里完成，每控制步回到 2 个 tick。注意：这会让机器人在仿真时间里按设计的 30 Hz 动作
    （比原来快约 1.5 倍），改变被测环境的动力学。12-07 真模型对比后用户定按设计的 30 Hz 跑（p110_a2a_episode.sh 缺省开）。"""
    from geniesim_benchmark.app.controllers import APICore
    from geniesim_benchmark.benchmark.envs import pi_env

    tick0 = APICore.physics_step
    MAX_DRAIN = int(os.environ.get("BMK_RPC_BATCH_MAX", "16"))

    def physics_step(self, *a, **k):
        r = tick0(self, *a, **k)
        q = self.task_queue_on_physics_loop
        for _ in range(MAX_DRAIN):
            try:
                task = q.get_nowait()
            except Exception:
                break
            task()
        return r

    def _post(api, func, *args):
        err = getattr(api, "_bmk_async_err", None)
        if err is not None:
            api._bmk_async_err = None
            raise err

        def wrapper():
            try:
                func(*args)
            except Exception as e:  # noqa: BLE001
                api._bmk_async_err = e
        api.task_queue_on_physics_loop.put(wrapper)

    def set_joint_positions_batched(self, items):
        items = [item for item in items if item is not None and item[0] is not None]
        if items:
            _post(self, self._set_joint_positions_batched, items)

    def apply_chassis_target(self, chassis, chunk_start=False):
        self.api_core.check_chassis_servo()
        _post(self.api_core, self._submit_chassis_target, chassis, chunk_start)

    APICore.physics_step = physics_step
    APICore.set_joint_positions_batched = set_joint_positions_batched
    pi_env.PiEnv.apply_chassis_target = apply_chassis_target
    print("[bmk] 物理线程调用合并到同一 tick（BMK_RPC_BATCH=1）：写关节 / 底盘目标不等待，每 tick 执行完排队的调用", flush=True)


def _rpc_stats():
    """测量（BMK_RPC_STATS=1，12-07）：物理线程调用（APICore.run_on_physics_loop，每个物理 tick 只执行一个）按函数统计次数和
    等待墙钟，加上每个控制步（PiEnv.step）里的调用数和物理 tick 数；每 60 s 打一行 [bmk-rpc] 汇总到 sim.log。只读不改行为。"""
    import collections
    import json
    import threading
    import time
    from geniesim_benchmark.app.controllers import APICore
    from geniesim_benchmark.benchmark.envs import pi_env

    lock = threading.Lock()
    by = collections.defaultdict(lambda: [0, 0.0])
    st = {"ticks": 0, "steps": 0, "step_rpcs": 0, "step_ticks": 0, "step_wall": 0.0, "last": time.time(),
          "in_step_rpcs": collections.Counter()}
    local = threading.local()
    run0, tick0, step0 = APICore.run_on_physics_loop, APICore.physics_step, pi_env.PiEnv.step

    def run_on_physics_loop(self, func, *a, **k):
        t = time.monotonic()
        try:
            return run0(self, func, *a, **k)
        finally:
            name = getattr(func, "__name__", "?")
            with lock:
                e = by[name]
                e[0] += 1
                e[1] += time.monotonic() - t
                if getattr(local, "in_step", False):
                    st["step_rpcs"] += 1
                    st["in_step_rpcs"][name] += 1

    def physics_step(self, *a, **k):
        with lock:
            st["ticks"] += 1
        return tick0(self, *a, **k)

    def step(self, action):
        t, k0 = time.monotonic(), st["ticks"]
        local.in_step = True
        try:
            return step0(self, action)
        finally:
            local.in_step = False
            with lock:
                st["steps"] += 1
                st["step_ticks"] += st["ticks"] - k0
                st["step_wall"] += time.monotonic() - t
                if time.time() - st["last"] > 60:
                    st["last"] = time.time()
                    n = max(1, st["steps"])
                    print("[bmk-rpc] " + json.dumps({
                        "steps": st["steps"], "ticks": st["ticks"], "ticks_per_step": round(st["step_ticks"] / n, 2),
                        "rpcs_per_step": round(st["step_rpcs"] / n, 2), "wall_per_step": round(st["step_wall"] / n, 3),
                        "in_step": {k: round(v / n, 2) for k, v in st["in_step_rpcs"].most_common(8)},
                        "by": {k: [v[0], round(v[1], 1)] for k, v in sorted(by.items(), key=lambda x: -x[1][1])[:10]}}),
                        flush=True)

    APICore.run_on_physics_loop, APICore.physics_step = run_on_physics_loop, physics_step
    pi_env.PiEnv.step = step
    print("[bmk] 物理线程调用统计已开（BMK_RPC_STATS）", flush=True)


def _render_call_min_timeout(sec: float):
    """渲染循环调用的超时下限（12-05）：Genie Sim 缺省 120 s（机器人初始化单独给 300 s）。两台开发机每卡 6 槽、48 个回合
    一起起时，启动阶段的 _collect_init_physics 偶尔要 2 分钟以上（调用在执行中、不是卡死），超时 → RenderCallTimeout →
    回合没判定结果、批处理重排（那一批 13 次，每次白耗约 5.5 分钟）。真卡死的调用照样会超时，只是晚一点。"""
    from geniesim_benchmark.app.controllers import APICore

    orig = APICore.run_on_render_loop

    def run_on_render_loop(self, func, *args, timeout=120, **kwargs):
        return orig(self, func, *args, timeout=max(float(timeout), sec), **kwargs)

    APICore.run_on_render_loop = run_on_render_loop


def _debug_threads():
    """调试用（BMK_DEBUG_THREADS=1）：打印主循环步、物理回调、写关节目标、控制步各在哪个线程（与 PhysX 报错里的线程号同为低 32 位）。"""
    import threading
    from isaacsim.core.api import World
    from geniesim_benchmark.app.controllers import APICore
    from geniesim_benchmark.benchmark.envs import pi_env

    seen = {}

    def tag(where):
        key = (where, threading.get_ident())
        n = seen.get(key, 0)
        if n < 3:
            seen[key] = n + 1
            t = threading.current_thread()
            print(f"[bmk-thr] {where} thread={threading.get_ident() & 0xffffffff} native={threading.get_native_id()} name={t.name}", flush=True)

    import carb
    cnt = [0]

    def mark(msg):
        if cnt[0] < 20000:
            cnt[0] += 1
            carb.log_warn(f"[bmk-mark] {msg} thr={threading.get_ident() & 0xffffffff}")

    def wrap(cls, name):
        orig = getattr(cls, name, None)
        if orig is None:
            return

        def w(*a, _o=orig, **k):
            tag(f"{cls.__name__}.{name}")
            if name in ("step", "_set_joint_positions_batched", "_set_joint_positions", "physics_step"):
                mark(f"> {cls.__name__}.{name} {k.get('render', '')}")
                try:
                    return _o(*a, **k)
                finally:
                    mark(f"< {cls.__name__}.{name}")
            return _o(*a, **k)
        setattr(cls, name, w)

    for cls, name in ((World, "step"), (APICore, "physics_step"), (APICore, "_set_joint_positions_batched"),
                      (APICore, "_set_joint_positions"), (APICore, "on_ros_tick"), (pi_env.PiEnv, "step")):
        wrap(cls, name)
    print("[bmk] 线程调试已开", flush=True)


def _sync_physics_step():
    """BMK_SYNC_PHYSICS_STEP=1（按需渲染时 p110_a2a_episode.sh 自动开）：不渲染的主循环步 world.step(render=False)
    改用 omni.physx 的同步单步 update_simulation（Kit 主循环 app.update 走的就是它：步前事件 → simulate → fetch → 步后事件）。
    原因：Isaac 6.x 的 PhysicsContext._step 调的是 IPhysxSimulation.simulate()（“asynchronous simulation”，不 fetch），
    物理步事件的订阅者（Genie Sim 的 physics_step / on_ros_tick，以及场景里的关节控制节点）在 PhysX 后台线程已开算时执行，
    它们的 setDriveTarget / copyInternalStateToCache 被判 “not allowed while simulation is running” 忽略 —— 关节目标丢、状态旧。
    2026-11-30 mm-dev4b spd2new（按需渲染、未修）：K03 推车每回合几百到三千条这类报错，参考解决策数约翻倍，move_orange L3 超时；
    旧配置（每拍渲染，走 app.update）0 条。在外面补 fetch / 推迟 Genie Sim 回调都去不掉（冲突来自 simulate 内部的订阅者）。"""
    import omni.physx
    from isaacsim.core.api import World

    physx = omni.physx.get_physx_interface()
    orig_step = World.step
    warned = []

    def step(self, *a, **k):
        render = k.get("render", a[0] if a else True)
        if render or warned:
            return orig_step(self, *a, **k)
        if not self.is_playing():
            return None
        try:
            physx.update_simulation(float(self.get_physics_dt()), float(self.current_time))
        except Exception as e:
            warned.append(1)
            print(f"[bmk] update_simulation 失败，改回 Isaac 原来的 simulate：{type(e).__name__}: {e}", flush=True)
            return orig_step(self, *a, **k)
        return None

    World.step = step
    print("[bmk] 不渲染的步：用 omni.physx update_simulation 同步单步（避免 PhysX 后台计算时读写被忽略）", flush=True)


def _wall_deadline(deadline):
    """BMK_WALL_DEADLINE=<epoch 秒>：墙钟到点后让所有正在计时的 StepOut 判超时，Genie Sim 照常结束回合
    （录像收尾、frames.json、判定记录都会写出）。外面用 timeout 硬杀进程时这些都写不出来（2026-11-24 P110 实测：
    timeout 退出码 124 的回合没有 video/、frames.json、result.json）。慢模型（Opus + Agent2Act）整夜批跑用。不设时行为不变。"""
    import time
    from geniesim_benchmark.plugins.ader.action import common_actions as ca

    orig = ca.StepOut.update
    note = []
    hhmm = time.strftime("%H:%M:%S", time.localtime(deadline))
    full = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(deadline))

    def update(self, delta_time):
        if self.is_running() and time.time() >= deadline and not self._done_flag:
            self._done_flag = True
            self.progress_info["SCORE"] = 0
            if not note:
                note.append(1)
                print(f"[bmk] 墙钟到 BMK_WALL_DEADLINE（{hhmm}），StepOut 判超时，回合正常结束", flush=True)
        return orig(self, delta_time)

    ca.StepOut.update = update
    print(f"[bmk] 墙钟截止 {full}：到点 StepOut 判超时", flush=True)


def _card_end(active):
    """BMK_CARD_END=1：回合长度交给判定卡。Genie Sim 在 problems.json 里给每一段写死 StepOut（如抓取 600 步 = 20 s），
    某一段超了就整回合判失败结束，即使判定卡的总时限（K02 180 s、K03 300 s）还远没到；BMK_STEPOUT_SCALE 只是放宽倍数。
    这里把每段 StepOut 的上限设成不会自己到期，改为判定钩子的判定器判完（成功保持够 / 致命违规 / 超过 t_max）时让
    正在计时的 StepOut 到期，Genie Sim 照常收尾（录像、frames.json、判定记录都写出）。与 BMK_WALL_DEADLINE 可同时用。"""
    from geniesim_benchmark.plugins.ader.action import common_actions as ca

    so, upd = ca.StepOut.__init__, ca.StepOut.update
    note = []

    def step_out_init(self, env, max_step):
        so(self, env, 10 ** 9)

    def update(self, delta_time):
        if self.is_running() and not self._done_flag:
            j = next((hk.judge for hk in active if getattr(hk, "judge", None) is not None and hk.judge.done), None)
            if j is not None:
                self._done_flag = True
                self.progress_info["SCORE"] = 1 if j.success else 0
                if not note:
                    note.append(1)
                    print(f"[bmk] 判定卡判完（{j.end_reason}），结束回合", flush=True)
        return upd(self, delta_time)

    ca.StepOut.__init__, ca.StepOut.update = step_out_init, update
    print("[bmk] 回合长度交给判定卡：Genie Sim 各段 StepOut 不再自己到期", flush=True)


def _policy_done(active, path, grace_s):
    """BMK_POLICY_DONE_FILE=<文件>：被测方（Agent2Act 规划器）宣布“完成”或“放弃”时写这个文件（JSON，status 字段）。
    钩子看到后再给判定 grace_s 仿真秒（BMK_POLICY_DONE_GRACE_S，缺省 5；K02 成功要台面上保持 1 s + 成功保持 2 s）：
    这期间判定卡判成功就照常成功；到点还没判完就判失败结束回合，end_reason = policy_complete_unverified / policy_abandon。
    原来 Agent2Act 宣布完成后下发 1000 步原地保持（约 40 仿真秒、P110 上约 18 分钟墙钟），判定没过就再问模型、再保持，
    一直空转到 t_max（2026-11-29 十个 K02 回合里 4 个，每个白耗 30–60 min）。和 BMK_CARD_END 一起用。"""
    import json as _json
    from geniesim_benchmark.plugins.ader.action import common_actions as ca

    upd = ca.StepOut.update
    seen = {}

    def update(self, delta_time):
        if self.is_running() and not self._done_flag and os.path.exists(path):
            j = next((hk.judge for hk in active if getattr(hk, "judge", None) is not None), None)
            now = getattr(getattr(getattr(j, "ctx", None), "now", None), "t", None) if j is not None else None
            if j is not None and not j.done and now is not None:
                if "t0" not in seen:
                    try:
                        seen["status"] = _json.load(open(path)).get("status") or "complete"
                    except Exception:
                        seen["status"] = "complete"
                    seen["t0"] = now
                    print(f"[bmk] 被测方宣布 {seen['status']}（t={now:.1f}），再等判定 {grace_s} s", flush=True)
                elif now - seen["t0"] >= grace_s:
                    reason = "policy_abandon" if seen["status"] == "abandon" else "policy_complete_unverified"
                    j._finish(False, reason)
                    self._done_flag = True
                    self.progress_info["SCORE"] = 0
                    print(f"[bmk] 判定 {grace_s} s 内没判成功：{reason}，结束回合", flush=True)
        return upd(self, delta_time)

    ca.StepOut.update = update
    print(f"[bmk] 被测方宣布完成 / 放弃后最多再等 {grace_s} 仿真秒：{path}", flush=True)


def _workaround_trash_pickup():
    """Genie Sim v3.6 自身的 bug（2026-11-23 查明）：g2crsb90d_wbc_pick_up_trash 的 10 个实例，抓起检查都写成
    left_gripper / right_gripper，而它的 configure_wbc_trash_pickup 要求 any_gripper，于是每个回合开场就抛
    PolicyBudgetError 退出。这里只在抛这个错时跳过“接近途中观察抓取”的策略预算观察器，回合照常进行：
    Genie Sim 的检查树（靠近、抓起……）不受影响，我们的判定也不受影响，只是 Genie Sim 自己的策略预算附加分少了这部分观察。"""
    try:
        from geniesim_benchmark.plugins.ader.action import wbc_trash_pickup as wtp
    except Exception as e:      # 别的 Genie Sim 版本没有这个模块：什么都不做
        print(f"[bmk] 跳过 pick_up_trash 补丁：{type(e).__name__}", flush=True)
        return
    orig = wtp.configure_wbc_trash_pickup

    def configure_wbc_trash_pickup(action):
        try:
            return orig(action)
        except wtp.PolicyBudgetError as e:
            print(f"[bmk] Genie Sim 任务配置与校验不一致，跳过策略预算观察器继续回合：{e}", flush=True)
            return []
    wtp.configure_wbc_trash_pickup = configure_wbc_trash_pickup


def _scale_limits(k):
    """长程任务用（BMK_STEPOUT_SCALE=<倍数>）：Genie Sim 每个任务在 problems.json 里给每段写死了 StepOut（控制步数，
    常见 300–600，约 40–50 s 就截断）和部分任务的 TimeOut（秒）。这里在构造时把两者都乘以 k，不改任务文件；
    检查树、成功判据和我们的判定不受影响，只是“超时算失败”的上限变宽。不设时行为不变。"""
    from geniesim_benchmark.plugins.ader.action import common_actions as ca

    if k <= 0:
        raise ValueError(f"BMK_STEPOUT_SCALE 要是正数：{k}")
    so, to = ca.StepOut.__init__, ca.TimeOut.__init__

    def step_out_init(self, env, max_step):
        so(self, env, int(round(max_step * k)))

    def time_out_init(self, env, time_out):
        to(self, env, float(time_out) * k)

    ca.StepOut.__init__, ca.TimeOut.__init__ = step_out_init, time_out_init
    print(f"[bmk] StepOut / TimeOut 上限放宽为原来的 {k:g} 倍", flush=True)


def failed_side(msg):
    """Hard IK 的报错里写了是哪只手："Hard IK did not converge for right in arm_base_link: …"。"""
    for side in ("left", "right"):
        if f"for {side}" in msg:
            return side
    return None


def current_pose_chunk(solver, joints, side, frame, arm_base_transform, horizon):
    """这只手当前关节角的末端位姿（正解），换到动作用的坐标系，xyz + 四元数 xyzw，重复 horizon 步。"""
    import numpy as np
    from scipy.spatial.transform import Rotation as R

    e = np.asarray(solver.compute_eef(list(np.asarray(joints, dtype=float)[: 2 * solver.arm_dof]))[side], dtype=float)
    p, rot = e[:3], R.from_quat([e[4], e[5], e[6], e[3]])          # compute_eef：arm_base_link 系，四元数 wxyz
    if frame == "base_link" and getattr(solver, "frame", "arm_base_link") == "arm_base_link" and arm_base_transform is not None:
        T = np.asarray(arm_base_transform, dtype=float)
        p, rot = T[:3, :3] @ p + T[:3, 3], R.from_matrix(T[:3, :3]) * rot
    return [list(p) + list(rot.as_quat())] * horizon


def soft_ik_wrapper(orig, err_type, record):
    """逆解不收敛时：先只让解不出的那只手保持当前关节角、另一只手照常解；两只都解不出才整段保持不动。

    2026-11-24 实测（return_juice，Opus Agent）：闲着的左手“保持”指令（当前位置 + 开局姿态）在机身后仰 / 转腰后
    差 0.6–5 mm 解不出，原来整段双臂都保持不动，右手的 pick / move_ee 一直动不了，Agent 连续 9 个技能被判“够不着”。"""
    import numpy as np

    def eef_poses_to_joints(solver, left, right, joints, frame, arm_base_transform=None):
        try:
            return orig(solver, left, right, joints, frame, arm_base_transform)
        except err_type as e:
            record({"error": str(e)[:300]})
            n = 2 * solver.arm_dof
            hold_all = np.tile(np.asarray(joints, dtype=float)[:n], (len(left), 1))
            side = failed_side(str(e))
            if side is None:
                return hold_all
            try:
                hold = current_pose_chunk(solver, joints, side, frame, arm_base_transform, len(left))
                l, r = (hold, right) if side == "left" else (left, hold)
                out = np.array(orig(solver, l, r, joints, frame, arm_base_transform), dtype=float)
            except err_type as e2:
                record({"error": str(e2)[:300], "fallback": "both_hold"})
                return hold_all
            except Exception as e2:      # 正解 / 换坐标系出错：退回整段保持
                record({"error": f"{type(e2).__name__}: {e2}"[:300], "fallback": "both_hold"})
                return hold_all
            k = 0 if side == "left" else solver.arm_dof
            out[:, k:k + solver.arm_dof] = np.asarray(joints, dtype=float)[k:k + solver.arm_dof]   # 解不出的手：严格保持当前关节角
            record({"fallback": f"{side}_hold", "other_arm": "solved"})
            return out

    return eef_poses_to_joints


def _settle_timeout(sec):
    """Agent 评测用（BMK_SETTLE_TIMEOUT=<仿真秒>）：Genie Sim 每次观测前等机器人落稳，上限读环境自己的 cfg
    （infer_settle_timeout；WBC 任务缺省 2.0），命令行的 --benchmark.infer_settle_timeout 传不进这两条等待。
    2026-11-24 实测 G2 · 90d 的 return_juice：Agent 干活时机器人几乎从不落稳（顶着收银台、底盘被推），
    每次请求白等 2 仿真秒 ≈ 4–6 s 墙钟，40 分钟超时被杀。这里在等待前把上限改成 sec。不设时行为不变。"""
    from geniesim_benchmark.benchmark.envs import pi_env

    for name in ("_wait_robot_settled", "_wait_arm_settled"):
        orig = getattr(pi_env.PiEnv, name, None)
        if orig is None:
            continue

        def wrapped(self, *args, _orig=orig, **kw):
            try:
                self.cfg["infer_settle_timeout"] = sec
            except TypeError:      # cfg 不是可写的映射：保持原行为
                pass
            return _orig(self, *args, **kw)
        setattr(pi_env.PiEnv, name, wrapped)
    print(f"[bmk] 观测前等落稳的上限改为 {sec:g} 仿真秒", flush=True)


def _sim_paced(hz, wall_cap=5.0):
    """BMK_SIM_PACED_HZ=<控制频率，如 30>：让第 k 个控制步正好对应仿真时间 k/hz。
    Genie Sim 的单环境循环按墙钟 30 Hz 发控制步（data_courier.sleep），物理在主循环里自己跑，两者没有对齐：
    - 物理慢于实时、且每步都暂停 / 恢复物理时（Agent2Act + pause_physics_during_inference，P110 一张卡 3 个仿真），
      每个控制步只走约 1 个物理 tick。2026-11-25 开微波炉 L1（a2a_20261125_114528）：720 控制步只走了 13.0 仿真秒
      （control_hz_measured 55），45 步的动作块名义 1.5 s、实际 0.8 s 就放完，按控制步计的 t_max（1800 步 = 60 s）实际只有约 32 仿真秒；
    - 物理快于控制步时反过来：同日工作站参考解开微波炉 420 控制步走了 32 仿真秒（13.5 Hz），动作比规划慢一倍多。
    做法：PiEnv.step 下发动作前恢复物理，返回前等仿真时间走到本步的目标时刻（按 k/hz 累计，单步超出的部分下一步扣回），
    然后暂停物理，直到下一步下发动作。回合结束的那一步不暂停（收尾、录像要物理照常跑）。
    单步最多等 wall_cap 墙钟秒（物理卡住时不把回合拖死）。不设时行为不变。
    录像渲染（BMK_VIDEO_RENDER_EVERY=<N>，配合 --app.on_demand_render=true）：按需渲染时 Genie Sim 只在要观测的步渲染，
    动作回放的步不渲染，录像里相机画面就停在上一次观测；这里每 N 个控制步额外要一次渲染，让录像按 30/N Hz 更新
    （录像帧数和时间轴不变，只是画面更新频率降低）。0 或不设 = 不额外渲染。"""
    import os
    import time
    from geniesim_benchmark.benchmark.envs import pi_env

    dt = 1.0 / hz
    orig = pi_env.PiEnv.step
    warned = []
    warned_play = []
    video_every = int(os.environ.get("BMK_VIDEO_RENDER_EVERY") or 0)
    if video_every > 0:
        print(f"[bmk] 按需渲染下每 {video_every} 个控制步给录像渲染一次（录像画面 {hz / video_every:g} Hz）", flush=True)

    def _resume(api, world):
        """恢复物理。按需渲染时 timeline.play() 要等主循环做一次带渲染的 Kit 更新才生效；Genie Sim 的 resume_physics 只
        保证主循环跑过一轮，那一轮可能已经过了渲染那一步，play 就没生效：之后主循环只打印 “simulation paused”、物理不再走，
        下一个要在物理线程上做的调用 120 s 超时，回合判失败（2026-11-30 mm-dev4b 开微波炉 L3 第 235 步）。
        这里在恢复前要一次渲染、一直拿着，直到 timeline 确实在播放（最多 wall_cap 秒）才放。"""
        if not getattr(api, "on_demand_render", False):
            api.resume_physics()
            return
        api.request_render()
        try:
            api.resume_physics()
            deadline = time.monotonic() + wall_cap
            while not world.is_playing() and time.monotonic() < deadline:
                time.sleep(0.002)
            if not world.is_playing() and not warned_play:
                warned_play.append(1)
                print(f"[bmk] 恢复物理后 {wall_cap:g} 墙钟秒 timeline 还没在播放（之后不再提示）", flush=True)
        finally:
            api.release_render()

    def step(self, action, _orig=orig):
        api = getattr(self, "api_core", None)
        world = getattr(getattr(api, "ui_builder", None), "my_world", None)
        if action is None or world is None or not hasattr(api, "pause_physics"):
            return _orig(self, action)
        self._bmk_pace_k = getattr(self, "_bmk_pace_k", 0) + 1
        video = video_every > 0 and getattr(api, "on_demand_render", False) and self._bmk_pace_k % video_every == 0
        if video:
            api.request_render()
        try:
            return _paced_step(self, api, world, action, _orig)
        finally:
            if video:
                api.release_render()

    def _paced_step(self, api, world, action, _orig):
        if getattr(self, "_bmk_pace_paused", False):
            self._bmk_pace_paused = False
            _resume(api, world)
        t0 = float(world.current_time)
        target = getattr(self, "_bmk_pace_target", None)
        # 接着上一步的目标累计（物理多走的部分靠后面几步少走扣回）；时间倒退（重置回合）或跳出 1 s 以上（恢复存档）时从当前时刻重新起算
        target = target + dt if target is not None and target - 2 * dt < t0 < target + 1.0 else t0 + dt
        self._bmk_pace_target = target
        out = _orig(self, action)
        tol = 0.25 * float(world.get_physics_dt() or 0.0)
        deadline = time.monotonic() + wall_cap
        while float(world.current_time) < target - tol:
            if time.monotonic() > deadline:
                if not warned:
                    warned.append(1)
                    print(f"[bmk] 控制步等物理超过 {wall_cap:g} 墙钟秒，不再等（之后不再提示）", flush=True)
                break
            if api.physics_paused:       # 别处暂停了物理（不该发生）：不等
                break
            time.sleep(0.002)
        done = bool(out[1]) if isinstance(out, tuple) and len(out) > 1 else False
        if not done and not api.physics_paused:
            api.pause_physics()
            self._bmk_pace_paused = True
        return out

    pi_env.PiEnv.step = step
    print(f"[bmk] 控制步按仿真时间对齐：第 k 步对应仿真 k/{hz:g} 秒（每步 {dt:.4f} s，步间暂停物理）", flush=True)

def _soft_ik(events_path):
    """Agent 评测用（BMK_SOFT_IK=<事件文件>）：末端位姿的逆解不收敛时，Genie Sim 默认终止整个回合；
    这里改成解不出的那只手保持当前关节角（另一只手照常，见 soft_ik_wrapper），并往事件文件追加一行，
    让 Agent 知道哪只手的目标够不着、换个做法。不设时行为不变。"""
    import json
    import time

    from geniesim_benchmark.utils import eef_control
    from geniesim_benchmark.utils.hard_ik import IKConvergenceError

    orig = eef_control.eef_poses_to_joints

    def record(d):
        with open(events_path, "a") as f:
            f.write(json.dumps({"wall": time.time(), **d}) + "\n")

    # 原函数留一份：钩子的可达性信号（geniesim_reach.py）要用会抛 IKConvergenceError 的原版，
    # 否则它的试探逆解会被记成被测模型的逆解失败（Agent 误判技能够不着而中止），可达性也永远判“够得着”
    eef_control._bmk_strict_eef_poses_to_joints = orig
    eef_control.eef_poses_to_joints = soft_ik_wrapper(orig, IKConvergenceError, record)
    print(f"[bmk] 逆解不收敛改为解不出的那只手保持不动（另一只手照常），记录到 {events_path}", flush=True)


class _Loader(importlib.abc.Loader):
    def __init__(self, inner):
        self.inner = inner

    def create_module(self, spec):
        return self.inner.create_module(spec)

    def exec_module(self, module):
        self.inner.exec_module(module)
        _patch(module)


class _Finder(importlib.abc.MetaPathFinder):
    def find_spec(self, name, path, target=None):
        if name != TARGET:
            return None
        sys.meta_path.remove(self)
        spec = importlib.machinery.PathFinder.find_spec(name, path)
        sys.meta_path.insert(0, self)
        if spec is not None:
            spec.loader = _Loader(spec.loader)
        return spec


def _pin_gpu(gpu: int):
    import isaacsim
    cls = isaacsim.SimulationApp
    init0 = cls.__init__

    def __init__(self, launch_config=None, *a, **k):
        cfg = dict(launch_config or {})
        cfg.update(active_gpu=gpu, physics_gpu=gpu, multi_gpu=False)
        print(f"[bmk] Isaac 钉到 GPU {gpu}", flush=True)
        init0(self, cfg, *a, **k)

    cls.__init__ = __init__


def _cloth_world_device(gpu: int):
    """布料任务（app.enable_deformable）里 genie app.py 写死 World(device="cuda:0")：Isaac 钉到 GPU k 时关节张量在 cuda:k，
    第一次写关节就报 'Expected all tensors to be on the same device, cuda:k and cuda:0'（12-07 n27 DFM 15 个回合全挂）。
    World 改成 cuda:k；cuda World 下 Isaac 关节接口返回 GPU 张量，genie 按 numpy 写的代码 np.asarray 它会报
    "can't convert cuda tensor to numpy"，所以 torch.Tensor.__array__ 改成先拷到内存。和 create_bmk bmkgen/sim_launch.py 同一套修法。"""
    import isaacsim
    cls = isaacsim.SimulationApp
    init0 = cls.__init__

    def __init__(self, *a, **k):
        init0(self, *a, **k)
        from isaacsim.core.api import World
        w0 = World.__init__

        def w_init(wself, *wa, **wk):
            if str(wk.get("device") or "").startswith("cuda"):
                wk["device"] = f"cuda:{gpu}"
                print(f"[bmk] 布料任务 World device -> cuda:{gpu}", flush=True)
                import torch
                T = torch.Tensor
                if not getattr(T, "_bmk_cpu_array", False):
                    arr0 = T.__array__

                    def __array__(t, *aa, **kk):
                        return arr0(t.detach().cpu() if t.device.type != "cpu" else t, *aa, **kk)
                    T.__array__ = __array__
                    T._bmk_cpu_array = True
            w0(wself, *wa, **wk)

        World.__init__ = w_init

    cls.__init__ = __init__


def _import_cache(path, max_age_s=86400.0):
    """BMK_IMPORT_CACHE=<本机文件>（12-09 测速）：Kit 启动时 fast_importer 要把所有扩展的 Python 目录走一遍建模块索引
    （Isaac 装在 CPFS 上，单独启动约 18 s、其中 11 s 在 isdir，并发启动时更慢）。Kit 自带的文件缓存
    （/app/extensions/fastImporter/fileCache）写在共享的 ${cache}（CPFS 上所有回合共用）、非原子写、读坏了直接抛异常
    启动失败，不能直接开。这里换掉 fast_importer 的读写（模块已加载就直接改，否则加载时改）并只在补丁里打开文件缓存：存本机文件、写临时文件再 os.replace、
    读失败 / 版本不对 / 超过 max_age_s 就当没有缓存（照常全量扫描）。缓存里没有的模块 fast_importer 会退回正常的
    sys.path 查找，新加的模块不受影响。12-09 mm-dev8 实测 refresh_cache 18.2 s → 0.3 s，Kit 建应用 49 → 31 s。"""
    import pickle
    import time

    def patch(m):
        C = m._Cache

        def load():
            try:
                if time.time() - os.path.getmtime(path) < max_age_s:
                    with open(path, "rb") as f:
                        c = pickle.load(f)
                    if getattr(c, "version", None) == m.CACHE_VERSION:
                        return c
            except Exception:
                pass
            return C()

        def save(self):
            tmp = f"{path}.{os.getpid()}.tmp"
            try:
                with open(tmp, "wb") as f:
                    pickle.dump(self, f, pickle.HIGHEST_PROTOCOL)
                os.replace(tmp, path)
            except Exception:
                try:
                    os.unlink(tmp)
                except OSError:
                    pass

        C._get_cache_path = staticmethod(lambda: path)
        C.load = staticmethod(load)
        C.save = save

        # 文件缓存只在这里打开（不用 Kit 参数 /app/extensions/fastImporter/fileCache）：补丁没挂上时 Kit 保持原样，
        # 不会退回到它自己那套共享、非原子的文件缓存
        def _on(st):
            try:
                st.file_cache = True
                return st
            except Exception:
                import dataclasses
                return dataclasses.replace(st, file_cache=True)

        init0 = m.initialize

        def initialize(settings):
            return init0(_on(settings))

        m.initialize = initialize
        if getattr(m, "_settings", None) is not None:
            m._settings = _on(m._settings)
        print(f"[bmk] Kit 模块索引缓存 {path}", flush=True)

    class _CbLoader(importlib.abc.Loader):
        def __init__(self, inner):
            self.inner = inner

        def create_module(self, spec):
            return self.inner.create_module(spec)

        def exec_module(self, module):
            self.inner.exec_module(module)
            patch(module)

    class _F(importlib.abc.MetaPathFinder):
        def find_spec(self, name, p, target=None):
            if name != "omni.ext._impl.fast_importer":
                return None
            sys.meta_path.remove(self)
            spec = importlib.machinery.PathFinder.find_spec(name, p)
            if spec is not None:
                spec.loader = _CbLoader(spec.loader)
            return spec

    # isaacsim 一导入 fast_importer 就已加载（SimulationApp 的 ok_list 里有它）：已加载就直接改，否则等它加载
    m = sys.modules.get("omni.ext._impl.fast_importer")
    if m is not None:
        patch(m)
    else:
        sys.meta_path.insert(0, _F())


def _kit_args(extra):
    """BMK_KIT_ARGS：追加给 SimulationApp extra_args 的 Kit 设置（空格分隔）。12-03：宿主机模式下所有 Isaac 共用 CPFS 上的
    贴图转换缓存（/workspace/.kit/cache/DerivedDataCache），并发启动时偶发某张贴图 OVTex 永远加载失败、指数退避无限重试，
    回合卡在启动；用 --/UJITSO/textures=false 绕开 OVTex 转换、直接读贴图。"""
    import isaacsim
    cls = isaacsim.SimulationApp
    init0 = cls.__init__

    def __init__(self, launch_config=None, *a, **k):
        cfg = dict(launch_config or {})
        cfg["extra_args"] = list(cfg.get("extra_args") or []) + extra
        print(f"[bmk] Kit 追加参数 {extra}", flush=True)
        init0(self, cfg, *a, **k)

    cls.__init__ = __init__


def _skip_omni_hub():
    """12-14：宿主机环境（bin/geniesim-host-env.rc，照搬 Isaac 镜像）设了 HUB__ARGS__DETECT_ONLY=true，而 rootfs 的
    usr/local/bin 里有 hub。omni.client 初始化时从 PATH 找到 hub 拉起来，hub 只探测不启动、立刻退出 1，omni.client
    退避重试约 10.3 s 才放弃，最后照样"不用 Hub"——每个回合启动白等 10 秒。初始化期间把含 hub 的目录拿出 PATH，
    omni.client 当场判定"Hub not found"，结果与原来相同；初始化完恢复 PATH，其余子进程不受影响。BMK_OMNI_HUB=1 关掉。"""
    import isaacsim
    cls = isaacsim.SimulationApp
    init0 = cls.__init__

    def __init__(self, *a, **k):
        saved = {v: os.environ.get(v) for v in ("PATH", "OMNICLIENT_HUB_EXE")}
        os.environ["PATH"] = os.pathsep.join(d for d in (saved["PATH"] or "").split(os.pathsep)
                                             if d and not os.path.isfile(os.path.join(d, "hub")))
        os.environ.pop("OMNICLIENT_HUB_EXE", None)
        print("[bmk] omni.client 跳过 Hub（HUB__ARGS__DETECT_ONLY，本机无常驻 Hub）", flush=True)
        try:
            init0(self, *a, **k)
        finally:
            for v, val in saved.items():
                if val is not None:
                    os.environ[v] = val

    cls.__init__ = __init__


def main():
    args = sys.argv[1:]
    if not args or not args[0].endswith(os.path.join("app", "app.py")):
        os.execv(sys.executable, [sys.executable] + args)
    sys.path.insert(0, BMK_ROOT)
    sys.meta_path.insert(0, _Finder())
    sys.argv = args
    if os.environ.get("BMK_SAMPLE_PROFILE"):        # 性能剖析（bmk/adapters/sample_profiler.py）：主线程调用栈采样
        from bmk.adapters import sample_profiler
        sample_profiler.start(os.environ["BMK_SAMPLE_PROFILE"], float(os.environ.get("BMK_SAMPLE_INTERVAL_S") or 0.01))
    if os.environ.get("BMK_GPU"):
        _pin_gpu(int(os.environ["BMK_GPU"]))
    if os.environ.get("BMK_CLOTH"):
        _cloth_world_device(int(os.environ.get("BMK_GPU") or 0))
    if os.environ.get("BMK_IMPORT_CACHE"):
        _import_cache(os.environ["BMK_IMPORT_CACHE"])
    if os.environ.get("BMK_KIT_ARGS", "").split():
        _kit_args(os.environ["BMK_KIT_ARGS"].split())
    if os.environ.get("HUB__ARGS__DETECT_ONLY", "").lower() == "true" and os.environ.get("BMK_OMNI_HUB") != "1":
        _skip_omni_hub()
    runpy.run_path(args[0], run_name="__main__")


if __name__ == "__main__":
    main()
