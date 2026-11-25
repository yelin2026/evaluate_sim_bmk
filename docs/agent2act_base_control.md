# Agent2Act 加移动底盘控制（设计说明）

日期：2026-11-25。被测方仍叫“Opus 5.5 + Agent2Act”，报告里注明“Agent2Act 加了底盘控制（本仓库 `patches/agent2act_base_control.patch`）”。

## 1. 两头现状

**genie_sim 仿真端（a3995e9，不改）**

- 推理回包里可带 `wheels: {"kind": "POSE_DELTA", "values": [[dx, dy, dyaw], …]}`（`benchmark/policy/corobotpolicy.py::_parse_result`）。只认 POSE_DELTA；整段 chunk 都用最后一步的值。
- 含义：相对“本 chunk 开头那一刻的底盘位姿”（锚点）的目标位姿，单位 m / rad，表达在锚点的车体系（x 前、y 左、yaw 逆时针为正）。目标 = 锚点 ∘ (dx, dy, dyaw)（`benchmark/envs/pi_env.py::_apply_chassis_pose_target`）。
- 执行：物理线程上的 `SwervePosePlanner`（`benchmark/envs/chassis_pose.py`）按实测位姿、轮速闭环伺服，期限 = chunk 步数 / 30 s；期限过了换成慢一些的保持伺服，一直守着这个世界系目标。下一个 chunk 不带 wheels 时继续守着上一个目标；再带 wheels 时以当时位姿重新锚定。线速度上限 1 m/s，角速度 1.57 rad/s。
- 到位：free_base 任务（sandbox 系列 `robot.free_base: true`）每次取观测前 `_wait_robot_settled` 等底盘离目标 < 2 mm、< 0.1°、速度近零，超时（仿真时间 `infer_settle_timeout`，缺省 2 s）只记警告。下一次带 wheels 的 chunk 开头会打 `[chassis-track] … boundary residual | err_xy=…mm err_yaw=…°`，这是上一个目标的到位误差。
- 观测：`states.chassis_states` 恒为 `[0, 0, 0]`（相对锚点），没有世界系位姿。机器人 `G2_crsB_90d`，评测端照旧发 `robot_type="g2a_sim"`；夹爪是 ctek 90d（命令直通，张开 0.0、合上 -0.91），不是 OmniPicker。
- 底盘固定的任务收到 wheels 会报错终止回合（2026-11-23 实测），所以底盘控制必须按配置开关，缺省关闭。

**Agent2Act（genie_sim `source/agent2act`）**

决策（规划器输出 `Decision`，mode 只有 motion / policy）→ 运动编译（`urdf_joint`：每个 waypoint 解一次 IK，关节插值；waypoint 字段 `left_pose / right_pose / grippers / waist_yaw / duration_s`；v2 配置外面再包一层五候选 `RankedMotionExecutor`）→ `ActionChunk`（双臂、夹爪、`body`=腰）→ runtime 截取前 `execute_steps` 步（腰动时用 `body_execute_steps`）→ codec 编码成 CoRobot 回包。腰就是这样接进来的：编译器 `describe()` 里报 `waist_control`，规划器看到它才加 `WAIST_INSTRUCTIONS`，waypoint 才接受 `waist_yaw`。

## 2. 三个决定

**(1) 新增的是 waypoint 字段（motion 模式里的一种动作），不是新模式。**
照腰的做法：motion waypoint 多一个可选字段 `base_move`。不加模式的原因：模式会牵动路由、策略审查、提案等一整套；底盘移动本质上是“一个一次性的运动指令”，和腰转一样走 motion。五候选格式不用改（每个候选就是一个 waypoint）。

**(2) 规划器（Opus）看到的接口：底盘相对移动 `base_move: [forward_m, left_m, yaw_rad]`。**
- 相对当前底盘、在当前 base_link 系里：前进 forward_m、左移 left_m、原地左转 yaw_rad（负数右转）；先算平移再到终点朝向，平移方向是动作开始时的车头方向。
- 单次上限：平移 ≤ 1.5 m，转角 ≤ π（配置可改）。
- 带 `base_move` 的决策只能有这一个 waypoint，里面只能再带 `grippers`（保持或改夹爪）；不能同时给手臂位姿或腰角。手臂按当前关节角保持、跟着车身走——抓着推车把手推车就是这样：先抓牢，再 base_move。
- 上下文 `context.execution.base_control` 告诉模型：单位、正方向、上限、执行时长、“没有世界系位姿，要靠下一张头部图像确认”。
- 和速度接口比：仿真端本来就是位姿伺服，给位移让模型一次说清“走到哪”，到位由仿真闭环保证；给速度则要模型自己积分、还受 1.5 s 执行窗限制。

**(3) 执行和到位判定。**
- 编译：`base_move` 不解 IK，直接出 N 步：双臂 = 当前关节角、腰 = 已下发的腰目标、夹爪 = 已下发（或本 waypoint 给的）、`base` 每步都是同一个 `[dx, dy, dyaw]`。N = max(1 s, |平移|/0.5 m/s + |转角|/0.8 rad/s + 1 s 到位余量) × 30 Hz（速度约为仿真上限的一半；余量 `settle_s` 是实测后加的，见第 5 节），不超过 max_chunk_steps。
- 下发：runtime 对带 `base` 的 chunk 整段下发，不按 execute_steps 截断（截断会缩短仿真伺服期限、目标也只认最后一步）。codec 编成 `wheels: {kind: POSE_DELTA, values}`。
- 之后的手臂动作不带 wheels，仿真继续守着刚才的目标，手臂伸出时底盘不会被推着溜走。
- 到位判定交给仿真：伺服闭环 + 观测前的落稳等待（2 mm / 0.1°）。Agent2Act 侧拿不到世界系位姿，只记“下发了多少位移”（`issued_endpoint.base_move`、`base_motion` 元数据），模型看下一帧头部图像确认是否到了想去的地方，不够就再发一次小的 base_move。验证时到位误差从 sim.log 的 `[chassis-track]` 行读。

## 3. 改动清单（全部在 `source/agent2act`，补丁见 `patches/agent2act_base_control.patch`）

| 文件 | 改动 |
|---|---|
| `src/agent2act/adapters/motion/base.py`（新） | `BaseMotionExecutor`：包在 urdf_joint 外面；识别 `base_move` waypoint，出底盘 chunk；其他 waypoint 原样交给里面的编译器；`describe()` 加 `base_control` |
| `src/agent2act/bootstrap.py` | `motion_backend.base_control` 存在时用 `BaseMotionExecutor` 包一层（在五候选外壳里面） |
| `src/agent2act/domain/models.py` | `ActionChunk.base`（每步 `[dx, dy, dyaw]`），`prefix` / `from_dict` 带上它 |
| `src/agent2act/domain/validation.py` | 校验 `base` 步数一致、每步 3 个有限数 |
| `src/agent2act/application/runtime.py` | 带 `base` 的 chunk 整段下发；`issued_endpoint` 记 `base_move` |
| `src/agent2act/adapters/simulators/corobot.py` | 编码 `wheels`（POSE_DELTA） |
| `src/agent2act/adapters/planners/prompts.py` / `responses.py` / `motion_context.py` | `BASE_INSTRUCTIONS`；有 `base_control` 时才加；上下文带 `base_control`；`base_move: null` 视为不动 |
| `tests/unit/test_base_control.py`（新） | 编译、校验、整段下发、编码、未开启时拒绝；原有 873 个单元测试照常通过（共 878） |

不开 `base_control` 时行为与原版完全一样（固定底盘的 v2 配置、正在跑的 kosmo 批次不受影响）。

## 4. 配置

`configs/agent2act/g2crsb90d_opus55.json`：以 `g2_opus55_v2.json` 为底（execute_steps 45、规划耗尽不结束回合、推理强度 high），改：
- `motion_backend.base_control`（打开底盘）；
- 夹爪换 90d：`embodiment` 用 `g2crsb90d_ctek90d.json`（TCP 0.13745 m、指尖超出 TCP 33 mm，由 `robot_fix.usda` 量出），`robot.gripper_bounds` = [-0.91, 0]；
- 手腕相机外参、内参换成 90d 资产的（USD 里 `gripper_*_camera_link` 相对末端；OmniPicker 的装在别处）；
- URDF 换成评测端的 `app/robot_cfg/G2_crsB_90D/G2_crsB_90D.urdf`（crsB 手臂几何不同，旧 URDF 第一帧就报左右臂框架差 19.7 mm）。

## 5. 验证（2026-11-25，P110 GPU 7，`tools/kosmo/p110_a2a_base.sh`）

单元测试：新增 5 个，Agent2Act 全部 878 个通过（ruff 无告警）。

**脚本化规划器（不调模型）**，任务 `g2crsb90d_sandbox_store_return_juice`，配置 `g2crsb90d_base_check.json`，run `a2abase_20261125_131735`。每条底盘指令后接一个不带 wheels 的等待动作，误差取下一条底盘指令开头 `[chassis-track]` 的值：

| 指令 | 位置误差 | 朝向误差 |
|---|---|---|
| 后退 1 m | 0.91 mm（0.09%） | +0.025° |
| 左转 90° | 0.20 mm | +0.091°（0.10%） |
| 右转 90° | 0.10 mm | −0.095°（0.11%） |
| 前进 1 m | 0.89 mm（0.09%） | −0.090° |

7 条指令都整段下发（底盘 60/59 步，没被 execute_steps=45 截断），回合按脚本用完正常结束。前两次试跑的教训：①开局正对收银台，“前进 1 m”直接撞台（剩 843 mm、车身被顶歪 23°），所以改成先后退；②用零位移当“保持”会在当前位置重新锚定、打断收敛，改成不带 wheels 的等待；③走 1 m 时 2 s 落稳窗口内还没完全停住，所以加了 `settle_s` = 1 s。

**Opus 5.5**，同一任务，配置 `g2crsb90d_opus55.json`，run `a2abase_20261125_132427`（墙钟 35 min，BMK_WALL_DEADLINE 到点让 StepOut 判超时、回合正常结束，sim_rc 0）。18 次决策下发、3 次被拒（IK 不收敛后重规划）。模型先用左手抓起收银台上的果汁、转腰，然后自己用了 4 次底盘：

| 决策 | base_move | 步数 | 落稳后误差 |
|---|---|---|---|
| 12 后退离开收银台 | [-0.3, 0, 0] | 48 | 0.98 mm |
| 15 原地右转 | [0, 0, -0.6] | 53 | 0.85 mm / 0.086° |
| 17 前进靠近货架 | [0.6, 0, 0] | 66 | 1.04 mm |
| 18 斜向前右 | [0.9, -0.6, -0.5] | 114 | 墙钟截止时还在走 |

底盘世界位姿（钩子 states.jsonl）：(2.22, −1.38, −115°) → (1.26, −1.09, 138°)，果汁瓶一直在手里跟着走。任务没完成（30 分钟墙钟只够 18 次决策，每次约 1.5 min）。
