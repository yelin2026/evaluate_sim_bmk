# Opus 5.5 + Agent2Act 控制 Unitree G1（固定基座）

> **2026-11-26 起迁到 Agent2FootAct。** 用户决定 G1 继续用 Agent2Act，并做腿式适配，名字叫 Agent2FootAct，有自己的仓库 `/home/yelin/codes/Agent2FootAct`（git，包名 `agent2footact`）。
> 迁过去的内容：桥、G1 URDF、Dex1 embodiment、配置模板，以及 `make_g1_urdf.py` / `fk_check_server.py`。另外新增了腿式部分：`base_move` → `base_goal`、里程计回报、手臂限速、跌倒信号、按控制频率对齐 `dt_s`。
> 本仓库只保留入口：`tools/g1/a2a/episode.sh`、`ws_episode.sh`、`p110_*.sh`，旧命令用的 `g1_a2a_bridge.py` 现在是薄包装。
> 用到的 Agent2FootAct 提交号写在 `tools/g1/a2a/AGENT2FOOTACT_COMMIT`，`fetch_agent2footact.sh` 会把这个提交放到 `third_party/Agent2FootAct`。
> 环境变量 `BASE=floating` 表示行走 G1：25 Hz，从任务文件里的过道起点出发。正式测试要等 G1 运控策略稳定后再跑。
> `configs/agent2act/g1_dex1_*.json` 保留，是 11-25/26 固定底座预跑当时用的配置。
> 下文是固定底座阶段的设计说明。

日期：2026-11-25。被测方仍叫 **Opus 5.5 + Agent2Act**（genie_sim a3995e9 自带，**没改它的代码**），本体换成 Unitree G1 29 自由度 + Dex1 夹爪、固定基座，在 G1 运行器 `tools/g1/run_episode.py` 上跑 kosmo 任务。代码在 `tools/g1/a2a/`。

## 1. 为什么不改 Agent2Act

Agent2Act 本身不绑 G2，和机器人有关的都在配置里：

- 关节名：`robot.left_joints` / `right_joints` / `body_joints`。
- IK 用的 URDF 和末端 link：`motion_backend`，`urdf_joint` 编译器在 URDF 上做 FK/IK，腰转是 `waist_yaw_joint`。
- 夹爪的开合值、TCP、指垫几何：`embodiment`。
- 线上协议：`simulator_codec`，即 CoRobot。

所以 G1 只需要三份配置（下表），外加一个“G1 运行器协议 ↔ CoRobot 协议”的转换桥。`patches/` 里**不需要**新补丁。底盘补丁 `agent2act_base_control.patch` 在 G1 配置里不开（没有 `base_control`），行为和原版一样。

唯一绕开的 G2 专用代码是 `StaticRgbCalibration`：它写死了 G2 头部链（`head_link3`、`idx0x_body_joint`）。G1 配置不配 `planner.rgb_camera_calibration`，改由桥在**每帧图像里带标定**，格式和 genie_sim 仿真端 `camera_calibration.py` 一样，Agent2Act 原来就优先用这一份。

## 2. 组成

```
run_episode.py ──g1-bmk/0.1 (ws, msgpack)──► g1_a2a_bridge.py ──CoRobot (ws, msgpack)──► Agent2Act serve_llm.py ──► 本机桥 18996 ──► claude -p (Opus 5.5)
```

| 文件 | 内容 |
|---|---|
| `configs/agent2act/g1_dex1_fixed.urdf` | G1 运动学 URDF：`base_link`（= 骨盆）→ 腰 yaw/roll/pitch → 双臂 7 关节 → `{side}_hand_base_link` → `{side}_ee_link`。由 `tools/g1/a2a/make_g1_urdf.py` 从运行器加载的同一个 Dex1 USD 的 PhysX 关节帧生成 |
| `configs/agent2act/g1_dex1_embodiment.json` | Dex1：命令 0 = 张开、1 = 合上（运行器的归一化行程）；TCP 在 `ee_link` +z 0.12 m（指垫中心）；指垫几何由 USD 包围盒量出 |
| `configs/agent2act/g1_dex1_opus55.json` | 以 `g2_opus55_v2.json` 为底（执行 45 步、规划耗尽不结束、推理强度 high、五候选），换了 robot / motion_backend / embodiment / codec，去掉了 G2 静态相机标定 |
| `tools/g1/a2a/g1_a2a_bridge.py` | 协议转换桥（见第 3 节） |
| `tools/g1/a2a/episode.sh` | 一个回合：起 Agent2Act（端口 PB）、桥（PB+1）、运行器；录像转 mp4 |
| `tools/g1/a2a/ws_episode.sh` | 工作站：在 geniesim4 容器里跑一回合（套 `gpu_slot`，没有模型桥就先起一个） |
| `tools/g1/a2a/batch_episode.sh` | 统一流程（`tools/bmk.sh run`）里的 G1 回合：按清单条目起 `episode.sh`（12-09 起批跑、跟进、报告和 G2 共用，见 `tools/g1/a2a/README.md`） |
| `tools/g1/a2a/g1_clips.py` | 报告的 G1 全长视频（第三人称 + 头部），`bmk_report.py` 自动调 |
| `tools/g1/a2a/fk_check_server.py` | 检查 URDF 的 FK 和仿真是否一致 |

`{side}_ee_link` 是把 `hand_base_link` 的坐标轴换了个名：+z = 手指方向（手系 +y，接近方向），+y = 开合方向（手系 +x），+x = 指垫宽度方向（手系 +z）。这和 Agent2Act 熟悉的 G2 夹爪约定一致（接近 +z、开合 y）。

## 3. 桥做什么

| 方向 | 内容 |
|---|---|
| 观测 → CoRobot | `arm_joint_states` = 左臂 7 + 右臂 7；`waist_joint_states` = 腰 yaw / roll / pitch；`gripper_states` = obs.gripper（0..1）；`end_pose.base_link` 用 Agent2Act 自己的 URDF 运动学按关节角算 FK（本体感知，同 G2 仿真端）；图像：头部 → `head`，两腕 → `hand_left` / `hand_right`，JPEG；头部深度 RAW_UINT16 毫米；每帧标定（内参来自接口规范 K，外参来自 `cameras[cam].pose_pelvis`，同一个 snapshot_id）；指令用 `instruction_en` |
| CoRobot → 动作 | 双臂 JOINT_ABS 行 → 14 个臂关节的 `q`；`waist` 行 → 腰关节；`left/right_effector` → `gripper [[l, r]]`。Agent2Act 的动作块可能超过运行器 50 行的上限（complete / abandon 会保持 1000 步），所以桥先排队，每次观测最多给 50 行，队列空了才再调规划器 |
| 出错 | 规划耗尽、后端暂时错误或动作不合法时，桥保持当前目标 15 行（0.5 s）后再问；连续 8 次出错就发 `done`，成败仍由判定器判 |

每次决策在 `bridge.jsonl` 记一行（仿真时间、步数、行数、用时、错误）。模型的指令和理由在 Agent2Act 自己的 `agent2act.action-events.jsonl`（`planner-output-decision`）和 `agent2act.trace/` 里。

## 4. 验证

- **FK 与仿真一致**：`fk_check_server.py` 接运行器 `--truth`，把双臂和腰摆到 3 组姿态，比较 URDF FK 和仿真手部位姿。2026-11-25 在 open_microwave L0 上 6 次比较全是 **0.0 mm / 0.00°**。PhysX 关节帧和生成的 URDF 一致；FK 用的是实测关节角，所以手臂重力下垂不进误差。
- **配置能被 Agent2Act 加载**：`ApplicationFactory(...).describe()` 正常，`waist_control` 已打开。
- **冒烟回合**：工作站 K01 L0，见 `out/g1_a2a/smoke_L0/`（结果见第 6 节）。

## 5. 测评条件：固定基座 + 参考解站位

K01 layout 里的站位离微波炉中心约 0.88 m（离门面约 0.69 m），固定基座的 G1 够不着把手。2026-11-25 用户定 `layouts.py` **不改**：走到微波炉前本身是任务的一部分，等 G1 行走接进运行器后由策略自己走过去。

所以这一轮是 **“固定基座 + 参考解站位”测评，不包含走到微波炉前这一步**：

- 运行器 `--start-pose x,y,yaw`：固定基座时在 session layer 改 `/World/Robot` 的位姿和 `root_joint` 的 localPos0/localRot0，不改任务文件。
- 站位取 BMK2 参考解的 `kosmo/oracle_plans/mw_L*.json`（`episode.sh` 的 `START_POSE=oracle`，缺省）。

| 布局 | 实际站位 x, y, 朝向 | 离微波炉中心 | layout 文件站位离中心 |
|---|---|---|---|
| L0 | −4.204, −2.777, 0° | 0.777 m | 0.876 m |
| L1 | −4.312, −6.273, −90° | 0.727 m | 0.876 m |
| L2 | −6.432, −6.273, −90° | 0.727 m | 0.876 m |
| L3 | −7.373, 2.482, 180° | 0.727 m | 0.876 m |
| L4 | −7.373, −2.168, 180° | 0.727 m | 0.876 m |

这张表也写在 `configs/kosmo_g1/a2a_manifest.json` 里，五层报告 Task 层下有一张“站位（测评条件）”表。

## 6. 运行

```bash
# 工作站，一个回合（模型桥 127.0.0.1:18996 没起就先起）
bash tools/g1/a2a/ws_episode.sh open_microwave L0 smoke_L0
# 指标
python3 -m bmk.kosmo_metrics out/g1_a2a/smoke_L0/hook/<run> <kosmo>/tasks/open_microwave/L0.usda
# 批跑（12-09 起和 G2 同一个入口；在跑仿真的机器上）：K01 L0–L4
BMK_SITE=mm-dev4 ROBOT=g1 MANIFEST=configs/kosmo_g1/a2a_manifest.json bash tools/bmk.sh run "<截止>" "open_microwave"
BMK_SITE=mm-dev4 bash tools/bmk.sh report <run_id> <run_id>
```

速度：每次决策 Opus 用 55–190 s，执行 1.5 s 仿真（45 步）。K01 0.1.2 的 t_max 是 90 s（2700 控制步），约 60 次决策，一个回合约 1.5–2 小时墙钟。回合上限 MAX_S 缺省 95 s，让判定卡自己在 t_max 判超时。

## 7. 已知限制

- 手臂重力下垂：G1 手臂伸远时比目标低 5–10 cm（BMK1 已记）。运行器没有重力前馈，模型自己看图补偿（冒烟回合里它说“last move the arm sagged about 5 cm”）。
- 腕部相机的安装位姿和内参是估计值（接口规范里标了“暂定”）；腕部没有深度，所以这两路的标定被 Agent2Act 判为不可用，只当图像看。
- 头部相机在仿真里下俯约 50°，真机是 34°（接口规范第 6 节）；头部深度看不到泼溅背景，只有网格物体有深度。
- 运行器不填 `robot_scene_impulse`（判定会话已记）。
