# Agent2Act 运行配置

`g2_opus55.json`：Opus 5.5 + genie_sim 自带的 Agent2Act，G2 OmniPicker。由 genie_sim（a3995e9）`source/agent2act/examples/g2_llm_recipe.json` 复制，只改了：

| 项 | 官方示例 | 这里 | 原因 |
|---|---|---|---|
| planner.type / model | embodied / gpt-6-astra | anthropic / claude-opus-5-5 | 按 examples/README 的 Claude 写法 |
| planner.endpoint | OpenAI Responses | http://127.0.0.1:18996/v1/messages | 本机桥 `tools/claude_messages_bridge.py`：工作站只有 Claude Code 登录令牌，没有 API 密钥，经 `claude -p` 调 Opus（和 agent_server、RAX 同一个令牌） |
| planner.api_key_env | AGENT2ACT_LIVE_LLM_KEY | null | 桥不要密钥 |
| 深度 | 深度像素查询工具（enable_raw_depth_query） | 深度图当图片发（send_raw_depth_image） | 桥经 `claude -p` 转发，不支持 Agent2Act 的工具调用 |
| server.port | 8999 | 18999 | 8999 禁用 |
| robot.robot_type / embodiment | G2_omnipicker / 内置预设 g2_omnipicker | g2a_sim / g2a_sim_omnipicker.json（内置预设的副本，只改 robot_type） | 同一版 genie_sim 的评测端让所有 G2 都发 robot_type="g2a_sim"（name_utils.py），官方配置按 G2_omnipicker 校验，第一帧就报“request robot_type must match configured robot profile”（2026-11-24 实测） |

其余（五候选 IK、夹爪中心、三相机标定、执行参数）不动。在容器里 `/workspace/source/agent2act` 下运行（URDF 等相对路径以它为准）。
和官方直接调 API 的差别（写进测试报告）：模型经 Claude Code 看图（Read 工具读图片文件），系统提示整段替换；深度用图片而不是逐像素查询。

`g2_opus55_low.json`：同上，规划器推理强度 low（2026-11-24 夜间批跑为省 Claude Code 额度用）。

`g2_opus55_v2.json`（2026-11-25 起的缺省）：在 low 版基础上改三项，原因是第一轮 15 回合全部失败的复盘（docs/kosmo_tasks/a2a_g2_eval_log.md）：

| 项 | low 版 | v2 | 原因 |
|---|---|---|---|
| execution.execute_steps | 10 | 45 | 每次决策只执行规划动作的前 10 步（0.33 s）、其余丢弃；Opus 每次决策约 21 s，仿真 1 分钟要墙钟约 1 小时，回合都走不到判定卡时限。45 步 = 1.5 s |
| execution.terminal_on_planning_exhaustion | true | false | 五个候选动作全被拒（如手臂当前关节角越界）时整回合结束（装饮料 L4 第 8 s 就这样结束）；改为原地保持、下次再规划，回合长度交给判定卡 |
| planner.reasoning_effort | low | high | 恢复默认强度；low 只是为省额度 |

## 移动底盘 G2（g2crsb90d，平台 g2_crsb_90d）

Agent2Act 原版只控制手臂、腰、夹爪。为了推购物车、走到桌前，给它加了底盘控制：补丁 `patches/agent2act_base_control.patch`，设计说明 `docs/agent2act_base_control.md`。报告里被测方写“Opus 5.5 + Agent2Act（加底盘控制版）”。

`g2crsb90d_opus55.json`：以 `g2_opus55_v2.json` 为底（execute_steps 45、规划耗尽不结束回合、推理强度 high 都不变），改了：

| 项 | v2 | 这里 | 原因 |
|---|---|---|---|
| motion_backend.base_control | 无 | 打开（单次平移 ≤ 1.5 m、转角 ≤ π，按 0.5 m/s、0.8 rad/s 定时长，至少 1 s） | 规划器可输出 waypoint `{"base_move": [前进 m, 左移 m, 左转 rad]}`，仿真端按 POSE_DELTA 闭环伺服到位 |
| embodiment | g2a_sim_omnipicker.json | g2crsb90d_ctek90d.json | g2crsb90d 装的是 ctek 90d 夹爪：TCP 在末端 +z 137.45 mm、指尖再往前 32.9 mm、开合沿 y、张开 0.0 / 合上 -0.91（由 robot_fix.usda 量出） |
| robot.gripper_bounds | [-0.785, 0] | [-0.91, 0] | 90d 夹爪关节范围 |
| URDF（motion_backend.path、simulator_codec.path、头部相机 kinematics_urdf） | G2_omnipicker_fixed_dual.urdf + G2_NO_GRIPPER.urdf 子树 | genie_sim 评测端自己的 `app/robot_cfg/G2_crsB_90D/G2_crsB_90D.urdf`（相对 `/workspace/source/agent2act` 写成 `../geniesim_benchmark/…`），不再拼子树 | crsB 机型手臂几何与固定底盘 G2 不同：用旧 URDF 时第一帧就报“CoRobot frame mismatch between arms: 0.019694 m”（2026-11-25 实测） |
| 手腕相机 camera_to_mount、intrinsics | OmniPicker 的 | 90d 资产的（`gripper_*_camera_link`，相对 arm_*_end_link；针孔 fx=fy≈657、cx 640、cy 528、无畸变，由 USD 焦距/孔径算出） | 90d 的手腕相机装在别处（末端 +x 73 mm、+z 97 mm），沿用 OmniPicker 的值会让模型把手腕图投影错 |

robot_type 仍是 g2a_sim（评测端所有 G2 都这样发）。头部相机标定不变。

`g2crsb90d_base_check.json`：同上，但规划器换成脚本（不调模型、不用五候选）：后退 1 m → 等 → 左转 90° → 等 → 右转 90° → 等 → 前进 1 m → 等 → 零位移，然后脚本用完、回合结束（规划耗尽即结束）。“等”是不带 wheels 的保持动作，仿真继续伺服上一个目标；每条新底盘指令开头 sim.log 的 `[chassis-track] … boundary residual` 就是上一个目标的到位误差。return_juice 开局正对收银台，先后退是为了不撞台子。

2026-11-25 在 P110 上的结果（run `a2abase_20261125_131735`）：后退 1 m 误差 0.91 mm / +0.025°，左转 90° 0.20 mm / +0.091°，右转 90° 0.10 mm / −0.095°，前进 1 m 0.89 mm / −0.090°。走 1 m 的两次在 chunk 结束 + 2 s 落稳窗口里还没完全停（仿真报 did not settle），因此底盘 chunk 多给 1 s（`base_control.settle_s`）。

**补丁怎么打到 genie_sim 副本上**（genie_sim 不是我们的仓库，副本要各自打）：

```bash
# 工作站（a3995e9 的工作副本，2026-11-25 已打上）
cd /home/yelin/codes/genie_sim && git apply --check /home/yelin/codes/maxinsights_sim_self/patches/agent2act_base_control.patch && git apply /home/yelin/codes/maxinsights_sim_self/patches/agent2act_base_control.patch
# 是否已打上：git apply --reverse --check 同一个补丁能通过就是已打上
```

P110 的 `/mnt/data/yelin/sim/genie_sim` 不用单独打：`tools/kosmo/p110_a2a_launch.sh` 和 `tools/kosmo/p110_a2a_base.sh` 每次都把工作站 genie_sim 的本地改动（含 source/agent2act）同步过去。不开 `base_control` 的配置（v2 等）行为与原版一样。

**启动**（P110，一次 1 个回合）：

```bash
bash tools/kosmo/p110_a2a_base.sh g2crsb90d_sandbox_store_return_juice g2crsb90d_base_check.json   # 底盘自检，不调模型
bash tools/kosmo/p110_a2a_base.sh g2crsb90d_sandbox_store_return_juice g2crsb90d_opus55.json       # Opus 5.5
```

Opus 验证回合：run `a2abase_20261125_132427`（P110 `/mnt/data/yelin/sim/out/` 下），模型自己用了 4 次 base_move、夹着果汁走到货架附近，到位误差约 1 mm；详见 `docs/agent2act_base_control.md` 第 5 节。

kosmo 移动版任务接入时：Agent2Act 配置名用 `g2crsb90d_opus55.json`（批跑 `A2A_CONFIG=g2crsb90d_opus55.json bash tools/kosmo/p110_a2a_launch.sh …`）；genie_sim 任务的机器人要用 `G2_crsB_90d` 一类、`robot.free_base: true`，否则底盘被锚住、收到 wheels 会报错。

## Unitree G1（固定基座，Dex1 夹爪）

Agent2Act 代码不改，只换配置，再加一个协议转换桥（设计说明 `docs/g1_agent2act.md`，代码 `tools/g1/a2a/`）：

- `g1_dex1_opus55.json`：以 `g2_opus55_v2.json` 为底（执行 45 步、规划耗尽不结束、推理强度 high、五候选）。改了：robot 换成 G1 的双臂 14 关节、腰 3 关节、夹爪 0..1；motion_backend 用 `g1_dex1_fixed.urdf`，末端 `{side}_ee_link`，腰转 `waist_yaw_joint`；codec 用 corobot；去掉 G2 专用的静态相机标定，改由桥在每帧图像里带标定。
- `g1_dex1_fixed.urdf`：由 `make_g1_urdf.py`（已迁到 Agent2FootAct 的 `tools/`）从运行器用的 Dex1 USD 生成，FK 和仿真对比误差 0.0 mm（Agent2FootAct `tools/fk_check_server.py`）。2026-11-26 起，G1 的配置、URDF 和桥都放在 Agent2FootAct 仓库里（见 `docs/g1_agent2act.md`）；这里的几份留作固定底座预跑的记录。
- `g1_dex1_embodiment.json`：Dex1 的 TCP（`ee_link` +z 0.12 m）和指垫几何。

配置里的 URDF 路径是 P110 容器的 `/code/...`；`tools/g1/a2a/episode.sh` 每回合会按实际代码目录改写一份。

## Gemini 版 G2 OmniPicker（开发机没有 Claude 本机桥时用）

`g2_gemini4argon.json`：和 `g2_opus55_v2.json` 完全一样，只把规划器换成 Vertex Gemini（`gemini-4-argon`，经本机 19800 代理，推理强度 medium，同 `g2crsb90d_gemini4argon.json`）。mm-dev4 / mm-dev4b 上没有 Claude 本机桥，作答类冒烟卡用它验证（2026-12-01）。

## 结构化作答（2026-12-01）

作答类判定卡（计数、追问 clarify、拒绝 refuse、完成声明 task_done、记忆类的键）要被测模型交结构化答案（`bmk/answers.py`）。Agent2Act 从 genie_sim_maxinsights `fix-a2a-answer` 分支起支持：

- 回合脚本（`tools/kosmo/p110_a2a_episode.sh`）把 `BMK_ANSWER_FILE` 和 `AGENT2ACT_ANSWER_FILE` 设成同一个 `<回合目录>/answers.jsonl`；钩子回合开始时在旁边写 `answer_schema.json`。
- Agent2Act 读到 `answer_schema.json` 才打开作答：模型输入里多一个顶层 `answers`（能交的键、已交的键），系统提示多一段 STRUCTURED ANSWERS；模型在决策 JSON 里加 `"answers": {"<键>": <值>}` 提交，不动机器人。每个键只认第一次（`until_true` 的键交 true 才锁定），和判定的规则一致。
- 不设 `AGENT2ACT_ANSWER_FILE`、或判定卡没有可答的键时，Agent2Act 的输入和行为和以前一样。
- 验证还没装进开发机 genie_sim 的 Agent2Act 分支：`A2A_DIR=<那份 source/agent2act>`（只在宿主机模式下生效）。
