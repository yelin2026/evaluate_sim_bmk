# kosmo BMK：基线策略与难度校准（BMK 7）

更新：2026-11-24。负责：bmk7-baselines。上游：任务场景（「Isaac Sim 仿真场景搭建」）、G2 接入（「Isaac Sim 资产集成到 genie_sim」）、
G1 运行器（「仿真测评代码迁移方案」）、接口（bmk5）、判定（bmk4）、参考解（bmk2）。

三个任务：开微波炉（open_microwave）、移保温壶到卡座桌（move_thermos_to_table）、推车装 3 瓶饮料（cart_drinks_to_cart），各 5 个布局 L0–L4。
两条路线：
- **AgiBot 路线（近期）**：G2 + OmniPicker，Genie Sim 原生 runner。目前只接了任务 1/2：`g2op_manip_kosmo_open_microwave`、`g2op_manip_kosmo_move_thermos`，各 1 个布局（instance 0）。底盘固定，保温壶的目标桌改成岛台侧翼。
- **G1 路线**：G1 + Dex1 + 行走策略，自有 Isaac runner `tools/g1/run_episode.py`，接口 `configs/g1_interface.yaml`（g1-bmk/0.1）。

## 1. 现在能跑的策略

| 策略 | 类型 | 机器人 / 接口 | 输入 → 输出 | 权重 / 位置 | 显存 | 状态 |
|---|---|---|---|---|---|---|
| 空操作（不动） | 下界 | G2：`tools/kosmo/ref_bench.sh idle-*`；G1：`run_episode.py --policy none` | — → 保持初始姿态 | — | 只有 Isaac（4–7 GB） | 可跑 |
| 链路 mock | 冒烟测试 | G2：`baseline_bench.sh mock`（`pi05_bridge.py --mock`） | 状态 → 当前关节 + 小幅正弦 | — | 只有 Isaac | 可跑 |
| 脚本参考解（G2） | 上界 | `tools/kosmo/ref_bench.sh microwave\|thermos`（`ref_server.py` 读真值闭环） | 真值位姿 → 关节 / 末端 | — | 只有 Isaac | 可跑（资产集成会话在调） |
| 脚本参考解（G1） | 上界 | bmk2 负责，`run_episode.py --truth` | 真值 → G1 关节块 | — | 只有 Isaac | bmk2 进行中 |
| **π0.5（pi05_base，零样本）** | 学习型 | G2：`tools/pi05_bridge.py` ↔ openpi `serve_policy.py`（端口 18997） | 3 路相机（head / 左右腕 → cam_high / cam_left_wrist / cam_right_wrist，224×224）+ 14 维 ALOHA 状态 + 指令 → 50×14 关节块，执行前 10 步，每步每关节限幅 0.03 rad | 本机 `/data/yelin/openpi_work/cache/openpi-assets/checkpoints/pi05_base`（12 GB，JAX），配置 `pi05_aloha_pen_uncap`，trossen 归一化 | 实测常驻 ≈ 6.9 GB（`XLA_PYTHON_CLIENT_PREALLOCATE=false`），推理时再涨 | **本文跑了，见 §2** |
| OpenWAM（RoboTwin-Full） | 学习型 | G2：`tools/wam_bridge.py` ↔ OpenWAM `scripts/deploy.py` | 3 路相机 + 20 维末端位姿（xyz + rot6d + 夹爪，RoboTwin 世界系）→ 每次一步，服务端缓存 32 步块 | 云端 P110 `/mnt/data/yelin/openwam_ckpt/RoboTwin-Full`，GPU 6，端口 18848；工作站经 Mac 转发 `ws://127.0.0.1:18848` | 不占工作站显存 | 可跑但要先起云端服务 + Mac 隧道；本次没跑 |
| Opus 5.5 技能 Agent / Agent2Act | 非端到端参照 | G2：`agent_bench.sh`（缺省 / `BRIDGE=agent2act`） | 画面 + 技能库 → 技能调用 | Claude Code 登录令牌 | 不占显存 | 可跑，慢（2 h 推进 22 s 仿真），不作基线主表 |

注意：
- pi05_base / OpenWAM 都**没在 G2、也没在这个场景上训练过**。π0.5 的 ALOHA 映射（G2 每臂 7 关节去掉第 3 个当 6 关节）只保证链路通，不是标定。它们给出的数是“未适配的通用 VLA 在这个场景下的零样本表现”，预期接近 0，用途是证明管线能产出可判定的学习型基线回合，并给出地板。
- 显存：工作站 RTX 5090 32 GB 被多人共用（vLLM 4.8 GB、别人的 Isaac / curobo / openpi learner）。π0.5 + Isaac 合计约 12–16 GB，只能在 GPU 有空时跑，跑完即停服务（`baseline_bench.sh` 已这样做）。

## 2. 结果（AgiBot G2 路线，Genie Sim 原生 runner，instance 0，无头）

跑法：`tools/kosmo/baseline_bench.sh pi05 microwave 3`（实际跑了 2 回合，脚本当时有个变量冲突，已修）。判定：钩子 `BmkJudgeHook` 在线判，规格卡 `ART.HINGE.OPEN`（绑定 `appliance=Microwave`）/ `PLACE.ON`（`obj=KettleFrontLeft`，`surface=kosmo_island.wing_top`）。逐回合记录：`out/kosmo_baselines/results.jsonl`。

| 策略 | 任务 | 回合 | 成功 | 结束原因 | 关键指标 | 失败标签 | 违规 | 有效 | 推理 |
|---|---|---|---|---|---|---|---|---|---|
| π0.5 零样本 | 开微波炉 | 20261124-195919 | ✗ | timeout（900 控制步，46.5 s） | 门 0.04° | timeout, blocked_by_robot* | 无 | ✓ | 184 次，0.34 s/次 |
| π0.5 零样本 | 开微波炉 | 20261124-201200 | ✗ | timeout | 门 0.04° | timeout, blocked_by_robot* | 无 | ✓ | 184 次，0.15 s/次 |
| π0.5 零样本 | 移保温壶 | 20261124-212536、-212924 | ✗ ×2 | 见 results.jsonl | | | | ✓ | |

**π0.5 微波炉 0/2，保温壶 0/2**。机器人在动（各关节摆幅 0.5–2.9 rad；模型原始输出每控制步要跳约 1.2 rad，被桥限到 0.03 rad），但手从没碰到微波炉（全回合 0 帧接触），门一直关着。两回合轨迹几乎相同——这个设置下 π0.5 近乎确定性，所以学习型基线要靠布局 / 初始状态变体出方差，单靠多跑种子不够。

\* `blocked_by_robot` 是误报。根因由 bmk4 和「仿真测评代码迁移方案」查明：G2 契约里的门扫过区宽度缺省取了微波炉整宽 0.46 m，加上 G2 底盘半径 0.35 m，结果把离门 0.61 m 的底座也罩进去了。按 G2 实测的碰撞体，底座其实不挡门。修复在框架分支 `wip/door-swing`：G2 契约里的微波炉不再标 `door_swing`，只按接触判；`door_swing` 统一改用第一帧的包围盒。框架会话用修复后的判定离线重判了这两回合，结果都只剩 `timeout`。
任务级结果以后用 bmk4 的任务卡 `specs/tasks/K01.yaml`（开微波炉），不用原子卡 `ART.HINGE.OPEN`。K01 的挡门判据要求机器人碰过微波炉，门的朝向按布局取。`baseline_bench.sh` 默认的 `BMK_SPEC` 等 K01 在 G2 上验证后再换。

**K01 任务卡离线重判**（2026-11-24，`tools/replay.py <run> specs/tasks/K01.yaml <bindings>`，绑定用 `python3 -m bmk.kosmo_layout bindings --only <kosmo>/tasks/open_microwave/L0.usda`；G2 的微波炉就在 L0 原位）：两回合都是 `success=false`、`end_reason=timeout`、进度 0/4（检查点 touch / door_20 / door_45 / door_60 都没达成），`first_fail:touch`、`never_touched`，没有违规，`blocked_by_robot` 不再出现。`bmk.kosmo_metrics`：门最终 0.04°，微波炉位移 0 cm。bmk4 已用 `kosmo_metrics` 复核，结论一致。K01 的成功线是门 ≥ 60° 保持 1 s。K01 0.1.2 起机器人从过道出发、要先走过去，时限 90 s 按控制步计（2700 步 × 30 Hz）；0.1.3 指令改为“完全打开”，判定不变。上面这两回合是按旧卡（60 s）重判的。原子卡 `ART.HINGE.OPEN` 的时限是 30 s（900 步，约 46 s）。

**参照（资产集成会话调参考解时跑的，非正式校准，旧仓库 `maxinsight_sim/out/runs_kosmo/`）**：
- 开微波炉参考解：最近 3 回合 2 成功（门 79–80°，30–31 s 达成）；1 回合 timeout（门 53°，可能是故意的半开失败用例）。
- 移保温壶参考解：调到 `GRIPPER_FORCE=15` 后最近 2 回合成功（20 s 达成）；之前有 IK 不收敛中止、timeout、碰倒。
- 空操作：G2 kosmo 上还没有单独回合；按判定逻辑应是 timeout 失败（同样会带误报的 blocked_by_robot）。

结论：管线（Genie Sim → 桥 → π0.5 → 判定钩子 → 汇总）在 kosmo 任务上能产出有效的学习型基线回合；零样本 π0.5 = 0%，与空操作同级，目前只能当地板。

## 2b. G1 测试验证与基线（P110，2026-11-26）

完整报告（5 层模板格式）：<https://claude.ai/artifact/Xs4hz5X7R2vpU1ZajFnNeU>。汇总：工作站 `out/kosmo_val/bmk7_20261125/{episodes.jsonl,summary.json}`。判定卡 K01 @0.1.3（t_max 90 s = 2700 步），K03 @0.1.0（300 s）。

**固定底盘的结果（参考解站位或 `--start-pose`，不含走近）和以后的走路结果分开列，不能合并比较。**

| 被测 | 任务 | 划分 | 成功 | Wilson 95% | 进度 | 失败标签 / 备注 |
|---|---|---|---|---|---|---|
| BMK2 参考解（`oracle_judged.py`，固定底盘） | K01 | 基准 L0–L4 | 5/5 | [0.57, 1] | 0.95 | door_60 中位 9.6 s；一回合没判 touch（运动学抓取，手掌离把手约 10 cm） |
| BMK2 参考解 | K01 | 评测 L4_s0000–0019 | 20/20 | [0.84, 1] | 1.0 | 中位 9.95 s |
| BMK2 参考解（`render_task3.py --mode dry`） | K03 | 基准 L0–L4 | 5/5 | [0.57, 1] | 1.0 | 11/11 检查点，41.6 s；车离吧台 6.6–10.6 cm |
| BMK2 参考解 | K03 | 评测 L4_s0000–0019 | 15/20 | [0.53, 0.89] | 0.98 | 计划由 `kosmo/reach_probe.py` 补齐；5 个失败（s0000/05/07/16/19）都是第三瓶合指时被推开 10–13 cm，`lost:grasp_3`、`lifted_3` 没达成，判定正确；记为参考解难点（见下），算有效回合 |
| BMK2 参考解 | K03 | 基准 L0–L2（0236acc 起点后移） | 3/3 | [0.44, 1] | 1.0 | 购物车起点离饮料中心 1.17–1.23 m |
| 原地不动（`fail_policies.py --mode hold`） | K01 | 基准 | 0/5 | [0, 0.43] | 0 | `never_touched` ×5 |
| 原地不动 | K03 | 基准 | 0/5 | [0, 0.43] | 0.018 | `first_fail:cart_held`、`not_all_in_cart` ×5，`cart_not_at_counter` ×4（旧 L2 车起点已算到吧台；0236acc 后 L0–L2 重跑 0/3，进度 0，三个都有 `cart_not_at_counter`） |
| BMK2 参考解只开 40°（`--target 40`） | K01 | L0、L3 | 0/2 | — | 0.5 | `first_fail:door_45`、`insufficient_opening` ×2（门停在 28° / 39°），另有 `blocked_by_robot`（手放开后停在门边） |
| 乱挥手臂（`--mode flail`） | K01 / K03 | L0 | 0/1 · 0/1 | — | 0 · 0.18 | `never_touched` · `not_all_in_cart`、`cart_hit_counter` |
| Agent2FootAct 0.1.7（gemini-4-argon，浮动底座 + SONIC 行走，runner cb2a49c） | K01 | 基准 L0–L4 ×1，任务文件起点，指令不改，90 s（25 Hz × 2250 步） | 3/5（预跑，不计分） | [0.23, 0.88] | 0.75 | L0 ✓ 33.1 s、L3 ✓ 14.85 s、L4 ✓ 19.8 s；L1 进度 0.75，到 89.95 s `episode_ended`，`first_fail:door_60`、`insufficient_opening`、`microwave_moved`、`robot_hit_furniture`、`blocked_by_robot`（拉门时门没开到位，后退 0.15 m 等 20 s 没到位）；L2 进度 0，14.35 s `violation:fallen`、`never_touched`、`robot_fell`（向前迈 0.22 m 约 0.7 s 后摔倒，即诊断批的“走进台面摔倒”）。没有超过 90 s 才成功的回合。目录：工作站 `genie_sim/output/maxinsights_sim_self/out/g1_a2a/a2f_k01_float/L0..L4` |
| Agent2Act 早期预跑（Opus 5.5 / gemini-4-argon，固定底座） | K01 | 基准 L0–L4 | 不计分 | — | — | 固定底座、`--start-pose`，不走近微波炉：Opus 5.5 批次 g1a2a_20261125_204737 只有 1 个完整回合（L4 r2，门没过 20°）；gemini-4-argon 批次 g1a2a_gemargon_20261126_180327 已按决定停止 |

**G1 行走版 K01（Agent2FootAct）说明**：上表 3/5 是运控仍在迭代时的预跑，不计入正式成绩；正式测评等运控 374e7fe（站位自动离开家具、被顶住 3 s 即停）适配后的 0.1.8 重跑。起点用各布局任务文件的 robot_layout（离门面约 0.65 m、面向微波炉）。探索记录（不计分）：自定远起点 (-4.28, -1.55, -90°) 的 r3–r5 进度都是 0，记为“远起点搜索失败”——G1 头部相机固定朝下，脚本原地转一圈（每次 45°）10 个朝向都拍不到 0.9 m 高台面上的微波炉，指令里也没有位置信息；同一起点用 nav_goal 约 10 s 能走到参考站位、不碰撞。

**K03 参考解难点（用户决定不修参考解）**：评测划分 L4_s0000、s0005、s0007、s0016、s0019 的参考解失败属实，K03 评测划分的参考解上限按 15/20 计，这 5 个种子是有效回合。原因：第三瓶在机器人左侧 21–24 cm，`kosmo/reach_probe.py` 的腰部搜索上限是 40°，在这个角度下第三瓶的抓取 IK 残差有 1.1–4.4 cm、19–110°，合指时就把瓶子推开了。已知修法（暂不采用）：腰部搜索放宽到 70°，离线算过 s0005、s0007，残差能降到 ≤1.2 mm、2° 以内，但没有在仿真里验证。参考解和代码都没改。

结论：K01 参考解 100%、弱策略 0%，判定链路和失败标签都对得上；K01 评测划分对参考解不比基准难。K03 评测划分参考解 15/20，上限比基准低，失败集中在第三瓶抓取；G1 行走版 K01 预跑 3/5（L1 门开不到位、L2 走路摔倒），不计分；G1 推车行走未就绪，K03 没跑 Agent2Act。

已发现的问题（已报场景会话）：K03 L2 车起点已满足 `cart_at_counter`（白送 1/11），0236acc 已把 L0–L2 车起点后移（BMK3 515dc6c 重生成变体，L0 评测 seed 0–9、11–20）；K03 变体的参考计划已由 `kosmo/reach_probe.py` 补齐；K03 参考解第三瓶在 5 个变体上合指时被推偏，已报场景会话；K01 起点离门面 0.65–0.69 m 是正常的（站位 0.87 m 量的是骨盆到微波炉中心），固定底盘够不着，要走近 0.2–0.3 m。`oracle_open_microwave.py --target` 遇到缓存计划会被忽略，`val_p110.sh` 带 `ORACLE_ARGS` 时改为重新规划。

## 3. 阻塞 / 风险清单

1. **GPU**：π0.5 + Isaac 要约 16 GB 空闲，共享 5090 上常只有 9–14 GB；`gpu_slot.sh` 两个槽常被场景 / bmk6 的批跑占满，一个回合（约 11 分钟墙钟）前往往要排队几十分钟。成规模校准（§5 的矩阵）在工作站上跑不完，需要云端机器（8×PRO6000）装 geniesim4 镜像。
2. **零样本学习型基线没有区分度**：要有意义的学习型基线，必须先有 G2 / G1 在 kosmo 场景的示范数据 + 微调。示范数据的来源只能是参考解批量生成（依赖参考解在 5 个布局都稳定）。
3. **G2 版只有任务 1/2、各 1 个布局**；任务 3（推车装饮料）和 L1–L4 在 Genie Sim 里还没接。
4. **判定误报**：`blocked_by_robot`（见上，已在 `wip/door-swing` 修复，待合入）；kosmo_g1.yaml 的 `door_swing.front` 只对 L0 正确（bmk8 发现）。
5. OpenWAM 要云端 P110 起服务 + Mac 中转，本次没跑。


## 4. G1 路线：每个基线还缺什么

G1 接口（bmk5，`configs/g1_interface.yaml`）：头部 D435i RGB-D 640×480（腕部相机缺省关），观测 29 体关节 + 4 指关节绝对位置 + 底座位姿 / 速度 / IMU，动作是绝对关节目标块（≤50 行）+ 夹爪 0–1 + 行走命令 `base_vel`（vx −0.2–0.4、vy ±0.2、wz ±0.5）。任务 2/3 需要行走（固定基座够不到），任务 1 固定基座可做。

| 基线 | 需要什么 | 工作量 / 依赖 |
|---|---|---|
| 空操作 | `run_episode.py --policy none`，每任务每布局 1 回合，确认判定给失败且无误判（门没被碰开、物体没被碰倒） | 现在就能跑 |
| 脚本参考解 | bmk2 的 G1 版参考解（真值闭环：IK + 行走导航 `loco_nav_policy.py`）；用作上界和**时限校准**（示范时长 ×1.5–2 定时限） | bmk2；任务 2/3 依赖行走策略稳定 |
| π0.5 | ① 动作空间适配：G1 每臂 7 关节 + Dex1 夹爪，可直接用 pi05 的 14 维双臂槽位（每臂 7 = 6 槽 + 夹爪不够，需要用 pi05 的 32 维通用槽位，换 `pi05_base` 的自定义配置而不是 ALOHA 配置）；② 相机：头部 D435 → base_0_rgb，腕部两路需要开 `--cams` 才有；③ 归一化统计要从 G1 数据重算；④ 行走：π0.5 只出手臂，`base_vel` 要么由另一层导航给（分层基线），要么把 3 维 base_vel 加进动作向量一起微调；⑤ **微调数据**：零样本一定 0 分，要有意义需要 G1 在 kosmo 场景的示范——用 bmk2 参考解 + 布局随机化批量生成（每任务 ≥200 条，训练布局 L0–L2，留 L3/L4 测泛化） | 依赖 bmk2 参考解能稳定成功、录 RGB；微调在云端 8×PRO6000 |
| OpenWAM | 末端位姿动作：需要 G1 手臂 IK（`kosmo/g1_kin.py` 已有运动学）把 20 维末端目标转成关节；RoboTwin 世界系 → G1 pelvis 系的映射要重新标；同样只出手臂，行走要分层；同样需要 G1 示范数据微调 | 依赖 IK 适配器 + 示范数据 |
| Opus Agent（可选参照） | G1 版技能库（走到 / 抓 / 放 / 拉门），走 `run_episode.py` 的 obs/action 协议 | 依赖参考解里的技能原语 |

共同的适配层（建议放 `tools/g1/policy_adapters/`，等运行器稳定后写）：一个 websocket 服务把 g1-bmk 观测转成各模型的输入格式，把模型输出转成 g1-bmk 动作块，负责限幅、夹爪 0–1 换算、chunk 执行步数，以及记录每次推理（与 G2 的 `pi05_bridge.py` / `wam_bridge.py` 同构）。

## 5. 难度校准协议

目的：让每个任务 × 布局的难度落在“有区分度”的区间，不要全 0 也不要全满。

**矩阵**
- 策略：空操作（下界）、脚本参考解（上界）、至少 1 个学习型（π0.5 微调版为主，OpenWAM 为辅；零样本版只作地板参照）。
- 布局：每任务 L0–L4 全部 5 个。
- 种子：每格 ≥5 个种子（参考解 5、学习型 10，物体初始位姿 / 门初始角按 bmk3 的变体随机化）。成功率按 Wilson 95% 区间报，不只报点估计。
- 判定：bmk4 的任务卡判定（成功 + 违规 + 子任务进度），一律走 `BmkJudgeHook`，回合无效（仿真崩溃、服务断连）按 `bmk/validity.py` 重跑、不计入。

**目标区间**（每个任务 × 布局格）
- 参考解成功率 ≥ 90%：低于这个说明任务本身不可解或判定太严（先修任务 / 判定，再谈难度）。
- 空操作成功率 = 0%，且无违规误报：否则判定有漏洞。
- 学习型（微调后）成功率落在 **20%–70%**：
  - > 80%：这格太简单，加难度（换布局、加干扰物、目标位置更远或更窄、加子任务）。
  - < 10%（且参考解 ≥ 90%）：太难，先看失败标签定位是哪个子能力（够不着 / 抓不住 / 走不到），再降难度（初始姿态更近、放宽容差）或拆成子任务单独计分。
- 时限：参考解示范时长中位数 × 2，按子任务分段（`--timing chain`）。

**反馈到任务设计**
1. 每轮跑完出一张表：任务 × 布局 × 策略的成功率 + 失败标签分布 + 平均进度（子任务完成到第几步）。
2. 参考解失败的格 → 发给场景会话 / bmk2（可达性、物理问题）。
3. 空操作或明显错误行为被判成功 → 发给 bmk4（判定漏洞）。
4. 学习型越界的格 → 在本文件记下调整建议，经用户同意后由场景会话改布局（bmk3 变体）。
5. 调整后只重跑受影响的格，结果追加到同一张表，保留历史版本。

## 6. 文件

- `tools/kosmo/baseline_bench.sh`：G2 kosmo 任务上跑 π0.5 / mock 基线；拿 GPU 槽位、等显存、起停 π0.5 服务、每回合一行汇总到 `out/kosmo_baselines/results.jsonl`。
- `tools/kosmo/oracle_judged.py`：给 BMK2 参考解挂上 K0x 判定钩子（不改参考解文件），G1 链路验证用。
- `tools/kosmo/fail_policies.py`：故意失败的 G1 策略服务（hold / flail / done）。
- `tools/kosmo/val_p110.sh`：从 Mac 在 P110 上批跑参考解或运行器 + 失败策略，逐回合出 `result.json` + `metrics.json`。
- `tools/kosmo/val_summary.py`：把这些跑次汇总成 `episodes.jsonl` / `summary.json`（Wilson CI、按布局、检查点达成率、失败标签）。
- 依赖已有：`tools/agent_bench.sh`（BRIDGE=pi05）、`tools/pi05_bridge.py`、`tools/kosmo/ref_bench.sh`。
- 新仓库里没有 `.venv_agent`，本次建了指向旧仓库的软链接 `.venv_agent -> /home/yelin/codes/maxinsight_sim/.venv_agent`（未提交；`.gitignore` 的 `.venv_agent/` 匹配不到软链接，别 `git add -A`）。
