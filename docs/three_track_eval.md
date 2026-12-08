# BMK 三轨测评：代码说明

设计见报告《BMK 三轨测评设计》（Claude Docs）。原来的“大模型 + agent”测法（大模型逐步给末端位姿，Agent2Act motion 模式）拆成三条轨，共用同一套场景、布局、判定卡（`specs/tasks/K0x.yaml`）和报告框架，区别只在模型拿到的接口：

| 轨 | 接口 | 代码 | 启动 |
|---|---|---|---|
| A 技能轨（主榜） | 原子操作（带参数、会失败）：`navigate_to`、`look_at`、`reach`、`approach`、`close_gripper`、`open_gripper`、`move_hand`、`rotate_wrist`、`pull_arc`、`shake`、`move_both_hands`、`retract`、`push_base`；任务 = 原子操作的组合，一次决策可给一串 | `skills/`、`tools/skills/a2a_skill_serve.py` | `bash tools/tracks/run_track.sh A gemini`（换清单：`A_MANIFEST=…`） |
| B 原子控制轨 | 现有 motion 模式（末端位姿 + 夹爪 + 底盘位移），开局在操作位 | `tools/tracks/make_btrack.py`、`configs/tracks/btrack_g2m.json` | `bash tools/tracks/run_track.sh B gemini` |
| C 离线推理题 | 一张头部相机图 + 一个问题，答坐标 / 选项 | `bmk/offline_qa/` | `generate` → `run` → `score` |

## 1. A 技能轨

### 1.1 结构

- `skills/atoms.py`：原子操作（2026-12-02 起技能 = 原子操作，任务 = 原子操作的组合）。每个原子操作是一个生成器：`obs = yield 动作块`，仿真执行完回来下一帧观测；正常结束返回 (细节, 观测)，失败抛 `SkillFailure(原因, 说明)`。`SequenceJob` 执行一次决策里的一串：决策时全部解析（用模型看到的那一帧），按顺序执行，哪一步失败就停。跨决策的记忆（这只手上次 reach 的目标点、看到的门面 / 门边）存在启动器里，底盘动过 5 cm / 3° 就作废。
- `skills/library.py`：共用部件：参数解析（像素 + 深度 → base_link）、末端直线移动、到位 / 夹爪检查、门面几何（深度图拟合、沿门面找门边）。
- `skills/planner.py`：手臂规划。`plan_poses` = 一串位姿的联合规划（MoveIt Task Constructor 式，K02 参考解的推广）：在最受约束的位姿（接触点）上多初值逆解，往前反解、往后正解，整串都满足约束（肘部朝外、关节余量）的分支里按离当前姿态的距离挑，再查“从当前姿态进入”途中不下探。
- `skills/geometry.py`：相机标定、深度、门面 RANSAC / 俯视直线拟合、夹爪姿态、四元数。
- `skills/instructions.py`：给模型的技能说明（接在 Agent2Act 的 BASE_INSTRUCTIONS 后面）和每次决策上下文里的 `skills` 段。
- `skills/oracle.py`：诊断层 D2 的真值替换（见 1.4）。
- `tools/skills/a2a_skill_serve.py`：启动器。照常起 genie_sim 自带的 Agent2Act（`scripts/serve_llm.py`），在进程里打补丁，genie_sim / Agent2Act 源码不改；先装导航补丁（`navigate_to` 原样复用），再装技能补丁。守底盘（每块带 POSE_DELTA 拉回决策时的位姿）、导航结束补一帧刷新观测、调用次数用完写 POLICY_DONE 结束回合都在这里。
- 回合脚本 `tools/kosmo/p110_a2a_episode.sh`：`TRACK=A` 时换启动器，打开真值文件（导航定位用）、`SKILL_LOG`、导航加速和宣布完成后不空转；导航地图 / 地名表按场景选（`mk_store*` → `sandbox_store`，其余 kosmo 茶水间）；`SKILL_MAX_CALLS` 缺省 30。
- 借鉴来源：genie_sim 自带的数据生成原语和 101 个任务脚本，对照见 `docs/genie_skill_reference.md`。
- 离线测试：`tests/test_skill_atoms.py`（原子操作的组合、失败停在第几步、跨决策记忆、联合规划）、`tests/test_skills.py`（几何、门面、规划器、守底盘）。

### 1.2 模型看到的接口

motion 决策的每个 waypoint 正好一个 `{"<原子操作>": {参数}}`；几个 waypoint = 一串，按顺序执行，第一个失败的就停，`skill_finished` 里给 `failed_step`（从 1 数）、原因、每一步做了什么。`navigate_to` 单独一次决策。点的写法：`{"camera": "head" | "hand_left" | "hand_right", "pixel": [u, v]}`（模型看到的那张图上的像素，左上角原点；技能读同一帧深度反投影）或 `{"base": [x, y, z]}`（base_link，米）。方向：up / down / forward / back / left / right（base_link）、advance / retreat（沿 / 逆夹爪接近方向）或向量。

| 原子操作 | 参数 | 做什么 | 失败原因 |
|---|---|---|---|
| `navigate_to` | 地名 / `[前, 左, 转角]` | 2.5D 地图 A*、避障、匀速走 | 无路、被挡、超时 |
| `look_at` | `point` 或 `yaw_deg` | 转腰 | `out_of_range` |
| `reach` | `arm`、`point`、`approach`（top / front / normal / 向量）、`fingers`、`finger_yaw_deg`、`standoff_m`（0.12）、`insert_m` | 手到目标点前方 standoff 处（空手时张开）；`normal` = 用深度估的面法向正对着进（门把手）；水平接近时记下门面和两侧门边 | `ik_unreachable`、`blocked`、`no_depth` |
| `approach` | `arm`、`distance_m`（缺省到 reach 的目标点） | 沿夹爪接近方向直线前进，最后接触是正常的 | `blocked` |
| `close_gripper` / `open_gripper` | `arm` | 合爪并保持 / 松手 | `closed_empty` |
| `move_hand` | `arm`、`direction`、`distance_m` | 直线移动（抬起、放低、退开、按压、推、拉抽屉） | `blocked`、`slipped` |
| `rotate_wrist` | `arm`、`angle_deg`、`axis` | 绕夹爪中心转（倒） | `slipped` |
| `pull_arc` | `arm`、`direction`（left / right / up / down）、`target_deg` | 握着把手沿圆弧拉开：半径先验 = reach 时找到的门边，边拉边按手的实际位置修正；到目标角度停，不松手 | `not_holding`、`slipped`、`blocked`、`no_progress`、`ik_unreachable` |
| `set_gripper` | `arm`、`closure`（0 全开 – 1 全合） | 夹爪开到指定程度（夹子、软东西） | — |
| `push_arc` | `arm`、`direction`（铰链侧）、`target_deg` | 不抓握，手贴着门面沿圆弧往离开机器人的方向推（关门 / 推开往外开的门）；和 `pull_arc` 共用圆弧和半径修正 | `blocked`、`no_progress`、`ik_unreachable` |
| `wipe` | `arm`、`size_m` [宽, 高]、`passes`、`press_m` | 以手当前位置为中心在面内来回擦，压进 press_m；面法向取这只手上次 reach 看到的面，没有就当水平台面 | `blocked`、`slipped` |
| `give` | `arm`、`point`（人手的位置）、`timeout_s` | 拿着东西伸过去（保持姿态），等对方拉（手被拉离 1.5 cm 或夹爪开合变化）再松手后退 | `not_taken`（还拿着）、`not_holding` |
| `set_posture` | `height`（low / normal / high）或 `height_delta_m`、`lean_deg` | G2 body 关节 1–3：关节 1 = −a、2 = 2a、3 = −a + 前倾，腰高约 0.144 + 0.74·cos a（低约 −12 cm，高约 +22 cm）；转腰 / 侧倾不变 | `out_of_range`、`blocked` |
| `insert` | `arm`、`point`（插入口）、`direction`（缺省向下）、`pre_m`（0.05）、`depth_m`（0.03） | 拿着东西保持当前姿态，先在插入口外 pre_m 对准，再沿插入方向慢速直线插到 depth_m（越过插入口的深度），不松手；同 genie `PlaceConfig.pre_insert_offset` 的做法 | `not_holding`、`blocked`（报 `inserted_m`）、`slipped`、`ik_unreachable` |
| `shake` | `arm`、`angle_deg`、`times`、`axis` | 握着东西来回摇 | `not_holding`、`slipped` |
| `move_both_hands` | `direction`、`distance_m` | 两只手握着同一件东西一起直线移动 | `not_holding`、`slipped` |
| `both_arms` | `left`、`right`：各一个原子操作（reach / approach / move_hand / rotate_wrist / 开合爪 / insert） | 两只手同时各做一个操作（genie `dual_act`）：各自规划、各自生成动作块，按步合成一块下发（启动器 `merge_arm_chunks`）；两臂之间不查碰撞 | 子操作的失败原因 + `arm`（哪只手） |
| `retract` | `arm` | 空手收回安全姿态，拿着东西收到身前搬运位 | `slipped` |
| `push_base` | `goal` | 握着车把时底盘按定位闭环转向 / 直走 / 转到终点朝向 | `not_holding`、`blocked`、`slipped` |

拿着东西做 `reach`（没给 approach / fingers / finger_yaw_deg）时**保持当前夹爪姿态**：东西不被转歪，竖直往下放，候选只绕竖直轴转（±90°，每 15°），`arm` 缺省是拿着东西的那只手（genie 放置时只调绕竖直轴的转角）。`pull_arc` 圆弧上个别点逆解不出时跳过往后试，连续 3 次才停（genie `max_consecutive_failures`），结果里报 `skipped_arc_points`。

常见组合：抓 = reach + approach + close_gripper + move_hand(up)；放 = reach(支撑面上的点，insert_m 为负、standoff 0.10) + approach + open_gripper + move_hand(up)；开门 = reach(把手，normal) + approach + close_gripper + pull_arc，再 open_gripper + move_hand(retreat) + retract。

**规划跨步骤一致**：reach 和紧跟其后同一只手的 approach / move_hand / rotate_wrist（中间可以夹这只手的开合爪）整串联合规划；整串解不通就一步都不执行（`failed_step` = 1）。reach 单独给时按“贴近 + 抬起 10 cm”预留可行性。模型一次给出整段，规划更可靠（技能说明里写明，所有模型相同）。

原则（报告 A 轨 1–4）：参数由模型给，技能不读真值（定位例外：底盘世界位姿用钩子真值，同导航）；技能如实返回失败原因但不教模型怎么改；技能不判成功（`skill_finished` 只说 executed / failed，不报门角度）；技能集对所有模型相同，每个原子操作记进 `skill_log.jsonl`（`finished` 一个操作一条，`sequence_finished` 一串一条）。

严格模式（缺省）：直接给 `left_pose` / `right_pose` / `waist_yaw` / `grippers` 的决策被拒（那是 B 轨）；`base_move` 缺省允许（`SKILL_ALLOW_BASE_MOVE=0` 关）。只带 `duration_s` 的 waypoint 是原地等。调用上限按决策数算（一串算一次，`SKILL_MAX_CALLS` 缺省 30），用完写 POLICY_DONE 结束回合（失败的技能不耗仿真时间，判定卡的 t_max 触发不了）。

执行细节：一串的第一块只是 2 步原地保持（Agent2Act runtime 会把规划出的第一块截到 `execute_steps`），之后由 step 补丁直接下发、不截断（同导航）。没有规划器时（离线测试）末端按 5 cm 一段拆成直线路点。技能执行期间不写 trace。

### 1.3 配置

- `configs/skills/g2crsb90d.json`：技能参数（夹爪中心偏移、开合值、合空阈值、跟踪容差、预抓取距离、门半径先验……），字段见 `SkillConfig`。
- `configs/agent2act/g2crsb90d_gemini4argon_skill.json`、`g2crsb90d_opus55_skill.json`：被测模型配置，和 motion 版一样，只关掉五候选（技能一次决策一个调用）。
- `configs/agent2act/g2crsb90d_skill_ref_k01.json`、`_k02.json`：技能参考解（脚本规划器，原子操作串，reach / pull_arc 的参数 `{"gt": true}` 取真值）。只用来查技能代码，不是评测必经步骤。实施步骤 1 的通过标准：参数给真值时，参考解用这些技能完成 K01–K02 全部 5 个布局（`run_track.sh ref K01`）。

### 1.4 诊断层 D2（真值替换）

`SKILL_GT=<技能.参数>,…`（`skills/oracle.py`）：每个技能参数单独换成真值，和对照组比（Newcombe 95% 区间下界 > 0 判瓶颈，规则不变）。

| 开关 | 看什么是瓶颈 |
|---|---|
| `reach.point` | 指点（把手 / 抓取点 / 放置点） |
| `reach.approach` | 接近方向 |
| `pull_arc.direction` | 判断铰接方向 |
| `navigate_to.goal` | 站位（对应 O2） |
| `feedback` | 察觉失败：每次 `skill_finished` 附真值反馈（门角度、物体位置、夹爪接触） |

例：`SKILL_GT=pull_arc.direction bash tools/tracks/run_track.sh A gemini 1 'open_microwave_l[0-4]$'`。

### 1.5 保证测得出差异：四条规则 + 三项准入检查

借鉴 genie_sim 的原语时（`docs/genie_skill_reference.md`），执行部分照搬，目标全部换成模型给的参数。四条规则写进代码：

| 规则 | 怎么保证 |
|---|---|
| 1. 技能内部不能调任何真值接口（物体位姿 / 尺寸、抓取标注、关节信息、判定状态） | `skills/truth_guard.py`：技能解析参数和执行期间（启动器 `with truth_guard.active()`）一旦读真值文件（`states.jsonl`、`result.json`、`BMK_TARGET_FILE`、BMK 清单、资产交互 / 抓取标注）或调真值提供器（`skills/oracle.py`）就抛 `TruthAccessError`；唯一例外是导航定位读底盘位姿（同导航）。静态检查：技能代码里不能出现 `get_object_pose` 等 genie 真值接口名（`tests/test_skill_atoms.py`）。诊断层 D2 的真值替换在技能开始之前做，替换了什么记进日志 |
| 2. 候选展开只在模型给的点附近 | `reach` 先试模型给的点本身 × 绕接近方向的转角（从上往下、没给两指朝向：0–165° 每 15°；其余 ±30°），都解不出才试点附近 ±1、±2 cm（`SkillConfig.cand_*`）。范围写进技能说明，所有模型相同；实际用了哪个偏移 / 转角记进结果（`plan.candidate_offset_cm`、`candidate_rotation_deg`） |
| 3. 失败只说是什么失败，不说该怎么改 | 失败信息只有原因和发生了什么（差多少厘米、第几步）；技能说明里也不写“站近一点”“方向反了”这类建议 |
| 4. 技能不判任务成功 | 只说动作做完了；`pull_arc` 估的手转过的角度只进日志（`trace`），给模型的 `skill_finished` 里去掉 |

每加一个技能（或一类任务），三项检查都通过才进 A 轨：

| 检查 | 做法 | 通过标准 |
|---|---|---|
| 1. 上限 | 参数全给真值跑参考解：`run_track.sh ref K01` | 5 个布局全部成功（技能本身够用，失败不会怪到技能头上） |
| 2. 敏感性 | 真值参数加噪声：`run_track.sh sens K02 reach.point=0.01`、`=0.03`、`=0.05`，`sens K01 pull_arc.direction=flip`（`SKILL_GT_NOISE`，点往垂直接近方向的随机方向偏；同一任务种子固定） | 成功率随噪声明显下降；偏 5 cm、方向反过来必须失败。偏 5 cm 还能成功 = 技能替模型修正太多，缩小候选展开范围 |
| 3. 区分度 | 两三个模型各跑 K01 × 5 布局 × 3 次：`run_track.sh A gemini 3 'open_microwave_l[0-4]$'`、`… A opus 3 …` | 成功率不全 0%、也不全 100%，模型之间有差距 |

汇总：`tools/tracks/track_summary.py` 按轨道标签分组（回合目录的 `track` 文件：`A <真值替换|-> [ref] [noise=…]`），参考解、各噪声档、各模型分开出成功率和 Wilson 区间。

### 1.6 模型榜单指标：得分、成功率、步数、token、用时

大模型 + agent 的评测不只看成功率，`tools/tracks/track_summary.py` 的模型榜单（Markdown 第一张表，JSON 的 `leaderboard`）每组（轨、标签、模型）给出：

| 指标 | 口径 | 来源 |
|---|---|---|
| 得分 | 检查点进度均值 × 100（判定卡的分步进度，没做完也有部分分） | `hook/*/result.json` 的 `progress` |
| 成功率 | 严格成功 / 回合，加 Wilson 95% 区间 | 判定卡 |
| 步数 | 每回合模型决策次数（均值，另给中位）；失败的模型调用另计 | `agent2act.jsonl` |
| 输入 / 输出 token | 每回合合计的均值；输出含思考 token（另列其中思考部分），Anthropic 的输入含缓存读写 | `llm_usage.jsonl` |
| 用时 | 每回合墙钟均值；另给其中模型调用的时间（分开“模型慢”和“仿真慢”） | `start_epoch` / `end_epoch`、`llm_usage.jsonl` |
| 每成功成本 | 每个成功回合的 token 和用时 | 同上 |

每组按成功率排，同分按得分。A、B 轨分开排；参考解、真值替换、敏感性噪声各自成组。

token 怎么来：`tools/tracks/llm_usage.py` 在进程里包一层 Agent2Act 的 `ResponsesPlanner._send_http`（所有规划器的父类），每次模型调用写一行 `llm_usage.jsonl`：Gemini 的 `usageMetadata`、Anthropic / OpenAI 的 `usage` 都认（Agent2Act 自己的日志只认后两种）。回合脚本把所有 Agent2Act 启动经 `tools/tracks/a2a_usage_serve.py` 包一层（A、B 轨和 D2 都有）。2026-12-02 20:14 之前起的回合没有这个文件：`--proxy-log <Gemini 代理的 bridge_calls.jsonl>` 按每次调用的结束时刻和用时跟代理日志一一对上补 token（`token_source = proxy_match`）。

### 1.7 cuRobo 避障进入（`SKILL_CUROBO=1`，12-03）

- 分工：模型给点和原子操作序列；我们的联合规划（`skills/planner.py`）定候选姿态和贴近目标的跟随段；cuRobo（NVlabs/curobo v2，Apache-2.0，`skills/curobo_planner.py`）只接 reach 的“从当前姿态进到第一个位姿”这一段，关节空间到关节空间、避开障碍。不替模型选点、不扩大候选，规则 2 不变。
- 障碍只来自头部深度：每次 reach 用这一帧深度建 TSDF → 抽三角网格 → `update_world`；机器人自己的手臂用 cuRobo RobotSegmenter 按当前关节去掉；模型给的点、预抓取点附近 ±6 cm 清空（要碰的东西本身不算障碍），拿着东西时手边也清空。不读场景 USD、不读真值（规则 1）。
- cuRobo 失败（目标姿态在深度障碍里、找不到路）就退回自己的进入方式（关节插值 / 先抬手），reach 结果里 `plan.entry_planner` = `curobo` / `own_fallback`，`plan.curobo` 记调用次数、成功次数、用时；技能日志 `curobo_scene` 记深度像素、去掉的机器人像素、网格顶点数。
- 轨道标签加 `curobo`（如 `A - ref curobo`），和不开 cuRobo 的结果分组对比。
- 环境坑：torch（Isaac 自带）和 warp 各 dlopen 一份 libcuda（镜像 rootfs 一份、`/usr/lib` 一份），同进程两份驱动 → warp `CUDA error 304`；回合脚本给技能服务 `LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libcuda.so.1`、`CUDA_VISIBLE_DEVICES=本回合的卡`。ESDF 体素障碍（`Scene(voxel=…)`）实测不生效（IK 目标放进墙里照样成功），改用网格。
- 自检：`tools/skills/curobo_probe.py`（空场景 / 方块，单次规划约 0.8 s）、`tools/skills/curobo_depth_check.py`（合成深度一堵矮墙：不给深度直线穿墙，给深度翻过墙顶，规划约 2.4 s，建场景约 0.1 s）。cuRobo 的 `gripper_*_center_link` 比我们的 TCP 沿工具轴远 4.4 cm，只做关节到关节规划所以不受影响。
- 躯干碰撞球：genie 的 G2 配置躯干只有 2 个 r=0.079 的球（真实躯干宽 33 cm、深 35 cm），手臂转过来会刮躯干；`configs/curobo/g2_crsb90d_torso_spheres.json` 是按仿真机器人 `robot_fix.usda` 躯干凸包拟合的 16 个球，缺省替换（`CUROBO_TORSO_SPHERES=none` 关掉）。
- 离线回放：`SKILL_CUROBO_DUMP=1` 把每次 reach 的 cuRobo 输入（深度、内外参、关节、目标）存到回合目录 `curobo_dump/`，`tools/skills/curobo_replay.py` / `curobo_torso_check.py` 不起仿真复现。

**安装（新机器）**：mm-dev4 / mm-dev4b 已装在共享盘 `$SIM/opt/curobo_py312`，直接用。别的机器在跑仿真的宿主机环境里：

```bash
source $SIM/bin/geniesim-host-env.rc        # 和技能服务同一个 python3.12，要有 Isaac 自带的 torch / warp
bash tools/skills/install_curobo.sh [安装目录，缺省 $SIM/opt/curobo_py312]
```

脚本做的事：克隆 NVlabs/curobo 并检出 3fd54dc；构建用 setuptools_scm 8.x（10 需要 vcs_versioning）；`pip --target` 装进单独目录（不动镜像 site-packages），依赖 `cuda-core==0.7.0`（和 Isaac 自带的 cuda-bindings 12.9 兼容）、cuda-pathfinder、numpy-quaternion、yourdfpy；不需要 nvcc（核函数走 warp / NVRTC）。最后自检：导入 + 在 GPU 上建 G2 规划器、空场景规划一次（约 0.5 s；“with blocker” 那一项目标在方块里，失败是对的）。装在别处时给回合设 `CUROBO_DIR=<安装目录>`。用的时候回合脚本加 `SKILL_CUROBO=1`（自动给技能服务加 `LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libcuda.so.1` 和本回合的卡）。

## 2. B 原子控制轨

就是现有 motion 模式，范围缩小：`python3 tools/tracks/make_btrack.py` 生成 `configs/tracks/btrack_g2m.json`（开微波炉门、抓起橘子 × L0/L1，每条带 `atomic_checkpoint`）。回合脚本 `SWEEP_START_ALPHA=0` 把底座开局放到参考站位（`specs/diagnosis/reference/kosmo_g2m.json`）。原子成功 = 判定卡该检查点达成（K01 `door_60`，K02 `lifted`）。“放进车”“推车 1 m”两个原子任务等 K03 移动版参考解 5/5 后在 `make_btrack.py` 的 `ATOMIC` 里加。频率：新模型首测、季度复测。

## 3. C 离线推理题

- `python3 -m bmk.offline_qa.generate --runs <run 输出目录>… --out <题库目录>`：从参考解 / A 轨回合的头部录像 + 同一时刻 `states.jsonl` 出题（检查点前后 + 均匀取样）。题型：`point_handle`、`open_direction`、`door_angle_bin`、`door_open_60`（K01），`point_grasp`、`holding_object`、`object_on_target`（K02）。头部相机位姿取 `robot.head_cam` + `head_dir`（无横滚），内参取 G2 头部标定。宿主机上用 `$SIM/bin/geniesim-host-env.sh python3 -m …`（要 scipy 和 ffmpeg）。
- 题库：`bank.jsonl`（每题 id、图、问题、答案格式、标准答案）、`images/`、`meta.json`（版本、来源 run、题型计数）、`contact_sheet.html`（标准答案画在图上，人工抽查用；通过标准：抽查 30 题全对）。按 id 哈希 1/5 进 dev（调提示词只能用 dev），其余 eval。
- `python3 -m bmk.offline_qa.run --bank <题库> --model gemini|opus`：每题一张图 + 问题，要求只回 JSON。Gemini 走本机 19800 Vertex 代理，Opus 走 18995 内联桥。
- `python3 -m bmk.offline_qa.score <题库> <作答目录> --md out.md`：每题型准确率 + Wilson 95% 区间，指点题另报平均像素误差。
- 还没做：站位选择、计数（依赖 K03 和俯视渲染，v2）。
- 2026-12-07 九类 27 个 BMK（generative-sim-bmk 评测包，`configs/bmkgen/*`）：除通用题型（`generic.py`：point_object / holding_object / object_lifted / object_upright）外，按回合自己的判定卡出题（`checkpoints.py`），不为每个任务手写：
  - `checkpoint_state`：“此刻 <检查点描述> 成立吗”。描述由检查点谓词自动生成（holding、lifted、displaced、tilted、on_polygon、near_polygon、near_point、in_local_box、centered、joint_ge/le、fluid_ge/le、coverage_le 毛巾信号、robot_near、facing、robot_in_polygons），题干前附任务指令。真值 = 离线重放判定卡（`make_judge` + states.jsonl，与在线判定同一套谓词）。
  - `joint_bin`：同一关节在卡里有 ≥ 2 个阈值就出分档题（开冰箱 / 微波炉 20·45·60°，抽屉 5·10·15 cm，拧瓶盖 30·180°，拧螺丝 90·720°，开罐 20·150°）。
  - `nav_distance_bin`：导航卡（robot_near / facing / robot_in_polygons）问机器人离目标物 < 1 / 1–2 / 2–4 / > 4 m（边界 ±0.15 m 不出）。
  - 边界不出题：带数值阈值的谓词各算收紧版 / 放宽版（门 ±10%（至少 3°）、抽屉 ±1 cm、抬起 ±1.5 cm、局部盒 ±1 cm、液体比例 ×1.5 / ×0.5、毛巾比例 ×0.7 / ×1.3 …，`not` 里互换），收紧版成立才 yes、放宽版不成立才 no；另要求前后 0.6 s 内标签不变（夹持、接触这类没数值的靠这一条）。作答类（answered）、引用别的检查点（step_ok）、看历史（ever）、单帧看不出的（robot_still）不出题。
  - 只问看得见的：涉及的物体在 visible 列表里、中心投影在画面内、不被叠加层挡住。顶部指令字幕条高度按指令文字用 genie_sim 录像同一算法算（`generic.overlay_top_px`，三行指令约 97 像素，原来写死 75 只够两行），右下角 “Episode” 标签也排除。毛巾是布料、不在 visible 列表里，coverage / fluid 类检查点只要求物体和容器投影在画面里。
  - 12-07 抽查修的两个标签错：object_upright 原来按“相对开局姿态”判，开局就躺着的可乐（导航 BMK）被标成“立着”→ 只问开局包围盒明显竖长（高 ≥ 1.3 × 水平最长边）的物体；物体在字幕条后面也出题 → 加遮挡判断。
  - 录像仍是带字幕的评测视频（genie_sim `local_recorder` 一律叠字幕和 Episode 标签，没有原始头部画面）。

## 4. 汇总

`python3 tools/tracks/track_summary.py <run 输出目录>… --md summary.md [--json …] [--atomic configs/tracks/btrack_g2m.json]`：按轨 / 真值替换 / 任务分组的严格成功率 + Wilson 区间、检查点达成率、每种技能的调用次数 / 执行完成率 / 失败原因、墙钟、决策次数、每成功回合墙钟 / 模型调用次数；B 轨的原子成功率。主榜只用 A 轨；B、C 作为诊断单列，不和 A 混算。`tools/tracks/peek_run.py <run 目录>` 看一批跑到哪了。

## 5. 现状和待办（2026-12-01）

- 离线测试 `tests/test_skills.py` 全过（假仿真：抓取 / 合空 / 逆解失败 / 放置 / 搬运位 / 开门收敛 / 半径反馈修正 / 方向错失败 / 推车成功 / 被挡）。
- 仿真冒烟（mm-dev4b，技能参考解）：见文末记录。
- 48 个原子操作卡（`specs/atoms/`）和技能的对应（12-02）：37 个能用现有技能组合；GRASP.CLUTTER / CONSTRAINED 等 cuRobo，DEF.* 仿真跑不了（libuipc），NAV.TERRAIN 待测；为 NAV.POSTURE、DEX.TOOL、ART.HINGE.CLOSE、DEX.WIPE、HRI.GIVE 补了 set_posture、set_gripper、push_arc、wipe、give。
- 待办：`push_base` 和 K03 接入（报告实施步骤 4）；原子操作在仿真里用参考解 + 模型各跑一批（2026-12-02 重构后还没跑）；五层报告页面接三轨数据（步骤 5，`track_summary.py` 已出数据）；C 轨题库 v1 人工抽查 30 题；多模型对比（步骤 6）。

### 仿真冒烟记录（2026-12-01，mm-dev4b，技能参考解 = 脚本规划器 + 真值参数）

| 轮 | 改动 | K01 开微波炉 | K02 橘子 |
|---|---|---|---|
| 1 | — | 0/5：预抓取差 9–12 cm / 13–18° | 0/5：预抓取逆解不收敛 |
| 2 | 末端直线分段、多初值逆解 | 0/5：同上 | 0/5 |
| 调试 | 记下指令 / 实际关节 | 肩部 2 号关节指令 -2.056（贴限位 -2.059），实际停在 -1.78：肘部内收顶到躯干 | |
| 3 | 2 号关节离限位留 0.25 rad、门面拟合排除玻璃窗透过去的深度、贴把手放宽到 6 cm、真值抓取加两指方向 | **3/5**（L1、L3、L4，单回合墙钟 ~12 min）；L0 预抓取差 27 cm、L2 把手点 0.92 m 够不着 | 0/5：抓取路径偏 40–57 cm；L2 开局导航收手时摔倒 |

未解决：K01 L0 / L2（门面法向估计在不同布局间波动；L2 站位离把手太远）；K02 从开局 / 收手姿态到“手指朝下”抓取的关节路径（参考解 `orange_ik.py` 用多初值 + 肘部朝外约束 + 预先解好整条关节轨迹）；K02 L2 开局摔倒。

#### 第 4–12 轮（2026-12-01 晚，照参考解改抓取规划后）

| 轮 | 改动 | K01 | K02 |
|---|---|---|---|
| 4 | `skills/planner.py`：多初值逆解 + 肘部朝外（≥ 17 cm）+ 关节限位余量，预解整条关节轨迹（同 `orange_ik.py`） | 0/5（波动） | 0/5：从导航收手姿态关节插值进入时手掠过台面高度撞台面，底盘被推偏 9° |
| 5–7 | 进入前在预抓取上方加过渡点、关节插值途中查手的高度（下探就先竖直抬手）；K02 参考解开局不导航（开局就在抓取站位，同参考解）、先等一拍让钩子写出真值；真值抓取高度按参考解 `plan.orange_z` | — | 手正对橘子、指尖碰到橘子和台面 |
| 8 | 贴上物体 / 把手允许差 7 cm（接触是正常的） | — | 抓住、抬起（被我停批次时连带停了） |
| 9 | **导航结束后补一帧刷新观测**：导航加速时导航期间仿真不渲染，结束导航那一帧是旧图，把手真值点投到图中央读出 2.04 m 的地面；补上后深度对得上、门法向误差 0.3–2° | 3/5 | — |
| 10–12 | 竖直门面俯视直线拟合 + 门边找半径（0.31–0.32 m，真值 0.327）；肩关节余量 0.15；合爪后保持 1 s、慢抬；下放碰到台面允许 7 cm 后松手 | **3/5**（L1、L2、L3，~10 min/回合） | **1/5**（L0 抓→抬→搬→放全过，~15 min） |

剩下的（都已定位）：K01 L0/L4 预抓取差 17–26 cm（规划器在肘部 ≥ 8 cm 时仍无解，退回的末端直线移动被挡）；K02 L1/L4 抬起时橘子滑脱（两轮都复现）；K02 L2 开局摔倒（出生位姿 yaw 就有 -8°，布局问题，参考解批次里也摔过）；K02 L3 去桌子导航被挡（导航地图过道问题，见 docs/navigation.md）。
导航补的那一帧对模型同样要紧：A 轨模型导航后看到的也是旧图（`tools/nav/a2a_nav_serve.py` 本身没改，补丁在技能启动器里）。
