# BMK 三轨测评：代码说明

设计见报告《BMK 三轨测评设计》（Claude Docs）。原来的“大模型 + agent”测法（大模型逐步给末端位姿，Agent2Act motion 模式）拆成三条轨，共用同一套场景、布局、判定卡（`specs/tasks/K0x.yaml`）和报告框架，区别只在模型拿到的接口：

| 轨 | 接口 | 代码 | 启动 |
|---|---|---|---|
| A 技能轨（主榜） | 带参数、会失败的技能：`navigate_to`、`look_at`、`grasp`、`place`、`open_articulated`、`push_cart`、`release`、`retract` | `skills/`、`tools/skills/a2a_skill_serve.py` | `bash tools/tracks/run_track.sh A gemini` |
| B 原子控制轨 | 现有 motion 模式（末端位姿 + 夹爪 + 底盘位移），开局在操作位 | `tools/tracks/make_btrack.py`、`configs/tracks/btrack_g2m.json` | `bash tools/tracks/run_track.sh B gemini` |
| C 离线推理题 | 一张头部相机图 + 一个问题，答坐标 / 选项 | `bmk/offline_qa/` | `generate` → `run` → `score` |

## 1. A 技能轨

### 1.1 结构

- `skills/library.py`：技能库。每个技能是一个生成器：`obs = yield 动作块`，仿真执行完回来下一帧观测；正常结束返回细节，失败抛 `SkillFailure(原因, 说明)`。不依赖 Agent2Act 的类（离线测试用假仿真，`tests/test_skills.py`）。
- `skills/geometry.py`：图像点 + 深度 → base_link（Agent2Act 的头部 / 手腕相机标定 + 同一帧 RAW_UINT16 深度）、门面 RANSAC 拟合、夹爪姿态、四元数。
- `skills/instructions.py`：给模型的技能说明（接在 Agent2Act 的 BASE_INSTRUCTIONS 后面）和每次决策上下文里的 `skills` 段（各相机图像尺寸、本回合调用 / 失败次数、上一次结果）。
- `skills/oracle.py`：诊断层 D2 的真值替换（见 1.4）。
- `tools/skills/a2a_skill_serve.py`：启动器。照常起 genie_sim 自带的 Agent2Act（`scripts/serve_llm.py`），在进程里打补丁，genie_sim / Agent2Act 源码不改；先装导航补丁（`tools/nav/a2a_nav_serve.py`，`navigate_to` 原样复用），再装技能补丁。
- 回合脚本 `tools/kosmo/p110_a2a_episode.sh`：`TRACK=A` 时换启动器，打开真值文件（导航定位用）、`SKILL_LOG`、导航加速和宣布完成后不空转（同 `a2a_nav_episode.sh`）。批跑 `p110_a2a_batch.sh` / `bmk.sh` 透传 `TRACK`、`SKILL_GT`。

### 1.2 模型看到的接口

motion 决策里唯一的 waypoint 写成 `{"<技能>": {参数}}`。点的写法：`{"camera": "head" | "hand_left" | "hand_right", "pixel": [u, v]}`（模型看到的那张图上的像素，左上角原点；技能读同一帧深度反投影）或 `{"base": [x, y, z]}`（base_link，米）。

| 技能 | 参数 | 技能负责 | 失败原因 |
|---|---|---|---|
| `navigate_to` | 地名 / `[前, 左, 转角]` | 2.5D 地图 A*、避障、匀速走 | 无路、被挡、超时 |
| `look_at` | `point` 或 `yaw_deg` | 转腰 | `out_of_range` |
| `grasp` | `arm`、`point`、`approach`（top / front / 向量）、`fingers`、`finger_yaw_deg`、`insert_m` | 预抓取（张开）→ 直线贴近 → 合爪 → 抬起 | `ik_unreachable`、`blocked`、`closed_empty`、`slipped`、`no_depth` |
| `place` | `arm`、`point`、`release_height_m` | 抬高 → 移到上方 → 下放 → 松爪 → 抬手（下放被挡不松手） | `not_holding`、`ik_unreachable`、`blocked` |
| `open_articulated` | `arm`、`handle`、`direction`（left / right / up / down / pull）、`target_deg`、`pull_m` | 深度图拟合门面法向、沿铰链侧找门边估半径 → 抓把手 → 沿圆弧分步拉、每步按手实际位置修正半径 → 松手后退 | `closed_empty`、`slipped`、`blocked`、`no_progress`、`ik_unreachable` |
| `push_cart` | `goal` | 握着车把时底盘按定位闭环转向 / 直走 / 转到终点朝向 | `not_holding`、`blocked`、`slipped` |
| `release` / `retract` | `arm` | 松爪 / 空手收回安全姿态，拿着东西收到身前搬运位 | — |

原则（报告 A 轨 1–4）：参数由模型给，技能不读真值（定位例外：底盘世界位姿用钩子真值，同导航）；技能如实返回失败原因但不教模型怎么改；技能不判成功（`skill_finished` 只说 executed / failed，不报门角度）；技能集对所有模型相同，每次调用记进 `skill_log.jsonl`。

严格模式（缺省）：直接给 `left_pose` / `right_pose` / `waist_yaw` / `grippers` 的决策被拒（那是 B 轨）；`base_move` 缺省允许（`SKILL_ALLOW_BASE_MOVE=0` 关）。只带 `duration_s` 的 waypoint 是原地等。

执行细节：技能的第一块只是 2 步原地保持（Agent2Act runtime 会把规划出的第一块截到 `execute_steps`），之后由 step 补丁直接下发、不截断（同导航）。末端移动按 5 cm 一段拆成直线路点（关节空间插值时手会在半路下探，12-01 K01 L0 撞过台面）；局部逆解不收敛时用多初值重解、关节插值过去（同参考解 `orange_ik.py` 的做法）。技能执行期间不写 trace。

### 1.3 配置

- `configs/skills/g2crsb90d.json`：技能参数（夹爪中心偏移、开合值、合空阈值、跟踪容差、预抓取距离、门半径先验……），字段见 `SkillConfig`。
- `configs/agent2act/g2crsb90d_gemini4argon_skill.json`、`g2crsb90d_opus55_skill.json`：被测模型配置，和 motion 版一样，只关掉五候选（技能一次决策一个调用）。
- `configs/agent2act/g2crsb90d_skill_ref_k01.json`、`_k02.json`：技能参考解（脚本规划器，参数 `{"gt": true}` 取真值）。实施步骤 1 的通过标准：参数给真值时，参考解用这些技能完成 K01–K02 全部 5 个布局（`run_track.sh ref K01`）。

### 1.4 诊断层 D2（真值替换）

`SKILL_GT=<技能.参数>,…`（`skills/oracle.py`）：每个技能参数单独换成真值，和对照组比（Newcombe 95% 区间下界 > 0 判瓶颈，规则不变）。

| 开关 | 看什么是瓶颈 |
|---|---|
| `open_articulated.handle` | 指点 |
| `open_articulated.direction` | 判断铰接方向 |
| `navigate_to.goal` | 站位（对应 O2） |
| `grasp.point` / `place.point` | 抓取点 / 放置点 |
| `feedback` | 察觉失败：每次 `skill_finished` 附真值反馈（门角度、物体位置、夹爪接触） |

例：`SKILL_GT=open_articulated.direction bash tools/tracks/run_track.sh A gemini 1 'open_microwave_l[0-4]$'`。

## 2. B 原子控制轨

就是现有 motion 模式，范围缩小：`python3 tools/tracks/make_btrack.py` 生成 `configs/tracks/btrack_g2m.json`（开微波炉门、抓起橘子 × L0/L1，每条带 `atomic_checkpoint`）。回合脚本 `SWEEP_START_ALPHA=0` 把底座开局放到参考站位（`specs/diagnosis/reference/kosmo_g2m.json`）。原子成功 = 判定卡该检查点达成（K01 `door_60`，K02 `lifted`）。“放进车”“推车 1 m”两个原子任务等 K03 移动版参考解 5/5 后在 `make_btrack.py` 的 `ATOMIC` 里加。频率：新模型首测、季度复测。

## 3. C 离线推理题

- `python3 -m bmk.offline_qa.generate --runs <run 输出目录>… --out <题库目录>`：从参考解 / A 轨回合的头部录像 + 同一时刻 `states.jsonl` 出题（检查点前后 + 均匀取样）。题型：`point_handle`、`open_direction`、`door_angle_bin`、`door_open_60`（K01），`point_grasp`、`holding_object`、`object_on_target`（K02）。头部相机位姿取 `robot.head_cam` + `head_dir`（无横滚），内参取 G2 头部标定。宿主机上用 `$SIM/bin/geniesim-host-env.sh python3 -m …`（要 scipy 和 ffmpeg）。
- 题库：`bank.jsonl`（每题 id、图、问题、答案格式、标准答案）、`images/`、`meta.json`（版本、来源 run、题型计数）、`contact_sheet.html`（标准答案画在图上，人工抽查用；通过标准：抽查 30 题全对）。按 id 哈希 1/5 进 dev（调提示词只能用 dev），其余 eval。
- `python3 -m bmk.offline_qa.run --bank <题库> --model gemini|opus`：每题一张图 + 问题，要求只回 JSON。Gemini 走本机 19800 Vertex 代理，Opus 走 18995 内联桥。
- `python3 -m bmk.offline_qa.score <题库> <作答目录> --md out.md`：每题型准确率 + Wilson 95% 区间，指点题另报平均像素误差。
- 还没做：站位选择、计数（依赖 K03 和俯视渲染，v2）。

## 4. 汇总

`python3 tools/tracks/track_summary.py <run 输出目录>… --md summary.md [--json …] [--atomic configs/tracks/btrack_g2m.json]`：按轨 / 真值替换 / 任务分组的严格成功率 + Wilson 区间、检查点达成率、每种技能的调用次数 / 执行完成率 / 失败原因、墙钟、决策次数、每成功回合墙钟 / 模型调用次数；B 轨的原子成功率。主榜只用 A 轨；B、C 作为诊断单列，不和 A 混算。`tools/tracks/peek_run.py <run 目录>` 看一批跑到哪了。

## 5. 现状和待办（2026-12-01）

- 离线测试 `tests/test_skills.py` 全过（假仿真：抓取 / 合空 / 逆解失败 / 放置 / 搬运位 / 开门收敛 / 半径反馈修正 / 方向错失败 / 推车成功 / 被挡）。
- 仿真冒烟（mm-dev4b，技能参考解）：见文末记录。
- 待办：`push_cart` 和 K03 接入（报告实施步骤 4）；五层报告页面接三轨数据（步骤 5，`track_summary.py` 已出数据）；C 轨题库 v1 人工抽查 30 题；多模型对比（步骤 6）。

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
