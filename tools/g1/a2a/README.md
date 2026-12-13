# G1 测评：并进统一流程（2026-12-09）

宇树 G1（29 自由度 + Dex1，GEAR-SONIC 行走）和智元 G2 现在走同一套入口：

```bash
# 装评测包（generative-sim-bmk 导出的 G1 包，format bmkgen-eval-g1/1）
BMK_SITE=mm-dev4 bash tools/bmk.sh install-bmk <G1 评测包.tar.gz>
# 起一批（清单条目 platform 是 g1_* 或任务名 g1a2a_* 时自动认成 G1；也可显式 ROBOT=g1）
BMK_SITE=mm-dev4 MANIFEST=configs/bmkgen/<G1 项目>/manifest.json bash tools/bmk.sh run "<截止>" "<任务过滤正则>"
# 别的机器加入同一批 / 重出报告：和 G2 相同
BMK_SITE=mm-dev4b bash tools/bmk.sh join <run_id>
BMK_SITE=mm-dev4 bash tools/bmk.sh report <run_id> <run_id>
```

A 轨（技能轨，2026-12-13 起）：加 `TRACK=A`，模型只能调原子技能和导航技能，技能代码是和 G2 同一份（子模块 `g2_agent`），
按 `SKILL_ROBOT=g1_dex1` 取 G1 的参数（`g2_agent/skills/robot.py`、`configs/skills/g1_dex1.json`）：

```bash
BMK_SITE=mm-dev4 TRACK=A MANIFEST=configs/bmkgen/<G1 项目>/manifest.json bash tools/bmk.sh run "<截止>" "<过滤>"
```

茶水间开微波炉（K01，固定底座 + BMK2 参考解站位）：`MANIFEST=configs/kosmo_g1/a2a_manifest.json ROBOT=g1 bash tools/bmk.sh run …`。

## A 轨在 G1 上和 G2 的差别

技能、规则、技能日志、用量统计、报告都共用 G2 那套；按机型分开的只有这几处（`g2_agent/skills/robot.py`）：

| 项 | G2 | G1 |
|---|---|---|
| 技能参数 | `configs/skills/g2crsb90d.json` | `configs/skills/g1_dex1.json`（Dex1 夹爪 0 全开 / 1 全合、夹爪中心 = `{side}_ee_link` +z 0.12 m、收回姿态 = SONIC 缺省臂姿、base_link = 骨盆） |
| 技能执行时的底盘 | 每块带 POSE_DELTA 把底盘拉回原位 | 不发（到桥那边会变成 base_goal、机器人迈步），站稳交给 GEAR-SONIC |
| `navigate_to` | 自带 2.5D 栅格 A* + 分步 POSE_DELTA | 把目标交给运行器自己的导航（`navigation/legged.py`：每跳一个 POSE_DELTA，桥转成 base_goal / nav_goal，运行器闭环绕障）；回合开头还没有位姿文件时，相对目标开环发一跳 |
| `base_move` 单步上限 | 0.3 m（轮式限速保护） | 1.5 m（运行器闭环限速绕障） |
| 相机标定 | Agent2Act 配置里的静态标定 | 每帧观测里的内外参（桥随图像给） |
| 没有的技能 | — | `set_posture`（没有升降）、`push_base`（不推车）：说明和 `skills.available` 里都去掉 |
| 真值 / 定位文件 | `base_link` + `gripper_*_center_link` | 骨盆 + `{side}_hand_base_link` 沿手指方向 0.12 m（`bmk/adapters/isaac_g1.py` 的 `target_base_link` / `target_gripper_centers`） |
| cuRobo 避障进入段 | 可开（G2 躯干碰撞球） | 不支持（没有 G1 的碰撞球配置） |

模型宣布完成 / 放弃（或技能调用次数用完）后，G1 运行器再等 `BMK_POLICY_DONE_GRACE_S`（缺省 5）仿真秒判定，
没判成功就结束回合（`policy_complete_unverified` / `policy_abandon`），不空转到 t_max —— 和 G2 同一口径。

## 结构

| 环节 | 文件 | G1 特有 |
|---|---|---|
| 入口 | `tools/bmk.sh run / join / report` | 无 |
| 批跑调度 | `tools/kosmo/p110_a2a_batch.sh` | 本体检测（ROBOT）；Agent2Act 配置用 Agent2FootAct 模板（缺省 `g1_dex1_gemini_argon.json`）；端口对只从 18979–18988 里取（`G1_PORTS`，最多 5 个回合同时跑）；每回合墙钟上限缺省 60 分钟 |
| 回合 | `tools/g1/a2a/batch_episode.sh` → `tools/g1/a2a/episode.sh` | 按清单条目给场景、契约、时限、开局；跟进回合的后缀（`__ISO_` / `__ROB_` / `__LNG_`）、D3 开局插值、扰动开局（BMK_ROBOT_START）、指令替换（BMK_INSTRUCTION）、钩子环境变量 |
| 仿真 | `tools/g1/run_episode.py`（Agent2FootAct 桥 + GEAR-SONIC + Dex1） | 判定钩子和 G2 同一个 BmkJudgeHook |
| 跟进 | `tools/kosmo/diag_followup.sh / .py`、`robust_followup.py`、C 轨 | 见下表 |
| 报告 | `tools/kosmo/bmk_report.py` → 五层报告 | 全长视频用 `tools/g1/a2a/g1_clips.py --no-pick`（第三人称 + 头部），封面写 G1 本体、运控、Agent2FootAct |

## 默认跟进在 G1 上

| 跟进 | G1 | 说明 |
|---|---|---|
| 子任务隔离 | 做不了 | G1 运行器不存档（`run_episode.py` 的 BMK_SNAPSHOT=0，存档 / 恢复走 Genie Sim 的机器人接口）；报告 Subtask 页写明原因 |
| D2 O2 / O3 | A 轨能做 | 是 A 轨技能参数（navigate_to / reach）的真值替换：`TRACK=A` 时照做（12-13 验证批次跑了 gt_nav、gt_reach）；跑 motion 模式时没有可替换的技能参数，报告写明 |
| D3 难度扫描 | 能做 | 开局在清单站位（`stances` 或 `goal_stance`）和原始开局之间插值（`SWEEP_START_ALPHA`） |
| 扰动集 / 难例集 | 能做 | 同一个钩子适配器（`bmk/adapters/geniesim_robust.py`，G1 的 `env.api_core` 有同样的接口）；指令改写经 BMK_INSTRUCTION |
| C 轨 | 能做 | 出题器认 G1 回合：录像 `video/head.mp4`、帧时间 `video/frames.json`、头部 D435i 内参（`configs/g1_interface.yaml`），录像不带字幕条 |
| 语言变体 | 能做 | 回合名后缀 `__LNG_`、指令替换 BMK_INSTRUCTION |

G1 上还没实跑过的：扰动集 / 难例集（验证批次是关掉的）。C 轨在 G1 上常常出 0 道题：头部 D435i 向下倾约 40°，
走动时画面里多半只有地面。

## 旧脚本

- `devbox_batch.sh`：薄封装，把 `"<任务>:<布局>:<名字> …"` 换成 bmk.sh run 的过滤正则。
- `devbox_launch.sh`、`p110_launch.sh`、`p110_batch.sh`、`p110_report.sh`：删了（bmk.sh 的站点配置覆盖 mm-dev4 / P110，报告由批跑自动出）。
- `ws_episode.sh`（工作站容器里单跑一个回合，调试用）、`episode.sh`、`fetch_agent2footact.sh`、`g1_clips.py`、`g1_a2a_bridge.py` 保留。
- Agent2FootAct 的提交钉在 `AGENT2FOOTACT_COMMIT`；跑之前在代码目录里 `bash tools/g1/a2a/fetch_agent2footact.sh`（`bmk.sh run` 的代码快照会带上 `third_party/Agent2FootAct`）。
