# kosmo BMK 测评报告模板

> 维护：BMK 8（文档）。本模板说明一次 kosmo BMK 测评要产出什么，并给出一份**填了占位数字**的示例（§5）。
> 字段对齐本仓库测评框架在 a9fc3d0 时的输出：`bmk/adapters/geniesim_hook.py`（`result.json`）、`bmk/composite.py: CompositeJudge.result()`（判定记录）、`tools/g1/run_episode.py`（`runner` 字段）、`bmk/scoring.py: task_report()`（汇总）、`bmk/capability.py`（能力雷达）、`bmk/stages.py`（失败阶段）。
> 写着“**kosmo 新增**”的字段是框架里还没有的，需要汇总脚本补；判定卡和时限定下来后由 bmk4 / bmk7 核对（见 [STATUS.md](STATUS.md)）。

## 1. 一次测评的输出目录

```
out/kosmo_bmk/<run_id>/                       # run_id = <日期>-<被测模型>-<split>，例如 20261201-pi05-test
  run_meta.json                                # 被测模型、代码 commit、资产版本、容器镜像、判定卡版本、种子列表（kosmo 新增）
  episodes.jsonl                               # 每回合一行，§2
  summary.json                                 # 汇总，§3（scoring.task_report 的输出 + kosmo 分组）
  capability.json / capability.svg             # 能力分与雷达图（python -m bmk.capability）
  stages.json                                  # 失败阶段分布（python -m bmk.stages）
  report.md                                    # 人读报告，按 §5 的结构
  episodes/<task>_<layout>_s<seed>/            # 单回合目录 = 运行器原样输出
    result.json                                # 钩子写出的完整记录（判定、诊断、有效性、runner 元数据）
    states.jsonl  meta.json  snapshots.jsonl   # 每帧状态、跟踪物体、存档
    frames.json                                # 录像帧 ↔ 仿真时间
  videos/<task>_<layout>_s<seed>.mp4           # 第三人称 + 头部相机；可选 eval.mp4（tools/eval_video.py，带判定面板）
```

## 2. 每回合记录（`episodes.jsonl` 一行）

由单回合 `result.json` 摘出来，再加 kosmo 的索引字段。

| 字段 | 来源 | 含义 |
|---|---|---|
| `task` | kosmo 新增（= `runner.task`） | `open_microwave` / `move_thermos_to_table` / `cart_drinks_to_cart` |
| `layout` | kosmo 新增（= `runner.level`） | `L0`–`L4` |
| `variant`、`seed`、`split` | kosmo 新增，**TBD（bmk3-variants）** | 布局内扰动编号、随机种子、`train` / `val` / `test` |
| `instruction` | 任务文件 customData（变体时取实际下发的那句） | |
| `valid` | `result.json.valid` + `bmk/validity.py` | 无效回合（仿真崩溃、初始化没摆好）不计分，自动重跑 |
| `id`、`spec_version` | 判定记录 | 判定卡 id 与版本，**TBD（bmk4-judge）** |
| `success` | 判定记录 | 严格成功（达成并保持够） |
| `end_reason` | 判定记录 | `success` / `timeout` / `episode_ended` / `violation:<名>` / `fail:<名>` |
| `progress`、`safe_progress` | 判定记录 | 进度分 = 达成的必需检查点 / 必需检查点数；有安全事件时 safe_progress = 0 |
| `goal_first_t`、`end_t` | 判定记录 | 首次达成目标的时刻、回合结束时刻（仿真 s） |
| `steps_used`、`t_max_steps` | 判定记录 | 用掉的控制步数 / 时限步数（时限按控制步数计，推理时间不占时限） |
| `checkpoints[]` | 判定记录 | 每个检查点：`id`、`atom`、`required`、`achieved_t`、`ok_at_end`、`lost`、`recovered` → 子任务分 |
| `first_failed_step`、`first_failed_atom` | 判定记录 | 第一个没达成的检查点 |
| `failure_tags[]`、`step_failure_tags[]` | 判定记录 | 第一个总是结束原因，之后是 `first_fail:…`、`lost:…`、卡里的失败模式 |
| `violations[]`、`safety_event`、`push_events` | 判定记录 | J4 违规（碰倒、跌倒、撞场景……） |
| `recoveries`、`losses` | 判定记录 | 丢失后又恢复的次数（如掉了重新捡起） |
| `sim_s`、`wall_s`、`control_hz`、`physics_hz`、`policy` | `result.json.runner` | 仿真时长、墙钟时长、频率、被测策略地址 |
| `video` | kosmo 新增 | `videos/` 下的相对路径 |

单回合示例（占位数字）：

```json
{"task": "cart_drinks_to_cart", "layout": "L1", "variant": 3, "seed": 1003, "split": "test",
 "instruction": "推购物车到水吧台前，把葡萄汁、橙汁、可乐逐个放进购物车", "valid": true,
 "id": "KOSMO_T3", "spec_version": "0.1.0",
 "success": false, "end_reason": "timeout", "progress": 0.5, "safe_progress": 0.5,
 "goal_first_t": null, "end_t": 180.0, "steps_used": 5400, "t_max_steps": 5400,
 "checkpoints": [
   {"id": "cart_at_counter", "atom": "NAV.PUSH", "required": true, "achieved_t": 21.4, "ok_at_end": true, "lost": 0, "recovered": 0},
   {"id": "grape_in_cart", "atom": "PLACE.IN", "required": true, "achieved_t": 63.2, "ok_at_end": true, "lost": 0, "recovered": 0},
   {"id": "orange_in_cart", "atom": "PLACE.IN", "required": true, "achieved_t": null, "ok_at_end": false, "lost": 1, "recovered": 0},
   {"id": "cola_in_cart", "atom": "PLACE.IN", "required": true, "achieved_t": null, "ok_at_end": false, "lost": 0, "recovered": 0}],
 "first_failed_step": "orange_in_cart", "first_failed_atom": "PLACE.IN",
 "failure_tags": ["timeout", "first_fail:orange_in_cart", "lost:orange_in_cart"],
 "step_failure_tags": ["PLACE.IN:drop_outside"],
 "violations": [], "safety_event": false, "push_events": 0, "recoveries": 0, "losses": 1,
 "sim_s": 180.0, "wall_s": 1430.5, "control_hz": 30, "physics_hz": 120, "policy": "localhost:18999",
 "video": "videos/cart_drinks_to_cart_L1_s1003.mp4"}
```

（检查点 id、`KOSMO_T3`、`NAV.PUSH` 都是占位名，以 bmk4 定的判定卡为准。）

## 3. 汇总（`summary.json`）

- `tasks.<task>`：`bmk/scoring.py: task_report()` 的每任务字段——`n`、`strict_sr`、`ci95`（Wilson）、`progress`、`safe_progress`、`safety_event_rate`、`recoveries_per_episode`、`first_failed_steps`（前 3）。
- `official`：任务等权平均（先算每个任务的成功率再平均）；kosmo 三个任务里 `cart_drinks_to_cart` 记 `long_horizon`，另两个 `basic`。
- kosmo 新增：
  - `by_layout.<task>.<layout>`：同样字段按布局拆开，看哪个布局难；
  - `chain.<task>`：`chain_rates()` 的链式条件成功率（只对 cart_drinks_to_cart 有意义）；
  - `failure_tags.<task>`：失败标签计数；
  - `pass_k.<task>`：同一 (布局, 变体) 重复 k 次全部成功的比例（`pass_k()`），k 取多少：**TBD（bmk6-repro）**；
  - `invalid`：无效回合数与原因。

## 4. 报告里的表

1. **总表**：每任务 n、严格成功率 [95% CI]、进度分、安全事件率，最后一行 official。
2. **布局表**：任务 × L0–L4 的成功率（和进度分），附布局说明一列。
3. **子任务表**：每个检查点的达成率；长程任务附链式条件成功率。
4. **失败分析**：每任务前 3 个 `first_failed_step` 和失败标签计数；`stages.json` 的失败阶段分布。
5. **违规表**：违规类型 × 任务的次数。
6. **视频索引**：每任务至少 1 个成功、1 个失败回合的视频链接（没有成功就只列失败）。
7. **运行信息**：被测模型、代码 commit、资产版本、种子、无效回合重跑次数、总墙钟时长。

## 5. 示例报告（全部是占位数字）

> **注意：以下数字是虚构的，只为演示格式。**

### kosmo BMK 测评报告：〈被测模型〉× kosmo v0.1（test split）

- 日期：2026-MM-DD；run_id `20261201-model-test`
- 被测：〈模型名 / 推理服务地址〉；机器人 Unitree G1 29DoF + Dex1；仿真 Isaac Sim 6.2（geniesim4）
- 代码 `maxinsights_sim_self@<commit>`；场景 `kosmo_20261122_150152_appliances`；判定卡 〈id@版本〉
- 回合：3 任务 × 5 布局 × 〈k〉变体 × 〈r〉次 = 〈N〉个有效回合（无效 〈m〉个，已重跑）

**总表**

| 任务 | 类型 | n | 严格成功率 [95% CI] | 进度分 | 安全事件率 |
|---|---|---|---|---|---|
| open_microwave | basic | 50 | 0.62 [0.48, 0.74] | 0.81 | 0.04 |
| move_thermos_to_table | basic | 50 | 0.18 [0.10, 0.31] | 0.44 | 0.10 |
| cart_drinks_to_cart | long_horizon | 50 | 0.04 [0.01, 0.13] | 0.37 | 0.06 |
| **official（basic 等权）** | | | **0.40** | | |
| **official（long_horizon）** | | | **0.04** | | |

**布局表（严格成功率）**

| 任务 | L0 | L1 | L2 | L3 | L4 |
|---|---|---|---|---|---|
| open_microwave | 0.9 | 0.6 | 0.6 | 0.5 | 0.5 |
| move_thermos_to_table | 0.3 | 0.2 | 0.1 | 0.2 | 0.1 |
| cart_drinks_to_cart | 0.1 | 0.1 | 0.0 | 0.0 | 0.0 |

**子任务表（cart_drinks_to_cart）**

| 检查点 | 达成率 | 链式条件成功率 |
|---|---|---|
| 车到台前 | 0.80 | 0.80 |
| 葡萄汁入车 | 0.40 | 0.50 |
| 橙汁入车 | 0.14 | 0.35 |
| 可乐入车 | 0.04 | 0.29 |

**失败分析（前 3 个首个失败检查点）**

| 任务 | 第 1 | 第 2 | 第 3 |
|---|---|---|---|
| open_microwave | 握住把手 ×10 | 门 ≥ 阈值 ×7 | 松手 ×2 |
| move_thermos_to_table | 抓起 ×22 | 到达目标桌 ×13 | 放稳 ×6 |
| cart_drinks_to_cart | 葡萄汁入车 ×20 | 橙汁入车 ×13 | 车到台前 ×10 |

失败标签计数（示例）：`timeout` 70，`grasp_miss` 31，`slipped` 12，`drop_outside` 9，`knock_over` 5。

**违规表**

| 违规 | open_microwave | move_thermos_to_table | cart_drinks_to_cart |
|---|---|---|---|
| knock_over | 1 | 4 | 2 |
| collision_scene | 1 | 1 | 1 |
| fallen | 0 | 0 | 0 |

**视频索引**

| 任务 | 成功 | 失败 |
|---|---|---|
| open_microwave | `videos/open_microwave_L0_s1000.mp4` | `videos/open_microwave_L3_s1012.mp4`（握把手滑脱） |
| move_thermos_to_table | `videos/move_thermos_to_table_L0_s1001.mp4` | `videos/move_thermos_to_table_L2_s1007.mp4`（`grasp_miss`） |
| cart_drinks_to_cart | `videos/cart_drinks_to_cart_L1_s1004.mp4` | `videos/cart_drinks_to_cart_L1_s1003.mp4`（橙汁掉在车外） |

**结论**（2–4 句）：〈最主要的瓶颈在哪个子任务 / 布局；和上一版或基线相比的变化；值得复查的回合〉。

## 6. 和已有报告的关系

- 单回合的人读报告可参照 `reports/agent2act_gs01_20261124.md` 的结构（流程是否通 → 评分 → 按真值复盘 → 时间和花费）。
- 基线结果（脚本参考解、空策略、已有模型）放在同一格式下，由 bmk7-baselines 产出：**TBD**。
