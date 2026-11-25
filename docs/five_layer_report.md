# 测评报告：评测跑完自动生成

一轮 Opus 5.5 + Agent2Act × kosmo G2 评测跑完，评测代码自己出两份报告，格式每次一样：

- **五层测评报告**：Task / Subtask / Instruction / Capability / Diagnosis 五层成绩，章节按《商超具身 BMK 评测体系》“5 层测评——测评报告模版”。
- **仿真链路测试报告**：链路本身是否稳定（加载、判定、规划器接入、收尾、额度续跑、录像、并行、时长），不评成绩。

报告里的数字和文字都由代码按数据生成，不靠人或 Claude 会话手写。

## 流程

```
p110_a2a_launch.sh（Mac）
  ├─ 同步代码（写 code/CODE_VERSION）、任务、genie_sim 改动到 P110
  ├─ p110_a2a_batch.sh：跑回合，写 out/<run>/run_config.json（Agent2Act 配置、并行、截止）
  └─ p110_a2a_watchdog.py：额度暂停 / 存档续跑；所有回合结束或到截止后自动收尾 ↓
        a2a_report_data.py   按判定卡重判、判结束类别 → episodes.jsonl、summary.json、run_meta.json、capability.svg
        tools/eval_video.py  每回合评测视频，剪最后 11 s → clips/
        a2a_report/make_reports.sh → report/five_layer/index.html、report/pipeline/index.html
```

产物在 P110 `/mnt/data/yelin/sim/report/<初始 run_id>/report/`。

只重出报告（比如改了报告规则）：

```bash
python3.11 tools/kosmo/p110_a2a_watchdog.py <初始 run_id> --deadline "<截止>" --finalize-only [--no-video]
bash tools/kosmo/a2a_report/make_reports.sh <数据目录>        # 已有汇总数据时只出 HTML
```

## 代码分工（`tools/kosmo/a2a_report/`）

| 文件 | 内容 | 什么时候改 |
|---|---|---|
| `report_spec.py` | 模版：11 个章节（锚点、编号、标题、必须有的内容）；写作规则；结论格式检查 | 改模版、改写作规则 |
| `report_auto.py` | 按数据写文字的规则：五层卡片、“本次结论”（总体（做完 / 失败 / 未完成）→ 做得最好的单步 → 没成功的卡在哪 → 最弱任务 → 时间是否够用）；词表（任务、检查点、单步大类、失败归因、结束类别） | 改结论怎么写、加新任务的词表 |
| `meta_static.py` | 不随每轮变的固定说明：被测方 / 本体描述、平台和资产版本、链路组成、运行环境 | 换被测方、本体、机器 |
| `build_meta.py` | 汇总成 meta.json：封面（评测时间、推理强度从数据算）、版本（代码版本从 CODE_VERSION）、卡片、结论、视频清单 | 一般不改 |
| `gen_report.py` | 五层测评报告 HTML | 改版式 |
| `gen_pipeline_report.py` | 仿真链路测试报告 HTML；测试项通过与否、遗留问题按规则判定 | 改链路测试项 |
| `report_style.py` | 两份报告共用样式 | 改样式 |
| `make_reports.sh` | 入口 | — |

全部只用 Python 标准库，P110 宿主机 python3.11 可直接跑。

## 结束类别：做完 / 失败 / 未完成

没成功的回合不全是做错。`a2a_report_data.py` 的 `end_class()` 给每个回合判一个结束类别，写进 episodes.jsonl
（`end_class`、`end_class_why` 依据），summary.json 的 `end_class` 里有计数（全部、按任务）。只看最后一段（前面的段被续跑接上了），按下表顺序取第一个命中的：

| 类别 | 报告里叫 | 判据 |
|---|---|---|
| `success` | 做完 | 判定卡判成功 |
| `failed` | 失败 | 致命违规（`violation:*` / `fail:*`）；或到判定卡时限 t_max：在线判定 `end_reason=timeout` 或控制步 ≥ `t_max_steps`（没有在线判定时用仿真秒 ≥ t_max） |
| `unfinished_quota` | 未完成：额度用完被停 | 最后一段没有 `end_epoch`，或看门狗事件里记了“杀掉还在跑的 a2a_<run>_<回合>” |
| `unfinished_planner` | 未完成：规划器耗尽 | 最后一段 server.log 里有 Agent2Act `planning_exhausted` |
| `unfinished_wall` | 未完成：到墙钟预算 | sim.log 里有 `[bmk] 墙钟到 BMK_WALL_DEADLINE` |
| `unfinished_segment` | 未完成：平台分段步数上限 | 没开 `BMK_CARD_END`（sim.log 里没有“回合长度交给判定卡”），Genie Sim 自带的分段 StepOut 先到期 |
| `unfinished_other` | 未完成：其他 | 开了 `BMK_CARD_END` 但判定卡没判完、上面都不是 |
| `invalid` | 无效 | 没有 states.jsonl 或帧数太少 |

报告怎么用：

- 五层报告的总览 Task 卡、Task 层表、“本次结论”第一条都写做完 / 失败 / 未完成各几个；第一条结论标题写明没成功的里有几个是没做完。
- 严格成功率仍按全部有效回合算；另报“只算判完的回合”（做完 + 失败）的成功率和样本数。
- 失败归因表把每个归因拆成失败 / 未完成；附录和链路报告逐回合表都有“结束类别”列（带依据）。
- t_max 用判定卡的时钟：在线判定按控制步（`steps_used / control_hz`），离线重判按仿真秒，两者会差很多
  （第一轮开微波炉 L0、L3：控制步 1802/1800 已到时限，仿真秒只有 56.8 / 38.8 s）。以在线判定为准。

第一轮（a2a_20261124_221054 及续跑）复核结果：失败 6（drop_outside 4，开微波炉 L0、L3 到时限 2），未完成 8
（墙钟预算 3：移保温壶 L0、装饮料 L3、开微波炉 L4；平台分段步数上限 2：装饮料 L0、移保温壶 L1——这一轮没开 BMK_CARD_END，
Genie Sim 分段 StepOut 放宽 2 倍后在控制步 1230 到期；额度 2：开微波炉 L1、L2；规划器耗尽 1：装饮料 L4），无效 1（移保温壶 L2）。

## 写作规则（`report_spec.RULES`）

1. 数字全部从 summary.json / episodes.jsonl 算，不手填。
2. 没测的项目写“本轮未测”和原因，不编数字、不留空表。
3. 样本少时只报区间、不排名；提到成功率要带样本数。
4. “本次结论”分条分点：每条一个短标题（≤ 30 字）+ 1–4 个要点（每个 ≤ 70 字），最多 6 条。生成时会检查，不合规直接报错。
5. 要点用简单直接的中文，一个要点只说一件事，数字带单位和样本。
6. 链路、批跑、额度、机器环境不进五层报告，放仿真链路测试报告。
7. 没成功的回合分“失败”和“未完成”分开计数；成功率按全部有效回合报，同时报只算判完回合的成功率和样本数。

## 发布到 claude.ai 页面

报告是静态 HTML（视频在 `five_layer/clips/`）。发布后要两份互链，在数据目录放 `links.json`：

```json
{"five_layer_report_url": "https://claude.ai/artifact/…", "pipeline_report_url": "https://claude.ai/artifact/…"}
```

再跑一次 `make_reports.sh`。没有 links.json 时两份报告按相对路径互链（`../pipeline/index.html`）。

## 已知限制

- 视频统一剪回合最后 11 s；模版要求的“按失败模式挑代表回合、剪首个失败检查点前 8 s 到判失败后 3 s”还没实现。
- 子任务隔离模式、稳定 / 瞬时拆分、语言变体、真值开关、难度扫描需要额外回合，本流程不跑，报告里写“本轮未测”。
- 早于 2026-11-25 的批次没有 run_config.json 和 CODE_VERSION，链路报告时间线只有看门狗事件。
