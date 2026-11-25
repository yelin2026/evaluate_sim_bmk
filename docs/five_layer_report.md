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
        a2a_report_data.py   按判定卡重判 → episodes.jsonl、summary.json、run_meta.json、capability.svg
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
| `report_auto.py` | 按数据写文字的规则：五层卡片、“本次结论”（总体 → 做得最好的单步 → 失败集中处 → 最弱任务 → 时间是否够用）；词表（任务、检查点、单步大类、失败归因） | 改结论怎么写、加新任务的词表 |
| `meta_static.py` | 不随每轮变的固定说明：被测方 / 本体描述、平台和资产版本、链路组成、运行环境 | 换被测方、本体、机器 |
| `build_meta.py` | 汇总成 meta.json：封面（评测时间、推理强度从数据算）、版本（代码版本从 CODE_VERSION）、卡片、结论、视频清单 | 一般不改 |
| `gen_report.py` | 五层测评报告 HTML | 改版式 |
| `gen_pipeline_report.py` | 仿真链路测试报告 HTML；测试项通过与否、遗留问题按规则判定 | 改链路测试项 |
| `report_style.py` | 两份报告共用样式 | 改样式 |
| `make_reports.sh` | 入口 | — |

全部只用 Python 标准库，P110 宿主机 python3.11 可直接跑。

## 写作规则（`report_spec.RULES`）

1. 数字全部从 summary.json / episodes.jsonl 算，不手填。
2. 没测的项目写“本轮未测”和原因，不编数字、不留空表。
3. 样本少时只报区间、不排名；提到成功率要带样本数。
4. “本次结论”分条分点：每条一个短标题（≤ 30 字）+ 1–4 个要点（每个 ≤ 70 字），最多 6 条。生成时会检查，不合规直接报错。
5. 要点用简单直接的中文，一个要点只说一件事，数字带单位和样本。
6. 链路、批跑、额度、机器环境不进五层报告，放仿真链路测试报告。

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
