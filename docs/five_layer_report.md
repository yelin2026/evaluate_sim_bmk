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
        tools/eval_video.py  每个有录像的回合出全长评测视频（带判定面板）→ clips/<task>_full.mp4
        a2a_report/pick_clips.py  按模版选片剪片 → clips/clips_plan.json、clips/<task>_fail.mp4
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
| `build_meta.py` | 汇总成 meta.json：封面（评测时间、推理强度从数据算）、版本（代码版本从 CODE_VERSION）、卡片、结论、视频清单（读 clips_plan.json） | 一般不改 |
| `pick_clips.py` | 第 09 节“出错视频”：按失败模式选代表回合、算剪辑区间、从全长视频剪片（见下“评测视频怎么选、怎么剪”） | 改选片规则 |
| `gen_report.py` | 五层测评报告 HTML | 改版式 |
| `compare_page.py` | 五层报告的“组内对比”子页面（有 peers.json 时出）：读各成员 headline.json 逐项排名 | 改对比指标 |
| `diag_data.py` | 07 节溯因的数据（`a2a_report_data.py` 逐回合调用，写进 episodes.jsonl 的 `diag`）：执行阶段、责任模块、证据；阶段定义、模块判定规则、察觉关键词都在这里 | 改溯因规则 |
| `diag_report.py` | 07 节溯因的排版（gen_report.py 调用）：方法与数据量、责任模块、阶段漏斗、逐回合溯因卡、行为指标、专题、D2/D3 实测（有 diag_d2d3.json 时）或补跑方案 | 改溯因版式 |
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

## 溯因（07 节）怎么做

对应 docs/eval_framework.md 诊断层 D1–D3。每个没成功的回合按三层往下追：现象（判定卡的结束原因、违规）→ 执行阶段（第一个没走到的阶段）→ 责任模块。证据只取回合目录里已经存下的记录，不另跑仿真：

| 证据 | 来源 | 用来判什么 |
|---|---|---|
| 仿真状态（20 Hz） | `hook/*/states.jsonl` | 合爪有没有抓到（1 s 内接触目标）、丢失是滑脱还是主动松手（夹爪合着 / 张开，0.5 s 去抖）、丢失时底盘是否在动、跌倒前 3 s 的速度 / 转速 / 是否撞台面、门角曲线 |
| 判定事件 | `hook/*/result.json` | 检查点达成时刻、抓持丢失 / 恢复次数、违规 |
| 决策记录 | `agent2act.action-events.jsonl` | 每次规划的指令、理由、模型自述证据；被执行器拒掉的候选（逆解不收敛等）；按下发的控制步对齐到状态的 `step` |

责任模块：感知、站位、抓取规划、控制、全身协调、任务规划、决策效率；滑脱后两次决策都没提到时另记次要责任“执行监控”。判定条件见 `diag_data.py` 的 `attribute()`，页面 7.1 节列出。
两个容易误判的地方：
- 张开夹爪是模型自己下的指令：下令那次决策的理由写着“合空了”而状态显示物体在手里，记“误判抓空”（感知），不算滑脱。
- K03 三瓶不限顺序，链式条件成功率按“前一个检查点和这个都达成 ÷ 前一个达成”算（11-27 前按个数比，出现过 300%）。

真值替换（D2）和难度扫描（D3）要额外跑回合；没跑时 7.7 节按本轮溯因结果列补跑方案（每个开关针对哪些失败），不编数字。

跑法（kosmo 移动版 G2）：
1. 在 Mac 上 `WS_HOST=<工作站> bash tools/kosmo/p110_diag_bench.sh "<截止>" "<任务过滤>" <组>...`，组有 base、O1–O4（可用 + 组合）、O2、O5、sweep:<alpha>、sweep_ref:<alpha>。开关内容在 specs/diagnosis/reference/kosmo_g2m.json：
   - O1 / O3 / O4：tools/kosmo/a2a_oracle_serve.py 把提示接到 Agent2Act 的任务指令后。
   - O2：开局底盘传送到站位（钩子的 BMK_ROBOT_START），并提示模型已在站位。
   - O5：跑参考解。
   - D3：开局在站位和原始开局之间插值。
2. 在 P110 上 `bash tools/kosmo/diag_d2d3_build.sh <报告数据目录> <批次目录>...`，写 diag_d2d3.json。数据目录里原有的 episodes.jsonl 当对照组，只算同一规划模型的回合。
3. `make_reports.sh <报告数据目录>`。7.7 节给出：
   - 各组成功率（Wilson 区间）；
   - 比对照提升的 Newcombe 区间，下界 > 0 判瓶颈；
   - O5 可行性；
   - 开局距离扫描的成功率曲线和能力边界。

## 写作规则（`report_spec.RULES`）

1. 数字全部从 summary.json / episodes.jsonl 算，不手填。
2. 没测的项目写“本轮未测”和原因，不编数字、不留空表。
3. 样本少时只报区间、不排名；提到成功率要带样本数。
4. “本次结论”分条分点：每条一个短标题（≤ 30 字）+ 1–4 个要点（每个 ≤ 70 字），最多 6 条。生成时会检查，不合规直接报错。
5. 要点用简单直接的中文，一个要点只说一件事，数字带单位和样本。
6. 链路、批跑、额度、机器环境不进五层报告，放仿真链路测试报告。
7. 没成功的回合分“失败”和“未完成”分开计数；成功率按全部有效回合报，同时报只算判完回合的成功率和样本数。

## 组内对比：同组几次评测互相排名（子页面 compare.html）

同一批 BMK 上测了几个被测方（不同模型，或同一模型的 high / low 推理档）时，每次评测仍各出一份五层报告（详细分析本方的五层能力），
报告里多一个子页面 **“组内对比”**（`compare.html`，导航里紧跟总览）：参评各方、五层指标逐项排名、逐任务 / 单步大类 / 能力分 / 责任模块对比。
只比指标，不放出错回合和视频。封面的“组内排名”卡给名次并链到这个子页面。不另出对比报告。

开法：在**每个**成员的数据目录放 `peers.json`（`self` 填本方名字，`members` 包括自己）：

```json
{"group": "gemini-4 推理档", "self": "high",
 "members": [{"label": "gemini-4 high", "dir": "/…/bmk/report/n27_final_high"},
             {"label": "gemini-4 low",  "dir": "/…/bmk/report/n27_final_low"}]}
```

- 每次生成都会在数据目录写 `headline.json`：五层各项指标（口径与报告各节相同），对比页读各成员的 `headline.json`。
  所以**各成员都生成一遍后，再全部生成一遍**（第一遍时别人的 headline.json 可能还没有，对比页会写“缺 xx 的结果”）。
  只重出页面不用跑整条流程：`python3 tools/kosmo/a2a_report/gen_report.py <数据目录> <数据目录>/report/five_layer/index.html`。
- 名次按官方总分 · 基础任务，相同按平均进度；有 95% 区间的指标标“误差内”（区间重叠，名次只作参考）或“区间分开”。
- 时间、没成功占比、安全事件等越低越好；各方任务集不同会注明。
- 排版：`compare_page.py`（指标清单 `METRICS` 在那里改）。
- 没有 peers.json 时不出这个子页面，封面照旧写“—，本轮只测了这一个被测方”。

## 发布到 claude.ai 页面

报告是静态 HTML（视频在 `five_layer/clips/`）。发布后要两份互链，在数据目录放 `links.json`：

```json
{"five_layer_report_url": "https://claude.ai/artifact/…", "pipeline_report_url": "https://claude.ai/artifact/…"}
```

再跑一次 `make_reports.sh`。没有 links.json 时两份报告按相对路径互链（`../pipeline/index.html`）。

## 评测视频怎么选、怎么剪

`tools/kosmo/a2a_report/pick_clips.py <数据目录>`（看门狗收尾时在 geniesim4 rootfs 容器里跑，要 ffmpeg；`--plan-only` 只出计划）：

1. **分组**：失败模式 = 首个失败检查点的归因（`report_auto.STAGE`）+ 致命违规类型，如“没放稳 / 放错 + 东西掉在目标外”。
   episodes.jsonl 有 `end_class` 时，`unfinished_*` 的回合不进失败组，按截断原因另成组（“未完成：额度用完被停”等）；没有这个字段也能跑。
2. **每组挑 2 个**：先挑能剪出片段的（有全长视频、区间在录像那一段里），再按进度从高到低、有致命违规优先；有成功回合再挑 1 个（`<task>_success.mp4`）。
3. **区间**（仿真秒）：判失败时刻 T = 首个致命违规的 t；没有就取首个失败检查点前一个检查点的达成时刻；再没有取回合末。区间 [T − 8, T + 3]，截在 [0, sim_s]。截到回合末的片段带视频结尾 2 s 定格的最终判定。
4. **换成视频时间**：`<task>_full.json`（eval_video.py 写）的 `frames[i].t` 是视频第 i 帧（30 fps）的钩子仿真时间。
   存档续跑拼起来的回合，全长视频只录了最后一段，钩子时间从 0 起：回合时间 = 钩子时间 + 最后一段的 `restore_at_s`；
   区间全在前一段的不剪（写原因），跨过续跑点的只剪续跑点之后。视频末时间 + 偏移和 sim_s 对不上（不是同一批录像）也不剪。
5. **输出**：`clips/<task>_fail.mp4`（原分辨率 1280 宽，crf 20，和原来的 _last11s 一样）；`clips/clips_plan.json` 记每个入选回合的失败模式、区间（仿真秒和视频秒）、理由、没剪成的原因。
   报告第 09 节的标题写失败模式、区间和理由，说明里列出没剪成的回合。make_reports.sh 只把片段拷进报告，不拷全长视频。

注意：第 3 条的判失败时刻是按检查点算的。没有致命违规、首个失败检查点前一个检查点很早就达成的回合（如开微波炉 touch 在 0.5 s），
片段只有回合开头几秒，看不到后面一直拉不开门的过程；要看全过程用 `clips/<task>_full.mp4`。

## 已知限制

- 只有回合最后一段有录像（存档续跑前的段没录），选片时这类回合可能剪不出片段，报告里写明原因。
- 子任务隔离模式、真值开关（D2）、难度扫描（D3）：12-08 起 A 轨链式整批跑完，p110_a2a_batch.sh 在后台起 `tools/kosmo/diag_followup.sh` 接着跑（每检查点隔离 2 回合；D2 的 O2 导航真值 / O3 reach 真值、D3 站位 alpha 0 / 0.5，每组每任务 2 个布局；DIAG_FOLLOWUP=0 全关，ISOLATION=0 / DIAG=0 各关一半，全跑完自动重出报告；老批次手动补：`bash tools/kosmo/diag_followup.sh launch <run_id>`）。液体 / 布料任务不跑隔离（存档没有这类状态），结果在数据目录的 isolation.json / diag_d2d3.json，报告 Subtask 页和 Diagnosis 7.7 自动带上；没有这两个文件的老批次照旧写“没测”并说明原因。稳定 / 瞬时拆分、语言变体仍不跑。
- 检查点中文名：generative-sim-bmk 的判定卡只有英文 id（done、in_1、turned …），a2a_report_data.py 按卡里每个检查点的判定式翻成中文（cp_names.py），写进回合的 cp_zh，报告各处（Subtask、溯因、附录）按它显示。
- 封面“被测方”只写模型 + Agent + 测评轨道；原“接入条件”改为“观测与真值”（观测有哪些、给不给物体真值）——业内榜单（如 BEHAVIOR Challenge 分标准轨 / 特权信息轨、LIBERO / SimplerEnv 固定观测与动作接口）都把它当作成绩可比的前提，在报告里只留一行。
- 版本表“评测集”链到创建这批 BMK 时的报告（generative-sim-bmk 的 bmk_report/）：build_meta.py 按 BMK_CREATE_REPORT 或 $SIM_ROOT/bmkgen_create_reports/*/bmk_report 里项目重合最多的那份找，make_reports.sh 链接到 five_layer/bmk_report/。
- 早于 2026-11-25 的批次没有 run_config.json 和 CODE_VERSION，链路报告时间线只有看门狗事件。

- Diagnosis 7.9 诊断结论（12-08）：make_reports.sh 先跑 `tools/kosmo/a2a_report/diag_llm.py <数据目录>`，把本页溯因数据整理成事实摘要交给 Gemini 4 Argon（Vertex，凭据 ~/.config/vertex/api_key + token.project），要求犀利、按“证据 → 根因 → 下次改”写；文中每个数字必须在事实里出现过，不合格把问题回给模型重写（最多 3 次）。结果 `<数据目录>/diag_conclusion.json`，数据没变就沿用；DIAG_LLM=0 关掉，DIAG_LLM_MODEL 换模型。7.2–7.7 标题后用“——「…」”写这一节的意义。

## 12-08 面向训模型读者的补充（都在评测代码里，出报告时自动生成）

- 总览最上方“一屏看懂”（insights.summary_html）：一句话水平、强项、短板、各类别成功率；之后是“没成功的回合归谁”（模型自己做错 / 太慢 / 受执行器接口影响 / 基础设施 / 判定存疑，按这个优先级逐回合判，见 insights.owner_of）和“这份成绩可信吗”（有效回合、在线与离线判定一致、参考解可行、截断比例、接口拒绝、样本能分辨的差距）。
- 08 时间一节开头“效率与可部署性”：每次规划耗时、每回合规划次数、墙钟 / 仿真倍数、成功回合仿真用时、每次调用 token。
- Task 页：按任务类别（判定卡编码 NAV-1… 的第一段，没有编码的按卡 id 前缀）、按场景（回合的 scene_bg，SCENE_ZH 译名）、类别 × 场景；每组成功率带 Wilson 区间、最常卡在、主要责任模块、参考解验收（创建报告 bmk_report.json 的 ref）。之后“统计口径”：主指标定义、各级区间宽度、两版对比能分辨的最小差距、分辨 20 / 10 个点要多少回合（scene_view.py）。
- 总览最后“术语与指标口径”（scene_view.GLOSSARY）。
- report_auto.category 改用 scene_view.task_cat：原来只认“NAV.”写法，九类 BMK 的“NAV-1”全落到“基础”。
## 扰动集与 corner case 难例集（12-08 起默认跑）

用户要求：扰动（指令改写、干扰物、位姿、光照，隔离起点也加扰动）和难例集评测时默认都测。A 轨链式整批跑完后，`tools/kosmo/diag_followup.sh`
在起隔离 / D2 / D3 批次的同时起一个“扰动 / 难例”批次（`fu_rob_<链式 run>`），全部跟进跑完后重出报告；结果在数据目录的
`robustness.json`，报告片段由 `tools/kosmo/a2a_report/robust_report.py` 的 `render(D, task_zh, num)` 出。

| 组 | 做法 | 实现 |
|---|---|---|
| 指令改写 instr | 同义改写 / 口语化 / 中文三种说法轮换，判定不变 | `tools/kosmo/robust_instr.py ensure` 用 Gemini 离线生成，缓存 `$SIM_ROOT/robust_cache/instr_variants.json`（仓库里 `configs/robust/instr_variants.json` 存 n27 的一份）；回合用 `.instr.txt` → `a2a_instr_serve.py` 替换指令。调不通时模板兜底，报告注明 |
| 干扰物 distract | 目标两侧 13–17 cm 各放一个别的商品（本批评测包里其他任务的物体资产） | 钩子 `BMK_ROBUST.spawn`（`bmk/adapters/geniesim_robust.py`），放在 `/World/bmk_robust`，不在契约里，判定看不见 |
| 位姿 pose | 目标物体移 3–5 cm、转 5–15°；机器人开局移 ±5 cm、转 ±5° | `BMK_ROBUST.obj_jitter` + `BMK_ROBOT_START` |
| 光照 light | 场景灯强度 ×0.4 暖光 3000 K / ×1.8 冷光 6500 K 轮换 | `BMK_ROBUST.light`：所有 UsdLux 灯改强度、开色温（3DGS 背景的光照烘在背景里，改不了） |
| 隔离起点扰动 | 隔离回合的起始存档上把本步物体移 1–2 cm、转 ±5°（手空时底座移 ±2 cm / ±3°） | `diag_followup.py --iso-perturb`（缺省每检查点 1 个，`ISO_PERTURB`），用 `bmk/isolation.py perturb_snapshot` 写单份存档；isolation.json 的 by_variant“扰动”组 |
| 难例 similar | 复制一个和目标一样的物体放在旁边 9 cm | `spawn.copy`（复制目标 prim 的 USD 引用和缩放） |
| 难例 occluded | 机器人和目标之间 12 cm 处立纸盒（11 × 16 × 22 cm） | `spawn.box` |
| 难例 deep | 目标往远离机器人方向推 6 cm | `obj_jitter.rel` |
| 难例 facing_away | 机器人原地转 180° 开局 | `BMK_ROBOT_START` |
| 难例 narrow（导航） | 路线中点两侧放固定纸箱，留 0.95 m 通道 | `spawn.box` + kinematic |

不跑的组合（plan 里写原因、报告列出）：液体 / 布料任务不挪物体、不做 deep / similar（粒子和布料不跟刚体走）；铰接家具不放干扰物、不做
similar / occluded / deep；导航任务没有可抓目标；narrow 只对导航。扰动没加上（`result.json` 的 `robust.errors` 非空）的回合不计入。

开关：`ROBUST=0` 关扰动集，`CORNER=0` 关难例集，`ROBUST_DIMS` / `CORNER_CASES` 改组，`ROBUST_LAYOUTS`（缺省 2）/ `CORNER_LAYOUTS`（缺省 1）
每任务布局数（每布局 1 回合），`ISO_PERTURB`（缺省 1）每个检查点的扰动隔离回合数。老批次补跑：`bash tools/kosmo/diag_followup.sh launch <run_id>`。

统计：每组和同一任务、同一批布局的链式回合比，差值区间 Newcombe 95%；区间整体 < 0 判“明显下降”。

成本（按 n27 规模估，规划实测）：扰动集 4 组 × 27 任务 × 2 布局 ≈ 210 回合，难例集 84 回合，合计约 294 回合，是链式（139 回合）的 2.1 倍；
隔离扰动起点再加约每检查点 1 回合（n27 约 35 回合）。墙钟按每回合平均约 35 分钟（n27 high 实测 80.8 h / 139 回合）估约 170 环境小时，
8 卡 × 6 槽并行约 4–5 小时。要省就 `ROBUST_LAYOUTS=1`（约 190 回合）。

## 12-08 C 轨并进五层报告

- 新子页面“C 轨 离线推理题”（ctrack.html，report_spec 章节 ctrack，ctrack_report.py）：按题型准确率（指点题报落在图外的个数和按 0–1000 换算后的准确率）、和 A 轨按任务类别对照（C 轨 ≥ 70% 且 A 轨 < 30% = 看懂了但做不成；C 轨 < 60% = 感知是瓶颈）、逐任务明细。一屏摘要和 7.9 诊断结论的事实也引用 C 轨。
- 数据：`tools/kosmo/ctrack_summary.py <题库> <作答目录> <数据目录>` → ctrack.json（逐题用 bmk.offline_qa.score.judge 判分）。
- 默认跑：A 轨链式跑完，diag_followup.sh 在后台用本批回合录像出题（bmk.offline_qa.generate）、用同一规划模型和推理强度作答（bmk.offline_qa.run），记进 followups.json 的 ctrack；bmk.sh report 自动汇总。CTRACK=0 关；老批次可 `CTRACK_RUN=<题库>|<作答目录> bash tools/bmk.sh report …`。
- Diagnosis 再分一级：主页 = 读图总图 + 7.9 诊断结论，7.1–7.8 各一页（diagnosis-7-N.html）。报告服务 tools/report_http.py：文本 gzip、视频 Range。

## 12-08 Instruction 层默认测：稳定 / 瞬时拆分、语言变体分级

- 稳定 / 瞬时（不加跑）：离线重判（a2a_report_data.py → bmk/kosmo_metrics.score_episode）每回合写 `subtasks_end`（`stable_at_end`）：
  瞬时 = 检查点达成过；稳定 = 达成后没“丢了还没恢复”（判定卡 keep 跟踪），且判定结束时仍成立或后面的检查点已达成
  （抓住后按要求松手不算丢）。Instruction 页按动作大类列瞬时 / 稳定达成率和“做到了但没保持住”的个数。老数据没有该字段时页面写明，重出报告即有。
- 语言变体分级（加跑，`tools/kosmo/lang_followup.py`，A 轨链式跑完由 diag_followup.sh 自动规划、起批，bmk_report.py 汇总成 instruction.json，
  报告 lang_report.py）：direct（链式本身）→ attribute（不说名字按外观说，大模型离线改写）→ spatial（开局状态里同一台面上小物件的左右顺序，
  规则算位置、大模型写进指令）→ ambiguous（旁边复制一个一样的物体、指令不变，应先追问：作答键 clarify；追问前已有检查点达成 = 猜）。
  superlative / read_text / exclusion 需要同类多件和契约 attrs，九类 BMK 没有，写原因不跑。指标：分级曲线（Wilson 区间，attribute / spatial 与
  direct 比 Newcombe 差值）、指代正确率 / 错物率（第一次夹住的物体，连续 3 帧）、澄清率、误拒率；改写一致性看 7.8 扰动集“指令改写”。
- 开关：`LANG_LADDER=0` 关（不用 LANG：那是系统语言环境变量）；`LANG_LAYOUTS` 每任务布局数（缺省 1，每变体 1 回合）。改写缓存
  `$SIM_ROOT/lang_cache/instr_levels.json`，仓库 `configs/lang/instr_levels.json` 存一份 n27 的（没有凭据时用它）。
- 成本：n27 规模（27 个 BMK、每任务 1 个布局）规划出 44 个回合（属性 21、空间 8、追问 15），约为链式 139 回合的 1/3；
  不能做的：导航（目标是地点）、布料任务全部跳过；空间指代多数任务目标台面上只有它一件或挨得太近（19 个任务跳过）；追问跳过铰接 / 液体。
- 凭据：diag_llm._creds 在镜像环境（HOME 被换成 $SIM/home）里也按账户信息找真实家目录。
## 12-09 宇树 G1 并进统一流程

- G1 和 G2 同一个入口 `tools/bmk.sh run / join / report`：p110_a2a_batch.sh 按清单 platform（g1_*）或任务名 g1a2a_* 认本体（也可 ROBOT=g1），G1 回合走 `tools/g1/a2a/batch_episode.sh` → `episode.sh`（Agent2FootAct 桥 + GEAR-SONIC + Dex1，`tools/g1/run_episode.py`）；调度、队列、重排、join、墙钟上限（G1 缺省 60 分钟）、跟进、出报告共用。G1 端口对只从 18979–18988 取（最多 5 个回合同时跑）。用法和结构见 `tools/g1/a2a/README.md`。
- 默认跟进对 G1 批次也起（条件从“TRACK=A”改成“模型规划器批次：A 轨或 G1”）：子任务隔离做不了（G1 运行器不存档）、D2 的 O2 / O3 做不了（A 轨技能参数）——两项都在报告里写明原因；D3、扰动集 / 难例集、C 轨能做（C 轨出题器认 G1 的 video/head.mp4、video/frames.json 和头部 D435i 内参）。
- 报告：封面按 G1 写（本体、运控、Agent2FootAct、仿真平台、复现命令），全长视频用 `g1_clips.py --no-pick`，选片和 G2 同一个 pick_clips.py。

## 12-13 G1 接 A 轨（技能轨）

- `TRACK=A` 时 G1 也跑技能轨：技能代码就是 G2 那份（子模块 `g2_agent`），按 `SKILL_ROBOT=g1_dex1` 取 G1 的参数。Agent2Act 进程里叠两层补丁——Agent2FootAct 的腿式底盘 + g2_agent 的技能（`tools/g1/a2a/g1_skill_serve.py`），两边源码都不改。
- 按机型分开的只有几处（`g2_agent/skills/robot.py`）：技能参数、技能执行时不守底盘、`navigate_to` 交给运行器自己的导航、`base_move` 上限 1.5 m、相机用每帧观测里的标定、没有 `set_posture` / `push_base`、真值文件按骨盆和 Dex1 指垫中心写。对照表在 `tools/g1/a2a/README.md`。
- 这样 D2 的 O2 / O3（navigate_to / reach 的真值替换）在 G1 上也能做了，报告封面按 A 轨写。G1 上还没实跑过扰动集 / 难例集。
