# 商超具身 BMK 评测框架（草稿 v0.1）

把《商超具身 BMK 评测体系》里的“配置文件 + 谓词库 + 运行器”落成代码。方案里的 **48 个原子操作已全部转写**，覆盖 NAV、PER、GRASP、PLACE、DEX、ART、DEF、HRI 八大类。打通的链路是：配置 → 校验 → 回合采样 → 导出 Genie Sim 任务文件，以及 J1–J4 判定器。
判定器用 234 条合成轨迹做了反例测试，每个原子操作都有成功样例，也有按规格卡失败模式逐条构造的反例。
184 个失败标签全部能自动判定（原 29 个人工标注项 2026-11-23 补了信号和谓词，见 `docs/adapter_signals.md`“补充信号”；其中人体模型、L2 布料等 Genie Sim 还没有，对应标签在仿真里暂时贴不出来）。

已接入 Genie Sim：判定钩子在仿真里按 20 Hz 读状态并实时判定。ART.HINGE.OPEN、PLACE.IN 在真实仿真里验证过成功和失败两种情况，用法见下面“在 Genie Sim 里运行”。

## 快速开始
```bash
python3 -m venv .venv && .venv/bin/pip install pyyaml jsonschema pytest
.venv/bin/python -m pytest -q                                        # 374 个测试
.venv/bin/python -m bmk.cli validate specs/atoms/PLACE.IN.yaml
.venv/bin/python -m bmk.cli demo     specs/atoms/ART.HINGE.OPEN.yaml # 该原子操作全部合成轨迹的判定结果
.venv/bin/python -m bmk.cli compile  specs/atoms/PLACE.IN.yaml --out out --seeds 0 1
```

## 目录
| 路径 | 内容 |
|---|---|
| `schema/atom_spec.schema.json` | 原子操作配置的 JSON Schema（规格卡 → 配置的字段约定） |
| `specs/atoms/*.yaml` | 48 张已转写的规格卡；**阈值只改这里** |
| `specs/subtasks/ST*.yaml`、`specs/tasks/T*.yaml` | 27 个子任务、21 个任务（17 基础 + 4 长程），由检查点串联原子操作卡，见下面“子任务与任务判定” |
| `bmk/composite.py` | `CompositeJudge`：子任务 / 任务判定；`load_any_spec`、`make_judge` 三种卡通用 |
| `bmk/scoring.py` | 汇总指标：Wilson 区间、pass^k、任务严格成功率与进度分、链式条件成功率、组合差距 |
| `bmk/capability.py` | 能力层：16 项能力的映射（原子操作卡 / 任务卡的 `capabilities`）、能力分、A–D 评级、SVG 雷达图，见“能力层” |
| `bmk/stages.py`、`bmk/oracles.py`、`bmk/sweep.py` | 诊断层：D1 执行阶段打点与失败归因、D2 真值替换 O1–O5 的提升与瓶颈、D3 难度扫描的能力边界，见“诊断层” |
| `contracts/placeholder_geniesim.yaml` | 资产契约替身：语义名 → Genie Sim 自带商超资产。资产团队交付后换这个文件 |
| `bmk/state.py` | 与仿真器无关的 `WorldState` 快照；判定只读它 |
| `bmk/predicates.py` | 谓词库 + 表达式求值（all / any / not / ever） |
| `bmk/signals.py` | 补充谓词：答案细分比对，以及读机身接触、末端位置、关节限位、手臂连杆、视野历史等新信号 |
| `bmk/monitors.py` | J4 违规监控：knock_over、push、damage、drop_outside、tipped（点名要立着的被操作物体倒了）、fallen、collision_scene、collision_human |
| `bmk/judge.py` | `AtomJudge`：J1 谓词、J2 时限、J3 保持（含 0.1 s 去抖）、J4 违规 → 判定记录 |
| `bmk/compiler.py` | 回合采样（参数 × 难度档 × 说法 × 种子）；导出 `instructions.json` / `problems.json` / `bmk_episode.json` |
| `bmk/scenarios/` | 各原子操作的合成轨迹与预期（`ATOMS`），自动发现汇总成 `REGISTRY` |
| `tools/check_wip.py` | 新写规格卡时不注册也能检查合成轨迹 |
| `docs/adapter_signals.md` | 仿真适配层要提供的状态字段，以及还缺的信号 |
| `bmk/adapters/geniesim_hook.py` | Genie Sim 判定钩子：物理步回调里读状态 → 判定 → 录制 |
| `bmk/adapters/geniesim_signals.py` | 适配层补充信号：末端位置 / 抓法、头部相机视野、关节限位、手臂连杆包围盒、开始动作时刻、受力事件 |
| `bmk/adapters/geniesim_launch.py` | 不改 Genie Sim 文件，把钩子挂进它的回合循环 |
| `tools/geniesim_up.sh` | 在宿主机启动 geniesim4 容器，并把本仓库同步到容器里的 `$MSS_CTR` |
| `tools/bmk_bench.sh` | 在容器里带钩子跑 Genie Sim 任务 |
| `tools/scripted_server.py` | 按脚本出动作的推理服务（不接模型也能跑回合） |
| `tools/replay.py` | 用录制的 `states.jsonl` 离线重跑判定 |
| `tools/agent_bench.sh`、`tools/bench_retry.sh` | 跑一个回合（Agent / π0.5 / OpenWAM）；无效回合自动重跑，见“长程、无效回合重跑、存档恢复” |
| `bmk/validity.py` | 判回合是否有效（仿真崩溃、服务断连、初始化没摆好） |
| `bmk/adapters/geniesim_snapshot.py` | 回合存档（`BMK_SNAPSHOT`）与从存档恢复（`BMK_RESTORE`） |
| `tools/pi05_bridge.py`、`tools/wam_bridge.py` | 端到端策略转接层：Genie Sim ↔ openpi π0.5 / OpenWAM 推理服务 |
| `tools/scripted_grasp_server.py`、`tools/grasp_check.sh` | 闭环脚本抓取，验证 GRASP 类判定（测试用，不是策略） |
| `docs/asset_contract.md` | 需要和资产团队对齐的契约要求 |

## 判定记录（每回合一条）
```json
{"atom": "PLACE.IN", "spec_version": "0.1.0", "success": false, "end_reason": "timeout",
 "first_achieved_t": 4.5, "hold_s": 0.95, "transient_success": true, "end_t": 15.05,
 "metrics": {"inside_ratio": 0.0}, "failure_tags": ["timeout", "still_holding"], "violations": [], "push_events": 0}
```

## 谓词一览（93 个，见 `bmk/predicates.py`、`bmk/signals.py`）
| 类别 | 谓词 |
|---|---|
| 持有与接触 | `holding` `not_holding` `released` `grip_lost` `touching` `holding_other` `holding_count` `grasp_is` `hung` `probe` |
| 空间关系 | `inside` `outside` `lifted` `displaced` `stable` `tilted` `on` `centered` `center_in` `at_pose` `inside_count` `contents_kept` |
| 本体与导航 | `robot_at` `robot_near` `facing` `robot_still` `robot_upright` `balanced` `wheel_ok` `visible` `reachable` |
| 铰接 | `joint_ge` `joint_le` `joint_near` `slide_open_for` `latched` `pressed` `others_pressed` |
| 手内与工具 | `face_toward` `inserted` `side_exit` `scanned` `scanned_other` `capped` `coverage_le` |
| 可变形 | `mouth_area_ge` `mouth_kept` |
| 人机与信息输出 | `human_holding` `answered` `answer_eq` `answer_before_action` `answer_within` `answered_early` `facts_match` `truth_is` `param_is` |
| 事件 | `event` |
| 补充（`bmk/signals.py`） | `answer_cmp` `answer_in` `answer_missing` `answer_extra` `facts_missing` `facts_extra` `facts_field_as` `robot_moved` `robot_touching` `robot_in_region` `arm_in_region` `robot_turning` `new_contact` `near_same_category` `arm_fast_near_human` `hand_slip` `rotated` `cap_misaligned` `at_joint_limit` `grasp_ok` `held_parts_ge` `sim_event` `extra_force_ge` `group_inside_other` `view_revisits_ge` `unseen_ge` |
| 时间量词 | `ever`（任一帧）、`always`（每一帧）、`ever_for`（连续成立 ≥ s 秒），增量计算 |

所有 `$参数` 都会在调用谓词前统一解析，所以容差、件数这类数值也可以取自难度档，例如 `{pos_cm: $difficulty.pos_tol_cm}`。
写 YAML 时注意：谓词名 `on` 是 YAML 的布尔关键字，必须加引号写成 `"on"`。

## 判定规则的几个实现细节
- **J2 时限**：保持段必须在 `t_max` 之前开始；保持过程可以越过 `t_max`，所以仿真最多跑 `t_max + t_hold`。
- **J3 去抖**：谓词变假不到 `debounce_s`（0.1 s）就恢复，不打断保持计时。
- **瞬时成功**：达成过、但没保持够就中断，记 `transient_success`，用来算“瞬时成功率”和“稳定成功率”。
- **失败标签**：第一个标签总是结束原因；规格卡里的失败模式在最后一帧求值，`applies_to` 限定只在超时或违规时求值。
- **提前判失败（`fail_fast`）**：答错、按错键、侧面穿出这类无法挽回的情况，当帧结束，结束原因为 `fail:<名字>`，不必等到超时。
- **和 ADER 的分工**：`inside`→`Inside`、`lifted`→`LiftUp`、`holding`（指定手时）→`PickUpOnGripper`、`joint_ge`→`PushPull`（弧度）这几个谓词会导出给 Genie Sim，只做粗判和 `StepOut` 兜底。它们都比我们宽松：比如 `Inside` 只看中心点，`PickUpOnGripper` 不看接触。**正式成绩只用 `AtomJudge` 的结果。**
- **stable 与 t_hold 合成一条**：`stable` 不写 `window_s` 时，以当前保持段的起点为基准。“谓词成立后连续 t_hold 秒内位移 < 阈值”是一条要求，不再额外叠一个窗口。保持期间位移超标，保持段就重新计时。
- **采样按契约过滤**：判定要用到的部位（如 `$container.cavity`）实例必须在契约里声明过，没声明的实例不参与采样；所有实例都缺部位时直接报错。

## 在 Genie Sim 里运行（工作站）
代码在工作站的 `/home/yelin/codes/maxinsights_sim_self`。宿主机脚本先用 `tools/_env.sh` 的 `mss_sync` 把代码同步到 `genie_sim/output/maxinsights_sim_self`，容器里就是 `$MSS_CTR`（`/workspace/output/maxinsights_sim_self`）。手动在容器里跑之前，先在宿主机执行 `bash -c '. tools/_env.sh; mss_sync'`。

```bash
# 宿主机：启动容器（机器重启后需要）
cd /home/yelin/codes/maxinsights_sim_self && ./tools/geniesim_up.sh

# 进容器（要用 isaac-sim 用户）
docker exec -it -u isaac-sim geniesim4 bash -lc 'export PATH=$HOME/.local/bin:$PATH; exec bash'

# 容器里：带判定钩子跑一个任务。推理服务地址照常用 --infer-host
MSS_CTR=/workspace/output/maxinsights_sim_self
BMK_SPEC=$MSS_CTR/specs/atoms/PLACE.IN.yaml \
BMK_BINDINGS='{"obj":"benchmark_beverage_bottle_0fe25dfa","container":"storage_bin"}' \
$MSS_CTR/tools/bmk_bench.sh g2op_manip_take_wrong_item_shelf --infer-host localhost:18999 -- \
  --benchmark.instance_ids=0 --benchmark.record=false --app.headless=true
```
- 结果写在 `out/runs/<时间>_<任务>/`：`result.json` 是判定记录和诊断信息，`states.jsonl` 是每帧状态，`meta.json` 记录跟踪了哪些物体。
- 不设 `BMK_SPEC` 时只录制状态、不判定，适合先看读到的状态对不对：`python3 tools/replay.py out/runs/<目录> --summary`。
- 改了判定逻辑后，用录像离线重跑判定，不必重跑仿真：`python3 tools/replay.py out/runs/<目录> <规格卡> '<绑定 JSON>'`。
- 其余环境变量（契约路径、prim 覆盖、夹爪标定、自检）见 `bmk/adapters/geniesim_hook.py` 文件头。

**注意**
- 工作站的 **8999 端口被别的服务占用**，我们的推理服务用 18999。
- 不接模型时可用 `tools/scripted_server.py` 让回合跑起来。它必须带推理延迟（默认 0.3 s），否则 Genie Sim 的动作步数会远快于物理时间，回合会被它的 StepOut 提前结束。
- Genie Sim 各任务自带的步数上限（如 open_door 只有约 7 s）可能短于规格卡的 `t_max`。这时结束原因是 `episode_ended`。用 `BMK_STEPOUT_SCALE` 放宽，见“长程、无效回合重跑、存档恢复”。
- omnipicker 夹爪的关节值 0 rad 是合死、0.785 rad 是全开，钩子按“离开张开端超过 0.15 rad”判闭合。换夹爪时用 `BMK_GRIP_OPEN` / `BMK_GRIP_DELTA` 重新标定。阈值也可以写在资产契约里（`grip_delta: 0.03`，generative-sim-bmk 生成的契约都带，G2 crsB 夹爪用）；优先级：环境变量 > 契约 > 0.15。

**已在仿真里验证**（用 `BMK_SELFTEST` 直接驱动关节或挪动物体，不经过机械臂）
| 原子操作 | 场景 | 结果 |
|---|---|---|
| ART.HINGE.OPEN | 门在 2–5 s 内从 0° 转到 80° | 4.25 s 达成，5.25 s 判成功，与理论值一致 |
| ART.HINGE.OPEN | 门只开到 45° | 判失败，标签 `insufficient_opening` |
| PLACE.IN | 瓶子挪到收纳箱上方后松开 | 2.75 s 落稳，4.75 s 判成功；瓶子与箱子的接触力约 2 N |
| PLACE.IN | 瓶子在箱外松开 | 2.95 s 判 `drop_outside` 违规 |
| GRASP.OPEN | 左臂真实抓起饮料瓶（闭环脚本，`tools/grasp_check.sh ok`） | 夹爪 9.3 s 接触瓶身，12.5 s 抬过 5 cm，14.5 s 判成功，抬高 11.5 cm |
| GRASP.OPEN | 抬起后在保持期内松手（`grasp_check.sh release`） | 判失败，记为瞬时成功（已保持 1.75 s），标签 `slipped`；松手当帧接触消失 |

**抓取验证中发现的问题**
- **“挤坏”按超出正常夹持力的部分判**（2026-11-20 定）：仿真里 omnipicker 合爪后会持续以约 **91.5 N** 夹住物体（夹住期间峰值约 100 N），按绝对受力判的话，任何正常抓取都会算挤坏。现在的判据是：受力 − 基准 > 商品的 `max_extra_force_n`。基准 = 每只合着且接触该物体的夹爪各贡献一份契约里的 `grip_nominal_n`；没被夹着时基准为 0。`force_limit` 用同一个基准。瓶子上限暂定 60 N，高于实测的两类正常情况：夹持波动 ≤ 9 N，从 14 cm 掉落的冲击 ≤ 47 N。用新契约重判之前录下的 4 个回合，原先被 80 N 绝对上限误判成挤坏的那个回合改判成功；正常抓起、松手两个用例在仿真里重跑，结果不变。
- **G2 夹爪指令**：值是“关节角取负号”，**-0.785 张开，0 合上**。关节值 0 合死、0.785 全开。
- **接触报告必须每个物理步都拉取**：PhysX 的拉取接口只返回最近一个物理步的事件，按 20 Hz 拉会漏掉“分开”事件，造成手已离开却仍显示接触。已修。
- `take_wrong_item_shelf` 这个任务的底盘是固定的，瓶子在 0.99 m 外，手臂够不着，逆运动学会直接报错。验证时用 `BMK_TEST_BASE_SHIFT=0.3` 把底座前移 0.3 m。

## 评测视频与逐帧回放（检查判定代码对不对）

每个回合可以合成一个“画面 + 评测过程”视频：上半是头部相机和右手相机，下半每张规格卡一栏，逐帧显示
状态（场景落稳中 / 判定中 / 保持中 x/2 s / 成功 / 失败）、每条成功判据的 √ / ×、违规事件，回合结束显示失败标签和指标。

1. 跑仿真时打开录像：`--benchmark.record=true --benchmark.record_video_dir=<目录>`。钩子会给录像器的每一帧记下仿真时间，
   写到运行目录的 `frames.json`，视频和评测状态按这个时间对齐（钩子启动前录的十几帧显示“钩子未启动”）。
2. 合成：`python3 tools/eval_video.py <运行目录> <录像目录>/<任务> out.mp4 --spec <卡> '<绑定>' [--spec ...]`，
   同时写出 `out.json`（每一帧的完整评测状态，含绑定物体的位置、上方向倾角、两手开合与接触）。
   判定和 `tools/replay.py` 用的是同一个 `AtomJudge`，视频里看到的就是离线判定的过程。
   **计时单位**：J2 时限按**控制步数**计。规格卡的 `t_max` 写秒，判定时换成 `t_max × control_hz` 步，被测模型推理多慢都不占时限。
   钩子在 `step_callback` 里数控制步，写进每帧 `step`；控制频率按 physics_dt 推出，Genie Sim 每控制步 2 个物理步，实测 30 / 60 Hz，写进 meta.json。
   J3 保持、松手后稳定、接触去抖仍按仿真物理时间计。跑仿真要加 `--benchmark.pause_physics_during_inference=true`
   （Genie Sim 默认 false：推理期间物理照走，实测同样 630 步，不暂停 19.5 s，暂停 11.65 s）。
   **计时起点**（`--timing`，`bmk/gated.py`，按业界做法）：
   - 单张卡：从回合开始计时，包括看、找、靠近目标的时间。不是机械臂开始动或靠近目标时才开始。
     落稳前约 1 s 不计入，相当于 LIBERO 评测开头空等、不计步数的那几步。
     LIBERO、ManiSkill、RoboCasa、BEHAVIOR 都是从环境重置开始数控制步。
   - 一个回合里依次评多张原子卡（默认 `chain`）：按 CALVIN 和 Genie Sim ADER 的做法，第 1 张从回合开始计时，
     之后每张从上一张判成功的时刻开始；某张失败，后面的都记“未开始”（`not_started`，标签 `previous_step_failed`）。
     CALVIN：每个子任务 360 步，从上一个子任务成功时重新数，环境不重置，失败就结束这条链。
     Genie Sim：子任务按顺序检查，每步有自己的 StepOut。
   - `--timing episode`：每张卡都从回合开始计时（旧参数 `--no-gate` 同义）。
   - `--timing precondition`：从各自的前置条件满足时开始计时。
   - 子任务 / 任务卡用 CompositeJudge，本来就是按顺序计时，不受这个参数影响。
   - 时限多长：业界一般按示范时长定，比如 BEHAVIOR 2025 取人类示范平均时长的 2 倍，LeRobot 的 LIBERO 封装取略长于最长示范。
     我们的 t_max 目前来自设计文档，等有了遥操作示范或真实模型的回合数据后再按这个方法校准。
3. 看：用浏览器打开 `tools/eval_viewer.html?video=<mp4>&data=<json>`（需经 http 服务打开；也可以打开页面后手动选文件）。
   支持 0.05×–2× 慢放、← / → 逐帧、Shift+← / → 跳 10 帧、点违规事件跳到该帧；右侧是当前帧的完整状态，
   和上一帧相比结果变了的判据用黄底标出；时间轴上每张卡一条色带（灰 落稳中 / 白 判定中 / 黄 保持中 / 绿 成功 / 红 失败）。

子任务 / 任务卡也能出视频（`--spec ST07 <绑定 JSON>`）：面板每个检查点一行（已达成及时刻 / 成立、保持中 x/y s / 丢失 / 未开始），
状态行写子目标和进度分，违规事件里带“丢失 <检查点>”。`tools/make_eval_videos.py` 给 signals_check.sh、subtask_check.sh 最近一次带录像的回合
批量出视频（用例对应的卡、测试契约都配好了）。

`tools/stock_check.sh idle|place|upright` 在 `g2op_manip_stock_and_straighten_shelf`（从购物车拿橙汁上架 + 扶正倒下的葡萄汁）
上一次做完：跑仿真 → 三张卡离线重判 → 出视频，输出在 `out/videos/<时间>_<用例>/eval.mp4|json`。

**补货任务上的验证结果（2026-11-23）**
| 用例 | GRASP.OPEN（拿橙汁） | PLACE.ON（橙汁上架） | DEX.REORIENT（扶正葡萄汁） |
|---|---|---|---|
| 机器人不动 | 失败：超时，`grasp_miss` | 失败：超时 | 失败：超时 |
| 自检：橙汁提出购物车 → 平移 → 竖直放上货架 | 失败：超时（被瞬移、从没被夹爪抓过） | **成功**：4.0 s 达成，6.0 s 判成功 | 失败：超时（没有误判碰倒） |
| 自检：葡萄汁原地摆正 | 失败：超时 | 失败：超时 | **成功**：2.35 s 达成，4.35 s 判成功 |
| **机械臂真抓**（`BASE_SHIFT=0.12 PICK_ARGS="--grasp-dz -0.015" tools/stock_check.sh pick`） | **成功**：9.55 s 达成，抬起 21 cm，之后一直夹到回合结束（约 40 s）；Genie Sim 的 PickUpOnGripper 也通过 | 失败：超时，`still_holding`（没放） | 失败：超时 |
| 真抓但夹得偏高（夹爪中心比瓶心高约 1 cm） | 失败：瞬时成功 0.35 s 后滑落，标签 `slipped` | 失败：超时 | 失败：超时 |

**机械臂真抓**（`tools/scripted_pick_server.py`，用仿真真值闭环，只为验证判定，不是策略）：右臂夹爪朝下、两指垂直于横躺的瓶身，
从购物车里抓起橙汁。调试中确认的几点：
- 夹爪中心要压到瓶心以下（`--grasp-dz -0.015`）。夹在横躺瓶子的“赤道”以上，抬起时瓶子会被手指往下挤出（实测抬 9 cm 后滑落）。
- 这个任务的底盘是固定的，橙汁在底座前方约 0.6 m、高 0.79 m，夹爪朝下够不着，测试时把底座前移 0.12 m（`BASE_SHIFT`）。
  前移 0.27 m 会把底盘推进购物车，开场就把车里的瓶子晃倒（判 `knock_over`，判得对，是测试手段造成的）。
- **放上货架做不到**：货架层高约 1.1–1.2 m（接近肩高），夹爪朝下或前倾 45° 时，手伸到底座前方约 0.46–0.6 m 处逆运动学就解不出来，
  Genie Sim 直接终止回合。所以固定底盘的 G2 很可能完成不了这个任务的“放上货架”一步，Genie Sim 在这个任务上的完成率天然受限，
  与模型无关，应记入任务可行性检查。放置判定（PLACE.ON）目前只用瞬移回合验证过。
- **上架要竖着放**（2026-11-24 用户定）：任务卡 GS01（`specs/tasks/GS01.yaml`，0.2.0）在 PLACE.ON 之外加检查点 `oj_upright`（橙汁在货架层上、上方向与竖直夹角 < 20°，保持 2 s），并入任务目标。原因：参考脚本把开局就躺在购物车里的橙汁横着放上货架，PLACE.ON 和 Genie Sim 都判成功。按新卡重判那次录像（20261124-121300）：判失败，首个失败检查点 `oj_upright`。检查点里还要求已松手：竖着拿在层板上方搬运时 on 已经成立，不加这条会在放下前 17 s 就判达成。
  参考解改用 `place` 的新选项 `"upright": true`（`tools/agent_server.py`）：搬运途中先用最小旋转把物体上方向转到竖直，再绕竖直轴把手指转成水平朝前，可达范围和 `wrist=forward` 一样。只用 `wrist=forward` 时，转腕轴和横躺的瓶轴平行，瓶子仍是横着的。脚本：pick 008 顶抓 → place xyz [0.74, 0, 1.13]（竖瓶中心 = 层板面 1.034 + 半长 0.084 + 0.01）wrist forward upright → upright 009_06，`BASE_SHIFT=0.12 GRASP_DZ=-0.015 STEPOUT_SCALE=4`。实测（20261124-135104）：橙汁倾斜 0°、已静止，GS01 0.2.0 判成功（success_platform_end），进度 4/4，无违规；视频 `out/videos/gs01_upright_20261124.mp4`。
- 待定：购物车里乱堆的商品被挤歪超过 30° 也判 `knock_over`（整回合失败）。对货架上的商品这样判是对的，购物车里要不要放宽，待定。

**这次修掉的判定问题**（都是看回放发现的）
- **开场落稳被当成碰倒**：购物车里松散堆放的瓶子在回合开头约 1 s 内会滑动、倾倒，机器人还没动就判了 `knock_over`。
  现在判定器先等场景静止（除夹爪接触的物体外，所有物体连续 3 帧速度 < 2 cm/s，最多等 1.5 s），
  “初始状态”取静止那一帧，在此之前不判（`EvalContext.settled`）。
- **资产的“上方向”不一定是 +Z**：Genie Sim 的 `genie_beverage_bottle_*` 以物体系 +Y 为上（它自带的 Upright 检查也用 +Y）。
  契约里给这类商品标 `parts.up.normal: [0, 1, 0]`，否则“是否竖直”会判反。
  碰倒监测不再假设 +Z：只算“变倒”了多少（上方向取契约，没有时取初始最竖直的那根轴），把躺着的商品扶起来不算碰倒；
  相对倾斜（`tilted` 不带 absolute）在契约没标上方向时，用与坐标系无关的倾倒量，原地自转不算倾斜。
- **PLACE.ON 的 `fell_off_edge`** 加了“拿过”前提：物体从没被拿起时不会被贴“从边上掉下”。
- 契约新增 `derive: world_box`：场景里固定不动的部位（如货架某一层的台面）直接标世界坐标。

**Genie Sim 自带打分在这个任务上是严格顺序的**：第一步 Follow（手跟到橙汁附近）没完成，就等这一步的步数上限然后结束回合，
后面的 InBBox / Upright 根本不会检查，所以自检用例里它全是 0 分，没法拿来对照。

## 前置状态初始化（init）
规格卡的 `init` 分三步执行，只有第 2 步依赖引擎：
1. `bmk/init.py` 的 `plan_init`：解析 `$引用`、难度参数和契约属性，得到具体步骤（物体 id、关节号、目标角度、站位距离），并给每步生成核对表达式。契约或引擎暂时做不到的步骤带 `blocker` 写明原因，不静默跳过。
2. 适配层执行（`bmk/adapters/geniesim_init.py`），钩子里设 `BMK_INIT=1` 开启：
   - 站位：用 `stance_pose` 算出位姿，再调 `reset_robot_base`。保持机器人原来所在的一侧，到目标包围盒最近点的距离等于采样值，朝向目标。
   - 关节：`set_joint_positions`，同时改驱动目标。
   - 摆放：把物体挪到部位中心或支撑面顶上。
   - 抓持：把物体挪到夹爪中心并命令合爪；合拢期间每个物理步按回原位，防止先掉下去。
3. `check_init`：稳定 `BMK_INIT_SETTLE` 秒（默认 1 s）后逐条核对，写进 `result.json` 的 `init`。必需步骤没做成时 `valid=false`，这个回合是场景无效，不算模型失败。

现状（替身契约下，48 张卡）：站位 33 步全部可执行；抓持 7 步可执行、12 步阻塞（握部位需要抓取位姿标注，或替身契约里没有对应物体）；关节 2 步可执行；摆放只有 1 步可执行，因为契约还没有 `surfaces`（台面、货架层等支撑面）；填充物没有 `fillers`。这两项需要资产团队在契约里补。

**仿真验证**（2026-11-21，`tools/init_check.sh`）
| 用例 | 结果 |
|---|---|
| `door`：ART.HINGE.CLOSE，门预开 90°、站到门前 | `init=ok`。门从第 0 帧起就在 90.0°，直到回合结束；底座到门 0.669 m，等于采样值；朝向核对通过 |
| `hold`：PLACE.IN，瓶子预放进右手、站到收纳箱前 | `init=partial`，`valid=true`（可选的“容器门已开”被跳过，收纳箱没有门）。夹爪 0.05 s 开始合、0.15 s 夹紧，早于第一次推理回复（服务端延迟 0.3 s），说明是初始化发出的合爪指令生效了。10.5 s 内一直夹着 |

发现：
- 悬空夹持力约 106 N（峰值 116 N），比货架上抓起时的 91.5 N 高 15 N，仍低于挤坏判据的 60 N 额外力上限。
- 瓶子在夹爪里会以约 1 mm/s 的速度慢慢下滑（10.5 s 滑了 1.1 cm）。拿着东西走很久的任务（NAV.CARRY 等）要留意。
- 核对默认在 0.7 s（`BMK_INIT_SETTLE`），即合拢期按回原位（0.6 s）刚结束时。此时模型已经开始动作，核对越晚，模型的动作越可能被算成场景无效。

另外修了一个解析问题：PyYAML 按 YAML 1.1 把 `on:` 读成布尔 `True`，`place: {on: counter}` 被解析成 `{True: counter}`。现在规格卡和契约统一用 YAML 1.2 规则加载，只有 `true` / `false` 是布尔。

## 子任务与任务判定（2026-11-23）
子任务卡、任务卡与原子操作卡同形（params / init / violations / difficulty / instructions 一样，初始化和采样直接复用），
成功条件换成一串**检查点**。每个检查点引用一张原子操作卡（用它的成功判据和 t_hold）、一个子任务（只在任务卡里），或直接写表达式。
字段说明见 `bmk/composite.py` 文件头，校验规则见 `schema/composite_spec.schema.json`。

```yaml
steps:
  - id: grasp
    atom: [GRASP.OPEN, GRASP.CLUTTER]      # 二选一
    with: {obj: $obj}                      # 原子操作参数 ← 本卡参数
    keep_until: place                      # 持续：拿着要保持到放下开始为止
    keep: {holding: {obj: $obj}}
  - id: place
    atom: PLACE.IN
    with: {obj: $obj, container: $container}
goal: {all: [{step_ok: {id: place}}, {contents_kept: {container: $container.cavity}}]}
```

判定规则（对应方案“各层的判定”）：
- **成功** = goal 连续成立 t_hold ∧ 必需检查点都达成过 ∧ `keep_until: end` 的检查点到最后仍成立 ∧ 全程无致命违规。
- **持续**：检查点达成后，`keep` 要一直成立到下一步开始（`keep_until`）；不成立超过 1 s（`keep_grace_s`）记一次丢失（`lost:<检查点>`），重新成立记一次恢复。
  放下时松手、接着就开始放置，不算丢失。
- **全程不破坏**：`keep_until: end` 的检查点被后面的动作破坏，记 `undone:<检查点>`，任务失败。
- **不以自报为准**：被测系统用 `task_done` 答案宣布完成时，当场按仿真真值核对，不对就以 `false_claim` 结束，结果里记完成声明是否准确。
- **顺序**：子任务按列出顺序（前一个必需检查点达成后，后一个才开始算）；任务不限顺序，只看状态是否达成。
- **只记录不计分**：需要结构化作答的感知步骤（PER.LOCATE、PER.VERIFY 等）标 `scored: false`；方括号里的可选步骤标 `optional: true`。
  两者都不计入进度分母、不是成功的必要条件，也不对资产提部位要求。
- 任务卡可以 `sub: ST07` 展开一个子任务的全部检查点（id 加前缀，子任务的 goal 也成为一个检查点 `<id>.goal`），
  `foreach` 对列表参数逐件展开（`put#1.grasp`、`put#2.grasp` …）；goal 里用 `group_ok` 判“每件都做到了”。
- 检查点或 goal 求值出错（缺物体、契约没标部位）按不成立处理，原因写进结果的 `eval_errors`，不中断回合。

判定记录（每回合一条）：
```json
{"level": "task", "id": "T06", "success": false, "end_reason": "timeout", "progress": 0.5,
 "safety_event": false, "safe_progress": 0.5, "first_failed_step": "put#2.grasp", "first_failed_atom": "GRASP.OPEN/GRASP.CLUTTER",
 "step_failure_tags": ["GRASP.OPEN:grasp_miss", "GRASP.CLUTTER:neighbor_moved", "GRASP.CLUTTER:grasp_miss"],
 "failure_tags": ["timeout", "first_fail:put#2.grasp"],
 "recoveries": 0, "losses": [], "claim": null, "checkpoints": [{"id": "put#1.grasp", "achieved_t": 4.55, "lost": 0, ...}], ...}
```
`first_failed_step` 是按列出顺序第一个没达成的必需检查点，`step_failure_tags` 是在它的绑定下求出的原子操作卡失败标签（溯因的起点）。
非成功、非违规结束（timeout / episode_ended / false_claim）时，`failure_tags` 还会说明 goal 为什么没成（2026-12-01）：`goal_never_met`（goal 整个回合没成立过）；`goal_unmet:<条件>`（结束那一刻 goal 顶层条件——`all` 的每一项，不是 `all` 就是整个 goal——里不成立的：`step_ok` / `group_ok` 等写检查点 id，限定组内子检查点写 `id.step`，`not` 写 `not_<内层>`，其余写谓词名）；`regressed:<检查点>`（上面不成立的条件引用的必需检查点达成过、结束时谓词不成立，已记 `undone:` 的不重复记）。例：两个水果都放上过盘子、放第二个时把第一个碰了下去 → `["timeout", "goal_never_met", "goal_unmet:apple", "regressed:apple"]`。只加标签，不影响判定。卡片自定义的 failure_tags 名字里不要带冒号，以免与这些框架标签混淆。
`bmk/scoring.py` 把这些记录汇总成方案里的指标（官方总分按任务等权平均、基础和长程分开报）。

在仿真里跑子任务 / 任务：`BMK_SPEC` 指向子任务卡或任务卡即可，钩子和 `tools/replay.py` 自动选判定器；`BMK_INIT=1` 照常按卡片 init 初始化。

**仿真验证（2026-11-23，`tools/subtask_check.sh`）**：ST07 在 g2op_manip_take_wrong_item_shelf 里实时判定，右臂从上往下抓起货架上的饮料瓶（另一个窗口的 `tools/scripted_pick_server.py`）。
| 用例 | 结果 |
|---|---|
| 放进旁边的收纳箱 | 成功：抓取检查点 29.6 s 达成，放置 37.75 s 达成（落稳 2 s），进度分 1.0，放置时松手没被算成丢失 |
| 放回货架（落点挨着旁边的雪碧） | 失败：31.85 s 碰倒雪碧（knock_over，致命），首个失败步骤 place，进度分 0.5 |

验证中改的、发现的：
- **中间检查点不要求原地保持**：原先抓取检查点照搬 GRASP.OPEN 的“抬起 5 cm 保持 2 s”，实测抓起后抬过 5 cm 只持续 0.15 s 就斜着下降去放，
  于是判失败。现在有 keep_until 的中间检查点缺省 hold_s = 0，成立即达成，之后由持续检查管“别丢”；最后一步仍用原子操作卡的 t_hold。
- **夹持力基准改成“合爪后的稳态受力”**（2026-11-23 用户定）：从上往下抓这只瓶子稳态约 178 N，侧抓约 94 N，另一个窗口实测横躺橙汁约 83 N，
  一个固定的 grip_nominal_n 管不了。现在同一只（同一组）手连续夹着物体的这一段里，跳过合爪后 0.2 s，取接下来 0.5 s 受力的中位数作基准，
  之后只看超出它多少（damage、force_limit、适配层的 torn / broken 事件都一样）。合爪后这 0.7 s 不判额外力（从上往下抓的合爪冲击有
  210–222 N），只靠契约可选的 max_grip_force_n 绝对上限兜底（也防“一合爪就夹坏”的力被算进基准）。grip_nominal_n 只在取基准期间用作后备值。
- **被夹着时额外力要持续 0.1 s 才算挤坏**（2026-11-23）：Agent 补货实测夹着瓶子平移时有 2 帧 +60 N 的求解尖峰，只接触瓶子本身；真卡在购物车沿上时超限持续 0.3 s 以上。没被夹着的物体（基准 0）仍即时判，撞击、摔落本来就短促（14 cm 掉落冲击 43–47 N 只有 1–2 帧）。**夹着东西时的短促撞击只能靠 max_grip_force_n 绝对上限兜底，这个字段各商品还没填值**，要按商品补。
  用替身契约离线重判 7 段仿真录像：ST07 成功那一轮直接判成功，原先误判挤坏的那一轮不再误判；侧抓的成功 / 松手两轮结论不变。
- **够不着**：瓶子在 0.65 m 外，右手末端在那里最高只到 z≈0.947，只能抬 6 cm 左右（抓取脚本 --lift 0.06）。
- **Genie Sim 回合时长**：这个任务的回合约 38–51 s 就被它自己结束，ST07 的 t_max 40 s 刚好够；更长的子任务、任务要先放宽 StepOut。

转写时的取舍（每张卡的 `notes` 里写了）：
- 原子操作卡里需要运行器配合的判据（GRASP.HANDLE 的 5 N 拉力测试、DEX.HOLD 的“另一只手已完成”），子任务里改成直接看握住 / 拿稳。
- NAV.ALIGN 依赖 IK 可达信号：2026-11-23 已接（`bmk/adapters/geniesim_reach.py`，Hard IK 沿路径判，手指朝下 / 朝前两档），操作类子任务里仍记作可选检查点；ST01（走到操作位）里是必需的。
- 列表参数的商品摆放（ST03 朝向错误的商品等）、按枚举不同的起始摆放（ST20 取 / 挂）由场景生成负责，`init` 暂不支持列表。
- T03 只覆盖“抱着走”，T14 只覆盖扫码；推车运货、称重结账另做变体卡。T18 的“微波炉运行 ≥ 30 s”要设备运行时长真值，接上后再加进 goal。

## 作答、真值、施力测试、派生关系、污渍、人体替身（2026-11-23）
原来“还读不到的仿真信号”这几项已经接进钩子。都和仿真器无关、只读 WorldState，录下的回合可以离线重算（换契约做对照）。

| 信号 | 模块 | 用法 | 仿真验证 |
|---|---|---|---|
| 结构化作答 `answers` | `bmk/answers.py` | 被测模型往答案文件（JSONL）写 `{"key","value"}`；每键只记第一次，卡外的键拒收；钩子每回合写 `answer_schema.json`（按规格卡判据自动导出）；Agent 用 `answer` 技能 | checkout_juice 数果汁：脚本交 4（判成功）、改口 5（不生效）、交 `brand`（拒收）；Opus 5.5 Agent 交 4，判成功（但它是按物体列表数的，见下） |
| 真值 `truth` | `bmk/truth.py` | count / distractors / label / label_promo / label_neighbors / state(门) 按状态算；场景才知道的经 `BMK_TRUTH` 给 | 同上，count=4 |
| 施力测试 `probes` | `bmk/probes.py` | 规格卡 `probes:` 段（触发条件持续 settle_s 后施力、方向、时长、通过条件、最大相对滑移）；`BMK_PROBES` 可覆盖；PhysX apply_force_at_pos 每个物理步施力，通过条件一断立即停力 | 真抓橙汁后：向下 5 N × 1 s 通过（滑 0.3 cm）；150 N 0.1 s 内脱手，判不通过 |
| 挂上 / 插入 / 盖上 / 扫码 / 按键 / 门锁 | `bmk/derived.py`、`tools/derived_check.py` | 按契约部位几何判（hang_hole + rod、axis + channel、mouth + lid、window + barcode、button、door），规则见模块说明 | 扫码：葡萄汁滑进扫描区解码 1 次，条码面反过来 0 次；按键：夹爪停进按键区记 1 次；挂上：夹着 / 放在货架层上都不算；插入：叠周转箱深度比 0.652（嵌套 0.19 m / 箱高 0.28 m）；盖上：落在口上只算搭上，卡位深度设 0 时 0.3 s 后扣上 |
| 污渍 `coverage` | `bmk/stain.py` | 台面 `spill` / `surround` 部位 + DEX.WIPE 的 tool / 难度档；1 cm 网格，工具贴台面移动时按扫过的路径擦 | 葡萄汁贴着货架层滑 20 cm：残留 100% → 13%（剩下的是瓶子没经过的两端），DEX.WIPE 判漏擦 |
| 人体替身 `human.*` | `bmk/human.py`、`bmk/adapters/geniesim_human.py` | `BMK_HUMAN='{"mode":"receive","obj":..,"hand":[x,y,z],"body":[x,y]}'`；人手是弹簧阻尼（拉扯上限 8 N）+ 托住商品重量；配合 `BMK_TIMING=precondition`（HRI.GIVE 要先拿着商品才开始计时） | 真抓橙汁递到人掌心：10.8 s 人握住、13.75 s 机器人松手，HRI.GIVE 14.75 s 判成功，瓶子一直在人手里；人手挪开 15 cm：判提前松手 + 掉落。调试中改掉两处：8 N 恒力拉扯在松手瞬间把瓶子甩飞、满瓶橙汁超过 8 N 托不住 |

仿真验证用的测试装置（扫码窗、按键、钩杆、污渍区）由 `tools/make_derived_test_contract.py` 生成到 `out/derived_test_contract.yaml`；
施力测试自检卡 `tests/specs/TEST.PULL.yaml`（`LIVE_SPEC=... tools/stock_check.sh pick`）。

已知限制：
- 这些都是几何近似：卡扣、钩子承重、螺纹拧紧要等带物理约束的正式资产；拧紧力矩引擎给不了（DEX.CAP twist_close 判不了）。
- 污渍已有可见贴片（见下节“污渍可见贴片”）；液体浅档的粉紫色偏艳，像不像真污渍没调。
- 感知类卡要用 Agent 的 v1 档（只给画面，见下节）；e1 档给物体 id 列表，计数 / 找物等于泄露答案。
- G2 头部相机朝下，checkout_juice 里看不到货架那一层。

## Agent 观测档位 v1：只给画面（2026-11-24）

`tools/agent_server.py --obs v1`（`OBS=v1 tools/agent_bench.sh …`）：模型只看三路相机画面，不给物体列表、编号和坐标。

| 档位 | 模型看到 | 适用 |
|---|---|---|
| o1 | 画面 + 物体中心 / 尺寸 / 倾斜、夹爪中心与接触、技能报告里的坐标 | 操作类，成绩带特权信息 |
| e1 | 画面 + 物体 id 列表 + 技能的结构化结果 | 操作类（技能要写物体 id） |
| v1 | 画面 + 技能的结构化结果 | 感知 / 作答类（计数、找物、指代） |

- v1 里 pick / place / upright 要写物体 id，不能用（回“这一档不能用”）；能用 head / waist 转头转腰去看、move_ee / gripper、answer、done。
- 新技能 `head`（所有档位可用）：Genie Sim 的 head 动作按关节绝对值下发。G2 实测：index 2 = 俯仰，开局低头到底（0.52），减小 = 抬头，
  -0.3 能看到上一层货架；index 0 = 左右（增大 = 向左）；index 1 = 侧歪（约 ±0.15）。
- 成绩单的 `privileged.json` 里 `model_sees_always` 不含 `object_ids`。

仿真验证（checkout_juice 数果汁，PER.COUNT，Opus 5.5，3 次决策，$0.30）：模型先 `head index 2 -0.3` 抬头，
看到最上层“饼干盒和红盒之间并排 4 瓶橙色果汁”，交 count=4，判成功（abs_err 0）。
对照：e1 档那次也交 4，但它自己说是“按物体列表推出来的”，头部相机朝下没看到那一层。

## 仿真夹爪夹持力校准（2026-11-24）

G2 OmniPicker 在 Genie Sim 里的稳态夹持力是 106–130 N，官方手册的最大夹持力是 30 N（行程 120 mm，负载 1.5 kg）。
Genie Sim 有参数 `gripper_drive_max_force`，覆盖夹爪主动关节驱动的 maxForce（机器人模型里是 15，角驱动；指尖受力经连杆传过去，要实测换算）。
`GRIPPER_FORCE=<值> tools/agent_bench.sh …` 透传这个参数，缺省不设（保持 Genie Sim 原值）。

标定（补货场景，脚本顶抓橙汁抬起保持，钩子测的“指面接触力”）：

| maxForce | 稳态夹持力（中位） | 合爪峰值 | 抓得住 |
|---|---|---|---|
| 15（原值） | 106 N | 127 N | 是，抬起 35 cm |
| 8 | 60 N | 65 N | 是 |
| 5 | 39 N | 43 N | 是 |
| 4 | 27–30 N | 32–37 N | 是（GS01 参考解 2/2 判成功，无违规） |
| 3 | 22 N | 25 N | 是 |

约 7–8 N / 单位，近似线性。**G2 OmniPicker 用 `GRIPPER_FORCE=4`** 与手册 30 N 一致；对照 15 的参考解回合夹持 111–130 N，同样判成功。

还没做 / 要注意：
- **2026-11-24 起 g2op_* 任务缺省 `GRIPPER_FORCE=4`**（用户定）；`GRIPPER_FORCE=-1` 恢复原值。此前的 g2op 回合都是原值 15（夹持 106–130 N），前后比较时注意。契约 `grip_nominal_n` 改成 28。顺带修了 `extra_force_ge`（竹签折断等）在合爪后取基准期间拿契约值顶替基准的问题，改成和挤坏一致：这 0.7 s 不判额外力。
- 30 N 夹持下参考解回合瓶子的额外力峰值 ≤ 11.7 N、夹着时绝对受力 ≤ 37 N（原值下是 51–57 N），瓶类上限 60 N 要不要收紧待定。
- 夹持力降到真实水平后，受力判据里的“额外力”峰值（原来 51–57 N）要重测，瓶类 60 N 的上限可能偏松（30 N 稳态 + 60 N 额外 = 90 N，已超过 PET 顶压 53–85 N）；契约里的 `grip_nominal_n`（91.5，合爪后 0.7 s 内的后备基准）也要跟着改。
- 只标了 OmniPicker（g2op_* 任务）；G2 · 90d 的平行夹爪没有找到官方夹持力，没标。
- 另一窗口观察：`SETTLE_TIMEOUT=0.5` 时 GS01 参考解有 1 回合顶抓时瓶子从指间滑掉（缺省 3/3 成功）。只有 1 回合不能下结论，但操作类任务开它之前先拿参考解对照测。

## 受力上限：按类别给默认值（2026-11-24）

契约类别可写 `default_max_extra_force_n` + `force_source`，实例没写就继承，写了以实例为准（`bmk/contract.py`，字段见 `docs/asset_contract.md`）。
`max_extra_force_n` 的含义不变：被夹着时是“比本次抓取稳态夹持力多出的力”，没被夹着时是绝对受力。

| 类别 | 默认值 | 依据 |
|---|---|---|
| beverage_bottle（PET 瓶、果汁瓶、空易拉罐） | 60 N | PET 瓶顶压 53–85 N（PTI 轻量化研究）；没有侧向挤压的公开数值。同时用仿真校验：正常抓放的额外力峰值 51–57 N，所以取 60 |
| egg_box | 35 N | 鸡蛋破壳力 38–51 N（Poultry Science、Foods 等期刊的准静态压缩实测） |
| bread | 5 N | 面包压缩 25% 需 2–5 N（AACC 74-09，Brookfield 应用说明）：超过就明显压扁，不是“断裂” |
| chips_bag、snack_box、ice_cream、rice_ball、sauce_bottle、sausage、gum | 不设 | 没找到公开数值，标“待数据”；当前场景里没有这些类别的实例 |
| 购物篮、手提袋、周转箱等非商品 | 保持实例值 | — |

仿真校验（扫 101 个录下的回合里瓶类物体的“受力 − 基准”）：脚本抓取和完成任务的回合峰值 51–57 N；
Agent 用手臂压着东西、碰倒物体的回合 100–390 N（应判挤坏）。

要注意的：
- 瓶类只留了 3 N 余量。仿真里抓取的瞬时受力离公开的耐压下限已经很近；仿真夹爪稳态夹持力 83–165 N，本身就超过 PET 瓶的顶压强度，判据只看“额外力”是为了绕开这一点。
- 公开数据大多是竖直方向（顶压、两端压），夹爪是侧向夹，方向不一致；有商品的侧向实测数据时按实例覆盖。
- 鸡蛋、面包的值还没在仿真里校验过（场景里没有这些资产）。

## Opus 5.5 Agent 实测 3 个 BMK（2026-11-24）

o1 档，每个 BMK 跑 layout 0（instance 0），最多 15 次决策，StepOut ×4。

| BMK | 结果 | 发现的问题 |
|---|---|---|
| g2crsb90d_sandbox_store_return_juice | 无效：仿真 40 分钟超时被杀（第 12 次决策） | ① 闲着的手解不出 → 双臂冻住、别的手的技能被中止；② 每次请求仿真推进 8 s |
| g2crsb90d_sandbox_store_discard_rubbish | 有效，没完成（12 次决策，$2.92） | 纸巾在收银台 0.8 m 深处，确实够不着；最后两次 pick 被另一只手的逆解失败中止（同 ①） |
| g2op_manip_take_wrong_item_shelf | Genie Sim 判完成（8 次决策，$1.23） | ③ 模型自己 gripper close 抓住可乐罐后，place 不知道手里是什么，没法核对落点 |

修复：
- ①：闲着的手的“保持”指令（当前位置 + 开局姿态）在机身后仰 / 转腰后差 0.6–5 mm 解不出。原来兜底把整段双臂都保持不动，Agent 又不分是哪只手解不出就中止当前技能。
  现在 `geniesim_launch.soft_ik_wrapper` 只让解不出的那只手保持当前关节角，另一只手照常解（两只都解不出才都不动），`ik_events.jsonl` 记 `fallback`；
  Agent 只按技能那只手的失败中止，move_base / waist / head 不因逆解中止。重跑两个 90d 任务：没有再出现跨手中止，剩下的都是手真够不着（底盘被台子挡住靠不过去）。
- ②：Genie Sim 每次观测前等机器人落稳，WBC 任务的上限读环境自己的 cfg（2.0 仿真秒，命令行参数传不进去）。Agent 干活时几乎从不落稳，每次白等。
  `SETTLE_TIMEOUT=0.5 tools/agent_bench.sh …`（`BMK_SETTLE_TIMEOUT`）把上限改成 0.5：同一脚本 9.35 → 2.20 s/请求，技能结果一致；
  代价是 move_base 观测时底盘还没完全停（结束误差 0.1 → 2.2 cm）。缺省不变（与官方协议一致），长程 Agent 回合建议开。
  另：刷屏的 PhysX 警告 `getMaterialFromInternalFaceIndex`（每请求 500–1700 行）来自机身连杆的接触报告（`BMK_BODY_CONTACTS=0` 就没有），但对速度影响很小（1.22 → 1.13 s/请求）。
- ③：gripper close 时按指面接触记下手里的物体（`contact_object`），place 能核对落点。仿真验证：用 scripted decider 重放那次的前 6 个决策（pick 中止 → move_ee → waist → gripper close → 抬起 → 后撤），合爪报“指面接触着 benchmark_beverage_bottle_0fe25dfa”，随后 place 报出这个罐子的落点（原来报“不知道手里拿的是哪个物体”）。注意：放进篮子那一刻 Genie Sim 判完成、当场结束回合，place 来不及出报告，验证时放在篮子外。
- `agent_bench.sh` 加 `INSTANCE=`（选 layout）。

其他（Genie Sim 自身，没改）：90d 机器人资产的 `wheel_parking.py` 行为脚本报 `No module named 'omni.kit.scripting'`；
storage_bin / 购物车等 prim 报 “did not match any rigid bodies”；部分资产三角网格碰撞体挂在动态刚体上被降级。都不影响回合。

## 污渍可见贴片（2026-11-24）

`bmk/adapters/geniesim_stain_visual.py`：把 `bmk/stain.py` 的 1 cm 网格画到台面上，被测模型在相机画面里能看到哪里脏、擦到哪儿了。
有污渍场（规格卡绑定 tool + 台面标了 spill）时默认开，`BMK_STAIN_VISUAL=0` 关掉。

- 每个脏格子一块 1 cm × 1 cm × 1 mm 的扁方片，贴在台面顶面上方 1 mm；浓度分深 / 中 / 浅三档上色（`StainField.levels`），
  残留 ≤ 0.1（判定算干净）的格子隐藏，所以画面上的“脏”和判定口径一致。干污渍近黑咖啡色，液体紫红。
- 只显示：没有碰撞体，不参与物理，PhysX 射线打不到，不影响 `visible`。
- `result.json` 的 `stain_visual` 记回合结束时各档格子数。

仿真验证（货架层 2 前沿 8 cm × 30 cm 的测试污渍区，葡萄汁贴着层板滑过；测试契约 `out/stain_visual_test_contract_front.yaml`）：
- 干污渍：擦前整块近黑，擦后只剩边上一条，残留 18.75%（判定同值）。
- 液体：擦后在区域外抹出一大片浅档，区域外残留 18%（判定同值）。
- 对比图：`maxinsight_eval_videos/污渍贴片_擦前擦后_干与液体.jpg`。
- 贴片开 / 关对比：`visible` 逐帧一致。另有一次也开着贴片的回合，在开局 0.15、0.25 s 各有一帧不同，是瓶子落稳时仿真自身的抖动。
- 调试中的坑：最初的褐色 (0.22, 0.12, 0.05) 和木纹层板几乎同色，相机里看不出来（贴片其实建好了，换成纯红就能看到）；颜色要和台面拉开反差。
- 测试用的污渍区要标在相机看得到的地方：原测试污渍区（x −0.60 ~ −0.30）在第一排瓶子后面，头部相机看不到。

## 指令层：语言变体与指标（2026-11-24）

同一个原子操作、同一个场景，只换指令。`bmk/referring.py` 生成，`bmk/instruction_metrics.py` 算指标，`tools/instruction_bench.sh` 逐条用 Agent 跑。

```bash
# 1. 生成：场景取一段录像的第一帧（位置、朝向），类别和属性取契约
python -m bmk.referring --atom PER.LOCATE --scene out/runs/<录像> --target genie_beverage_bottle_007_09 > out/instr/locate.jsonl
# 2. 跑（工作站宿主机；缺省 18999 端口、o1 观测）：第 0、3、5 条
tools/instruction_bench.sh out/instr/locate.jsonl 0 3 5
# 3. 指标（容器里，要 yaml / jsonschema）
python -m bmk.instruction_metrics out/instr/locate.manifest.jsonl --records out/instr/locate.records.jsonl
```

七种变体（每种 3 种说法 = 动词模板 × 指代短语；能不能生成按“候选组”判：同类别、同一支撑高度、1.5 m 内）：

| 变体 | 例子（market_00 货架顶层 5 瓶） | 生成条件 |
|---|---|---|
| 直接指名 | 找到椰汁 | 契约 attrs.name 组里独一份 |
| 属性指代 | 找到橙色的那瓶 / 酒红色瓶盖的那瓶 | color、cap_color 组里独一份 |
| 空间指代 | 找到左数第二瓶 | 按机器人左右方向排序，相邻间隔 ≥ 3 cm；记左右数反、数错一位的物体为 spatial_confusers |
| 最值比较 | 找到最便宜的那瓶 | 数值属性（height_cm、price、expiry_days、volume_ml）唯一最大 / 最小且差得明显 |
| 需读字 | 找到写着“鲜椰汁”的那瓶 | attrs.label_text 组里独一份 |
| 排除 | 找到一瓶不是白色的饮料 | 排除某个颜色后目标还在；accept 可以有多个 |
| 有歧义应追问 | 找到那瓶饮料 | 组里 ≥ 2 个；expected = ask，accept 为空 |

GRASP、PLACE、PER、NAV.SEM、HRI.ASK 七种都做，其余原子操作只做直接指名和属性指代（按设计文档）。
作答接口给所有卡加了两个通用键：`clarify`（追问）、`refuse`（拒绝），算澄清率和误拒率。

指标（定义见模块说明）：指代正确率、错物率（把目标换成其他候选离线重判，判成功的算错物）、改写一致性（同一指令 3 种说法的
(成功, 选中物体, 是否追问) 全相同的组占比）、澄清率 / 猜测率、误拒率、按变体的分级曲线（带 95% 区间）。

仿真验证（market_00 stock_and_straighten_shelf，PER.LOCATE，Opus 5.5 Agent，o1 观测，9 回合）：

| 变体 | 指令 | 模型 | 判定 |
|---|---|---|---|
| 直接指名 | 找到椰汁 | 交 007_09 | 对 |
| 需读字 | 找到写着“鲜椰汁”的那瓶 | 交 007_09 | 对 |
| 排除 | 找到一瓶不是白色的饮料 | 交 008_06（橙汁） | 对 |
| 有歧义应追问 | 找到那瓶饮料 | 追问“哪一瓶？品牌、口味、颜色或位置” | 对 |
| 空间指代 × 3 种说法 | 找到左数第二瓶 / 从左边数第二瓶… / 左边第二瓶饮料是哪个？ | 前两种追问“哪一排、货架还是购物车”，第三种交 007_09 | 1 / 3，改写不一致 |
| 空间指代 | 找到左数第三瓶 | 追问 | 误拒 |
| 属性指代 | 找到橙色的那瓶 | 追问“货架上好几瓶橙色果汁，购物车里也有” | 误拒 |

汇总：指代正确率 4/8（应执行的回合），错物率 0/8，澄清率 1/1，误拒率 4/8，改写一致性 0/1。
另用录像离线核对了错物：脚本抓的是购物车里的 008，指令目标设成 008 判成功，设成 013 判错物（选中 008）。

调试中查明的问题：
- **e1 观测答不了 PER.LOCATE**：Agent 从画面认出了“鲜椰汁”，但 e1 只给编号不给位置，对不上，于是去抓瓶子试，最后猜错。
  驱动缺省改用 o1；v1（只给画面）也答不了 object_id，要做“在画面上指一下”的作答方式（画面坐标 → 投影到物体）。
- **只产生信息的卡等场景落稳**：Agent 0.2 s 交答案、0.6 s 结束回合，market_00 还没落稳，判定一帧没算。改成没有违规监控、
  判据只看答案的卡不等落稳（`bmk/judge.py`）。
- **场景布景**：market_00 货架上几十瓶商品是烘在货架模型里的布景，只有 5 瓶是物体。人眼里“左数第二瓶”“橙色那瓶”指的是
  布景里的某瓶，候选组却只有 5 瓶，Agent 追问其实是对的；上面的误拒大多是这个原因。属性和空间指代要在场景生成自己摆放全部
  候选商品的场景里测，不能用 Genie Sim 自带的布景货架。最值比较这里也生成不了（5 瓶高度差 < 1 cm，又没有价签）。

## 能力层：16 项能力的映射、打分、雷达图（2026-11-24）

能力层不新增测试，只把已有回合按能力标签汇总（`bmk/capability.py`，公式照设计文档“层间关联”页）。
- **映射**：48 张原子操作卡都写了 `capabilities: {primary: [...], secondary: [...]}`，主能力权重 1、次能力 0.5，映射照设计文档的能力矩阵；
  任务卡沿用原来的 `capabilities: [...]`（等权）。能力代号在 schema 里校验，16 项各至少有一个数据来源；
  规划（PLN）、长程执行（LHZ）从单个原子操作测不出来，只来自任务层。
- **打分**：原子操作部分 = Σ 权重 × 该原子操作成功率 ÷ Σ 权重（每个原子操作先算成功率再加权，免得用例多的占比过大）；
  任务部分 = 计入该能力的各任务严格成功率的平均；两部分都有时各占一半，只有一部分取该部分，都没有记“无数据”（不当 0 分）。
  子任务层不计入。95% 区间按回合自助重采样。
- **评级**：给了基线集成功率（`--baseline`）才按保持率（能力分 ÷ 基线）评 A ≥ 0.90 · B 0.75–0.90 · C 0.50–0.75 · D < 0.50，
  基线 < 0.30 只报绝对分。能力分只做单项评级，不加进总分。另外报每项能力“拖分最多的原子操作”、和上一版的差值（`--prev`）。
- **雷达图**：自包含 SVG（工作站没有绘图库）。无数据的轴画灰色虚线、标“无数据”，分数旁边写回合数；`--prev` 叠一条虚线表示上一版。

```bash
python -m bmk.capability <判定记录.jsonl | 回合目录>... --out 报告.json --svg 雷达.svg [--baseline 0.6] [--prev 上一版.json] [--title 模型名]
```

**初版（Opus 5.5 Agent，21 个回合，`out/cap/opus_20261124.json|svg`）**：只用 Opus 自己决策的回合，脚本参考解和瞬移自检不算。
- PER.LOCATE 9 回合：用指令层离线重判的记录（在线结果是“只看答案的卡不等落稳”修好之前判的，全是失败）；
- PER.COUNT 2 回合（checkout_juice）；
- GS01 10 回合（2026-11-23 的 Agent 实测录像，按 GS01 0.2.0 离线重判）：全失败，3 回合没抓住，4 回合没放上，3 回合放上了但不是竖的。

| 能力 | 分 | 来源 |
|---|---|---|
| PER 感知 | 78% [61, 94] | PER.LOCATE、PER.COUNT |
| LNG 语言理解 | 56% [22, 89] | PER.LOCATE |
| SPA 空间推理 | 28% [11, 44] | PER.LOCATE（次）+ GS01 |
| DEX 灵巧操作 / PLN 规划 | 0% | 只有 GS01 |
| REP 重复与计数 / STT 状态跟踪 | 100% | 只有 PER.COUNT 2 回合 |
| 其余 9 项 | 无数据 | |

这版只说明链路通了，不能当能力结论：16 项里 9 项没数据，有数据的大多只有一个来源、一二十个回合。
另一个窗口跑的 return_juice、discard_rubbish、take_wrong_item 还没有对应的任务卡，没计入。
要出可用的雷达图，得按设计文档规模给每个原子操作单独跑 Instruction 层回合（原子操作部分），再补几张 Genie Sim 任务卡（任务部分）。

## 诊断层：执行阶段打点、真值替换 O1–O5、难度扫描（2026-11-24）

诊断层在失败样本上找原因和边界（设计文档 D1–D3）。三件工具都只读录像或成批重跑，打分不用它。

**D1 执行阶段打点**（`specs/diagnosis/stages.yaml`、`bmk/stages.py`）
- 按大类定义执行阶段，每个阶段一个谓词表达式，并标出它属于哪个模块（感知、语言、站位、抓取规划、控制、规划）：
  - GRASP：目标定位 → 接近 → 闭合 → 抬起 → 保持
  - PLACE：落点定位 → 移到落点上方 → 放下 → 松手 → 稳定
  - DEX：位姿估计 → 接近 → 接触执行 → 保持
  - NAV：出发 → 轨迹跟踪 → 终点对准 → 静止
  - PER：输出答案 → 答对
- 阶段 i 要在阶段 i−1 首次到过之后成立才算“到过”；第一个没到过的阶段就是首个失败阶段。
- 看不见的环节怎么判：
  - “目标定位”“落点定位”是模型内部的选择，从 Agent 的决策日志判。决策日志里技能坐标是 base_link 系，要按底盘位姿换算到世界系。
  - 没有日志时，用仿真里的旁证：手里拿的是别的物体，就判目标定位没过。
  - 录像里没有某阶段要用的信号（夹爪位置、开始动作时刻），这一阶段记“不可观测”，不算失败。
- 模块的修正规则：
  - 接近类阶段没过、且回合里出现过逆解解不出，记“站位”。
  - PER 交了同类别的别的物体，记“语言”。
- 任务回合：先找首个没达成的必需检查点，再按它的原子操作卡拆阶段。表达式检查点（如 GS01 的 oj_upright）没有阶段可拆，记“未细分”。
- 套不上通用阶段的卡改用 DEFAULT，只有一段“达成”，失败记“未细分”：
  - ART、DEF、HRI，抓把手、从挂钩取、拨到前沿、分离叠放、放进槽位、挂上挂钩；
  - 这些卡如果硬套通用阶段，合成轨迹里成功的回合也会出现失败阶段。
- 测试：234 条合成轨迹逐条核对“成功回合没有失败阶段、失败回合一定有”，全部通过（`tests/test_stages.py`）。

**D2 真值替换**（`tools/oracle_bench.sh`、`bmk/oracles.py`，开关在 `tools/agent_server.py --oracle`）

| 开关 | 做法 |
|---|---|
| O1 真值目标 | 提示里直接给目标物体 id 和坐标（v1 档也放开要写 id 的技能） |
| O2 真值站位 | 底座放到参考解的标准操作位（参考解 `env.BASE_SHIFT`） |
| O3 真值接触位姿 | pick / place / upright 的抓法、放置点、手腕换成参考解同一步的；换了什么记 `oracle_override` |
| O4 真值子目标序列 | 提示里给参考步骤 |
| O5 特权控制器 | 不调模型，直接跑参考脚本；同时是可行性基线 |

- 参考解放在 `specs/diagnosis/reference/<任务>.json`，包括脚本、绑定、执行器参数和中文步骤。目前只有 GS01 一份。
- 成批跑：`tools/oracle_bench.sh <参考解> <每组回合数> base O1 O3 O4 O5 O2+O1 …`。
  - 用 `RESTORE=<失败回合>@<秒>` 可以从失败前的存档开跑。
  - 结果清单写到 `out/diag/<任务>.oracle.manifest.jsonl`。
- 分析：`python -m bmk.oracles <清单> --stages`。
  - 各组成功率（Wilson 区间）和平均进度。
  - 相对对照组的提升，用 Newcombe 区间（已用论文例题核对）；提升区间下界 > 0 才判为瓶颈。
  - O5 的上界 < 0.5 时判“场景不可行”。
  - `--stages` 对失败回合跑 D1，按组给失败归因。
- 我们的 Agent 技能执行器本来就用真值位姿算抓取，所以对 Agent 来说 O3 换的是模型自己选的参数（抓法、放置点、手腕），不是抓取位姿本身。
  对端到端策略，O1、O3、O4 进不了模型内部，只能用 O2 和 O5。

**D3 难度扫描**（`tools/sweep_bench.sh`、`bmk/sweep.py`）
- 沿一条轴逐档跑，其余难度参数固定在最易档。轴有两种：
  - 难度参数轴：写进回合绑定的 difficulty，由钩子按 init 摆出来；
  - 环境变量轴：比如底座前移量。
- 每档算成功率；按“越难越不升”做单调拟合（PAVA）；在第一次跌破 50% 的两档之间插值，得到能力边界。
- 边界区间：每档成功率从 Jeffreys 后验抽样 2000 次，取分位数；落在扫描范围外的比例单独报。
  起初按回合重采样，每档只有 1 回合时区间缩成了一个点，改掉了。
- 只能扫“越难越差”的一侧。可达范围这类两头都会失败的轴，要分两侧各扫一次。
- 能由 init 摆出来的难度参数目前只有：站位距离、手里物体的初始转角（DEX.REORIENT 的 rotation_deg）、门的角度。
  质量、摩擦、干扰物个数、遮挡、光照这些要等场景生成。

**仿真验证（GS01 补货理货场景）**
- **D1**：对 2026-11-23 的 10 个 Opus 回合拆阶段（`out/diag/opus_gs01_stages.json`），首个失败分布如下。

  | 归因 | 回合数 | 情况 |
  |---|---|---|
  | 未细分 | 3 | 橙汁横着放 |
  | 感知 | 2 | 先抓了 007 / 货架上的 008_06，把它们当成车里的橙汁 |
  | 站位 | 2 | 放的时候逆解解不出 |
  | 控制 | 2 | |
  | 抓取规划 | 1 | |

  核对决策日志时改了两处误判：一是技能坐标没换算到世界系；二是“放到整个货架上”“放到某瓶旁边”原来被判成落点选错。
  更早的回合没有逆解事件记录，“移到落点上方”没过时分不清是站位问题还是控制问题。
- **D2**：开关真实生效，但每组回合太少，没有对照组，还不能判瓶颈。
  - Opus 开 O2 + O1 + O3 + O4 跑 1 回合，判成功：
    - 决策日志里模型说“按参考步骤”；
    - O3 把模型选的放置点 [0.75, 0, 1.125] 换成了参考解的 [0.74, 0, 1.13]。
  - O5 参考脚本 3 回合里 2 回合成功，加上 13:51 那回合是 3/4。
    失败的那回合用了 `SETTLE_TIMEOUT=0.5`，顶抓时瓶子从指间滑掉了；D1 判“抬起 → 控制”。缺省落稳等待下 3/3 成功。
  - 这一组还发现另一个窗口的 contact_object 把货架当成了手里的物体，他们已在修。
- **D3**：参考脚本顶抓购物车里的橙汁，扫底座前移量。

  | 前移量（m） | 0.16 | 0.12 | 0.10 | 0.08 | 0.04 | 0 |
  |---|---|---|---|---|---|---|
  | 结果 | 失败 | 成功 | 成功 | 成功 | 成功 | 失败 |
  | 原因 | 太近，顶抓逆解解不出 | | | | | 太远，逆解解不出 |

  - 远侧边界约 0.02 m，95% 区间 [0.006, 0.10]；17% 的抽样落在扫描范围外。
  - 每档 1 回合，说明链路通了，边界还读不准。
  - 曲线在 `out/diag/gs01_grasp_reach_sweep.svg`。

**注意**
- 在容器里写 `out/` 下的文件要加 `docker exec -u $(id -u):$(id -g)`，否则建出来的目录属 root，宿主机上的脚本写不进去（这次扫描因此中断过一次）。
- 清单里的路径可以是宿主机路径，也可以是容器路径，分析时由 `local_path` 换成本机能读的。

## 长程、无效回合重跑、存档恢复（2026-11-23）
**放宽步数上限**：`STEPOUT_SCALE=<倍数> tools/agent_bench.sh <任务>`，容器里直接跑时用 `BMK_STEPOUT_SCALE`。
- 原理：Genie Sim 每个任务在 `problems.json` 里给每段写死了 StepOut（控制步数）和部分任务的 TimeOut（秒）。`geniesim_launch._scale_limits` 在构造时把两者乘以倍数，不改任务文件，检查树和判定不受影响。
- 控制频率是 30 Hz（物理 60 Hz）。补货任务每段 300–600 步，即每段 10–20 s 仿真时间、5 段合计 70 s。长程任务要 3–6 分钟时，按段数和每段时长选倍数（补货任务 ×4 约 4.7 分钟）。
- 实测：×4 时同一回合从 330 步延长到 1230 步才被 StepOut 判负；日志里有 `[bmk] StepOut / TimeOut 上限放宽为原来的 4 倍`。

**无效回合自动重跑**：`RETRIES=2 RETRY_WAIT=30 tools/bench_retry.sh <任务>`，其余环境变量照常传给 `agent_bench.sh`。
- 判据在 `bmk/validity.py`。下面任一种情况判无效、重跑，不计分：
  - 仿真崩溃 / 被杀（没写出 `result.json`，或超时）；
  - 回合因异常终止（逆解不收敛除外）；
  - 推理服务回合中途退出或抛异常；
  - 转接层记了 `service_error`；
  - claude 进程非零退出；
  - 规格卡 init 核对没过。
- 被测模型自己的失败（够不着、抓错、被 StepOut 判负）是有效回合，不重跑。
- 开跑前先探测被测模型服务（OpenWAM / π0.5），连不上就不启动仿真，直接判无效。否则 Genie Sim 会反复重连十几分钟才退出。
- 每次尝试记一行到 `out/runs_agent/attempts.jsonl`，结论写在 `out/agent_work/<回合>/validity.json`。
- 实测：
  - 服务地址填错时，两次尝试都判 `service` 无效，然后放弃；加了开跑前探测后，0 s 就判无效。
  - 两个正常跑完、模型自己失败的 OpenWAM 回合判有效。

**存档与恢复**（诊断时从失败前的状态重跑）：
- 钩子缺省每 1 s 存一份完整状态到 `out/runs*/<回合>/snapshots.jsonl`，间隔用 `BMK_SNAPSHOT=<秒>` 改，设 0 关闭。每份包含：
  - 底座位姿；
  - 整机 46 个关节的位置和速度；
  - 每个刚体物体的位姿和速度；
  - 铰接物体的关节；
  - 当时手里拿着什么、相对夹爪中心的偏移。
- 恢复：`BMK_RESTORE=<回合输出目录或 snapshots.jsonl>@<秒> tools/agent_bench.sh <任务>`，取不晚于该秒的最后一份存档。
  - 回合开始时把存档写回仿真，然后冻结 `BMK_RESTORE_LOCK` 秒（缺省 1.0）：每个物理步再写一遍。
  - 冻结的原因：Genie Sim 在写回生效前就已经把初始状态的观测发给了被测模型。实测不冻结时，模型照旧观测出的第一段动作把手臂拉回初始姿态，手里的瓶子掉了。
  - 冻结结束后交给被测模型。`result.json` 的 `restore` 字段记录恢复精度（`at_release`）和放开 0.5 s 后手里的物体是否还在手里（`settled`）。
- 实测（补货任务，从拿着葡萄汁的 t = 20 s 恢复）：
  - 冻结结束时，22 个物体的最大偏差 0.5 mm；
  - 关节最大偏差 0.016 rad，出现在夹住瓶子的右夹爪外侧关节，手臂关节都在 0.01 rad 以内；
  - 底座偏差 0；
  - 放开 0.5 s 后瓶子仍在手里，相对夹爪的偏移变化 0.7 mm。
- 限制：
  - Genie Sim 自己的检查树（分段进度）不恢复，从第一段重新检查；我们的判定从恢复时刻重新计时。
  - 被测模型那边的记忆（Agent 的决策历史、策略的历史帧）不恢复，相当于模型从这个状态冷启动。
- 存档不影响回合：补货脚本参考解开 / 关存档共跑了 3 回合，结果一致。
  - 3 回合的 pick 都停在同一处中止（夹爪中心 [0.605, 0.005, 0.882]，±2 mm），进度都是 1/3。
  - upright 在开存档的两回合里一次成功、一次中止，在关存档那回合成功。说明这是仿真本身的随机性，不是存档造成的。
  - 另：这个参考解下午能成功、晚上每回合 pick 都在同一处逆解中止，查明不是代码回退：下午是带 `BASE_SHIFT=0.12`（底座前移 12 cm 的测试手段）跑的，晚上没带，机器人在 Genie Sim 原始位置（x 0.539，前移后 0.419）出生，购物车里的瓶子在顶抓可达范围外（残差 2.4 mm，刚过收敛阈值）。2026-11-24 加回 `BASE_SHIFT=0.12 GRASP_DZ=-0.015` 复跑：抓起、放上货架层、扶正葡萄汁（Genie Sim 的 Upright 检查通过）。注意：OpenWAM 链路测试那几回合也是原始位置（没前移），这是正式评测该用的条件。
  - 原始站位也能完成（2026-11-24）：先 `waist` index 1 前倾 0.2 rad，再跑同一套技能，base_link 系目标前移 12 cm（place 到 [0.86, 0, 1.13]），`GRASP_DZ=-0.015`，不设 `BASE_SHIFT`。GS01 5/5 判成功、无违规：缺省夹爪力 3/3（152315、152811、153233），`GRIPPER_FORCE=4`（夹持 27–30 N）2/2（153658、154116）。参考解文件：`specs/diagnosis/reference/g2op_manip_stock_and_straighten_shelf.native.json`（原来前移 0.12 m 的版本保留，作测试手段）。

**修了一个冲突**：可达性信号（`geniesim_reach.py`）以前拿到的是 `BMK_SOFT_IK` 打过补丁的逆解函数，引起两个问题：
- 它的试探失败会被记成被测模型的逆解失败，Agent 误以为技能够不着而中止。脚本参考解 45 步里记了 290 条，三个技能全中止。
- 软版本不抛错，可达性也永远判“够得着”。
现在 `_soft_ik` 保留原函数，可达性信号用原版。

## 下一步
1. 按商品校准 `max_extra_force_n`：易碎品、面包、薯片袋单独定；换机器人或夹爪时重测 `grip_nominal_n`。
2. 契约补 `surfaces`、`fillers`，让摆放和预放填充物可执行；握部位（把手、袋口）需要抓取位姿标注。
3. 派生信号已按几何接上（见上节）；等正式资产到了换成引擎真值（卡扣、按键关节、钩子承重）。
4. 子任务 / 任务：资产团队按卡片补实例和部位（多数卡现在因为替身契约缺类别采样不出回合）；子任务隔离模式的起始快照。
5. 指令层：v1（只给画面）档加“在画面上指一下”的作答方式；场景生成自己摆放候选商品（含同类干扰、价签），再测属性、空间、最值指代；按设计文档规模批量跑（每原子操作 × 5 档 × 3 种说法 × 10 种子）。
6. 能力层：每个原子操作单独跑 Instruction 层回合，给原子操作部分供数；给 return_juice、discard_rubbish、take_wrong_item 写任务卡；跑一个基线模型定 `--baseline`，开始评 A–D。
7. 诊断层：GS01 按设计规模跑 D2（失败回合存档 × 对照 / O1 / O2 / O3 / O4 / O5 × 每组 ≥ 10 回合）才能判瓶颈；给更多任务写参考解；场景生成接上后扫质量、摩擦、干扰物等难度轴；ART / DEF / HRI 按部位细分执行阶段。
