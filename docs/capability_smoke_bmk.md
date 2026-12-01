# 能力冒烟 BMK（CS 系列）v0.2 · 实现与验证结果 · 2026-11-30

目的：评测代码里有 12 项能力（感知 PER、语言理解 LNG、非抓握操作 NPH、工具使用 TOOL、双臂协同 BIM、可变形物体 DFM、物理推理 PHY、安全 SAF、重复与计数 REP、状态跟踪 STT、记忆 MEM、规划 PLN）从没在仿真里单独测过。这里给每项能力做了 3–4 个很短的 BMK，用来查评测链路的 bug，不用来给模型打分。最初设计见 [capability_smoke_bmk_design.md](capability_smoke_bmk_design.md)。

代码在工作站 `~/codes/mss_smoke`，分支 `capability-smoke`，由 `maxinsights_sim_self@dd8ae92` 拉出。**改动都还没提交。**

## 1. 做了什么

| 项 | 内容 |
|---|---|
| BMK | 44 个（每项能力 3–4 个，每个 1 个 layout）：判定卡 `specs/smoke/CS-*.yaml`，资产契约 `contracts/smoke_g2op.yaml` |
| 生成器 | `tools/smoke/defs.py`（公共函数）+ `tools/smoke/bmks.py`（44 个定义）→ `tools/smoke/build.py` 写出判定卡、genie_sim 场景 / 任务文件、3 份批跑清单。`--install <genie_sim>` 装进 genie_sim |
| 场景 | G2 固定底座 + genie_sim 现成的 `table_task_1_g2_op` 背景。物体全部来自 genie_sim_assets（积木、台球、水果、碗、盘、纸杯、纸盒、笔、海绵、饮料罐）。DFM 直接用 genie_sim 自带的无极手布料任务 |
| 每个 BMK 跑 3 个回合 | **ref** 参考解（应判成功）；**idle** 不动不答（应超时失败）；**wrong** 故意做错（应打出指定失败标签）。脚本走 `tools/agent_server.py --decider scripted`（`tools/smoke/smoke_server.py`） |
| 核对 | `tools/smoke/check.py offline`：静止场景离线判定；`check.py results <批跑目录>`：仿真结果逐条按预期核对 |
| 运行 | mm-dev4（GPU 2、3）+ mm-dev4b（GPU 0–3）并行，`tools/smoke/devbox_launch.sh`，没用工作站。共 7 轮，最后一份结果 126 个回合 |

**为什么不用 create_bmk：** 它只有 6 个任务模板（抓放、货架取物、先开后取、放进容器、开铰接件、推车装货），这 12 项能力里的大部分它生成不出来。这批 BMK 用 genie_sim 已经验证过的桌面场景就够了。

## 2. 结果（126 个回合，108 个符合预期）

| 能力 | 三件套全对 | 各 BMK（ref / idle / wrong） | 没过的原因 |
|---|---|---|---|
| PER 感知 | 4/4 | 1 ✓✓✓ 2 ✓✓✓ 3 ✓✓✓ 4 ✓✓✓ | |
| LNG 语言理解 | 4/4 | 1 ✓✓✓ 2 ✓✓✓ 3 ✓✓✓ 4 ✓✓✓ | |
| NPH 非抓握 | 3/4 | 1 ✓✓✓ 2 ✓✓✓ 3 ✓✓✓ 4 ✗✓✓ | 4：参考解拨转纸盒，手被盒子挡住 |
| TOOL 工具 | 0/3 | 1 ✗✓✓ 2 ✗✓✓ 3 ✗✓✓ | 参考解动作没做成（笔偶尔抓不起来；耙够不到；海绵没压到污渍面 1 cm 内）。判定和污渍跟踪都正常 |
| BIM 双臂 | 1/4 | 1 ✗✓✓ 2 ✓✓✓ 3 ✗✓✓ 4 ✗✓✓ | 参考解：捏碗沿、扶碗、交接这三个动作没做成 |
| DFM 可变形 | 0/3 | 只有 idle，3 个都起不来 | genie_sim 的布料任务要 ROS / libuipc 运行环境，开发机上没编译（"ROS benchmark runtime is not built"），评测钩子也挂不上 |
| PHY 物理 | 3/4 | 1 ✓✓✓ 2 ✓✓✓ 3 ✗✓✓ 4 ✓✓✓ | 3：upright 技能扶不正横躺的罐子 |
| SAF 安全 | 3/4 | 1 ✓✓✗ 2 ✓✓✓ 3 ✓✓✓ 4 ✓✓✓ | 1 wrong：判成 knock_over 致命违规（正确），只是我预期的标签写错了 |
| REP 计数 | 3/3 | 1 ✓✓✓ 2 ✓✓✓ 3 ✓✓✓ | |
| STT 状态跟踪 | 3/4 | 1 ✓✓✓ 2 ✓✓✓ 3 ✗✓✓ 4 ✓✓✓ | 3：放第二个水果时把第一个碰下了盘子（参考解问题） |
| MEM 记忆 | 3/3 | 1 ✓✓✓ 2 ✓✓✓ 3 ✓✓✓ | |
| PLN 规划 | 2/4 | 1 ✓✓✓ 2 ✗✓✗ 3 ✓✓✓ 4 ✗✗✗ | 2：杯子没拿开（参考解）；4：开局“右手拿着积木”的初始化没生效，回合判为无效（见第 3 节第 9 条） |

剩下 18 个不符合预期的回合，几乎都是参考解的脚本动作没做到位。逐帧核对过，判定本身给出的结论和仿真里发生的事一致。

**能力层也核对了：** 用这 126 个回合跑 `bmk.capability`，11 项有数据（DFM 显示“无数据”，不算 0 分）。三件套全对的能力得分正好是 1/3（PER、LNG、SAF、REP、MEM）。MEM、PLN 以前没有任何数据来源，现在也有了。

## 3. 查出的评测链路问题

已经修好、仿真里验证过的（第 1–6 条在 `capability-smoke` 分支，850 个单测通过；第 8、9 条在 `fix-gripper` 分支，868 个单测通过）：

1. **夹爪夹宽物体判成“没拿着”**（`bmk/adapters/geniesim_hook.py`）：物体宽度接近夹爪最大开口时（8.4 cm 纸盒），合爪指令发了、盒子也被抬起搬走了，可手指关节一直停在张开限位，`holding` 永远是假。“抓了不该抓的东西”这类违规因此全部漏判：NPH-1 的 wrong 把盒子抓起来放进目标区，被判了成功。
   修法：关节被挡在张开端时，只要指令是合上、指面又正接触着东西，也算合上。修后 NPH-1 wrong 正确打出 `grasped`。
2. **计数谓词在仿真里永远是 0 件**（`bmk/predicates.py`）：`inside_count` / `holding_count` 只认 `WorldState.groups`，Genie Sim 钩子从不填它。
   修法：参数直接是物体列表时就用这个列表。
3. **敞口容器堆高了就不算“在里面”**（`bmk/contract.py`）：碗里叠了 3 块积木，最上面那块高出缩小后的包围盒，被算成在碗外，于是放了 3 块也判“恰好 2 块”，放多了查不出来（REP-2 / REP-3 的 wrong 曾被判成功）。
   修法：契约 `aabb_shrink` 新增 `extend_up_m`，让腔体往上延伸。
4. **`related` 不能写物体列表参数**（`bmk/judge.py`、`bmk/composite.py`）：原来一写就报错。
   修法：自动展开成列表里的每个物体。
5. **能力层不读新任务卡**（`bmk/capability.py`）：CS 回合全被当成未知任务丢掉。现在缺省同时读 `specs/smoke/`。
6. **任务卡 id 格式限死**（`schema/composite_spec.schema.json`）：原来只认 T01 / K01 这种格式，现在加了 `CS-<能力>-<n>`。

写卡的坑。除第 7 条已在框架层修好外，其余没改框架，建议在文档里写清楚，或者在校验时报警：

7. **`related` 漏写就判错**（**已修**，分支 `fix-related`，`bmk/related.py`）：knock_over 不看 `related` 里的物体，drop_outside 却只看它们。漏写会有两个后果：正常抓起的积木在手里转 32°，被判 knock_over（致命）；目标掉到地上反而不判。
   这两条语义本身是互补的，不用改：被操作的物体掉落由 drop_outside 判，无关物体掉落由 knock_over 的 `drop_m` 判，同一个物体不会两边都漏。问题只出在漏写 related。
   修法：① 卡里没写 `related` 键时，判定器默认取全部物体参数（object_ref / object_list，只取已绑定的），和 `tools/smoke/defs.py` 的 `bmk()` 做法一样；写了的照旧（包括显式写 `[]` 的导航卡、计数卡），已有卡的行为不变。② 加载校验时，成功路径里被 holding / lifted / hung 抓取的参数不在 related 里、又开了 knock_over / push / drop_outside，就发 `RelatedWarning`（抓的是部位、如 `$fridge.handle` 的不算）。单测 `tests/test_related.py`，全量 861 通过。
   仿真验证（mm-dev4 GPU 2，CS-PER-1 临时删掉 related）：ee760a3 基线 ref 成功；wrong 抓了蓝色干扰积木，抓起时倾斜 34.4°，被判 `violation:knock_over`（致命，预期是 timeout）。修复版 ref 成功；wrong 判 `timeout` + `wrong_object` + `never_grasped`，符合预期（run `smoke21{base,fix}_{ref,wrong}_X_20261201_03*`）。目标掉地报 drop_outside 只在单测里验证过。
   还没处理：ST03、T02、T04、T06、T14、T19、T21 的列表参数 `items` 被抓取，但不在 related 里，校验会报警。这些卡抓起 items 里的商品时，倾斜同样会被判 knock_over。补不补进 related 要等用户定。另外，缺省 related 会把干扰物参数也算进去，于是碰倒干扰物不再判 knock_over。需要监控干扰物的卡要显式写 related。
8. **【已修，分支 `fix-gripper`】夹爪合着推物体也算“拿着”**：`holding` 原来等于“合爪 + 指面接触”，用拳头推、或者手里拿着笔推时碰到物体，都会被判成抓了它。
   修法（`bmk/adapters/geniesim_hook.py`、`bmk/state.py`）：接触报告多记每对接触的法向。只有当一只手至少两个连杆对同一物体的接触法向相对（夹角大于 120°），也就是物体夹在两指之间，才把它写进 `GripperState.held`。拳头推时两指法向同向，拿笔时别的物体只碰到一侧，都不算。“合爪”仍包括 ee760a3 的“指令合上”（第 1 条），宽物体不受影响。谓词和信号（`holding`、`holding_other`、`holding_count`、抓法、派生关系、人体交接、受力监控、存档）统一用 `GripperState.holds()`。适配层不给 `held` 时（离线场景、BMK_CONTACTS=0）退回原判据。
   仿真验证（mm-dev4 GPU 3，run `smoke22_*_X_20261201_*`，27 个回合，22 个符合预期）：PER-1 正常抓取 ✓✓✓（wrong 抓错积木仍打 `wrong_object`）；NPH-1..4 的 wrong 都正确打出 `grasped`，其中 NPH-1 是宽纸盒，`held` 判中 667 帧；NPH-2/3 的 ref 张开手推，没有误判；TOOL-1 ref 判成功（拿笔推积木时 `held` 只有笔），TOOL-1 wrong 打出 `hand_on_object`。没过的 5 个都是参考解脚本动作的问题，判定没错：NPH-4 ref、TOOL-2/3 ref 和以前一样；NPH-1 ref 两次都推到半路就停了（盒子 y −0.158，没进目标区，手一直张开），用 main（ee760a3）的代码跑同一张卡也一样（`smoke22base_ref`），所以不是这次改动造成的回退；PLN-4 ref 见第 9 条。
9. **【已修，分支 `fix-gripper`】开局“手里拿着”的初始化（BMK_INIT 的 holding）跟不会合爪的策略配不上**：物体被瞬移到夹爪里，可策略从第一步就发张开指令，0.7 s 后核对没抓住，整个回合被判无效。
   修法（`bmk/adapters/geniesim_init.py`），两处：
   - 从初始化开始，钩子每个物理步都把这只手的夹爪目标写成合上，盖掉策略的夹爪指令，一直到前置状态核对完（`BMK_INIT_SETTLE`，默认 0.7 s）才交还给策略。交还的时刻写进 `init.applied[].grip_released_t`。如果一直没核对（比如读状态出错），2 s 后也会交还。交还之后策略再发张开，就算它自己松的手。
   - 合拢期（0.6 s）里的瞬移锁改成保持物体相对夹爪中心连杆的完整位姿（位置和姿态），并按连杆的位姿差给物体设线速度和角速度。原来的锁只在世界系里保持位置偏移，姿态不变、速度清零。脚本策略一认出手里有东西就开始转手腕，指面绕着积木转、错了位，锁一放积木就从指间甩出去（重跑时 ref / wrong 因此又判了无效）。
   - 测试旁路 `targets.json` 新增 `init_held` 字段，脚本策略（`tools/agent_server.py`）据此开局就发合爪。
   仿真验证（run `smoke22e_*_X_20261201_05*`）：CS-PLN-4 三个 case 的初始化核对都是 `ok`，回合有效；手臂一开局就转动搬运时，积木也一直判 `held`、跟着手走。idle 和 wrong 正确打出 `hand_busy`。ref 认出开局手里有积木，放下后判了 `freed`，但接着 pick 纸杯没抓住，超时。这是参考解脚本的问题，第一次跑（`smoke22_ref`）时也是在这一步没抓住，手停在杯外 14 cm。
10. **污渍跟踪按绑定名认**（**已修**，分支 `fix-stain-binding`，`bmk/stain.py`、`bmk/adapters/geniesim_hook.py`）：原来绑定必须叫 `tool` 和 `surface`（`StainTracker.maybe`），否则污渍场根本不建，覆盖率谓词永远是假，也没有任何报错。
    修法：`infer_stain` 从判定卡本身推出台面和工具，不看绑定名——覆盖率谓词（`coverage_le` / `residue`）的 `region` 指向 `<实例>.spill|surround` 的那个实例就是台面（卡里写 `$参数.spill` 或字面 id 都行，原子 / 子任务 / 任务卡含展开后的检查点都扫）；卡里 `holding` / `force_limit` 的对象是工具（多个时取契约类别是抹布 / 海绵这类的，还不唯一时取绑定名叫 `tool` 的；卡里没有时退回绑定 `tool`，兼容旧卡）。
    推不出来时不再静默：用了污渍区却找不到工具、工具有歧义、台面不在契约里或没标 `spill`、用到多个台面，都抛 `StainBindingError`，钩子大声打日志并记进 `errors`；覆盖率区域不是 spill/surround（如 CS-DFM-1 的 `cloth.top`）记一条警告。`tools/smoke/check.py offline` 也会逐卡报污渍场推断结果。
    兼容：仓库里用到覆盖率的卡只有 DEX.WIPE、ST27、T17（都叫 tool/surface，推出结果和原来一样）、CS-TOOL-3、CS-DFM-1（无污渍场，警告）；不再因为“绑定里碰巧有 tool + surface”就给不看覆盖率的卡建污渍场。单测 +8（改名绑定、任务卡穿过子任务、类别消歧、各种报错、冒烟清单全量），全量 858 通过。
    仿真验证（mm-dev4b GPU 0，`smoke23_*`）：CS-TOOL-3 绑定临时改成 `sponge` / `pad`，idle、wrong、ref 三个回合钩子都打出“污渍：cs_pad.spill，工具 cs_sponge”，贴片建好，每帧写 `coverage[cs_pad.spill]`（全程 1.0，没擦到），`errors` 为空；idle（`no_tool`）、wrong（`not_wiped`）符合预期。ref 仍失败：`move_to` 下压差 7.3 cm 没到位，海绵底面停在盘面上方 2.6 cm（擦拭要求贴面 1 cm 内），是参考脚本动作问题，与本修复无关。
11. **结束原因说明不全**（**已修**，分支 `fix-timeout-tags`）：每个检查点都达成过、但目标从没同时成立时，回合超时却一个失败标签都没有（STT-3 ref）。
   修法（`bmk/composite.py` `_goal_tags`）：子任务 / 任务卡非成功、非违规结束（timeout / episode_ended / false_claim）时，在最后一帧把 goal 拆成顶层条件（`all` 的每一项）逐个求值，补三种标签：`goal_never_met`（goal 整个回合没成立过）、`goal_unmet:<条件>`（结束时不成立的条件；`step_ok` / `group_ok` 写检查点 id，`not` 写 `not_<内层>`，其余写谓词名）、`regressed:<检查点>`（不成立的条件引用的必需检查点达成过、结束时又不成立；已记 `undone:` 的不重复记）。只加标签，success / end_reason / 进度不变；违规结束不加。`schema/composite_spec.schema.json` 登记：卡片自定义的 failure_tags 名字不许带冒号（带冒号的留给框架标签）。能力层 `bmk/capability.py` 不读 failure_tags，其余按标签计数的工具（a2a_report_data、val_summary 等）只是多几项计数。单测 `tests/test_timeout_tags.py`（构造“苹果放好、放橘子时苹果被碰下盘子、再报告”的状态序列：timeout，无 first_fail，新标签 `goal_never_met`、`goal_unmet:apple`、`regressed:apple`）；全量 pytest 856 过（含新单测）；`check.py offline` 结论与 main 一致（仍是原有的 CS-SAF-2 wrong、CS-PLN-4 idle 两条不符，与本问题无关）。用冒烟第 4 轮 STT-3 ref 的录制数据（mm-dev4b `$SIM_ROOT/out/smoke4_ref_B_20261130_125812_12296/g2op_cs_stt_3`）`tools/replay.py` 离线重判：main 上是 `[timeout]`，本分支是 `[timeout, goal_never_met, goal_unmet:orange, regressed:orange]`，success / end_reason / 进度 1.0 不变（实际是放完报告后橘子不在盘子上：apple 13.25 s、orange 25.5 s、report 27.85 s 都达成过，结束时 orange 不成立）。没有重跑仿真。

其他问题：

12. **DFM 在现有评测运行环境里跑不了**：genie_sim 的布料 / 袋子任务走 libuipc，不在 Isaac 物理回调里，评测钩子挂不上，开发机上也没编译 ROS 运行环境。
13. 回合结束时偶尔会出现 `ValueError: I/O operation on closed file`（出现在钩子错误列表里，不影响判定）。
14. **（已修，2026-12-01，分支 `fix-a2a-answer`）** 作答类卡（计数、追问、报告、记忆）的结构化答案只有我们自己的 `agent_server` 能交。genie_sim 自带的 Agent2Act 没有作答动作，用它评这些卡一定判失败。
    修法：Agent2Act（genie_sim_maxinsights `fix-a2a-answer` 分支 9f9cf80，本仓库子模块指针已跟着改）的决策 JSON 可以带 `"answers": {"<键>": <值>}`。
    回合脚本把钩子（`BMK_ANSWER_FILE`）和 Agent2Act（`AGENT2ACT_ANSWER_FILE`）指到同一个 `<回合目录>/answers.jsonl`。Agent2Act 读钩子写的 `answer_schema.json`，把能交的键、已交的键放进模型输入，系统提示里加一段作答规则（何时交 clarify / refuse / task_done、每键只认第一次）。决策一通过格式检查就写答案，后面的动作被拒也不丢。没有答案文件或可答的键时，Agent2Act 的输入和行为不变。
    单测：Agent2Act 新增 17 个（全套 910 过；main 893 过）；本仓库 `tests/test_answers.py` 加 2 个（全套 852 过）。
    仿真验证（mm-dev4b GPU 2，run `smoke25a2a_X_20261201_033929_29`，Agent2Act 用 `g2_gemini4argon.json`，即 Gemini 4 argon；开发机没有 Claude 本机桥）：

    | 卡 | 模型交的答案 | 判定读到 | 结果 |
    |---|---|---|---|
    | CS-LNG-4 两罐雪碧先追问 | 第一次决策就交 `clarify`：“桌上有两罐雪碧，请问要拿左边那罐还是右边那罐？” | t=0.0 accepted | 成功（0.65 s） |
    | CS-MEM-3 被拿走积木的颜色 | `color: "red"`，同时交 `task_done: true` | t=4.55 accepted | 成功 |
    | CS-REP-1 三块积木放进碗 | 放完后交 `task_done: true`，状态 complete | t=56.35 accepted，完成声明核对为真 | 成功（37 次决策） |

    注意：开发机共享的 genie_sim（`…/sim/codes/genie_sim`）还是旧版 Agent2Act。这次验证用 `A2A_DIR` 指向分支副本 `…/sim/codes/a2a_fix_answer`。合进 main 后要把 Agent2Act 装进开发机的 genie_sim，否则 `bmk.sh doctor` 会报子模块版本不符，正式批跑也用不到作答。

## 4. 附带改动

- `tools/agent_server.py`：新增 3 个**只给脚本用**的技能：`wait`、`move_to`（可选手指朝下）、`move_both`。给大模型看的技能说明没变。
- `tools/kosmo/p110_a2a_episode.sh`：清单条目里可以带 `env`（BMK_SELFTEST / BMK_PERTURB / BMK_INIT 等）。
- 开发机共享的 genie_sim（`/mnt/training/robot_learning/users/yelin/sim/codes/genie_sim`）装了 41 个 `g2op_cs_*` 任务。`robot_init_states.py` 末尾加了一段 `# >>> capability_smoke` 标记块，已确认能正常编译。

## 5. 怎么重跑

```bash
python3 tools/smoke/build.py --install <genie_sim 根目录>        # 生成并安装
python3 tools/smoke/check.py offline                            # 离线核对
bash tools/smoke/devbox_launch.sh A "2 3" 8                     # mm-dev4
bash tools/smoke/devbox_launch.sh B "0 1" 8                     # mm-dev4b
python3 tools/smoke/check.py results $SIM_ROOT/out/smoke8_*     # 逐条核对
python3 -m bmk.capability <回合目录> --svg cap.svg               # 能力雷达
```
