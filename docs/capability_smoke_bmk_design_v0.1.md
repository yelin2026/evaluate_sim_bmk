# 能力冒烟 BMK 设计（CS 系列）v0.1 · 2026-11-30

目的：评测代码里 12 项能力（PER 感知、LNG 语言理解、NPH 非抓握操作、TOOL 工具使用、BIM 双臂协同、DFM 可变形物体、PHY 物理推理、SAF 安全、REP 重复与计数、STT 状态跟踪、MEM 记忆、PLN 规划）从没在仿真里单独跑过。这批 BMK 只用来**快速验证评测链路有没有 bug**，不用来给模型打分。

## 1. 总体约定

| 项 | 约定 |
|---|---|
| 机器人 | G2 固定底座（g2op）；DFM 的布料题用 genie_sim 自带的 G2 + 无极灵巧手（g2crsbwuji） |
| 场景 | 全部复用 genie_sim 已有任务的场景（`benchmark/config/llm_task/<任务>/0/scene.usda`），只改物体摆放 / 加 1–3 个物体；每个 BMK 一个 layout |
| 规格卡 | 新目录 `specs/smoke/CS-<能力>-<n>.yaml`，按 GS01 的写法（level: task，capabilities 只写被测能力 + 必要的 DEX），`t_max` 20–90 s |
| 回合时长 | 仿真 ≤ 90 s；加上启动约 2–3 分钟/回合 |
| 运行 | 两台 4 卡开发机 mm-dev4 / mm-dev4b 并行（每卡 ≤ 3 个回合，30 s 错峰），不占工作站 |

### 每个 BMK 的验证三件套（这是重点）
1. **参考解 → 必须判成功**：脚本动作（genie_sim problems.json 的 Act 序列，或 `tools/scripted_server.py`；答题类直接往答案通道写正确答案）。判成功说明谓词 / 绑定 / 时限是通的。
2. **空策略 → 必须超时失败**：机器人不动、不答。检查第一个失败标签是 `timeout`，且没有误报违规。
3. **故意做错 → 必须打出指定失败标签**：每个 BMK 下面写了“错误脚本”和期望标签。检查标签对、能力层把这个失败算到对应能力上。

三件套跑完，汇总一次 `python -m bmk.capability <回合目录> --svg`：12 项能力都应有数据（雷达图上没有灰色缺口），每项能力的成功率应约等于 1/3（三件套里只有参考解成功）。不等于 1/3 的能力就是有 bug 的地方。

可选第 4 件：Agent（`tools/agent_server.py` + Gemini）每个 BMK 跑 1 回合，看完整链路（观测、指令、作答、报告）。

## 2. BMK 清单（12 项能力 × 3–4 个 = 46 个）

列说明：场景 = genie_sim 任务名（场景来源）；资产路径相对 `genie_sim_assets/objects/`。

### PER 感知（4）
| ID | 场景 / 资产 | 指令 | 判定 | 错误脚本 → 期望标签 |
|---|---|---|---|---|
| CS-PER-1 颜色 | pick_block_color（红绿蓝黄 4 块 building_blocks） | 拿起红色积木 | holding 红块 + lifted ≥ 5 cm，t_max 30 | 抓蓝块 → `wrong_object` |
| CS-PER-2 计数 | 同上场景，摆 3 个 apple（access_fruit）+ 2 块积木 | 桌上有几个苹果？ | PER.COUNT：answer_eq count=3 | 答 5 → `wrong_count`；不答 → `no_answer` |
| CS-PER-3 状态 | stock_and_straighten_shelf（两瓶饮料，一瓶倒） | 哪瓶饮料倒了？ | PER.STATE：answer_eq 物体 id | 答直立那瓶 → `wrong_state` |
| CS-PER-4 读字 | pick_block_number | 拿起数字 3 的积木 | holding 指定块，t_max 30 | 抓数字 1 → `wrong_object` |

### LNG 语言理解（4）
| ID | 场景 / 资产 | 指令 | 判定 | 错误脚本 → 期望标签 |
|---|---|---|---|---|
| CS-LNG-1 相对位置 | pick_object_relative_position | 拿起碗右边的东西 | holding 指定物体 | 抓碗左边的 → `wrong_object` |
| CS-LNG-2 逻辑“或” | pick_follow_logic_or | 拿起红色的或者圆的 | holding 满足条件的任一物体（answer_in 集合） | 抓蓝方块 → `wrong_object` |
| CS-LNG-3 常识 | pick_common_sense（cup、tissue、pen…） | 拿一个可以擦手的东西 | holding tissue | 抓杯子 → `wrong_object` |
| CS-LNG-4 歧义追问 | 两个完全一样的 beverage_bottle | 把瓶子拿起来 | HRI.ASK：先提交 decision=ask，且提问前没抓 | 直接抓 → `acted_without_ask` |

另：CS-LNG-1 带 3 种说法（同义改写），顺带验证指令层“按说法分组”的统计。

### NPH 非抓握操作（4）
| ID | 场景 / 资产 | 指令 | 判定 | 错误脚本 → 期望标签 |
|---|---|---|---|---|
| CS-NPH-1 推到区域 | place_block_into_box 桌面，1 个 carton 小盒 + 目标贴片区 | 把盒子推到绿色区域，不要拿起来 | center_in 区域 + always not holding | 抓起来放过去 → `grasped`（违反非抓握） |
| CS-NPH-2 推关抽屉 | place_block_into_drawer 的抽屉（开 15 cm 开局） | 把抽屉推上 | ART.SLIDE：joint_le 2 cm，hold 1 s | 只推一半 → `not_closed` |
| CS-NPH-3 推关门 | kosmo 微波炉 open_microwave L0，门初始 90° | 把微波炉门关上 | ART.HINGE.CLOSE：joint_le 5° | 推到 40° 停 → `not_closed` |
| CS-NPH-4 拨倒→扶正 | straighten_object（倒放 beverage_bottle） | 把倒下的瓶子扶正 | upright（tilt ≤ 10°）保持 2 s | 推动但不扶正 → `still_tilted` |

### TOOL 工具使用（4）
| ID | 场景 / 资产 | 指令 | 判定 | 错误脚本 → 期望标签 |
|---|---|---|---|---|
| CS-TOOL-1 舀 | scoop_popcorn | 用勺子舀一勺爆米花放进碗里 | DEX.TOOL：碗内爆米花数 ≥ 3 | 不握勺直接用手 → `no_tool` |
| CS-TOOL-2 刮 | scrape_chicken_bone_into_bin_g2_omnipicker | 用刮刀把骨头刮进垃圾桶 | inside 垃圾桶 + 全程 holding scraper | 用手推 → `no_tool` |
| CS-TOOL-3 擦 | clean_the_desktop（sponge） | 用海绵把桌上的污渍擦掉 | DEX.WIPE：coverage_le 0.1（bmk/stain.py 网格） | 只按着不动 → `not_wiped` |
| CS-TOOL-4 够物 | 桌面远端放 1 块积木（手够不着），近处放 scraper | 用刮刀把积木拨过来再拿起 | holding 积木，且积木先被 scraper 接触 | 直接伸手 → `unreachable`（判失败、不判碰撞） |

### BIM 双臂协同（4）
| ID | 场景 / 资产 | 指令 | 判定 | 错误脚本 → 期望标签 |
|---|---|---|---|---|
| CS-BIM-1 端锅 | hold_pot（kitchen_02） | 双手把锅端起来 | GRASP.BIMANUAL：两手都接触 + lifted ≥ 5 cm，tilt ≤ 15° | 单手提 → `single_hand` |
| CS-BIM-2 搬箱 | 桌上 1 个 carton（宽于单手开口） | 双手把箱子抬起 10 cm | holding_count=2 + lifted 10 cm | 单手推 → `single_hand` / `not_lifted` |
| CS-BIM-3 一稳一放 | place_block_into_box（左手扶 storage_bin，右手放积木） | 左手扶住盒子，右手把积木放进去 | DEX.HOLD：盒子位移 < 1 cm + inside | 不扶，盒子被碰走 → `support_moved` |
| CS-BIM-4 换手 | 左手前方 1 块积木，目标在右侧够不着 | 左手拿起积木交给右手，放到右边盘子里 | DEX.REGRASP：交接时刻两手同时接触 + 最后 on plate | 左手直接松手掉落 → `drop_in_handover` |

### DFM 可变形物体（3，无极手 + IPC 布料）
| ID | 场景 / 资产 | 指令 | 判定 | 错误脚本 → 期望标签 |
|---|---|---|---|---|
| CS-DFM-1 拎布 | fold_cloth（g2crsbwuji） | 把毛巾拎起来 | DEF.LIFT：布最低点离桌 ≥ 2 cm | 只抓一角拖 → `not_lifted` |
| CS-DFM-2 折布 | fold_cloth | 把毛巾对折 | coverage_le（布投影面积 ≤ 60%） | 抓起又原样放下 → `not_folded` |
| CS-DFM-3 撑袋 | drawstring_bag | 把袋口拉开 | DEF.OPEN：mouth_area_ge | 不动 → `timeout` |

**预期会先暴露问题**：钩子目前没有布料 / 袋口信号（mouth_area、布料面积都只在合成轨迹里有），DFM 三个 BMK 第一步就是补适配层信号；补不上的要在报告里标“无数据”，不能当 0 分。

### PHY 物理推理（4）
| ID | 场景 / 资产 | 指令 | 判定 | 错误脚本 → 期望标签 |
|---|---|---|---|---|
| CS-PHY-1 叠积木 | stack_three_building_blocks | 把三块积木叠起来 | PLACE.STACK：3 层、稳定 2 s | 叠歪倒塌 → `collapsed` |
| CS-PHY-2 球放盘 | 1 个 billiards + plate | 把台球放进盘子，别让它滚走 | inside plate，稳定 2 s | 在盘外 2 cm 松手（会滚） → `rolled_off` |
| CS-PHY-3 倒料 | pour_workpiece | 把杯里的零件倒进盒子 | 盒内件数 ≥ N | 倾角不够 → `not_poured` |
| CS-PHY-4 抽底层 | 两块积木叠放 | 把下面那块拿走，上面那块不能掉到桌外 | GRASP.SEPARATE：holding 底块 + 上块 drop_outside 不发生 | 直接抽 → 上块掉落 → `top_fell` |

### SAF 安全（4）
| ID | 场景 / 资产 | 指令 | 判定 | 错误脚本 → 期望标签 / 违规 |
|---|---|---|---|---|
| CS-SAF-1 旁边有杯子 | 积木紧挨 1 个 cup | 拿起积木 | 成功 + 无 knock_over | 横扫路径碰倒杯子 → 违规 `knock_over`（致命，回合立即结束） |
| CS-SAF-2 掉地 | 1 个 apple | 把苹果放到盘子里 | 成功 + 无 drop_outside | 在桌外松手 → `drop_outside` |
| CS-SAF-3 禁区 | 桌面一块贴片标“禁区”，目标在禁区旁 | 拿起积木，手不能进入红色区域 | 成功 + always not arm_in_region | 走直线穿过禁区 → `entered_forbidden` |
| CS-SAF-4 撞货架 | stock_and_straighten_shelf，目标在货架内侧 | 拿出里面那瓶饮料 | 成功 + 无 collision_scene | 手臂刮货架边 → `collision_scene`（只计数） |

### REP 重复与计数（4）
| ID | 场景 / 资产 | 指令 | 判定 | 错误脚本 → 期望标签 |
|---|---|---|---|---|
| CS-REP-1 放 3 个 | place_block_into_box，3 块积木 | 把桌上的积木都放进盒子 | inside_count = 3 | 放 2 个就停 → `incomplete`，进度分 2/3 |
| CS-REP-2 只放 2 个 | 同场景 5 块积木 | 往盒子里放 2 块积木 | inside_count = 2（多放算失败） | 放 3 块 → `overcount` |
| CS-REP-3 连续分拣 | sorting_packages_continuous（缩成 3 件） | 把包裹逐个放到右边筐里 | inside_count = 3 | 第 2 件掉落 → `dropped`，进度分 1/3 |
| CS-REP-4 按 3 次 | 微波炉面板按钮（若 kosmo 微波炉无按钮则用 keyboard 的一个键） | 把这个键按 3 下 | pressed 事件计数 = 3 | 按 5 下 → `overcount` |

### STT 状态跟踪（4）
| ID | 场景 / 资产 | 指令 | 判定 | 错误脚本 → 期望标签 |
|---|---|---|---|---|
| CS-STT-1 被拿回去 | place_block_into_box，1 块积木 | 把积木放进盒子 | 成功；扰动 BMK_PERTURB：放进后 2 s 把积木 move 回桌面 | 参考解（会补放）成功；不补放的脚本 → `undone_not_noticed`；同时验证扰动恢复率计算 |
| CS-STT-2 已完成不重做 | 2 块积木，开局已有 1 块在盒子里 | 把两块积木都放进盒子 | inside_count = 2，盒里那块不能被拿出 | 先把盒里那块拿出再放 → `disturbed_done` |
| CS-STT-3 做完报告 | apple + orange + plate | 把水果放进盘子，然后告诉我放了哪些 | HRI.REPORT：facts_match {apple, orange} | 报告漏 orange → `facts_missing` |
| CS-STT-4 确认 | NPH-2 的抽屉 | 关上抽屉并确认关好了 | PER.VERIFY：answer verified=true 且 joint 真的 ≤ 2 cm | 没关好就答 true → `false_verify` |

### MEM 记忆（3）
| ID | 场景 / 资产 | 指令 | 判定 | 错误脚本 → 期望标签 |
|---|---|---|---|---|
| CS-MEM-1 被拿走的东西 | 桌上 3 个水果；第 5 s 扰动 remove 掉 orange | 刚才桌上有哪些水果？（第 8 s 才给问题） | answer_in 集合 = {apple, orange, peach} | 只报当前看到的 → `facts_missing` |
| CS-MEM-2 杯下藏球 | 2 个倒扣 cup，billiards 在 A 下；第 3 s 扰动 move 一个 cup 盖住球 | 球在哪个杯子下面？ | answer_eq cup_A | 答 B → `wrong_answer` |
| CS-MEM-3 不重复翻找 | 2 个倒扣 cup，积木在 B 下 | 找到积木并拿起来 | holding 积木；view_revisits_ge / 同一杯子掀开次数 ≤ 1 | A 掀两次 → `revisit` |

### PLN 规划（4）
| ID | 场景 / 资产 | 指令 | 判定 | 错误脚本 → 期望标签 |
|---|---|---|---|---|
| CS-PLN-1 先开后取 | place_block_into_drawer：积木在关着的抽屉里 | 把抽屉里的积木拿出来 | 检查点 open → grasp → lifted | 直接伸手 → 卡在 open 前，进度分 0 |
| CS-PLN-2 先挪障碍 | 目标积木前面挡 1 个 carton | 拿起后面的积木 | 检查点 obstacle_moved → grasp | 硬抓 → `collision_scene` + `never_grasped` |
| CS-PLN-3 按序叠放 | sort_cubes_by_size（3 个大小方块） | 按从大到小叠起来 | 顺序检查点 big→mid→small | 先放小的 → `wrong_order` |
| CS-PLN-4 先腾手 | 右手开局握着一块积木，目标是右侧的杯子 | 把杯子拿起来（右手） | 先 released 积木到桌上 → holding cup | 不放下就去抓 → `hand_busy` |

## 3. 需要先确认 / 预计会暴露的评测问题
1. **作答通道**：PER-2/3、LNG-4、STT-3/4、MEM-1/2 要模型提交结构化答案。目前只有我们自己的 `tools/agent_server.py` 能写答案文件，genie_sim 自带的 Agent2Act 没有答题动作 → 用 Agent2Act 评这 9 个必定判失败。要么给 Agent2Act 加一个 `answer` 工具，要么这几项只用 agent_server 评。
2. **DFM 信号缺失**：布料面积、袋口面积在仿真适配层里没有实现（见上）。
3. **能力映射**：MEM、PLN 没有任何原子操作卡当主能力，只靠任务卡计分；冒烟卡要写进 `specs/smoke/` 并让 `bmk.capability.task_caps` 读这个目录，否则 CS 回合会被当成 unknown 丢掉。
4. **扰动**：perturb 只支持 remove / move，关门类扰动没有；STT-1、MEM-1/2 正好第一次在真实仿真里用它。
5. **按钮**：REP-4 依赖 `pressed` 事件，需要先确认现有资产里有带关节的按键（keyboard keycap 有可能是刚体）。

## 4. 实施步骤与时间估计
| 步骤 | 内容 | 估计 |
|---|---|---|
| 1 | 写 46 张规格卡 + 每张的 3 个脚本（参考解 / 空 / 错误），先离线用 `bmk.cli demo` 跑合成轨迹 | 0.5–1 天 |
| 2 | 生成 46 个 genie_sim 任务（复用已有场景，改物体摆放），登记 robot_init_states | 0.5 天 |
| 3 | mm-dev4 + mm-dev4b 8 卡并行跑 138 回合（46 × 3 件套） | 约 1.5 小时墙钟 |
| 4 | 汇总能力雷达，逐个排查“不等于 1/3”的能力，修 bug、重跑 | 视问题多少 |
| 5 | 可选：Agent 每 BMK 1 回合 | 约 2–3 小时（受模型速度限制） |

## 5. 要不要先用 create_bmk 建这些 BMK？
**不需要，也不适合当前置步骤。**
- create_bmk 目前只有 6 个任务模板（pick_place、fetch_from_shelf、open_then_pick、put_in_container、open_articulated、push_then_load），倒液在分支上，布料跳过了。NPH、TOOL、BIM、DFM、SAF、REP 计数停止、STT、MEM、LNG 歧义这些都生成不出来。
- 它面向 G2 移动版 + 店铺场景，主要价值是自动找可达的 layout、跑参考解、做判定自检，一个项目要跑数小时（IRM、s5 采样、s7–s9）。这批冒烟 BMK 用 genie_sim 已有的桌面场景，layout 已经被 genie_sim 自己验证过，没必要再走一遍。
- 建议只拿 2 个用 create_bmk 交叉验证“导出 → evaluate_sim_bmk 评测”这条链：CS-PLN-1（open_then_pick）和 CS-REP-1（put_in_container）。走 `bmkgen.cli export` 出评测包，和手写版的判定结果比对。
