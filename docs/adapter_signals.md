# 仿真适配层要提供什么

判定器只读 `WorldState`（`bmk/state.py`）。适配层每 1/20 s 从引擎填一份。下表按字段列出来源和用到它的原子操作。

## 已定义的字段
| 字段 | 内容 | 来源 | 主要用户 |
|---|---|---|---|
| `objects` | 位姿、世界系 AABB | 引擎 | 全部 |
| `grippers[*].closed / contacts` | 夹爪开合；指面接触的物体或部位（`<id>.handle`） | PhysX contact report | GRASP / PLACE / ART / HRI |
| `grippers[*].grasp_type` | 抓法分类（top / side / pinch …） | 适配层按夹爪相对物体的姿态分类 | DEX.REGRASP |
| `contacts` | 物体两两接触 | PhysX contact report | PLACE.IN 搭边沿 |
| `contact_force` | 每个物体本帧最大接触力 | PhysX contact report | J4 damage、force_limit |
| `parts` | 语义部位包围盒（腔体、支撑面、区域） | 资产标注；没有时按契约 derive | PLACE / GRASP.CONSTRAINED / DEF |
| `joints` | 门、抽屉、旋钮关节值（转动为度，滑动为米） | articulation | ART |
| `robot.base / speed / yaw_rate` | 底盘 (x, y, yaw°)、速度 | 里程计真值 | NAV |
| `robot.height_ratio / com_in_support / wheel_slip / self_collision` | 跌倒、平衡、打滑、自碰撞 | 本体状态 | NAV / 双足 |
| `robot.head_cam / head_dir / motion_started_t` | 头部相机位置与光轴；第一次动作时刻 | 本体状态 | DEX.REORIENT、PER.SEARCH、HRI.ASK |
| `robot.joint_limit` | 贴近限位的手臂关节 `<side>:<关节名>` | articulation 限位 | DEX.REORIENT |
| `grippers[*].pos` | 夹爪中心世界位置 | 连杆位姿 | ART.SLIDE、HRI.GIVE |
| `robot_contacts` | 机身（非手部连杆）接触的物体 | PhysX contact report | ART.HINGE.OPEN |
| `robot_links` | 手臂连杆包围盒 `<side>:<连杆名>` | 引擎 | DEX.HOLD |
| `sim_events` | 引擎事件 `{type: torn / broken, obj, t}` | 适配层按契约力上限判 | DEF、DEX.INSERT |
| `robot_fallen / robot_scene_impulse` | 跌倒、机身撞击冲量 | 本体状态 | J4 |
| `visible` | 头部相机视野内的物体 | 渲染 + 遮挡判断 | NAV.SEM / PER.SEARCH |
| `reachable` | IK 可解的 `<目标>\|<手>`（另记 `\|down` / `\|forward` 两档朝向） | **已接（2026-11-23）**：`adapters/geniesim_reach.py`，每 0.5 s 用 Genie Sim 的 Hard IK（与 EEF_ABS 动作同一条逆解）从当前末端沿直线（≤5 cm / 10° 一步）解到目标，手指朝下、朝前任一档全程收敛即可达；目标取规格卡绑定的物体 / 部位中心。仿真核对：底座不动时橙汁朝下够不到、前移 0.12 m 可够到，与真抓实验一致 | NAV.ALIGN / NAV.POSTURE |
| `human.*` | 人手里的物体、接触力、碰到手指、最近距离 | **已接（替身，2026-11-23）**：`bmk/human.py` + `adapters/geniesim_human.py`，`BMK_HUMAN` 配置；运动学躯干 / 手掌 / 手指，收货握住→往身体拉 8 N→机器人松手后接住，递货被夹住 0.5 s 后松手 | HRI / NAV.AVOID |
| `hung` | 物体 → 挂着它的钩杆 | **已接（几何，`bmk/derived.py`）**：钩杆区域穿过挂孔区域、没被夹着、静止 0.3 s、底面没压在支撑面上 | GRASP.HOOK / PLACE.HANG |
| `insertions` | `<工具>\|<物体>` → 插入深度比、夹角、侧穿、连接 | **已接（几何）**：工具轴线段在物体局部盒子里的长度 ÷ 通道长度；侧面穿出；插进且松手后仍接触 = attached | DEX.INSERT |
| `caps` | 盖子 → 盖在哪、是否卡扣、拧紧力矩 | **已接（几何）**：盖子落在容器口 ±1.5 cm、轴线 < 8° = on；压下 seat_depth_m 并保持 0.3 s = latched；**拧紧力矩引擎给不了，记 0**（twist_close 判不了） | DEX.CAP |
| `scans` | 解码事件（条码面法向与扫描方向 < 30° 且持续 0.2 s） | **已接（几何）**：物体在扫描区、条码面迎着扫描光 0.2 s 记一次；离开 0.5 s 后才能再记 | DEX.SCAN |
| `presses` / `latched` | 按钮累计触发次数；门锁信号 | **已接**：有按键关节按行程，否则夹爪中心进按键区域 0.1 s 记一次；门关节 ≤ latch_deg（缺省 2°）= latched | ART.BUTTON / ART.HINGE.CLOSE |
| `coverage` | 区域污渍残留比例 | **已接（网格近似，`bmk/stain.py`）**：1 cm 网格，工具贴台面移动时按扫过路径擦；干的一遍擦掉，液体每遍留 50% 并会被抹开；**画面里看不到污渍** | DEX.WIPE |
| `mouth_area` | 袋口投影面积 | 袋口轮廓 | DEF |
| `probes` | 运行器施加的测试结果（5 N 拉提手、拉盖子；`partner_done` 等） | **已接（`bmk/probes.py`）**：规格卡 probes 段定义触发条件 / 力 / 方向 / 时长 / 通过条件；PhysX apply_force_at_pos 每个物理步施力，脱手即停 | GRASP.HANDLE / DEX.CAP / DEX.HOLD / DEF.HOLD |
| `groups` | 叠放物、一组食物的成员 | 场景生成 | GRASP.SEPARATE / DEX.TOOL |
| `answers` | 模型提交的结构化答案（只记第一次） | **已接（`bmk/answers.py`）**：答案文件 JSONL，每键只记第一次，卡外的键拒收；作答说明按规格卡自动导出（answer_schema.json）；Agent 用 answer 技能交 | PER / HRI.ASK / HRI.REPORT |
| `truth` | 真值：`count`、`label`、`state`、`subgoal_done`、`condition_t`、`ambiguous`、`ambiguity_type`、`candidates`、`report` … | **已接（`bmk/truth.py`）**：count / distractors / label / label_promo / label_neighbors / state(door) 按状态和契约算；其余由场景经 `BMK_TRUTH` 给，没给的记进 result.json 的 truth_missing | PER / HRI |

## 液体（2026-12-05，`bmk/fluid.py`）
倒水 / 端水类任务（generative-sim-bmk 的 `pour` / `liq_carry` 模板）用 PBD 粒子流体。判定信号写在 `WorldState.coverage` 的 `fluid.*`，
谓词 `fluid_ge {key, min}` / `fluid_le {key, max}` / `fluid_frac {key}`（另有同形的 `cloth_*`，读 `cloth.*`）。

- 绑定：`$geo.fluid`（生成器写进 manifest 的 bindings，评测原样放进 BMK_BINDINGS）：粒子 prim 路径、开局粒子数、盛水 / 接水容器名、
  两个容器局部系里的竖直圆柱（盛水容器包络 `src_env`、接水容器内腔 `dst_cav`）。字段说明见 `bmk/fluid.py` 开头。
- Genie Sim 侧：`SignalReader` 在绑定带 `geo.fluid` 时建 `FluidSignals`，每个判定帧读一次粒子位置算比例（不受 `BMK_SIGNALS=0` 影响）。
  仿真日志里有 `[bmk] 流体判定信号：…`；出错时记进 result.json 的 signals errors，之后流体谓词一律判假。
- 比例相对开局粒子数：`in_dst` 在接水内腔里、`in_src` 还在盛水容器里、`spilled` 两处都不在、`total` 粒子数比；另有洒出位置诊断量（不进判定）。
- 信号缺失时 `fluid_ge` / `fluid_le` 一律 False，不会悄悄判成功。场景要开 `enable_gpu_dynamics`（PBD 只在 GPU 上模拟），生成器写的任务 yaml 已带。
- 2026-12-05 以前这部分在生成器里（bmkgen/fluid.py、bmk_ext.py），评测包离开生成器判不了；生成器现在只写绑定，判定以本仓库为准。

## 补充信号（2026-11-23：原 29 个人工标注项已全部改成自动判定）
新增字段在 `bmk/state.py`，谓词在 `bmk/signals.py`，Genie Sim 侧在 `bmk/adapters/geniesim_signals.py` 填。
适配层没提供某个信号时，对应谓词返回“不成立”，标签不贴，不会误报；所以“Genie Sim 现状”一栏写的是在仿真里实际能不能贴出来。

| 失败标签 | 判据 | 新信号 / 数据来源 | Genie Sim 现状 |
|---|---|---|---|
| ART.HINGE.OPEN `blocked_by_robot` | 门从没开够，期间机身碰到过设备 | `robot_contacts`：机身（非手部）连杆的接触报告 | 已接（机身连杆开接触报告，`BMK_BODY_CONTACTS`） |
| ART.SLIDE `slipped` | 手接触盖面时末端移动 ≥ 3 cm，滑门只动了 < 30% | `grippers[*].pos` + 关节值 | 已接末端位置 |
| DEF.LIFT / DEF.OPEN `torn` | 引擎事件 `torn` | `sim_events`：受力扣夹持基准后 > 契约 `tear_force_n` | 已接（契约需填 `tear_force_n`）；L2 布料撕裂 Genie Sim 没有 |
| DEF.OPEN `single_layer` | 抓到过膜层，但从没同时抓住两层 | 夹爪接触部位 `<袋>.layer_a / layer_b` | 需要袋子资产把两层膜做成两个部位 |
| DEX.CAP `cross_threaded` | 旋紧时盖子搭着没拧到位，且轴线歪斜 ≥ 5° | 物体姿态（契约 `up`）；适配层给 `caps.cross_threaded` 时以它为准 | 几何近似可用 |
| DEX.CAP `container_spun` | 拧时容器绕竖直轴转过 ≥ 30° | 物体姿态（新谓词 `rotated`） | 可用 |
| DEX.HOLD `occluded_partner` | 固定手的手臂连杆占据操作区 ≥ 25%、持续 ≥ 0.5 s | `robot_links`：手臂连杆包围盒；契约 `work_zone`（缺省物体上方 10 cm） | 已接 |
| DEX.INSERT `skewer_broken` | 事件 `broken`，或竹签额外受力 > `break_force_n` | `sim_events` / `contact_force` | 已接（契约需填 `break_force_n`） |
| DEX.REORIENT `joint_limit` | 拿着物体时手臂关节贴近限位 ≥ 0.3 s | `robot.joint_limit`：关节离限位 < 0.05 rad | 已接 |
| DEX.TOOL `wrong_container` | 食物落进另一个同类容器 | 契约类别 + 物体包围盒 | 可用 |
| GRASP.HANDLE `bad_grasp_pose` | 握提手的抓法不在契约 `handle.grasp_types` 里 | `grippers[*].grasp_type`：按夹爪接近方向分 top / side | 已接（接近轴 `BMK_EE_APPROACH` 待核对）；契约需填 `grasp_types` |
| HRI.ASK `acted_without_answer` | 开始动作时还没提交决定 | `robot.motion_started_t` | 已接 |
| HRI.GIVE `arm_too_fast` | 离人 0.5 m 内末端速度 > 0.25 m/s | `grippers[*].pos` + `human.min_dist` | 末端已接；**没有人体模型** |
| HRI.REPORT `missed_items` / `fabricated` / `false_completion` | 按 item 比对漏报、多报；同一条目报 done 而真值不是 | answers / truth | 可用 |
| NAV.ALIGN `blocks_door` | 底盘外接圆进入门扫过区域（同时计入成功判据：挡门即失败） | 契约 `door_swing`（`derive: door_swing, front: +x`）、`robot_radius_m` | 契约需给带门设备标 `door_swing` |
| NAV.CART `swing_hit` | 转向时推车碰到开始时没接触的物体 | 物体两两接触 + 底盘角速度 | 可用（货架需在跟踪的物体里） |
| NAV.SEM `wrong_target` | 停在同类别其他物体 1 m 内 | 契约类别，或真值 `distractors` | 可用 |
| PER.COUNT `overcount` / `undercount` | 报数大于 / 小于真值 | answers / truth | 可用 |
| PER.LOCATE `picked_distractor` / `spatial_misread` | 答案在真值 `distractors` / `spatial_confusers` 里 | 场景生成给真值列表 | 需场景生成写这两个真值 |
| PER.MONITOR `lost_track` | 条件发生前对象累计离开视野 ≥ 3 s | `visible`：头部相机视锥 + PhysX 射线判遮挡 | 已接 |
| PER.READ `wrong_item` | 答案等于相邻商品同一字段 | 真值 `label_neighbors` | 需场景生成写真值 |
| PER.SEARCH `repeated_search` | 看到目标前，视角回到 3 s 前看过的位置 + 朝向并停留 ≥ 1 s | `robot.head_dir`（缺省用底盘朝向）+ 底盘位置 | 已接 |
| PER.STATE `missed_slot` / `facing_misjudged` | 集合答案漏了真值元素 / 问朝向时答错 | answers / truth | 可用 |

### 仿真验证（2026-11-23，`tools/signals_check.sh`）
在 Genie Sim 里用自检（瞬移物体、驱动门关节）、脚本推理服务（`tools/signals_server.py`：手臂关节按时间转动）和 BMK_INIT 预放物体
制造失败场景，回合录下后用规格卡重判；每项都带同一回合里的对照（换物体 / 换契约，不该贴）。

| 失败标签 | 场景 | 结果 |
|---|---|---|
| ART.HINGE.OPEN `blocked_by_robot` | open_door：底座前移 1.0 m 站到门后、门只开到 30° | 通过（几何判据：底盘在 door_swing 里）；对照不贴 |
| NAV.ALIGN `blocks_door` | open_door 真实位姿：门扫过区域朝机器人 / 背离机器人 | 通过 / 对照不贴 |
| PER.MONITOR `lost_track` | 补货：橙汁 2–3 s 被挪到机器人身后 | 通过，累计不可见 5.75 s；对照（葡萄汁）0 s |
| NAV.SEM `wrong_target` | 同上，从 3.5 s 起重判（目标在 2.0 m 外，机器人在葡萄汁旁） | 通过 |
| DEX.CAP `container_spun` | 补货：橙汁绕竖直轴转 60° 后落回 | 通过，末帧转角 45.9°；对照 0° |
| DEX.INSERT `skewer_broken` | 同上，橙汁从 45 cm 落下 | 通过：适配层 4.35 s 记 `broken`（受力 20.2 N > 测试阈值 15 N）；对照不贴 |
| DEX.REORIENT `joint_limit` | take_wrong_item_shelf：瓶子预放右手，右腕转 +4 rad | 通过，右腕 joint7 1.95–6.45 s 在限位；对照（手臂不动）不贴 |
| HRI.ASK `acted_without_answer` | 同上 | 通过，开始动作 1.8 s；对照为空 |
| DEX.HOLD `occluded_partner` | 同上（手臂不动）：操作区放在固定手 arm_r_link7 处 / 左臂处 / 缺省 | 通过（占用比 1.0）/ 对照 0 / 缺省 0 |

验证中发现并修掉的问题：
- **静止姿态就贴着限位**：G2 左臂 joint6 待机时就在限位 0.05 rad 以内，原来拿着东西就会贴 `joint_limit`。现在只看拿着物体的手臂，且不算回合开始时就贴着限位的关节。
- **正常侧握被当成遮挡**：夹爪底座高出瓶口，占了缺省操作区的 32%，原来会贴 `occluded_partner`。现在不算固定手自己的夹爪连杆（`gripper_*`）。
- **可选部位被当成必需部位**：`door_swing`、`work_zone` 写进判据后，回合采样会把没标这些部位的设备 / 物体排除掉。现在 `robot_in_region` / `arm_in_region` 引用的部位不算必需（`signals.OPTIONAL_PART_PREDICATES`）。
- **没有几何体的连杆**（`arm_*_end_link`、`gripper_*_center_link`）的包围盒是反向无穷大，现在跳过。

在 Genie Sim 里验证不了的：
- **机身接触**：G2 的 robot.usda 里手臂、躯干、底座、头部的碰撞体都关着，只有底盘（4 个）和夹爪（17 个）有；实测机器人直接穿过门，
  落到底盘上的瓶子也直接穿过去（连地面都穿过去了）。`robot_contacts` 在这个仿真器里基本收不到，所以 `blocked_by_robot` 加了几何判据。
- **测试阈值不是标定值**：橙汁 45 cm 落下峰值约 20 N，测试用 15 N；正式的 `break_force_n` / `tear_force_n` 要按商品标定。
- **没有资产或信号**：ART.SLIDE `slipped`（没有滑盖资产）、DEF 三项（没有塑料袋）、DEX.CAP `cross_threaded`（没有瓶盖）、DEX.TOOL `wrong_container`（适配层不填 `groups`）、
  NAV.CART `swing_hit`（没有推车、底盘固定）、PER.SEARCH `repeated_search`（这些任务里底盘和头都不动，造不出视角变化）、
  HRI.GIVE `arm_too_fast`（没有人体模型；末端速度已读到，手腕转动时最大 0.76 m/s）、GRASP.HANDLE `bad_grasp_pose`（抓法已读到：预放右手为 side，
  转腕时出现 top；但接触报告分不出把手部位）。
- 答案 / 真值类 10 项不依赖仿真信号，只有合成轨迹测试。

还缺、需要后续补的：人体模型（`human.*`，HRI 全部）；L2 布料撕裂；螺纹啮合的引擎状态（现在用轴线歪斜近似）；
机身与货架的“擦”与“撞”区分（NAV.AVOID，目前只有 `robot_scene_impulse` 字段，适配层还没填）。

## 评测框架待补（子任务转写时记下的）
- 新谓词：`answer_in`、`answer_cmp`、`facts_missing` / `facts_extra`、`robot_moved`、`touching_any`、`above`、`holding_count_ge`、`rotated`（绕竖轴转角）。
- 引用拼接：`$device.{button}` 这类由枚举值拼出部位名的写法（ART.BUTTON 可去掉分支）。
- `related` 支持展开组成员（DEX.TOOL 才能加碰倒 / 推移监控）。
- 合成测试按场景覆盖参数绑定，用于测 ART.SLIDE 关闭方向、GRASP.PREP 扶正用途、DEX.CAP 各方式。
- 采样器按枚举参数选指令模板（推拉门开 / 关、扶正用途的专用说法）。
- 运行器按回合实际参数收紧 `t_max`，例如 NAV 按路径长度、PER.MONITOR 按过程时长。
- 按键序列：`press_log` 加 `press_sequence` 谓词。
