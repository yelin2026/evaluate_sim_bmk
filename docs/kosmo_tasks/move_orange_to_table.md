# 任务卡：K02 把橘子拿到卡座桌（move_orange_to_table）

> kosmo BMK 任务 2 / 3。维护：BMK 8（文档）。标 **TBD** 的小节由括号里的会话补齐。
> 状态总表见 [STATUS.md](STATUS.md)；测评报告格式见 [eval_report_template.md](eval_report_template.md)。
> **2026-11-25 改版**：保温壶换成橘子（用户决定：平行指要准确捏住壶把，搬运时壶容易在手里转动或滑脱）。改动的来由和完整定义见 [K02_orange.md](K02_orange.md)。场景 `95b4fe1`，判定卡 0.2.0 `e96b569`。旧任务 `move_thermos_to_table` 不再计入 BMK，场景还留在磁盘上。

## 1. 指令

| 语言 | 指令 |
|---|---|
| 中文（任务 USD `instruction_zh`） | 把水吧台上的橘子拿到桌子上 |
| English（`instruction_en`） | Move the orange from the counter to the table. |
| 判定卡模板（`K02.yaml` `instructions`） | 把水吧台上的橘子拿到 {goal_table} 号桌上 / 把那个橘子放到 {goal_table} 号桌上 |

判定卡的模板里写明了桌号，任务 USD 里的指令还没写。按布局改写指令，以及其他语言变体：**TBD（bmk3-variants）**。

## 2. 场景与物体

- 场景：Kosmo 家电店实景扫描，Isaac Sim 6.2，容器 `geniesim4`。
- 任务文件：`genie_sim_assets/background/kosmo_appliances/tasks/move_orange_to_table/L{0..4}.usda`（`kosmo/build_tasks.py` 生成）。这些文件已叠上 BMK1 物理层 `physics_overrides.usda`。
- 物体：

| 物体 | prim | 说明 |
|---|---|---|
| 橘子（目标） | `/World/Objects/Orange` | 资产 `assets/fruit/orange/orange.usd`（`fruit_261124.zip`），资产根就是刚体；7.4 × 7.4 × 6.4 cm，0.174 kg；静 / 动摩擦 0.5 / 0.4，弹性 0.08；原点在球心，底面比原点低 0.0325 m，摆放时离台面 1 mm。判定绑定名 `orange`，类别 `orange` |
| 保温壶 ×4（干扰物） | `/World/Objects/Kettle{FrontLeft,FrontRight,RearLeft,RearRight}` | 都在扫描原位不动；碰倒任意一只算 `knock_over`（致命），被推动 > 2 cm 算 `push` |
| 起点：水吧台 | `/World/Aligned/Collision/WallCounterSurface` | 台面 z ≈ 0.836；橘子都放在 x ≈ -3.66，离靠通道的台边约 0.25 m |
| 目标：卡座桌 | T07 / T08（独立卡座）、T09 / T10 / T11（沿墙卡座） | 桌面 z 0.723–0.757，几乎全空 |

还没做完（**TBD（bmk4-judge）**）：
- 资产契约 `contracts/kosmo_g1.yaml` 里还没有 `orange` 类别，现在仍是 4 只壶；
- `tests/test_kosmo_tasks.py` 里的 K02 用例还没迁到橘子。

## 3. 布局（L0–L4）

| 布局 | 说明 | 橘子起点 xy | 目标桌（桌面 z，目标点 xy） | G1 起点 xy | G1 朝向 |
|---|---|---|---|---|---|
| L0 | 水吧台前排左侧壶前方的橘子 → 沿墙卡座右桌 T11 | (-3.66, -3.11) | T11（0.723，(-4.28, -7.05)） | (-4.15, -3.11) | 0° |
| L1 | 水吧台前排右侧壶前方的橘子 → 沿墙卡座中桌 T10 | (-3.66, -3.25) | T10（0.733，(-6.40, -7.10)） | (-4.15, -3.25) | 0° |
| L2 | 水吧台微波炉左侧的橘子 → 沿墙卡座左桌 T09 | (-3.66, -2.32) | T09（0.7385，(-8.45, -7.10)） | (-4.15, -2.32) | 0° |
| L3 | 水吧台中段的橘子 → 独立卡座桌 T07 | (-3.66, -0.80) | T07（0.750，(-8.40, -2.20)） | (-4.15, -0.80) | 0° |
| L4 | 水吧台中段靠水槽一侧的橘子 → 独立卡座桌 T08 | (-3.68, 0.30) | T08（0.757，(-8.40, 2.45)） | (-4.15, 0.30) | 0° |

- 橘子都在水吧台上，台面高 0.8695 m（`orange_z`，指橘子中心）。
- L0/L1 的橘子在原来被抓的那只前排壶的正前方。L2–L4 用的是旧保温壶任务挪壶用的空位，BMK2 查过这些位置 G1 够得着。
- 目标桌和旧 K02 一样，L0 到 L4 依次是 T11 / T10 / T09 / T07 / T08。
- G1 起点在水吧台前（x = -4.15），面朝 +X，正对橘子。起点到目标桌的直线距离约 4–7 m，中间隔着岛台。
- `kosmo/variants.py` 生成的 5 个基础布局都通过了 `validate_variants`：没有穿模，3 s 内橘子漂移 0 mm。

**截图**：左 = 起始（水吧台上的橘子），右 = 目标桌。2026-11-25 用 `kosmo/layout_stills.py` 的视角出单帧，没有渲染视频。

![move_orange_to_table contact sheet](img/move_orange_to_table_contact.jpg)

**俯视示意**：大圆点 = 橘子起点，灰方块 = 原地不动的 4 只壶，星 = 桌面目标点。点线只表示“从哪到哪”，不是可走路线。

![move_orange_to_table top-down](img/move_orange_to_table_topdown.png)

## 4. 机器人与起始位姿

- 机器人：Unitree G1 29 自由度 + Dex1（HF `unitreerobotics/unitree_sim_isaaclab_usds`）。接口规范 g1-bmk/0.1 见 [docs/g1_interface.md](../g1_interface.md)。
- **这个任务要走路**：起点和目标桌相距数米，需要 walking 模式（`--base floating`，宇树行走策略，策略发 `base_vel`）。
  - 行走会话（`ac5ae5f`）已经让 G1 从水吧台起点走到 T11；
  - 拿着橘子走过去再放下，还没有验证：**TBD（bmk2-oracle / bmk5-interface）**。

## 5. 成功判定、分项指标与惩罚（BMK 4：`specs/tasks/K02.yaml` v0.2.0）

详见 [K02_orange.md](K02_orange.md) 和 [kosmo_task_criteria.md](../kosmo_task_criteria.md)。

- 绑定：`python -m bmk.kosmo_layout bindings <L*.usda>`，结果是 `{orange: Orange, goal_table, geo: {goal_polygon, goal_top_z, goal_xy, furniture}}`。
- 目标桌多边形来自 `specs/kosmo/surfaces.json`。

| 项 | 内容 |
|---|---|
| 成功（goal，连续保持 2 s） | 橘子中心在目标桌多边形内、底面离台面 ±2 cm、已松手。**不判倾斜**（橘子没有朝向） |
| 检查点（进度分 = 达成数 / 4） | ① grasp：抓住（放下前不能掉）→ ② lifted：抬起 ≥ 5 cm → ③ carried：抓着、离起点 ≥ 25 cm，且到目标桌 0.5 m 内 → ④ placed：放好（保持 1 s，到结束不能滚走） |
| 致命违规 | knock_over（壶等其他物体倾斜 > 30° 或下落 > 5 cm）、drop_outside（橘子掉地上）、fallen |
| 计数违规 | push（其他物体被推动 > 2 cm） |
| 扣分标签 | never_grasped、dropped_in_transit、orange_on_floor、wrong_place、orange_rolled_off（放上桌后滚出台面）、still_holding、others_disturbed、robot_hit_furniture、robot_fell |

相对 0.1.0（保温壶）的变化：
- 去掉倾斜条件，`thermos_tipped` 标签一起去掉；
- 新增 `orange_rolled_off`，因为橘子会滚；
- `carried` 多了“离起点 ≥ 25 cm”：G2 版 L3/L4 的目标就在同一台面 0.65 m 外，只看“到目标 0.5 m 内”的话一抓起来就满足。

## 6. 时限、初始状态随机化、划分

| 项 | 内容 |
|---|---|
| 时限 | K02 `t_max` = 180 s，按控制步数计。这是估计值，等参考解出来后按“示范时长 × 2”校准（[kosmo_baselines.md §5](../kosmo_baselines.md)） |
| 初始状态随机化 | 布局之间换橘子位置和目标桌。布局之内的变体由 bmk3 做，`kosmo/variants.py` 等还没提交：**TBD（bmk3-variants）** |
| 可复现性 | 物理设置固定，资产版本记在 manifest（`ab5af4d` 已加入 move_orange_to_table），每个 (task, layout) 至少 10 个 seed。见 [bmk6_reproducibility.md](../bmk6_reproducibility.md) |
| 训练 / 评测划分 | **TBD（bmk3-variants）** |
| 参考解 | 旧保温壶任务的 G1 oracle 已经 15/15 通过（`de0957f`，[bmk2_oracles.md](../bmk2_oracles.md)），橘子版还没做。G2 移动版要求 5/5（`configs/kosmo_g2m/move_orange.json`）。都是 **TBD（bmk2-oracle / g2m 会话）** |

## 7. 已知局限

- 固定基座 G1 走不到目标桌，必须用 walking 模式（见 §4）。
- 橘子是近似球体，放下时有速度会滚。`orange_rolled_off` 只在 placed 达成后又滚出台面时记。
- `fruit_261124.zip` 里的 `orange2`（侧放、更高）和 `apple` 暂时不用，以后加干扰物可以从这里选。旧的 `assets/revo_orange*` 是更早的版本，不用。
- 新场景还没有演示视频。按决定只出静帧，不渲染视频。

## 8. 素材

- 截图：容器 `/tmp/kosmo_out/bmk8_stills_orange/move_orange_to_table_L*_{start,table}.png`。视角和 `kosmo/layout_stills.py` 原有的保温壶任务一样，这个脚本还没加 move_orange_to_table 分支。BMK8 是用一份临时副本 `/tmp/bmk8_layout_stills_orange.py` 渲染的。
- 资产：工作站 `/data/yelin/access/fruit`（sha256 `21dd98d9…4b90e`）。
