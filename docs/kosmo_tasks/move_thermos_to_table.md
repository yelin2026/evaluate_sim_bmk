# 任务卡：move_thermos_to_table（把保温杯从水吧台拿到卡座桌上）

> kosmo BMK 任务 2 / 3。维护：BMK 8（文档）。标 **TBD** 的小节由括号里的会话补齐。
> 状态总表见 [STATUS.md](STATUS.md)；测评报告格式见 [eval_report_template.md](eval_report_template.md)。

## 1. 指令

| 语言 | 指令（`/World/Task` customData `instruction_*`） |
|---|---|
| 中文 | 把保温杯从水台上拿到桌子上 |
| English | Move the thermos from the counter to the table. |

指令里没有说明是哪只保温杯、哪张桌子，各布局的目标由任务文件的 `target` / `goal_surface` 指定。要不要在指令里写明（例如“前排左边那只”“靠墙右边那张桌子”），以及语言变体：**TBD（bmk3-variants）**。

## 2. 场景与物体

- 场景：Kosmo 家电店实景扫描，Isaac Sim 6.2，容器 `geniesim4`。
- 任务文件：`genie_sim_assets/background/kosmo_appliances/tasks/move_thermos_to_table/L{0..4}.usda`。
- 物体：

| 物体 | prim | 说明 |
|---|---|---|
| 保温杯 ×4 | `/World/Objects/Kettle{FrontLeft,FrontRight,RearLeft,RearRight}` | 资产名 kettle，铰接体：杯身 `vessel`（0.47 kg）+ 翻盖 `lid_hinge`（0–103°）；物体系 +Z 朝上；原点在杯底以上 0.145 m。每个布局只有一只是目标，其余三只是干扰物 |
| 起点：水吧台 | `/World/Aligned/Collision/WallCounterSurface` | 台面 z≈0.836 |
| 目标：卡座桌 | T07 / T08（独立卡座）、T09 / T10 / T11（沿墙卡座） | 桌面 z 0.723–0.757，几乎全空 |

契约：`contracts/kosmo_g1.yaml`（4 只保温杯，`up: +Z`；`max_extra_force_n` 暂用饮料瓶默认 60 N，待测）。目标桌面的 `world_box` 还没进契约：**TBD（bmk4-judge）**。

## 3. 布局（L0–L4）

| 布局 | 说明 | 目标保温杯（起点 xy） | 目标桌（桌面 z，目标点 xy） | G1 起点 xy | G1 朝向 |
|---|---|---|---|---|---|
| L0 | 前排左侧保温杯 → 沿墙卡座右桌 T11 | KettleFrontLeft (-3.494, -3.113) | T11（0.723，(-4.28, -7.05)） | (-4.15, -3.113) | 0° |
| L1 | 前排右侧保温杯 → 沿墙卡座中桌 T10 | KettleFrontRight (-3.479, -3.248) | T10（0.733，(-6.40, -7.10)） | (-4.15, -3.248) | 0° |
| L2 | 后排左侧保温杯挪到水吧台微波炉左侧 → 沿墙卡座左桌 T09 | KettleRearLeft，移到 (-3.660, -2.320) | T09（0.7385，(-8.45, -7.10)） | (-4.15, -2.320) | 0° |
| L3 | 后排右侧保温杯挪到水吧台中段 → 独立卡座桌 T07 | KettleRearRight，移到 (-3.660, -0.800) | T07（0.750，(-8.40, -2.20)） | (-4.15, -0.800) | 0° |
| L4 | 保温杯挪到水吧台中段 → 独立卡座桌 T08 | KettleFrontLeft，移到 (-3.680, 0.300) | T08（0.757，(-8.40, 2.45)） | (-4.15, 0.300) | 0° |

G1 起点都在水吧台前（x = -4.15），面朝 +X、正对目标保温杯。起点到目标桌的直线距离约 4–7 m，中间隔着岛台。

L2/L3 原本用后排的保温杯。后排的杯子在前排后面，G1 够不着（BMK2 离线 IK + 碰撞搜索的结论），所以改成把目标杯挪到台面前沿的空位（`c525241`，位置在 `free_space.json` 里查过是空的）。

**截图**：左 = 起始（水吧台），右 = 目标桌。L2/L3 是改布局后重新渲染的（2026-11-25，`kosmo/layout_stills.py`）。

![move_thermos_to_table contact sheet](img/move_thermos_to_table_contact.jpg)

**俯视示意**：方块 = 保温杯起点，星 = 桌面目标点，点线只表示“从哪到哪”，不是可走路线。

![move_thermos_to_table top-down](img/move_thermos_to_table_topdown.png)

## 4. 机器人与起始位姿

- 机器人：Unitree G1 29 自由度 + Dex1（HF `unitreerobotics/unitree_sim_isaaclab_usds`）。接口规范 g1-bmk/0.1 见 [docs/g1_interface.md](../g1_interface.md)。
- **这个任务要走路**：起点和目标桌相距数米，需要 walking 模式（`--base floating`，宇树行走策略，策略发 `base_vel`）。
  - 行走会话（`ac5ae5f`）已经让 G1 从保温杯起点走到 T11；
  - 拿着保温杯走过去再放下，还没有验证：**TBD（bmk2-oracle / bmk5-interface）**。

## 5. 成功判定、分项指标与惩罚（BMK 4：`specs/tasks/K02.yaml` v0.1.0）

详见 [kosmo_task_criteria.md](../kosmo_task_criteria.md)。目标桌多边形来自 `specs/kosmo/surfaces.json`：取 `free_space.json` 空闲格最大连通块的凸包。

| 项 | 内容 |
|---|---|
| 成功（goal，连续保持 2 s） | 壶在目标桌多边形内、底面离台面 ≤ 2 cm、倾斜 < 15°、已松手 |
| 检查点（进度分 = 达成数 / 总数） | 抓住（放下前不能掉）→ 抬起 ≥ 5 cm → 拿着走到目标桌 0.5 m 内 → 放好（保持 1 s） |
| 部分得分 | grasp / lifted / carried / placed、max_lift_cm |
| 连续指标 | goal_dist_m、min_goal_dist_m、final_tilt_deg、bottom_gap_cm |
| 致命违规 | knock_over、drop_outside、fallen |
| 计数违规 | push（其他物体被推动 > 2 cm） |
| 扣分标签 | never_grasped、dropped_in_transit、thermos_on_floor、wrong_place、thermos_tipped、still_holding、others_disturbed、robot_hit_furniture、robot_fell |

翻盖（`lid_hinge`）在搬运中翻开算不算失败，K02 没有单独判，目前不扣分。

## 6. 时限、初始状态随机化、划分

| 项 | 内容 |
|---|---|
| 时限 | K02 `t_max` = 180 s，按控制步数计。这是估计值，等参考解出来后按“示范时长 × 2”校准（[kosmo_baselines.md §5](../kosmo_baselines.md)） |
| 初始状态随机化 | 布局之间：换目标杯和目标桌。布局之内的变体：bmk3 在做，代码还没提交：**TBD（bmk3-variants）** |
| 可复现性 | 物理设置固定，资产版本记在 manifest，每个 (task, layout) 至少 10 个 seed。见 [bmk6_reproducibility.md](../bmk6_reproducibility.md) |
| 训练 / 评测划分 | **TBD（bmk3-variants）** |
| 参考解 | G2 版 `tools/kosmo/ref_server.py`：右手捏壶把手，转腰 170° 放上岛台（不是卡座桌）。G1 版 `kosmo/oracle_move_thermos.py`（`29a4e51`）：抓取路径做了扫掠检查，不会碰到其他壶，FollowGrasp 能把壶提起来；走路和放下还没验证：**TBD（bmk2-oracle）** |

## 7. 已知局限

- **现有演示视频不是机器人搬运**：`kosmo/render_task.py` 里机器人不动，相机从水吧台平移到目标桌，保温杯被瞬移到桌面上方 0.8 cm 后让物理落稳。视频只证明“目标状态在物理上站得住”。
- 固定基座 G1 走不到目标桌，必须用 walking 模式（见 §4）。
- 保温杯翻盖是铰接的，搬运中可能翻开，K02 目前不判。
- 杯壳受力上限没有实测数据，暂用 60 N。BMK1 已验证 G1 + Dex1 能靠摩擦夹起保温杯（`kosmo/physics/results/grasp_thermos.json`），这套物理已经并进任务 USD（`5d692b7`）。

## 8. 素材

- 截图：容器 `/tmp/kosmo_out/layout_stills/move_thermos_to_table_L*_{start,table}.png`；L2/L3 的新图在 `/tmp/kosmo_out/bmk8_stills/`。
- L0 演示视频：`/data/yelin/kosmo_sim/out/task2_move_thermos.mp4`（Mac 本地副本 `~/Desktop/projects/kosmo_sim_videos/`）。
