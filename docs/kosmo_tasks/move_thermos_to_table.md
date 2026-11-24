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
| L2 | 后排左侧保温杯 → 沿墙卡座左桌 T09 | KettleRearLeft (-3.339, -3.110) | T09（0.7385，(-8.45, -7.10)） | (-4.15, -3.110) | 0° |
| L3 | 后排右侧保温杯 → 独立卡座桌 T07 | KettleRearRight (-3.326, -3.261) | T07（0.750，(-8.40, -2.20)） | (-4.15, -3.261) | 0° |
| L4 | 保温杯挪到水吧台中段 → 独立卡座桌 T08 | KettleFrontLeft，移到 (-3.680, 0.300) | T08（0.757，(-8.40, 2.45)） | (-4.15, 0.300) | 0° |

G1 起点都在水吧台前（x = -4.15），面朝 +X、正对目标保温杯。起点到目标桌直线距离约 4–7 m，中间隔着岛台。

**截图**：左 = 起始（水吧台），右 = 目标桌。

![move_thermos_to_table contact sheet](img/move_thermos_to_table_contact.jpg)

**俯视示意**：方块 = 保温杯起点，星 = 桌面目标点，点线只表示“从哪到哪”，不是可走路线。

![move_thermos_to_table top-down](img/move_thermos_to_table_topdown.png)

## 4. 机器人与起始位姿

- 机器人：Unitree G1 29 自由度（HF `unitreerobotics/unitree_sim_isaaclab_usds`）。任务 USD 引用 Dex3 固定基座版，G1 运行器换成 Dex1 固定基座版（见 [open_microwave 卡 §4](open_microwave.md#4-机器人与起始位姿)）。
- **这个任务需要移动底盘 / 行走**（起点和目标桌相距数米），固定基座的 G1 做不完。用行走策略、底盘速度指令还是导航原语：**TBD（bmk5-interface）**。
- 观测 / 动作 / 频率：**TBD（bmk5-interface）**。

## 5. 成功判定、分项指标与惩罚

| 项 | 当前内容 | 状态 |
|---|---|---|
| 成功条件 | 任务文件 customData：保温杯竖直（倾斜 < 15°）、杯底离桌面 z ≤ 2 cm、xy 在目标桌面内（如 L0：T11 x[-4.6,-3.95] y[-7.95,-6.8]） | 是否要求松手、保持时长：**TBD（bmk4-judge）** |
| 分项 / 进度分 | 建议检查点：抓起（`GRASP`，离台 ≥ 5 cm）→ 搬运中不掉 → 到达目标桌 → 放稳（`PLACE.ON`）→ 竖直 | **TBD（bmk4-judge）** |
| 失败标签 | 框架已有：`grasp_miss`、`slipped`、`fell_off_edge`、`still_holding`、`timeout` | **TBD（bmk4-judge）** |
| 惩罚 / 违规 | `knock_over`（碰倒其他保温杯）、`drop_outside`、`damage`（受力超出基准 60 N）、`collision_scene`、`fallen` | **TBD（bmk4-judge）** |

## 6. 时限、初始状态随机化、划分

| 项 | 内容 |
|---|---|
| 时限 | **TBD（bmk4-judge / bmk7-baselines）**。行走数米 + 抓放，明显长于开门 |
| 初始状态随机化 | 布局之间换目标杯和目标桌；布局之内的扰动：**TBD（bmk3-variants）** |
| 训练 / 评测划分 | **TBD（bmk3-variants）** |
| 参考解 | G2 版 `tools/kosmo/ref_server.py`：右手捏壶把手、转腰 170° 放上岛台（不是卡座桌）。G1 版：**TBD（bmk2-oracle）** |

## 7. 已知局限

- **现有演示视频不是机器人搬运**：`kosmo/render_task.py` 里机器人不动，相机从水吧台平移到目标桌，保温杯被瞬移到桌面上方 0.8 cm 后让物理落稳。视频只证明“目标状态在物理上站得住”。
- 固定基座 G1 走不到目标桌，必须先定移动方式（见 §4）。
- 保温杯翻盖是铰接的，搬运中可能翻开；是否算失败：**TBD（bmk4-judge）**。
- 杯壳受力上限没有实测数据，暂用 60 N；握持摩擦、杯身质量是否真实：**TBD（bmk1-physics）**。

## 8. 素材

- 截图：`/tmp/kosmo_out/layout_stills/move_thermos_to_table_L*_{start,table}.png`。
- L0 演示视频：`/data/yelin/kosmo_sim/out/task2_move_thermos.mp4`（Mac 本地副本 `~/Desktop/projects/kosmo_sim_videos/`）。
