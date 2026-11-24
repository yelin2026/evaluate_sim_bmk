# 任务卡：open_microwave（打开微波炉）

> kosmo BMK 任务 1 / 3。维护：BMK 8（文档）。标 **TBD** 的小节由括号里的会话补齐，补齐前以本卡为准的只有“指令 / 场景 / 布局 / 起始位姿 / 已知局限”。
> 状态总表见 [STATUS.md](STATUS.md)；测评报告格式见 [eval_report_template.md](eval_report_template.md)。

## 1. 指令

| 语言 | 指令（`/World/Task` customData `instruction_*`） |
|---|---|
| 中文 | 打开微波炉的门 |
| English | Open the microwave door. |

语言变体（同义改写、指代方式）：**TBD（bmk3-variants）**。

## 2. 场景与物体

- 场景：Kosmo 家电店实景扫描（`kosmo_20261122_150152_appliances`，3DGS 外观 + 碰撞体），Isaac Sim 6.2，容器 `geniesim4`。
- 任务文件：`genie_sim_assets/background/kosmo_appliances/tasks/open_microwave/L{0..4}.usda`（布局 JSON 在 customLayerData `layout_json`，由 `kosmo/build_tasks.py` 按 `kosmo/layouts.py` 生成）。
- 可交互物体：

| 物体 | prim | 说明 |
|---|---|---|
| 微波炉 | `/World/Objects/Microwave` | 铰接体，根 `Model/Links/cabinet`（10.5 kg，未固定在台面上）；门铰链 `door_hinge` 竖直，0–106°，只有阻尼；把手 `silver_pull` 是门自由边上的竖杆。原点 = 包围盒中心（半高 0.131 m） |
| 承载面 | L0 水吧台 `WallCounterSurface`（z≈0.836），L1–L4 卡座桌 T07/T08/T10/T11（z 0.72–0.76） | 见 [布局](#3-布局l0l4) |

契约：`contracts/kosmo_g1.yaml`（`Microwave`：`door {joint_index: 0, open_deg: 75}`、`handle`、`door_swing`）。注意契约里 `door_swing.front` 目前只按 L0 写成 `-x`，L1–L4 门朝向不同（见下表），契约要按布局给（**TBD（bmk4-judge）**）。

## 3. 布局（L0–L4）

坐标为世界系（m、度）；微波炉 yaw = 资产朝向（L0 −90° 时门朝 −X）。机器人站在门前 0.87 m、向把手一侧偏 0.10 m，面朝微波炉（`kosmo/layouts.py: mw_layout`）。

| 布局 | 说明 | 微波炉 xy | 微波炉中心 z | 微波炉 yaw | G1 起点 xy | G1 朝向 |
|---|---|---|---|---|---|---|
| L0 | 水吧台原位（扫描时的位置） | (-3.427, -2.745) | 0.968 | -90° | (-4.297, -2.845) | 0° |
| L1 | 沿墙卡座右桌 T11，门朝通道 | (-4.280, -7.000) | 0.854 | 180° | (-4.380, -6.130) | -90° |
| L2 | 沿墙卡座中桌 T10，门朝通道 | (-6.400, -7.000) | 0.864 | 180° | (-6.500, -6.130) | -90° |
| L3 | 独立卡座桌 T08，门朝 +X | (-8.100, 2.450) | 0.888 | 90° | (-7.230, 2.550) | 180° |
| L4 | 独立卡座桌 T07，门朝 +X | (-8.100, -2.200) | 0.881 | 90° | (-7.230, -2.100) | 180° |

L1–L4 把微波炉从水吧台搬到卡座桌上，原位留空（右列截图）。

**截图（contact sheet）**：左 = 微波炉近景，右 = 水吧台原位。

![open_microwave contact sheet](img/open_microwave_contact.jpg)

**俯视示意**：方块 = 微波炉（虚线箭头 = 门朝向），圆点 + 箭头 = G1 起点和朝向；绿 = 台面可放置空区（`free_space.json`）。

![open_microwave top-down](img/open_microwave_topdown.png)

## 4. 机器人与起始位姿

- 机器人：Unitree G1 29 自由度，来源 HF `unitreerobotics/unitree_sim_isaaclab_usds`。
  - 任务 USD 里引用的是 `g1-29dof-dex3-base-fix-usd`（Dex3 三指手、固定基座）；
  - G1 测评运行器 `tools/g1/run_episode.py` 在会话层换成 `g1-29dof-dex1-base-fix-usd`（Dex1 两指夹爪），默认物理 120 Hz、控制 30 Hz、回合上限 `--max-s 40`。
- 起始位姿：骨盆 xy 与朝向见上表；手臂初始关节角来自任务文件 `init_joint_positions_deg`。已知问题：L0 初始姿态双手搭在台面边缘；`arms_down` 姿态目前并没有真正垂下（肘 0 = 前臂朝前）。
- 观测 / 动作 / 频率接口：**TBD（bmk5-interface）**。

## 5. 成功判定、分项指标与惩罚

| 项 | 当前内容 | 状态 |
|---|---|---|
| 成功条件 | 任务文件 customData：`door_hinge ≥ 60°`（铰链限位 0–106°）；框架现成原子卡 `ART.HINGE.OPEN`（契约 `open_deg: 75`）在 L0 跑通过 | 阈值 60° 还是 75°、保持时长：**TBD（bmk4-judge）** |
| 分项 / 进度分 | 建议检查点：接近（站到门前）→ 握住把手 → 门 ≥ 30° → 门 ≥ 阈值且保持 → 松手 | **TBD（bmk4-judge）** |
| 失败标签 | 框架已有：`insufficient_opening`、`not_released`、`timeout`、`episode_ended` | 是否增补：**TBD（bmk4-judge）** |
| 惩罚 / 违规 | J4 监控：`knock_over`（微波炉被拖动 / 推歪）、`collision_scene`、`fallen` | 阈值：**TBD（bmk4-judge）** |

已知判定现象：L0 门自检开到 85° 时打到 G1 左手，判 `not_released`。站位因此从 0.72 m 后移到 0.87 m（`MW_STANCE`）。

## 6. 时限、初始状态随机化、划分

| 项 | 内容 |
|---|---|
| 时限 | 运行器默认 40 s 仿真时间；BMK 正式时限：**TBD（bmk4-judge / bmk7-baselines 按示范时长校准）** |
| 初始状态随机化 | 布局之间：L0–L4 换承载面和门朝向。布局之内的扰动（位置 / 朝向抖动、初始门角、机器人站位噪声）：**TBD（bmk3-variants）** |
| 训练 / 评测划分 | **TBD（bmk3-variants）** |
| 参考解（证明可完成） | G2 版有 `tools/kosmo/ref_server.py`（左手拉把手开门）；G1 版 15 个布局的参考解：**TBD（bmk2-oracle）** |

## 7. 已知局限

- **现有演示视频是脚本动画，不是机器人开门**：`kosmo/render_task.py` 直接给 `door_hinge` 的角度驱动设目标（7 s 内转到 95°），机器人不碰门。视频只能说明场景和铰接正常。
- 机器人是固定基座（base-fix），不走路；站位由布局给定。
- Dex1 稳态夹持力还没标定，契约 `grip_nominal_n: 0`，“挤坏”判据暂按原始受力算。
- 门的物理参数（阻尼、把手摩擦、微波炉是否会被拖动）：**TBD（bmk1-physics）**。

## 8. 素材

- 截图：容器 `/tmp/kosmo_out/layout_stills/open_microwave_L*_{main,orig_spot}.png`（`kosmo/layout_stills.py`）。
- L0 演示视频：工作站 `/data/yelin/kosmo_sim/out/task1_open_microwave.mp4`（Mac 本地副本 `~/Desktop/projects/kosmo_sim_videos/`）。
- 图集重新生成：`python docs/kosmo_tasks/make_gallery.py --stills <截图目录> --free-space <tasks/free_space.json> --out docs/kosmo_tasks/img`。
