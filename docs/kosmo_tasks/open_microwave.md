# 任务卡：open_microwave（打开微波炉）

> kosmo BMK 任务 1 / 3。维护：BMK 8（文档）。标 **TBD** 的小节由括号里的会话补齐，补齐前以本卡为准的只有“指令 / 场景 / 布局 / 起始位姿 / 已知局限”。
> 状态总表见 [STATUS.md](STATUS.md)；测评报告格式见 [eval_report_template.md](eval_report_template.md)。

## 1. 指令

| 语言 | 指令（`/World/Task` customData `instruction_*`） |
|---|---|
| 中文 | 把微波炉的门完全打开 |
| English | Open the microwave door fully. |

语言变体（同义改写、指代方式）：**TBD（bmk3-variants）**。

## 2. 场景与物体

- 场景：Kosmo 家电店实景扫描（`kosmo_20261122_150152_appliances`，3DGS 外观 + 碰撞体），Isaac Sim 6.2，容器 `geniesim4`。
- 任务文件：`genie_sim_assets/background/kosmo_appliances/tasks/open_microwave/L{0..4}.usda`（布局 JSON 在 customLayerData `layout_json`，由 `kosmo/build_tasks.py` 按 `kosmo/layouts.py` 生成）。
- 可交互物体：

| 物体 | prim | 说明 |
|---|---|---|
| 微波炉 | `/World/Objects/Microwave` | 铰接体，根 `Model/Links/cabinet`（10.5 kg，未固定在台面上）；门铰链 `door_hinge` 竖直，0–106°，只有阻尼；把手 `silver_pull` 是门自由边上的竖杆。原点 = 包围盒中心（半高 0.131 m） |
| 承载面 | L0 水吧台 `WallCounterSurface`（z≈0.836），L1–L4 卡座桌 T07/T08/T10/T11（z 0.72–0.76） | 见 [布局](#3-布局l0l4) |

契约：`contracts/kosmo_g1.yaml`（`Microwave`：`door {joint_index: 0, open_deg: 75}`、`handle`、`door_swing`）。契约里 `door_swing.front` 只写了 L0 的 `-x`；K01 判挡门时不用它，而是按布局的 yaw 算门朝向（`mw_front`），所以 L1–L4 也能判对。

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
- 观测 / 动作 / 频率：g1-bmk/0.1，见 [docs/g1_interface.md](../g1_interface.md)。开局站在过道上：L0–L4 起点离微波炉中心 0.87 m、离门面约 0.69 m，固定基座够不着把手，**先走到微波炉前是任务的一部分**（用户 2026-11-25 决定保持此站位；K01 0.1.2 `07049a1`）。物理 120 Hz、控制 30 Hz。G1 走路接入运行器之前，固定基座测评用 `--start-pose` 覆盖成 BMK2 参考解站位（`kosmo/oracle_plans/mw_L*.json`），这种结果不含走近这一步，报告里要单独标明。

## 5. 成功判定、分项指标与惩罚（BMK 4：`specs/tasks/K01.yaml` v0.1.0）

详见 [kosmo_task_criteria.md](../kosmo_task_criteria.md)。

| 项 | 内容 |
|---|---|
| 成功（goal，连续保持 1 s） | 门 ≥ 60°（铰链限位 0–106°），不要求手碰到过 |
| 检查点（进度分 = 达成数 / 总数） | 碰到微波炉（只计进度，不是成功条件：用手腕 / 小臂推开也算成功）→ 门 ≥ 20° → ≥ 45° → ≥ 60°（保持 1 s，到结束不能再关回去） |
| 部分得分 | touched、door_max_deg |
| 连续指标 | door_final_deg、mw_disp_cm |
| 致命违规 | knock_over、fallen |
| 计数违规 | push（其他物体被推动 > 2 cm） |
| 扣分标签 | never_touched、insufficient_opening、door_closed_again、microwave_moved（≥ 5 cm）、microwave_tipped、others_disturbed（≥ 2 cm）、robot_hit_furniture、blocked_by_robot、robot_fell |

已知判定现象：L0 门自检开到 85° 时打到 G1 左手，判 `not_released`。站位因此从 0.72 m 后移到 0.87 m（`MW_STANCE`）。

## 6. 时限、初始状态随机化、划分

| 项 | 内容 |
|---|---|
| 时限 | K01 `t_max` = 90 s，按控制步数计（90 × 30 Hz = 2700 步；0.1.2 起含走近 0.3–0.4 m）。这是估计值，等参考解出来后按“示范时长 × 2”校准（[kosmo_baselines.md §5](../kosmo_baselines.md)） |
| 初始状态随机化 | 布局之间：L0–L4 换承载面和门朝向。布局之内的变体：bmk3 在做，代码还没提交：**TBD（bmk3-variants）** |
| 可复现性 | 见 [bmk6_reproducibility.md](../bmk6_reproducibility.md) |
| 训练 / 评测划分 | **TBD（bmk3-variants）** |
| 参考解（证明可完成） | G2 版：`tools/kosmo/ref_server.py`，左手拉把手开门。G1 版：`kosmo/oracle_open_microwave.py`（`29a4e51`），手掌贴住把手竖杆、手指在门平面内，按门弧拉开，路径离线做过碰撞检查。物理实测（各跑 1 次）：L1、L3、L4 通过；L0 手肘会顶到微波炉，L2 松手后门会关回去，都在修：**TBD（bmk2-oracle）** |

## 7. 已知局限

- **现有演示视频是脚本动画，不是机器人开门**：`kosmo/render_task.py` 直接给 `door_hinge` 的角度驱动设目标（7 s 内转到 95°），机器人不碰门。视频只能说明场景和铰接正常。
- 任务需要先走近微波炉；G1 行走策略还没接进运行器，在那之前只能用参考解站位覆盖做固定基座测评。
- Dex1 稳态夹持力还没标定，契约 `grip_nominal_n: 0`，“挤坏”判据暂按原始受力算。
- 门的物理参数：BMK1 实测过施力开门和用夹爪拉开（`kosmo/physics/results/microwave_*_L0.json`）。任务 USD 里铰链静摩擦已从 0.654 调到 1.5（`5d692b7`），因为柜体放歪时门会自己漂开 4–9°。门转到 85° 时，柜体会被反作用力带着滑 2.3 cm，所以 K01 的 `microwave_moved` 阈值取 5 cm。

## 8. 素材

- 截图：容器 `/tmp/kosmo_out/layout_stills/open_microwave_L*_{main,orig_spot}.png`（`kosmo/layout_stills.py`）。
- L0 演示视频：工作站 `/data/yelin/kosmo_sim/out/task1_open_microwave.mp4`（Mac 本地副本 `~/Desktop/projects/kosmo_sim_videos/`）。
- 图集重新生成：`python docs/kosmo_tasks/make_gallery.py --stills <截图目录> --free-space <tasks/free_space.json> --out docs/kosmo_tasks/img`。
