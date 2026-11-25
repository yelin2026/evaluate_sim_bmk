# 任务卡：cart_drinks_to_cart（推购物车到台面前，把三瓶饮料逐个放进车里）

> kosmo BMK 任务 3 / 3（长程）。维护：BMK 8（文档）。标 **TBD** 的小节由括号里的会话补齐。
> 状态总表见 [STATUS.md](STATUS.md)；测评报告格式见 [eval_report_template.md](eval_report_template.md)。
> 2026-11-25 更新：L3/L4 从岛台（1.09 m）改到独立卡座桌 T07/T08（0.75 m）（`d79654d`）；判定、接口、可复现性改为链接兄弟会话的文档。

## 1. 指令

| 语言 | 指令（`/World/Task` customData `instruction_*`） |
|---|---|
| 中文 | 推购物车到水吧台前，把葡萄汁、橙汁、可乐逐个放进购物车 |
| English | Push the shopping cart to the bar counter, then put the grape juice, orange juice and cola into the cart one by one. |

L3 / L4 的饮料放在独立卡座桌上，但所有布局的指令都还写“水吧台”。指令要不要按布局改写，以及语言变体：**TBD（bmk3-variants）**。

## 2. 场景与物体

- 场景：Kosmo 家电店实景扫描，Isaac Sim 6.2，容器 `geniesim4`。
- 任务文件：`genie_sim_assets/background/kosmo_appliances/tasks/cart_drinks_to_cart/L{0..4}.usda`。
  - L0–L4 都有抓放关键帧 `L*_plan.json`（`kosmo/reach_probe.py` 生成，已在 bmk6 manifest 里固定）。
  - 任务文件已经用 BMK1 的接触物理（`5d692b7`）：子层叠了 `physics_overrides.usda`；饮料质量 0.45 / 0.45 / 0.35 kg；购物车重新配了碰撞体。
- 物体：

| 物体 | prim（契约 `contracts/kosmo_g1.yaml`） | 说明 |
|---|---|---|
| 购物车 | `/World/Objects/ShoppingCart/entity` | Genie Sim 资产 `benchmark_shopping_cart_000`，物体系 +Y 朝上；起点在 G1 正前方 0.66 m，车头朝行进方向 |
| 葡萄汁 | `/World/Objects/GrapeJuice/entity` | 瓶，半高 0.0855 m，+Y 朝上 |
| 橙汁 | `/World/Objects/OrangeJuice/entity` | 瓶，半高 0.0855 m，+Y 朝上 |
| 可乐 | `/World/Objects/Cola/entity` | 罐，半高 0.058 m，+Y 朝上 |
| 承载面 | 水吧台（z 0.836，L0–L2）；独立卡座桌 T07（z 0.750，L3）、T08（z 0.757，L4），饮料放在靠通道的 +x 桌端 | |

prim 必须指向 `<名>/entity`：根是不动的 Xform，指到根上时读到的位姿永远是初始值（见 [kosmo_task_criteria.md](../kosmo_task_criteria.md)“已知限制”）。

## 3. 布局（L0–L4）

饮料位置写成 (x, y, yaw)。G1 先沿通道推车（行进朝向），到停车点放开车，再转身面向台面走近（终点朝向）。

| 布局 | 说明 | 饮料 (x, y, yaw) | G1 起点 / 行进朝向 | 停车点 | 放饮料站位 / 朝向 |
|---|---|---|---|---|---|
| L0 | 水吧台中段（首版） | 葡萄汁 (-3.70, -0.24, 0°)，橙汁 (-3.70, -0.44, 0°)，可乐 (-3.70, -0.64, 0°) | (-4.15, 1.20) / -90° | (-4.15, -0.44) | (-4.05, -0.44) / 0° |
| L1 | 水吧台靠微波炉一侧，可乐在左、间距不等 | 可乐 (-3.68, -1.22, 0°)，葡萄汁 (-3.72, -1.45, 35°)，橙汁 (-3.66, -1.63, -50°) | (-4.15, 0.20) / -90° | (-4.15, -1.43) | (-4.05, -1.43) / 0° |
| L2 | 水吧台水槽一侧，起点更远 | 橙汁 (-3.70, 0.58, 80°)，可乐 (-3.66, 0.78, 0°)，葡萄汁 (-3.72, 0.96, -30°) | (-4.15, 2.05) / -90° | (-4.15, 0.78) | (-4.05, 0.78) / 0° |
| L3 | 独立卡座桌 T07 桌端，从卡座间通道推过来 | 葡萄汁 (-8.00, -2.15, 0°)，橙汁 (-8.00, -2.35, 20°)，可乐 (-8.00, -2.55, 0°) | (-7.38, -4.05) / 90° | (-7.52, -2.45) | (-7.62, -2.45) / 180° |
| L4 | 独立卡座桌 T08 桌端，饮料顺序打乱 | 可乐 (-8.00, 2.80, 0°)，葡萄汁 (-8.00, 2.60, -60°)，橙汁 (-8.00, 2.40, 0°) | (-7.30, 1.00) / 90° | (-7.52, 2.60) | (-7.62, 2.60) / 180° |

- 购物车起点（车中心，从任务 USD 读出）：L0 (-4.15, 0.54)，L1 (-4.15, -0.46)，L2 (-4.15, 1.39)，L3 (-7.38, -3.39)，L4 (-7.30, 1.66)。
- L3/L4 起点从 x = -7.52 挪到 -7.38 / -7.30（`ef1acd4`）。原因是卡座靠背伸到 x = -7.65，L4 旁边还有一道凸沿伸到 x = -7.55；起点在 -7.52 时，G1 的 READY 左臂和购物车有 8–37 mm 嵌在里面（BMK3 基础检查）。所以推车路线略斜着走向 x = -7.52 的停车点。
- L3 的站位比通道中线偏左 0.10 m，这样够得着可乐。
- **为什么 L3/L4 改了位置**：原来放在岛台水槽侧，台面 1.09 m，对固定基座 G1 来说在肩高。调了 6 轮，抓放仍然不稳：先是够不着，再是 1–3 cm 的跟踪误差会碰倒饮料。2026-11-25 用户决定改到 0.75 m 的独立卡座桌（`d79654d`）。

**截图**：左 = 通道（推车段），右 = 台面（放饮料段）。L3/L4 是改到卡座桌后重新渲染的（P110，`20261125_115819_18419`）。这批截图早于 `ef1acd4`，起点比现在偏左 0.14 / 0.22 m；俯视图已按新起点画。

![cart_drinks_to_cart contact sheet](img/cart_drinks_to_cart_contact.jpg)

**俯视示意**：淡色框 = 购物车起点；实线 = 推车 → 停车 → 转身走近；+ 葡萄汁、○ 橙汁、△ 可乐。

![cart_drinks_to_cart top-down](img/cart_drinks_to_cart_topdown.png)

## 4. 机器人与起始位姿

- 机器人：Unitree G1 29 自由度 + Dex1（HF `unitreerobotics/unitree_sim_isaaclab_usds`）。接口规范 g1-bmk/0.1 见 [docs/g1_interface.md](../g1_interface.md)，机器可读版本在 `configs/g1_interface.yaml`。
  - base-fix 模式：骨盆固定，物理 120 Hz，控制 30 Hz；
  - walking 模式（`--base floating`）：宇树行走策略管腿和腰，物理 200 Hz，控制 25 Hz；策略发骨盆系速度 `base_vel [vx, vy, wz]`，限幅是和行走会话商定的：不能后退，不能原地左转。
- 起始：骨盆在起点、面朝行进方向，购物车在正前方 0.66 m。
- 这个任务要推车走 1.3–1.6 m，再转身走近台面，所以需要 walking 模式。walking 模式下推车还没有端到端验证：**TBD（bmk5-interface / bmk1-physics）**。

## 5. 成功判定、分项指标与惩罚（BMK 4：`specs/tasks/K03.yaml` v0.1.0）

详见 [kosmo_task_criteria.md](../kosmo_task_criteria.md)。几何参数从 layout JSON 读（`bmk/kosmo_layout.py`），5 个布局和 BMK3 的变体共用这一张卡。

| 项 | 内容 |
|---|---|
| 成功（goal，连续保持 2 s） | 3 瓶都在车筐内腔里（在车的局部系判）、已松手、车倾斜 < 15° |
| 检查点（进度分 = 达成数 / 总数） | 握住车 → 车停到柜台边（车外形离柜台 ≤ 30 cm、离饮料中心 ≤ 0.9 m，保持 1 s）→ 每瓶：抓住 → 抬起 ≥ 3 cm → 进车筐并松手（保持 1 s，到结束不能掉出） |
| 部分得分（`bmk.kosmo_metrics`） | cart_held、cart_at_counter、drinks_grasped / lifted / placed / in_cart（0–3） |
| 连续指标 | cart_counter_gap_cm、cart_max_tilt_deg、cart_max_speed_mps |
| 致命违规（当帧判失败） | knock_over、drop_outside、fallen |
| 计数违规 | push（其他物体被推动 > 2 cm） |
| 扣分标签 | cart_not_at_counter、cart_tipped（≥ 15°）、cart_hit_counter（贴边时速度 ≥ 0.3 m/s）、drink_on_floor、drink_dropped_in_transit、drink_fell_out、not_all_in_cart、others_disturbed、robot_hit_furniture、robot_fell |
| 车筐内腔 | 车 entity 局部系（y 朝上）：x ±0.359、y 0.06–0.46、z ±0.189 |

“柜台”不写死。`bmk/kosmo_layout.py` 按第一瓶饮料的位置查它站在哪个台面上（`surface_at`），所以 L3/L4 自动用 T07/T08 的桌面多边形（`specs/kosmo/surfaces.json`）。

## 6. 时限、初始状态随机化、划分、可复现性

| 项 | 内容 |
|---|---|
| 时限 | K03 `t_max` = 300 s，按控制步数计（t_max × control_hz）。这是估计值，等参考解出来后按“示范时长 × 2”校准（bmk4 / bmk7，校准协议见 [kosmo_baselines.md §5](../kosmo_baselines.md)） |
| 初始状态随机化 | 布局之间：换台面（水吧台 / 卡座桌）、饮料顺序和朝向、推车距离。布局之内的变体：bmk3 在做（任务目录下已有 `variants/`，bmk4 说已在 300 个变体上检查过绑定），代码还没提交：**TBD（bmk3-variants）** |
| 训练 / 评测划分 | **TBD（bmk3-variants）** |
| 可复现性 | CPU PhysX 在输入相同时逐位可复现，跨机器也一样。物理设置固定为 `bmk/sim_settings.py`（base-fix 1/120 s，floating 1/200 s），资产版本记在 `configs/bmk_manifest.json`。建议每个 (task, layout) 至少 10 个 seed。见 [bmk6_reproducibility.md](../bmk6_reproducibility.md) |
| 参考解 | **脚本参考解 L0–L4 全部通过**（15/15 瓶，P110 实测）。每瓶先单独做一次接近探测（扰动 < 5 mm，抓取偏差 < 1.5 cm），再跑完整回合，三瓶都竖直落进车筐。实现是 `kosmo/render_task3.py` + `L*_plan.json`，仍是脚本动画（见 §7），只能说明布局几何可行。按 K03 判定的 G1 物理参考解：**TBD（bmk2-oracle）** |

## 7. 已知局限

脚本参考解和 L0 演示（`kosmo/render_task3.py`）都是脚本动画，有三处不是真实控制：
- **步态是动画**：骨盆是固定基座的根，“走路”= 沿路线挪骨盆位姿 + 腿关节播放步态，没有平衡控制器；
- **推车是跟着挪**：推车时购物车跟着机器人一起挪；放开后车被设成 kinematic 停住；
- **抓取是吸附**：手指确实开合，但“拿着”期间饮料跟着手掌走（attach）；松手后恢复动力学，靠 PhysX 落进车里。

BMK1 已经在独立测试里验证过真实物理（[kosmo/physics/README.md](../../kosmo/physics/README.md)）：
- G1 + Dex1 靠摩擦夹起三种饮料，不粘手；
- 购物车可以在扫描地面上推动，饮料能落进车筐。

这些物理已经并进任务 USD。还没有一个用真实物理（walking 推车 + 摩擦抓取）跑通的完整回合：**TBD（bmk2-oracle / bmk5-interface）**。

## 8. 素材

- 截图：
  - L0–L2：容器 `/tmp/kosmo_out/layout_stills/cart_drinks_to_cart_L*_{aisle,counter}.png`；
  - L3/L4：P110 `/mnt/data/yelin/sim/out/20261125_115819_18419/`。
- L0 演示视频：`/data/yelin/kosmo_sim/out/task3_cart_drinks.mp4`（Mac 本地副本 `~/Desktop/projects/kosmo_sim_videos/`）。这是旧版视频，不重新渲染。
