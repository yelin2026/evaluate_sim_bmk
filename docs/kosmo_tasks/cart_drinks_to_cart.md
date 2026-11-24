# 任务卡：cart_drinks_to_cart（推购物车到水吧台，把三瓶饮料逐个放进车里）

> kosmo BMK 任务 3 / 3（长程）。维护：BMK 8（文档）。标 **TBD** 的小节由括号里的会话补齐。
> 状态总表见 [STATUS.md](STATUS.md)；测评报告格式见 [eval_report_template.md](eval_report_template.md)。

## 1. 指令

| 语言 | 指令（`/World/Task` customData `instruction_*`） |
|---|---|
| 中文 | 推购物车到水吧台前，把葡萄汁、橙汁、可乐逐个放进购物车 |
| English | Push the shopping cart to the bar counter, then put the grape juice, orange juice and cola into the cart one by one. |

L3 / L4 的饮料在岛台上，而指令仍写“水吧台”。指令要不要按布局改写，以及语言变体：**TBD（bmk3-variants）**。

## 2. 场景与物体

- 场景：Kosmo 家电店实景扫描，Isaac Sim 6.2，容器 `geniesim4`。
- 任务文件：`genie_sim_assets/background/kosmo_appliances/tasks/cart_drinks_to_cart/L{0..4}.usda`。L0–L2 另有脚本演示用的抓放关键帧 `L*_plan.json`（`kosmo/reach_probe.py` 生成）。
- 物体：

| 物体 | prim | 说明 |
|---|---|---|
| 购物车 | `/World/Objects/ShoppingCart` | Genie Sim 资产 `benchmark_shopping_cart_000`；起点在 G1 正前方 0.66 m，车头朝行进方向 |
| 葡萄汁 | `/World/Objects/GrapeJuice` | 瓶，半高 0.0855 m |
| 橙汁 | `/World/Objects/OrangeJuice` | 瓶，半高 0.0855 m |
| 可乐 | `/World/Objects/Cola` | 罐，半高 0.058 m |
| 承载面 | 水吧台（z 0.836，L0–L2）/ 岛台水槽侧（z 1.094，L3–L4） | |

契约：饮料和购物车还没进 `contracts/kosmo_g1.yaml`（目前只有微波炉、保温杯、水台）：**TBD（bmk4-judge）**。

## 3. 布局（L0–L4）

饮料位置写成 (x, y, yaw)；G1 先沿通道推车（行进朝向），到停车点放开车，转身面向台面再走近（终点朝向）。

| 布局 | 说明 | 饮料 (x, y, yaw) | G1 起点 / 行进朝向 | 停车点 | 放饮料站位 / 朝向 |
|---|---|---|---|---|---|
| L0 | 水吧台中段（首版） | 葡萄汁 (-3.70, -0.24, 0°)，橙汁 (-3.70, -0.44, 0°)，可乐 (-3.70, -0.64, 0°) | (-4.15, 1.20) / -90° | (-4.15, -0.44) | (-4.05, -0.44) / 0° |
| L1 | 水吧台靠微波炉一侧，可乐在左、间距不等 | 可乐 (-3.68, -1.22, 0°)，葡萄汁 (-3.72, -1.45, 35°)，橙汁 (-3.66, -1.63, -50°) | (-4.15, 0.20) / -90° | (-4.15, -1.43) | (-4.05, -1.43) / 0° |
| L2 | 水吧台水槽一侧，起点更远 | 橙汁 (-3.70, 0.58, 80°)，可乐 (-3.66, 0.78, 0°)，葡萄汁 (-3.72, 0.96, -30°) | (-4.15, 2.05) / -90° | (-4.15, 0.78) | (-4.05, 0.78) / 0° |
| L3 | 岛台水槽侧（台面 1.09 m），从另一条通道推过来 | 葡萄汁 (-5.56, 0.70, 0°)，橙汁 (-5.56, 0.50, 20°)，可乐 (-5.56, 0.30, 0°) | (-5.10, -1.10) / 90° | (-5.10, 0.50) | (-5.20, 0.50) / 180° |
| L4 | 岛台水槽侧另一段，饮料顺序打乱 | 可乐 (-5.58, 2.10, 0°)，葡萄汁 (-5.55, 1.90, -60°)，橙汁 (-5.57, 1.68, 0°) | (-5.10, 0.25) / 90° | (-5.10, 1.89) | (-5.20, 1.89) / 180° |

购物车起点（车中心）：L0 (-4.15, 0.54)，L1 (-4.15, -0.46)，L2 (-4.15, 1.39)，L3 (-5.10, -0.44)，L4 (-5.10, 0.91)。

L3 / L4 的台面高 1.09 m，接近 G1 肩高，放取更难。

**截图**：左 = 通道（推车段），右 = 台面（放饮料段）。

![cart_drinks_to_cart contact sheet](img/cart_drinks_to_cart_contact.jpg)

**俯视示意**：淡色框 = 购物车起点；实线 = 推车 → 停车 → 转身走近；+ 葡萄汁、○ 橙汁、△ 可乐。

![cart_drinks_to_cart top-down](img/cart_drinks_to_cart_topdown.png)

## 4. 机器人与起始位姿

- 机器人：Unitree G1 29 自由度（HF `unitreerobotics/unitree_sim_isaaclab_usds`），任务 USD 用 Dex3 固定基座版，G1 运行器换 Dex1（见 [open_microwave 卡 §4](open_microwave.md#4-机器人与起始位姿)）。
- 起始：骨盆在起点、面朝行进方向，购物车在正前方 0.66 m。
- 这个任务要推车行走 1.3–1.6 m，再转身走近台面。移动方式与接口：**TBD（bmk5-interface）**。

## 5. 成功判定、分项指标与惩罚

| 项 | 当前内容 | 状态 |
|---|---|---|
| 成功条件 | 任务文件 customData：三瓶饮料都在购物车筐的包围盒内（xy 在内，z 在筐底和筐沿之间） | 是否要求“逐个”（顺序）、是否要求车停在台前：**TBD（bmk4-judge）** |
| 分项 / 进度分 | 建议检查点（链式，CompositeJudge）：车到台前（`robot_near` / 车位置）→ 葡萄汁入车（`PLACE.IN`）→ 橙汁入车 → 可乐入车；进度分 = 达成检查点 / 4 | **TBD（bmk4-judge）** |
| 失败标签 | 框架已有：`grasp_miss`、`slipped`、`drop_outside`、`still_holding`、`previous_step_failed`、`timeout` | **TBD（bmk4-judge）** |
| 惩罚 / 违规 | `knock_over`（碰倒台面上其他饮料 / 物品）、`push`、`collision_scene`、`fallen`；车里已放的饮料被挤歪是否算 `knock_over`（框架里对购物车内物品待定） | **TBD（bmk4-judge）** |

## 6. 时限、初始状态随机化、划分

| 项 | 内容 |
|---|---|
| 时限 | 长程任务，按子任务链式计时（框架 `--timing chain`）。每段时限：**TBD（bmk4-judge / bmk7-baselines）** |
| 初始状态随机化 | 布局之间：换台面（水吧台 / 岛台）、饮料顺序和朝向、推车距离；布局之内的扰动：**TBD（bmk3-variants）** |
| 训练 / 评测划分 | **TBD（bmk3-variants）** |
| 参考解 | `kosmo/render_task3.py` 是脚本动画（见 §7），L0–L2 有 `L*_plan.json` 关键帧，L3/L4 还没有；物理上可完成的 G1 参考解：**TBD（bmk2-oracle）** |

## 7. 已知局限

现有 L0 演示（`kosmo/render_task3.py`）是脚本动画，三处不是真实物理：
- **步态是动画**：骨盆是固定基座的根，“走路”= 沿路线挪骨盆位姿 + 腿关节播放步态，没有平衡控制器；
- **推车是跟着挪**：推车时购物车随机器人一起挪；放开后车被设成 kinematic（停住不动），不是靠摩擦 / 刹车停住；
- **抓取是吸附**：Dex3 手指确实开合，但“拿着”期间饮料跟着手掌走（attach），不是靠摩擦夹住。

可推的购物车、摩擦抓取：**TBD（bmk1-physics）**。

## 8. 素材

- 截图：`/tmp/kosmo_out/layout_stills/cart_drinks_to_cart_L*_{aisle,counter}.png`。
- L0 演示视频：`/data/yelin/kosmo_sim/out/task3_cart_drinks.mp4`（Mac 本地副本 `~/Desktop/projects/kosmo_sim_videos/`）。
