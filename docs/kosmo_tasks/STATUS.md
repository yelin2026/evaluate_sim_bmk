# kosmo BMK 进度总表

> 维护：BMK 8（文档）。按各会话在 `maxinsights_sim_self` 里的提交刷新。“工作区可见”表示文件已经出现但还没提交，内容可能会变。
> 最近刷新：2026-11-25 16:00（仓库 HEAD `ac0307b`）。

三个任务：`open_microwave`（K01 开微波炉）、`move_orange_to_table`（K02 把橘子拿到卡座桌）、`cart_drinks_to_cart`（K03 饮料放进购物车），各 5 个布局 L0–L4。场景是 Kosmo 家电店扫描 + Unitree G1，Isaac Sim 6.2（工作站容器 `geniesim4`，另有 P110 8×PRO6000）。2026-11-25 起 K02 从保温壶改成橘子（[K02_orange.md](K02_orange.md)，用户决定）。
任务卡：[open_microwave](open_microwave.md) · [move_orange_to_table](move_orange_to_table.md) · [cart_drinks_to_cart](cart_drinks_to_cart.md) · [报告模板](eval_report_template.md)

| # | 工作项 | 负责会话 | 状态 | 产出 / 链接 | 还没定的 |
|---|---|---|---|---|---|
| 1 | 真实物理：摩擦抓取、可推购物车、门 | bmk1-physics | **独立测试全部通过，已并进任务 USD** | [kosmo/physics/README.md](../../kosmo/physics/README.md)（`352b6aa`）：G1 + Dex1 靠摩擦夹起 4 种物体、购物车在扫描地面上可推、门可拉开；`physics_overrides.usda` 已叠进任务 USD（`5d692b7`） | 用真实物理跑完整回合（取决于 2、5） |
| 2 | 参考解：证明 15 个布局都能完成 | bmk2-oracle | 进行中 | **K01 开微波炉：G1 物理参考解 L0–L4 × 3 次 = 15/15**；旧保温壶任务同样 15/15（`de0957f`，[bmk2_oracles.md](../bmk2_oracles.md)，P110 只跑物理不渲染）。K02 改成橘子后，橘子版参考解还没做。**K03：脚本参考解 L0–L4 全部通过**（15/15 瓶，`d79654d`；L3/L4 起点挪出靠背后又跑过一次完整回合，`ef1acd4`），但它仍是脚本动画 | K02 橘子版参考解（G1；G2 移动版要求 5/5）；K03 的物理参考解；参考解示范时长（用来校准时限） |
| 3 | 初始状态随机化、训练 / 评测划分 | bmk3-variants | 进行中，工作区可见：`kosmo/variants.py`、`kosmo/make_splits.py`、`kosmo/validate_variants.py`、`kosmo/variant_cfg/`；任务目录下已有 `variants/` | bmk4 说已在 300 个变体上检查过绑定（`ede7db6`） | 三张卡的语言变体、随机化、划分；报告里 `variant` / `seed` / `split` 的命名 |
| 4 | 成功判定、分项指标、惩罚 | bmk4-judge | **K01 v0.1.3（`0906f34`：指令改为“把微波炉的门完全打开”，判定仍是 60°；0.1.2 起点改到通道、t_max 90 s），K02 v0.2.0（橘子，`e96b569`），K03 v0.1.0 已提交** | [kosmo_task_criteria.md](../kosmo_task_criteria.md)、`specs/tasks/K0{1,2,3}.yaml`、`bmk/kosmo_metrics.py`、`bmk/kosmo_layout.py`（绑定 `{orange: Orange, goal_table, geo}`）、`specs/kosmo/surfaces.json` | 资产契约里还没有 `orange` 类别；`tests/test_kosmo_tasks.py` 的 K02 用例还没迁；时限 90 / 180 / 300 s 是估计值 |
| 5 | G1 机器人接口（观测 / 动作 / 频率） | bmk5-interface | **g1-bmk/0.1 已提交，运行器已接入** | [g1_interface.md](../g1_interface.md)、`configs/g1_interface.yaml`、`tools/g1/interface_check.py`（`39b1577`、`e6c6424`、`9a7eca7`）。base-fix 端到端通过；walking 模式（`--base floating`，`base_vel`）的限幅已和行走会话商定（`6e2a785`），G1 已能从水吧台起点（旧保温杯 L0 位置）走到 T11（`ac5ae5f`） | walking 下的抓放 / 推车端到端；腕部相机没标定 |
| 6 | 可复现性：确定性、物理参数、资产版本冻结 | bmk6-repro | **已提交** | [bmk6_reproducibility.md](../bmk6_reproducibility.md)：CPU PhysX 逐位可复现，跨机器（工作站 / P110）也一样；规范设置在 `bmk/sim_settings.py`；资产 / 版本 manifest 在 `configs/bmk_manifest.json`（`ab5af4d` 已加入 move_orange_to_table；旧保温壶场景还在磁盘上，也还在 manifest 里） | `render_task3.py` 渲染时会多推物理（已告知负责窗口） |
| 7 | 基线策略与难度校准 | bmk7-baselines | 进行中 | [kosmo_baselines.md](../kosmo_baselines.md)（`1c3220a`、`8572556`）：G2 路线 π0.5 零样本开微波炉 0/2（按 K01 重判进度 0/4）；G1 路线计划和难度校准协议 | G1 路线的基线；K02 的 G2 回合（已改成橘子） |
| 8 | 文档与交付物 | bmk8（本会话） | **已提交，2026-11-25 16:00 更新** | 本目录：3 张任务卡（K02 已换成 [move_orange_to_table](move_orange_to_table.md)）、`img/` 图集（截图拼图 + 俯视示意）、[报告模板](eval_report_template.md)、本表、出图脚本 `make_gallery.py` | 等 3 提交后补卡片里剩下的 TBD；`kosmo/layout_stills.py` 还没有橘子任务的视角，出图时用的是临时副本 |

## 布局变动记录

| 时间 | 提交 | 变动 | 文档 |
|---|---|---|---|
| 11-24 20:30 | `c525241` | move_thermos L2/L3：后排保温杯 G1 够不着，挪到水吧台前沿 (-3.66, -2.32) / (-3.66, -0.80) | 表、俯视图、截图都已更新（2026-11-25 重新渲染 L2/L3 静帧） |
| 11-25 11:00 | `5d692b7` | 任务 USD 叠上 BMK1 物理；门铰链静摩擦 1.5；购物车碰撞体重配 | 卡片 §7 |
| 11-25 12:19 | `d79654d` | cart_drinks L3/L4：从岛台（1.09 m，固定基座 G1 调了 6 轮仍不稳）改到独立卡座桌 T07/T08 桌端（0.75 m），推车走 x = -7.52 通道；用户决定 | 表、俯视图、截图都已更新（P110 `20261125_115819_18419`） |
| 11-25 14:59 | `ef1acd4` | cart_drinks L3/L4 起点 x 从 -7.52 挪到 -7.38 / -7.30，挪出卡座靠背（BMK3 基础检查发现 G1 左臂和购物车嵌进去 8–37 mm） | 卡片表、俯视图已更新；截图还是挪动前的（差 0.14 / 0.22 m），没有重新渲染 |
| 11-25 15:50 | `95b4fe1`、`e96b569` | **K02 换成橘子**：`move_orange_to_table` L0–L4 取代 `move_thermos_to_table`；橘子都在水吧台 x ≈ -3.66，4 只壶原地不动；目标桌不变（T11/T10/T09/T07/T08）；判定卡 0.2.0 | 新任务卡、截图（单帧 10 张）、俯视图、报告模板都已更新 |

## 已知的跨项问题

- K02、K03 必须走路 / 推车。walking 模式已经能走（bmk5），物理已经真实（bmk1），但“拿着东西走”“真推车”还没有完整跑通的回合。在这之前，K03 的“通过”只指脚本参考解。
- 任务 3 的 L3/L4 饮料在卡座桌上，指令仍写“水吧台”（bmk3 定指令变体时一并处理）。
- 契约 `door_swing.front` 只写了 L0 的 `-x`，但 K01 按布局的 yaw 计算门朝向，不受影响。
- L0 演示视频都是旧版脚本动画，按决定不重渲染。K02 橘子版没有演示视频，只有静帧。

## 刷新方法

```bash
ssh gpu 'cd /home/yelin/codes/maxinsights_sim_self && git log --oneline -30 && git status --short'
```
看到兄弟会话的新提交后，更新上表，并把对应任务卡里的 TBD 换成链接或内容。布局变了就重新出图：截图放进同一个目录后运行 `make_gallery.py`；某张截图还没重新渲染时，在脚本的 `STALE` 里登记。
