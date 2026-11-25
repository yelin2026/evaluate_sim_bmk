# kosmo BMK 进度总表

> 维护：BMK 8（文档）。按各会话在 `maxinsights_sim_self` 里的提交刷新。“工作区可见”表示文件已经出现但还没提交，内容可能会变。
> 最近刷新：2026-11-25 12:40（仓库 HEAD `0ec9b2f`）。

三个任务：`open_microwave`、`move_thermos_to_table`、`cart_drinks_to_cart`，各 5 个布局 L0–L4。场景是 Kosmo 家电店扫描 + Unitree G1，Isaac Sim 6.2（工作站容器 `geniesim4`，另有 P110 8×PRO6000）。
任务卡：[open_microwave](open_microwave.md) · [move_thermos_to_table](move_thermos_to_table.md) · [cart_drinks_to_cart](cart_drinks_to_cart.md) · [报告模板](eval_report_template.md)

| # | 工作项 | 负责会话 | 状态 | 产出 / 链接 | 还没定的 |
|---|---|---|---|---|---|
| 1 | 真实物理：摩擦抓取、可推购物车、门 | bmk1-physics | **独立测试全部通过，已并进任务 USD** | [kosmo/physics/README.md](../../kosmo/physics/README.md)（`352b6aa`）：G1 + Dex1 靠摩擦夹起 4 种物体、购物车在扫描地面上可推、门可拉开；`physics_overrides.usda` 已叠进任务 USD（`5d692b7`） | 用真实物理跑完整回合（取决于 2、5） |
| 2 | 参考解：证明 15 个布局都能完成 | bmk2-oracle | 进行中 | **任务 3：脚本参考解 L0–L4 全部通过**（15/15 瓶，P110 实测：每瓶先单独做接近探测，再跑完整回合；`d79654d`）。它仍是脚本动画（步态动画 + 吸附抓取 + kinematic 停车）。任务 1 G1：`kosmo/oracle_open_microwave.py`，物理实测 L1/L3/L4 通过，L0（手肘顶到微波炉）、L2（门关回去）在修；`0ec9b2f` 针对这两个问题做了修复（松手后手停住不撤，掌心离把手 10 cm），复测结果还没报。任务 2 G1：`kosmo/oracle_move_thermos.py` 能抓起，走路和放下未验证（`29a4e51`） | 任务 1 的 L0/L2；任务 2 的走路 + 放下；参考解示范时长（用来校准时限） |
| 3 | 初始状态随机化、训练 / 评测划分 | bmk3-variants | 进行中，工作区可见：`kosmo/variants.py`、`kosmo/make_splits.py`、`kosmo/validate_variants.py`、`kosmo/variant_cfg/`；任务目录下已有 `variants/` | bmk4 说已在 300 个变体上检查过绑定（`ede7db6`） | 三张卡的语言变体、随机化、划分；报告里 `variant` / `seed` / `split` 的命名 |
| 4 | 成功判定、分项指标、惩罚 | bmk4-judge | **K01–K03 v0.1.0 已提交** | [kosmo_task_criteria.md](../kosmo_task_criteria.md)、`specs/tasks/K0{1,2,3}.yaml`、`bmk/kosmo_metrics.py`、`bmk/kosmo_layout.py`、`specs/kosmo/surfaces.json`；契约 `contracts/kosmo_g1.yaml` 已加饮料和购物车 | 时限 60 / 180 / 300 s 是估计值，等参考解示范时长 × 2 校准 |
| 5 | G1 机器人接口（观测 / 动作 / 频率） | bmk5-interface | **g1-bmk/0.1 已提交，运行器已接入** | [g1_interface.md](../g1_interface.md)、`configs/g1_interface.yaml`、`tools/g1/interface_check.py`（`39b1577`、`e6c6424`、`9a7eca7`）。base-fix 端到端通过；walking 模式（`--base floating`，`base_vel`）的限幅已和行走会话商定（`6e2a785`），G1 已能从保温杯起点走到 T11（`ac5ae5f`） | walking 下的抓放 / 推车端到端；腕部相机没标定 |
| 6 | 可复现性：确定性、物理参数、资产版本冻结 | bmk6-repro | **已提交** | [bmk6_reproducibility.md](../bmk6_reproducibility.md)：CPU PhysX 逐位可复现，跨机器（工作站 / P110）也一样；规范设置在 `bmk/sim_settings.py`；资产 / 版本 manifest 在 `configs/bmk_manifest.json`（`d8fb783` 已按冻结后的布局重新生成） | `render_task3.py` 渲染时会多推物理（已告知负责窗口） |
| 7 | 基线策略与难度校准 | bmk7-baselines | 进行中 | [kosmo_baselines.md](../kosmo_baselines.md)（`1c3220a`、`8572556`）：G2 路线 π0.5 零样本开微波炉 0/2（按 K01 重判进度 0/4）；G1 路线计划和难度校准协议 | G1 路线的基线；移保温壶的 G2 回合 |
| 8 | 文档与交付物 | bmk8（本会话） | **已提交，2026-11-25 更新** | 本目录：3 张任务卡、`img/` 图集（截图拼图 + 俯视示意）、[报告模板](eval_report_template.md)、本表、出图脚本 `make_gallery.py` | 等 3 提交后补卡片里剩下的 TBD；保温杯 L2/L3 的起始截图要重新渲染 |

## 布局变动记录

| 时间 | 提交 | 变动 | 文档 |
|---|---|---|---|
| 11-24 20:30 | `c525241` | move_thermos L2/L3：后排保温杯 G1 够不着，挪到水吧台前沿 (-3.66, -2.32) / (-3.66, -0.80) | 表和俯视图已更新；**起始截图还是旧的**（图上标了红色“旧截图”） |
| 11-25 11:00 | `5d692b7` | 任务 USD 叠上 BMK1 物理；门铰链静摩擦 1.5；购物车碰撞体重配 | 卡片 §7 |
| 11-25 12:19 | `d79654d` | cart_drinks L3/L4：从岛台（1.09 m，固定基座 G1 调了 6 轮仍不稳）改到独立卡座桌 T07/T08 桌端（0.75 m），推车走 x = -7.52 通道；用户决定 | 表、俯视图、截图都已更新（P110 `20261125_115819_18419`） |

## 已知的跨项问题

- 任务 2、3 必须走路 / 推车。walking 模式已经能走（bmk5），物理已经真实（bmk1），但“拿着东西走”“真推车”还没有完整跑通的回合。在这之前，任务 3 的“通过”只指脚本参考解。
- 任务 3 的 L3/L4 饮料在卡座桌上，指令仍写“水吧台”（bmk3 定指令变体时一并处理）。
- 契约 `door_swing.front` 只写了 L0 的 `-x`，但 K01 按布局的 yaw 计算门朝向，不受影响。
- L0 演示视频都是旧版脚本动画，按决定不重渲染。

## 刷新方法

```bash
ssh gpu 'cd /home/yelin/codes/maxinsights_sim_self && git log --oneline -30 && git status --short'
```
看到兄弟会话的新提交后，更新上表，并把对应任务卡里的 TBD 换成链接或内容。布局变了就重新出图：截图放进同一个目录后运行 `make_gallery.py`；某张截图还没重新渲染时，在脚本的 `STALE` 里登记。
