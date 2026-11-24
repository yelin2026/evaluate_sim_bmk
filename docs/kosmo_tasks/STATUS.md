# kosmo BMK 进度总表

> 维护：BMK 8（文档）。按各会话在 `maxinsights_sim_self` 里的提交刷新；“工作区可见”表示文件已出现但还没提交，内容可能会变。
> 最近刷新：2026-11-24 19:55（仓库 HEAD `a9fc3d0`）。

三个任务：`open_microwave`、`move_thermos_to_table`、`cart_drinks_to_cart`，各 5 个布局 L0–L4，Kosmo 家电店扫描场景 + Unitree G1，Isaac Sim 6.2（容器 `geniesim4`）。
任务卡：[open_microwave](open_microwave.md) · [move_thermos_to_table](move_thermos_to_table.md) · [cart_drinks_to_cart](cart_drinks_to_cart.md) · [报告模板](eval_report_template.md)

| # | 工作项 | 负责会话 | 状态 | 产出 / 链接 | 填哪些 TBD |
|---|---|---|---|---|---|
| 1 | 真实物理：摩擦抓取、可推购物车、门 | bmk1-physics | 进行中，未提交 | — | 三张卡 §7 的物理局限；保温杯 / 饮料质量与摩擦；门阻尼 |
| 2 | 参考解：证明 15 个布局都能完成 | bmk2-oracle | 进行中，未提交 | 已有：G2 版 `tools/kosmo/ref_server.py`、`ref_bench.sh`（开微波炉、移保温壶，不是 G1） | 三张卡 §6“参考解” |
| 3 | 初始状态随机化、训练 / 评测划分 | bmk3-variants | 进行中，未提交 | — | 三张卡 §1 语言变体、§6 随机化与划分；报告 `variant` / `seed` / `split` 字段 |
| 4 | 成功判定、分项指标、惩罚 | bmk4-judge | 进行中，未提交 | 已有：`contracts/kosmo_g1.yaml`（微波炉、保温杯、水台）；原子卡 `ART.HINGE.OPEN`、`PLACE.IN`、`PLACE.ON` | 三张卡 §5 全部；契约里的目标桌、饮料、购物车；判定卡 id / 版本 |
| 5 | G1 机器人接口（观测 / 动作 / 频率） | bmk5-interface | 进行中，工作区可见：`docs/g1_interface.md`、`configs/g1_interface.yaml`、`tools/g1/interface_check.py`、`tools/g1/loco*.py` | 已有：`tools/g1/run_episode.py`（Dex1 固定基座，120 / 30 Hz） | 三张卡 §4；移动方式（任务 2、3 需要行走） |
| 6 | 可复现性：确定性、物理参数、资产版本冻结 | bmk6-repro | 进行中，工作区可见：`bmk/sim_settings.py`、`tools/bmk6/` | — | 报告 `run_meta.json` 字段、`pass_k` 的 k |
| 7 | 基线策略与难度校准 | bmk7-baselines | 进行中，工作区可见：`tools/kosmo/baseline_bench.sh` | — | 三张卡 §6 时限（按示范时长校准）；报告 §6 基线结果 |
| 8 | 文档与交付物 | bmk8（本会话） | **已提交** | 本目录：3 张任务卡、`img/` 图集（contact sheet + 俯视示意）、[报告模板](eval_report_template.md)、本表；出图脚本 `make_gallery.py` | — |

## 已知的跨项问题

- 任务 2、3 需要走路 / 推车，但现有 G1 是固定基座（base-fix），演示里的走路是动画。在 bmk5（移动接口）和 bmk1（可推购物车）定下来之前，这两个任务没法真跑。
- 契约 `kosmo_g1.yaml` 的 `door_swing.front` 只按 L0 写成 `-x`；L1–L4 的门朝向不同（L1/L2 朝 +Y，L3/L4 朝 +X），评 L1–L4 之前要按布局给。
- 任务 3 的 L3 / L4 饮料在岛台上，指令仍写“水吧台”。
- 现有演示视频都是脚本动画（开门 = 直接驱动铰链；保温杯 = 瞬移；推车 = 步态动画 + 吸附抓取 + kinematic 停车），不能当参考解。

## 刷新方法

```bash
ssh gpu 'cd /home/yelin/codes/maxinsights_sim_self && git log --oneline -20 && git status --short'
```
看到兄弟会话的新提交后，更新上表的“状态 / 产出”，把对应任务卡的 TBD 换成链接或内容。
