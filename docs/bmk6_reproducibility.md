# BMK 6：kosmo BMK 回合的可复现性

2026-11-24。测的是 `cart_drinks_to_cart/L0`，用 `kosmo/render_task3.py` 的脚本化回合：推车、抓三瓶饮料放进车里，物理 1/120 s，控制 1/30 s。环境是 Isaac Sim 6.2.0-rc.15，容器 geniesim4，RTX 5090。

## 结论

1. **CPU PhysX 在输入相同时逐位可复现。** 同进程重复、跨进程重复，最终位姿和完整轨迹（每 1 s 一个采样点）都完全相等。测过的 11 个设置都是这样，包括 enhanced determinism 关着的情况。所以“dry 跑和渲染跑的结果不一样”不是 PhysX 的随机性造成的。
2. **dry 和渲染结果不同的根因是渲染会额外推进物理。** `render_task3.py` 的 `grab_frame` 每帧调用 `rep.orchestrator.step(pause_timeline=False)`，时间轴在播放，所以每帧还会多走一个 rendering_dt 的物理（4 步）。这些步不经过 `substep_hooks`。结果是 PhysX 总步数从 5656 变成 11356，饮料最终位置平均偏移 132 mm。规则：只用 `SimulationContext.step(render=False)` 推进物理，用 `SimulationContext.render()` 刷新画面。评测运行器 `tools/g1/run_episode.py` 已经这么做，`render_task3.py` 还没改（已告知负责窗口）。
3. **每个设置单独都可复现，但换一个设置就会改变轨迹。** 换设置后，饮料落点相对 base 偏移 10–19 cm（瓶子在车里倒的方向不同）。三瓶在车内的结果不变。所以评测必须固定一套物理设置，并把它写进 manifest，否则不同批次的结果不能比较。
4. **对初始状态的微小扰动敏感，而且敏感程度和设置有关。** 饮料初始 xy 加 σ = 0.5 mm 的抖动（4 个配对 seed）后：
   - base 的落点分叉最多 185 mm，瓶子的姿态分叉最多 121°；
   - 开 enhanced determinism 后分叉最多 6 mm、17°。
   - base 不加抖动时，葡萄汁恰好是躺倒的结果，也就是说它处在分叉点附近。
   - 两组的成功都是 3/3（n 很小，只作为选择设置的参考）。
5. **跨机器同样逐位一致。** 工作站（AMD Ryzen 9 9900X，24 线程，RTX 5090）和 P110（AMD EPYC 9A75，256 线程，RTX PRO 6000）运行同一份脚本：base 和 det 的最终位姿、47 个轨迹采样点、PhysX 步数（5656）全部相同（`~/bmk6/WS2.json` 对 `~/bmk6/P110.json`）。两台机器上 manifest 校验都通过，Isaac 版本都是 6.2.0-rc.15。
   - 结论：在两台机器上，CPU 线程数和 GPU 型号都没有影响结果。
   - 但**回合代码本身一改，结果就变**：`render_task3.py` 在 799f892/28efe95 之后，同样的设置下落点变了。所以每条评测结果都要记录代码 commit，manifest 里也记了 commit。
6. **GPU 动力学不能用在现在的脚本上。** 设备默认是 CPU，脚本用 numpy 后端。把 `enableGPUDynamics` 打开后，读回的手掌位姿错约 0.37 m，抓取全部失败（0/3）。传 `device="cuda:0"` 会让后端切到 torch，脚本直接报错。

## 测量表

工具：`tools/bmk6/det_study.py` 在同一个 Isaac 进程里用 runpy 反复执行 `render_task3.py --mode dry`，不修改原文件。它在 physics 开始前打补丁写入设置，统计每一个 PhysX 步，并记录最终位姿和轨迹。汇总用 `tools/bmk6/analyze.py`。原始数据在工作站 `~/bmk6/{A,X1,X2,B,C,D}.json`。

各列含义：
- 「in-cart」用 BMK 4 的车筐盒（`bmk/kosmo_layout.py` 里的 BASKET_LO/HI）判定，数的是在车里的瓶数；
- 「偏移」是该变体平均落点相对 base 的最大距离，单位 mm；
- 「分叉」是重复之间的最大距离，单位 mm。

| 变体 | 设置 | 次数 | PhysX 步 | s/次 | 分叉 mm | 姿态分叉 ° | in-cart | 偏移 mm |
|---|---|---|---|---|---|---|---|---|
| base | 原样：CPU、TGS、CCD 开、stabilization 关、per-body 迭代数 | 4 同进程 + 2 跨进程 | 5656 | 130 | **0** | 0 | 3,3,3,3,3,3 | — |
| render_on | base + 每帧 replicator 渲染（video 模式，不落盘） | 2 | **11356** | 444 | 0 | 0 | 3,3 | **132** |
| det | enhanced determinism 开 | 3 同进程 + 2 跨进程 | 5656 | 124 | **0** | 0 | 3,3,3,3,3 | 106 |
| det_it16 | det + 位置迭代 16 / 速度迭代 1（场景级强制） | 2 | 5656 | 110 | 0 | 0 | 3,3 | 193 |
| det_sub2 | det + dt 1/240（每个控制 tick 2 步） | 2 | 11310 | 163 | 0 | 0 | 3,3 | 105 |
| det_stab | det + stabilization 开 | 2 | 5656 | 116 | 0 | 0 | 3,3 | 104 |
| det_noccd | det + CCD 关 | 2 | 5656 | 125 | 0 | 0 | 3,3 | 106 |
| det_pgs | det + PGS 求解器 | 2 | 5656 | 103 | 0 | 0 | 3,3 | 124 |
| gpu_dyn | base + enableGPUDynamics/GPU broadphase（设备仍是 CPU） | 2 | 5656 | 154 | 0 | 0 | **0,0** | 1584 |
| jitter0.5_base | base，饮料初始 xy 抖动 σ = 0.5 mm | 4 seed | 5656 | 61 | **185** | 121 | 3,3,3,3 | 95 |
| jitter0.5_det | det，同样 4 个抖动 seed | 4 seed | 5656 | 63 | **5.9** | 17 | 3,3,3,3 | 106 |
| canonical | `bmk.sim_settings.CANONICAL`（= det 的显式写法，经 `apply_physics_settings` 写入） | 2 | 5656 | 59 | 0 | 0 | 3,3 | 106（与 det 逐位相同） |

各项设置的影响汇总：

| 设置项 | 同输入可复现？ | 结果会变？ | 备注 |
|---|---|---|---|
| 固定物理 dt | 是 | dt 减半（sub2）落点偏移约 1 mm（相对 det） | 耗时 ×1.3 |
| 求解器迭代数 | 是 | 强制 16/1 后落点偏移约 19 cm | per-body 值保持原样 |
| enhanced determinism | 是（关着也是） | 偏移约 11 cm；对 0.5 mm 扰动的分叉从 185 mm 降到 6 mm | 不增加耗时 |
| GPU 还是 CPU | CPU 是；GPU 与脚本不兼容 | — | 详见结论 5 |
| CCD | 是 | 本回合无影响（det_noccd 与 det 逐位相同） | |
| stabilization | 是 | 约 1 mm | |
| 渲染开/关 | 都可复现，但两者不同 | 偏移 132 mm，PhysX 步数翻倍 | 根因见结论 2 |
| 每帧子步数 | 是 | 同“固定物理 dt” | |

## 推荐的规范设置（`bmk/sim_settings.py` → `canonical(base)`）

dt 跟机器人和策略走：
- 固定底座 G1（render_task*.py，run_episode 的 fixed 模式）用 `canonical("fixed")`，dt = 1/120；
- 行走 G1 用 `canonical("floating")`，dt = 1/200，这是行走策略的训练频率。

两套设置只有 dt 不同。如果运行器自己设 dt，就调用 `apply_physics_settings(stage, canonical(), set_dt=False)`，只写求解器和确定性相关的项。行走模式（1/200）已验证：
- 在 P110 上用 `tools/g1/loco_bench.py --canonical` 跑同样三条指令（vx 0.3；wz 0.5；vx 0.2 + vy 0.1，每条 5 s），两个独立进程的输出 66 行逐行相同（精度 mm / 0.1°），其中包含行走策略的闭环推理（run 20261124_220021_7427）。
- 「G1 行走策略接入评测运行器」会话实测，CPU PhysX（canonical）下行走的速度和稳定性与默认设置几乎一样：vx 0.3 走 5 s，canonical 下前进 0.900 m、默认设置下 0.884 m，都没有摔倒。
- `run_episode.py` 已改用 `canonical(args.base)`，开跑前执行 `manifest.verify`。不一致时只在 result.json 里标记，不拒跑。

| 项 | 值 | 理由 |
|---|---|---|
| physics_dt | fixed 1/120、floating 1/200，每个控制 tick 1 步 | 与脚本和行走策略的训练频率一致；1/120 下 dt 减半几乎不改变结果，却慢 30% |
| device | CPU（MBP broadphase，GPU dynamics 关） | 逐位可复现；与 numpy 后端的运行器兼容 |
| enhanced determinism | 开 | 不增加耗时；PhysX 文档说明它让结果不依赖场景插入顺序；本次实测对微小扰动明显更稳 |
| solver | TGS | Isaac 默认值 |
| 迭代数 | 不强制（用资产里的 per-body 值） | 强制会改变资产作者调好的行为，而且本回合测不出好处 |
| CCD / stabilization | 开 / 关（CPU 默认值，显式写死） | 显式写出来，以后 Isaac 改默认值也不会悄悄变 |
| 渲染 | 只用 `sim.render()` | 渲染不能推进物理 |

使用方法有两种：
- 在 physics 开始前调用 `from bmk.sim_settings import apply_physics_settings; apply_physics_settings(stage)`；
- 或者把 `configs/bmk_physics_settings.usda` 作为任务 USD 的第一个 subLayer。这个文件由 `python -m bmk.sim_settings --write-layer` 生成，它是 `over /World/PhysicsScene`，不含 dt。注意 `SimulationContext` 的构造函数会改写场景的 GPU 和 CCD 属性，所以用它的运行器应在构造之后调用 `apply_physics_settings()`。

## 每个 (task, layout, seed) 需要重复几次

- 物理本身是逐位可复现的，所以**策略确定时**（脚本、贪心解码、固定推理 seed，并且 GPU 推理确定），每个 (task, layout, seed) **跑 1 次就够了**，重复不会带来新信息。
- 策略有随机性时（采样解码、扩散策略、GPU 推理不确定），结果的方差来自策略，不来自物理。建议每个 (task, layout, seed) 跑 **3 次**，用来估计策略方差、标记结果不稳定的 seed。
- 成功率的精度主要靠 **seed 数量**，不是重复次数。结论 4 说明亚毫米级的初始差异就能把落点改变 10–20 cm，所以重复同一个初始状态覆盖不到这部分方差，应该通过 BMK 3 的初始状态随机化（不同 seed）来覆盖。
- 成功率 95% 置信区间的半宽 ≈ 1.96·√(p(1−p)/N)，p = 0.5 时最宽：

| 每个格子的回合数 N | 半宽 |
|---|---|
| 25 | ±20 个百分点 |
| 50 | ±14 个百分点 |
| 100 | ±10 个百分点 |

  建议：
  - 每个 (task, layout) 至少 **10 个 seed**。每个任务 5 个 layout，合计 50 个回合，任务级成功率 ±14 个百分点；
  - 要比较两个模型的任务级差异时，用 **20 个 seed/layout**（每任务 100 个回合）。
  - 区间沿用评测框架现有的 bootstrap（`bmk/sweep.py`）。
- 只要变动任何一项物理设置或资产，旧结果就作废，需要重跑。由下面的 manifest 来保证这一点。

## 资产/版本冻结（`bmk/manifest.py`）

- 生成：`tools/bmk6/manifest.sh generate`。它在容器里用 Isaac 自带的 pxr，`UsdUtils.ComputeAllDependencies` 会递归找出 subLayer、reference、payload 和贴图。另外加上任务目录旁的 `*_plan.json`。每个文件记 sha256 和大小，同时记录：
  - Isaac Sim 版本（`/isaac-sim/VERSION`）；
  - 容器镜像名@镜像 id；
  - 代码 commit。
- 当前快照 `configs/bmk_manifest.json`：18 个任务 USD（3 个顶层 + 15 个 layout），99 个文件，659.8 MB。
- 校验：`tools/bmk6/manifest.sh verify [--task <相对路径>]`，在宿主机上用普通 python3 运行，退出码 0 表示一致。也可以在代码里调用 `bmk.manifest.verify(...)`。
  - 哈希按 (路径, 大小, mtime) 缓存。整套校验首次约 1 s，因为盘快。
  - 资产缺失或内容改变、Isaac 版本或镜像变化都算失败。代码 commit 不同只报告，不算失败，因为每条评测结果都应该记录自己的 commit。machine（CPU、GPU 型号）也是只报告、不算失败，`--strict-machine` 可以把它变成失败。
- 评测开始时：评测运行器（`tools/g1/run_episode.py` 或 `bmk_bench`，归「仿真测评代码迁移方案」窗口）应在加载 stage 之前调用 `verify(manifest, assets_root, tasks=[该任务 USD])`，不一致就拒绝运行，或在结果里打上标记。
- 场景或资产有意更新后，重新生成 manifest 并提交。注意：cart_drinks_to_cart 的 L3/L4 在快照时还没有 `_plan.json`。

## 复现本研究

```
tools/bmk6/study.sh <name> <variants.json>      # 一个 Isaac 进程，占一个 gpu_slot，日志在 ~/bmk6/<name>.log
python3 tools/bmk6/analyze.py ~/bmk6/*.json
```

变体文件在 `tools/bmk6/variants/`。`run.sh` 把仓库复制到容器里本会话专用的目录 `/home/isaac-sim/bmk6_mss`，不会碰共享的 `maxinsights_sim_self` 副本。

## 未覆盖 / 后续

- 只测了 task 3 的 L0。另外两个任务（微波炉门的关节、保温壶）没有单独测。物理设置相同，结论 1–3 预计同样成立，但对扰动的敏感度要各自测。
- 跨机器只比较了这两台机器，而且两台都是 AMD CPU。Intel CPU 没有测。manifest 记录了机器信息（CPU、GPU），不一致时只报告；需要严格时用 `--strict-machine`。
- 1/200 下只比较了打印精度（mm），没有逐位比对完整状态。
- G2（Genie Sim 路径，`bmk_bench.sh`）**不接入**这套设置（用户 2026-11-25 决定）：G1 和 G2 是不同类型的机器人，结果本来就不直接比；G2 的夹爪力、门摩擦等参数是在 Genie Sim 自己的物理设置下调好的，改设置会让它们和已有 G2 基线失效。G2 的物理由 Genie Sim 的 app.py 建立（`APICore._configure_physics_scene`）：`enable_gpu_dynamics` 缺省关（CPU 动力学），120 Hz，没开增强确定性，TGS / CCD / 稳定化取 Isaac 缺省。G2 的可复现性没有测；需要时可在 `_configure_physics_scene` 之后调 `bmk.sim_settings.apply_physics_settings(stage, canonical(), set_dt=False)`。
- 策略推理（GPU）的确定性属于 BMK 7/运行器的范围，这里没有覆盖。
