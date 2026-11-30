# Opus 5.5 + Agent2Act × kosmo G2：接入与批跑问题记录

2026-11-24 至 25 第一次在 P110 上批跑 15 个回合时遇到并修掉的问题。自动生成的仿真链路测试报告只写每轮的测试结果；这里留工程记录，后来的人查原因用。

## 接入 genie_sim

- kosmo 资产的刚体在 `<物体>/Model/Links/*` 下，根是不动的 Xform：判定钩子原来读根的位姿（倾倒判不出）、按根找铰接（门角读不到）。改为读根下第一个刚体 / 铰接根（`geniesim_hook._pose_path`、铰接查找回退）。
- 回合开始时给铰接物体加接触报告会让物理视图失效、第 0 帧终止：场景外壳里预先写好 `PhysxContactReportAPI`，钩子见到已有就跳过。
- 契约 id 与 prim 名不同会被重复跟踪，搬动时别名被判碰倒：契约 id 一律等于 prim 名。
- 朝上轴要在契约里标：保温壶 +Z，genie 饮料 / 购物车 +Y。购物车漏标时 K03 把没动的车判成倾倒 88°（已修，2ab7885）。
- G2 底盘固定：按离线可达图（genie_sim HardIK）重算 15 个站位（`build_g2_layouts.py`）；装饮料 L3/L4（岛台 1.18 m）右手只够得着 2 瓶，是本体限制。
- 保温壶握把手时 28 N 会甩、掉：夹爪力档 15（约 110–130 N）才稳，记为资产问题（壶盖也没有锁扣）。

## 批跑

- `ctr` 继承 stdin，把回合清单余下的行读走，第一次只起了 1 个回合：stdin 指向 `/dev/null`，清单走 fd 3。
- genie_sim 各段检查器的 StepOut 之和（保温壶 100 s、装饮料 210 s）短于判定卡时限，会提前结束回合：`BMK_STEPOUT_SCALE=2`。
- 外层 `timeout` 硬杀的回合没有录像、frames.json 和判定记录：加 `BMK_WALL_DEADLINE`，到点让 StepOut 判超时、回合正常结束。
- `${RESTORE:+VAR=...}` 在 bash 里不是赋值：改成显式 export。
- P110 → Mac 只有约 7 KB/s：规划器改在 P110 本机调 `claude -p`；视频在 P110 上剪短再传。
- 额度：推理强度 high、15 并行时一小时用掉 Claude Code 额度一半；降为 low、3 并行后仍在 22:28 用完。看门狗暂停、存档、02:04 恢复续跑，03:19 再次用完，07:00 恢复；07:13 起手动补跑没跑过的 7 个回合。
- 看门狗起新调度时用了 `capture_output` 的 subprocess 起后台进程，子进程继承管道导致等满 600 s 超时，新 run 也没记进汇总：改为 `Popen` + `DEVNULL` + 先记 run 再起（2026-11-25）。
- 汇总脚本墙钟计算 `t0=0` 被当成假值，墙钟全为 0：改为按各段 start/end 求和，被硬停的段用目录最后写入时间（2026-11-25）。
- 本机桥是整机共用的，日志落在先起桥的那个 run 目录：汇总改为扫所有 `bridge_calls.jsonl`、按回合时间窗过滤。

## 第一轮 0/14 的复盘与修正（2026-11-25）

14 个有效回合里只有 4 个是“做错”结束的（东西掉在目标外）；其余 10 个是没做完就被停（墙钟预算 7 个、额度硬停 2 个、Agent2Act 规划耗尽 1 个），没有一个跑满判定卡时限。逐项查证后的结论与修改：

| 问题 | 查证 | 修改 |
|---|---|---|
| 每次决策只推进 0.33 s 仿真 | Agent2Act `execute_steps=10`：规划出的动作只执行前 10 步、其余丢弃；Opus 每次约 21 s → 仿真 1 分钟 ≈ 墙钟 1 小时 | `configs/agent2act/g2_opus55_v2.json`：45 步；批跑按 t_max 估算所需墙钟，不够时提醒（need_wall.json） |
| 装饮料 L4 第 8 s 结束 | 不是 genie_sim 的 StepOut：Agent2Act `planning_exhausted`（五个候选都因“手臂当前关节角越界”被拒），`terminal_on_planning_exhaustion=true` 直接结束回合 | v2 配置改为 false（原地保持、下次再规划） |
| genie_sim 各段 StepOut 可能先于判定卡时限结束回合 | problems.json 每段写死 StepOut（抓取 600 步 = 20 s），任一段超就整回合失败 | `BMK_CARD_END=1`（geniesim_launch）：各段 StepOut 不再自己到期，判定卡判完（成功 / 致命违规 / t_max）才结束 |
| 移保温壶 L3/L4 “拿到目标 0.5 m 内”一抓起就满足 | 目标区边缘离起点只有 0.36 m（同一张水吧台右侧 0.5 m） | K02 `carried` 加“水平离开起点 ≥ 25 cm”；目标挪到 0.60 / 0.65 m（离线可达核对） |
| 移保温壶 L3 原设置本来做不到 | 壶朝向 66°、把手朝侧面，捏住后沿台面往哪边搬都逆解不通（thermos_sweep.py） | G2 外壳里壶转到 40°、站位壶右 0.30 m |
| 装饮料 L3/L4 只够得着 2 瓶、却要 3 瓶 | 原站位离台边 0.46 m；reach_island_sweep.py 扫出离台边 0.56 m 时右手可达窗口 0.72 m | 站位离台边 0.56 m、站到三瓶中点左侧 0.28 m；离线核对三瓶都可达 |
| G2 场景没用 BMK1 物理覆盖层 | 保温壶捏把手后 3/4 回合甩掉 / 倾倒；G1 场景早已有防弹飞的接触参数 | genie_g2/background.usda 叠加 ../physics/physics_overrides.usda |

复盘初稿里两条判断查证后是错的，已更正：
- “开微波炉的‘碰到门’开局 0.3–0.75 s 就满足、形同虚设”：不对。推理期间物理暂停，第一次决策后手臂在不到 1 仿真秒内就伸到门上是正常的；检查点本身没问题，不改。
- “微波炉应该固定在台面上”：不改。K01 卡把“柜体被拖动 ≥ 5 cm”当作故意设置的失败模式（真实店里微波炉就是放着的），L3/L4 推动 4–7 cm 是被测方的动作问题。

可行性检查：`POLICY=ref MAX_PARALLEL=15 bash tools/kosmo/p110_a2a_launch.sh "<截止>"`，15 个布局全用读真值的参考解（tools/kosmo/ref_server.py --manifest-task）跑一遍，必须都成功才算 BMK 合格。

## 2026-11-25 茶水间美化资产 + 渲染档位
- 资产：kosmo_5_tea_room_20261125_1.zip（sha256 bf69188d…daeed）解压在工作站 /data/yelin/access/。装进 genie_sim_assets/background/kosmo_appliances：
  background.usdc（FP32 ParticleField，4,399,572 个高斯，SH3，替换 background.usdz）、scene.usda、appliance_materials.usda、appliance_lighting.usda、preview.png、validation.json。
  assets/ 和 collision.usdc 与旧版逐字节相同，没动。旧 scene.usda 和 background.usdz 备份在 _bak_20261125_pre_tea_room/。genie_g2/ 外壳只叠加 ../scene.usda，自动用上新资产。
- 渲染：bmk/render_profiles.py 按《Kosmo_IsaacSim_渲染优化报告》实现两档：pt（静帧验收，Path Tracing 每次 16 SPP、累计 256 SPP、OptiX 开）和 rt2（评测回合，RTX Real-Time 2.0）。两档都用 tone mapping op 6、关自动曝光。
  评测由 BMK_RENDER_PROFILE 选档，p110_a2a_episode.sh 默认 rt2。
- 核对：tools/kosmo/render_check.py，机位 KosmoBalancedCamera，1200×840，在工作站的 Isaac 6.2 上跑，根场景和 G2 外壳结果一致。
  - pt：对 preview.png 亮度 SSIM 0.990，RGB MAE 0.77，单帧约 13–17 s。
  - rt2：SSIM 0.784，RGB MAE 4.75，色调一致、噪点更多，每帧 0.044 s。

## 2026-11-26 省额度：推理强度 medium + 图片内联

- 原因：P110 Opus 额度 5 小时窗口，同时 5 个 G2m 回合约 1.5 h 用完（11-26 两次中断）。
- 现行每次调用：约 6 张图（3 RGB + 3 深度），桥让 claude -p 用 Read 逐张看，约 7 轮；effort high，输出约 7k token，约 $0.30。
- 离线回放 4 个真实决策点（开微波炉 L1/L3、橘子 L0/L1 的 llm-request）：

  | 方式 | 每次花费 | 轮数 | 用时 | 输出 token |
  |---|---|---|---|---|
  | 现行（Read，high） | $0.30 | 7 | 64 s | 7263 |
  | 内联，high | $0.20 | 1 | 42 s | 4571 |
  | 内联，medium | $0.17 | 1 | 28 s | 3078 |
  | 内联，medium，不发深度图 | $0.14 | 1 | 30 s | 3282 |

  动作基本一致；只有橘子 L1 一处不同：现行“先下降再抓”，其余“直接合爪”。
- 已改：
  - g2crsb90d_opus55.json 改为 effort medium（15329ef）、endpoint 改到 18995 内联桥（f45661a）。
  - G1 仍用 18996 的 Read 桥。
  - 深度图暂时照发。
- 可比性：
  - K01 G2m（new instruction）5 个布局都是 high + Read 桥。
  - K02 L0/L1 是 high + Read 桥，L2–L4 起是 medium + 内联桥。
  - K03 全部 medium + 内联桥。
  - 报告封面的“推理强度”按实际调用统计。

## 2026-11-30 评测提速：规划器重试 / 对冲、按需渲染、队列与跨机分片

背景：11-26 那轮 10 个回合（P110，67.7k s 墙钟）里，等规划器占 78%（每次决策约 162 s），两次决策之间的仿真占 22%（约 47 s）。
Gemini 代理有 130 次调用失败（502 / 读超时），每次白等 13–600 s，合计约 43.5k s。

改动（缺省都开）：
- 规划器代理 tools/vertex_gemini_proxy.py：
  - 上游超时 280 s（原来 600 s，比 Agent2Act 的 300 s 还长，Agent2Act 已放弃的调用代理还在等）。
  - 120 s 没返回就再发一份（`--hedge-after`），谁先成功用谁。
  - 429/5xx 在剩余时间多于 20 s 时重发，最多 3 次（`--max-attempts`）。
  - 日志多记 attempts / hedged / winner。
  - Claude 桥 tools/claude_messages_bridge.py 超时也改成 290 s。
- 仿真（tools/kosmo/p110_a2a_episode.sh）：
  - 按需渲染：BMK_ON_DEMAND_RENDER=1，加 `--app.on_demand_render=true`。原来物理每拍都用 rt2 渲染三路相机，一个控制步约 0.35 s 墙钟；现在只在要观测时渲染。
  - 录像每 BMK_VIDEO_RENDER_EVERY=3 个控制步额外渲染一次，录像画面 10 Hz（帧数和时间轴不变）。
  - 观测前等落稳的上限 BMK_SETTLE_TIMEOUT=1.0 仿真秒（原 2.0；11-26 约 70% 的决策等满也没落稳）。
  - 回到原行为：`BMK_ON_DEMAND_RENDER=0 BMK_SETTLE_TIMEOUT=`。
- 按需渲染带出的两个问题，已在 bmk/adapters/geniesim_launch.py 修：
  - 恢复物理竞态：timeline.play 要等一次带渲染的 Kit 更新才生效。genie_sim 的 resume_physics 放渲染太早，物理停住，下一次物理线程调用 120 s 超时（mm-dev4b 开微波炉 L3 第 235 步）。
    修法 `_resume`：拿着渲染直到 world.is_playing()。
  - 不渲染的步读写被 PhysX 忽略（BMK_SYNC_PHYSICS_STEP=1，按需渲染时自动开）：
    - 原因：Isaac 6.x 的 world.step(render=False) 走 IPhysxSimulation.simulate()，这是异步模拟、不 fetch。物理步事件的订阅者在 PhysX 后台线程已开算时执行，setDriveTarget / copyInternalStateToCache 被判 “not allowed while simulation is running” 忽略，关节目标丢、状态旧。
    - 现象：未修的 spd2new 里 K03 推车每回合几百到三千条这类报错，参考解决策数约翻倍，move_orange L3 超时；旧配置 0 条。
    - 只补 fetch_results、或把 genie_sim 回调推迟到步后，都去不掉（冲突来自 simulate 内部的订阅者）。
    - 修法 `_sync_physics_step`：不渲染的步改调 omni.physx 的同步单步 `get_physx_interface().update_simulation(dt, t)`，这就是 Kit 主循环走的那条路。修后同一回合 120 步 0 条。
    - 排查工具：BMK_DEBUG_THREADS=1 用 carb 日志打主循环步 / 物理回调 / 写关节目标的线程和毫秒时间，能和 PhysX 报错对齐。
- 录像：webm 一直都有，是报告只认 clips/*_last11s.mp4，pick_clips.py 现在出 _fail / _success / _full。gen_pipeline_report.py 已改认这几种。
- 队列 + 失败重排 + 跨机分片（tools/kosmo/p110_a2a_batch.sh，借鉴 RoboScope Kit 的持久队列）：
  - 每轮 `$OUTB/queue/{pending,running,done,failed,cancelled}`，用 mv 认领；GPU 槽锁按机器名分目录 `$SIM/locks/<host>/`。
  - 基础设施失败判据：没有回合目录 / preflight_failed / 没有 hook result.json 且不是超时 124。命中后：
    - 失败目录挪到 `_retries/<task>.try<n>`，重新排队，最多 MAX_TRIES=3 次，离截止不足 30 分钟不再排；
    - 记一行到 queue/retries.jsonl。
  - 另一台机器加入同一轮：`BMK_SITE=… SITE_NAME=<机器> GPUS=… MAX_PARALLEL=… QUEUE_PAR_TOTAL=<两台合计并行> bash tools/bmk.sh join <run_id>`。它读 run_config.json，日志写 batch_<host>.log。
  - 看门狗续跑前先把旧轮 pending 里同名任务挪到 cancelled，已被认领的不重复起。
- 验证（2026-11-30，mm-dev4 / mm-dev4b，参考解，新配置对比旧配置）：

  | 布局 | 旧配置（每拍渲染、落稳 2 s） | 新配置（按需渲染 + 同步单步、落稳 1 s） | 墙钟提速 |
  |---|---|---|---|
  | open_microwave_l2 | 成功，103 次决策，924 s | 成功，103 次决策，509 s | 1.82× |
  | move_orange_l3 | 成功，87 次决策，1181 s | 成功，82 次决策，665 s | 1.78× |
  | cart_drinks_l1 | 成功，619 次决策，5509 s | 成功，691 次决策，3721 s | 1.48× |

  - PhysX “not allowed while simulation is running” 报错：每回合 0–1 条，和旧配置相同。
  - 录像 10 Hz 更新。
  - 队列：两台机器认领同一轮。被 SIGKILL 的回合判为基础设施失败，重排为 t2。
  - spd2new_20261130_093522_11935 是未修同步单步时跑的，结果作废。
