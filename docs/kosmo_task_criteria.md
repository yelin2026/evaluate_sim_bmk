# Kosmo 家电店 3 个任务的判定（K01–K03，BMK 4）

卡片：`specs/tasks/K01.yaml`（open_microwave）、`K02.yaml`（move_orange_to_table，0.2.0 起是橘子，见 docs/kosmo_tasks/K02_orange.md）、`K03.yaml`（cart_drinks_to_cart）。
CompositeJudge 照常判成功 / 进度；`bmk/kosmo_metrics.py` 在同一判定器跑完后补“不论成败都记的扣分标签”和连续指标。
阈值只改卡片；几何参数全部来自 layout JSON（`bmk/kosmo_layout.py`），5 个 layout 和 BMK3 的随机变体共用一张卡。

## 怎么跑
```bash
# 绑定：从任务 USD（含变体）的 layout_json 生成
python -m bmk.kosmo_layout bindings <kosmo>/tasks/move_orange_to_table/L2.usda
# → {"task": ..., "spec": "specs/tasks/K02.yaml", "bindings": {"orange": "Orange", "goal_table": ..., "geo": {...}}}
# 在线判定 / tools/replay.py 要的是里面的 bindings，用 --only 直接打印它：
BMK_BINDINGS="$(python -m bmk.kosmo_layout bindings --only <任务 USD>)"   # BMK_SPEC=specs/tasks/K0x.yaml
# 离线重判一段录像（成功 / 进度 / 部分得分 / 扣分 / 指标）
python -m bmk.kosmo_metrics out/runs_g1/<回合> <任务 USD>     # 容器里跑；G2 回合加 --contract contracts/placeholder_geniesim.yaml
```
时限 t_max 按**控制步数**计（t_max × control_hz，control_hz 取回合 meta.json），与钩子、replay.py 一致；
推理期间物理不暂停时，结束时刻的仿真时间会长于 t_max（G2 π0.5 回合按 K01 0.1.1 的 60 s：1800 步 ≈ 92 s 仿真时间；0.1.2 起 90 s = 2700 步）。

## 成功、部分得分、扣分

| | K01 开微波炉 | K02 把橘子拿到卡座桌 | K03 推车装饮料 |
|---|---|---|---|
| 成功（goal，连续保持） | 门 ≥ 60°，1 s | 橘子在目标桌多边形内、底面离台面 ≤ 2 cm、已松手，2 s（不判倾斜） | 3 瓶都在车筐内腔（车的局部系）且已松手、车倾斜 < 15°，2 s |
| 检查点（进度分 = 达成数 / 总数） | 碰到微波炉（只计进度，不是成功条件）→ 门 ≥ 20° → ≥ 45° → ≥ 60°（保持 1 s，到结束不能关回） | 抓住（到放下前不能掉）→ 抬起 ≥ 5 cm → 拿着离起点 ≥ 25 cm 且到目标桌 0.5 m 内 → 放好（1 s） | 握住车 → 车停到柜台边（外形 ≤ 30 cm、离饮料中心 ≤ 0.9 m、1 s）→ 每瓶：抓住 → 抬起 ≥ 3 cm → 进车筐并松手（1 s，到结束不能掉出） |
| 部分得分（kosmo_metrics.partial） | touched、door_max_deg | grasp / lifted / carried / placed、max_lift_cm | cart_held、cart_at_counter、drinks_grasped / lifted / placed / in_cart（0–3） |
| 连续指标（metrics） | door_final_deg、mw_disp_cm、robot_start_dist_m、robot_min_dist_m | goal_dist_m、min_goal_dist_m、carry_cm、bottom_gap_cm | cart_counter_gap_cm、cart_max_tilt_deg、cart_max_speed_mps |
| 致命违规（当帧判失败） | knock_over、fallen | knock_over、drop_outside、fallen | knock_over、drop_outside、fallen |
| 计数违规 | push（其他物体 > 2 cm） | 同左 | 同左 |
| 扣分标签（penalties） | never_touched、insufficient_opening、door_closed_again、microwave_moved（≥ 5 cm）、microwave_tipped、others_disturbed（≥ 2 cm）、robot_hit_furniture、blocked_by_robot、robot_fell | never_grasped、dropped_in_transit、orange_on_floor、wrong_place、orange_rolled_off、still_holding、others_disturbed、robot_hit_furniture、robot_fell | cart_not_at_counter、cart_tipped（≥ 15°）、cart_hit_counter（贴边时 ≥ 0.3 m/s）、drink_on_floor、drink_dropped_in_transit、drink_fell_out、not_all_in_cart、others_disturbed、robot_hit_furniture、robot_fell |
| 开局 | 站在过道上（离门面约 0.69 m），要先走到微波炉前（0.1.2 起） | — | — |
| 时限 t_max | 90 s（0.1.1 为 60 s） | 180 s | 300 s |

时限是估计值（开局站位、行走 0.3–0.5 m/s、抓放次数），等 BMK2 参考解出来按“示范时长 × 2”校准。

## 几何从哪来
- 台面多边形 `specs/kosmo/surfaces.json`：卡座桌 T07–T11 取 `tasks/free_space.json` 空闲格最大连通块的凸包（外扩半格）；水吧台、岛台取 collision.usdc 支撑面的水平范围。重新生成：`python -m bmk.kosmo_layout surfaces <free_space.json>`。
- 微波炉门朝向按 layout 的 yaw（`mw_front`），挡门判据 `in_door_swing` 用它，不用契约里写死的 front: -x。
- 车筐内腔：购物车 entity 局部系（y 朝上）x ±0.359、y 0.06–0.46、z ±0.189（collision 立方体内缩 1 cm，上沿放宽到车沿上方 5 cm）。

## 已知限制 / 依赖
- **饮料和购物车的 prim 必须指向 `<名>/entity`**（已写进 `contracts/kosmo_g1.yaml`）：根是不动的 Xform，旁边还有不动的 lowpoly 方块，指向根时位姿永远是初始值、包围盒会并上 lowpoly。场景里其他带 entity 的物体（扫描布景的盒子等）若也是这种结构，`others_moved` / push 看不到它们被碰动。
- 机器人撞台只看骨盆离台面投影 < 10 cm：G1 runner 没填 `robot_scene_impulse`，机身碰的是整块扫描网格 `Collision/Mesh`，接触分不出是柜台还是地面。手臂伸到台面上方不算。
- 购物车撞台按“外形贴到柜台投影 2 cm 内时水平速度 ≥ 0.3 m/s”判，速度由相邻两帧（20 Hz）差分。
- 真实录像（tests/data/kosmo/）：门被转到 85° 时，微波炉柜体被反作用带着滑了 2.3 cm、转了 5.5°，所以 microwave_moved 取 5 cm。
- K02 的 orange_rolled_off 用 `step_done placed`（放好过）+ 已松手 + 不在台面上，不用 `step_lost`：持续检查丢失要等 1 s 宽限，橘子滚下桌落地时 drop_outside 当帧就结束回合，step_lost 来不及成立。
- 抓取用 `holding`（夹爪闭合且指面接触），Dex1 开合标定由 runner 给（BMK_GRIP_OPEN / DELTA）。
