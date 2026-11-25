# G2 评测流程与 kosmo BMK 设置对齐清单

审计日期：2026-11-25 12:50（仓库 HEAD `d5ee90d`，另一窗口最新物理提交 `3427b66`）。
对比对象："Isaac Sim 仿真场景搭建"窗口给宇树 G1 维护的 kosmo BMK，包括 `kosmo/layouts.py`、`specs/tasks/K01–K03.yaml`、
`contracts/`、`kosmo/physics/`、`kosmo/build_tasks.py` 生成的任务 USD、`kosmo/variants.py`。
G2 流程：`tools/kosmo/build_g2_layouts.py`（固定底盘，`685ed05`），以及正在做的可移动底盘 `tools/kosmo/g2m/`（三个任务会话）。

"谁来改"一栏：
- **本会话**：G2 外壳共用层、判定钩子、汇总脚本。
- **任务会话**：g2m-microwave / g2m-thermos / g2m-cart。
- **另一窗口**：布局、判定卡、契约、物理层、参考解。

## 〇、K02 已改为"把橘子拿到卡座桌"（2026-11-25 用户决定，定义见 `docs/kosmo_tasks/K02_orange.md`，`a15dc1d`）

原 K02"搬保温壶"太难：平行指要准确捏住把手，搬运时壶会在手里转动或滑脱。下面第二、四、五节里关于保温壶的条目（把手碰撞盒、`GRIPPER_FORCE=15`、`THERMOS_YAW_G2` 等）只对旧回合有意义，新 K02 以本节为准。

| 项 | 新定义（G1、G2 共用） | G2 现状 / 要做的 | 谁来改 |
|---|---|---|---|
| 任务名 | `move_orange_to_table`（替换 `move_thermos_to_table`）；判定卡仍是 `specs/tasks/K02.yaml`，升到 0.2.0 | G2 移动版的配置是 `configs/kosmo_g2m/move_orange.json` | 判定卡、`bmk/kosmo_layout.py`：另一窗口；G2 布局和参考解：原 g2m-thermos 会话 |
| 物体 | 橘子 `assets/fruit/orange/orange.usd`（`fruit_261124.zip`），7.4×7.4×6.4 cm，0.174 kg；场景路径 `/World/Objects/Orange`，绑定参数名 `orange`，类别 `orange`。`orange2`、`apple` 暂不用，旧的 `revo_orange*` 不用 | 要放进 G2 场景。挂在背景外壳的 `/World/Objects/Orange` 下，契约 id、prim 名才和 G1 一致；放前景（`/Workspace/Objects`）的话，契约要另加一条 G2 条目 | 原 g2m-thermos 会话；契约条目：另一窗口 |
| 物理 | **用资产自带的物理参数**：静 / 动摩擦 0.5 / 0.4，弹性 0.08，质量 0.174 kg。物理层 `physics_overrides.usda` 里没有橘子的条目 | G2 外壳不用加覆盖，也不要改橘子的质量和摩擦。G2 夹爪力（`gripper_drive_max_force`）要按橘子重新验证：原来的 15 是给保温壶把手定的 | 原 g2m-thermos 会话 |
| 起点 | 水吧台台面，原来被抓的那只壶的前方，离台边约 0.25 m（壶不动），按各平台的可达性定 | G2 按自己的可达性定，写进 g2m 布局 | 原 g2m-thermos 会话 |
| 目标桌 | 沿用原 K02 各布局的目标桌（G1：L0 T11 … L4 T08；G2 移动版沿用 g2m 已定的目标桌） | 沿用 | — |
| 检查点 | grasp → lifted（≥ 5 cm）→ carried（抓着、离起点 ≥ 25 cm、到目标桌 0.5 m 内）→ placed（在台面多边形内，底面在台面 ±2 cm，已松手，连续 1 s）；进度分 = 达成数 / 4 | 钩子：等新卡提交后核对谓词。原 K02 用到的谓词钩子都支持；新卡只要不引入新谓词就不用改钩子 | 本会话（新卡提交后核对） |
| 新卡核对（`e96b569`，K02 0.2.0） | 新卡比旧卡只多了两个失败标签名（orange_on_floor、orange_rolled_off），没有新谓词 | **钩子不用改**。**`bmk/kosmo_metrics.py` 已改**：K02 的分项进度和指标原来写死参数 `$thermos`，新卡的参数是 `orange`，这样会算不出来；现在按绑定选参数，橘子不算倾斜。用开微波炉回合的 states 把 KettleFrontLeft 改名成 Orange，按新卡重判：4 个检查点、目标距离、底面间隙、never_grasped 都正常算出 | 本会话（已改） |
| orange_rolled_off 判不出来（已修） | 条件 = placed 达成后丢失（step_lost）+ 已松手 + 不在台面上 | 判定核心的持续检查要求不成立满 `keep_grace_s`（1 s）才记丢失。橘子从 0.72 m 的桌子滚落到地面只要约 0.4 s，`drop_outside` 是致命违规，当场结束回合，所以丢失没记上，这个标签在最典型的情况下判不出来（合成回合实测）。**已改 `bmk/composite.py`**：`result()` 结束时把持续期内已经不成立、但还没满宽限的检查点补记一次丢失（`at_end`）。新增 `tests/test_k02_orange.py`：滚落回合标出 orange_rolled_off、orange_on_floor，不滚的回合判成功、没有扣分。全部 808 个测试通过 | 本会话（已改；G2 的 BmkJudgeHook 和离线重判用的是同一个判定器） |
| 后续（db76fbd，BMK4） | 卡里 orange_rolled_off 改用 `step_done: placed`（不依赖丢失记录），goal_table 改成枚举 T07–T11；两份契约已加 Orange（G1 `/World/Objects/Orange`，G2 `/Workspace/Objects/Orange`） | 和本会话 b456842 的"结束时补记丢失"放在一起：`tests/test_k02_orange.py` 和全部 808 个测试通过，没有冲突。补记丢失仍然保留，其他用 step_lost 的标签也需要它 | 已核对 |
| 契约里的橘子 | 卡里写 `orange: {category: [orange]}`，场景路径 `/World/Objects/Orange` | ~~两份契约都还没有 orange 类别~~ 已由 BMK4 在 db76fbd 补上 | **另一窗口**：在契约里加 orange 类别（Orange，prim `/World/Objects/Orange`；资产根就是刚体，不用加 `/entity`）。G2 如果把橘子放前景，prim 要写 `/Workspace/Objects/Orange` |
| 成功 | placed 连续 2 s（t_hold）；去掉倾斜条件（橘子没有朝向） | — | 另一窗口 |
| t_max | 仍是 180 s（未校准） | — | 另一窗口 |
| 违规 | knock_over（壶等其他物体倒了 / 掉了，致命）、push > 2 cm（只计数）、drop_outside（橘子掉地上，致命）、fallen | — | 另一窗口 |
| 失败标签 | never_grasped、dropped_in_transit、orange_on_floor、wrong_place、orange_rolled_off（放上桌后滚出台面）、still_holding、others_disturbed、robot_hit_furniture、robot_fell | 报告词表已改（见下） | 本会话（已改） |
| 报告名 | K02 把橘子拿到卡座桌 | **已改**：`report_auto.py` 的 `TASK_ZH`、`CP_ZH.grasp`、K02 结论句，新增 `PENALTY_ZH` / `penalty_zh()`（回合表的扣分列显示中文，K02 按上面的新标签）；`gen_pipeline_report.py` 的任务顺序认 `move_orange`（旧 `move_thermos` 回合仍归 K02） | 本会话 |

## 一、用户定的例外（有意不同，不跟随另一窗口）

| 项 | 另一窗口（G1） | G2 | 说明 |
|---|---|---|---|
| 开微波炉布局 | L0 在水吧台，L1–L4 在卡座桌 T11/T10/T08/T07，门朝向不同；微波炉柜体不固定（10.5 kg） | **5 个布局都在水吧台，柜体物理固定** | 用户定。连带影响：K01 的 `microwave_moved` / `microwave_tipped` 在 G2 上不会触发；判定绑定 `geo`（`mw_front`、`support`、`furniture`）要按水吧台上的实际位姿重新生成，不能用 G1 L1–L4 的卡座桌几何 |
| 装饮料布局 | L0–L2 在水吧台，L3/L4 在卡座桌 T07/T08（`d79654d`） | **5 个布局的饮料都在水吧台** | 用户定。连带影响：K03 绑定里的 `geo.counter` / `counter_polygon` 要用水吧台 |

## 二、共用部分（本会话负责）

| # | 项 | 另一窗口怎么设 | G2 原来怎么设 | 结论 / 处理 |
|---|---|---|---|---|
| 1 | 物理覆盖层是不是最新 | `kosmo/physics/physics_overrides.usda`（`3427b66`：Dex1 两指联动 60 N、保温壶把手加平面碰撞盒），由 `build_tasks.py` 拷到资产侧 `kosmo_appliances/physics/` | G2 外壳 `genie_g2/background.usda` 已经叠加资产侧那份（`../physics/physics_overrides.usda`） | **已一致，不用改**。资产侧副本 12:34 已刷新成 `3427b66`；离线合成核对：保温壶 `handle_bar_box` 已出现，maxDepenetration 0.5，solver 32 次。另一窗口以后再改物理层，只要它重跑 `build_tasks.py`，G2 外壳会自动跟上 |
| 2 | 任务 USD 的门铰链"door holds closed" | `build_tasks.py` 在 open_microwave 任务 USD 里把 `door_hinge` 静摩擦 0.654 → 1.5 N·m（`5d692b7`） | G2 外壳叠的是 `../scene.usda`，不是任务 USD，所以没带上（实测 0.654） | **已改**：`genie_g2/background.usda` 加 `Microwave/Model/Joints/door_hinge` 静摩擦 1.5。三个任务的场景里都有这台微波炉，门不动时没有副作用。离线核对 `open_microwave_l0` 合成值为 1.5；验证回合见第六节 |
| 3 | 任务 USD 里的饮料 / 购物车物理 | 饮料和购物车放在 `/World/Objects/<名>`，物理层直接生效：饮料质量 0.45/0.45/0.35、convexHull、CCD、摩擦 0.5/0.4（average）；购物车重拟合碰撞体、4 个滑块轮、把手碰撞、材质 | G2 的饮料和购物车是 genie_sim 前景物体（`llm_task/.../scene.usda`，挂在 `/Workspace/Objects`），物理层路径匹配不到，**全都没生效**；质量还是 0.55/0.55/0.35；车筐碰撞体还是 `5d692b7` 之前的旧尺寸 | 只和装饮料有关，**由 g2m-cart 改**（已发消息，做法见第四节）。外壳没法代改：前景物体路径不同 |
| 4 | 判定钩子支持的谓词 | K01–K03 v0.1.0，自 `685ed05` 起没改过 | `bmk/kosmo_predicates.py` + `bmk/composite.py` | **已一致，不用改**。逐个对过三张卡 steps / goal / failure_tags / violations 里用到的谓词，钩子都支持 |
| 5 | 汇总脚本的时限口径 | 判定卡 `t_max` 按控制步计（`bmk.kosmo_metrics` 读 `meta.json` 的 `control_hz`，和在线钩子、`tools/replay.py` 一样） | `a2a_report_data.py` 调 `score_episode` 时没传 `control_hz`，离线重判按仿真秒算。开微波炉 L0/L3 出现过在线判 timeout、离线判 episode_ended 的不一致 | **已改**：传 `meta.json` 的 `control_hz`。用本地一个装饮料回合核对：不传时没有步数，传了以后按 630/9000 控制步计 |
| 6 | 物理场景 / CCD | 物理层在 `/World/PhysicsScene` 打开 CCD | genie_sim 自己建 `/physicsScene`，并在 `app.py` 里 `enable_ccd(True)` | **不用改**。G2 场景里有两个 PhysicsScene（`scene.usda` 自带一个），这是原来就有的情况；CCD 两边都开着 |
| 7 | BMK6 规范物理设置（`bmk/sim_settings.py`：CPU PhysX、120 Hz、迭代次数） | G1 运行器用 | G2 用 genie_sim 自己的设置（物理步长、GPU 动力学由 genie_sim 定） | **不适用**：两个仿真器不同。G2 的可复现性另算，不在本次范围 |
| 8 | 夹爪 | Dex1：手指联动，上限 60 N，指垫材料静 1.2 / 动 1.0 | G2 夹爪力由 genie_sim 参数 `gripper_drive_max_force` 决定（默认 4；保温壶要 15） | **不适用**：物理层里 `/World/Robot` 的 Dex1 条目在 G2 场景里匹配不到，也不该匹配 |

## 三、要另一窗口改的（本会话不改它们的文件）

| # | 项 | 问题 | 建议 | 影响 |
|---|---|---|---|---|
| A | `bmk/kosmo_layout.py` 的 `BASKET_LO/HI`（K03 "在车里"判定盒） | 还是旧碰撞体的尺寸（x ±0.359，y 0.06–0.46）。`5d692b7` 已把车筐改成：底板顶面 y 0.07，四壁到 y 0.32，把手端墙 x +0.30，另一端墙 x −0.40 | 改成按新碰撞体：x 约 −0.38 ~ +0.28，y 0.06 ~ 0.37（车沿 0.32 + 5 cm），z ±0.19 | G1 和 G2 的 K03 都受影响：判定盒比车筐长出把手端约 7 cm，高出车沿约 14 cm，会把挂在车沿外或没放进去的瓶子判成"在车里" |
| B | K01–K03 时限 `t_max` 60 / 180 / 300 s | 卡里写"等参考解示范时长 ×2 校准"，还没校准；参考解已有部分结果（`kosmo/oracle_plans/`、`0ec9b2f`） | 参考解跑通后按示范时长校准 | G2 的 `problems.json` 最后一段 StepOut 读卡里的 `t_max`，校准后要重新生成 |
| C | 判定卡 `body: {embodiments: [biped]}`、卡名写"G1" | G2 是轮式，钩子目前不检查这一项 | 加 `wheeled`，或者改成不限定 | 只是标注问题 |
| D | 契约 `placeholder_geniesim.yaml` 的 G2 购物车 / 饮料条目 | 购物车 `cavity` 是固定的世界坐标盒（按旧车位、旧碰撞体量的）；推车以后车会动，这个盒子就不对了。K03 用的是随车的 `in_local_box`，不受影响 | 等 g2m-cart 定好车的路径和物体挂载方式以后，按需要更新 prim 路径（前景 `/Workspace/Objects/<名>`，或者背景 `/World/Objects/<名>/entity`），把 cavity 改成按车身局部系，或者删掉 | 契约归另一窗口管；g2m-cart 定好以后，经用户同意由谁改都可以 |

## 四、只和某个任务有关的差异（已发给对应会话）

### 开微波炉 → g2m-microwave
1. 门铰链静摩擦 1.5：已经放进共用外壳。g2m 的外壳只要叠加 `genie_g2/background.usda` 就会带上，自己不用再写；不经过它的话要自己加。
2. 有意不同：5 个布局都放水吧台，并且物理固定。K01 判定绑定要按水吧台上的实际位姿生成（`mw_front` 按微波炉 yaw 算，`support: wall_counter`，`furniture` 用水吧台多边形）。现在 `configs/kosmo_g2/manifest.json` 里 L1–L4 是卡座桌的几何，不能照搬。柜体固定以后，`microwave_moved` / `microwave_tipped` 不会触发，这是预期的。
3. 起点：G1 开局就站在操作位（`kosmo/layouts.py` 各布局的 `robot_xy` / `robot_yaw_deg`）。微波炉改到水吧台以后，G2 起点要自己定：建议和其他任务一样在过道里，离门的距离不小于变体规则里的 0.80 m，并且站在门扫过的区域外面。
4. t_max 60 s 还没按参考解校准。

### 移保温壶 → g2m-thermos
1. 物理层 `3427b66` 给 4 只保温壶的把手直杆加了平面碰撞盒 `handle_bar_box`（22×30×72 mm，比圆杆每边凸出 1 mm）。G2 外壳已经自动带上了。把手的接触几何变了，参考解的捏取点和 `GRIPPER_FORCE=15` 要重新验证。
2. 可移动底盘以后，目标应回到和另一窗口一致的 T11 桌面（K02 `goal_surface`：顶面 z 0.723，x[−4.6,−3.95]，y[−7.95,−6.8]）。固定底盘时为了够得着做的改动都要撤掉：目标改成岛台或水吧台侧边、`THERMOS_YAW_G2`（L2 0°、L3 40°）、`THERMOS_SIDE_GOAL_D`。保温壶朝向用 `layouts.py` 原值。L2/L3 用 `c525241` 的新位置。
3. 起点：用 `layouts.py` 的 `robot_xy` / `robot_yaw_deg`。过道只有 0.81 m 宽，G2 底盘约 0.60×0.50 m，要核对放不放得下。
4. K02 绑定要重新生成（目标是 T11，不是岛台）。t_max 180 s 还没校准。

### 装饮料 → g2m-cart
1. 有意不同：5 个布局的饮料都放水吧台。K03 绑定 `geo.counter` / `counter_polygon` 用水吧台。
2. 物理没对齐，这是最大的差异。G2 的饮料和购物车是前景物体（`/Workspace/Objects`），BMK1 物理层一项都没生效：
   - 饮料质量 0.45/0.45/0.35（G2 现在是 0.55/0.55/0.35）；convexHull、contactOffset 4 mm、restOffset 0；摩擦静 0.5 / 动 0.4，average 组合；solver 16/2；maxDepenetration 1 m/s；开 CCD。
   - 购物车：碰撞体按 `5d692b7` 重拟合（`kosmo/build_tasks.py::add_cart_colliders` 新尺寸；G2 的 `write_instance` 还是旧尺寸）；加 4 个滑块轮（前 μ0.10、后 μ0.20，min 组合）和把手横杆碰撞（离地 0.80 m）；车筐和把手用 `cart_wire` 材质；12 kg；不要设 kinematic。
   - 建议做法：在生成前景 `scene.usda` 时，用 `Sdf.CopySpec` 把 `kosmo/physics/physics_overrides.usda` 里的 `/World/Objects/{GrapeJuice,OrangeJuice,Cola,ShoppingCart}/entity` 子树，连同 `/World/PhysicsMaterials`，拷到前景层的同名路径下。前景层整体挂到 `/Workspace`，材质关系会一起映射过去。再把 `physics:mass` 设回 0.45/0.45/0.35/12，碰撞盒照 `add_cart_colliders` 新尺寸。
   - 另一种做法：把饮料和购物车放进 G2 背景外壳的 `/World/Objects/<名>`（和 G1 一样），物理层就会自动生效。但这样 genie_sim 的 `scene_info` / Agent2Act 看不到这些物体，要先确认规划器还能拿到它们。
3. 推车：G1 起点推车，车心在骨盆前 0.66 m，把手朝机器人（`CART_AHEAD`、`walk_yaw`）。放瓶槽位在车心 −0.16 / −0.08 / −0.04 m 处（把手端墙在 +0.30，`5d692b7` 的 reach_probe）。
4. `bmk/kosmo_layout.py` 的 `BASKET_LO/HI` 是旧尺寸（见第三节 A，要另一窗口改）。换成新碰撞体以后，在改好之前判定会偏宽。契约 cavity 的事见第三节 D。
5. t_max 300 s 还没校准。

### g2m-cart 回复（2026-11-25）
- 物理已对齐：`tools/kosmo/g2m/build_cart_drinks.py` 生成前景 scene.usda 时，用 Sdf.CopySpec 把覆盖层里四个物体的整棵子树拷进来。cart_* 材质放在 ShoppingCart/PhysicsMaterials 下，材质关系一起改指向。质量 0.45/0.45/0.35/12、CCD、contactOffset、滑块轮、把手都生效了。物体仍挂在 /Workspace/Objects，契约 prim 不用改。第二节第 3 项改为已处理（g2m-cart）。
- **有意不同（车体尺寸原因）**：推车时车的位置不照 G1 的 0.66 m。G2 底盘前沿在中心前 0.38 m，按 0.66 m 放车会和车相撞；改为把手在底座中心前 0.55 m（车心在 0.935 m），离线逆解已核对两手都够得着。
- 落点在车局部 x +0.18，用新旧车筐尺寸都在车筐内。第三节 A（判定盒偏宽）仍需另一窗口改。

## 五、布局、起点、变体

| 项 | 另一窗口 | G2 | 结论 |
|---|---|---|---|
| 布局文件 | `layouts.py` 自 `d79654d` 以后没改（`c525241` 保温壶 L2/L3 新位置、`d79654d` 装饮料 L3/L4 换桌） | 固定底盘版用的是同一份 | 装饮料 L3/L4 换桌：G2 有意不跟随（例外）；保温壶 L2/L3：G2 已经用了新位置 |
| 起点 / 站位 | G1 每个布局的 `robot_xy` / `robot_yaw_deg`（固定底盘时按"开局即在操作位"设） | 固定底盘版 G2 是按可达性重算的 | 可移动底盘以后，建议按 G1 起点来（微波炉除外，它换了位置）。由各任务会话处理 |
| 变体 / 划分（BMK3） | `kosmo/variants.py`、`validate_variants.py`、`make_splits.py`、`VARIANTS.md` 都还没提交；生成 `tasks/<task>/variants/L*_s*.usda`，改的是 `/World/Robot` 和 `root_joint`（G1 专用） | G2 没用变体 | 暂不对齐。等 BMK3 提交、`splits.yaml` 定下来以后，G2 要另外写一个变体生成器：G1 的变体层改的是 G1 机器人，不能直接用。物体扰动范围可以复用 `variant_cfg/*.yaml` |

## 六、验证

- 离线合成（geniesim4，pxr）：`genie_g2/open_microwave_l0.usda`、`move_thermos_l2.usda` 的层栈是 外壳 → `background.usda` → `physics_overrides.usda` → `scene.usda`。`door_hinge` 静摩擦 1.5，保温壶 `handle_bar_box` 存在，`/World/PhysicsScene` CCD 打开，微波炉柜体 10.49 kg、非 kinematic。
- 回合（不调模型）：`PORT=18993 tools/gpu_slot.sh tools/kosmo/ref_bench.sh microwave`（参考解，不调模型，任务 `g2op_manip_kosmo_open_microwave`，场景就是 `genie_g2/background.usda`，带改过的门铰链和物理层）。钩子目录 `out/runs_kosmo/20261125-123638_microwave/`：ART.HINGE.OPEN 判成功，门开到 78°，用了 406/900 控制步，没有违规。开局 0–7.8 s 机器人还没碰门，门保持 0.00°，没有漂移。sim.log 里没有物理视图错误，只有 genie_sim 原来就有的同名告警。门摩擦加大以后，参考解仍然拉得开
- 汇总脚本：本地装饮料回合 `out/runs_kosmo/20261124-202659_g2op_manip_kosmo_cart_drinks`，`score_episode(control_hz=30)` 按 630/9000 控制步计时限。
