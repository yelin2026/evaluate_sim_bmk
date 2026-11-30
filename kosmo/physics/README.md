# kosmo/physics — BMK 1：让三个任务的物理是真的（摩擦抓取、可推购物车、可拉开的微波炉门）

目标：策略可以靠真实接触完成任务——不再把物体粘在手上、不再把购物车设成 kinematic。
本目录 = 物理覆盖层 + 可复现的独立测试脚本 + 实测结果。所有测试只跑物理（无渲染，CPU PhysX，120 Hz，与
`tools/g1/run_episode.py` 一致）。

| 文件 | 作用 |
|---|---|
| `physics_overrides.usda` | 物理覆盖层。作为 **session layer 的子层**使用（最强层，压过任务文件和资产）：`stage.GetSessionLayer().subLayerPaths.append(".../kosmo/physics/physics_overrides.usda")`。路径与任务 USD 一致：`/World/Robot`（G1 + Dex1 base-fix）、`/World/Objects/<Name>`、`/World/PhysicsScene` |
| `common.py` | 公共函数（建场景、加机器人/物体、碰撞点、结果 JSON） |
| `grasp_test.py` | 摩擦抓取：G1 右臂 IK 摆位 → 合指 → 提起 15 cm → 保持 5 s |
| `cart_test.py` | 购物车：在 `cart_drinks_to_cart/L0` 扫描地面上推把手；三种饮料从筐沿上方 15 cm 落入 |
| `microwave_test.py` | 微波炉门：`--mode force` 把手处施力；`--mode gripper` G1+Dex1 摩擦夹住把手沿门弧拉开 |
| `mw_reach.py` | 离线（纯 python3，无 GPU）：搜索 base-fix G1 能跟随门把手 0→100° 的站位，供 gripper 测试用 |
| `run.sh` / `run_all.sh` | GPU 工作站：拷到容器私有目录 `/home/isaac-sim/bmk1_physics`，用 `tools/gpu_slot.sh` 排队运行，结果 JSON 拷回 `results/` |
| `p110_all.sh` | P110 上同样的批量（配合 `tools/p110/run_on_p110.sh`） |
| `results/*.json` | 每个测试的实测数字与 pass/fail |

## 复现命令

GPU 工作站（`/home/yelin/codes/maxinsights_sim_self`）：
```bash
kosmo/physics/run_all.sh                         # 全部：4 个抓取 + 购物车 + 微波炉 force + gripper
kosmo/physics/run.sh grasp_test.py --obj cola     # grape | orange | cola | thermos
kosmo/physics/run.sh cart_test.py
kosmo/physics/run.sh microwave_test.py --mode force
kosmo/physics/run.sh microwave_test.py --mode gripper
docker exec -u isaac-sim geniesim4 python3 <repo 副本>/kosmo/physics/mw_reach.py   # 站位搜索（已存 results/mw_reach_L0.json）
```
P110（Mac 上）：`bash run_on_p110.sh --fetch 'bash $CODE/kosmo/physics/p110_all.sh'`。
每个测试 20–60 s。搬运测试：`grasp_test.py --obj X --carry [--carry-slow N]`。诊断开关：`grasp_test.py --obj box|none`（4×4×10 cm 方块 / 空合指）、`--force --mass --pad-mu --grasp side|top`；
`cart_test.py --flat --box-floor --deactivate <collider> --no-overrides`；`microwave_test.py --hinge-friction s,d --gcomp`。

## 实测结果（2026-11-24，GPU 工作站，最终覆盖层；JSON 在 `results/`）

总表：所有判据都通过（✅），除了 1 行有说明的基线（无覆盖层，用来对比）。

### 1. 摩擦抓取（G1 base-fix + Dex1，`grasp_test.py`，不粘手）

静态：提起后保持 5 s（2026-11-25 复测，两指联动 + 保温壶把手方块）。

| 物体 | 质量 | 夹持力/指（实测） | 提起（≥15 cm） | 保持 5 s 滑移（<1 cm） | 合指时物体位移/速度（不被弹飞） | 穿透（<3 mm，不压坏） | 结果 |
|---|---|---|---|---|---|---|---|
| 葡萄汁 `genie_beverage_bottle_009` | 0.45 kg | 28 N | 16.9 cm | 0.8 mm | 4.9 mm / 0.17 m/s | 无（垫间隙 > 瓶宽） | ✅ |
| 橙汁 `genie/juice` | 0.45 kg | 28 N | 16.8 cm | 0.9 mm | 3.7 mm / 0.17 m/s | 无 | ✅ |
| 可乐 `benchmark_beverage_bottle_001` | 0.35 kg | 30 N | 17.4 cm | 0.8 mm | 5.3 mm / 0.25 m/s | 1.7 mm | ✅ |
| 保温壶（kettle，捏把手，带盖铰链） | 0.47 + 0.04 kg | 23 N | 18.6 cm | 0.01 mm | 3.4 mm / 0.08 m/s | 无 | ✅ |

- 侧面抓取：手指水平，闭合轴水平。瓶和罐夹在 45% 高度；保温壶转到把手朝手，夹在把手竖杆中段。
- 开口间隙 90 mm。物体宽：瓶约 60 mm，罐 65 mm，把手 28 mm（加方块后 30 mm）。
- 可乐合指速度 0.25 m/s，离 0.3 m/s 的上限较近：两指联动后合得比单指快。

搬运中的稳定性（`grasp_test.py --obj X --carry`，2026-11-25 新增，应 G2 集成窗口要求）：
保持之后做两个动作。
- 腰转 0 → +60° → −60° → 0，峰值 86°/s。
- 手水平横移 ±15 cm，峰值约 0.45 m/s。base-fix 不能走，用它代替「端着走」的水平加速度。
- 这一段手臂加重力前馈。
- 判据：物体在手里的转角 < 15°，在手里的滑移 < 1 cm，全程不掉。

| 物体 | 在手里的转角 | 在手里的滑移 | 物体相对竖直的倾斜 | 其中手本身的倾斜 | 结果 |
|---|---|---|---|---|---|
| 保温壶（把手） | 1.2° | 4.0 mm | 19.1° | 18.2° | ✅ |
| 可乐 | 0.1° | 1.0 mm | 17.2° | 17.2° | ✅ |
| 葡萄汁 | 0.1° | 0.9 mm | 18.0° | 18.0° | ✅ |
| 橙汁 | 0.3° | 0.9 mm | 18.0° | 18.0° | ✅ |

- 物体相对竖直的倾斜（17–19°）几乎全是手本身在晃。USD 手臂驱动只有 100 N·m/rad，横移时手腕被甩歪。
  这是手臂控制问题，不是抓取问题：在手里的转角只有 0.1–1.2°。真机或 runner 的手臂增益与前馈决定这一项。
- 修之前的数据：保温壶捏把手，腰转时在手里转 27°（加前馈后直接甩飞）。慢到 1/3、1/6 速度也一样转 15° 左右、滑 3.5–5 cm，
  所以不是速度问题。瓶子滑 9–10 mm。G2 集成窗口在 G2 上看到的「转腰时 30–75° 倾斜」就是这个问题。
  有两个原因，现在都已修：
  1. 两根手指各自限力 30 N，没有「共模刚度」，物体连同两指在手里整体横移。
     真 Dex1 是单电机带两指，所以改成联动（mimic）。
  2. 保温壶把手的凸分解是圆杆，平的指垫只有线接触，抗不住保温壶绕夹持轴的重力矩。
     在把手竖直段加了一个平的方块碰撞，指垫变成面接触。
- 用 `--carry-slow N` 可以把所有搬运动作放慢 N 倍。
- 「改成抓壶身」不可行：壶身直径 13 cm、颈部 8.7 cm，而 Dex1 开口只有 9 cm。所以保持捏把手，不需要任务约束。

### 2. 购物车（`cart_drinks_to_cart/L0` 扫描地面，`cart_test.py`）

| 推力（两手在把手 ±15 cm，离地 0.80 m） | 走完 1 m | 1 m 时速度 | 侧偏 / 偏航 | 手的纠偏力 | 最大倾斜 / 轮离地 | 松手后滑行 |
|---|---|---|---|---|---|---|
| 10 N | 推不动（起步阻力 10–20 N） | – | – | – | 0.6° | – |
| 20 N | 2.34 s ✅ | 0.87 m/s | 3.8 cm / 4.8° | 8.1 N | 1.3° / 7 mm | 0.27 m |
| 30 N | 1.26 s ✅ | 1.61 m/s | 3.5 cm / 4.3° | 7.3 N | 1.7° / 7 mm | 0.90 m |
| 40 N | 0.96 s ✅ | 2.08 m/s | 3.8 cm / 4.8° | 9.0 N | 1.6° / 8 mm | 1.49 m |

- 判据：20–40 N 在 5 s 内推 1 m；直线（侧偏 < 5 cm、偏航 < 5°、手的纠偏力 < 10 N）；不翻（< 5°）；滑行 < 1.5 m。全部 ✅。
  偏航和 40 N 的滑行离限值较近。
- 掉落：三种饮料从筐沿上方 15 cm 掉入（竖着一轮、横着一轮），**6/6 落在筐内且静止**，车移动 0.06 / 0.01 cm。✅
- 基线（无覆盖层，`cart_L0_nooverride.json`）：20 N 推 6 s 一动不动。原因是底盘盒接地，μ=0.5。
- 推法说明：一个固定在世界系、作用在把手中点的力是不稳定的（像推绳子），车会越推越歪。
  所以测试用「两只手」：每只推 F/2，并用 600 N/m 的弹簧阻尼保持把手在直线上、不转。报告手需要的纠偏力（≤ 9 N）。

### 3. 微波炉门（`open_microwave/L0`，`microwave_test.py`）

`--mode force`（把手处沿开门方向施力，机器人不参与）：

| 力 | 0.5 N | 1 N | 2 N | 3 N | 5 N | 10 N | 20 N |
|---|---|---|---|---|---|---|---|
| 结果 | 不动 | 不动 | 1.22 s 到 90° | 0.99 s | 0.93 s | 0.91 s | 0.90 s |

- 起步力 2.0 N：铰链静摩擦 0.654 N·m ÷ 力臂 0.327 m，和理论一致。
- 关节最大速度 103°/s 封顶，所以 ≥3 N 都约 0.9 s 到 90°。
- 5 N 拉到 45° 时松手，再滑 10°。45° 处不施力，3 s 不动。柜体（10.5 kg）在 20 N 下滑动 0.1 mm、倾斜 0°。
- **不施力静置 40 s，门转 0.27°**（L0 原布局）。
- 判据：≤10 N 能拉到 90°（不太硬）；0.5 N 拉不开、松手滑行 < 30°、静置漂移 < 2°（不太轻）；柜体不动。全部 ✅。

`--mode gripper`（G1 + Dex1 摩擦夹住把手，沿门弧拉）：

- 门到 **104.8°** ✅（2026-11-25 两指联动后复测）。门跟随指令：5→2°、50→48°、95→93°。
- 夹持中把手滑移 8.9 mm（到 90° 为止，< 20 mm）✅，整段弧 13.9 mm。不联动时整段弧是 70 mm。
- 柜体滑动 3.3 mm ✅。
- 前提 1：base-fix G1 在 L0 布局的站位（把手离骨盆 0.67 m）**够不到把手**。`mw_reach.py` 搜出的站位是
  (-4.008, -2.386)，yaw 7.4°，离门 0.40 m，偏向铰链侧 0.45 m；手绕竖直把手可再转 ±30°。
  真任务里这一段靠走路/下蹲。
- 前提 2：手臂加了**重力前馈**（`get_generalized_gravity_forces`）。USD 里的手臂驱动只有 100 N·m/rad，没有前馈时伸手会下垂 5–10 cm。
- 前提 3：pad 中心对准把手外 1.5 cm。5 cm 长的指垫不能顶到门板（把手离门只有 1.6 cm）。


### 4. G2 · 90d 夹爪捏保温壶把手（`g2_gripper_test.py`，2026-11-25，给 G2 移动版窗口）

只测夹爪和把手的接触，不做逆解、不跑 WBC。
- **加载方式**：整台 G2（genie_sim 用的 `robot_full_body_collision.usda`）钉在世界里、关掉重力，手臂保持在零位。机器人整体转向，使右夹爪手指指向世界 +X、水平开合。
- **测试流程**：
  1. 空夹一遍，量指垫随关节角走的圆弧；
  2. 把保温壶放到台座上，把手方块放进两指之间；
  3. 一次给到 −0.91 合爪，和 genie 的夹爪指令一样；
  4. 台座 1.5 s 内下降 15 cm（等效抬手），再保持 5 s；
  5. 拉力：夹爪加速度 a 对壶的作用等于在夹爪系里把重力换成 g − a，所以给场景重力加 1/2/3 m/s² 的水平分量（机器人本身没有重力），方向依次为沿手指往外拉、往里推、沿指垫侧向。
- **防休眠**：壶的休眠阈值设为 0，否则单改重力唤不醒静止的壶。
- **核验**：手指不合时台座一降壶就掉 150 mm；1000 m/s² 的拉力会把壶拽飞。两项都说明上面的加载确实生效。

**90d 夹爪几何**（空夹实测，夹爪中心系：z 沿手指，y 为开合方向）：
- 指垫平面长 4 cm、宽 2.3 cm。张开时位于 z 3.5–7.5 cm，两指间距 89.7 mm。
- 合拢时指垫沿圆弧往前走：夹 30 mm 宽的物体时位于 **z 5.2–9.1 cm**，合到底时位于 5.3–9.2 cm。
- 驱动：k 100 N·m/deg，力矩上限 15 N·m。夹住时实测力矩 14–15.5 N·m，按虚功折算每个指垫约 **130–145 N**。

| 夹法 | 合拢停在 | 合拢时把壶推开 | 抬起 + 保持：滑移 / 转角 | 1–3 m/s² 拉力：滑移 | 结果 |
|---|---|---|---|---|---|
| 正夹 δ=0，指尖离壶壁 3 mm | −0.604 | 2.2 mm | 2.8 mm / 3.2° | ≤ 0.1 mm | ✅ |
| 斜夹 δ=20° | −0.580 | 1.5 mm | 0.8 mm / 0.2° | ≤ 0.3 mm | ✅ |
| 照 G2 原捏点（指垫和盒子不重叠，指尖顶到壶壁） | −0.602 | **13.6 mm** | 1.3 mm / 0.4° | ≤ 0.5 mm | ❌ 推开 |
| 不加把手方块（原资产圆杆） | −0.599 | 2.4 mm | 1.0 mm / 0.3° | ≤ 0.5 mm | ✅ |

结论：
- 夹爪固定不动时，90d 夹爪无论正夹、斜夹 20° 还是夹原资产圆杆，都能稳稳夹起这只 0.51 kg 的壶，3 m/s² 的拉力也拉不动。所以把手碰撞盒的尺寸、摩擦和质量都不是问题。
- 会出问题的是捏点：合拢时指垫在夹爪中心前 5.2–9.1 cm，而不是 0.6–7.5 cm。要把把手盒放在中心前约 5.8–8.0 cm（盒中心约 6.9 cm），指尖才刚好停在壶壁外 3 mm。捏点再深，指尖会顶到壶壁，合拢时把壶推开 1–1.5 cm，跟 G2 窗口在仿真里看到的现象一样。
- 复现命令：`kosmo/physics/run.sh g2_gripper_test.py [--delta 20] [--depth 0.062 --tag g2place] [--no-overrides --tag asset]`

### 5. K02 橘子（`move_orange_to_table`，2026-11-25）：抓取、搬运、放到卡座桌

资产是 `kosmo_appliances/assets/fruit/orange/orange.usd`：
- 刚体就是资产根，0.174 kg。
- 碰撞体是 64 顶点凸包，宽 7.4 cm、高 6.4 cm，偏扁。
- 资产自带材质：静摩擦 0.5、动摩擦 0.4、弹性 0.08。
- **覆盖层不加任何东西**：资产原样就全部通过。手指一侧仍用 Dex1 指垫的覆盖值（橡胶，摩擦 1.2/1.0，按平均值合成）。

**抓取和搬运**（G1 base-fix + Dex1，侧向在赤道处捏）：
- 测试命令：`grasp_test.py --obj orange_fruit [--carry --tag carry]`

| 项 | 实测 | 结果 |
|---|---|---|
| 抬起 | 18.2 cm | ✅ |
| 保持 5 s 滑移 / 转角 | 0.0 mm / 0.0° | ✅ |
| 合拢时被推动 / 压入 | 3.3 mm / 0.7 mm（每指约 30 N） | ✅ |
| 搬运（腰 ±60° 加手横移 ±15 cm）：在手里转角 / 滑移 | 0.1° / 0.2 mm | ✅ |

**放到目标卡座桌**：
- 测试命令：`place_test.py --level L<i>`
- 打开任务 USD，关掉机器人，把橘子放到该布局的目标点后松手。
- 台面高度和多边形取自 `specs/kosmo/surfaces.json`。

| 松手方式 | 2 s 内位移（L0–L4 相同） | 10 s 后 |
|---|---|---|
| 贴着台面放（rest） | 0.0 cm | 不动，台面不斜 |
| 高 3 cm 掉落（drop3） | 0.0 cm | 不弹不滚 |
| 手还在动时松手，0.10 m/s（slide） | 0.4 cm | 停住 |
| 0.25 m/s，朝最近的桌边（fast） | 1.0 cm | 停住 |
| 0.25 m/s 且已经在滚（roll，转速 = v/r） | 2.2 cm | 停住 |

- 目标点离最近桌边 20.5–34 cm，最坏的情况也只走 2.2 cm，五个布局都不会滚出台面。
- 原因：凸包是多面体、又偏扁，走不了几厘米就停在一个面上。
- 所以判定卡里的 orange_rolled_off 正常操作下不会出现。

## 覆盖层里改了什么（以及为什么）

**Dex1 手指**（`/World/Robot/joints/{left,right}_hand_Joint{1,2}_1`，`*_Link{1,2}_{2,3}`）
- **两指联动**：`Joint2_1` 用 `PhysxMimicJointAPI:rotX`（gearing −1，即 q2 = q1）跟随 `Joint1_1`，自己的驱动关掉。
  只驱动 `Joint1_1`：stiffness 3000 N/m、damping 300、maxForce 60 N（经联动分到两指），目标 = 闭合限位 +0.0245。
  原 USD 是两指各自 100 / 1 / 200，力弱、合指慢。
- 实测（`get_measured_joint_efforts`）：瓶/罐每指 28–30 N，保温壶把手 23 N，门把手约 19 N。
  **需要和真机 Dex1-1 的额定夹持力核对**（我手上没有规格），改 `Joint1_1` 的 maxForce 一个数即可。
- 策略仍可给两个手指关节都发目标；`Joint2_1` 的目标会被忽略。评测 hook 读的是 `Joint1_1`。
- 为什么要联动：两指各自限力时没有共模刚度，转腰或横移时物体连同两指在手里整体漂约 1 cm；联动后 ≤1 mm。
  1000 N/m 时保温壶把手只有 6.6 N，门把在夹持中滑 4 cm；不联动、上限 60 N 时瓶子被夹到 60 N。
- **手指关节 armature 0.03**（2026-11-30，`Joint1_1`、`Joint2_1` 加 `PhysxJointAPI`，`physxJoint:armature`）：手指连杆
  8–40 g、惯量约 1e-7，硬联动 + 限位 + 驱动在这么轻的刚体上会数值爆炸（张开几秒后 Joint1_1 跳到 ±1.2–1.3，G1 被带倒；
  K01 L2、diag_20261129c 的两次 K03 摔倒都是它）。加了以后不再爆炸，抓取 / 搬运 / 放置 8 项照样全过，指标更好：
  合指扰动 3.4–5.3 → 1.2–2.3 mm，合指时物体最大速度 0.08–0.25 → 0.01–0.08 m/s，保持 5 s 滑移 0.8 → 0.0 mm，
  保温壶搬运最大滑移 4.0 → 2.4 mm。0.1 也能防爆炸，但对抓取改变更大，取 0.03。
- 指垫材料 `dex1_finger_pad`：静 1.2 / 动 1.0（橡胶），torsional patch 半径 2 cm。原 USD 手指没绑物理材料（PhysX 默认 0.5）。
- **关掉指身 `Link*_2` 的碰撞**：它的凸包把手指内侧凹处填平，比指垫多伸出 3.5–8 mm，物体实际被凸包夹住、偏心
  （居中 4 cm 方块时一根手指早 8 mm 接触）。现在只有 4 mm 厚、5×2.8 cm 的指垫 `Link*_3` 接触物体。
  PhysX 会对这两个 mesh 报「triangle mesh ... falling back to convexHull」，但碰撞已关掉，这条报错无害。

**饮料**（`GrapeJuice` / `OrangeJuice` / `Cola` 的 `entity`）
- 质量 0.45 / 0.45 / 0.35 kg（任务文件写的 0.55 / 0.55 / 0.35；资产自带 0.25）。瓶 4.9×6.0×16.7 cm ≈ 400 ml。
- 碰撞 convexHull（原 convexDecomposition），contactOffset 4 mm，restOffset 0。
- 材料 静 0.5 / 动 0.4，combine average（原资产 max 组合会让任何接触都取较大值）。
- solver 16/2 次迭代，maxDepenetrationVelocity 1 m/s（不被弹飞），CCD 开（落入购物筐不穿底）；场景 `PhysicsScene` 打开 CCD。

**购物车**（`ShoppingCart/entity`，在 `build_tasks.py::add_cart_colliders` 的方盒基础上改）
- 质量 12 kg（保持）。
- 4 个低摩擦「滑块轮」（8×4×5 cm 盒，min 组合）：前轮（万向）μ=0.10 `cart_caster`，后轮（定向，防侧滑、走直线）
  μ=0.20 `cart_caster_rear`，等效滚动阻力约 0.15×12 kg×g ≈ 18 N。位置取自网格里的轮子：
  前 x=-0.37 z=±0.14、后 x=+0.17 z=±0.20（entity 系，y 向上），底面比生成地面高 3.5 mm（和原底盘盒一样）。
- 底盘盒抬高到 y∈[-0.33,-0.25]，不再擦地（原来底盘就是接地的，μ=0.5×12 kg ≈ 59 N 才推得动）。
- 新增把手碰撞 `handle`：3.5×3.5×42 cm 横杆，entity (0.385, 0.385, 0)，离地 0.80 m。
- 筐体按网格重新拟合：底板顶面 0.07、四壁到 0.32（原墙高到 0.41、把手端墙在筐外 7 cm）。
- 坑：USD `Cube.size` 是 **double**；写成 `float size = 1` 会被静默忽略、按默认 2 处理——曾让把手变成 84 cm 宽、
  卡在台面边上把车顶翻（扫描地面上 22° 倾斜）。现在是 `double size = 1`。

**保温壶**（四个 `Kettle*` 的 vessel / lid）
- maxDepenetrationVelocity 0.5，vessel 关节体 solver 32/4 次迭代。
- 新增把手竖直段的平面方块碰撞 `vessel/Collisions/handle_bar_box`（vessel 系）：中心 (-0.0819, -0.0335, 0.193)，
  rotateZ −160.91°，尺寸 径向 22 × 切向 30 × 高 72 mm，比原圆杆凸包每侧宽 1 mm，用壶自己的 `molded_polymer` 材料。
  原把手碰撞保留。

**微波炉**：门铰链没改（物理已合理，见结果）。BMK 3 报告：在 L0 的随机变体（xy ±4 cm、yaw ±10°）里，门静置 2 s
会自己转 4–9°（扫描台面不平，柜体倾斜，门靠重力外摆）。我在 L0 原布局测到 40 s 只转 0.27°。
真正的「关门保持」（0–3° 内的磁吸、拉开后失效）光靠资产做不了，需要 runner 按门角切换驱动刚度。
纯资产的折中办法是提高铰链摩擦：`microwave_test.py --hinge-friction 1.5,1.2`，起步力会随之升到约 4.6 N。
这两个都没有放进本层，交由任务负责人决定。

## 给任务 USD 的改动建议（已发给 `Isaac Sim 资产 + 仿真场景` 会话，由它改 `build_tasks.py`）

见 `results/` 和上面；要点：(1) 任务文件里的 `physics:mass` 在 root layer，会被本覆盖层（session）压住；若要写进任务文件，
请把本层作为 sublayer 并删掉 build_tasks 里的 mass 覆盖，或直接把数值抄进 build_tasks；(2) `add_cart_colliders`
按上面的轮/底盘/把手/筐体改；(3) 购物车不要 kinematic；(4) 机器人换 Dex1 时带上手指覆盖（两指联动、驱动、指垫、
关指身碰撞）；(5) 保温壶把手方块。它在本层里按 `/World/Objects/Kettle*` 路径加，scene.usda 和任务文件都用这些路径，
只要加载本层就生效，不用改任务 USD。要固化的话，加进 `assets/kettle` 资产或 scene.usda 即可。

## 行走（第 4 项）：现状盘点（不做策略，只记录有什么、缺什么）

盘点日期 2026-11-24，只读检查，没有跑仿真。

**已有**
- **Unitree 下肢速度指令策略**（离 Isaac Sim 6.2 里「速度指令行走 + 手臂/Dex1 自由」最近的一个）：
  `genie_sim_assets/robot/unitree_g1/loco_policy/policy{,1}.{onnx,npz}`（HF `unitree_sim_isaaclab_usds`，
  原用于 unitree_sim_isaaclab `action_provider_wh_dds.py`）。
  - 结构：纯 MLP 910→512→256→128→12，ELU。
  - 输入：10 帧 × 91 维历史，即 ang_vel 3 + 重力投影 3 + 指令 [vx, vy, wz, 高度 0.8] 4 + 26 关节 q−q0 + 26 dq + 上一动作 29。
  - 输出：12 个腿关节，动作 ×0.25 加默认姿态；50 Hz。
  - 腰保持 0；手臂和夹爪由外部指令控制。
  - 机器上没有 onnxruntime，只能用 npz 做 numpy 前向。
- **numpy 实现**：在别的会话里，正在做、未提交。仓库 `tools/g1/loco.py`（G1Loco：obs、增益、USD 配置），
  `run_episode.py --base floating --loco`，`loco_nav_policy.py`（航点 → 速度指令），`loco_test.sh`。
  第一次站立测试在 Isaac 6.2 里崩溃：`RigidPrim ... Failed to get rigid body velocities from backend`。
  本目录的微波炉测试也撞到过同类错误：在关节体根上再建第二个 RigidPrim 视图会让视图失效。
  做法是改用关节体自己的位姿接口。
- **浮动基 Dex1 USD**：`genie_sim_assets/robot/unitree_g1/g1-29dof_wholebody_dex1/g1_29dof_with_dex1_rev_1_0.usd`，
  与 `rax-humanoid-arena/.local-runtime/.../g1-29dof_wholebody_dex1` 是同一个文件。
  - `fix_base: false`，根是 pelvis，脚踝有碰撞，总质量 33.4 kg。
  - USD 里的驱动是占位值（100 N·m/rad，阻尼 1），真实增益必须在运行时写入。
- **TWIST2**（`rax-humanoid-arena/HumanoidArena/TWIST2/assets/ckpts/twist2_1017_*.onnx`）、**SONIC**（GEAR-SONIC encoder/decoder）、
  **realmimic/SuperMimic**：都是动作跟踪器，需要逐帧参考动作（遥操作、mocap 或 VLA）。
  - TWIST2 的指令里有 vx/vy/wz，但仍然要腿部参考关节流。
  - SONIC 的接口按 Dex3 配置。
  - realmimic 是 CC-BY-NC 许可。
  - 运行时都是 Isaac Lab（5.0 / 6.1 补丁），不是 6.2。

**缺什么**（才能让 G1 + Dex1 在我们的 Isaac 6.2 runner 里真走路）
1. 浮动基一回合能跑起来：先修好 6.2 下 RigidPrim 视图的崩溃。
2. 核对 obs 布局、默认姿态、PD 增益与上游 `unitree_sim_isaaclab` 一致。上游源码不在机器上，需要拉取。
   三套关节顺序（Isaac dof_names、策略交错腿序、29 维旧动作序）只能按关节名映射。
3. 50 Hz 策略节拍要和 runner 的物理/控制频率对上。
4. 脚底材料和接触设置，在扫描地面上验证：地面是三角网格、±8 mm 起伏。本目录发现简单碰撞体在这种地面上要小心生成高度。
5. 验收测试，逐个做：站立 30 s 不倒 → vx 0.3 / wz 0.3 跟踪误差 → 原地转向 → 双臂端持姿态行走 → 推购物车。
   推车时手上有约 20 N 外力，而策略训练时没有手臂外载。
6. 手臂重力前馈：本目录微波炉 gripper 测试证明，没有前馈时 100 N·m/rad 的臂会下垂 5–10 cm，够不准把手。
7. 本层的手指、物体覆盖要加到浮动基机器人上：路径同为 `/World/Robot/...`，可以直接复用。

**风险**
- 训练在 Isaac Lab（隐式 PD、特定版本），在 6.2 + isaacsim.core 上跑属于 sim2sim，求解器、armature、接触都不同。
- policy 与 policy1 区别没有文档。
- `loco_nav_policy.py` 的速度限幅较小（vx −0.2..0.4，wz ±0.5）。

