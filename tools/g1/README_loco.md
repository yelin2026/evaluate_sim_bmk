# G1 行走（浮动基座 + 学习策略的下肢控制器）

> 2026-11-26：浮动基座的默认控制器改为 NVIDIA GEAR-SONIC（`--loco-ctrl sonic`，见 [README_sonic.md](README_sonic.md)）。本文的 Unitree policy1 仍可用 `--loco-ctrl policy1`。

目标：让 Kosmo 场景里的 Unitree G1（29 自由度，Dex1 夹爪）按速度指令 `(vx, vy, wz)` 行走，手臂留给操作策略控制。
用途：保温壶任务（从水台走到 T11 桌）和推购物车任务。

## 怎么用

```bash
# 容器内，在仓库镜像目录下运行
python3 tools/g1/run_episode.py --task move_thermos_to_table --level L0 --base floating --policy localhost:18990
# 脚本化测试：启动导航客户端，跑一回合，再关掉它
bash tools/g1/loco_test.sh walk move_thermos_to_table 60 --video out/loco/walk -- --route thermos --arms default
bash tools/g1/loco_test.sh stand30 move_thermos_to_table 32 -- --route stand --hold-s 30
# 证据：从 states.jsonl 和 result.json 提取跌倒、轨迹、到 T11 的距离（宿主机上的 python3 即可）
python3 tools/g1/loco_report.py out/runs_g1/<run> --every 1.5
# 平地台架：不加载场景，同一进程里依次跑多组指令
python3 tools/g1/loco_bench.py --canonical --weights-name policy1 --stand-s 2 --cmds "0.3,0,0;0,0,-0.5"
```

动作协议新增字段 `base_vel`：
- 可以给一个 `[vx, vy, wz]`，也可以每个控制行给一组。坐标系是机体系，单位 m/s、rad/s。
- 一行里没有 `"q"` 时，手臂保持当前目标。
- 浮动模式下，`"q"` 里的腿和腰关节会被忽略，它们归行走策略控制；手臂和手指照常生效。
- Dex1 夹爪的驱动参数以 kosmo 物理层为准（3427b66：只驱动 `*_hand_Joint1_1`，3000 N/m、阻尼 300、上限 60 N；`Joint2_1` 用 mimic 跟随，不带驱动）。`loco.configure_gains` 不改手指。复测（run 20261125-043641/043754）：夹爪发 1 后观测到 左 0.999 / 右 1.000；走到 T11 不摔，终点离桌面 0.17 m。

`--start-pose x,y,yaw_deg` 可以覆盖任务文件里的机器人起点，只在浮动模式下有效，调试用。

| 文件 | 作用 |
|---|---|
| `tools/g1/loco.py` | 下肢控制器（观测、历史、动作）、参考增益和求解器设置、脚底摩擦材质，以及调试辅助函数 |
| `tools/g1/run_episode.py` | `--base floating`、`--start-pose`、`--loco <npz>`（默认 policy1）、`base_vel`；物理 200 Hz、策略 50 Hz、控制 25 Hz |
| `tools/g1/loco_nav_policy.py` | 脚本化导航客户端：用 `base_vel` 闭环走航点，手臂保持指定姿态 |
| `tools/g1/loco_test.sh` | 启动导航客户端，跑一回合，再关掉它 |
| `tools/g1/loco_report.py` | 从运行结果目录生成证据（robot_fallen、轨迹、到 T11 的距离、运行配置） |
| `tools/g1/loco_bench.py` | 平地闭环台架，调试子测试 E、F、H、I、J、K、L、P 都用它 |
| `bmk/adapters/isaac_g1.py` | 浮动基座时，骨盆位姿改从关节体根部读取（见调试记录 F） |

## 策略与对齐

- **策略来源：** 宇树 unitree_sim_isaaclab Wholebody 任务的下肢策略，来自 HF 数据集 `unitreerobotics/unitree_sim_isaaclab_usds` 的 `assets/model/`。
  - **默认用 `policy1.onnx`**（sha256 `e6b44897…`）。`policy.onnx`（sha256 `d067b393…`）在 Kosmo 里起步困难，原因见调试记录。
  - 2026-11-24 经用户同意下载。原件在工作站 `/data/yelin/access/unitree/model/`，容器内路径是 `/geniesim_assets/robot/unitree_g1/loco_policy/`。
- **推理方式：** 网络是 910→512→256→128→12 的 ELU MLP。权重导出成 npz 后用 numpy 推理（容器里没有 onnxruntime），和 `onnx.reference` 的误差是 4e-6。
- **机器人模型：** `g1-29dof_wholebody_dex1/g1_29dof_with_dex1_rev_1_0.usd`，和官方 HF 版本逐字节一致。容器内路径是 `/geniesim_assets/robot/unitree_g1/`。
- **与官方实现逐项对齐**（`action_provider_wh_dds.py`、`robots/unitree.py` 的 `G129_CFG_WITH_DEX1_WHOLEBODY`、Wholebody 任务的环境配置）：
  - 观测：每帧 91 维，共 10 帧历史，从旧到新排列，开头用第一帧补满。依次是：角速度、投影重力、指令 `[vx, vy, wz, 0.8]`、12 个腿关节和 14 个手臂关节的相对位置与速度、29 维 last action（顺序同官方 old_action；腿是原始输出，腰为 0，手臂是绝对目标）。
  - 动作：`clip(raw, ±100) × 0.25 + 默认姿态`，腰固定为 0。
  - 物理 dt 0.005，decimation 4，所以策略 50 Hz。
  - PD 增益、力矩上限、速度上限、armature 0.01、求解器迭代 4/1、关闭自碰撞。USD 里的驱动参数只是占位值，这些都在运行时写入，并在运行中核对过（子测试 O1）。
- **脚底摩擦：** 训练时用的是全局物理材质（摩擦 1.0、组合方式 max）。这里只在两个 `*_ankle_roll_link` 上绑同样的材质（`result.json` 的 `runner.foot_material_prims`），不绑手，否则 max 组合会让抓取摩擦失真。
- **起步：** 出生时速度清零，前 0.3 秒只用 PD 让脚落地，之后才交给策略。
- **物理设置：** BMK6 `canonical("floating")`，即 CPU PhysX、enhanced determinism、TGS、CCD，dt 1/200。
- **开跑前资产校验：** BMK6 manifest。不一致时只记录在 `runner.manifest`，不阻止运行。

## 接口 g1-bmk/0.1（BMK5，`configs/g1_interface.yaml`）

runner 已合入 BMK5 的接口补丁，2026-11-25 冒烟测试运行 `20261125-032300_…`（浮动模式，`--cams head,right_wrist --depth`）：
- **观测字段齐全：** interface、instruction_en、base_vel、imu、gripper、images（encoding raw_rgb8）、depth、cameras。cameras 里有 K、分辨率，以及 OpenCV 轴向下相对骨盆的位姿。
- **头部相机内参：** 在会话层设置，fx = fy = 605。腕部相机按配置挂在 hand_base_link 上，默认不开。
- **gripper 动作：** 发 1.0 后，obs gripper 从 0.0003 变成 0.999。
- **动作块长度：** 取 q、gripper、base_vel 三者行数的最大值，短的字段沿用最后一行。
- **base_vel 限幅：** 按配置的 limits 截断。发 (0.6, 0, -1.2) 时按 (0.4, 0, -0.5) 执行，实测 vx 约 0.4–0.5、wz 约 -0.5，不会因为 |wz| ≥ 1 反转。
- **深度图：** 背景是 Gaussian splat，没有深度，只有网格物体有（BMK5 已知限制）；头部相机朝下看地面时，深度图全为 0。

## policy1 的指令响应（给 BMK5 接口规范定范围用）

在 Kosmo 场景里实测（子测试 Q、验收运行）：

| 指令 (vx, vy, wz) | 实测 | 可用 |
|---|---|---|
| 0, 0, 0 | 原地站稳；30 秒漂移 6 cm、偏航 1.5° | ✅ |
| 0.3, 0, 0 | 约 0.3~0.4 m/s 直行 | ✅ |
| 0, 0, -0.5 | 原地右转约 -0.45 rad/s，平移 < 0.3 m | ✅ |
| 0.3, 0, ±(≤0.3) | 边走边修正航向 | ✅ |

平地台架实测（子测试 J3，每条指令 5 秒）：

| 指令 | 实测 |
|---|---|
| (0.3, 0, 0) | 0.29 m/s |
| (0, 0, -0.5) | -102°，约 -0.36 rad/s |
| (0, 0, +0.5) | 只转 +12° ❌ |
| (0, 0, ±1.0) | 方向反了 ❌ |

**推荐给评测策略的范围：**
- vx：0 或 0.2~0.4。
- 原地转向：wz 用 -0.5（右转）。原地左转不可靠，改成边走边转（vx 0.3、wz +0.5），或者用多次右转代替。
- 边走边转：|wz| ≤ 0.5。
- vy：只在行进中用。
- |wz| ≥ 1 时方向会反，必须禁止。
- 真机固件的限制（vx[-0.2, 0.4]、vy[-0.2, 0.2]、wz[-0.5, 0.5]）可以照用，但后退基本不起作用。

## 验收证据（2026-11-25，Kosmo `move_thermos_to_table/L0`，policy1，canonical CPU 1/200）

运行目录在镜像 `genie_sim/output/maxinsights_sim_self_loco/out/runs_g1/` 下；录像在 `out/loco/`，左半边是跟随视角，右半边是头部相机。

| 项目 | 运行 | 结果 |
|---|---|---|
| 站立 30 秒 | `20261125-031108_…` | ✅ 全程 robot_fallen=false，最小高度比 1.0。从 (-4.123,-3.113) 漂到 (-4.068,-3.138)，即 6 cm；偏航 +0.3°→+1.8° |
| 走到 T11，手臂为策略默认姿态 | `20261125-031829_…`（录像 `out/loco/walk_final.mp4`） | ✅ 全程 robot_fallen=false，最小高度比 1.0；用时 17.7 秒，路径 3.71 m，最高速度 0.45 m/s；终点 (-4.321,-6.567)，朝向 -86°，距站位点 0.12 m、距 T11 桌面 **0.23 m**（≤0.3 m）。和同配置的另一次运行 `20261125-031248_…` 逐点完全相同（可复现） |
| 走到 T11，手臂为任务搬运姿态 | `20261125-031452_…` | ✅ robot_fallen=false，15.4 秒、4.0 m，终点距 T11 桌面 0.14 m。但航向偏到 -119°，冲过站位点 0.22 m |

**走到 T11 的路线：**
1. 起点 (-4.15,-3.11)，朝 +x（面向水台）。
2. 原地右转到 -90°。
3. 沿 x≈-4.2 的走廊向 -y 走约 3.3 m。
4. 停在 T11 桌 +y 端的站位点 (-4.28,-6.45)，朝 -y；桌面范围是 x[-4.6,-3.95]、y[-7.95,-6.8]，桌子两侧是卡座。

“距 T11 ≤ 0.3 m”按骨盆到 T11 桌面矩形的水平距离计算。

**手臂姿态：** 搬运姿态（肘关节 83°）也能走，但航向会慢慢偏。手臂默认姿态（肩 pitch 20°、roll ±10°，肘 50°）是策略的分布内姿态，走得最准，所以作为行走时的推荐搬运姿态。用 policy 时，肘 83° 的姿态会让转向完全失效（子测试 K1）；policy1 没有这个问题，只是航向会偏。

**录像与 hook：** 渲染方式是 BMK5 的“关闭 playSimulations 后执行 orchestrator.step(delta_time=0)”，整段运行没有出现“渲染推进了物理时间”的警告。hook 判 `robot_fallen` 的依据是骨盆倾角 > 45°；`states.jsonl` 里的 `robot.base` 和导航日志的位姿一致。

**资产校验：** 这几次运行的 `runner.manifest.ok` 都是 false，变动的文件是 `tasks/move_thermos_to_table/L0.usda`，它在 BMK6 做快照之后被场景窗口重新生成过。这里如实记录了，没有阻止运行。机器人起点没有变。

## 调试记录

按用户规则：失败约 3 次后停止盲调，先讲原理，再拆成可复现的子测试。

| 子测试 | 问题 | 通过标准 | 结果 / 修复 |
|---|---|---|---|
| A | 关掉策略、只用 PD 保持站姿，会不会炸？ | 3 秒内不出现 NaN | 通过。崩溃与动力学无关 |
| B | 开启策略后从哪里开始发散？ | 拿到发散过程的轨迹 | 0.2 秒内就失稳，根因见 G |
| C、D | 静态标准输入下，输出是否小且左右对称？ | \|raw\|<0.5，左右对称 | 未通过，但 E 证明这个判据不成立 |
| E | 平地闭环：站 5 秒，再走 5 秒 | 倾角 <10°，z >0.7 | policy + 默认手臂通过；policy1 + 手臂为 0 时摔倒 |
| F | 物理视图为什么失效？ | 每一步之后视图都有效 | 在浮动骨盆（关节体根部）上建 `SingleRigidPrim` 会让视图失效，即使建失败也一样。修复：`isaac_g1.py` 先检查 `ArticulationRootAPI` |
| G | Kosmo 地面的高度和摩擦 | 高度 ±1 cm，摩擦约 1.0 | 碰撞网格没有物理材质，默认摩擦 0.5、组合方式 average。修复：给脚绑 1.0/max 材质 |
| 起步 | 出生时有残余速度（腕关节 19.7 rad/s），踉跄 0.6 m、偏转 48° | 站立 30 秒漂移 <5 cm | 修复：速度清零，加 0.3 秒 PD 落地。用 policy 时漂移 <1 cm |
| H、I | policy 对各指令的响应 | 方向正确，幅度 ≥30% | 只有前进和边走边转可靠；原地转向和后退基本无效 |
| J | 角速度实现是否正确？是否有小半径转法？ | 符号和数量级一致；5 秒转 ≥60° 且前移 ≤0.25 m | 实现正确。台架上 (0.1,0,-0.8) 可用。J3：policy1 原地右转明显更好 |
| K | 手臂姿态的影响 | 搬运姿态和默认姿态对比 | 用 policy 时，搬运姿态让转向完全失效。改为默认姿态后，Kosmo 里仍然卡住 |
| L | 指令斜坡（逐渐加速）会不会卡在站立态？ | 无斜坡时能走 | 否，有没有斜坡都一样 |
| M | 和起点位置有关吗？ | 换个起点能走 | 无关：policy 在 Kosmo 里很难从站立态起步，一旦迈开就能转 |
| N | 是扫描地面网格的问题吗？ | 加一层平地后能走 | 否，结果一样（扫描网格是 triangle mesh，offset 用默认值） |
| O | runner 和台架有什么差别？ | 逐项关掉后能走 | 运行时增益正确；去掉 0.3 秒落地后略有改善；contact report 不能去掉（hook 会重建关节体） |
| P | 关节跟踪 | 目标和实际一致 | 踝俯仰的目标越跑越远（超出 +0.52 上限）。policy 在本仿真里处于临界状态，能不能起步靠偶然失衡 |
| Q | 在 Kosmo 里用 policy1 | 前进 ≥0.6 m，原地转 ≥60° | ✅ 4 秒前进 1.2 m；原起点 6 秒右转 140°。改为默认策略 |
