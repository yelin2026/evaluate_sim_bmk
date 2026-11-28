# G1 运控：GEAR-SONIC 全身控制器 + 手臂末端控制（`--loco-ctrl sonic`）

日期：2026-11-26。参照 AA-Robotics-Sim v0.1 公开的运控方式（它的代码没开源）：NVIDIA GEAR-SONIC 全身控制器保持平衡、负责走路，手臂由运动规划器控制，另有一个像素转三维点的工具。工作站上的 `rax-humanoid-arena`（RAX / HumanoidArena）也用同一套，本实现照它的 Python 推理代码和 NVIDIA 官方 C++ 部署代码来写。

旧的行走方式（Unitree 下半身策略 policy1，见 [README_loco.md](README_loco.md)）保留，是 `--loco-ctrl policy1`（默认值）。

## 用法

```bash
# 容器 geniesim4 里，仓库镜像目录下；onnxruntime 从 RAX 镜像拷出（见“依赖”）
export PYTHONPATH=/workspace/output/pylibs_sonic:$PYTHONPATH
python3 tools/g1/run_episode.py --task move_thermos_to_table --base floating --loco-ctrl sonic --policy localhost:18990
# 参考客户端：航点导航（原地左右转都能用）
python3 tools/g1/loco_nav_policy.py --port 18990 --route thermos --arms sonic --ctrl sonic
# 一键测试（客户端 + runner）
bash tools/g1/loco_test.sh sonic_walk move_thermos_to_table 60 --loco-ctrl sonic -- --route thermos --arms task --ctrl sonic
LOCO_CLIENT=tools/g1/ee_probe_policy.py bash tools/g1/loco_test.sh ee move_thermos_to_table 30 --loco-ctrl sonic --start-pose=-4.3,-4.5,-90 --
# 平地测试台
python3 tools/g1/sonic_bench.py --variants rax:train:cpp,train:train:cpp
```

runner 参数：`--loco-ctrl sonic`；`--sonic-models`（默认 `/geniesim_assets/robot/unitree_g1/sonic`）；`--sonic-gains rax|train`；`--sonic-armature train|zero`。

## 接口（在 g1-bmk/0.1 之上）

| 方向 | 字段 | 含义 |
|---|---|---|
| 动作 | `base_vel` | 骨盆系 [vx, vy, wz]，限幅同 g1_interface.yaml。SONIC 下前进、后退、横移、原地左右转都有效（响应见下表） |
| 动作 | `q` | 腰和手臂关节目标：作为 SONIC 的上半身参考（官方部署的 upper-body override），腿的条目被忽略 |
| 动作 | `ee` | `{"left"/"right": [[x, y, z, qw, qx, qy, qz], ...]}`：骨盆系手掌位姿（手掌系 x 沿手指，原点在两指之间，同 kosmo/g1_kin.py），runner 每行解 IK 转成手臂关节 |
| 动作 | `ee_duration_s` | 可选：从当前手掌目标沿直线（姿态 slerp）在这么多秒内走到 `ee` 第一行 |
| 动作 | `gripper` | 不变（Dex1 两指联动，kosmo 物理层） |
| 观测 | `ee_pose` | 实测关节算出的左右手掌位姿（骨盆系） |
| 观测 | `ee_ik` | 上一次 `ee` 的 IK 残差 `{pos_err_m, rot_err_deg}`；目标够不到时手臂停在最近处，残差就是差多少 |
| 结束 | `end: robot_fallen` | 浮动基座骨盆倾斜 > 60° 持续 0.4 s 就结束回合 |

客户端辅助函数：`tools/g1/client_utils.py`（`pixel_to_point` 用深度图把像素转成骨盆系 / 水平系的点，需 `--cams head --depth`；`palm_target` 组手掌位姿）。

## 实现要点（`tools/g1/sonic.py`）

| 项 | 取值 / 做法 | 来源 |
|---|---|---|
| 模型 | HF `nvidia/GEAR-SONIC` rev `6733128a`：`model_encoder.onnx`（sha256 013ab028…）、`model_decoder.onnx`（c7241a12…）、`planner_sonic.onnx`（V2 规划器，39b553e1…，774 MB，2026-11-26 下载到 `/data/yelin/access/sonic/`）。放在 `genie_sim_assets/robot/unitree_g1/sonic/` | 编码器、解码器从 RAX 的 `.local-runtime/humanoid-assets/sonic/` 拷来（哈希和 RAX manifest 一致） |
| 推理 | onnxruntime 1.22 CPU：编码器约 4 ms、解码器约 1 ms（50 Hz），规划器每次约 0.25 s（只在重规划时调用） | 实测 |
| 频率 | 物理 200 Hz，SONIC 50 Hz（每 4 个物理步），规划器 10 Hz 检查一次是否重规划；runner 控制 25 Hz | 官方部署：control_dt 0.02，planner_dt 0.1 |
| 规划器 | 上下文 = 当前参考动作在 cur+2 帧起、按 30 Hz 采的 4 帧；输出 30 Hz → 线性 / slerp 重采样到 50 Hz；从 fgen 起 8 帧交叉淡入；重规划条件：模式或朝向变 → 立即；在走时速度 / 方向变，或每 1 s | 官方 C++ `localmotion_kplanner*.hpp`、`g1_deploy_onnx_ref.cpp` |
| 速度指令映射 | `|v| < 0.05` → idle；否则 slowWalk，`target_vel = clip(|v|, 0.2, 0.8)`，移动方向 = 朝向角 + atan2(vy, vx)；朝向角按 `wz` 每 20 ms 积分（规划器世界系，起点 = 机器人当前朝向） | 同上（手柄：右摇杆积分朝向角） |
| 编码器输入（1762） | 模式 0（g1）：参考关节位置 / 速度 + 参考根姿态相对机器人基座的 rot6d，各取 cur, cur+5, …, cur+45 共 10 帧；其他块填 0 | `observation_config.yaml`；RAX `_run_gear_sonic` |
| 上半身覆盖 | 参考里 17 个上半身关节（腰 3 + 双臂 14）换成调用方目标，速度置 0 | 官方 `upper_body_joint_isaaclab_order_in_isaaclab_index` |
| 解码器输入（994） | token 64 + 10 帧历史（机体角速度、关节位置 − 默认、关节速度、上一步原始动作、重力方向），旧 → 新 | 同上 |
| 动作 | `目标 = 默认姿态 + 原始输出 × action_scale`（29 个，IsaacLab 顺序），不裁剪 | 官方 `CreatePolicyCommand` |
| 增益 | `rax`（默认）：RAX 在 Isaac Lab 里用的 kp/kd（部署值，踝、肩、肘 kp 调高）；`train`：训练配置 armature × ω²，ζ = 2。armature 默认用训练值。平地四组配置都过（S2） | RAX `SONIC_PD_KP/KD`；`gear_sonic/.../robots/g1.py` |
| 求解器 | 位置 8 / 速度 4 次迭代，关自碰撞 | HumanoidArena `G129_CFG_WITH_DEX3_WHOLEBODY` |
| 手臂 | `--sonic-arms sonic`：手臂也用 SONIC 的输出；`direct`：14 个手臂关节直接用调用方目标做 PD，SONIC 只管腿和腰（推荐，配 `--sonic-arm-kp-scale 3`，见 S5） | 实测 |
| 手指 | 不进 SONIC，Dex1 联动夹爪归 kosmo 物理层 | 官方：手不在策略里 |
| 末端 IK（`tools/g1/arm_ik.py`） | 两臂运动链从 USD 关节帧建立（同 kosmo/g1_kin.py，FK 对 PhysX 2–10 mm）；阻尼最小二乘 + 零空间拉回上一行；每行每个关节最多变 0.12 rad；回溯线搜索，误差不降就不动（目标够不到时停在最近处，不翻肩） | S4 |

## 依赖

- onnxruntime：geniesim4 没有，从工作站上已有的 RAX 镜像 `rax-humanoid:isaacsim6.1` 拷出 `onnxruntime`（1.22.0，GPU 版，只用 CPU 执行器）、`coloredlogs`、`humanfriendly`、`flatbuffers` 到 `genie_sim/output/pylibs_sonic`（容器内 `/workspace/output/pylibs_sonic`），没有联网。runner 在 `--loco-ctrl sonic` 时自动把这个目录加进 `sys.path`（`SONIC_PYLIBS` 可改）。两个镜像都是 Python 3.12，torch 2.11+cu128。
- CUDA 执行器缺 `libcublasLt.so.12`，没启用；CPU 已经够快。

## 子测试与验收（2026-11-26，工作站 geniesim4，Isaac Sim 6.2，物理 CPU 1/200）

| 编号 | 测试 | 结果 |
|---|---|---|
| S1 | onnxruntime 加载、推理时间 | 编码器 obs_dict [1,1762] → [1,64] 4.3 ms；解码器 [1,994] → [1,29] 1.0 ms；规划器 11 个输入，walk 模式 44 帧（1.47 s）0.18–0.25 s |
| S2 | 平地测试台 `sonic_bench.py`，四组配置 rax/train 增益 × train/zero armature × cpp/rax 编码器填充 | 都过（最大倾斜 6–7°）。rax:train:cpp：站 3 s 漂 1 cm；vx 0.3 → 0.22 m/s；wz +0.5 → +0.41 rad/s；wz −0.5 → −0.33 rad/s；vx −0.2 → −0.09 m/s；vy 0.2 → 0.06 m/s |
| S3 | Kosmo 保温杯 L0 路线，SONIC 手臂、默认手臂姿势 | 不摔，19.4 s 到 T11 前，离站立点 0.05 m（policy1 是 0.12 m） |
| S3b | 同上，端物手臂姿势（肘 83°） | 不摔，离站立点 0.054 m，朝向 −83.6°（policy1 同姿势偏到 −119°） |
| S4 | 手臂末端：手掌目标超出可达范围 | 修之前：IK 一行跳 3.47 rad（翻肩），机器人摔倒后继续乱滚 5 m。修后：每行每关节 ≤ 0.12 rad + 回溯，够不到就停在最近处（报告残差 8–10 cm），不摔；runner 加了倒地结束回合 |
| S5 | 手臂末端跟踪（手掌目标 − 实测，站 / 走 / 原地转） | SONIC 管手臂：3–9 cm；直驱 kp ×1：1.4–6.8 cm；×3：0.5–3.9 cm；×6：可达目标 0.9–2.4 cm，走和转时 1.6–4.3 cm。选直驱 ×6 为默认 |
| S6 | 默认配置（sonic、直驱 ×6）站 30 s | 不摔，漂移 1.8 cm |
| S7 | 转身后停下 | 朝向按 wz 积分会越积越多，停下后机器人还会转向积分角（−115°）。改成朝向最多领先实测 30°，wz≈0 时差 > 5° 就拉回；原地左转后仍会回摆约 15°，导航客户端在保持阶段闭环修正朝向 |
| S8 | 最终默认配置（sonic、直驱 ×6、端物姿势）走到 T11，客户端保持 5 s 并闭环修正朝向（run 20261126-080958） | 不摔，24.7 s，路径 4.5 m，终点 (−4.244, −6.487)：离站立点 0.052 m、离 T11 桌面 0.31 m；保持阶段朝向 −89° ~ −98°；manifest_ok |
| S9 | 固定基座回归（open_microwave L0，`--policy none --cams head --depth`）；两种 USD 都能建左右臂运动链（关节全零时手掌 (0.241, ±0.152, 0.095)，左右对称） | 通过 |

视频：`kosmo_sim_videos/g1_sonic_walk_to_T11.mp4`（S8 配置重录，run 20261126-101529，结果和 S8 完全一样；左 = 跟随相机，右 = 头部相机）。GPU 和其他人共用：空闲显存只剩约 4 GB 时，Isaac 会在启动时段错误，或者 NuRec 背景渲染成全黑。开跑前先等空闲显存 > 8 GB。

## 已知限制

- 后退、横移偏慢：vx −0.2 → −0.07–0.10 m/s，vy 0.2 → 0.015–0.06 m/s（slowWalk 最低速 0.2，且重规划有延迟）。前进和原地左右转可靠。
- `base_vel` 是速度接口，不精确保持朝向：原地左转后会回摆约 15°，需要朝向的客户端要自己闭环（参考 `loco_nav_policy.py` 的保持阶段）。
- 手臂直驱下 SONIC 不再修正手臂，手掌误差约 1–4 cm（kp ×6）；够不到的目标由 `ee_ik` 报残差。
- `ee` 不做碰撞检查（AA / RAX 用 cuRobo，只查自碰撞）；直线插值，没有绕障规划。
- 推购物车（K03）、手里拿着东西走：还没在 SONIC 下端到端测过。手臂直驱 kp ×6 时抓重物或推车的反作用力会传到 SONIC，但它没在这种情况下训练过。
- 规划器每次 0.2–0.34 s（CPU）；转弯时每 0.1 s 重规划一次，墙钟时间约为仿真时间的 2–3 倍。

## K03 推购物车（推车段，2026-11-26）

参考客户端 `tools/g1/cart_push_policy.py`（用真值车位姿的脚本解，不是被测模型）：张开 → 手掌绕过车把上方到车把后 9 cm → 闭环修正手臂下垂 → 前伸，再按“车把 − 夹持中心”闭环修一次 → 合爪 → 沿车道推（纯追踪，接近停车点减速）→ 停 → 松手 → 后撤、抬手、收回默认姿势 → 原地左转面向柜台 → 走到放饮料站位。

```bash
BMK_SPEC=$PWD/specs/tasks/K03.yaml BMK_BINDINGS="$(python3 -m bmk.kosmo_layout bindings --only <kosmo>/tasks/cart_drinks_to_cart/L0.usda | tr -d ' ')" \
FINGER_V=0 LOCO_CLIENT=tools/g1/cart_push_policy.py bash tools/g1/loco_test.sh cart cart_drinks_to_cart 60 --level L0 --truth -- --level L0
```
（`FINGER_V=0`：参考解按不限速的手指调的，见下文“K01 浮动批两处失败的修复”。）

握车把：手掌坐标系 = `hand_base_link`，两指沿手掌 y 闭合，指垫在手掌前 0.097 m。车把是横杆（车 entity 局部 x 0.385、高 0.385，宽 ±0.21，截面 3.6 × 3.5 cm），所以手掌绕 x 转 −90°（右）/ +90°（左），让两指上下夹住车把，夹持中心 = 手掌 (0.095, 0, 0.014)。

调试过程（连续 3 次没成功后按子测试拆开，见全局调试规则）：

| 编号 | 现象 / 测试 | 原因 | 处理 | 结果 |
|---|---|---|---|---|
| cart1 | 推车 2 m 没摔，但收手时机器人摔倒、车被掀翻 | 收手发了一行就到默认姿势的关节目标，手臂瞬间甩过去 | 直驱手臂目标限速 3 rad/s | 仍摔（cart2） |
| cart2 | 收手时 0.3 s 内机器人被甩出 0.35 m，车没动 | 限速只加在手臂 PD 上，SONIC 看到的上半身参考还是瞬间跳变 | SONIC 的上半身参考也用限速后的值 | 不再摔（cart3 起） |
| D1 | FK 手掌 vs 仿真真值 hand_base_link | — | — | 站 / 伸 / 走 / 转 全部 0 mm，FK 准确 |
| D2 | 只做伸手 → 合爪 | 任务起始手臂姿势手在车把前上方，直线移到预握点会从车把上方往回勾，拖车、抬车把 | 先经车把后上方的路径点再下落；伸到位后按车把位置闭环修一次 | 车把离夹持中心 ≤ 1 cm，合爪读数 0.39（夹住 3.5 cm 杆），车没动 |
| D4 | 握实以后推车很慢（80 s 推 1.2 m，中间卡住） | 人车刚性连在一起，SONIC 低速步态推不动约 18 N 的车轮摩擦 | 对比：vx 0.4 → 7.75 s 推 1.87 m（0.24 m/s）；objectCarrying 步态更慢（淘汰）；速度 < 0.2 会卡住 | 推车 vx 0.4，减速下限 0.25，提前 0.3 m 停 |
| cart5–6 | 减速到 0.15 时卡住；最终全程不摔，松手、转身、走到站位附近 | 同 D4 | 下限 0.25 | cart_held、cart_at_counter 达成且结束时成立 |
| cart7（最终） | 默认参数，60 s 上限，run 20261126-100735 | — | — | 不摔，37 s 走完全程。推车 7.4 s 推了 1.6 m（车心 y 0.79 → −0.80，停稳后 −0.94），车倾斜 < 1°。cart_held、cart_at_counter（t 13.3）达成，后者结束时仍成立。转身后站在 (−4.14, −0.25)、朝向 0°，离放饮料站位 (−4.05, −0.44) 还差约 0.2 m。视频 `kosmo_sim_videos/g1_sonic_cart_push_K03_L0.mp4` |

K03 推车段的已知问题：
- `cart_hit_counter` 扣分：起步时车有一下冲，峰值 0.42–0.60 m/s（贴着柜台时要求 < 0.3）。推车指令低于约 0.2 m/s 又推不动，SONIC 下目前找不到两者都满足的速度。
- 转身后的站位偏差约 0.2 m（原地转身时机器人会平移，横移又弱）。
- 放饮料段（3 瓶 × 抓、抬、放进车筐）还没做：手臂末端和夹爪接口都在，缺浮动基座下的抓放关键帧（现有的 L*_plan.json 是按固定基座站位做的）。
- 进度分 2/11（0.18）。

## 闭环走到位姿 `base_goal`、里程计、跌倒预警（2026-11-26，给 Agent2FootAct 用）

| 方向 | 字段 | 含义 |
|---|---|---|
| 动作 | `base_goal` | `[dx, dy, dyaw]`（m, m, rad），相对“收到这条动作时”的骨盆位姿（锚点），在锚点坐标系下（x 前、y 左、yaw 逆时针为正）。语义同 genie_sim wheels POSE_DELTA；给多行时取最后一行。runner 每个控制步闭环发速度，走到后继续保持，直到收到新的 `base_goal`。 |
| 动作 | `base_vel` | 显式速度会**取消**正在执行的 `base_goal`。所以执行 `base_goal` 期间不要发 `base_vel`，包括全零的。 |
| 观测 | `goal_active` / `goal_done` | 目标是否在执行；是否已到达。到达后只要偏离不超过 2.5 倍容差（0.15 m、15°）就一直算完成。 |
| 观测 | `goal_err` | 目标减当前位姿，在当前骨盆坐标系下 `[dx, dy, dyaw]` |
| 观测 | `odom` | 当前位姿相对最近一次 `base_goal` 锚点的增量（锚点坐标系下）；还没发过目标时，相对回合起点 |
| 观测 | `tilt_deg` / `fall_risk` | 骨盆倾斜角；失稳风险 0–1（倾斜 15°→45°，或横滚 / 俯仰角速度 1.5→4.5 rad/s）。跌倒结束回合的判据不变（> 60° 持续 0.4 s，`end: robot_fallen`） |

控制器（`tools/g1/base_goal.py`）按 SONIC 擅长的动作设计：
- 远处（> 0.6 m）：方位偏差超过 35° 就先原地转向目标，再边走边修航向（0.25–0.35 m/s）。
- 0.6 m 以内：不转向目标，在机体坐标系里修正 vx / vy，同时转向最终朝向；前后指令不低于 0.12 m/s（再小 SONIC 不迈步）。横向偏差超过 0.10 m 且以横向为主时，改成“转身 → 走 → 转回”（SONIC 横移几乎走不动）。在台面、柜子边上要横移时，先后退离开再横移（见 K03 放饮料段）。
- 位置到了以后原地转到最终朝向，转身指令不低于 0.4 rad/s（再小 SONIC 基本转不动）。
- 容差 0.06 m / 6°。

实测（`tools/g1/goal_probe_policy.py`，Kosmo 保温杯场景，run goal2）：

| 目标 | 用时 | 结束时残差 | goal_done |
|---|---|---|---|
| 前进 1 m | 7.2 s | 2.7 cm，4.6° | 是 |
| 原地左转 90° | 3.9 s | 3.3 cm，10.3° | 是 |
| 斜走 (0.5, 0.3) 并右转 90° | 7.4 s | 10 cm，0.5° | 否（还在修位置） |
| 后退 0.3 m | 15.3 s | 10.7 cm（走过头），3.4° | 是 |

全程 fall_risk = 0，最大倾斜 11°。SONIC 下实际精度约 ±10 cm、±10°，需要更准时看 `goal_err` 再补一步。

### 腰部保护（2026-11-27）

SONIC 只有在躯干正着的时候才走得稳、转得动。K01 L0 浮动冒烟 `a2f_walk_float_L0_r2` 里，Agent2Act 用转腰来“环顾”，waist_yaw 先到 1.3 rad 再到 2.25 rad。随后发 `base_goal [0, 0, 0.85]`（原地左转 49°），机器人没有原地转，而是边走边摆，偏出 1.3 m，19 s 没到位。用 `goal_probe_policy.py --bridge-rows 79 --waist-yaw W` 复现（同场景，起点 -4.28,-1.55,-90，三个目标 [0,0,48.7°]、[0,0,-48.7°]、[0.03,0,68.75°]）：

| 腰 yaw | 修复前 | 修复后 |
|---|---|---|
| 0（不带 q 行 / 带 q 行） | 三个都完成，2.5–3.2 s | 三个都完成，3.2 s |
| 0.5 / 1.0 rad | 转向都完成；腰扭 0.5 rad 前进 0.5 m 时偏航 25° | 转向都完成 |
| 2.25 rad | 三个都失败，偏出 0.5–1.4 m | 三个都完成，3.2 s，位置残差 ≤ 2.5 cm |

runner 里的规则（`run_episode.py` `waist_guard`，只在 SONIC 下生效）：
- 底座在动时（本步速度指令非零，或 `base_goal` 还没完成），腰的三个关节目标置 0（转正）。实测腰还偏超过 0.25 rad 时，底座先停着等腰转正（转腰限速 3 rad/s，2 rad 约 0.7 s），然后速度指令从 0 重新爬升。
- 站着不动时，腰 yaw 目标限制在 ±1.0 rad（环境变量 `WAIST_YAW_STAND`）。roll、pitch 不改。
- 观测里新增 `waist_limited`（这一步的腰目标被改过）和 `base_waiting_waist`（底座在等腰转正）。
- 对 Agent2FootAct 的含义：要看旁边，用 `base_goal` 转身，不要大幅转腰；移动期间发的腰目标会被忽略。

### 长距离收敛与“被挡”检测（2026-11-28）

- **粗到位**：设定时离目标 > 0.6 m 的目标，进入 0.15 m 内、前后误差 ≤ 6 cm 并停留 3 s，就接受当前位置、只对正朝向（obs `goal_err` 照实报）。修的是 5 m 行走后剩 ~10 cm 横向误差时反复“转身-走-转回”到超时的问题（能力测试 corridor_1.0：超时 → 21 s 完成）。近距离目标（≤ 0.6 m，如 K03 站位修正）行为与之前完全一致；第一版对所有目标生效时 K03 L0 确定性失败。
- **被挡**：直行（mode walk）且离目标 > 0.15 m 时，连续 4 s 离目标距离没缩短 3 cm，就停止该目标、速度归零，obs `goal_blocked=true`（`goal_done` 仍为 false），runner 日志 `base_goal blocked`。顶住柜台和贴着障碍物滑都能判出（能力测试：撞上后约 4–5 s 停下，原来一直推 30 s）。原地转身和 0.15 m 内不检查（检查过，会误判 K03 站位修正）。客户端应把它当作“没到位、前方被挡”，后退或换方向。
- 验证：K03 L0 参考解 success 187.52 s（与修改前一致）；`loco_cap_bench.py` corridor_1.0、door_aligned、5 项 approach 全过，door_offset / door_angled / obstacle 判出 blocked。

## 导航层 `nav_goal`（2026-11-28，`tools/g1/nav.py`）

动作 `nav_goal [dx, dy, dyaw]`：语义、坐标系同 `base_goal`（相对收到动作时的骨盆位姿），但会绕开障碍物。运行器在收到动作时：

1. **建图**：遍历场景里所有碰撞体（机器人除外），取高度 0.04–1.75 m 范围内的部分投影到地面，5 cm 栅格。动态刚体（购物车等）按当前物理位姿；店铺外壳这种大网格（一个 28 万三角面的 Mesh 含墙、柜台、地面）按三角面栅格化，第一次后缓存。范围 = 起点和目标外扩 6 m。
2. **规划**：A*（8 邻接）。骨盆离障碍物 < 0.36 m 的格子不能走（只在起点 / 目标 0.6 m 内允许，用来离开或靠近贴着家具的站位）；0.65 m 内加代价，路径走过道 / 门洞中间；再拉直成少量航点。
3. **跟踪**：纯追踪（前视 0.45 m），偏差 > 40° 原地转，只用 SONIC 擅长的前进 + 原地转；剩 0.5 m 交给 `base_goal` 做最终位置和朝向。直行时 4 s 没进展就从当前位置重新规划，最多 2 次，仍不行报 `goal_blocked`。
4. **观测**：沿用 `goal_done` / `goal_blocked` / `goal_err`，另加 `nav = {state: follow|final|done|no_path|blocked, path_m, replans}`。目标在障碍物里或没有可行路径时立刻 `no_path`（`goal_blocked=true`）。

结果：
- 能力测试台（`loco_cap_bench.py --tests nav_`）：侧偏 / 斜向 / 正对过 0.8 m 门、绕 0.6 m 货架块、绕 2.4 m 墙掉头、1.0 m 走廊全部到位且不碰撞（同场景不用导航时撞门框 / 撞货架）。0.8 m 长走廊允许通过但走 5 m 手会轻擦墙（安全距离再加大会把 0.8 m 门也判为不可通过）；0.7 m 及以下的通道不走，绕行。
- Kosmo K03 L0 场景（`goal_probe_policy.py --nav --world`）：起点在推车后面，绕过推车走到微波炉站位 4.9 m / 24 s，再到岛台边 3.4 m / 20 s，回起点 1.9 m / 14 s；不摔，最大倾斜 11.8°，到位误差 1–6 cm。建图首次约 5–7 s（店铺网格栅格化），之后 0.15–0.2 s。
- K03 L0 参考解（只用 `base_goal`）回归：success 187.52 s，不变。
- 调试：`tools/g1/nav_map.py` 画出场景的地图、禁行带和规划路径；`tools/g1/test_nav.py` 离线测规划 + 跟踪（无物理）。

### 导航层第二版（2026-11-28 下午）

修了第一版的 5 个已知问题，全部经能力测试台和 Kosmo 场景验证：

| 问题 | 修法 | 验证 |
|---|---|---|
| 地图只在发出 nav_goal 时建一次 | 地图分静态层（只采样一次、缓存）和动态层（动态刚体按当前物理位姿、kinematic 物体按 USD 位姿），导航中每 0.5 s 刷新；前方路径被新障碍挡住（深入安全带 > 10 cm）就从当前位置重新规划，暂时无路则原地等最多 8 s | 测试台 nav_cart_rolls_in：推车在 t=2 s 开进过道，重新规划绕开，到位不碰撞 |
| 坡道被当成障碍 | 地图改成高度图：所有碰撞体按三角面采样，坡度 ≤ 10° 的面是可走表面并记录高度；比相邻格高出 6 cm 以上是边沿（桌、柜台、平台边），陡面高出可走表面 6 cm 以上是障碍 | 测试台 nav_ramp_8 走上 8° 坡到平台；nav_ramp_12 判 no_path（SONIC 12° 太吃力） |
| 没有移动障碍感知 | 动态层里速度 > 0.08 m/s 的物体算移动障碍；它进入机器人前方 0.75 m（±100°）就停下等，离开后继续；停下不动的人变成普通障碍、绕行。用的是仿真真值（相当于完美感知），不是相机 | 测试台 nav_person：0.5 m 的“人”以 0.8 m/s 横穿，停让后继续，不碰撞（同场景 base_goal 撞上） |
| 0.8 m 长走廊擦墙 | 路径附近净空 < 0.48 m 时限速 0.28 m/s（0.22 太慢，SONIC 几乎不迈步）；横摆 0.16 → 0.11 m；软代价 W_SOFT 8 → 1，避免为了走中间绕远 | 0.8 m 走廊和门：多数次数不碰，偶尔手轻擦（中心净空 0.40 m，手 + 横摆约 0.38–0.42 m，处在边界上）；0.7 m 以下判太窄绕行 |
| 推车推走后地图里位置 | 动态刚体按物理位姿进图；实测 K03 推车 1.9 m 后地图位置跟着动（`NAV_DUMP_T` 调试开关） | t=1 s 地图 (-4.149, 0.774) / 物理 (-4.149, 0.791)；t=32 s 地图 (-4.041, -1.099) / 物理 (-4.041, -1.083) |

另外修的：
- **站定后左右摆**（Agent2FootAct K01 测试 B）：nav 到位后不再保持（直接停）；base_goal 对朝向时，如果在 18° 内来回翻转 2 次就接受当前朝向。
- **贴着家具原地转身扫到手**（商超 BMK）：出发时离家具 < 0.45 m，先沿朝向前后挪到最宽处再转；到达时最后 0.45 m 沿最终朝向直线进站，基本不用在家具前转身。
- **路径没变也报被挡**：只有真正的新障碍才触发重新规划；原地转身不算“没进展”。
- 运行器 `NAV_CONTACTS=1`：统计机器人任何连杆与非机器人物体、高于 8 cm 的接触（货架、障碍），写进 result.json `runner.env_contacts`。

商超 BMK（`g1_bmk/tasks/store_patrol/L0.usda`，单 layout 快速验证）：便利店场景 `open_world_daily_store_revision_v1/store`（market_3 + 前景货架），任务文件补了物理场景和地面，左过道停一辆推车。路线：理货台 → 面包零食货架 → 饮料货架 → 收银台 → 日用品货架（各区域的 approach 站位）。

```bash
NAV_CONTACTS=1 LOCO_CLIENT=tools/g1/goal_probe_policy.py bash tools/g1/loco_test.sh store_patrol store_patrol 300 --kosmo $PWD/g1_bmk --level L0 --manifest none --start-pose=-1.55,-1.85,90 -- --nav --world --timeout 100 --hold-s 1 --goals "[[-0.97,2.7,90],[0.55,2.7,90],[2.6,-1.3,-134],[-1.75,-0.7,0]]"
```

结果（第三版代码，两次运行完全一致）：4 段全部到位（27.8 / 20.2 / 52.1 / 27.0 s，误差 1–14 cm），不摔（最大倾斜 10°），没碰推车；1 处轻碰：到面包货架站位时右肘擦到旁边货架（场景给的站位净空只有 0.25 m）。首次建图 11–36 s（静态层约 1200 万采样点），之后 5–8 s。

还没做：真实相机感知（现在用仿真真值）；站位净空 < 0.3 m 时进站仍可能擦碰；建图速度。

### 三项快修（2026-11-28 晚）

| 项 | 改动 | 验证 |
|---|---|---|
| 建图提速 | 静态层按全场一次性分格缓存，每次 nav_goal 只截取窗口（格子对齐也固定了，不再因窗口不同而判断不同） | 商超场景首次 13–19 s，之后每次 0.01–0.13 s（原来 5–8 s） |
| 到位朝向 | nav 最后一段：进容差后先停稳 0.8 s 再看；转过头就进入“提前收手”的分步对准（自适应提前量，最多 5 步）。普通 base_goal 不启用（启用后 K03 参考解失败） | K01 水吧台站位 19.7° → 8.1°；商超站位 1–8° |
| 站位净空 | 站位离家具 < 0.36 m 时沿朝向往前挪（只往前，面前的台面是要够的）到净空 0.45 m 的最近点，最多 0.25 m，事件里报出 | 商超面包货架站位 0.30 → 0.45 m（+0.13 m），该段不再碰货架 |
| 最后一段防顶 | 平移指令下 3 s 没动 2 cm 就停并报 blocked | 一次试验版（离目标 0.5 m 就交给 base_goal）顶进货架倾斜 36°，已撤回并加此保护 |
| 下蹲接口 | 动作 `base_height`（骨盆目标高度，m）：0.50–0.70 下蹲（按实测表换算规划器高度），null 或 ≥ 0.70 站起；蹲着收到移动指令先站起，骨盆回到 0.74 m 以上底盘才走。观测 `base_height`（实测骨盆高度）、`posture` | 0.55 → 实测 0.539 m，0.62 → 0.598 m，站回 0.77 m；蹲时最大倾斜 18°；之后后退、导航正常 |

商超 BMK（同一 layout）结果：4 段全部到位（50 / 20 / 41 / 39 s，误差 2–12 cm、朝向 ≤ 8°），摔倒风险全程 0，只剩到收银台时左手轻碰柜台（14 次接触）；之前版本是面包货架处 3700–50000 次接触。K03 L0 参考解回归 success 187.52 s。

调试过程（连续 3 次以上没修好后按子测试拆开）：A 站位本身能不能站（量过道净空分布：原站位 0.30 m，往前 0.25 m 有 0.55 m）→ 发现“往后挪”方向错了；B 在可站位置转身不碰；C 从东边进站。`tools/g1/nav_clearance_profile.py` 打印各站位沿朝向的净空分布。NAV_CONTACTS 统计不再计脚踝 / 脚（Kosmo 店铺的地面和柜台是同一个网格）。

### K01 浮动批两处失败的修复（2026-11-28 夜）

**L2 摔倒：不是撞台面，是 Dex1 手指“炸开”。** a2f_k01_float/L2 前进 0.22 m 的同时张开左夹爪，0.2 s 后机器人原地以 −200°/s 转圈摔倒，全程无场景接触。Dex1 的 Joint2_1 通过 PhysX mimic（硬约束、双向）跟随 Joint1_1，两根手指又各有行程限位；手指高速运动或停在行程端被扰动时这组约束失稳，手指被甩出 0.07 m 的行程（L2：从闭合端 0.050 以约 0.4 m/s 张开，Joint1_1 冲到 −1.07），整机随之失控。同一局里慢速（约 0.08 m/s）开合 6 次都没事。

子测试（L2 场景，`goal_probe_policy.py` 新增 `{"grip": [l, r]}`、`{"base": [...], "gripper": [l, r]}`）：

| 测试 | 结果 |
|---|---|
| A/B 只摆 L2 的手臂姿势 / 腰 + 前进 | 不摔 → 与手臂、腰无关 |
| C/D/E/H 一步闭合左夹爪（横臂 / 默认手臂 / 只闭到 0.8） | 站着就摔，Joint1_1 0.1 s 内冲到 1.0+ |
| 安全与出事的手指速度（状态记录） | 安全：K03 抓把手 0.22 m/s、Agent2FootAct 0.09 m/s；出事前 ≥ 0.4 m/s |
| 指令限速 `FINGER_V` 0.1 m/s | E/C 都不摔（**采用，默认开**） |
| 目标离行程端 5 mm | 仍炸 |
| 求解器限速 maxJointVelocity 0.25 | 炸时仍 18 m/s（限位被推穿），无效 |
| 去掉 Joint2_1 自身限位 | 0.2–1 s 内全摔（mimic 靠限位兜底） |
| mimic 柔性（naturalFrequency 200 / 500 / 1000，阻尼比 1） | E/C 不摔，K03 全程无炸开，但放饮料段第 1 瓶滑脱（抓取按硬 mimic 调的）→ 可选 `DEX1_MIMIC_NF`，默认关 |

K03 参考解对手指时序极敏感：任何改变手指节奏的改动（限速 0.1 / 0.3、5 mm 余量）都会让后面某一步（收臂 24 s、原地转身 28 s）出现同样的手指炸开而摔倒；原来那条轨迹只是恰好没触发。所以 K03 参考解回归用 `FINGER_V=0`（与改动前逐步一致，187.52 s）。根治要改 Dex1 的 mimic 模型（柔性 mimic + 重调抓取），未做。

**L1 后退超时：腰回不正。** 机器人上身压在台面上，腰回不到 0.25 rad 以内，腰部保护让底盘一直等，`base_goal [-0.15, 0, 0]` 20 s 超时。改为等 `WAIST_WAIT_S` = 2 s 后底盘照常走（腰目标仍为 0，每个目标只放行一次），日志 `waist did not straighten in 2 s`。验证：`WAIST_MOVE_OK=0`（测试用，强制进入等待）时后退 0.15 m 3.2 s 到位。

## K03 放饮料段（2026-11-26）：L0 全任务成功

run 20261126-132325（L0，`cart_push_policy.py` 默认参数）：**success = True，进度分 1.0，无扣分标签**，用时 187.5 s（推车约 20 s，三瓶各约 45 s）。视频 `kosmo_sim_videos/g1_sonic_K03_L0_full_success_2x.mp4`（2 倍速）。

| 检查点 | 达成时间（判定器时钟） |
|---|---|
| cart_held / cart_at_counter | 8.0 s / 13.9 s |
| 葡萄汁 抓住 / 抬起 / 进车筐 | 80.4 / 82.1 / 88.6 s |
| 橙汁 抓住 / 抬起 / 进车筐 | 127.6 / 129.4 / 135.7 s |
| 可乐 抓住 / 抬起 / 进车筐 | 178.4 / 180.5 / 186.5 s |

每瓶的流程（全部用 runner 的接口：`base_goal`、`ee`、`gripper`、`q`）：
1. 后退 0.15 m 离开台面，到离台面较远处横移，再往前走到站位：饮料在右肩正前方 0.40 m、朝向柜台；站位剩余误差 > 3 cm / 4° 时重发 `base_goal`，最多 3 次。
2. 用和 runner 同一套双臂运动链在线选手掌朝向，腰部转角候选为 0、±15°（优先 0°），先转腰。
3. 先把手掌竖直抬到预握高度上方（离身体 ≤ 0.06 m），再到预握点（瓶子后 10 cm、高 4 cm）、前伸、合爪、抬高 12 cm。这几步都是世界系闭环伺服：每个控制步按当前骨盆位姿重新换算目标，抵消伸手时身体的漂移。
4. 腰转 −30°，把手移到车筐投放点上方（筐底上方约 15 cm），松手让瓶子落进去，再抬手、腰转回、手臂回默认姿势。

调试过程（先后定位到的原因，每一条都有对应的修复）：

| 现象 | 原因 | 修复 |
|---|---|---|
| 伸手扑空 | 手伸出去时身体被推后 12 cm，骨盆系目标跟着偏 | 世界系闭环伺服（抓取时手掌对规划 ≤ 1–4 cm） |
| 两侧的瓶子够不到、姿势别扭 | 三瓶共用一个站位，左右差 0.4 m | 每瓶各自站位 |
| 调站位没起作用 | 客户端每步都发 `base_vel`，把 `base_goal` 取消了 | 执行 `base_goal` 期间不发 `base_vel` |
| 瓶子在伸手途中被撞倒 | 手从低处直线到预握点，斜穿台面边缘 | 加抬手路径点 |
| 抬手时机器人被弹飞 1–1.3 m | 站得太近，手或肢体插进台面外伸部分的碰撞体，被 PhysX 穿透修正弹开 | 站远到 0.40 m；抬手离身体 ≤ 0.06 m；横移前先后退 0.15 m |
| 横移不动、或斜着撞上台面 | SONIC 横移很弱；转身后斜走会冲向台面 | `base_goal`：0.6 m 内主要平移，横向偏差 > 0.10 m 时转身-走-转回；靠近目标时前后指令至少 0.12 m/s |
| 给机器人刚体加穿透修正限速（1 m/s） | 握车把时接触解算出问题，机器人倒、车翻 | 撤回，不加限速 |

已知问题：
- 投放点的逆解残差 10–21 cm：手没完全到筐内规划位置，靠从高处松手掉进去。三瓶都进了，但余量不大。
- 只验证了 L0 一次。L1–L4 的饮料位置、柜台和停车点不同，还没跑。
- `cart_hit_counter`：本次没有触发，推车起步冲量仍是风险。
