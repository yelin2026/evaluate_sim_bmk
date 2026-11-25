# G1 策略接口规范（kosmo BMK，g1-bmk/0.1）

被测策略在 kosmo 三个任务（开微波炉、移保温壶、推车放饮料）里**看到什么、能发什么命令**。
机器可读版本：`configs/g1_interface.yaml`；检查脚本：`tools/g1/interface_check.py`。
运行器：`tools/g1/run_episode.py`；行走：`tools/g1/loco.py`。2026-11-24 与「仿真测评代码迁移方案」（runner 负责）和「G1 行走策略接入评测运行器」（`--base floating`、`base_vel`）对齐：字段名、频率、手指映射一致同意。判定钩子不读这些字段，只读仿真真值。

原则：尽量贴近真机 G1（头部 RealSense D435i、Dex1 夹爪自带 UVC 相机、宇树行走固件的速度命令），
仿真里多给的东西（真值）只在 `--truth` 下给参考解用，从不给被测模型。

## 1. 机器人与两种模式

| 模式 | 资产 | 物理 / 控制频率 | 下半身 |
|---|---|---|---|
| base-fix（当前默认） | `g1-29dof-dex1-base-fix-usd` | 120 Hz / 30 Hz（每行动作 4 个物理步） | 骨盆固定，腿不动 |
| walking（`--base floating`） | `g1-29dof_wholebody_dex1` + 宇树行走策略 | 200 Hz 物理 / 50 Hz 行走策略 / 25 Hz 控制（每行 8 个物理步） | 行走策略管腿和腰 |

29 个身体关节 + 每只手 2 个 Dex1 手指（棱柱关节，米；下限 = 张开，实测下限两指相距 0.12 m）。

## 2. 观测（每次决策一条 msgpack 消息）

| 字段 | 内容 | 真机对应 |
|---|---|---|
| `interface` | `"g1-bmk/0.1"` | — |
| `t`, `step` | 本回合仿真时间（秒）、控制步序号 | — |
| `task`, `level` | 任务名、布局 L0–L4 | — |
| `instruction` / `instruction_en` | 任务指令（中 / 英），来自任务 USD `/World/Task` 的 customData `task.instruction_zh/en` | 人给的指令 |
| `joint_names`, `q`, `dq` | 全部自由度（29 + 4 手指），顺序一回合内固定；弧度 / 米 | `rt/lowstate` |
| `gripper` | `{left, right}`，0 = 张开 … 1 = 合拢（手指行程归一化） | Dex1 手指位置 |
| `base_pose` | 骨盆世界位姿 `[x,y,z,qw,qx,qy,qz]`（仿真真值；真机相当于腿式里程计，会漂） | 里程计 |
| `base_vel` | 骨盆系 `[vx, vy, wz]` | 里程计 |
| `imu` | 骨盆 `quat [w,x,y,z]`、`gyro`（骨盆系，rad/s） | `lowstate.imu_state` |
| `images[cam]` | `{shape:[h,w,3], encoding:"raw_rgb8", data}` | |
| `depth[cam]` | `{shape:[h,w], dtype:"uint16", unit:"mm", data}`，0 = 无回波；到像平面的距离。**注意**：店面背景是 NuRec 高斯泼溅，深度渲染看不到它，只有网格物体（微波炉、保温壶、饮料、购物车、机器人自身）有深度，台面/柜子/地面是 0 | D435i 对齐深度 |
| `cameras[cam]` | `{K, width, height, pose_pelvis}`；位姿在骨盆系，相机轴 OpenCV（x 右、y 下、z 前） | 标定 |
| `truth` | 物体 / 手位姿，仅 `--truth`（参考解） | 无 |

### 相机

| 名字 | 安装 | 分辨率 | 内参 | 深度 | 默认 |
|---|---|---|---|---|---|
| `head` | `d435_link/head_cam`（任务文件里已有） | 640×480 | fx = fy = 605, cx = 320, cy = 240（真机 D435i 640×480 彩色标定值；HFOV ≈ 56°） | 有 | 开 |
| `left_wrist` / `right_wrist` | `{side}_hand_base_link` 系下 (0, 0.03, 0.10) m（夹爪机身顶上），朝 (0, 0.20, 0) 看，即沿手指方向（暂定；手系 +y = 手指方向，+z = 机身上方） | 640×480 | fx = fy = 460（≈70° HFOV，**真机 JR 相机未标定**） | 无 | 关 |

- 任务文件里的头部相机焦距是 11 mm（fx ≈ 336，HFOV ≈ 87°），比真 D435 宽很多；运行器在 session layer 里改成 19.81 mm，
  不改任务文件。
- 真机帧率：头部 RGB-D 15 fps，腕部 10 fps。仿真是同步的（策略思考时物理暂停），每次决策渲染一帧；
  策略想模拟真机延迟 / 低帧率，自己隔帧用即可，评测不强加。
- 头部安装位置用的是 URDF 的 `d435_link`；真机跟人演示里由地面拟合得到“站立时离地 1.29 m、下俯 34°”。
  仿真值由 `interface_check.py` 打印，两者差异见第 6 节。

## 3. 动作（每次决策回一条消息，一个动作块）

| 字段 | 内容 |
|---|---|
| `q` (+ `joint_names`) | 绝对关节位置目标，`[[...], ...]` 每行一个控制步；`joint_names` 缺省 = 观测的顺序，只写想动的关节也行 |
| `gripper` | `[[left, right], ...]`，0 = 张开（手指关节下限 -0.02 m）… 1 = 合拢（上限 0.0245 m），线性映射到两根手指；和 `q` 里的手指项同时给时以它为准 |
| `base_vel` | `[[vx, vy, wz], ...]` 或单个三元组（整块共用），骨盆系 m/s、m/s、rad/s，送给行走策略；base-fix 模式下忽略 |
| `done` | 可选，策略宣布结束（成功与否仍由判定器按真值判） |

- 块长度 = 各字段最长的行数；短的字段保持最后一行。没有 `q` 的行保持上一次手臂目标。块长上限 50。
- 每行保持一个控制步（base-fix 4 个物理步，walking 8 个），整块执行完再要下一次观测。
- 谁管哪些关节：base-fix 下 `q` 可以管手臂 14 + 腰 3 + 手指；walking 下腿和**腰**归行走策略
  （腰保持 0，和宇树 `action_provider_wh_dds.py` 一样；行走策略观测里没有腰，动腰会超出它的分布），`q` 里的腿和腰被忽略。
- `base_vel` 范围按真机行走固件：vx ∈ [-0.2, 0.4]，vy ∈ [-0.2, 0.2]，wz ∈ [-0.5, 0.5]；超出的截断。0 = 原地站立。
- 末端位姿增量（EE delta）**不在 0.1 里**：策略自己做 IK。需要时再加一个 `ee` 模式由运行器做 IK。

## 4. 连接方式

沿用 `run_episode.py`：运行器是 websocket 客户端，连 `ws://<host>:<port>`（`--policy host:port`），
msgpack（`use_bin_type=True`），一条观测 → 一条动作，同步阻塞。和 Genie Sim 那边的 CoRobot 协议
（`pi05_bridge.py` / `agent_server.py` 的 `params.states` / `EEF_ABS` 等）**不一样**：G1 不走 Genie Sim，
G2 的桥接要接 G1 需要一个小转换层（14 维臂 + 夹爪 → 本规范的 `q` + `gripper`）。

最小策略服务端：

```python
import msgpack
from websockets.sync.server import serve

def handler(ws):
    for msg in ws:
        obs = msgpack.unpackb(msg, raw=False)
        act = {"joint_names": ["right_elbow_joint"], "q": [[0.3]] * 10, "gripper": [[0.0, 0.0]]}
        ws.send(msgpack.packb(act, use_bin_type=True))

with serve(handler, "0.0.0.0", 18994, max_size=None) as s:
    s.serve_forever()
```

一条观测包大小：头部 RGB + 深度约 1.5 MB（640×480×3 + 640×480×2），加两个腕部再 +1.8 MB。

## 5. 验证

```bash
. tools/_env.sh && mss_sync && GPU_SLOTS=1 tools/gpu_slot.sh docker exec -u isaac-sim geniesim4 bash -lc \
  "python3 $MSS_CTR/tools/g1/interface_check.py --task open_microwave --level L0 --out $MSS_CTR/out/g1_interface"
```

载入任务 USD + Dex1 G1，按规范设相机，生成一条观测包（`obs.msgpack`、`obs_meta.json`、各相机 RGB / 深度静帧），
执行一个 1 s 的动作块（右肩 -0.3 rad、右肘 +0.3 rad、右夹爪合拢），检查：指令存在、关节名齐全、内参一致、
渲染不推进物理、图像非空且黑像素 < 50%、网格物体上有深度、msgpack 往返、关节到位（误差 < 0.05 rad）、夹爪观测 > 0.8。结果在 `report.json`。`--debug-hand` 另存一张右手特写（看腕部相机装得对不对）。

2026-11-24 在 open_microwave L0 上全部通过：观测包 3.38 MB（头部 RGB-D + 两个腕部），右肩 / 右肘误差 0.012 / 0.008 rad，夹爪观测 0.99。

### 经过 runner 的端到端检查

`tools/g1/interface_probe_server.py` 是一个检查用的策略服务端：逐条核对 runner 发来的观测（字段、形状、内参、夹爪范围），
发一个固定动作块（右肘 +0.3 rad、右夹爪合拢、底盘 (0.6, 0, -1.2)），第 3 次决策时检查执行结果并发 `done`。

```bash
python3 tools/g1/interface_probe_server.py --port 18985 --out out/g1_probe/fixed &
python3 tools/g1/run_episode.py --task open_microwave --policy localhost:18985 --cams head,right_wrist --depth --max-s 3
```

2026-11-25 base-fix（runner e6c6424）全部通过：33 个关节，头部 / 右腕图像和内参正确，深度 11% 非零（只有网格物体），
右肘 +0.295 rad，夹爪观测 0.998，块长 10 行，渲染没有推进物理。floating 模式由行走会话冒烟验证过
（底盘命令 (0.6, 0, -1.2) 截断成 (0.4, 0, -0.5)，实测 vx 0.4~0.5、wz 约 -0.5，没摔）。

## 6. 和真机的差距 / 待定

- **渲染会偷偷推进物理（runner 需要改）**：`run_episode.py` 现在的 `render_frames()`（`sim.pause()` → `rep.orchestrator.step()` → `sim.play()`）
  实测每渲染一帧推进 1 个 rendering_dt（120/30 下 4 个物理步，关节动 0.018 rad），钩子看不到这几步。
  三种渲染方式实测（`interface_check.py --render-mode`，三个相机）：旧方式推进 4 步 / 0.018 rad；
  `SimulationContext.render()`（runner 分支 wip/g1-fix-2）不推进物理，但标注器拿不到图像（空数组）；
  渲染期间关掉 `/app/player/playSimulations` 再 `rep.orchestrator.step(delta_time=0)`：不推进物理、图像正常且是最新帧（默认用这个）。
- **深度缺背景**：见第 2 节。要让深度可用，需要把 `collision.usdc` 的简化网格做成“只进深度、不进 RGB”的几何（场景会话的事），之前别依赖深度里的台面。
- **头部相机俯角**：仿真 `d435_link`（URDF 安装）在任务初始姿态下离地 1.26 m、下俯约 50°；真机跟人演示地面拟合是站立 1.29 m、下俯 34°。
  差 16°，以真机标定为准时再加一个局部旋转。

- 腕部相机的安装位姿和内参是估的，需要在真机 Dex1 上标定后回填。
- 头部相机俯角：见第 2 节，以真机标定为准时再改 `d435_link` 之上的相机局部位姿。
- `base_pose` 是仿真真值；真机只有漂移的里程计。若要公平，可给 `base_pose` 加噪声 / 只给相对量（未做）。
- **`base_vel` 限幅已定（2026-11-25，和行走会话对齐，见 `tools/g1/README_loco.md`，行走策略默认 policy1）**：
  截断范围照用真机固件 vx [-0.2, 0.4]、vy [-0.2, 0.2]、wz [-0.5, 0.5]。截断范围内仿真行走策略实际能跟上的：
  - vx：0 或 0.2~0.4（0.3 → 实测 0.29~0.4 m/s）；**后退基本不起作用**。
  - 原地转：wz -0.5（右转，约 -0.36~-0.45 rad/s）可用；**原地左转不可靠**（+0.5 五秒只转 12°），要左转就边走边转（vx 0.3、wz +0.5），或者多次右转。
  - 边走边转 |wz| ≤ 0.5；vy 只在行进中有效（原地 ±0.2 → 约 0.007 m/s）。
  - |wz| ≥ 1 时转向反了，所以 wz 截断在 ±0.5 是必须的。
  - 行走时手臂用行走策略的默认姿态（肩 pitch 20°、roll ±10°、肘 50°）最稳；端着东西时的姿态（肘 83°）也能走，但航向会慢慢偏。
