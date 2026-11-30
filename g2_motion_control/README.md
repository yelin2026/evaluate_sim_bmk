# G2 运控优化（独立拷贝）

G2 移动版（`G2_crsB_90d_wbc`，`g2m_manip_kosmo_*` 等任务）在 genie_sim 里的运控优化，单独拷一份方便参考、调自己的 agent。
**不改 genie_sim 源码**：都是在仿真进程里替换 genie_sim 的几个函数，按环境变量开，缺省都不开。

原件在评测仓库里（改动以原件为准，这里是 2026-11-30 的拷贝）：

| 这里 | 原件 |
|---|---|
| `chassis_tune.py` | `bmk/adapters/geniesim_chassis_tune.py` |
| `nav_fast.py` | `bmk/adapters/geniesim_nav_fast.py` |
| `policy_done.py` | `bmk/adapters/geniesim_launch.py` 的 `_policy_done` + `tools/nav/a2a_nav_serve.py` 的 `_policy_done` |
| `install.py` | `bmk/adapters/geniesim_launch.py` 里按环境变量挂补丁的那几段 |

## 有哪几项

| 项 | 环境变量 | 解决什么 | 效果（P110 实测） |
|---|---|---|---|
| 底盘伺服调参 | `BMK_CHASSIS_TUNE='{"max_speed":0.6,"max_accel":0.6,"pace":1.5}'` | 原伺服不管段长多久都先冲到 ~1 m/s、过冲再退回（1.2 m / 4.4 s 的一段冲到 0.97 m/s、过冲 9 cm） | 按段长平稳走完，过冲消失；Agent2Act 评测默认开 |
| 按需等停稳 | `BMK_SETTLE_CHASSIS_TOL='0.02,1.0,0.005'` | 每次取观测前要求底盘离目标 < 2 mm / 0.1°，贴柜台、手臂反推时达不到，每步白等满 2 仿真秒 | 只放宽位置 / 朝向，**速度阈值别放宽**（见下） |
| 同步观测 | `BMK_ATOMIC_OBS=1` | 关节和 `base_link` / `arm_base_link` 位姿分三次读、不在同一物理步，底盘在动时末端位姿和关节正解差 1.5 cm | 正解不一致 0 次；执行 + 等停稳中位 39 → 31 s |
| 导航加速 | `BMK_NAV_FAST_FILE=<文件>` | 导航技能分小段走时每段都取 3 路相机 + 等停稳 | 导航期间不取图、不等停稳 |
| 宣布完成不空转 | `BMK_POLICY_DONE_FILE=<文件>`、`BMK_POLICY_DONE_GRACE_S=5` | Agent2Act 宣布完成后原地保持 1000 步（≈40 仿真秒 ≈18 min 墙钟），判定没过就再来，空转到 t_max | 再等 5 仿真秒判定，没过就判失败结束；回合墙钟中位约 15 min |

## 怎么用

仿真端，在评测开始前（genie_sim 模块能 import 之后）：

```python
import sys; sys.path.insert(0, "<含 g2_motion_control 的目录>")
from g2_motion_control.install import install_from_env
install_from_env(active_hooks)   # 只有“宣布完成不空转”要用评测钩子列表；不用传 None
```

agent 端（只有“宣布完成不空转”需要）：规划器宣布完成 / 放弃时写同一个文件：

```python
from g2_motion_control.policy_done import write_done, write_from_chunk
write_done(os.environ["POLICY_DONE_FILE"], "complete")        # 或 "abandon"
write_from_chunk(os.environ["POLICY_DONE_FILE"], chunk)       # Agent2Act 动作块，按 metadata.status 判断
```

评测仓库里的完整用法见 `tools/nav/p110_a2a_nav.sh`、`tools/nav/a2a_nav_episode.sh`（P110 上批量跑 Agent2Act + 导航）。

## 调 G2 agent 时要知道的

- **G2 能动的只有**：两只手臂（末端位姿 / 关节）、夹爪、腰部转动 `idx05_body_joint5`（waist_yaw）、底盘 `base_move`（POSE_DELTA）。
  腰部其余 4 个关节固定，**不能弯腰**。
- **底盘段长要给够时间**：`base_move` 的时长按 0.5 m/s 算比较稳；拿着东西建议 ≤ 0.3 m/s。开了底盘调参后，给多久大致就走多久，
  不会冲过头；没开时短时长会冲到 ~1 m/s 再退回。
- **Agent2Act 的正解一致性检查**（`UrdfKinematics.check_observation`，缺省容差 0.005 m，最大 0.02）：底盘没停稳就取观测会对不上、
  候选全被拒。所以放宽等停稳时只放宽位置 / 朝向，速度阈值保持 5 mm/s，并且一定开同步观测（设了 `BMK_SETTLE_CHASSIS_TOL` 会自动开）。
- **夹爪没有力控**：固定夹紧力（评测里 maxForce 4，`GF` 变量），急停 / 急转时物体可能滑脱，所以拿东西要慢、加速度要小。
- 导航 / 避障（地图、A*、外形含手臂和手里物体、`navigate_to` 技能）不在这里，见评测仓库 `navigation/` 和 `docs/navigation.md`。

## 测试

不开 Isaac，用假的 genie_sim 模块：

```bash
cd <含 g2_motion_control 的目录> && python -m pytest g2_motion_control/tests -q
```
