# R1 Pro + 两只 Wuji Hand 2.2 接 Agent2Act

星海图 R1 Pro 作为 Agent2Act 的被测方，做法和 G2（`g2_agent`）、G1（`tools/g1/a2a` + Agent2FootAct）一致：
**Agent2Act 和 genie_sim 的源码一行不改**，只提供机器人描述、本体标定、模型配置，和一个协议桥。

```
tools/r1pro/run_episode.py ──r1pro-bmk/0.1(ws+msgpack)──▶ tools/r1pro/a2a/bridge.py ──CoRobot──▶ Agent2Act
   Isaac Sim 6.2 + BmkJudgeHook 在线判定                      双臂关节 / 躯干 / 两只手 / 底盘        Gemini 4 Argon 等
```

## 机器人

| | |
|---|---|
| 自由度 | 64：底盘 6（虚拟关节，其中 z / rx / ry 锁死）+ 躯干 4 + 双臂 14 + 双手 40 |
| 末端 | 每侧一只 Wuji Hand 2.2（20 关节），对模型只是一个 0..1 的开合度 + 抓取型（`power` / `pinch`） |
| 机器人 USD | `robot/galaxea_r1pro/r1pro_wuji_dual.usda`，由插件仓库 `bmk-robot-galaxea-r1pro` 的 `tools/build_r1pro_wuji.py --ee wuji_dual` 生成 |
| 左手资产 | `wuji-description` v2026.12.7 自带左手（`hand2/hand2_2/body/usd/left`），与右手严格镜像：屈曲值相同、外展值取反 |
| 运动学 URDF | `tools/r1pro/a2a/robots/r1pro_wuji/r1pro_wuji.urdf`，由 `make_r1pro_urdf.py` 在原始 URDF 上每侧加一个落在手 TCP 的 `{side}_ee_link`（+z 接近、+y 闭合） |

躯干四个关节（膝、髋、腰俯仰、腰偏航）是 Agent2Act 的 `body`，弯下去能把肩降约 0.5 m；底盘是全向轮式，
Agent2Act 的 `base_move` 走 `wheels` POSE_DELTA，桥换成世界系绝对目标 `[x, y, yaw_deg]`，运行器限速限加速地开过去。

## 怎么跑

```bash
# 一次性：运动学 URDF、双手开合预设、双手机器人 USD
python3 tools/r1pro/a2a/make_r1pro_urdf.py --src <assets>/robot/galaxea_r1pro/r1pro/urdf/r1pro_original_mirror.urdf
python3 tools/r1pro/make_dual_hand_cfg.py
python3 tools/build_r1pro_wuji.py --root <assets>/robot/galaxea_r1pro --ee wuji_dual   # 在插件仓库里

# 一个装好的 BMK layout（判定卡 / 契约 / 绑定 / 场景都从 manifest 取）
CODE=$PWD LLM_PORT=19800 A2A_CFG=r1pro_wuji_gemini_argon.json \
ROBOT_USD=/geniesim_assets/robot/galaxea_r1pro/r1pro_wuji_dual.usda \
  bash tools/r1pro/a2a/run_bmk.sh <project> <layout> <out_dir> 18950

# 不接大模型，只验管路（脚本化被测方）
CODE=$PWD bash tools/r1pro/a2a/smoke.sh <project> <layout> <out_dir> 18941 wave
```

输出：`hook/<run>/result.json`（在线判定）、`bridge.jsonl`（每次决策一行）、`agent2act.jsonl`、`video/`、`sim.log`。

## 接口（`r1pro-bmk/0.1`，细节见 `tools/r1pro/run_episode.py` 头部）

- obs：`q` / `dq`（64）、`base_pose`（世界 `[x, y, yaw_deg]`）、`ee_pose`（两侧法兰）、`hand`（两只手的实测闭合度）、
  `images` + `cameras`（内参、相对 `base_link` 的光学位姿）+ 可选 `depth`、`instruction`。
- action：`q`（绝对关节目标，一行一个控制步）、可选 `base`（世界位姿目标）、`hand`（`{"left": c, "right": c}`）、
  `grasp_type`、`done`。

相机由 `configs/r1pro_interface.yaml` 定义：头部 ZED（`zed_link` 本身就是光学系：+z 前下 20°、+y 下）和两个腕部
相机（手背后 0.18 m 看 TCP）。三路视角都在 mm-dev8 上出图确认过。

## 已验证

- 脚本化冒烟（`smoke.sh`，mm-dev8，galax_grs1 L3）：双手机器人 64 自由度加载正常，两只手真的开合（实测闭合度
  0 → 1 → 0），三路相机出图，判定钩子正常写 `result.json`。
- 端到端（Gemini 4 Argon）：规划器从头部图像定位物体（`model_object_location ... frame=base_link`），
  `base_move` 经桥变成底盘目标并到位（`base_arrived`，误差 0.1 mm 量级），手臂走 `urdf_joint` IK，手按闭合度开合。
- 19 个离线单测：`tests/test_r1pro_a2a.py`（不需要 Isaac / Agent2Act / GPU）。

## 还没做

- **A 轨（技能轨）**：现在是 motion 轨。技能轨要在 `g2_agent/skills/robot.py` 加一个 `r1pro_wuji` 的
  `RobotProfile` 和一份 `configs/skills/r1pro_wuji.json`，叠补丁的做法见 `tools/g1/a2a/g1_skill_serve.py`。
- **夹持几何标定**：`r1pro_wuji_embodiment.json` 的 `grasp_geometry_calibration` 由右手预设推出，标了
  PROVISIONAL，还没在双手 USD 上逐连杆量过。
- **任务文件里的手部初值**：为右手单手写的任务会把右手设成半握（`r_index_finger_mcp_flex=0.35`），左手是 0；
  回合第一条动作会纠正，但两只手的起始姿态不对称。
- 底盘到位等待偶尔会超时（`base_wait_timeout`，残差 ~8 cm），再调 `base_control` 的速度与 `settle_s`。

## 弯腰、夹爪版（2026-12-15）

- **弯腰**：`tools/r1pro/a2a/torso.py` 在启动时给 Agent2Act 打进程内补丁（不改它的源码，Agent2Act 版本对不上会直接报错）。
  路点多一个字段 `torso: [lower_m, lean_rad]`（绝对值，降低 0–0.5 m、前倾 -0.2–1.0 rad），状态里多 `torso_posture`。
  直立时右夹爪朝下只够到前方 0.3 m，弯腰后到 0.7–0.8 m。
- **逆解**：当前姿态附近找不到解时，再从 8 组起始手臂姿态找；关节上下限留 0.05 rad，和 bridge 的 `--arm-limit-margin` 一致。
- **底盘受阻**：bridge 发现底盘推不动就停，并把 `base_blocked` / `base_goal_err` / `base_goal_done` 送到模型。
- **拿着东西时底盘减速**：夹爪合着就按 0.2 m/s、25°/s 走（`--carry-v` / `--carry-w`，和参考解一致）；以前直接发终点，
  底盘以 90°/s 转身，会把夹着的瓶子甩掉。
- **深度查询**（12-16，夹爪版）：`enable_raw_depth_query: true`、`send_raw_depth_image: false`，和 Agent2Act 官方配置一致；右手腕相机也给深度（没有深度时 Agent2Act 会把它的标定标成不可用）。之前关着是沿用了 Claude 转发桥的配置（桥不支持工具调用）。关着时 15 个回合里模型估的瓶子位置水平误差中位数 6.3 cm，夹爪每侧余量约 1.7 cm。
- **甩臂检查**（12-16）：逆解换了抬肘姿势时，关节插值会让手偏离直线最多 0.9 m。备选姿势按手扫过的距离挑；偏离超过 0.25 m，
  且夹爪合着 / 起止不到 0.25 m / 比两端低 3 cm 以上的动作直接拒绝，原因返回给模型。
- **提示只写接口事实**（12-16）：`torso.py` 加给模型的文字不写操作建议，评测时所有模型用同一份。
- **测距工具要一致**：Claude 的接入方式用不了 `enable_raw_depth_query`；跨模型比较时要么都开，要么都关。
- **手臂受阻**：一段动作放完后，手臂关节离目标仍超过 0.01 rad（`--arm-stall-rad`），就把 `arm_blocked` [左, 右] 送到模型；
  常见原因是手臂向外张开时顶到镜头外的墙。
- **夹爪版**：机型 `r1pro_gripper`，相机 `configs/r1pro_gripper_interface.yaml`，用 `tools/r1pro/a2a/manifest_episode.sh` 跑评测包里的任务。
- **验证情况**：夹爪版用 Gemini 跑过 3 个回合，模型都会自己弯腰（任务都没通过）。双灵巧手版共用这套代码，加弯腰后还没上仿真。
