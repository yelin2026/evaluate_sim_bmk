# R1 Pro 的 Agent2Act 被测方（星海图 R1 Pro + 两只 Wuji Hand 2.2）

和 G2（`g2_agent` + `tools/skills/`）、G1（`tools/g1/a2a/` + Agent2FootAct）同一套做法：**Agent2Act、genie_sim 的源码一行不改**，
只加一份机器人描述、一份本体标定、几份模型配置和一个协议桥。

```
tools/r1pro/run_episode.py  --ws r1pro-bmk/0.1-->  bridge.py  --ws CoRobot msgpack-->  Agent2Act (serve_llm.py)
          Isaac Sim + BmkJudgeHook 在线判定                      规划大模型（Gemini 4 Argon / Opus 5.5）
```

| 文件 | 作用 |
|---|---|
| `r1pro.py` | 机器人事实：关节分组、相机名、Wuji 手的挂点 / TCP / 接近与闭合轴、躯干姿态、Agent2Act `RobotSpec`、左右手镜像 |
| `make_r1pro_urdf.py` | 从星海图原始 URDF 生成 Agent2Act 用的运动学 URDF：每侧加一个 `{side}_ee_link`，落在手的 TCP 上，+z 接近、+y 闭合 |
| `bridge.py` | 协议桥：观测转 CoRobot 请求，动作转回 `r1pro-bmk/0.1`（双臂关节、躯干、每只手一个 0..1 闭合度、底盘世界位姿目标） |
| `config.py` | 按运行器的控制频率把模板展开成 `a2a_config.json`（`dt_s`、步数、URDF / 本体文件路径、大模型端口） |
| `episode.sh` | 跑一个回合：起 Agent2Act、起桥、起运行器，收视频和判定结果 |
| `robots/r1pro_wuji/` | `r1pro_wuji_embodiment.json`（TCP、夹持几何、本体说明）、三份模型配置模板、生成出来的 `r1pro_wuji.urdf` |

## 一次性准备

```bash
# 1. 运动学 URDF（两个 TCP 连杆）
python3 tools/r1pro/a2a/make_r1pro_urdf.py \
  --src /geniesim_assets/robot/galaxea_r1pro/r1pro/urdf/r1pro_original_mirror.urdf
# 2. 双手的开合预设（从右手的 configs/r1pro_hand.json 镜像出左手）
python3 tools/r1pro/make_dual_hand_cfg.py
# 3. 机器人 USD（双手版，在机器人插件仓库里跑）
python3 tools/build_r1pro_wuji.py --root <assets>/robot/galaxea_r1pro --ee wuji_dual
```

## 跑一个回合

```bash
CODE=$PWD A2A_CFG=r1pro_wuji_gemini_argon.json SPEC=<判定卡> BINDINGS_FILE=<bindings.json> CONTRACT=<contract.yaml> \
  bash tools/r1pro/a2a/episode.sh <任务名> <任务 USD> <输出目录> 18940
```

输出和 G1 一致：`hook/<run>/result.json`（在线判定）、`bridge.jsonl`（每次决策一行）、`agent2act.jsonl`、`video/`、`sim.log`。

## 接口要点

- **手**：每只手 20 个关节，但对模型只是一个 0..1 的开合度加一个抓取型（`power` 整手握、`pinch` 拇指加食指）。
  运行器在预设的 open / closed 之间插值，所以 Agent2Act 看到的就是一个普通的两指夹爪。抓取型由 `--grasp` 定，
  回合内不变；从握拳直接切 pinch 会把拇指顶在食指上，要先张开。
- **底盘**：全向轮式。Agent2Act 的 `base_move` 走 `wheels` POSE_DELTA（车体系，相对块开始时的位姿），
  桥把它换成一个世界系绝对目标 `[x, y, yaw_deg]`；运行器限速限加速地开过去，桥在到位（或 `--base-wait-s`）之前
  一直让手臂保持不动，再去问下一次决策。
- **躯干**：4 个关节（膝、髋、腰俯仰、腰偏航）作为 Agent2Act 的 `body`。弯躯干能把肩降低约 0.5 m，是够低处的主要手段。
- **相机**：头部 ZED 和两个腕部相机，由 `configs/r1pro_interface.yaml` 定义，运行器每帧连内外参一起发，桥原样
  转给模型（和 G1 一样用每帧标定，不用静态标定）。

## 还没做的 / 要先验证的

- **相机朝向**：`configs/r1pro_interface.yaml` 里头部和腕部相机的安装朝向是按连杆轴推的，**第一次冒烟必须看
  `video/head`、`video/left_wrist`**：头部相机要看到机器人前方，腕部相机要看到手指。不对就改那几行 `look_at`。
- **夹持几何**：`r1pro_wuji_embodiment.json` 的 `grasp_geometry_calibration` 是按右手预设推的，还没在双手 USD 上
  逐连杆量过，标了 PROVISIONAL。
- **左手 USD**：`wuji-description` v2026.12.7 自带左手（`hand2/hand2_2/body/usd/left`），但工作站上原来只下了右手；
  双手 USD 要用 `--ee wuji_dual` 重新生成。
- **A 轨（技能轨）**：这里是 motion 轨。技能轨要在 `g2_agent/skills/robot.py` 里加一个 `r1pro_wuji` 的
  `RobotProfile` 和一份 `configs/skills/r1pro_wuji.json`，做法见 `tools/g1/a2a/g1_skill_serve.py`。
