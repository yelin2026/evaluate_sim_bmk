"""报告里不随每轮评测变化的说明：被测方 / 本体 / 平台的固定描述、链路组成、P110 环境。
随每轮变化的（评测时间、推理强度、代码版本、回合数、结论……）一律由 build_meta.py 从数据算，不写在这里。
换被测方、换本体、换机器时改这里。"""
import os as _os_m
DUT_SHORT = "Opus 5.5 + Agent2Act"
ROBOT_SHORT = "G2"
COVER = {
    "被测方": "Claude Opus 5.5（规划）+ genie_sim 自带 Agent2Act（motion 模式，末端位姿动作，只控手臂和腰）",
    "模型类型": "大模型 Agent（LLM 规划 + 运动执行）",
    "赛道": "零样本：没有任何任务示范或微调",
    "接入条件": "动作档：base_link 系末端位姿 + 夹爪；观测：头部 / 两腕 RGB + 深度；不给真值",
    "本体": "智元 G2 + OmniPicker 夹爪，底盘固定（genie_sim g2op 配置）",
    "评测模式": "同步步进：推理期间物理暂停（pause_physics_during_inference）",
}
VERSIONS = {
    "评测集": "kosmo BMK 3 任务 × 5 布局（kosmo/layouts.py），G2 版 genie_sim 任务 g2op_manip_kosmo_*_l0–l4",
    "判定卡": "specs/tasks/K01–K03，绑定 configs/kosmo_g2/manifest.json",
    "仿真平台": "genie_sim a3995e9（geniesim4 镜像：Isaac Sim 6.2 + ROS2 Jazzy），物理 60 Hz、控制 30 Hz",
    "资产": "kosmo_20261122_150152_appliances 场景 + genie_sim_assets（ModelScope dfa5864）",
    "推理硬件": "P110：8 × RTX PRO 6000 96 GB，规划器经本机桥调 Claude Code（claude -p）",
    "复现": "Mac 上：bash tools/kosmo/p110_a2a_launch.sh '<截止>' '<任务过滤>'；跑完看门狗自动汇总、剪视频、出两份报告",
}
CHAIN = [
    ("genie_sim 任务", "g2op_manip_kosmo_* ，Isaac Sim 6.2，物理 60 Hz / 控制 30 Hz"),
    ("判定钩子", "BmkJudgeHook：20 Hz 读状态，按判定卡在线判定、存档、录像、墙钟截止"),
    ("Agent2Act", "genie_sim 自带，motion 模式，末端位姿 + 夹爪"),
    ("本机桥", "claude_messages_bridge.py，端口 18996，记每次调用"),
    ("claude -p", "Opus 5.5，P110 本机登录"),
]
BATCH = [
    ("p110_a2a_launch.sh", "Mac：同步工作站代码（记代码版本）、任务、genie_sim 改动到 P110，起批跑和看门狗"),
    ("p110_a2a_batch.sh", "选卡、限并行、按截止时间分墙钟，记批跑配置"),
    ("p110_a2a_episode.sh", "每回合一个 ctr 容器：起 Agent2Act + 仿真"),
    ("看门狗", "p110_a2a_watchdog.py：额度暂停 / 存档续跑；全部结束或到截止后自动收尾"),
    ("收尾", "a2a_report_data.py 重判 → 剪评测视频 → make_reports.sh 出两份报告"),
]
P110_ENV = [
    "P110（maxflow-p6000-bm-001）8 × RTX PRO 6000 96 GB；卡 1/4/5 跑别人的训练，只用 0/2/3/6/7（P110_GPUS 可改）；数据放 /mnt/data。",
    "没有 docker：镜像 yonhdee/genie_sim:geniesim4 解成目录 /mnt/data/yelin/geniesim4/rootfs，每回合 ctr run --rootfs … --runc-binary nvidia-container-runtime，主机网络。",
    "ctr 要 --rlimit-nofile 65535（否则 Vulkan 起不来），一律经镜像的 geniesim-entrypoint 执行（否则缺 rclpy）。",
    "genie_sim 克隆同一提交 a3995e9，每次批跑同步工作站本地改动；每张卡第一次启动 Isaac 编译着色器约 160 s。",
    "P110 → Mac 只有约 7 KB/s：规划器在 P110 本机调 claude -p，视频在 P110 上剪短后再传。",
]


# 移动版 G2（g2crsb90d，Agent2Act 加了底盘控制，见 docs/agent2act_base_control.md）：manifest 是 configs/kosmo_g2m/* 时用
if "kosmo_g2m" in _os_m.environ.get("MANIFEST", "") or _os_m.environ.get("A2A_ROBOT", "").lower() == "g2m":
    ROBOT_SHORT = "G2 移动版"
    COVER = {**COVER,
             "被测方": "Claude Opus 5.5（规划）+ genie_sim 自带 Agent2Act（motion 模式，末端位姿动作；加了底盘控制 base_move，控手臂、腰和底盘）",
             "接入条件": "动作档：末端位姿 + 夹爪 + 底盘平移 / 转向；观测：头部 / 两腕 RGB + 深度；不给真值",
             "本体": "智元 G2 移动版（genie_sim g2crsb90d：crsB 底盘 + 90d 夹爪），开局站在过道，要自己走到操作位"}
    VERSIONS = {**VERSIONS,
                "评测集": "kosmo BMK × 5 布局，移动版 G2 genie_sim 任务 g2m_manip_kosmo_*_l0–l4（微波炉在水吧台、柜体固定）",
                "判定卡": "specs/tasks/K01–K03，绑定 configs/kosmo_g2m/*.json",
                "资产": "kosmo_5_tea_room_20261125_1 茶水间美化版（FP32 3DGS 背景 + 电器材质 / 灯光层）+ genie_sim_assets；渲染档位 rt2（bmk/render_profiles.py）",
                "复现": "Mac 上：MANIFEST=configs/kosmo_g2m/<任务>.json A2A_CONFIG=g2crsb90d_opus55.json bash tools/kosmo/p110_a2a_launch.sh '<截止>' '<任务过滤>'"}
    CHAIN = [("genie_sim 任务", "g2m_manip_kosmo_* ，G2_crsB_90d + free_base，Isaac Sim 6.2，物理 60 Hz / 控制 30 Hz")] + CHAIN[1:2] + \
            [("Agent2Act", "genie_sim 自带，motion 模式，末端位姿 + 夹爪 + 底盘（base_move 补丁，fe689d0）")] + CHAIN[3:]


# G1 版（tools/g1/a2a/：Opus 5.5 + Agent2Act 经 G1 桥控制 Unitree G1，固定基座）：A2A_ROBOT=g1 时用下面这些
import os as _os
if _os.environ.get("A2A_ROBOT", "").lower() == "g1":
    ROBOT_SHORT = "G1"
    COVER = {
        "被测方": "Claude Opus 5.5（规划）+ genie_sim 自带 Agent2Act（motion 模式，末端位姿动作，控双臂、腰转、夹爪），经 G1 桥接入",
        "模型类型": "大模型 Agent（LLM 规划 + 运动执行）",
        "赛道": "零样本：没有任何任务示范或微调",
        "接入条件": "动作档：骨盆系末端位姿 + 夹爪（Agent2Act 用 G1 URDF 解 IK）；观测：头部 RGB-D + 两腕 RGB，每帧带相机标定；不给真值",
        "本体": "Unitree G1 29 自由度 + Dex1 夹爪，固定基座（骨盆焊在地上，腿不动）",
        "站位": "BMK2 参考解操作位（离门面 0.55–0.60 m），不含走到微波炉前；layout 原站位固定基座够不着",
        "评测模式": "同步步进：推理期间物理暂停（G1 运行器 tools/g1/run_episode.py）",
    }
    VERSIONS = {
        "评测集": "kosmo K01 开微波炉 × 5 布局（kosmo/layouts.py，tasks/open_microwave/L0–L4.usda），每布局多回合",
        "判定卡": "specs/tasks/K01.yaml，绑定 configs/kosmo_g1/a2a_manifest.json（python -m bmk.kosmo_layout bindings）",
        "仿真平台": "G1 运行器 tools/g1/run_episode.py（geniesim4 镜像 Isaac Sim 6.2），物理 120 Hz、控制 30 Hz，BMK6 规范物理设置",
        "Agent2Act": "genie_sim a3995e9 source/agent2act，未改代码；配置 configs/agent2act/g1_dex1_opus55.json、G1 URDF g1_dex1_fixed.urdf（由 Dex1 USD 生成，FK 与仿真一致）",
        "推理硬件": "P110：8 × RTX PRO 6000 96 GB，规划器经本机桥调 Claude Code（claude -p）",
        "复现": "BMK_SITE=<机器> ROBOT=g1 MANIFEST=configs/kosmo_g1/a2a_manifest.json bash tools/bmk.sh run '<截止>' open_microwave（跑完自动出报告）",
    }
    CHAIN = [
        ("G1 运行器", "tools/g1/run_episode.py：kosmo 任务场景 + Dex1 G1 固定基座，g1-bmk/0.1 websocket 协议"),
        ("判定钩子", "BmkJudgeHook：在线判定 K01，写 result.json / states.jsonl"),
        ("G1 桥", "tools/g1/a2a/g1_a2a_bridge.py：g1-bmk/0.1 ↔ CoRobot（关节、夹爪、FK 末端位姿、图像 + 每帧标定）"),
        ("Agent2Act", "genie_sim 自带，motion 模式，urdf_joint 编译器用 G1 URDF 解 IK（双臂 + 腰转）"),
        ("本机桥", "claude_messages_bridge.py，端口 18996，记每次调用"),
        ("claude -p", "Opus 5.5，P110 本机登录"),
    ]
    BATCH = [
        ("tools/bmk.sh run / join", "起一批 / 别的机器加入同一批（12-09 起 G1 和 G2 同一个入口）"),
        ("p110_a2a_batch.sh", "回合队列、GPU 槽、G1 端口对、每回合墙钟上限、基础设施失败重排、跑完自动跟进和出报告"),
        ("tools/g1/a2a/batch_episode.sh → episode.sh", "每回合：起 Agent2FootAct + G1 桥 + G1 运行器，录像转 mp4"),
        ("收尾", "bmk_report.py：a2a_report_data.py 重判 → g1_clips.py 全长视频 → make_reports.sh 出两份报告"),
    ]
    _m = _os.environ.get("A2A_MODEL", "claude-opus-5-5")
    if _m.startswith("gemini"):     # G1 + Gemini（2026-11-26 起实验不用 Claude Code token）：规划器经 P110 本机 Vertex 代理
        COVER["被测方"] = (f"Google {_m}（Vertex AI，规划）+ genie_sim 自带 Agent2Act（motion 模式，末端位姿动作，控双臂、腰转、夹爪），"
                         "经 G1 桥接入")
        VERSIONS["Agent2Act"] = VERSIONS["Agent2Act"].replace("g1_dex1_opus55.json", _os.environ.get("A2A_CFG", "g1_dex1_gemini_argon.json"))
        VERSIONS["推理硬件"] = f"P110：8 × RTX PRO 6000 96 GB，规划器经本机代理 tools/gemini_vertex_proxy.py 调 Vertex AI {_m}（location global）"
        VERSIONS["复现"] = ("A2A_CONFIG=" + _os.environ.get("A2A_CFG", "g1_dex1_gemini_argon.json") + " " + "BMK_SITE=<机器> ROBOT=g1 MANIFEST=configs/kosmo_g1/a2a_manifest.json bash tools/bmk.sh run '<截止>' open_microwave（跑完自动出报告）")
        CHAIN = CHAIN[:-2] + [("Vertex 代理", "tools/gemini_vertex_proxy.py，P110 本机 18990，gcloud ADC 换 token，记每次调用（gemini_calls.jsonl）"),
                              ("Vertex AI", f"{_m}，location global，项目取凭据的 quota_project_id")]


# 12-04：本轮数据是 generative-sim-bmk 评测包或 A 技能轨时，上面的固定说明换成按数据算的（meta_dynamic.py），
# 别的评测包 / 别人的机器上自动出报告也不会写错。数据目录由 bmk_report.py 经 BMK_REPORT_DATA 传入
EYEBROW = "商超具身 BMK · kosmo 家电店"
SUITE_SHORT = "kosmo"
try:
    import meta_dynamic as _md
    _ov = _md.overrides(_os_m.environ.get("BMK_REPORT_DATA"))
    if _ov:
        globals().update(_ov)
except Exception as _e:          # 说明生成失败不能拖垮报告：退回固定说明
    print(f"[meta_static] 按数据生成说明失败，用固定说明：{_e!r}")
