"""报告里不随每轮评测变化的说明：被测方 / 本体 / 平台的固定描述、链路组成、P110 环境。
随每轮变化的（评测时间、推理强度、代码版本、回合数、结论……）一律由 build_meta.py 从数据算，不写在这里。
换被测方、换本体、换机器时改这里。"""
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
