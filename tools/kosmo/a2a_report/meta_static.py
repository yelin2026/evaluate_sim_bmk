"""报告里不来自回合数据的部分：封面、版本、链路测试。build_meta() 再按汇总数据补五层卡片和结论。"""
COVER = {
    "被测方": "Claude Opus 5.5（规划）+ genie_sim 自带 Agent2Act（motion 模式，末端位姿动作，只控手臂和腰）",
    "模型类型": "大模型 Agent（LLM 规划 + 运动执行）",
    "赛道": "零样本：没有任何任务示范或微调",
    "接入条件": "动作档：base_link 系末端位姿 + 夹爪；观测：头部 / 两腕 RGB + 深度；不给真值",
    "本体": "智元 G2 + OmniPicker 夹爪，底盘固定（genie_sim g2op 配置）",
    "评测模式": "同步步进：推理期间物理暂停（pause_physics_during_inference）",
    "评测时间": "2026-11-24 22:11 – 2026-11-25 07:55（含两段额度暂停）",
    "规划器设置": "推理强度 low（high 时 15 个并行一小时用掉 Claude Code 额度一半，用户定降强度）",
}
VERSIONS = {
    "评测集": "kosmo BMK 3 任务 × 5 布局（kosmo/layouts.py，物体摆放定稿），G2 版 15 个 genie_sim 任务 g2op_manip_kosmo_*_l0–l4",
    "判定卡": "specs/tasks/K01–K03（BMK4），绑定 configs/kosmo_g2/manifest.json；保温壶目标面按 G2 改为岛台 / 水台右侧",
    "评测代码": "maxinsights_sim_self main（本轮相关提交 440723b … 2ab7885）",
    "仿真平台": "genie_sim a3995e9（geniesim4 镜像：Isaac Sim 6.2 + ROS2 Jazzy），物理 60 Hz、控制 30 Hz",
    "资产": "kosmo_20261122_150152_appliances 场景 + genie_sim_assets（ModelScope dfa5864）",
    "推理硬件": "P110：8 × RTX PRO 6000 96 GB（用卡 0/2/3/6/7），规划器经本机桥调 Claude Code（claude -p）",
    "复现": "Mac 上：bash tools/kosmo/p110_a2a_launch.sh '<截止>' '<任务过滤>'；判定：tools/kosmo/a2a_report_data.py；视频：tools/kosmo/p110_clips.py",
}
P110_ENV = [
    "P110（maxflow-p6000-bm-001）8 × RTX PRO 6000 96 GB，卡 1/4/5 跑别人的训练，只用 0/2/3/6/7；数据放 /mnt/data，正本始终在 GPU 工作站。",
    "没有 docker，且 glibc 2.32 装不了 Isaac Sim 6.2 的 pip 包：自写 pull_image_rootfs.py 从 Docker Hub 拉 yonhdee/genie_sim:geniesim4（51 层、15.4 GB，约 10 分钟），解成 31 GB 目录。",
    "每回合一个容器：ctr run --rootfs … --runc-binary nvidia-container-runtime，NVIDIA_VISIBLE_DEVICES 指定卡、主机网络。",
    "坑：ctr --gpus 要 CDI 描述 → 改用 nvidia-container-runtime legacy 注入；文件描述符上限 1024 让 Vulkan 起不来 → --rlimit-nofile 65535；直接执行缺 rclpy → 一律经镜像的 geniesim-entrypoint。",
    "genie_sim 克隆同一提交 a3995e9，每次运行同步工作站本地改动；G2 资产从 ModelScope 下载（4.6 GB），kosmo 场景等 0.9 GB 经 Mac 中转。",
    "每张卡第一次启动 Isaac 编译着色器约 160 s；从开始配置（20:54）到 P110 上跑通开微波炉预览（21:26）约 1.5 小时。（本段由「Isaac Sim 仿真场景搭建」窗口提供）",
]
PIPELINE = [
    ("链路组成", [
        "genie_sim 任务（15 个 g2op_manip_kosmo_*）→ 判定钩子（BmkJudgeHook，20 Hz 读状态，按 K01–K03 在线判定、存档、录像）→ Agent2Act（genie_sim 自带，motion 模式）→ 本机桥 → claude -p（Opus 5.5）。",
        "P110 上批跑：p110_a2a_launch.sh（Mac 同步工作站代码）→ p110_a2a_batch.sh（选卡、限并行、分墙钟）→ p110_a2a_episode.sh（容器里起 Agent2Act 和仿真）；看门狗 p110_a2a_watchdog.py 管额度暂停 / 续跑。",
        "离线：a2a_report_data.py 按判定卡重判每回合（被打断续跑的回合把两段状态按存档点拼起来），p110_clips.py 出带判定面板的评测视频。",
    ]),
    ("接入 genie_sim 时修的问题", [
        "kosmo 资产的刚体在 <物体>/Model/Links/* 下、根是不动的 Xform：判定钩子原来读根的位姿（倾倒判不出）、按根找铰接（门角读不到）——已改为读根下第一个刚体 / 铰接根。",
        "回合开始时给铰接物体加接触报告会让物理视图失效、回合第 0 帧终止：外壳里预先写好 API，钩子见到已有就跳过。",
        "契约 id 与 prim 名不同会被重复跟踪，搬动时别名被判碰倒；保温壶 +Z 朝上、genie 饮料 / 购物车 +Y 朝上，都要在契约里标（购物车漏标时 K03 把没动的车判成倾倒 88°，本轮出报告前修正并重判）。",
        "G2 底盘固定：按离线可达图（genie_sim HardIK）重算 15 个站位；装饮料 L3/L4（岛台 1.18 m）右手只够得着 2 瓶，是本体限制。",
    ]),
    ("批跑中遇到的问题", [
        "ctr 继承 stdin，把回合清单余下的行读走，第一次只起了 1 个回合：改为 stdin 指向 /dev/null。",
        "genie_sim 各段检查器的 StepOut 之和（保温壶 100 s、装饮料 210 s）短于判定卡时限，会提前结束回合：放大 2 倍。",
        "外面 timeout 硬杀的回合没有录像、frames.json 和判定记录：加 BMK_WALL_DEADLINE，到点让 StepOut 判超时、回合正常结束（实测录像齐全）。",
        "P110 → Mac 只有 6.7 KB/s：Opus 请求不能经 Mac 转发（改为 P110 本机调 claude -p），视频在 P110 上剪成 100–200 KB 的片段再传回。",
        "额度：推理强度 high、15 个并行时一小时用掉 Claude Code 额度一半；降为 low、3 个并行后仍在 22:28 用完。看门狗暂停、存档，02:04 恢复后续跑 L0、跑 L1 / L2（6 个并行），03:19 再次用完、到 07:00 才恢复；看门狗起新调度时一次子进程调用卡住 10 分钟，并且没把新 run 记进汇总（早上手工补汇总）。07:13 起把没跑过的 7 个回合各跑约 40 分钟。",
    ]),
    ("P110 环境（Isaac Sim 仿真场景搭建窗口）", P110_ENV),
]
