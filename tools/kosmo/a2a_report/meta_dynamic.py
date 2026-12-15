"""报告的固定说明（封面、版本、链路、运行环境）按本轮数据自动生成（12-04）。

meta_static.py 是给 kosmo 茶水间手写的说明（“换被测方、换本体、换机器时改这里”），别的评测包 / 别人的机器上自动出报告时
没人去改，封面就会写错（测的是 A 技能轨、移动底盘，封面却写 motion 模式、底盘固定、P110）。这里在本轮数据是
generative-sim-bmk 评测包或 A 技能轨时，从 episodes.jsonl / summary.json / 站点环境算出这些说明，覆盖 meta_static 的值；
kosmo 茶水间的老数据不受影响（返回 None）。

数据目录由 bmk_report.py 通过环境变量 BMK_REPORT_DATA 传给 make_reports.sh 下的各脚本。
"""
import json
import os
import re
import socket
import subprocess
from collections import Counter
from pathlib import Path

PLATFORM_ZH = {
    "g2_crsb_90d": ("G2 移动版", "智元 G2 移动版（genie_sim g2crsb90d：crsB 全向底盘 + 90d 夹爪）"),
    "g2_omnipicker": ("G2", "智元 G2 + OmniPicker 夹爪，底盘固定"),
    "r1pro_gripper": ("R1 Pro", "星海图 R1 Pro：全向底盘 + 4 关节躯干 + 双 7 自由度臂，原装两指夹爪"),
    "r1pro_wuji": ("R1 Pro", "星海图 R1 Pro：全向底盘 + 4 关节躯干 + 双 7 自由度臂，Wuji 灵巧手"),
    "g1_dex1": ("G1", "Unitree G1 29 自由度 + Dex1 夹爪"),
}


DUT_A = "被测模型（规划）+ Agent2Act（genie_sim 自带）· A 技能轨：只能调用原子技能"
OBS_A = "头部 / 两腕 RGB-D、底盘地图位姿；不给物体真值"


def _episodes(d):
    p = Path(d) / "episodes.jsonl"
    return [json.loads(l) for l in open(p, encoding="utf-8") if l.strip()] if p.exists() else []


def _pkg_platform(valid):
    """评测包自带运行器的仿真设置：从回合记录里取物理 / 控制频率，别写死 60 / 30 Hz"""
    ph = sorted({e.get("physics_hz") for e in valid if e.get("physics_hz")})
    ch = sorted({e.get("control_hz") for e in valid if e.get("control_hz")})
    f = lambda xs: "、".join(f"{x:g}" for x in xs) or "—"
    return f"Isaac Sim 6.2（评测包自带运行器，不经 genie_sim），物理 {f(ph)} Hz、控制 {f(ch)} Hz"


def _hz(valid, key, default):
    """回合记录里的频率（R1 Pro 运行器物理 120 Hz，不是 genie_sim 的 60）；没记录时用默认值"""
    return "、".join(f"{x:g}" for x in sorted({e.get(key) for e in valid if e.get(key)})) or str(default)


def _gpu():
    try:
        out = subprocess.run(["nvidia-smi", "--query-gpu=name", "--format=csv,noheader"], capture_output=True,
                             text=True, timeout=10).stdout.split("\n")
        names = Counter(x.strip() for x in out if x.strip())
        return "、".join(f"{n} × {k}" for k, n in names.items()) or None
    except Exception:
        return None


def overrides(data_dir):
    if not data_dir:
        return None
    eps = _episodes(data_dir)
    valid = [e for e in eps if e.get("valid")]
    generated = any(e.get("task_name_zh") or e.get("project") for e in valid)
    track_a = any(str(e.get("track") or "").startswith("A") for e in valid)
    if not (generated or track_a):
        return None
    if not generated:
        # kosmo 茶水间的 A 轨数据：评测集 / 本体 / 资产 / 环境沿用 meta_static 的固定说明，只换被测方和接入条件
        import meta_static as _ms
        cover = dict(_ms.COVER)
        cover["被测方"] = DUT_A
        cover.pop("接入条件", None)
        cover["观测与真值"] = OBS_A
        return {"COVER": cover, "EYEBROW": "商超具身 BMK · kosmo 家电店 · A 技能轨", "SUITE_SHORT": "kosmo"}
    try:
        summ = json.load(open(Path(data_dir) / "summary.json", encoding="utf-8"))
    except Exception:
        summ = {}
    run = summ.get("run") or {}
    plat = Counter(e.get("platform") for e in valid if e.get("platform")).most_common(1)
    plat = plat[0][0] if plat else None
    robot_short, robot_long = PLATFORM_ZH.get(plat, (plat or "G2", plat or "—"))
    projects = sorted({e.get("project") for e in valid if e.get("project")})
    scenes = sorted({e.get("scene_bg") for e in valid if e.get("scene_bg")})
    tasks = sorted({e.get("spec") for e in valid})
    lay = Counter(e.get("spec") for e in valid)
    cfgs = sorted({(c or {}).get("a2a_config") for c in (run.get("configs") or {}).values() if (c or {}).get("a2a_config")})
    site = os.environ.get("SITE_NAME") or socket.gethostname()
    runner = os.environ.get("RUNNER") or "—"
    gpu = _gpu()
    store = any("sandbox/store" in (s or "") for s in scenes)
    g1 = str(plat or "").startswith("g1")      # 12-09 G1 并进统一流程：Agent2FootAct 桥 + GEAR-SONIC，不经 genie_sim

    if g1 and track_a:     # 12-09：G1 也跑 A 轨（g2_agent 的技能经 tools/g1/a2a/g1_skill_serve.py 接到 Agent2FootAct）
        dut = "被测模型（规划）+ Agent2FootAct（G1 版 Agent2Act + 桥）· A 技能轨：模型调原子技能和导航技能（同 G2 的技能代码，G1 参数），GEAR-SONIC 全身控制执行"
        access = "头部 D435i RGB-D、两腕相机、本体关节和底盘定位；不给物体真值"
    elif g1:
        dut = "被测模型（规划）+ Agent2FootAct（G1 版 Agent2Act + 桥）· motion 模式：模型给手的位姿、夹爪和行走目标，GEAR-SONIC 全身控制执行"
        access = "头部 D435i RGB-D、两腕相机、本体关节和底盘里程计；不给物体真值"
    elif track_a:
        dut, access = DUT_A, OBS_A
    else:
        dut = "被测模型（规划）+ Agent2Act（genie_sim 自带）· motion 模式：模型直接给末端位姿"
        access = "头部 / 两腕 RGB-D；不给物体真值"
    # 评测包自带运行器跑的批次：没有模型也没有 Agent2Act，被测方就是回合自己写的那一套（12-14）
    # 正向识别（回合写明 runner=package 或 planner_stack 是评测包运行器），不按「没解析出模型名」反推（12-14 复查）
    _pkg = [e for e in valid if e.get("runner") == "package"
            or str(e.get("planner_stack") or "").startswith(("评测包自带运行器", "package runner"))]
    stacks = sorted({e.get("planner_stack") for e in _pkg if e.get("planner_stack")})
    pkg_runner = bool(valid) and len(_pkg) == len(valid)
    if pkg_runner:
        dut = "、".join(stacks)
        access = "按回合运行器给的观测（这批不经 Agent2Act）"
    # 12-08 用户：被测方只交代模型、Agent、技能轨；“接入条件”只留观测和是否给真值（同榜单比较的前提，见 docs/five_layer_report.md）
    cover = {
        "被测方": dut,
        "赛道": "零样本：没有任何任务示范或微调",
        "观测与真值": access,
        "本体": robot_long,
        "评测模式": "同步步进：推理期间物理暂停（pause_physics_during_inference）；判定时限按控制步计",
    }
    if g1:
        cover["评测模式"] = "同步步进：仿真等规划器给出动作再走（tools/g1/run_episode.py）；判定时限按控制步计（25 Hz）"
        cover["运控"] = "GEAR-SONIC 全身控制（子模块 unitree_g1_loco），浮动底座行走；Dex1 两指夹爪"
    per = sorted(set(lay.values()))
    versions = {
        "评测集": (f"generative-sim-bmk 评测包 {len(projects)} 个项目（{'、'.join(projects[:6])}{' 等' if len(projects) > 6 else ''}），"
                 f"{len(tasks)} 个任务，每任务 {'/'.join(map(str, per))} 个回合") if projects else f"{len(tasks)} 个任务",
        "判定卡": "评测包自带（configs/bmkgen/<包>/cards/*.yaml），按在线判定钩子同一口径离线重判"
                + ("；A 轨时限按 BMK_T_MAX_SCALE 放宽（bmk/tmax.py）" if track_a else ""),
        "场景": "、".join(re.sub(r"^.*background/", "", s) for s in scenes[:4]) + (" 等" if len(scenes) > 4 else "") if scenes else "—",
        "仿真平台": (_pkg_platform(valid) if pkg_runner else
                 "Isaac Sim 6.2（geniesim4 镜像，G1 运行器 tools/g1/run_episode.py，不经 genie_sim），物理 200 Hz、控制 25 Hz" if g1 else
                 f"genie_sim（geniesim4 镜像：Isaac Sim 6.2 + ROS2 Jazzy），物理 {_hz(valid, 'physics_hz', 60)} Hz、控制 {_hz(valid, 'control_hz', 30)} Hz"),
        "Agent2Act 配置": "、".join(cfgs) or "—",
        "推理硬件": f"站点 {site}（运行方式 {runner}）" + (f"：{gpu}" if gpu else ""),
        "复现": "BMK_SITE=<机器> bash tools/bmk.sh install-bmk <评测包>；MANIFEST=… [TRACK=A] bash tools/bmk.sh run '<截止>' '<过滤>'；"
              "跑完批处理自动出这两份报告（tools/bmk.sh report 可重出）",
    }
    if pkg_runner:
        chain = [("回合运行器", "、".join(stacks) + "：直接开评测包的任务 USD，" + _pkg_platform(valid)),
                 ("判定", "评测包的判定卡（bmk.judge.AtomJudge），按同一口径离线重判"),
                 ("规划模型", "无：这批不经 Agent2Act")]
    chain = chain if pkg_runner else [
        ("genie_sim 任务", "评测包装进 genie_sim 的 bmkgen_* 任务，Isaac Sim 6.2，物理 60 Hz / 控制 30 Hz"),
        ("判定钩子", "BmkJudgeHook：按评测包判定卡在线判定、存档、录像、墙钟截止"),
        ("Agent2Act", "genie_sim 自带" + ("，A 技能轨服务（原子技能 + 导航技能）" if track_a else "，motion 模式")),
        ("规划模型", "、".join(sorted({(e.get("planner") or {}).get("model") or "—" for e in valid}))),
    ]
    if g1:
        chain = [
            ("G1 运行器", "tools/g1/run_episode.py：直接开评测包的任务 USD，Isaac Sim 6.2，物理 200 Hz / 控制 25 Hz，GEAR-SONIC 行走 + Dex1"),
            ("判定钩子", "BmkJudgeHook（和 G2 同一个）：按评测包判定卡在线判定、录像、墙钟截止；G1 不存档（隔离做不了）"),
            ("Agent2FootAct", "G1 版 Agent2Act + 桥（third_party/Agent2FootAct，提交记在 tools/g1/a2a/AGENT2FOOTACT_COMMIT），"
                              + ("A 技能轨服务（g2_agent 的原子技能 + 导航技能，SKILL_ROBOT=g1_dex1）" if track_a else "motion 模式")),
            ("规划模型", "、".join(sorted({(e.get("planner") or {}).get("model") or "—" for e in valid}))),
        ]
    batch = [
        ("tools/bmk.sh run / join", "起一批 / 其他机器加入同一批（共享数据目录时从同一个回合队列取活）"),
        ("p110_a2a_batch.sh", "选卡、按 GPU 槽并行、每回合墙钟上限、基础设施失败自动重排、全部跑完自动出报告"),
        (("tools/g1/a2a/batch_episode.sh", "每回合（G1）：按清单条目起 Agent2FootAct + 桥 + G1 运行器（tools/g1/a2a/episode.sh）") if g1 else
         ("p110_a2a_episode.sh", "每回合：起 Agent2Act（A 轨技能服务）+ 仿真；启动卡死看门、超时兜底杀进程组")),
        ("收尾", "a2a_report_data.py 重判 → 剪评测视频 → make_reports.sh 出五层报告和仿真链路报告"),
    ]
    env = [f"站点 {site}，运行方式 {runner}" + (f"，GPU：{gpu}" if gpu else "") + "。",
           f"本轮批次：{'、'.join(run.get('runs') or []) or '—'}；评测代码 {run.get('code_version') or '—'}。"]
    return {
        "ROBOT_SHORT": robot_short, "COVER": cover, "VERSIONS": versions, "CHAIN": chain, "BATCH": batch, "P110_ENV": env,
        "SUITE_SHORT": "商超 BMK" if store else "BMK",
        "EYEBROW": ("商超具身 BMK · " if store else "具身 BMK · ") + ("宇树 G1 · " + ("A 技能轨" if track_a else "motion 模式") if g1 else "A 技能轨" if track_a else "motion 模式"),
    }
