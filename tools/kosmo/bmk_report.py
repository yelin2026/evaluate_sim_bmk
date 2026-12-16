"""一轮评测 → 报告（任何站点；在镜像的 python3.12 里跑，由 tools/bmk.sh report 经 site_py 调）：
  汇总（a2a_report_data.py）→ 每个有录像的回合出全长评测视频（eval_video.py）→ 选片剪片（pick_clips.py）
  →（可选）诊断层 D2 / D3（diag_d2d3_build.sh）→ 五层测评报告 + 仿真链路报告（make_reports.sh）。
和看门狗 p110_a2a_watchdog.py 收尾那段做的一样，只是路径都是真实路径，不依赖 P110 的容器挂载。

  python3.12 bmk_report.py <报告数据目录> <run 输出目录>... [--diag <诊断批次目录>...] [--isolation <隔离批次目录>... --followup-plan <plan.json>]
                           [--no-video] [--font <ttc>] [--title-suffix 文字]
诊断跟进（链式跑完自动起的批次，tools/kosmo/diag_followup.sh）由 tools/bmk.sh report 自动带上 --diag / --isolation。
"""
import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

CODE = Path(__file__).resolve().parents[2]
ap = argparse.ArgumentParser()
ap.add_argument("data")
ap.add_argument("runs", nargs="+")
ap.add_argument("--diag", nargs="*", default=[], help="诊断层批次目录（p110_diag_bench.sh / bmk.sh diag 跑的）：出 diag_d2d3.json，报告 7.7 节用")
ap.add_argument("--isolation", nargs="*", default=[], help="子任务隔离批次目录（diag_followup.sh 起的）：出 isolation.json，报告 Subtask 页用")
ap.add_argument("--followup-plan", default="", help="诊断跟进的 plan.json（隔离回合 → 检查点的对应、没跑的原因）")
ap.add_argument("--robust", nargs="*", default=[], help="扰动集 / 难例集批次目录（diag_followup.sh 起的）：出 robustness.json")
ap.add_argument("--robust-plan", default="", help="扰动 / 难例规划 robust_plan.json（tools/kosmo/robust_followup.py plan 写）")
ap.add_argument("--lang", nargs="*", default=[], help="语言变体批次目录（diag_followup.sh 起的）：出 instruction.json")
ap.add_argument("--lang-plan", default="", help="语言变体规划 lang_plan.json（tools/kosmo/lang_followup.py plan 写）")
# C 轨：bmk.sh report 从 followups.json 取，手动出报告的批次（评测包、补跑的老批次）从这里给（12-14）
ap.add_argument("--ctrack-bank", default="", help="C 轨题库目录（bmk.offline_qa.generate --out）")
ap.add_argument("--ctrack-run", default="", help="C 轨作答目录（bmk.offline_qa.run 输出的那一个）")
ap.add_argument("--no-video", action="store_true")
ap.add_argument("--video-jobs", type=int, default=int(os.environ.get("BMK_REPORT_VIDEO_JOBS") or 0),
                help="同时剪几个评测视频（缺省 min(8, CPU 数 / 4)）；12-04：原来一个接一个剪，56 个回合要 1 小时")
ap.add_argument("--font", default=os.environ.get("BMK_FONT", ""))
ap.add_argument("--title-suffix", default="Agent2Act")
a = ap.parse_args()
D = Path(a.data).resolve()
(D / "clips").mkdir(parents=True, exist_ok=True)
os.environ["BMK_REPORT_DATA"] = str(D)      # meta_static / meta_dynamic 按本轮数据生成封面等说明
MANIFEST = os.environ.get("MANIFEST", "configs/kosmo_g2m/open_microwave.json,configs/kosmo_g2m/move_orange.json,configs/kosmo_g2m/cart_drinks.json")
os.environ["MANIFEST"] = MANIFEST
MAN = {m["task"]: m for f in MANIFEST.split(",") for m in json.load(open(CODE / f))}
PY = sys.executable
_lib = Path(os.environ.get("SIM_ROOT") or os.environ.get("SIM") or "/nonexistent") / "rootfs/usr/lib/x86_64-linux-gnu"
if (_lib / "pulseaudio").is_dir():      # 开发机：镜像里的 ffmpeg 只能靠 LD_LIBRARY_PATH 找到这几个库（剪片、拼视频都要）
    os.environ["LD_LIBRARY_PATH"] = ":".join([str(_lib / k) for k in ("pulseaudio", "blas", "lapack")] +
                                             [x for x in [os.environ.get("LD_LIBRARY_PATH")] if x])


def run(cmd, **kw):
    print("[report] " + " ".join(str(c) for c in cmd)[:300], flush=True)
    r = subprocess.run([str(c) for c in cmd], text=True, capture_output=True, **kw)
    tail = (r.stdout.strip().splitlines() or [""])[-1][:400]
    print(f"[report]   → 退出码 {r.returncode} {tail}" + (f" 错误：{r.stderr[-400:]}" if r.returncode else ""), flush=True)
    return r


# 1) 汇总
FATAL = []      # 汇总 / 出报告失败 = 这份报告没出成，退出码非 0（批处理自动出报告时据此报失败，不误报“已出”）
if run([PY, CODE / "tools/kosmo/a2a_report_data.py", D] + a.runs).returncode:
    FATAL.append("汇总（a2a_report_data.py）")

if a.ctrack_bank:      # 题库 + 作答 → <数据目录>/ctrack.json（C 轨页、一屏摘要、诊断结论的事实都读它）
    if run([PY, CODE / "tools/kosmo/ctrack_summary.py", a.ctrack_bank, a.ctrack_run, D]).returncode:
        print("[report] C 轨汇总失败（报告照出）", flush=True)

# 宇树 G1 的批次（12-09 并进统一流程；回合目录里有 episode.json，robot g1_*）：报告的固定说明 / 雷达标题按 G1
# （meta_static.py 读 A2A_ROBOT / A2A_CFG / A2A_MODEL），没设时从回合和批跑配置补上
for rd in a.runs:
    _g1 = [p for p in Path(rd).glob("*/episode.json")
           if str(json.loads(p.read_text()).get("robot", "")).startswith("g1")]
    if _g1 and not os.environ.get("A2A_ROBOT"):
        _e = json.loads(_g1[0].read_text())
        os.environ["A2A_ROBOT"] = "g1"
        os.environ.setdefault("A2A_CFG", _e.get("a2a_config") or "g1_dex1_gemini_argon.json")
        os.environ.setdefault("A2A_MODEL", (_e.get("planner") or {}).get("model") or "gemini-4-argon")
        print(f"[report] G1 批次：A2A_ROBOT=g1，{os.environ['A2A_CFG']}，{os.environ['A2A_MODEL']}", flush=True)
        break

# 2) 全长评测视频：每个任务取最后一段有录像的回合
if not a.no_video:
    eps = {}
    for rd in a.runs:
        for ep in Path(rd).iterdir():
            if ep.is_dir() and ep.name in MAN:
                eps.setdefault(ep.name, []).append(ep)
    jobs, n_cached, n_g1 = [], 0, 0
    for task, lst in sorted(eps.items()):
        ep = sorted(lst, key=lambda p: p.stat().st_mtime)[-1]
        if (ep / "episode.json").exists() and str(json.loads((ep / "episode.json").read_text()).get("robot", "")).startswith("g1"):
            n_g1 += 1          # G1 回合（tools/g1/a2a/episode.sh 录 video/{third,head}.mp4）：下面用 g1_clips.py 出全长视频
            continue
        hooks = sorted(ep.glob("hook/*/frames.json"))
        # P110（ctr）录像在 <回合>/video/<录制>/；host 方式（mm-dev4）在 <回合>/geniesim/<场景>/<任务>/<录制>/video/。
        # 原来只认前一种，mm-dev4 的批次全都报“没有录像”（2026-11-30）
        vids = sorted(list(ep.glob("video/*/head.webm")) + list(ep.glob("geniesim/*/*/*/video/head.webm")),
                      key=lambda p: p.stat().st_mtime)
        if not hooks or not vids:
            print(f"[report] {task}：没有录像，不剪")
            continue
        m = MAN[task]
        out_v = D / "clips" / f"{task}_full.mp4"
        # 缓存（12-08）：录像、帧记录、判定卡都没变，就沿用上次出的视频。诊断跟进跑完后的自动重出原来
        # 把 140 个回合的全长视频全部重渲染一遍，单份报告要 1 小时以上；VIDEO_REBUILD=1 强制重出
        srcs = [hooks[-1], vids[-1], CODE / m["spec"]]   # 不比代码文件：检出 / 同步会刷新它的修改时间；改了出视频的代码用 VIDEO_REBUILD=1
        if (os.environ.get("VIDEO_REBUILD") != "1" and out_v.exists() and out_v.with_suffix(".json").exists()
                and min(out_v.stat().st_mtime, out_v.with_suffix(".json").stat().st_mtime) >= max(x.stat().st_mtime for x in srcs if x.exists())):
            n_cached += 1
            continue
        cmd = [PY, CODE / "tools/eval_video.py", hooks[-1].parent, vids[-1].parent, out_v,
               "--spec", CODE / m["spec"], json.dumps(m["bindings"], ensure_ascii=False),
               "--contract", CODE / (m.get("contract") or "contracts/placeholder_geniesim.yaml"), "--cams", "head,hand_right",
               "--title", f"{Path(m['spec']).stem} {m['layout']} · {a.title_suffix}"]
        if a.font:
            cmd += ["--font", a.font]
        jobs.append(cmd)
    # 每个回合的视频互不相关：并行剪（ffmpeg 编码 + 判定面板绘制都吃 CPU）
    from concurrent.futures import ThreadPoolExecutor
    nj = a.video_jobs or max(1, min(8, (os.cpu_count() or 4) // 4))
    print(f"[report] 剪 {len(jobs)} 个评测视频，{nj} 路并行" + (f"；{n_cached} 个录像没变，沿用上次的视频" if n_cached else ""), flush=True)
    with ThreadPoolExecutor(nj) as pool:
        list(pool.map(run, jobs))
    # R1 Pro（tools/r1pro/a2a/episode.sh）和 G1 录的格式一样，回合目录名不一定是任务名（ep1、ep2…），所以按文件认，不按 MAN
    n_g1 = n_g1 or sum(1 for rd in a.runs for x in Path(rd).iterdir() if (x / "video/third.mp4").exists() or (x / "video/third").is_dir())
    if n_g1:     # G1 / R1 Pro：第三人称 + 头部拼成全长视频（选片和 G2 一起由下面的 pick_clips.py 做）
        run([PY, CODE / "tools/g1/a2a/g1_clips.py", D, "--no-pick"])
    # 3) 选片剪片（每种失败模式挑代表回合，剪判失败前 8 s 到后 3 s）
    run([PY, CODE / "tools/kosmo/a2a_report/pick_clips.py", D])

# 4) 诊断层 D2 / D3
if a.diag:
    env = dict(os.environ, PY=PY)
    run(["bash", CODE / "tools/kosmo/diag_d2d3_build.sh", D] + a.diag, env=env)

# 4b) 子任务隔离：隔离回合按检查点汇总，和链式条件成功率比（误差累积）
if a.followup_plan:
    run([PY, CODE / "tools/kosmo/diag_followup.py", "isolation", D] + a.isolation + ["--plan", a.followup_plan])

# 4c) 扰动集 / 难例集：和同布局的链式回合比成功率（robust_followup.py aggregate）
if a.robust_plan:
    run([PY, CODE / "tools/kosmo/robust_followup.py", "aggregate", D] + a.robust + ["--plan", a.robust_plan])

# 4d) 语言变体分级：直接指名 → 属性 / 空间指代 → 有歧义应追问（lang_followup.py aggregate）
if a.lang_plan:
    run([PY, CODE / "tools/kosmo/lang_followup.py", "aggregate", D] + a.lang + ["--plan", a.lang_plan])   # 批次目录放在 --plan 前（argparse 子命令的位置参数）

# 5) 两份报告
r = run(["bash", CODE / "tools/kosmo/a2a_report/make_reports.sh", D, D / "report"], env=dict(os.environ, PY=PY))
print(r.stdout)
if r.returncode:
    FATAL.append("出报告（make_reports.sh）")
if FATAL:
    sys.exit("报告没出成：" + "、".join(FATAL) + "失败，见上面的 [report] 输出")
