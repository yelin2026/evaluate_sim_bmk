"""P110 宿主机上的看门狗（python3.11，不调模型）：管 Opus 5.5 + Agent2Act 夜间批跑的剩余部分，不依赖 Mac 和 Claude 会话。

  nohup python3.11 p110_a2a_watchdog.py <初始 run_id> --deadline "2026-11-25 07:00" [--reset "2026-11-25 02:10" --par-after 6] &
  （p110_a2a_launch.sh 会自动起；手动起只在补跑时用）

每分钟一轮：
1. 额度用完：本机桥最近连续 3 次调用出错，再用 claude -p 试一句确认（回复里有 limit / 额度字样，或连这句也失败）。
   → 停掉调度（不再起新回合），等 5 分钟让正在跑的回合自己结束（Agent2Act 规划失败会结束回合，录像和判定都会写出），
     还没结束的直接杀掉；每个被打断的回合记下最后一份存档（hook 每仿真秒存一份 snapshots.jsonl）。
2. 暂停期间每 10 分钟试一次 claude -p；恢复后起新的调度：被打断的回合从存档续跑（BMK_RESTORE），再跑还没起的回合。
3. 到 --reset 时刻（Claude Code 额度重置）还没暂停过：把并行数加到 --par-after（新起一个调度跑还没起的回合，正在跑的不动）。
4. 所有回合都结束（或过了 --deadline 10 分钟）就收尾：在容器里跑 tools/kosmo/a2a_report_data.py 汇总所有 run
   → /mnt/data/yelin/sim/report/<初始 run_id>，给每个有录像的回合出全长评测视频 clips/<task>_full.mp4，
   再按报告模版选片剪片（a2a_report/pick_clips.py：每种失败模式 2 个代表回合，判失败前 8 s 到后 3 s → clips/<task>_fail.mp4、clips_plan.json），
   再跑 tools/kosmo/a2a_report/make_reports.sh 出五层测评报告和仿真链路测试报告 → report/<初始 run_id>/report/。
   只重出报告：--finalize-only [--no-video]。
日志：/mnt/data/yelin/sim/out/watchdog_<初始 run_id>.log，状态 watchdog_<初始 run_id>.json。
"""
import argparse
import glob
import json
import os
import re
import subprocess
import time
from datetime import datetime
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("run_id")
ap.add_argument("--deadline", required=True)
ap.add_argument("--reset", default="", help="Claude Code 额度重置时刻；不给就不在固定时刻加并行")
ap.add_argument("--par-before", type=int, default=3)
ap.add_argument("--par-after", type=int, default=6)
ap.add_argument("--finalize-only", action="store_true", help="不监控，直接汇总、剪视频、出报告（重出报告用）")
ap.add_argument("--no-video", action="store_true", help="收尾时不出视频、不剪片（沿用报告目录里已有的 clips/ 和 clips_plan.json）")
ap.add_argument("--code", default="", help="看门狗起调度、汇总用的代码目录（缺省 runs/<初始 run>/code）；初始批跑之后脚本有更新时指向新同步的一份")
a = ap.parse_args()

SIM = Path(os.environ.get("SIM_ROOT", "/mnt/data/yelin/sim"))   # 站点配置（tools/kosmo/site.sh）；看门狗只支持 ctr 站点，host 站点用 tools/bmk.sh report
OUT = SIM / "out"
ROOTFS = os.environ.get("ROOTFS", "/mnt/data/yelin/geniesim4/rootfs")
CODE = Path(a.code).resolve() if a.code else (SIM / "runs" / a.run_id / "code").resolve()
DEADLINE = datetime.strptime(a.deadline, "%Y-%m-%d %H:%M").timestamp()
RESET = datetime.strptime(a.reset, "%Y-%m-%d %H:%M").timestamp() if a.reset else float("inf")
LOG = OUT / f"watchdog_{a.run_id}.log"
STATEF = OUT / f"watchdog_{a.run_id}.json"
TOKEN = Path.home() / ".config/robodojo/claude-experiment.token"
T0 = time.time()

st = {"runs": [a.run_id], "paused": False, "quota_out_at": None, "interrupted": {}, "scaled": False,
      "last_probe": 0, "final_done": False, "events": []}
if STATEF.exists():
    st.update(json.load(open(STATEF)))


def log(msg):
    line = f"{datetime.now():%m-%d %H:%M:%S} {msg}"
    print(line, flush=True)
    with open(LOG, "a") as f:
        f.write(line + "\n")
    st["events"].append(line)


def save():
    json.dump(st, open(STATEF, "w"), ensure_ascii=False, indent=1)


def sh(cmd, timeout=600):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=timeout)


# 本 run 的批跑配置（p110_a2a_batch.sh 写的 run_config.json）：manifest、Agent2Act 配置都跟它走，不回退到旧默认
RUN_CFG = json.load(open(OUT / a.run_id / "run_config.json")) if (OUT / a.run_id / "run_config.json").exists() else {}
MANIFEST_SPEC = os.environ.get("MANIFEST") or RUN_CFG.get("manifest") or "configs/kosmo_g2/manifest.json"
A2A_CFG = os.environ.get("A2A_CONFIG") or RUN_CFG.get("a2a_config") or "g2_opus55_low.json"
MANIFEST = [m for f in MANIFEST_SPEC.split(",") for m in json.load(open(CODE / f))]
os.environ["MANIFEST"] = MANIFEST_SPEC      # 子进程（make_reports.sh → meta_static）按它选本体描述
ALL = [m["task"] for m in MANIFEST]
ORDER = {"open_microwave": 0, "move_thermos_to_table": 1, "move_orange_to_table": 1, "cart_drinks_to_cart": 2}
ALL.sort(key=lambda t: (next(m["layout"] for m in MANIFEST if m["task"] == t),
                        ORDER.get(next(m.get("kosmo_task") for m in MANIFEST if m["task"] == t), 9)))
LINE = {}
for m in MANIFEST:
    kt = m.get("kosmo_task")
    gf = m.get("gripper_force") or (15 if kt == "move_thermos_to_table" else 4)
    sc = m.get("stepout_scale") or (1 if kt == "open_microwave" else 2)
    LINE[m["task"]] = f"{m['task']} {m['spec']} {gf} {sc}"


def ep_dirs(task):
    return [OUT / r / task for r in st["runs"] if (OUT / r / task).is_dir()]


def running_containers():
    r = sh("ctr -n default task ls 2>/dev/null")
    return [l.split()[0] for l in r.stdout.splitlines()[1:] if l.startswith("a2a_") and a.run_id in l.split()[0]]   # 只看本 run（含续跑 _w*）


def bridge_calls(since):
    out = []
    for f in glob.glob(str(OUT / "a2a_*" / "bridge_calls.jsonl")):
        for l in open(f):
            try:
                c = json.loads(l)
            except Exception:
                continue
            if (c.get("wall") or 0) >= since or ("wall" not in c and os.path.getmtime(f) >= since):
                out.append(c)
    out.sort(key=lambda c: c.get("wall") or 0)
    return out


def probe():
    """claude -p 试一句；返回 (ok, 文本)。"""
    env = {k: v for k, v in os.environ.items() if not k.startswith(("ANTHROPIC_", "CLAUDE_"))}
    env["CLAUDE_CODE_OAUTH_TOKEN"] = TOKEN.read_text().strip()
    env["CLAUDE_CONFIG_DIR"] = "/tmp/watchdog_claude_home"
    os.makedirs("/tmp/watchdog_claude_home", exist_ok=True)
    try:
        p = subprocess.run([str(Path.home() / ".local/bin/claude"), "-p", "Reply with exactly: ok", "--model", "claude-opus-5-5",
                            "--output-format", "json"], capture_output=True, text=True, timeout=180, env=env, cwd="/tmp")
        r = json.loads(p.stdout)
        txt = (r.get("result") or "")[:300]
        return (not r.get("is_error")) and "ok" in txt.lower(), txt
    except Exception as e:
        return False, f"{type(e).__name__}: {e}"[:300]


def last_snapshot(ep):
    snaps = sorted(ep.glob("hook/*/snapshots.jsonl"))
    if not snaps:
        return None
    t = None
    for l in open(snaps[-1]):
        try:
            t = json.loads(l).get("t", t)
        except Exception:
            break
    if t is None:
        return None
    rel = snaps[-1].relative_to(OUT)
    return f"/runs/{rel}@{t}"


def stop_schedulers():
    sh(f"pkill -f '[p]110_a2a_batch[_a-z]*.sh {a.run_id}'")   # 只停本 run 的调度，别的会话的批跑（参考解等）不动


def withdraw_pending(tasks):
    """批跑从 2026-11-30 起按回合队列取活（<run>/queue/pending/<序号>_<任务>_t<n>）：新调度接手的回合先从旧 run 的
    待跑队列撤到 cancelled/，免得旧调度之后又把它跑一遍。返回已被别人取走、撤不下来的回合（不再接手）。"""
    taken = set()
    for r in st["runs"]:
        q = OUT / r / "queue"
        if not (q / "pending").is_dir():
            continue
        (q / "cancelled").mkdir(exist_ok=True)
        for f in list((q / "pending").iterdir()):
            task = f.name.split("_", 1)[-1].rsplit("_t", 1)[0]
            if task in tasks:
                try:
                    os.rename(f, q / "cancelled" / f.name)
                except OSError:
                    taken.add(task)
    return taken


def launch(tasks_with_restore, par):
    """新起一个调度（新 run id，代码用初始 run 的那份），跑给定回合。"""
    taken = withdraw_pending({t for t, _ in tasks_with_restore})
    if taken:
        log("这些回合已被原调度取走，不再接手：" + "、".join(sorted(taken)))
        tasks_with_restore = [x for x in tasks_with_restore if x[0] not in taken]
    if not tasks_with_restore:
        return
    rid = f"{a.run_id}_w{len(st['runs'])}"
    od = OUT / rid
    od.mkdir(parents=True, exist_ok=True)
    rd = SIM / "runs" / rid
    rd.mkdir(parents=True, exist_ok=True)
    if not (rd / "code").exists():
        os.symlink(CODE, rd / "code")
    lines = []
    for task, rs in tasks_with_restore:
        for r in st["runs"]:
            b = OUT / r / f"{task}.bind.json"
            if b.exists():
                (od / b.name).write_text(b.read_text())
                break
        lines.append(LINE[task] + (f" {rs}" if rs else ""))
    (od / "episodes.in").write_text("\n".join(lines) + "\n")
    sh(f"chown -R 1234:1234 {od}")
    dl = datetime.fromtimestamp(DEADLINE).strftime("%Y-%m-%d %H:%M")
    cmd = (f"cd /tmp && EPISODES_FILE={od}/episodes.in MAX_PARALLEL={par} SLOTS_PER_GPU=3 A2A_CONFIG={A2A_CFG} MANIFEST={MANIFEST_SPEC} "
           f"nohup bash {rd}/code/tools/kosmo/p110_a2a_batch.sh {rid} '{dl}' . > {od}/batch.log 2>&1 < /dev/null &")
    st["runs"].append(rid); save()          # 先记再起：起调度出问题也不会漏进汇总
    subprocess.Popen(cmd, shell=True, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                     start_new_session=True)
    log(f"起调度 {rid}：并行 {par}，{len(lines)} 个回合：" + "；".join(f"{t}{'（续跑）' if r else ''}" for t, r in tasks_with_restore))


def not_started():
    return [t for t in ALL if not ep_dirs(t)]


def finalize():
    log("收尾：汇总数据、剪视频、出报告")
    rep = SIM / "report" / a.run_id
    rr = f"/report/{a.run_id}"
    (rep / "clips").mkdir(parents=True, exist_ok=True)
    runs = " ".join(f"/runs/{r}" for r in st["runs"])
    base = (f"ctr -n default run --rm --rootfs --env MANIFEST={MANIFEST_SPEC} --mount type=bind,src={CODE},dst=/code,options=rbind:ro "
            f"--mount type=bind,src={OUT},dst=/runs,options=rbind:ro --mount type=bind,src={SIM}/report,dst=/report,options=rbind:rw "
            f"--mount type=bind,src={SIM}/fonts,dst=/fonts,options=rbind:ro {ROOTFS}")
    r = sh(f"{base} wd_agg_{int(time.time())} /usr/bin/python3.12 /code/tools/kosmo/a2a_report_data.py {rr} {runs} < /dev/null", timeout=3600)
    log("汇总：" + (r.stdout.strip().splitlines() or [""])[-1][:600] + (" 错误：" + r.stderr[-300:] if r.returncode else ""))
    # 每个有录像的回合（取最后一段）出全长评测视频（带判定面板）
    for task in ([] if a.no_video else ALL):
        eps = sorted(ep_dirs(task), key=lambda p: p.stat().st_mtime)
        if not eps:
            continue
        ep = eps[-1]
        hooks = sorted(ep.glob("hook/*/frames.json"))
        vids = sorted(ep.glob("video/*/head.webm"))
        if not hooks or not vids:
            log(f"{task}：没有录像（{'无 frames.json' if not hooks else '无 webm'}），不剪")
            continue
        hd = hooks[-1].parent
        m = next(x for x in MANIFEST if x["task"] == task)
        bind = json.dumps(m["bindings"], ensure_ascii=False)
        (rep / "clips" / f"{task}.bind.json").write_text(bind)
        rel = lambda p: "/runs/" + str(p.relative_to(OUT))
        full = f"{rr}/clips/{task}_full.mp4"
        r = sh(f"{base} wd_vid_{int(time.time())} /usr/bin/python3.12 /code/tools/eval_video.py {rel(hd)} {rel(vids[-1].parent)} {full} "
               f"--spec /code/{m['spec']} \"$(cat {rep}/clips/{task}.bind.json)\" --contract /code/contracts/placeholder_geniesim.yaml "
               f"--font /fonts/NotoSansCJK-Regular.ttc --cams head,hand_right --title '{m['spec']} {m['layout']} · Opus 5.5 + Agent2Act' < /dev/null", timeout=3600)
        src = rep / "clips" / f"{task}_full.mp4"
        if not src.exists():
            log(f"{task}：评测视频没生成：{r.stderr[-200:]}")
            continue
        log(f"{task}：全长评测视频 clips/{task}_full.mp4")
    # 按报告模版选片、剪片：每种失败模式挑 2 个代表回合，剪判失败时刻前 8 s 到后 3 s → clips/<task>_fail.mp4 + clips_plan.json
    if not a.no_video:
        r = sh(f"{base} wd_pick_{int(time.time())} /usr/bin/python3.12 /code/tools/kosmo/a2a_report/pick_clips.py {rr} < /dev/null", timeout=1800)
        log("选片剪片：" + ("；".join(r.stdout.strip().splitlines())[:1200] if r.returncode == 0 else "失败：" + r.stderr[-400:]))
    # 出报告：五层测评报告 + 仿真链路测试报告（纯标准库，宿主机 python 跑）
    r = sh(f"PY={os.environ.get('HOST_PY', '/usr/bin/python3.11')} bash {CODE}/tools/kosmo/a2a_report/make_reports.sh {rep} {rep}/report", timeout=600)
    log("出报告：" + (r.stdout.strip().replace(chr(10), "；") if r.returncode == 0 else "失败：" + r.stderr[-400:]))
    st["final_done"] = True
    log(f"全部完成，数据和报告在 {rep}")


if a.finalize_only:
    finalize(); save(); raise SystemExit(0)
log(f"看门狗启动：初始 run {a.run_id}，截止 {a.deadline}，额度重置 {a.reset}，并行 {a.par_before} → {a.par_after}")
save()
while True:
    now = time.time()
    try:
        all_done = (now - T0 > 900 and not st["paused"] and not st["interrupted"] and not not_started()
                    and not running_containers() and not sh(f"pgrep -f '[p]110_a2a_batch[_a-z]*.sh {a.run_id}'").stdout.strip())
        if now > DEADLINE + 600 or all_done:
            if not st["final_done"]:
                log("所有回合已结束" if all_done else "截止时间已过")
                finalize(); save()
            break
        calls = bridge_calls(T0)
        last3 = calls[-3:]
        recent_err = len(last3) == 3 and all(c.get("is_error") or c.get("error") for c in last3)
        if not st["paused"] and recent_err:
            ok, txt = probe()
            log(f"本机桥最近 3 次都出错，试探 claude -p：{'通' if ok else '不通'}（{txt}）")
            if not ok:
                st["paused"] = True; st["quota_out_at"] = now
                stop_schedulers()
                log("判定额度用完：停调度，等 5 分钟让在跑的回合自己结束")
                running_at = running_containers()
                time.sleep(300)
                for c in running_containers():
                    sh(f"ctr -n default task kill -s SIGKILL {c}")
                    log(f"杀掉还在跑的 {c}")
                time.sleep(10)
                # 记下被打断的回合：额度用完时还在跑的
                for c in running_at:
                    task = re.sub(r"^a2a_.*?_(g2(?:op|m)_manip_kosmo_\w+_l\d)$", r"\1", c)
                    eps = sorted(ep_dirs(task), key=lambda p: p.stat().st_mtime)
                    if eps:
                        rs = last_snapshot(eps[-1])
                        if rs:
                            st["interrupted"][task] = rs
                            log(f"{task} 被打断，存档点 {rs}")
                st["last_probe"] = time.time()
                save()
        if st["paused"] and now - st["last_probe"] > 600:
            st["last_probe"] = now
            ok, txt = probe()
            log(f"暂停中，试探 claude -p：{'通' if ok else '不通'}（{txt[:120]}）")
            if ok:
                # 移动版 G2（g2m_）从存档恢复会立刻摔倒（底盘状态恢复不对，11-26 实测 3/3 fallen），被打断的从头重跑
                todo = [(t, None if t.startswith("g2m_") else rs) for t, rs in st["interrupted"].items()] + [(t, None) for t in not_started()]
                st["interrupted"] = {}
                st["paused"] = False
                par = a.par_after if now >= RESET else a.par_before
                st["scaled"] = st["scaled"] or now >= RESET
                if todo and now < DEADLINE - 1800:
                    launch(todo, par)
                else:
                    log("额度恢复，但没有要跑的回合或离截止不到 30 分钟")
            save()
        if not st["paused"] and not st["scaled"] and now >= RESET:
            st["scaled"] = True
            ns = not_started()
            run_n = len(running_containers())
            if ns and now < DEADLINE - 1800:
                stop_schedulers()
                launch([(t, None) for t in ns], max(1, a.par_after - run_n))
                log(f"额度已重置，并行加到 {a.par_after}（在跑 {run_n} 个不动）")
            else:
                log("额度已重置，没有没起的回合了")
            save()
    except Exception as e:
        log(f"看门狗这一轮出错：{type(e).__name__}: {e}")
    time.sleep(60)
