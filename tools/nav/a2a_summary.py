"""汇总 Agent2Act + 导航技能的回合（tools/nav/p110_a2a_nav.sh 的输出目录）：成功、用时、墙钟、决策数、模型单次用时、导航。

  python3 tools/nav/a2a_summary.py <run 目录> [<run 目录> ...]
只用标准库（P110 宿主机的 python3.11 没有 numpy）。
"""
import glob
import json
import os
import re
import statistics
import sys


def hms(t):
    h, m, s = (int(v) for v in t.split(":"))
    return h * 3600 + m * 60 + s


def episode(d):
    out = {"task": os.path.basename(d.rstrip("/"))}
    res = sorted(glob.glob(f"{d}/hook/*/result.json"))
    if res:
        r = json.load(open(res[-1])).get("result") or {}
        out.update(success=bool(r.get("success")), end=r.get("end_reason"), sim_t=r.get("end_t"),
                   steps=r.get("steps_used"))
    else:
        out.update(success=None, end="running/no_result")
    try:
        out["wall_min"] = round((int(open(f"{d}/end_epoch").read()) - int(open(f"{d}/start_epoch").read())) / 60, 1)
    except (OSError, ValueError):
        out["wall_min"] = None
    lat, start = [], None
    dec = nav_steps = refused = 0
    if os.path.exists(f"{d}/server.log"):
        for ln in open(f"{d}/server.log", errors="replace"):
            m = re.match(r"(\d\d:\d\d:\d\d) ", ln)
            if not m:
                continue
            if "llm_http_started" in ln and start is None:
                start = hms(m.group(1))
            elif (" issued sequence" in ln or " rejected" in ln) and start is not None:
                dt = hms(m.group(1)) - start
                lat.append(dt + 86400 if dt < 0 else dt)
                start = None
            if " issued sequence" in ln:
                dec += 1
            if "navigation_step" in ln:
                nav_steps += 1
            if "navigate_to refused" in ln:
                refused += 1
    jobs = []
    if os.path.exists(f"{d}/nav_log.jsonl"):
        for ln in open(f"{d}/nav_log.jsonl"):
            try:
                e = json.loads(ln)
            except ValueError:
                continue
            if e.get("event") == "job_finished":
                jobs.append(e)
    out.update(decisions=dec, llm_calls=len(lat), llm_median_s=round(statistics.median(lat), 1) if lat else None,
               nav_jobs=len(jobs), nav_arrived=sum(j.get("status") == "arrived" for j in jobs),
               nav_wall_s=round(sum(j.get("wall_s") or 0 for j in jobs if j.get("status") == "arrived"), 1),
               nav_sim_s=round(sum(j.get("sim_s") or 0 for j in jobs if j.get("status") == "arrived"), 1),
               nav_steps=nav_steps, carry_refused=refused)
    return out


def main():
    for run in sys.argv[1:]:
        eps = [episode(d) for d in sorted(glob.glob(f"{run}/g2m*/"))]
        print(f"== {os.path.basename(run.rstrip('/'))}")
        for e in eps:
            print("  " + json.dumps(e, ensure_ascii=False))
        done = [e for e in eps if e["success"] is not None]
        if done:
            walls = [e["wall_min"] for e in done if e["wall_min"]]
            lats = [e["llm_median_s"] for e in done if e["llm_median_s"]]
            print(f"  成功 {sum(e['success'] for e in done)}/{len(done)}，墙钟中位 {statistics.median(walls) if walls else None} min，"
                  f"模型单次中位 {statistics.median(lats) if lats else None} s")


if __name__ == "__main__":
    main()
