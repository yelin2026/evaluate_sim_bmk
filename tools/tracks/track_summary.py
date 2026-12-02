"""三轨测评 A / B 轨的回合汇总（docs/three_track_eval.md 第 5 节“报告与打分”的数据层）。只用标准库。

  python3 tools/tracks/track_summary.py <run 目录> [...] [--json out.json] [--md out.md] [--atomic configs/tracks/btrack_g2m.json]

每个回合（<run>/<任务>/）读：
  hook/*/result.json   成败、检查点（判定卡）
  skill_log.jsonl      A 轨每次技能调用（tools/skills/a2a_skill_serve.py）：技能名、结果、失败原因、动作块数、墙钟
  nav_log.jsonl        navigate_to 的调用（导航技能，tools/nav/a2a_nav_serve.py）
  server.log           规划器决策次数、模型单次用时
  start_epoch / end_epoch   墙钟
  track                A 轨回合脚本写的“A <SKILL_GT|-> [ref] [noise=…]”；没有 = B 轨 / 旧 motion 模式
汇总：
  Task      严格成功率 + Wilson 95% 区间（按任务、按轨分开）
  Subtask   检查点达成率；B 轨原子任务按清单里 atomic_checkpoint 的达成率
  Instruction 每种技能调用的成功率（executed / 调用）、平均每回合调用次数、失败原因分布
  时间      墙钟、决策次数、技能调用次数；单位成本：每个成功回合的墙钟 / 模型调用次数
"""
import glob
import json
import math
import os
import re
import statistics
import sys
from collections import Counter, defaultdict


def wilson(k, n, z=1.96):
    if n == 0:
        return None, None, None
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return round(p, 3), round(max(0.0, c - h), 3), round(min(1.0, c + h), 3)


def _hms(t):
    h, m, s = (int(v) for v in t.split(":"))
    return h * 3600 + m * 60 + s


def _jsonl(path):
    out = []
    if os.path.exists(path):
        for ln in open(path, errors="replace"):
            try:
                out.append(json.loads(ln))
            except ValueError:
                pass
    return out


def task_family(task):
    for k in ("open_microwave", "move_orange", "cart_drinks", "move_thermos"):
        if k in task:
            return k
    return re.sub(r"_l\d+$", "", task)


def episode(d, atomic=None):
    task = os.path.basename(d.rstrip("/"))
    out = {"task": task, "family": task_family(task), "dir": d}
    tr = open(f"{d}/track").read().split() if os.path.exists(f"{d}/track") else []
    out["track"] = tr[0] if tr else ("B" if os.path.exists(f"{d}/sweep_start_alpha")
                                     and open(f"{d}/sweep_start_alpha").read().strip() in ("0", "0.0") else "motion")
    # 轨道标签 "A <真值替换|-> [ref] [noise=…]"：参考解 / 敏感性检查（加噪声）各自成组
    out["skill_gt"] = " ".join(t for t in tr[1:] if t != "-")
    res = sorted(glob.glob(f"{d}/hook/*/result.json"))
    if res:
        r = json.load(open(res[-1])).get("result") or {}
        out.update(success=bool(r.get("success")), end=r.get("end_reason"), sim_t=r.get("end_t"),
                   steps=r.get("steps_used"), progress=r.get("progress"),
                   checkpoints={c["id"]: c.get("achieved_t") is not None for c in r.get("checkpoints") or []},
                   failure_tags=r.get("failure_tags") or [])
    else:
        out.update(success=None, end="running/no_result", checkpoints={})
    if atomic and task in atomic:
        cp = atomic[task]
        out["atomic_checkpoint"] = cp
        out["atomic_success"] = bool(out["checkpoints"].get(cp)) if out["success"] is not None else None
    try:
        out["wall_min"] = round((int(open(f"{d}/end_epoch").read()) - int(open(f"{d}/start_epoch").read())) / 60, 1)
    except (OSError, ValueError):
        out["wall_min"] = None
    lat, start, dec = [], None, 0
    if os.path.exists(f"{d}/server.log"):
        for ln in open(f"{d}/server.log", errors="replace"):
            m = re.match(r"(\d\d:\d\d:\d\d) ", ln)
            if not m:
                continue
            if "llm_http_started" in ln and start is None:
                start = _hms(m.group(1))
            elif (" issued sequence" in ln or " rejected" in ln) and start is not None:
                dt = _hms(m.group(1)) - start
                lat.append(dt + 86400 if dt < 0 else dt)
                start = None
    calls = []
    for e in _jsonl(f"{d}/skill_log.jsonl"):
        if e.get("event") == "finished":
            calls.append({"skill": e.get("skill"), "result": e.get("result"), "reason": e.get("reason"),
                          "wall_s": e.get("wall_s"), "gt": e.get("ground_truth_parameters") or []})
    for e in _jsonl(f"{d}/nav_log.jsonl"):
        if e.get("event") == "job_finished":
            calls.append({"skill": "navigate_to", "result": "executed" if e.get("status") == "arrived" else "failed",
                          "reason": None if e.get("status") == "arrived" else (e.get("reason") or "failed"),
                          "wall_s": e.get("wall_s"), "gt": []})
    # 决策次数 = 规划器调用（Agent2Act 的 agent2act.jsonl 里 planner 决策事件；没有就按 server.log 的模型调用数）
    a2a = _jsonl(f"{d}/agent2act.jsonl")
    dec = sum(1 for e in a2a if e.get("status") in ("issued", "planned", "planner_decision")) or len(lat)
    out.update(decisions=dec, llm_calls=len(lat), llm_median_s=round(statistics.median(lat), 1) if lat else None,
               skill_calls=len(calls), skill_failures=sum(c["result"] == "failed" for c in calls), calls=calls)
    return out


def summarize(eps):
    done = [e for e in eps if e["success"] is not None]
    groups = defaultdict(list)
    for e in done:
        groups[(e["track"], e["skill_gt"] or "-", e["family"])].append(e)
    rows = []
    for (track, gt, fam), es in sorted(groups.items()):
        k, n = sum(e["success"] for e in es), len(es)
        p, lo, hi = wilson(k, n)
        cps = defaultdict(lambda: [0, 0])
        for e in es:
            for c, ok in e["checkpoints"].items():
                cps[c][0] += ok
                cps[c][1] += 1
        row = {"track": track, "skill_gt": gt, "family": fam, "episodes": n, "success": k, "rate": p, "wilson95": [lo, hi],
               "checkpoints": {c: round(a / b, 3) for c, (a, b) in cps.items()},
               "wall_min_median": statistics.median([e["wall_min"] for e in es if e["wall_min"]] or [0]),
               "decisions_median": statistics.median([e["decisions"] for e in es] or [0]),
               "skill_calls_median": statistics.median([e["skill_calls"] for e in es] or [0])}
        succ = [e for e in es if e["success"]]
        if succ:
            row["wall_min_per_success"] = round(sum(e["wall_min"] or 0 for e in es) / len(succ), 1)
            row["llm_calls_per_success"] = round(sum(e["llm_calls"] for e in es) / len(succ), 1)
        at = [e for e in es if e.get("atomic_success") is not None]
        if at:
            ak = sum(e["atomic_success"] for e in at)
            row["atomic"] = {"checkpoint": at[0]["atomic_checkpoint"], "success": ak, "episodes": len(at),
                             "rate": wilson(ak, len(at))[0], "wilson95": list(wilson(ak, len(at))[1:])}
        skills = defaultdict(lambda: {"calls": 0, "executed": 0, "reasons": Counter()})
        for e in es:
            for c in e["calls"]:
                s = skills[c["skill"]]
                s["calls"] += 1
                s["executed"] += c["result"] == "executed"
                if c["reason"]:
                    s["reasons"][c["reason"]] += 1
        row["skills"] = {name: {"calls": s["calls"], "calls_per_episode": round(s["calls"] / n, 2),
                                "executed_rate": round(s["executed"] / s["calls"], 3) if s["calls"] else None,
                                "failure_reasons": dict(s["reasons"])} for name, s in sorted(skills.items())}
        rows.append(row)
    return rows


def to_md(rows, eps):
    L = ["| 轨 | 真值替换 | 任务 | 回合 | 成功 | 成功率 [Wilson 95%] | 墙钟中位 min | 决策中位 | 技能调用中位 | 每成功墙钟 min |",
         "|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        lo, hi = r["wilson95"]
        L.append(f"| {r['track']} | {r['skill_gt']} | {r['family']} | {r['episodes']} | {r['success']} | "
                 f"{r['rate']:.0%} [{lo:.0%}, {hi:.0%}] | {r['wall_min_median']} | {r['decisions_median']} | "
                 f"{r['skill_calls_median']} | {r.get('wall_min_per_success', '—')} |")
    for r in rows:
        if r["skills"]:
            L += ["", f"**{r['track']} · {r['family']} · 技能调用**", "", "| 技能 | 调用 | 每回合 | 执行完成率 | 失败原因 |",
                  "|---|---|---|---|---|"]
            for name, s in r["skills"].items():
                L.append(f"| {name} | {s['calls']} | {s['calls_per_episode']} | "
                         f"{'—' if s['executed_rate'] is None else format(s['executed_rate'], '.0%')} | "
                         f"{', '.join(f'{k} {v}' for k, v in s['failure_reasons'].items()) or '—'} |")
        if r.get("atomic"):
            a = r["atomic"]
            L += ["", f"**B 原子任务 {r['family']}**：检查点 {a['checkpoint']} 达成 {a['success']}/{a['episodes']}"
                  f"（{a['rate']:.0%}，Wilson [{a['wilson95'][0]:.0%}, {a['wilson95'][1]:.0%}]）"]
    L += ["", "| 回合 | 轨 | 成功 | 结束 | 检查点 | 墙钟 min | 决策 | 技能调用 / 失败 |", "|---|---|---|---|---|---|---|---|"]
    for e in eps:
        cps = " ".join(f"{c}{'✓' if ok else '✗'}" for c, ok in e["checkpoints"].items())
        L.append(f"| {e['task']} | {e['track']}{(' ' + e['skill_gt']) if e['skill_gt'] else ''} | {e['success']} | "
                 f"{e['end']} | {cps} | {e['wall_min']} | {e['decisions']} | {e['skill_calls']} / {e['skill_failures']} |")
    return "\n".join(L) + "\n"


def main(argv):
    runs, js, md, atomic_f = [], None, None, None
    it = iter(argv)
    for a in it:
        if a == "--json":
            js = next(it)
        elif a == "--md":
            md = next(it)
        elif a == "--atomic":
            atomic_f = next(it)
        else:
            runs.append(a)
    atomic = None
    if atomic_f:
        atomic = {m["task"]: m["atomic_checkpoint"] for m in json.load(open(atomic_f)) if m.get("atomic_checkpoint")}
    eps = []
    for run in runs:
        for d in sorted(glob.glob(f"{run}/*/")):
            if os.path.exists(f"{d}/start_epoch"):
                eps.append(episode(d, atomic))
    rows = summarize(eps)
    if js:
        json.dump({"groups": rows, "episodes": eps}, open(js, "w"), ensure_ascii=False, indent=1)
    text = to_md(rows, eps)
    if md:
        open(md, "w").write(text)
    print(text)


if __name__ == "__main__":
    main(sys.argv[1:])
