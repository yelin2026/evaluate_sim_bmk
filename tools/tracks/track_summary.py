"""三轨测评 A / B 轨的回合汇总（docs/three_track_eval.md 第 5 节“报告与打分”的数据层）。只用标准库。

  python3 tools/tracks/track_summary.py <run 目录> [...] [--json out.json] [--md out.md] [--atomic configs/tracks/btrack_g2m.json]
                                       [--proxy-log <Gemini 代理的 bridge_calls.jsonl> ...]
  --proxy-log：没有 llm_usage.jsonl 的回合（12-02 20:14 之前起的），把 server.log 里每次模型调用（结束时刻 + 用时）和代理日志
               一一对上（结束时刻差 ≤ 3 s、用时差 ≤ 2 s），补上 token；token_source = proxy_match，matched 记对上了几次

每个回合（<run>/<任务>/）读：
  hook/*/result.json   成败、检查点（判定卡）
  skill_log.jsonl      A 轨每次技能调用（tools/skills/a2a_skill_serve.py）：技能名、结果、失败原因、动作块数、墙钟
  nav_log.jsonl        navigate_to 的调用（导航技能，tools/nav/a2a_nav_serve.py）
  server.log           规划器决策次数、模型单次用时
  llm_usage.jsonl      每次模型调用的输入 / 输出 token、思考 token、用时、成败（tools/tracks/llm_usage.py）
  ../run_config.json   被测模型配置（a2a_config），llm_usage 里没有模型名时用它
  start_epoch / end_epoch   墙钟
  track                A 轨回合脚本写的“A <SKILL_GT|-> [ref] [noise=…]”；没有 = B 轨 / 旧 motion 模式
汇总：
  Task      严格成功率 + Wilson 95% 区间（按任务、按轨分开）
  Subtask   检查点达成率；B 轨原子任务按清单里 atomic_checkpoint 的达成率
  Instruction 每种技能调用的成功率（executed / 调用）、平均每回合调用次数、失败原因分布
  时间      墙钟、决策次数、技能调用次数；单位成本：每个成功回合的墙钟 / 模型调用次数
  模型榜单  按（轨, 真值替换 / 参考解标签, 模型）分组：得分（检查点进度均值 × 100）、成功率、步数（每回合模型决策次数）、
            输入 / 输出 token（每回合合计，输出含思考 token）、用时（每回合墙钟，及其中模型调用占的时间）、每个成功回合的
            token 和用时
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
    if atomic and task in atomic and out["track"] == "B":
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
    # 每次决策 agent2act.jsonl 里同时有 planned 和 issued 两条：只数一种（12-02 两种都数，步数翻倍）
    st = Counter(e.get("status") for e in a2a)
    dec = st.get("planned") or st.get("issued") or st.get("planner_decision") or len(lat)
    usage = _jsonl(f"{d}/llm_usage.jsonl")
    if usage:
        ok = [u for u in usage if u.get("outcome") == "ok"]
        m = next((u["model"] for u in usage if u.get("model")), None)
        eff = next((u["effort"] for u in usage if u.get("effort")), None)
        out.update(model=f"{m} ({eff})" if m and eff else m,
                   llm_calls_ok=len(ok), llm_calls_failed=len(usage) - len(ok),
                   input_tokens=sum(int(u.get("input_tokens") or 0) for u in ok),
                   output_tokens=sum(int(u.get("output_tokens") or 0) for u in ok),
                   thinking_tokens=sum(int(u.get("thinking_tokens") or 0) for u in ok),
                   llm_time_s=round(sum(float(u.get("duration_s") or 0) for u in usage), 1))
    else:
        out.update(model=None, llm_calls_ok=None, llm_calls_failed=None, input_tokens=None, output_tokens=None,
                   thinking_tokens=None, llm_time_s=None)
    if not out["model"]:
        rc = os.path.join(os.path.dirname(d.rstrip("/")), "run_config.json")
        try:
            cfg = json.load(open(rc)).get("a2a_config") or ""
            out["model"] = re.sub(r"^g2crsb90d_|\.json$|_skill$", "", re.sub(r"\.json$", "", cfg)) or None
            out["model_from"] = "config"
        except (OSError, ValueError):
            pass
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


def _server_calls(d, start_epoch):
    """server.log 的 llm_http_finished → [(结束时刻 epoch, 用时 s, 成败)]。时刻是 UTC 的 HH:MM:SS，日期取回合开始那天。"""
    import datetime as _dt
    out = []
    if start_epoch is None or not os.path.exists(f"{d}/server.log"):
        return out
    day = _dt.datetime.fromtimestamp(start_epoch, _dt.timezone.utc).replace(hour=0, minute=0, second=0, microsecond=0)
    base = day.timestamp()
    for ln in open(f"{d}/server.log", errors="replace"):
        if "llm_http_finished" not in ln:
            continue
        m = re.match(r"(\d\d:\d\d:\d\d) ", ln)
        dur = re.search(r"duration_s=([\d.]+)", ln)
        if not m or not dur:
            continue
        t = base + _hms(m.group(1))
        if t < start_epoch - 60:
            t += 86400
        out.append((t, float(dur.group(1)), "outcome=ok" in ln))
    return out


def fill_from_proxy(eps, proxy_files):
    recs = []
    for f in proxy_files:
        for r in _jsonl(f):
            if isinstance(r.get("wall"), (int, float)) and isinstance(r.get("secs"), (int, float)):
                recs.append(r)
    recs.sort(key=lambda r: r["wall"])
    used = set()
    for e in eps:
        if e.get("input_tokens") is not None:
            continue
        try:
            st = int(open(f"{e['dir']}/start_epoch").read())
        except (OSError, ValueError):
            continue
        calls = _server_calls(e["dir"], st)
        if not calls:
            continue
        tin = tout = tth = matched = 0
        model = None
        for t, dur, ok in calls:
            best, bi = None, None
            for i, r in enumerate(recs):
                if i in used or abs(r["wall"] - t) > 3 or abs(r["secs"] - dur) > 2:
                    continue
                sc = abs(r["wall"] - t) + abs(r["secs"] - dur)
                if best is None or sc < best:
                    best, bi = sc, i
            if bi is None:
                continue
            used.add(bi)
            r = recs[bi]
            matched += 1
            if not model and r.get("model"):
                model = f"{r['model']} ({r['effort']})" if r.get("effort") else r["model"]
            tin += int(r.get("in_tokens") or 0)
            th = int(r.get("thought_tokens") or 0)
            tout += int(r.get("out_tokens") or 0) + th
            tth += th
        okn = sum(ok for _, _, ok in calls)
        e.update(input_tokens=tin, output_tokens=tout, thinking_tokens=tth, llm_calls_ok=okn,
                 llm_calls_failed=len(calls) - okn, llm_time_s=round(sum(d for _, d, _ in calls), 1),
                 token_source="proxy_match", token_matched=f"{matched}/{len(calls)}")
        if model and (not e.get("model") or e.get("model_from") == "config"):
            e["model"] = model


def _mean(vals):
    vals = [v for v in vals if v is not None]
    return round(sum(vals) / len(vals), 1) if vals else None


def leaderboard(eps):
    """模型榜单（同截图里的大模型 + agent 榜单）：每组 = (轨, 标签, 模型)，跨任务合计。"""
    done = [e for e in eps if e["success"] is not None]
    groups = defaultdict(list)
    for e in done:
        groups[(e["track"], e["skill_gt"] or "-", e.get("model") or "?")].append(e)
    rows = []
    for (track, gt, model), es in groups.items():
        k, n = sum(e["success"] for e in es), len(es)
        p, lo, hi = wilson(k, n)
        prog = [e.get("progress") for e in es if isinstance(e.get("progress"), (int, float))]
        tok_in = [e["input_tokens"] for e in es if e.get("input_tokens") is not None]
        tok_out = [e["output_tokens"] for e in es if e.get("output_tokens") is not None]
        row = {"track": track, "label": gt, "model": model, "episodes": n, "success": k, "rate": p, "wilson95": [lo, hi],
               "score": round(100 * sum(prog) / len(prog), 2) if prog else None,
               "steps_mean": _mean([e["decisions"] for e in es]),
               "steps_median": statistics.median([e["decisions"] for e in es]),
               "llm_calls_failed_mean": _mean([e.get("llm_calls_failed") for e in es]),
               "input_tokens_mean": _mean(tok_in), "output_tokens_mean": _mean(tok_out),
               "thinking_tokens_mean": _mean([e.get("thinking_tokens") for e in es]),
               "tokens_episodes": len(tok_in),
               "duration_min_mean": _mean([e["wall_min"] for e in es]),
               "llm_time_min_mean": _mean([e["llm_time_s"] / 60 if e.get("llm_time_s") is not None else None
                                           for e in es]),
               "tasks": sorted({e["family"] for e in es})}
        if k:
            row["tokens_per_success"] = round((sum(tok_in) + sum(tok_out)) / k) if tok_in else None
            row["duration_min_per_success"] = round(sum(e["wall_min"] or 0 for e in es) / k, 1)
        rows.append(row)
    rows.sort(key=lambda r: (r["track"], r["label"], -(r["rate"] or 0), -(r["score"] or 0)))
    rank, last = 0, None
    for r in rows:
        key = (r["track"], r["label"])
        rank = 1 if key != last else rank + 1
        r["rank"], last = rank, key
    return rows


def _k(v):
    if v is None:
        return "—"
    return f"{v / 1000:.1f}K" if v >= 1000 else f"{v:.0f}"


def _dur(m):
    if m is None:
        return "—"
    return f"{int(m)}m {int(round((m - int(m)) * 60)):02d}s"


def leaderboard_md(rows):
    L = ["**模型榜单**（每组按成功率排，同分按得分；token、用时为每回合平均）", "",
         "| 轨 · 标签 | 排名 | 模型 | 得分 | 成功率 [Wilson 95%] | 步数 | 输入 / 输出 token | 用时 | 其中模型调用 | 每成功 token / 用时 | 回合 |",
         "|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        lo, hi = r["wilson95"]
        tpe = (f"{_k(r.get('tokens_per_success'))} / {_dur(r.get('duration_min_per_success'))}"
               if r["success"] else "—")
        L.append(f"| {r['track']} · {r['label']} | {r['rank']} | {r['model']} | {'—' if r['score'] is None else r['score']} | "
                 f"{r['rate']:.2%} [{lo:.0%}, {hi:.0%}] | {r['steps_mean']} | "
                 f"{_k(r['input_tokens_mean'])} / {_k(r['output_tokens_mean'])} | {_dur(r['duration_min_mean'])} | "
                 f"{_dur(r['llm_time_min_mean'])} | {tpe} | {r['episodes']} |")
    return "\n".join(L) + "\n"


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
    runs, js, md, atomic_f, proxies = [], None, None, None, []
    it = iter(argv)
    for a in it:
        if a == "--json":
            js = next(it)
        elif a == "--md":
            md = next(it)
        elif a == "--atomic":
            atomic_f = next(it)
        elif a == "--proxy-log":
            proxies.append(next(it))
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
    if proxies:
        fill_from_proxy(eps, proxies)
    rows = summarize(eps)
    board = leaderboard(eps)
    if js:
        json.dump({"leaderboard": board, "groups": rows, "episodes": eps}, open(js, "w"), ensure_ascii=False, indent=1)
    text = leaderboard_md(board) + "\n" + to_md(rows, eps)
    if md:
        open(md, "w").write(text)
    print(text)


if __name__ == "__main__":
    main(sys.argv[1:])
