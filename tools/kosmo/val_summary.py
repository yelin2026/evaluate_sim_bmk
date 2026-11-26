"""Collect judged G1 episodes from tools/kosmo/val_p110.sh runs into episodes.jsonl + summary.json (BMK7).

    python3 tools/kosmo/val_summary.py out/kosmo_val/<name> out/p110/<run_id> [out/p110/<run_id> ...]

Each run dir has args.txt ("<mode> <task> <levels> <policy|reps> ...") and judged/<level>_r<k>/<stamp>/ with
result.json (online judge) and metrics.json (bmk.kosmo_metrics). Groups: policy x task x split, where
split = base (L0-L4) or eval_L4 (BMK3 kosmo/splits.yaml held-out variants/L4_s*). Plain python, no deps.
"""
import glob
import json
import math
import os
import sys
from collections import Counter, defaultdict


def wilson(k, n, z=1.96):
    if n == 0:
        return [None, None]
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return [round(max(0.0, c - h), 3), round(min(1.0, c + h), 3)]


def policy_name(args):
    a = args.split()
    mode, extra = a[0], " ".join(a[3:])
    if mode == "oracle":
        return "oracle_target40" if "--target 40" in extra else "oracle"
    return f"fail_{a[3]}"


def main(out, runs):
    eps = []
    for r in runs:
        args = open(os.path.join(r, "args.txt")).read().strip()
        mode, task = args.split()[:2]
        pol = policy_name(args)
        for d in sorted(glob.glob(os.path.join(r, "judged", "*", "*", ""))):
            tag = os.path.basename(os.path.dirname(os.path.dirname(d)))       # <level>_r<k>
            level = tag.rsplit("_r", 1)[0].replace("variants_", "variants/")
            rec = {"run": os.path.relpath(d, os.path.dirname(os.path.dirname(r))), "policy": pol, "task": task,
                   "level": level, "layout": level.split("/")[-1][:2],
                   "split": "eval_L4" if level.startswith("variants/") else "base"}
            try:
                R = json.load(open(d + "result.json"))
                x = R.get("result") or {}
                rec.update(valid=R.get("valid", True), success=bool(x.get("success")), end_reason=x.get("end_reason"),
                           failure_tags=x.get("failure_tags") or [], violations=x.get("violations") or [],
                           spec_version=x.get("spec_version") or (R.get("spec") or {}).get("version"),
                           hook_errors=(R.get("errors") or [])[:3])
            except Exception as e:
                rec.update(valid=False, error=f"result.json: {e}")
            try:
                m = json.load(open(d + "metrics.json"))
                rec.update(progress=m.get("progress"), end_t=m.get("end_t"), subtasks=m.get("subtasks"),
                           partial=m.get("partial"), penalties=m.get("penalties"), metrics=m.get("metrics"))
            except Exception as e:
                rec.setdefault("error", f"metrics.json: {e}")
            if pol == "oracle" and rec.get("end_reason") == "episode_ended" and (rec.get("end_t") or 0) < 15:
                # the reference script aborted during set-up (e.g. K03 render_task3 had no <layout>_plan.json
                # for variants/L4_s*, ends at ~8.5 s): no reference solution, not a policy failure. A script
                # that runs to its end without success (~44 s) is a real reference failure and stays valid.
                rec.update(valid=False, error="oracle_aborted (reference script ended early)")
            eps.append(rec)
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "episodes.jsonl"), "w") as f:
        for e in eps:
            f.write(json.dumps(e, ensure_ascii=False) + "\n")
    groups = defaultdict(list)
    for e in eps:
        groups[(e["policy"], e["task"], e["split"])].append(e)
    summ = []
    for (pol, task, split), G in sorted(groups.items()):
        V = [e for e in G if e.get("valid") and "progress" in e]
        k = sum(e["success"] for e in V)
        sub = defaultdict(int)
        for e in V:
            for s, t in (e.get("subtasks") or {}).items():
                sub[s] += t is not None
        by_layout = defaultdict(lambda: [0, 0])
        for e in V:
            by_layout[e["layout"]][0] += e["success"]
            by_layout[e["layout"]][1] += 1
        summ.append({"policy": pol, "task": task, "split": split, "n": len(V), "invalid": len(G) - len(V),
                     "success": k, "strict_sr": round(k / len(V), 3) if V else None, "ci95": wilson(k, len(V)),
                     "progress": round(sum(e["progress"] or 0 for e in V) / len(V), 3) if V else None,
                     "by_layout": {L: f"{a}/{b}" for L, (a, b) in sorted(by_layout.items())},
                     "checkpoint_rate": {s: round(c / len(V), 3) for s, c in sub.items()} if V else {},
                     "end_reasons": dict(Counter(e.get("end_reason") for e in V)),
                     "failure_tags": dict(Counter(t for e in V for t in e.get("failure_tags", [])
                                                  if not t.startswith(("timeout", "success", "episode_ended")))),
                     "violations": dict(Counter(str(v) for e in V for v in e.get("violations", []))),
                     "end_t_median": sorted(e["end_t"] for e in V if e.get("end_t") is not None)[len(V) // 2]
                     if any(e.get("end_t") is not None for e in V) else None})
    json.dump({"groups": summ}, open(os.path.join(out, "summary.json"), "w"), ensure_ascii=False, indent=1)
    for s in summ:
        print(f"{s['policy']:16s} {s['task']:20s} {s['split']:8s} n={s['n']:2d} SR={s['success']}/{s['n']} "
              f"CI={s['ci95']} prog={s['progress']} layouts={s['by_layout']} tags={s['failure_tags']} "
              f"end={s['end_reasons']} t_med={s['end_t_median']} invalid={s['invalid']}")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2:])
