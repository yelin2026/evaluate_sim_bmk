#!/usr/bin/env python3
"""回合墙钟的四段拆分：启动 / LLM 等待 / 智能体自身 / 仿真执行（+ 收尾）。

用法：
    python3 tools/speed/phase_split.py <run 目录> [<run 目录>…] [--json out.json]

每个回合目录读：
    start_epoch, end_epoch          回合墙钟
    sim.log                         Isaac 启动（Kit 扩展加载 vs 之后的场景/任务加载）
    agent2act.jsonl                 connection open（仿真连上策略服务 = 启动结束）、
                                    phase_started/phase_finished(inference_request) 每次决策的起止、
                                    llm_http_started/llm_http_finished 每次模型调用的起止
分段（互不重叠，合计 = 回合墙钟）：
    startup   start_epoch → 仿真连上策略服务（内部再分 kit_boot / scene_load）
    llm       inference_request 内部真正花在模型 HTTP 上的时间
    agent     inference_request 其余部分（观测解码、规划、动作生成与校验、编码）
    sim       两次决策之间（仿真执行 + 判定钩子 + 桥）
    tail      最后一次决策结束 → end_epoch（判定收尾、录像、清理）
"""

from __future__ import annotations

import argparse
import json
import os
import re
import statistics
import sys

EXT_RE = re.compile(r"^\[(\d+\.\d+)s\] \[ext: ")
ISO_RE = re.compile(r"^(\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d)")


def merge(spans: list[tuple[float, float]]) -> list[tuple[float, float]]:
    """区间并集，按起点排序。"""
    out: list[list[float]] = []
    for a, b in sorted(spans):
        if out and a <= out[-1][1]:
            out[-1][1] = max(out[-1][1], b)
        else:
            out.append([a, b])
    return [(a, b) for a, b in out]


def clip(spans, windows):
    """把 spans 夹到 windows 里（两者都已是并集且有序）。"""
    out = []
    for a, b in spans:
        for wa, wb in windows:
            lo, hi = max(a, wa), min(b, wb)
            if hi > lo:
                out.append((lo, hi))
    return out


def _iso(ts: str) -> float:
    import datetime

    return datetime.datetime.fromisoformat(ts).timestamp()


def kit_boot_s(sim_log: str) -> float | None:
    """sim.log 里最后一条 [N.NNNs] [ext: …] startup 的相对秒数 = Kit 扩展加载完的时刻。"""
    last = None
    try:
        with open(sim_log, errors="replace") as fh:
            for line in fh:
                m = EXT_RE.match(line)
                if m:
                    last = float(m.group(1))
                elif last is not None and line.startswith("[") and "] [ext:" not in line:
                    pass
    except FileNotFoundError:
        return None
    return last


def episode(ep_dir: str) -> dict | None:
    def read(name):
        try:
            with open(os.path.join(ep_dir, name)) as fh:
                return fh.read().strip()
        except OSError:
            return None

    start, end = read("start_epoch"), read("end_epoch")
    a2a = os.path.join(ep_dir, "agent2act.jsonl")
    if not start or not end or not os.path.exists(a2a):
        return None
    start, end = float(start), float(end)

    ready = None
    decisions: list[tuple[float, float]] = []   # (起, 止)
    llm: list[tuple[float, float]] = []
    open_phase: dict[str, float] = {}
    open_llm: dict[str, float] = {}
    with open(a2a, errors="replace") as fh:
        for line in fh:
            try:
                rec = json.loads(line)
            except ValueError:
                continue
            ts = rec.get("timestamp")
            if not ts:
                continue
            t = _iso(ts)
            msg = rec.get("message")
            if msg == "connection open" and ready is None:
                ready = t
            elif msg == "phase_started" and rec.get("phase") == "inference_request":
                open_phase[rec.get("inference_id", "")] = t
            elif msg == "phase_finished" and rec.get("phase") == "inference_request":
                t0 = open_phase.pop(rec.get("inference_id", ""), None)
                if t0 is not None:
                    decisions.append((t0, t))
            elif msg == "llm_http_started":
                open_llm[rec.get("inference_id", "")] = t
            elif msg == "llm_http_finished":
                t0 = open_llm.pop(rec.get("inference_id", ""), None)
                if t0 is not None:
                    llm.append((t0, t))

    if not decisions:
        return None
    # 回合被重排队时 agent2act.jsonl 里会留着上一次尝试的记录，而 start_epoch 只记最后一次：
    # 一律夹到 [start, end] 里，各段之和才等于回合墙钟。
    decisions = clip(merge(decisions), [(start, end)])
    if not decisions:
        return None
    if ready is None:
        ready = decisions[0][0]

    # 对冲会让同一次决策有两个重叠的模型调用：取并集，再夹到决策窗口内，份额才不会超过 100%。
    decision_s = sum(b - a for a, b in decisions)
    llm_s = sum(b - a for a, b in clip(clip(merge(llm), [(start, end)]), decisions))
    sim_s = sum(decisions[i + 1][0] - decisions[i][1] for i in range(len(decisions) - 1))
    tail_s = max(end - decisions[-1][1], 0.0)
    startup_s = max(min(ready, decisions[0][0]) - start, 0.0)
    boot = kit_boot_s(os.path.join(ep_dir, "sim.log"))

    return {
        "episode": os.path.basename(ep_dir.rstrip("/")),
        "wall_s": end - start,
        "startup_s": startup_s,
        "kit_boot_s": boot,
        "scene_load_s": (startup_s - boot) if boot is not None else None,
        "llm_s": llm_s,
        "agent_s": max(decision_s - llm_s, 0.0),
        "sim_s": max(sim_s, 0.0),
        "tail_s": tail_s,
        "residual_s": (end - start) - (startup_s + llm_s + max(decision_s - llm_s, 0.0) + max(sim_s, 0.0) + tail_s),
        "decisions": len(decisions),
        "llm_calls": len(llm),
    }


SEGMENTS = ("startup_s", "llm_s", "agent_s", "sim_s", "tail_s")


def summarize(rows: list[dict]) -> dict:
    total = sum(r["wall_s"] for r in rows)
    out = {"episodes": len(rows), "wall_s_total": total,
           "wall_s_median": statistics.median(r["wall_s"] for r in rows)}
    for key in SEGMENTS:
        s = sum(r[key] for r in rows)
        out[key] = {"total": s, "share": s / total if total else 0.0,
                    "median": statistics.median(r[key] for r in rows)}
    boots = [r["kit_boot_s"] for r in rows if r.get("kit_boot_s")]
    scenes = [r["scene_load_s"] for r in rows if r.get("scene_load_s")]
    if boots:
        out["kit_boot_s_median"] = statistics.median(boots)
    if scenes:
        out["scene_load_s_median"] = statistics.median(scenes)
    acc = sum(sum(r[k] for r in rows) for k in SEGMENTS)
    out["residual_share"] = (total - acc) / total if total else 0.0
    out["decisions_median"] = statistics.median(r["decisions"] for r in rows)
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--json")
    ap.add_argument("--per-episode", action="store_true")
    args = ap.parse_args()

    rows: list[dict] = []
    for run in args.runs:
        for name in sorted(os.listdir(run)):
            path = os.path.join(run, name)
            if os.path.isdir(path):
                row = episode(path)
                if row:
                    row["run"] = os.path.basename(run.rstrip("/"))
                    rows.append(row)
    if not rows:
        print("没有找到可拆分的回合（需要 start_epoch / end_epoch / agent2act.jsonl）", file=sys.stderr)
        return 1

    if args.per_episode:
        print(f"{'回合':58} {'墙钟':>7} {'启动':>7} {'LLM':>7} {'智能体':>7} {'仿真':>7} {'收尾':>6} {'决策':>4}")
        for r in sorted(rows, key=lambda r: -r["wall_s"]):
            print(f"{r['episode'][:58]:58} {r['wall_s']/60:7.1f} {r['startup_s']/60:7.1f} "
                  f"{r['llm_s']/60:7.1f} {r['agent_s']/60:7.1f} {r['sim_s']/60:7.1f} "
                  f"{r['tail_s']/60:6.1f} {r['decisions']:4d}")
        print("（单位：分钟）\n")

    s = summarize(rows)
    print(f"回合数 {s['episodes']}，墙钟合计 {s['wall_s_total']/3600:.2f} h，中位 {s['wall_s_median']/60:.1f} min，"
          f"中位决策数 {s['decisions_median']:.0f}")
    labels = {"startup_s": "启动", "llm_s": "LLM 等待", "agent_s": "智能体自身", "sim_s": "仿真执行", "tail_s": "收尾"}
    for key in SEGMENTS:
        v = s[key]
        bar = "█" * round(v["share"] * 40)
        print(f"  {labels[key]:8} {v['share']*100:5.1f}%  中位 {v['median']/60:6.1f} min  {bar}")
    if abs(s["residual_share"]) > 0.005:
        print(f"  （未归档 {s['residual_share']*100:+.1f}%：各段之和与墙钟的差）")
    if "kit_boot_s_median" in s:
        print(f"  其中启动 = Kit 扩展加载 {s['kit_boot_s_median']:.0f} s + 场景/任务加载 "
              f"{s.get('scene_load_s_median', 0):.0f} s（中位）")

    if args.json:
        with open(args.json, "w") as fh:
            json.dump({"summary": s, "episodes": rows}, fh, ensure_ascii=False, indent=2)
        print(f"\n写入 {args.json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
