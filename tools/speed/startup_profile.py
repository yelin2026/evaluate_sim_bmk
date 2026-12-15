#!/usr/bin/env python3
"""启动段的细拆与并发相关性：回合启动慢，是慢在哪一节、和同机同时启动几个有关。

用法：
    python3 tools/speed/startup_profile.py <run 目录> [<run 目录>…] [--csv out.csv]

每个回合把 start_epoch → 仿真连上策略服务 这段再分三节：
    pre    start_epoch → Kit 开始写日志（外壳脚本、python/依赖导入、容器准备）
    kit    Kit 扩展加载（sim.log 里最后一条 [N.NNNs] [ext: …] 的相对时刻）
    scene  Kit 起来之后到连上策略服务（任务 USD 读入、物理场景创建、相机、钩子）
再按"该回合开始启动那一刻，同机还有几个回合也在启动"分组，看每一节的中位值怎么涨。
"""

from __future__ import annotations

import argparse
import datetime
import json
import os
import re
import statistics
import sys

EXT_RE = re.compile(r"^\[(\d+\.\d+)s\] \[ext: ")
PAYLOAD_RE = re.compile(r"^(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d),\d+.*Sending payload to server")
CARB_RE = re.compile(r"^(\d{4}-\d\d-\d\dT\d\d:\d\d:\d\dZ) \[Info\] \[carb\] Logging to file")
GAP_RE = re.compile(r"^\[(\d+\.\d+)s\] (.*)")


def sim_log_marks(path: str):
    """返回 (Kit 日志起始的绝对时间, 最后一条 ext 的相对秒, 带时刻的行, 第一次向策略服务发观测的时间)。

    最后一项当作"仿真起来了"的时刻：和 agent2act 的 connection open 在 139 个历史回合上差 ±1 s，
    而且参考解回合没有 agent2act.jsonl，只有这个标记两种策略都有。"""
    carb = None
    last_ext = None
    payload = None
    rows: list[tuple[float, str]] = []
    try:
        with open(path, errors="replace") as fh:
            for line in fh:
                if carb is None:
                    m = CARB_RE.match(line)
                    if m:
                        carb = datetime.datetime.strptime(
                            m.group(1), "%Y-%m-%dT%H:%M:%SZ"
                        ).replace(tzinfo=datetime.timezone.utc).timestamp()
                        continue
                m = GAP_RE.match(line)
                if m:
                    rows.append((float(m.group(1)), m.group(2)[:90]))
                    if EXT_RE.match(line):
                        last_ext = float(m.group(1))
                elif payload is None:
                    m = PAYLOAD_RE.match(line)
                    if m:
                        payload = datetime.datetime.strptime(
                            m.group(1), "%Y-%m-%d %H:%M:%S"
                        ).replace(tzinfo=datetime.timezone.utc).timestamp()
    except FileNotFoundError:
        return None, None, [], None
    return carb, last_ext, rows, payload


def episode(ep_dir: str) -> dict | None:
    def read(name):
        try:
            with open(os.path.join(ep_dir, name)) as fh:
                return fh.read().strip()
        except OSError:
            return None

    start, end = read("start_epoch"), read("end_epoch")
    if not start:
        return None
    start = float(start)
    end = float(end) if end else None

    carb, last_ext, rows, payload = sim_log_marks(os.path.join(ep_dir, "sim.log"))
    ready = payload
    a2a = os.path.join(ep_dir, "agent2act.jsonl")
    if ready is not None:
        a2a = ""
    if a2a and os.path.exists(a2a):
        with open(a2a, errors="replace") as fh:
            for line in fh:
                if '"connection open"' not in line:
                    continue
                try:
                    rec = json.loads(line)
                except ValueError:
                    continue
                ts = rec.get("timestamp")
                if ts:
                    ready = datetime.datetime.fromisoformat(ts).timestamp()
                    break
    if ready is None:
        return None

    pre = (carb - start) if carb else None
    kit = last_ext
    scene = (ready - (carb + kit)) if (carb and kit is not None) else None
    return {
        "episode": os.path.basename(ep_dir.rstrip("/")),
        "start": start, "ready": ready, "end": end,
        "startup_s": ready - start, "pre_s": pre, "kit_s": kit, "scene_s": scene,
        "rows": rows,
    }


def costly_marks(rows: list[tuple[float, str]], top: int = 6) -> list[tuple[float, str]]:
    """Kit 启动里最贵的几步（相邻两条时刻之差）。"""
    out = []
    for i in range(len(rows) - 1):
        out.append((rows[i + 1][0] - rows[i][0], rows[i][1]))
    out.sort(reverse=True)
    return out[:top]


def med(values):
    values = [v for v in values if v is not None]
    return statistics.median(values) if values else float("nan")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--csv")
    args = ap.parse_args()

    rows: list[dict] = []
    for run in args.runs:
        eps = []
        for name in sorted(os.listdir(run)):
            path = os.path.join(run, name)
            if os.path.isdir(path):
                r = episode(path)
                if r:
                    r["run"] = os.path.basename(run.rstrip("/"))
                    eps.append(r)
        # 同机同时启动数：该回合启动期内，还有几个回合的启动期与之重叠
        for r in eps:
            r["co_starting"] = sum(
                1 for o in eps
                if o is not r and o["start"] < r["ready"] and o["ready"] > r["start"]
            )
            r["co_running"] = sum(
                1 for o in eps
                if o is not r and o["end"] and o["start"] <= r["start"] <= o["end"]
            )
        rows += eps

    if not rows:
        print("没有可用的回合", file=sys.stderr)
        return 1

    print(f"回合数 {len(rows)}")
    print(f"{'同时启动':>8} {'回合数':>5} {'启动合计':>8} {'pre':>7} {'kit':>7} {'scene':>7} {'同时在跑':>8}")
    buckets = [(0, 0), (1, 2), (3, 5), (6, 9), (10, 999)]
    for lo, hi in buckets:
        sel = [r for r in rows if lo <= r["co_starting"] <= hi]
        if not sel:
            continue
        label = f"{lo}" if lo == hi else f"{lo}-{hi if hi < 999 else '+'}"
        print(f"{label:>8} {len(sel):5d} {med(r['startup_s'] for r in sel):8.0f}s "
              f"{med(r['pre_s'] for r in sel):6.0f}s {med(r['kit_s'] for r in sel):6.0f}s "
              f"{med(r['scene_s'] for r in sel):6.0f}s {med(r['co_running'] for r in sel):8.0f}")

    slow = sorted((r for r in rows if r["kit_s"]), key=lambda r: -r["kit_s"])
    fast = sorted((r for r in rows if r["kit_s"]), key=lambda r: r["kit_s"])
    for label, r in (("最慢", slow[0]), ("最快", fast[0])):
        print(f"\nKit 启动{label}：{r['episode'][:50]} kit={r['kit_s']:.0f}s "
              f"（同时启动 {r['co_starting']}，同时在跑 {r['co_running']}）")
        for dt, what in costly_marks(r["rows"]):
            print(f"   +{dt:7.1f}s {what[:76]}")

    if args.csv:
        with open(args.csv, "w") as fh:
            fh.write("run,episode,start,startup_s,pre_s,kit_s,scene_s,co_starting,co_running\n")
            for r in rows:
                fh.write(",".join(str(r.get(k) if r.get(k) is not None else "") for k in
                                  ("run", "episode", "start", "startup_s", "pre_s", "kit_s",
                                   "scene_s", "co_starting", "co_running")) + "\n")
        print(f"\n写入 {args.csv}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
