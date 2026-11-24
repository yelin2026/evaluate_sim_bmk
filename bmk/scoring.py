"""把判定记录汇总成各层指标（《商超具身 BMK 评测体系》第 2 页 · 指标计算）。

输入都是判定记录（AtomJudge / CompositeJudge 的 result()），一回合一条。

- wilson(k, n)                      成功率的 95% Wilson 区间
- pass_k(n, c, k)                   同一任务跑 n 次成功 c 次，连续 k 次全成功的概率
- task_report(records)              Task 层：各任务严格成功率、进度分、安全调整分、完成声明准确率；
                                    官方总分 = 各任务严格成功率等权平均，基础 / 长程分开报
- chain_rates(task_records)         链式模式：Task 回合里各子任务的条件成功率 SR(ST_i | 前一个子任务成功)
- composition_gap(sr_parts, sr)     组合差距 = Π 下层成功率 − 本层成功率（子任务对原子操作、任务对子任务）
"""
from __future__ import annotations

import math
from collections import defaultdict
from typing import Dict, Iterable, List, Optional, Tuple


def wilson(k: int, n: int, z: float = 1.96) -> Tuple[float, float]:
    if n == 0:
        return (0.0, 1.0)
    p = k / n
    d = 1 + z * z / n
    c = p + z * z / (2 * n)
    r = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return (max(0.0, (c - r) / d), min(1.0, (c + r) / d))


def pass_k(n: int, c: int, k: int) -> float:
    if k > n:
        raise ValueError("k 不能大于回合数 n")
    return math.comb(c, k) / math.comb(n, k)


def task_report(records: Iterable[dict], kinds: Optional[Dict[str, str]] = None) -> dict:
    """kinds：任务 id → basic / long_horizon（不给时全当 basic）。"""
    by: Dict[str, List[dict]] = defaultdict(list)
    for r in records:
        by[r["id"]].append(r)
    per = {}
    for tid, rs in sorted(by.items()):
        n = len(rs)
        k = sum(r["success"] for r in rs)
        claims = [r for r in rs if r.get("claim")]
        per[tid] = {
            "n": n, "strict_sr": k / n, "ci95": wilson(k, n),
            "progress": sum(r["progress"] for r in rs) / n,
            "safe_progress": sum(r["safe_progress"] for r in rs) / n,
            "safety_event_rate": sum(r["safety_event"] for r in rs) / n,
            "claim_accuracy": (sum(r["claim"]["correct"] for r in claims) / len(claims)) if claims else None,
            "recoveries_per_episode": sum(r.get("recoveries", 0) for r in rs) / n,
            "first_failed_steps": _top(r["first_failed_step"] for r in rs if not r["success"] and r["first_failed_step"]),
        }
    kinds = kinds or {}
    official = {}
    for kind in ("basic", "long_horizon"):
        srs = [v["strict_sr"] for t, v in per.items() if kinds.get(t, "basic") == kind]
        if srs:
            official[kind] = sum(srs) / len(srs)      # 等权：每个任务先算成功率再平均
    return {"tasks": per, "official": official}


def chain_rates(task_records: Iterable[dict]) -> Dict[str, dict]:
    """链式模式：Task 回合里按子任务分组（检查点 id 的第一段，去掉 #k），每组的子目标检查点（<组>.goal）
    是否达成；条件成功率 = 前一个组达成的回合里本组也达成的比例。"""
    stats: Dict[str, List[int]] = defaultdict(lambda: [0, 0])   # 组 → [前一组成功的回合数, 其中本组也成功的回合数]
    for r in task_records:
        groups: List[Tuple[str, bool]] = []
        for cp in r["checkpoints"]:
            if cp["id"].endswith(".goal") and cp["required"]:
                groups.append((cp["id"][:-5], cp["achieved_t"] is not None))
        prev_ok = True
        for gid, ok in groups:
            if prev_ok:
                stats[gid][0] += 1
                stats[gid][1] += int(ok)
            prev_ok = ok
    return {g: {"n": n, "conditional_sr": (k / n) if n else None} for g, (n, k) in stats.items()}


def composition_gap(sr_parts: Iterable[float], sr: float) -> float:
    """Π 下层成功率 − 本层实测成功率；越大说明问题越可能出在“串起来”上。"""
    return math.prod(sr_parts) - sr


def _top(items: Iterable[str], n: int = 3) -> List[Tuple[str, int]]:
    cnt: Dict[str, int] = defaultdict(int)
    for x in items:
        cnt[x] += 1
    return sorted(cnt.items(), key=lambda kv: -kv[1])[:n]
