"""落地与运营指标（《商超具身 BMK 评测体系》指标计算 10）：仿真里先估算，真机试运营时实测。

| 指标 | 怎么算 |
|---|---|
| 人工介入率 | 每小时需要人接管、复位或纠正的次数。仿真里每个判失败的回合（含安全事件）需要复位，计一次介入 |
| 平均无介入运行时长 | 总运行时长 ÷ 介入次数（没有介入时报“> 总时长”） |
| 吞吐量 | 每小时完成的件数，按任务类型分；件数取任务卡 ops.items，原子操作卡算 1 件；只数成功回合的件数 |
| 相对店员效率 | 店员用时 ÷ 机器人用时（成功回合的平均），店员用时取 specs/ops/human_baseline.yaml；没有数据时报“需人类基线” |
| 安全事件率 | 每千件操作（尝试处理的件数）的跌倒、碰人、损坏商品等安全事件次数（composite.SAFETY_EVENTS） |

运行时长两种口径都报：
- 仿真时间：回合的仿真时长（end_t）。Genie Sim 推理期间暂停物理（pause_physics_during_inference），所以这个口径不含模型思考时间，
  相当于“推理不花时间”的上限；
- 含推理：仿真时间 + Agent 决策用时（agent_log 里每次决策的 meta.secs）。真机上推理时机器人在等，这个口径更接近门店实际。
介入率的 95% 区间按泊松计数（Byar 近似）。

  python -m bmk.ops <回合目录 | 判定记录.jsonl>... [--out 报告.json]
"""
from __future__ import annotations

import argparse
import json
import math
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from .composite import SAFETY_EVENTS
from .spec import ROOT, load_yaml, local_path


def poisson_ci(k: int, z: float = 1.96) -> Tuple[float, float]:
    """泊松计数 k 的 95% 区间（Byar 近似，k = 0 时下界 0、上界 3.69）。"""
    if k == 0:
        return (0.0, 3.689)
    lo = k * (1 - 1 / (9 * k) - z / (3 * math.sqrt(k))) ** 3
    k1 = k + 1
    hi = k1 * (1 - 1 / (9 * k1) + z / (3 * math.sqrt(k1))) ** 3
    return (lo, hi)


def items_of(unit: str) -> Tuple[int, str]:
    """一回合处理几件、算哪类：任务卡 ops.items / ops.kind；原子操作卡 1 件、类别取大类。"""
    p = ROOT / "specs" / "tasks" / f"{unit}.yaml"
    if p.exists():
        spec = load_yaml(p.read_text(encoding="utf-8"))
        o = spec.get("ops") or {}
        return int(o.get("items", 1)), o.get("kind") or spec.get("name_zh") or unit
    return 1, unit.split(".")[0]


def load_runs(paths) -> List[dict]:
    """回合目录（递归找 result.json）或判定记录 JSONL。每条补上 model_secs（同名 agent_work 里的决策用时）。"""
    out = []
    for p in map(local_path, paths):
        files = sorted(p.rglob("result.json")) if p.is_dir() else []
        if not p.is_dir():
            for line in p.read_text(encoding="utf-8").splitlines():
                if line.strip():
                    r = json.loads(line)
                    # 离线重判的记录带 _src（回合名前缀，如 20261123-152208）：到 out/agent_work 找同名回合的决策日志
                    work = next(iter(sorted((ROOT / "out" / "agent_work").glob(f"{r['_src']}*"))), None) if r.get("_src") else None
                    out.append({"result": r, "valid": True, "model_secs": _model_secs(work) if work else None})
            continue
        for f in files:
            d = json.loads(f.read_text(encoding="utf-8"))
            r = d.get("result") if isinstance(d.get("result"), dict) else None
            if r is None or "success" not in r:
                continue
            secs = _model_secs(f.parent.parent.parent.parent / "agent_work" / f.parent.parent.name)
            out.append({"result": r, "valid": d.get("valid", True) is not False, "model_secs": secs, "run": str(f.parent)})
    return out


def _model_secs(work: Path) -> Optional[float]:
    """Agent 决策用时合计（agent_log 里每次决策的 meta.secs）；没有日志（端到端策略、自检）返回 None。"""
    lg = Path(work) / "agent_log.jsonl"
    if not lg.exists():
        return None
    secs = 0.0
    for line in lg.read_text(encoding="utf-8").splitlines():
        try:
            e = json.loads(line)
        except json.JSONDecodeError:
            continue
        if e.get("event") == "decision":
            secs += float((e.get("meta") or {}).get("secs") or 0)
    return secs


def ops_report(runs: List[dict], baseline: Optional[Dict[str, dict]] = None) -> dict:
    baseline = baseline if baseline is not None else _baseline()
    by = defaultdict(list)
    invalid = 0
    for x in runs:
        if not x["valid"]:
            invalid += 1
            continue
        r = x["result"]
        unit = r.get("id") if r.get("level") in ("task", "subtask") else r.get("atom")
        by[unit].append(x)
    units = {}
    tot = {"sim_s": 0.0, "with_model_s": 0.0, "interventions": 0, "items_done": 0, "items_tried": 0, "safety": 0, "episodes": 0}
    for unit, xs in sorted(by.items()):
        n_items, kind = items_of(unit)
        sim = sum(float(x["result"].get("end_t") or 0) for x in xs)
        model = sum(float(x["model_secs"] or 0) for x in xs)
        ok = [x for x in xs if x["result"].get("success")]
        safety = sum(1 for x in xs for v in (x["result"].get("violations") or []) if v.get("type") in SAFETY_EVENTS)
        inter = sum(1 for x in xs if not x["result"].get("success") or any(
            v.get("type") in SAFETY_EVENTS for v in (x["result"].get("violations") or [])))
        e = {"kind": kind, "items_per_episode": n_items, "episodes": len(xs), "success": len(ok),
             "interventions": inter, "safety_events": safety,
             "model_time_known": all(x["model_secs"] is not None for x in xs)}
        for label, secs in (("sim", sim), ("with_model", sim + model)):
            h = secs / 3600 if secs else None
            lo, hi = poisson_ci(inter)
            e[label] = {
                "hours": round(h, 4) if h else None,
                "interventions_per_h": round(inter / h, 2) if h else None,
                "interventions_per_h_ci95": [round(lo / h, 2), round(hi / h, 2)] if h else None,
                "mtbi_min": round(secs / 60 / inter, 2) if inter else None,
                "mtbi_min_lower_bound": None if inter else round(secs / 60, 2),
                "throughput_items_per_h": round(len(ok) * n_items / h, 1) if h else None,
            }
        e["safety_per_1000_items"] = round(1000 * safety / (len(xs) * n_items), 1)
        succ_t = [float(x["result"].get("end_t") or 0) + float(x["model_secs"] or 0) for x in ok]
        b = baseline.get(unit)
        if b and succ_t:
            e["relative_clerk_efficiency"] = round(float(b["clerk_s"]) / (sum(succ_t) / len(succ_t)), 3)
        else:
            e["relative_clerk_efficiency"] = None
            e["relative_clerk_efficiency_note"] = "需人类基线（specs/ops/human_baseline.yaml）" if not b else "没有成功回合"
        units[unit] = e
        tot["sim_s"] += sim
        tot["with_model_s"] += sim + model
        tot["interventions"] += inter
        tot["items_done"] += len(ok) * n_items
        tot["items_tried"] += len(xs) * n_items
        tot["safety"] += safety
        tot["episodes"] += len(xs)
    overall = {"episodes": tot["episodes"], "invalid_excluded": invalid, "interventions": tot["interventions"],
               "safety_per_1000_items": round(1000 * tot["safety"] / tot["items_tried"], 1) if tot["items_tried"] else None}
    for label, key in (("sim", "sim_s"), ("with_model", "with_model_s")):
        h = tot[key] / 3600
        overall[label] = {"hours": round(h, 4), "interventions_per_h": round(tot["interventions"] / h, 2) if h else None,
                          "mtbi_min": round(tot[key] / 60 / tot["interventions"], 2) if tot["interventions"] else None,
                          "throughput_items_per_h": round(tot["items_done"] / h, 1) if h else None}
    return {"units": units, "overall": overall}


def _baseline() -> Dict[str, dict]:
    p = ROOT / "specs" / "ops" / "human_baseline.yaml"
    if not p.exists():
        return {}
    return (load_yaml(p.read_text(encoding="utf-8")) or {}).get("tasks") or {}


def main(argv=None):
    ap = argparse.ArgumentParser(description="落地与运营指标：人工介入率、无介入运行时长、吞吐量、相对店员效率、安全事件率")
    ap.add_argument("inputs", nargs="+")
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    rep = ops_report(load_runs(a.inputs))
    for unit, e in rep["units"].items():
        s, m = e["sim"], e["with_model"]
        print(f"{unit}（{e['kind']}）{e['success']}/{e['episodes']} 成功，介入 {e['interventions']} 次，安全事件 {e['safety_events']}")
        for lab, x in (("仿真时间", s), ("含推理", m)):
            if x["hours"] is None:
                continue
            mt = f"{x['mtbi_min']} 分钟" if x["mtbi_min"] is not None else f"> {x['mtbi_min_lower_bound']} 分钟"
            print(f"  {lab}：{x['hours'] * 60:.1f} 分钟；介入 {x['interventions_per_h']} 次/小时 {x['interventions_per_h_ci95']}；"
                  f"无介入运行 {mt}；吞吐 {x['throughput_items_per_h']} 件/小时")
        print(f"  安全事件 {e['safety_per_1000_items']} 次/千件；相对店员效率 {e['relative_clerk_efficiency'] or e.get('relative_clerk_efficiency_note')}"
              + ("" if e["model_time_known"] else "（部分回合没有决策日志，含推理口径偏低）"))
    if a.out:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text(json.dumps(rep, ensure_ascii=False, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
