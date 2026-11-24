"""诊断层 D2：真值替换（O1–O5）结果分析。

做法（设计文档）：同一批用例（最好从失败前的存档开跑），对照组不开开关，其余每组只开一个开关（或指定组合）重跑；
机器人照常做物理动作，只把一个环节换成仿真真值。救回最多、且明显超出波动的开关就是主要瓶颈。

- 各组：成功率 + 95% Wilson 区间、平均进度分（任务卡；回合少时比成功率灵敏）、无效回合数（不计入）。
- 提升 = 本组成功率 − 对照组成功率，95% 区间用 Newcombe 混合 Wilson 法；区间下界 > 0 才判“是瓶颈”。
- O5（特权控制器）同时是可行性基线：它的成功率区间上界 < 0.5 时，这批用例记“场景不可行”，先修场景，不计入被测系统分数。

  python -m bmk.oracles <清单.jsonl>... [--out 报告.json] [--stages]
清单每行 {run_dir, config, task?, restore?}（tools/oracle_bench.sh 写的）；--stages 时对失败回合跑 D1 阶段打点，按组给失败归因。
"""
from __future__ import annotations

import argparse
import json
import math
from collections import Counter, defaultdict
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from .scoring import wilson
from .spec import local_path

NAMES = {"base": "对照（不开开关）", "O1": "O1 真值目标", "O2": "O2 真值站位", "O3": "O3 真值接触位姿",
         "O4": "O4 真值子目标序列", "O5": "O5 特权控制器"}
FEASIBLE_MIN = 0.5


def newcombe(k1: int, n1: int, k0: int, n0: int, z: float = 1.96) -> Tuple[float, float]:
    """两组成功率之差 p1 − p0 的 95% 区间（Newcombe 1998 方法 10，基于两组的 Wilson 区间）。"""
    if n1 == 0 or n0 == 0:
        return (-1.0, 1.0)
    p1, p0 = k1 / n1, k0 / n0
    l1, u1 = wilson(k1, n1, z)
    l0, u0 = wilson(k0, n0, z)
    d = p1 - p0
    lo = d - math.sqrt((p1 - l1) ** 2 + (u0 - p0) ** 2)
    hi = d + math.sqrt((u1 - p1) ** 2 + (p0 - l0) ** 2)
    return (max(-1.0, lo), min(1.0, hi))


def control_of(cfg: str, groups: Dict[str, dict]) -> Optional[str]:
    """一组的对照：已跑的组里、开关集合是它的真子集且开关最多的那组（O2 → base，O2+O1 → O2）。
    分步测瓶颈：先确认站位，再以 O2 为新对照找下一个。O5 不和别的组比（它是可行性基线）。"""
    if cfg in ("base", "O5"):
        return None
    sw = set(cfg.split("+"))
    best = None
    for c in groups:
        if c == cfg or c == "O5":
            continue
        cs = set() if c == "base" else set(c.split("+"))
        if cs < sw and (best is None or len(cs) > len(set() if best == "base" else set(best.split("+")))):
            best = c
    return best


def load_manifest(paths) -> List[dict]:
    rows = []
    for p in paths:
        for line in Path(p).read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            m = json.loads(line)
            rd = local_path(m["run_dir"])
            f = rd / "result.json"
            if not f.exists():
                rows.append({**m, "valid": False, "success": None, "progress": None})
                continue
            d = json.loads(f.read_text(encoding="utf-8"))
            r = d.get("result") if isinstance(d.get("result"), dict) else d
            rows.append({**m, "valid": d.get("valid", True) is not False, "success": bool(r.get("success")),
                         "progress": r.get("progress"), "first_failed_step": r.get("first_failed_step"),
                         "end_reason": r.get("end_reason")})
    return rows


def oracle_report(rows: List[dict], stages: Optional[Dict[str, dict]] = None) -> dict:
    """rows：load_manifest 的结果；stages：run_dir → D1 诊断（可选）。"""
    by: Dict[str, List[dict]] = defaultdict(list)
    invalid = Counter()
    for r in rows:
        if r["valid"]:
            by[r["config"]].append(r)
        else:
            invalid[r["config"]] += 1
    groups = {}
    for cfg, rs in by.items():
        k, n = sum(r["success"] for r in rs), len(rs)
        prog = [r["progress"] for r in rs if r.get("progress") is not None]
        g = {"name_zh": " + ".join(NAMES.get(c, c) for c in cfg.split("+")), "n": n, "success": k,
             "sr": round(k / n, 4), "ci95": [round(x, 4) for x in wilson(k, n)],
             "progress_mean": round(sum(prog) / len(prog), 4) if prog else None, "invalid": invalid[cfg],
             "first_failed_step": dict(Counter(r.get("first_failed_step") for r in rs if not r["success"]).most_common())}
        if stages:
            mods = Counter((stages.get(r["run_dir"]) or {}).get("module") for r in rs if not r["success"])
            mods.pop(None, None)
            g["failure_modules"] = dict(mods.most_common())
        groups[cfg] = g
    base = groups.get("base")
    verdicts = []
    for cfg, g in groups.items():
        ctl = control_of(cfg, groups)
        if ctl is None:
            continue
        c = groups[ctl]
        lo, hi = newcombe(g["success"], g["n"], c["success"], c["n"])
        g["control"] = ctl
        g["lift"] = round(g["sr"] - c["sr"], 4)
        g["lift_ci95"] = [round(lo, 4), round(hi, 4)]
        if g["progress_mean"] is not None and c["progress_mean"] is not None:
            g["progress_lift"] = round(g["progress_mean"] - c["progress_mean"], 4)
        g["bottleneck"] = lo > 0 and cfg != "O5"
        if g["bottleneck"]:
            verdicts.append(cfg)
    feasible = None
    if "O5" in groups:
        feasible = groups["O5"]["ci95"][1] >= FEASIBLE_MIN
    ranked = sorted((c for c in groups if c not in ("base", "O5")), key=lambda c: -groups[c].get("lift", 0))
    if feasible is False:
        summary = "O5 特权控制器也做不到：场景 / 资产 / 物理参数有问题，这批用例先修场景，不计入被测系统分数"
    elif not any("control" in g for g in groups.values()):
        summary = "没有对照组（base 或少开一个开关的组），只能看各组成功率，不能算提升"
    elif verdicts:
        top = max(verdicts, key=lambda c: groups[c]["lift"])
        ctl = groups[groups[top]["control"]]
        summary = "瓶颈（按提升排序）：" + "；".join(
            f"{groups[c]['name_zh']}（对照 {groups[groups[c]['control']]['name_zh']}，{groups[groups[c]['control']]['sr'] * 100:.0f}% → {groups[c]['sr'] * 100:.0f}%）"
            for c in sorted(verdicts, key=lambda c: -groups[c]["lift"]))
    else:
        need = _n_needed(base["sr"]) if base else _n_needed(0.0)
        summary = ("没有哪个开关的提升明显超出波动" + (f"；按对照组成功率，每组约需 {need} 回合才能分辨 30 个百分点的提升" if need else ""))
    return {"groups": groups, "bottlenecks": verdicts, "ranked_by_lift": ranked, "feasible": feasible, "summary": summary}


def _n_needed(p0: float, delta: float = 0.3) -> int:
    """每组多少回合，Newcombe 区间半宽才小于 delta（粗估：两组同为 p0 + delta/2 时）。"""
    for n in range(2, 501):
        k1, k0 = round((p0 + delta) * n), round(p0 * n)
        if newcombe(min(k1, n), n, k0, n)[0] > 0:
            return n
    return 500


def main(argv=None):
    ap = argparse.ArgumentParser(description="诊断层 D2：真值替换各组成功率、提升和瓶颈判断")
    ap.add_argument("manifests", nargs="+")
    ap.add_argument("--out")
    ap.add_argument("--stages", action="store_true", help="对失败回合跑 D1 阶段打点，按组给失败归因")
    a = ap.parse_args(argv)
    rows = load_manifest(a.manifests)
    st = None
    if a.stages:
        from .stages import diagnose_run
        st = {}
        for r in rows:
            if r["valid"] and not r["success"]:
                try:
                    st[r["run_dir"]] = diagnose_run(Path(r["run_dir"]))
                except (ValueError, FileNotFoundError) as e:
                    print(f"  阶段打点跳过 {r['run_dir']}：{e}")
    rep = oracle_report(rows, st)
    for cfg, g in rep["groups"].items():
        lift = (f"  比 {g['control']} 提升 {g['lift'] * 100:+.0f} [{g['lift_ci95'][0] * 100:+.0f}, {g['lift_ci95'][1] * 100:+.0f}]"
                if "lift" in g else "")
        print(f"{g['name_zh']:24s} {g['success']}/{g['n']} = {g['sr'] * 100:.0f}% [{g['ci95'][0] * 100:.0f}, {g['ci95'][1] * 100:.0f}]"
              + (f"  进度 {g['progress_mean']:.2f}" if g["progress_mean"] is not None else "") + lift
              + ("  ← 瓶颈" if g.get("bottleneck") else "") + (f"  无效 {g['invalid']}" if g["invalid"] else "")
              + (f"  失败归因 {g['failure_modules']}" if g.get("failure_modules") else ""))
    print(rep["summary"])
    if a.out:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text(json.dumps(rep, ensure_ascii=False, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
