"""诊断层 D3：难度扫描找能力边界。

沿一条难度轴逐档加难（其余轴固定在最易档），每档跑若干回合，画成功率随难度变化的曲线，
读出成功率跌到 50% 时的难度值，作为能力边界（设计文档 D3）。

- 每档：成功率 + 95% Wilson 区间（无效回合不计）。
- 曲线：按“越往难越不升”做单调拟合（PAVA，按回合数加权），避免几档样本少时的锯齿把边界读乱。
- 边界：拟合曲线第一次跌破 50% 的两档之间线性插值；全程 ≥ 50% 记“比扫到的最难档还难”，全程 < 50% 记“比最易档还易”。
- 边界区间：每档成功率从 Jeffreys 后验 Beta(k+½, n−k+½) 抽样 2000 次，重拟合、重读边界，取 2.5% / 97.5% 分位；
  落在扫描范围外的比例单独报（每档回合少时这个比例会很大，说明边界还读不准）。

  python -m bmk.sweep <清单.jsonl>... [--harder up|down] [--out 报告.json] [--svg 曲线.svg] [--title ...]
清单每行 {run_dir, axis, value}（tools/sweep_bench.sh 写的）。--harder：数值变大是更难（up，缺省）还是更易（down）。
"""
from __future__ import annotations

import argparse
import json
import random
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

from .scoring import wilson
from .spec import local_path


def pava_nonincreasing(y: Sequence[float], w: Sequence[float]) -> List[float]:
    """加权保序回归：拟合值随下标单调不增（下标 = 从易到难）。"""
    blocks = [[yi, wi, 1] for yi, wi in zip(y, w)]
    i = 0
    while i < len(blocks) - 1:
        if blocks[i][0] < blocks[i + 1][0] - 1e-12:          # 违反不增：合并
            a, b = blocks[i], blocks[i + 1]
            tw = a[1] + b[1]
            blocks[i] = [(a[0] * a[1] + b[0] * b[1]) / tw if tw else (a[0] + b[0]) / 2, tw, a[2] + b[2]]
            del blocks[i + 1]
            i = max(i - 1, 0)
        else:
            i += 1
    out = []
    for v, _, n in blocks:
        out += [v] * n
    return out


def crossing(xs: Sequence[float], fit: Sequence[float], level: float = 0.5) -> Tuple[Optional[float], str]:
    """拟合曲线（xs 从易到难）第一次跌破 level 的位置。返回 (值, 状态)：inside / beyond_hardest / below_easiest。"""
    if fit[0] < level:
        return None, "below_easiest"
    for i in range(1, len(xs)):
        if fit[i] < level <= fit[i - 1]:
            f0, f1 = fit[i - 1], fit[i]
            t = (f0 - level) / (f0 - f1) if f0 != f1 else 0.5
            return xs[i - 1] + t * (xs[i] - xs[i - 1]), "inside"
    return None, "beyond_hardest"


def sweep_report(points: Dict[float, List[bool]], harder: str = "up", n_boot: int = 2000, seed: int = 0) -> dict:
    """points：难度值 → 各回合成功与否。"""
    xs = sorted(points, reverse=(harder == "down"))                  # 从易到难
    ks = [sum(points[x]) for x in xs]
    ns = [len(points[x]) for x in xs]
    sr = [k / n if n else 0.0 for k, n in zip(ks, ns)]
    fit = pava_nonincreasing(sr, ns)
    b, status = crossing(xs, fit)
    rng = random.Random(seed)
    boots, out_hi, out_lo = [], 0, 0
    for _ in range(n_boot):
        # 每档成功率从 Jeffreys 后验 Beta(k + ½, n − k + ½) 抽：每档回合少时区间如实变宽
        # （按回合有放回重采样在 n = 1 时永远抽到同一个结果，2026-11-24 底座前移扫描每档 1 回合，区间缩成一个点）
        s = [rng.betavariate(k + 0.5, n - k + 0.5) for k, n in zip(ks, ns)]
        bb, st = crossing(xs, pava_nonincreasing(s, ns))
        if st == "inside":
            boots.append(bb)
        elif st == "beyond_hardest":
            out_hi += 1
        else:
            out_lo += 1
    boots.sort()
    ci = [boots[int(0.025 * (len(boots) - 1))], boots[int(0.975 * (len(boots) - 1))]] if boots else None
    levels = [{"value": x, "n": n, "success": k, "sr": round(s, 4), "ci95": [round(v, 4) for v in wilson(k, n)],
               "fit": round(f, 4)} for x, n, k, s, f in zip(xs, ns, ks, sr, fit)]
    return {
        "harder": harder, "levels": levels,
        "boundary": None if b is None else round(b, 4), "boundary_status": status,
        "boundary_ci95": None if ci is None else [round(v, 4) for v in ci],
        "bootstrap_outside": {"beyond_hardest": round(out_hi / n_boot, 3), "below_easiest": round(out_lo / n_boot, 3)} if n_boot else None,
        "episodes": sum(ns),
    }


def load(paths) -> Tuple[str, Dict[float, List[bool]], int]:
    pts: Dict[float, List[bool]] = defaultdict(list)
    axis, invalid = None, 0
    for p in paths:
        for line in Path(p).read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            m = json.loads(line)
            axis = axis or m.get("axis")
            f = local_path(m["run_dir"]) / "result.json"
            if not f.exists():
                invalid += 1
                continue
            d = json.loads(f.read_text(encoding="utf-8"))
            if d.get("valid") is False:
                invalid += 1
                continue
            r = d.get("result") if isinstance(d.get("result"), dict) else d
            pts[float(m["value"])].append(bool(r.get("success")))
    return axis or "?", dict(pts), invalid


def curve_svg(rep: dict, axis: str, title: str = "", w: int = 640, h: int = 400) -> str:
    """成功率—难度曲线：每档的点和 95% 区间、单调拟合折线、50% 线和边界。"""
    L, R, T, B = 64, 44, 44, 56
    lv = rep["levels"]
    vals = [x["value"] for x in lv]
    lo, hi = min(vals), max(vals)
    span = (hi - lo) or 1.0
    X = lambda v: L + (v - lo) / span * (w - L - R)
    Y = lambda p: T + (1 - p) * (h - T - B)
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" '
         f'font-family="PingFang SC, Noto Sans CJK SC, Microsoft YaHei, sans-serif">',
         '<rect width="100%" height="100%" fill="#ffffff"/>',
         '<style>.a{stroke:#c9ccd3}.t{font-size:11px;fill:#6b7280}</style>']
    if title:
        o.append(f'<text x="{w / 2}" y="22" text-anchor="middle" style="font-size:14px;font-weight:600;fill:#111">{title}</text>')
    for p in (0, 0.25, 0.5, 0.75, 1.0):
        o.append(f'<line class="a" x1="{L}" x2="{w - R}" y1="{Y(p):.1f}" y2="{Y(p):.1f}"'
                 + (' stroke-dasharray="5 4" stroke="#9aa0a8"' if p == 0.5 else ' stroke-opacity="0.5"') + '/>')
        o.append(f'<text class="t" x="{L - 8}" y="{Y(p) + 4:.1f}" text-anchor="end">{int(p * 100)}%</text>')
    for v in vals:
        o.append(f'<text class="t" x="{X(v):.1f}" y="{h - B + 18}" text-anchor="middle">{v:g}</text>')
    harder = "→ 更难" if rep["harder"] == "up" else "← 更难"
    o.append(f'<text class="t" x="{(L + w - R) / 2}" y="{h - 12}" text-anchor="middle">{axis}（{harder}）</text>')
    pts = sorted(lv, key=lambda x: x["value"])
    o.append('<polyline fill="none" stroke="#2f6fde" stroke-width="2" points="'
             + " ".join(f"{X(x['value']):.1f},{Y(x['fit']):.1f}" for x in pts) + '"/>')
    for x in pts:
        cx = X(x["value"])
        o.append(f'<line x1="{cx:.1f}" x2="{cx:.1f}" y1="{Y(x["ci95"][0]):.1f}" y2="{Y(x["ci95"][1]):.1f}" stroke="#2f6fde" stroke-opacity="0.35" stroke-width="6"/>')
        o.append(f'<circle cx="{cx:.1f}" cy="{Y(x["sr"]):.1f}" r="4" fill="#2f6fde"/>')
        o.append(f'<text class="t" x="{cx + 7:.1f}" y="{Y(x["sr"]) - 6:.1f}">{x["success"]}/{x["n"]}</text>')
    if rep["boundary"] is not None:
        if rep.get("boundary_ci95"):            # 边界的 95% 区间画成浅红色带
            c0, c1 = sorted(X(v) for v in rep["boundary_ci95"])
            o.append(f'<rect x="{c0:.1f}" y="{T}" width="{max(c1 - c0, 1):.1f}" height="{h - B - T}" fill="#d1495b" fill-opacity="0.08"/>')
        bx = X(rep["boundary"])
        o.append(f'<line x1="{bx:.1f}" x2="{bx:.1f}" y1="{T}" y2="{h - B}" stroke="#d1495b" stroke-width="1.5"/>')
        ci = rep.get("boundary_ci95")
        o.append(f'<text x="{bx + 5:.1f}" y="{T + 12}" style="font-size:12px;fill:#d1495b">边界 {rep["boundary"]:g}'
                 + (f'（95% 区间 {ci[0]:g}–{ci[1]:g}）' if ci else "") + '</text>')
    else:
        msg = {"beyond_hardest": "扫到的最难档成功率仍 ≥ 50%，边界在更难处", "below_easiest": "最易档成功率已 < 50%，边界在更易处"}
        o.append(f'<text x="{w / 2}" y="{T + 12}" text-anchor="middle" style="font-size:12px;fill:#d1495b">{msg[rep["boundary_status"]]}</text>')
    o.append("</svg>")
    return "\n".join(o)


def main(argv=None):
    ap = argparse.ArgumentParser(description="诊断层 D3：难度扫描，读出成功率跌到 50% 的能力边界")
    ap.add_argument("manifests", nargs="+")
    ap.add_argument("--harder", choices=["up", "down"], default="up", help="数值变大是更难（up）还是更易（down）")
    ap.add_argument("--out")
    ap.add_argument("--svg")
    ap.add_argument("--title", default="")
    a = ap.parse_args(argv)
    axis, pts, invalid = load(a.manifests)
    if not pts:
        raise SystemExit(f"清单里没有读得到的回合（{invalid} 个读不到或无效）：检查 run_dir 路径")
    rep = {"axis": axis, "invalid": invalid, **sweep_report(pts, a.harder)}
    for x in rep["levels"]:
        print(f"  {axis} = {x['value']:g}: {x['success']}/{x['n']} = {x['sr'] * 100:.0f}% [{x['ci95'][0] * 100:.0f}, {x['ci95'][1] * 100:.0f}]  拟合 {x['fit'] * 100:.0f}%")
    if rep["boundary"] is not None:
        ci = rep["boundary_ci95"]
        print(f"能力边界（成功率 50%）：{axis} ≈ {rep['boundary']:g}" + (f"，95% 区间 [{ci[0]:g}, {ci[1]:g}]" if ci else "")
              + f"；重采样里落在范围外 {rep['bootstrap_outside']}")
    else:
        print({"beyond_hardest": "扫到的最难档成功率仍 ≥ 50%，边界在更难处", "below_easiest": "最易档成功率已 < 50%，边界在更易处"}[rep["boundary_status"]])
    if invalid:
        print(f"无效回合 {invalid}（不计）")
    if a.out:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text(json.dumps(rep, ensure_ascii=False, indent=2), encoding="utf-8")
    if a.svg:
        Path(a.svg).parent.mkdir(parents=True, exist_ok=True)
        Path(a.svg).write_text(curve_svg(rep, axis, a.title), encoding="utf-8")


if __name__ == "__main__":
    main()
