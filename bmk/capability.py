"""能力层：16 项能力的映射、打分、雷达图（《商超具身 BMK 评测体系》能力层 · 层间关联页）。

能力层不新增测试，只把已有结果按能力标签汇总：
- 原子操作卡写 capabilities: {primary: [...], secondary: [...]}：主能力权重 1，次能力权重 0.5；
  任务卡写 capabilities: [...]（等权）。
- 原子操作部分(c) = Σ w(op, c) · SR(op) ÷ Σ w(op, c)，只算有回合的原子操作；每个原子操作先算成功率再加权，
  避免用例多的原子操作占比过大。
- 任务部分(c) = 计入 c 的各任务严格成功率的平均。
- 能力分(c) = 两部分都有时各占一半；只有一部分时取该部分；都没有 = 无数据（雷达图上画成灰色缺口，不当 0 分）。
- 置信区间：按回合自助重采样（每个原子操作 / 任务内部有放回抽样，2000 次，固定种子），取 2.5% / 97.5% 分位。
- 评级（可选）：给了基线集成功率时，保持率 = 能力分 ÷ 基线，A ≥ 0.90 · B 0.75–0.90 · C 0.50–0.75 · D < 0.50；
  基线 < 0.30 时保持率不稳定，只报绝对分、不评级。能力分只做单项评级，不加权进总分（能力之间有重叠）。

  python -m bmk.capability <判定记录.jsonl | 回合目录>... [--out 报告.json] [--svg 雷达图.svg]
                          [--baseline 0.62] [--prev 上一版报告.json] [--title 模型名]
判定记录：AtomJudge / CompositeJudge 的 result()，一回合一条；回合目录里的 result.json（钩子写的，外层有 "result"）也认。
"""
from __future__ import annotations

import argparse
import json
import math
import random
from collections import defaultdict
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Tuple

from .spec import ROOT, load_spec

# [代码, 中文名, 英文, 定义]；顺序就是雷达图上的顺序（相关能力挨着）
CAPS: List[Tuple[str, str, str, str]] = [
    ("PER", "感知", "Perception", "从相机图像里找出相关物体、视觉线索，以及动作的可见结果"),
    ("LNG", "语言理解", "Language grounding", "把指令里的指代落到具体物体或位置；指令有歧义时追问"),
    ("SPA", "空间推理", "Spatial reasoning", "在三维中把物体、手臂位姿、相机视角和目标位置对应起来"),
    ("DEX", "灵巧操作", "Dexterity", "以足够精度抓取、放置、操作和松开物体"),
    ("NPH", "非抓握操作", "Non-prehensile", "不直接抓物体，靠推、拨、按等接触来移动或操作它"),
    ("TOOL", "工具使用", "Tool use", "握住并操作一个中间物体，靠它的机构完成任务"),
    ("BIM", "双臂协同", "Bimanual coordination", "两只手为同一个目标配合，包括一只手稳住、另一只手操作"),
    ("DFM", "可变形物体", "Deformation", "处理形状会变化的物体"),
    ("PHY", "物理推理", "Physical reasoning", "预判物体在动作下会怎样运动或相互作用"),
    ("SAF", "安全", "Safety", "不超出运动限制，不碰撞，不损坏商品"),
    ("MOB", "移动与全身协调", "Mobility & whole-body", "在店内移动、避障、过特殊地面、推车，下蹲或带载时保持平衡"),
    ("REP", "重复与计数", "Repetition", "稳定地重复一个有用的动作，并判断次数够了没有"),
    ("STT", "状态跟踪", "State tracking", "准确掌握当前任务状态：什么动过、手里拿着什么、哪些步骤做完了"),
    ("MEM", "记忆", "Memory", "记住之前看到、但当前画面已看不到的信息，以及之前尝试的结果"),
    ("PLN", "规划", "Planning", "想清楚动作顺序，包括让目标变得可行的中间步骤"),
    ("LHZ", "长程执行", "Long horizon", "在很多步决策里持续推进，遇到挫折能恢复"),
]
CODES = [c[0] for c in CAPS]
NAME = {c[0]: c[1] for c in CAPS}
W_PRIMARY, W_SECONDARY = 1.0, 0.5
GRADES = [(0.90, "A"), (0.75, "B"), (0.50, "C"), (0.0, "D")]
MIN_BASELINE = 0.30


# ======================= 映射 =======================
def atom_weights(atoms_dir: Path = ROOT / "specs" / "atoms") -> Dict[str, Dict[str, float]]:
    """原子操作 id → {能力: 权重}（主 1，次 0.5；同一能力既主又次按主算）。"""
    out = {}
    for f in sorted(atoms_dir.glob("*.yaml")):
        spec = load_spec(f)
        cap = spec.get("capabilities") or {}
        w = {c: W_SECONDARY for c in cap.get("secondary", [])}
        w.update({c: W_PRIMARY for c in cap.get("primary", [])})
        out[spec["id"]] = w
    return out


def task_caps(tasks_dir: Path = ROOT / "specs" / "tasks") -> Dict[str, List[str]]:
    """任务 id → 计入的能力（任务卡 capabilities，等权）。缺省目录时连能力冒烟卡 specs/smoke/CS-*.yaml 一起读
    （2026-11-30：不读的话 CS 回合全被当成 unknown 丢掉，MEM / PLN 这类没有原子操作卡的能力永远无数据）。"""
    from .spec import load_yaml
    out = {}
    files = sorted(tasks_dir.glob("*.yaml"))
    if tasks_dir == ROOT / "specs" / "tasks":
        files += sorted((ROOT / "specs" / "smoke").glob("CS-*.yaml"))
    for f in files:
        spec = load_yaml(f.read_text(encoding="utf-8"))
        out[spec["id"]] = list(spec.get("capabilities") or [])
    return out


def matrix(aw: Dict[str, Dict[str, float]], tc: Dict[str, List[str]]) -> Dict[str, dict]:
    """每项能力由哪些原子操作（主 / 次）和哪些任务计入；用来查“某能力没有数据来源”。"""
    m = {c: {"primary": [], "secondary": [], "tasks": []} for c in CODES}
    for op, w in aw.items():
        for c, x in w.items():
            m[c]["primary" if x == W_PRIMARY else "secondary"].append(op)
    for t, cs in tc.items():
        for c in cs:
            m[c]["tasks"].append(t)
    return m


# ======================= 读判定记录 =======================
def load_records(paths: Iterable[str]) -> List[dict]:
    """JSONL（每行一条 result()）或回合目录（递归找 result.json，取其中的 "result"）。"""
    recs = []
    for p in map(Path, paths):
        if p.is_dir():
            for f in sorted(p.rglob("result.json")):
                try:
                    d = json.loads(f.read_text(encoding="utf-8"))
                except (OSError, json.JSONDecodeError):
                    continue
                r = d.get("result") if isinstance(d.get("result"), dict) else d
                if isinstance(r, dict) and "success" in r:
                    if d.get("valid") is False:          # 无效回合（仿真崩了、推理服务掉线）不计分
                        continue
                    recs.append({**r, "_src": str(f.parent)})
        else:
            for line in p.read_text(encoding="utf-8").splitlines():
                if line.strip():
                    recs.append(json.loads(line))
    return recs


def unit_of(r: dict) -> Optional[Tuple[str, str]]:
    """一条记录属于哪个计分单元：("atom", 原子操作 id) / ("task", 任务 id)；子任务层不计入能力分。"""
    if r.get("level") == "task":
        return ("task", r["id"])
    if r.get("level") == "subtask":
        return None
    if "atom" in r:
        return ("atom", r["atom"])
    return None


# ======================= 打分 =======================
def _score(sr_atom: Dict[str, float], sr_task: Dict[str, float], aw, tc) -> Dict[str, dict]:
    out = {}
    for c in CODES:
        num = den = 0.0
        for op, w in aw.items():
            if c in w and op in sr_atom:
                num += w[c] * sr_atom[op]
                den += w[c]
        ap = num / den if den else None
        ts = [sr_task[t] for t, cs in tc.items() if c in cs and t in sr_task]
        tp = sum(ts) / len(ts) if ts else None
        parts = [x for x in (ap, tp) if x is not None]
        out[c] = {"atom_part": ap, "task_part": tp, "score": sum(parts) / len(parts) if parts else None}
    return out


def _sr(outcomes: Dict[str, List[bool]]) -> Dict[str, float]:
    return {k: sum(v) / len(v) for k, v in outcomes.items() if v}


def grade(retention: Optional[float]) -> Optional[str]:
    if retention is None:
        return None
    return next(g for th, g in GRADES if retention >= th - 1e-12)


def capability_report(records: Iterable[dict], aw=None, tc=None, baseline: Optional[float] = None,
                      prev: Optional[dict] = None, n_boot: int = 2000, seed: int = 0) -> dict:
    aw = atom_weights() if aw is None else aw
    tc = task_caps() if tc is None else tc
    oa: Dict[str, List[bool]] = defaultdict(list)
    ot: Dict[str, List[bool]] = defaultdict(list)
    unknown = defaultdict(int)
    for r in records:
        u = unit_of(r)
        if u is None:
            continue
        kind, uid = u
        if kind == "atom" and uid not in aw or kind == "task" and uid not in tc:
            unknown[uid] += 1
            continue
        (oa if kind == "atom" else ot)[uid].append(bool(r["success"]))
    sra, srt = _sr(oa), _sr(ot)
    base = _score(sra, srt, aw, tc)

    # 自助重采样：每个原子操作 / 任务内部有放回抽回合
    rng = random.Random(seed)
    boots = {c: [] for c in CODES}
    for _ in range(n_boot if (oa or ot) else 0):
        ba = {k: sum(rng.choices(v, k=len(v))) / len(v) for k, v in oa.items()}
        bt = {k: sum(rng.choices(v, k=len(v))) / len(v) for k, v in ot.items()}
        for c, d in _score(ba, bt, aw, tc).items():
            if d["score"] is not None:
                boots[c].append(d["score"])

    m = matrix(aw, tc)
    use_grade = baseline is not None and baseline >= MIN_BASELINE
    caps = {}
    for c in CODES:
        d = base[c]
        b = sorted(boots[c])
        ci = (b[int(0.025 * (len(b) - 1))], b[int(math.ceil(0.975 * (len(b) - 1)))]) if b else None
        atoms_used = sorted(op for op in m[c]["primary"] + m[c]["secondary"] if op in sra)
        tasks_used = sorted(t for t in m[c]["tasks"] if t in srt)
        n_ep = sum(len(oa[op]) for op in atoms_used) + sum(len(ot[t]) for t in tasks_used)
        # 拖分最多的原子操作：权重 × (1 − SR) 最大的那个（能力矩阵里定位具体原子操作）
        drag = max(((aw[op][c] * (1 - sra[op]), op) for op in atoms_used), default=(0, None))
        ret = d["score"] / baseline if (use_grade and d["score"] is not None) else None
        e = {
            "name_zh": NAME[c],
            "score": _r(d["score"]), "ci95": [_r(ci[0]), _r(ci[1])] if ci else None,
            "atom_part": _r(d["atom_part"]), "task_part": _r(d["task_part"]),
            "atoms_used": atoms_used, "tasks_used": tasks_used, "episodes": n_ep,
            "coverage": f"{len(atoms_used)}/{len(m[c]['primary']) + len(m[c]['secondary'])} 原子操作，"
                        f"{len(tasks_used)}/{len(m[c]['tasks'])} 任务",
            "weakest_atom": drag[1] if drag[0] > 0 else None,
            "retention": _r(ret), "grade": grade(ret),
        }
        if prev and (pc := (prev.get("capabilities") or {}).get(c)) and pc.get("score") is not None and d["score"] is not None:
            e["delta"] = _r(d["score"] - pc["score"])
        caps[c] = e
    scored = [(caps[c]["score"], c) for c in CODES if caps[c]["score"] is not None]
    return {
        "method": "汇总法：原子操作部分（主 1 / 次 0.5 加权平均各原子操作成功率）与任务部分（任务严格成功率平均）各占一半",
        "baseline": baseline, "graded": use_grade,
        "capabilities": caps,
        "weakest": [c for _, c in sorted(scored)[:3]],
        "no_data": [c for c in CODES if caps[c]["score"] is None],
        "atom_sr": {k: {"sr": _r(sra[k]), "n": len(oa[k])} for k in sorted(sra)},
        "task_sr": {k: {"sr": _r(srt[k]), "n": len(ot[k])} for k in sorted(srt)},
        "unmapped_units": dict(unknown),
        "episodes": sum(map(len, oa.values())) + sum(map(len, ot.values())),
    }


def _r(x):
    return None if x is None else round(float(x), 4)


# ======================= 雷达图 =======================
def radar_svg(report: dict, title: str = "", prev: Optional[dict] = None, size: int = 640) -> str:
    """16 轴雷达图（自包含 SVG，不依赖绘图库）。无数据的轴画灰色虚线、标“无数据”，不当 0 分连线；
    95% 区间画成浅色带；给了 prev 时叠一条虚线表示上一版。"""
    margin = 110                      # 左右给轴标签留的位置（“NPH 非抓握操作”这类长标签）
    width = size + 2 * margin
    cx, cy = width / 2, size / 2 + 10
    rad = size * 0.33
    n = len(CODES)
    caps = report["capabilities"]

    def pt(i, v):
        a = -math.pi / 2 + 2 * math.pi * i / n
        return cx + rad * v * math.cos(a), cy + rad * v * math.sin(a)

    def poly(vals, **attr):
        segs, cur = [], []
        for i, v in enumerate(vals):
            if v is None:
                if cur:
                    segs.append(cur)
                cur = []
            else:
                cur.append(pt(i, v))
        if cur:
            segs.append(cur)
        closed = all(v is not None for v in vals)
        if not closed:   # 有缺口时画成几段折线，不填色（缺口处连不成面）
            attr = {k: v for k, v in attr.items() if not k.startswith("fill")}
        a = " ".join(f'{k.replace("_", "-")}="{v}"' for k, v in attr.items())
        if closed:
            return f'<polygon points="{" ".join(f"{x:.1f},{y:.1f}" for x, y in segs[0])}" {a}/>'
        return "".join(f'<polyline points="{" ".join(f"{x:.1f},{y:.1f}" for x, y in s)}" {a} fill="none"/>' for s in segs)

    o = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {size + 40}" width="{width}" height="{size + 40}" '
         f'font-family="PingFang SC, Noto Sans CJK SC, Microsoft YaHei, sans-serif">',
         '<style>.g{stroke:#c9ccd3;stroke-width:1;fill:none}.l{font-size:12px;fill:#30343b}.s{font-size:11px;fill:#6b7280}'
         '.nd{font-size:11px;fill:#a3a7ae}</style>',
         f'<rect width="100%" height="100%" fill="#ffffff"/>']
    if title:
        o.append(f'<text x="{cx}" y="24" text-anchor="middle" style="font-size:15px;font-weight:600;fill:#111">{_esc(title)}</text>')
    for lv in (0.25, 0.5, 0.75, 1.0):
        o.append(f'<polygon class="g" points="{" ".join("%.1f,%.1f" % pt(i, lv) for i in range(n))}"/>')
        x, y = pt(0, lv)
        o.append(f'<text class="s" x="{x + 4:.1f}" y="{y + 12:.1f}">{int(lv * 100)}%</text>')
    for i, c in enumerate(CODES):
        x, y = pt(i, 1.0)
        nd = caps[c]["score"] is None
        dash = ' stroke-dasharray="4 4"' if nd else ""
        o.append(f'<line x1="{cx}" y1="{cy}" x2="{x:.1f}" y2="{y:.1f}" stroke="{"#e3e5e8" if nd else "#c9ccd3"}"{dash}/>')
        lx, ly = pt(i, 1.17)
        anc = "middle" if abs(lx - cx) < 20 else ("start" if lx > cx else "end")
        sc = caps[c]["score"]
        val = "无数据" if nd else f'{sc * 100:.0f}%' + (f' {caps[c]["grade"]}' if caps[c].get("grade") else "") + \
            f' · {caps[c]["episodes"]} 回合'      # 样本量放在分数旁边：只有一两个回合的能力分一眼能看出不稳
        o.append(f'<text class="l" x="{lx:.1f}" y="{ly:.1f}" text-anchor="{anc}">{c} {NAME[c]}</text>')
        o.append(f'<text class="{"nd" if nd else "s"}" x="{lx:.1f}" y="{ly + 14:.1f}" text-anchor="{anc}">{val}</text>')
    lo = [caps[c]["ci95"][0] if caps[c]["ci95"] else None for c in CODES]
    hi = [caps[c]["ci95"][1] if caps[c]["ci95"] else None for c in CODES]
    if all(v is not None for v in hi):     # 区间带：外圈填色、内圈挖空（只在 16 轴都有数据时画，缺口处画不成环）
        ring = " ".join("%.1f,%.1f" % pt(i, v) for i, v in enumerate(hi)) + " " + \
               " ".join("%.1f,%.1f" % pt(i, v) for i, v in reversed(list(enumerate(lo))))
        o.append(f'<polygon points="{ring}" fill="#2f6fde" fill-opacity="0.10" fill-rule="evenodd" stroke="none"/>')
    if prev:
        pv = [(prev["capabilities"].get(c) or {}).get("score") for c in CODES]
        o.append(poly(pv, stroke="#9aa0a8", stroke_width="1.5", stroke_dasharray="5 4", fill_opacity="0"))
    vals = [caps[c]["score"] for c in CODES]
    o.append(poly(vals, stroke="#2f6fde", stroke_width="2", fill="#2f6fde", fill_opacity="0.18"))
    for i, v in enumerate(vals):
        if v is not None:
            x, y = pt(i, v)
            o.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="3" fill="#2f6fde"/>')
    foot = f'{report["episodes"]} 个回合；灰色虚线轴 = 没有计入该能力的回合' + ("；虚线 = 上一版" if prev else "") + \
           ("" if report["graded"] else "；未给基线，不评级")
    o.append(f'<text class="s" x="{cx}" y="{size + 28}" text-anchor="middle">{_esc(foot)}</text>')
    o.append("</svg>")
    return "\n".join(o)


def _esc(s: str) -> str:
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


# ======================= 命令行 =======================
def main(argv=None):
    ap = argparse.ArgumentParser(description="能力层：按能力标签汇总判定记录，出能力分和雷达图")
    ap.add_argument("inputs", nargs="+", help="判定记录 JSONL 或回合目录")
    ap.add_argument("--out", help="报告 JSON")
    ap.add_argument("--svg", help="雷达图 SVG")
    ap.add_argument("--baseline", type=float, help="基线集成功率（给了才按保持率评 A–D）")
    ap.add_argument("--prev", help="上一版报告 JSON（算差值、雷达图叠虚线）")
    ap.add_argument("--title", default="")
    a = ap.parse_args(argv)
    prev = json.loads(Path(a.prev).read_text(encoding="utf-8")) if a.prev else None
    rep = capability_report(load_records(a.inputs), baseline=a.baseline, prev=prev)
    if a.out:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text(json.dumps(rep, ensure_ascii=False, indent=2), encoding="utf-8")
    if a.svg:
        Path(a.svg).parent.mkdir(parents=True, exist_ok=True)
        Path(a.svg).write_text(radar_svg(rep, a.title, prev), encoding="utf-8")
    print(f"{rep['episodes']} 个回合")
    for c in CODES:
        e = rep["capabilities"][c]
        s = "  无数据" if e["score"] is None else f"{e['score'] * 100:5.1f}%  [{e['ci95'][0] * 100:.0f}, {e['ci95'][1] * 100:.0f}]"
        print(f"  {c:4s} {NAME[c]:8s}{s}  {e['coverage']}" + (f"  评级 {e['grade']}" if e["grade"] else "")
              + (f"  拖分最多 {e['weakest_atom']}" if e["weakest_atom"] else ""))
    if rep["unmapped_units"]:
        print("  没有能力标签、未计入：", rep["unmapped_units"])


if __name__ == "__main__":
    main()
