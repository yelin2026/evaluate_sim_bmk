"""首页排行榜（12-15，老板：报告要有排行榜——一张表，行是模型，列是任务组）。

行 = 参评方（同组几次评测，peers.json 列成员，各自 headline.json 的 tasks {spec: [成功, 回合]}；没有 peers.json 时只有本报告一行），
     最上面固定一行“参考解”（创建 Task 时验收参考动作的成功次数，bmk_report.json 的 ref_all），说明任务本身做得成；
列 = 任务组（scene_view.task_cat 的类别）+ 总计；格子 = 严格成功 / 有效回合，颜色深浅 = 成功率，每列模型里最高的加粗。
点任务组展开组内逐个 Task 的同样一张表。名次按总计严格成功率；95% 区间（Wilson）重叠的标“误差内”。
"""
from __future__ import annotations

import html
import json
import math
from collections import defaultdict
from pathlib import Path

E = html.escape


def wilson(k, n, z=1.96):
    if not n:
        return (None, None)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def strip_code(name, code):
    """中文名里已带编号（“HRI-1 把物品递到人手里”）时去掉，免得和编号列重复。"""
    name = str(name)
    return name[len(code):].strip() if code and name.startswith(code) else name


def _pct(x):
    return "—" if x is None else f"{100 * x:.0f}%"


def bmk_meta(meta, valid):
    """(参考解每个 Task 的验收成功 / 次数, Task 编号)：bmk_report.json 的 ref_all（如 “8/8”）和 code，
    按回合的 task（= layouts[].genie_task）对到 spec。没有创建报告时两个都是空。"""
    rd = meta.get("bmk_create_report_dir")
    if not rd or not (Path(rd) / "bmk_report.json").exists():
        return {}, {}
    spec_of = {e["task"]: e["spec"] for e in valid}
    ref, code = {}, {}
    for b in json.load(open(Path(rd) / "bmk_report.json")):
        spec = next((spec_of[l["genie_task"]] for l in b.get("layouts") or [] if l.get("genie_task") in spec_of), None)
        if not spec:
            continue
        if b.get("code"):
            code[spec] = b["code"]
        s = str(b.get("ref_all") or b.get("ref") or "")
        if "/" in s:
            try:
                k, n = (int(x) for x in s.split("/", 1))
                ref[spec] = [k, n]
            except ValueError:
                pass
    return ref, code


def build(rows, task_cat):
    """rows: [{label, me, tasks: {spec: [k, n]}}] → 每行按任务组汇总，按总计成功率排名。"""
    cats = defaultdict(int)
    for r in rows:
        for s, (k, n) in r["tasks"].items():
            cats[task_cat.get(s, "其他")] += n
    order = sorted(cats, key=lambda c: (-cats[c], c))
    for r in rows:
        _agg(r, task_cat)
        r["rate"] = r["k"] / r["n"] if r["n"] else None
        r["ci"] = wilson(r["k"], r["n"])
    # 名次：先比总计成功率，相同再比过程分
    rows.sort(key=lambda r: (-(r["rate"] or 0), -(r.get("p") if r.get("p") is not None else -1), -r["k"]))
    return order


def _agg(r, task_cat):
    """按任务组汇总：by_cat {组: [成功, 回合, 进度和 或 None]}；k / n / p（总计过程分）。prog {spec: 平均进度} 没有就不出过程分。"""
    prog = r.get("prog") or {}
    bc = defaultdict(lambda: [0, 0, 0.0])
    for s, (k, n) in r["tasks"].items():
        c = bc[task_cat.get(s, "其他")]
        c[0] += k; c[1] += n
        c[2] = None if (c[2] is None or prog.get(s) is None) else c[2] + prog[s] * n
    r["by_cat"] = {c: v for c, v in bc.items()}
    r["k"] = sum(v[0] for v in bc.values()); r["n"] = sum(v[1] for v in bc.values())
    ps = [v[2] for v in bc.values()]
    r["p"] = (sum(ps) / r["n"]) if r["n"] and ps and all(x is not None for x in ps) else None


def _cell(k, n, best, ci, ref=False, prog=None, mode="stack", pbest=False):
    """mode=stack：一格两行（成功率 k/n，下面小字“过程 xx%”）；split：两格（成功率 | 过程分），各自按自己的值上色。"""
    if not n:
        return ("<td class='na gs'>—</td><td class='na pc'>—</td>" if mode == "split" else "<td class='na'>—</td>")
    p = k / n
    tip = f"{k}/{n}，95% 区间 {_pct(ci[0])}–{_pct(ci[1])}" if ci[0] is not None else f"{k}/{n}"
    pv = None if prog is None else prog / n
    if mode == "split":
        return (f"<td class='c gs{' best' if best else ''}{' ref' if ref else ''}' style='--a:{8 + 62 * p:.0f}%' title='{E(tip)}'>"
                f"<b>{_pct(p)}</b><span>{k}/{n}</span></td>"
                + (f"<td class='c pc{' best' if pbest else ''}' style='--a:{8 + 62 * pv:.0f}%' title='平均做到判定步骤的 {_pct(pv)}（成功算 100%）'><b>{_pct(pv)}</b></td>"
                   if pv is not None else "<td class='na pc'>—</td>"))
    return (f"<td class='c{' best' if best else ''}{' ref' if ref else ''}' style='--a:{8 + 62 * p:.0f}%' title='{E(tip)}'>"
            f"<b>{_pct(p)}</b><span>{k}/{n}</span>" + ("" if pv is None else f"<em>过程 {_pct(pv)}</em>") + "</td>")


def _table(rows, ref_row, cols, getter, col_title, first="参评方", mode="stack"):
    """cols: 列键；getter(row, col) → (k, n, 进度和 或 None)。"""
    if mode == "split":
        head = ("<thead><tr><th class='rk' rowspan='2'>名次</th><th rowspan='2'>" + E(first) + "</th>"
                + "".join(f"<th colspan='2' class='grp'>{col_title(c)}</th>" for c in cols) + "</tr><tr>"
                + "<th class='sub gs'>成功率</th><th class='sub pc'>过程分</th>" * len(cols) + "</tr></thead>")
    else:
        head = "<thead><tr><th class='rk'>名次</th><th>" + E(first) + "</th>" + "".join(f"<th>{col_title(c)}</th>" for c in cols) + "</tr></thead>"
    o = [f"<div class='tbl lbt {mode}'><table>" + head + "<tbody>"]
    best, pbest = {}, {}
    for c in cols:
        rs = [getter(r, c) for r in rows]
        vals = [x[0] / x[1] for x in rs if x[1]]
        best[c] = max(vals) if vals and len(rows) > 1 else None
        pv = [x[2] / x[1] for x in rs if x[1] and x[2] is not None]
        pbest[c] = max(pv) if pv and len(rows) > 1 else None
    if ref_row:
        o.append("<tr class='refrow'><td class='rk'>—</td><td>参考解（天花板）<small>创建 Task 时验收用的参考动作</small></td>"
                 + "".join(_cell(*getter(ref_row, c)[:2], False, (None, None), ref=True, prog=None, mode=mode) for c in cols) + "</tr>")
    for i, r in enumerate(rows):
        cells = []
        for c in cols:
            k, n, ps = getter(r, c)
            cells.append(_cell(k, n, best[c] is not None and n and abs(k / n - best[c]) < 1e-9 and best[c] > 0, wilson(k, n),
                               prog=ps, mode=mode,
                               pbest=pbest[c] is not None and n and ps is not None and abs(ps / n - pbest[c]) < 1e-9 and pbest[c] > 0))
        o.append(f"<tr class='{'me' if r.get('me') else ''}'><td class='rk'>{i + 1}</td><td>{E(r['label'])}"
                 + ("<small>本报告</small>" if r.get("me") and len(rows) > 1 else "") + "</td>" + "".join(cells) + "</tr>")
    o.append("</tbody></table></div>")
    return "".join(o)


CSS = """
.l4{--m0:#0b8a7a;--m1:#f47230;--m2:#257de0;--m3:#f2a600;--m4:#6a4ce2;--mx:#8b9694;display:grid;grid-template-columns:1fr 1.7fr 1fr 1fr;gap:14px;margin:10px 0}
@media(prefers-color-scheme:dark){:root:not([data-theme="light"]) .l4{--m0:#00a888;--m1:#e76624;--m2:#338ced;--m3:#d28e05;--m4:#9887ef}}:root[data-theme="dark"] .l4{--m0:#00a888;--m1:#e76624;--m2:#338ced;--m3:#d28e05;--m4:#9887ef}
.l4.wide{grid-template-columns:repeat(3,minmax(0,1fr))}.l4.wide .l4p.two2{order:1;grid-column:1/-1}.l4 *{min-width:0}
.l4 a.l4p{display:flex;flex-direction:column;background:var(--surface);border:1px solid var(--line);border-radius:14px;padding:16px 16px 12px;color:var(--fg);text-decoration:none;box-shadow:0 1px 2px rgb(0 0 0/.04);transition:transform .15s,box-shadow .15s,border-color .15s}
.l4 a.l4p:hover{transform:translateY(-3px);box-shadow:0 10px 24px rgb(0 0 0/.10);border-color:var(--accent)}.l4 a.l4p:focus-visible{outline:2px solid var(--accent);outline-offset:2px}
.l4 h3{display:block;font-size:19px;line-height:1.25}.l4 h3 small{display:block;font:500 13px/1.4 var(--f-body);color:var(--muted)}
.l4s{display:grid;gap:14px;flex:1}.l4s>div{display:flex;flex-direction:column}.l4s>div>ol{margin-top:auto}.l4s.two{grid-template-columns:1fr 1fr;gap:0}.l4s.two>div+div{border-left:1px solid var(--line);padding-left:16px}.l4s.two>div:first-child{padding-right:16px}.l4s p{margin:6px 0 12px;font-size:13px;line-height:1.5;color:var(--muted)}.l4s p b{color:var(--fg);font-size:14px}
.l4c{display:flex;justify-content:space-evenly;gap:8px;list-style:none;margin:0;padding:0}.l4c li{flex:0 1 84px;display:flex;flex-direction:column;align-items:center;text-align:center}
.l4c .t{position:relative;width:min(44px,100%);height:150px;margin-top:4px;border-radius:8px 8px 0 0;background:color-mix(in srgb,var(--m) 10%,var(--surface))}.l4c .t i{position:absolute;inset:auto 0 0;border-radius:8px 8px 0 0;background:linear-gradient(to top,var(--m),color-mix(in srgb,var(--m) 82%,white))}
.l4c .v{position:absolute;left:50%;transform:translateX(-50%);padding-bottom:3px;font:700 18px/1 var(--f-head);font-variant-numeric:tabular-nums;white-space:nowrap}.l4c .v small{font-size:.65em;font-weight:600}
.l4c .n{align-self:stretch;margin-top:0;padding-top:8px;border-top:2px solid var(--line);font-size:13px;line-height:1.35;overflow-wrap:break-word}.l4c .me .n{font-weight:700}.l4c .k{display:block;font-size:12px;font-weight:500;color:var(--muted)}.l4c .nov{position:absolute;inset:auto 0 8px;font-size:12px;line-height:1.3;color:var(--muted)}
.l4 .go{margin-top:12px;padding-top:9px;border-top:1px solid var(--line);font-size:13px;font-weight:600;color:var(--accent)}.l4 a:hover .go{text-decoration:underline;text-underline-offset:3px}
@media(max-width:960px){.l4,.l4.wide{grid-template-columns:repeat(2,minmax(0,1fr))}}@media(max-width:620px){.l4,.l4.wide{grid-template-columns:minmax(0,1fr)}.l4s.two>div+div{padding-left:10px}.l4s.two>div:first-child{padding-right:10px}.l4.wide .l4s.two{grid-template-columns:minmax(0,1fr);gap:18px}.l4.wide .l4s.two>div{padding:0!important;border:0!important}}@media(prefers-reduced-motion:reduce){.l4 a.l4p{transition:none}.l4 a.l4p:hover{transform:none}}

.lb-head{font-size:17px;line-height:1.65;margin:14px 0 6px}.lb-head b{font-size:19px}
.lbt table{border-collapse:separate;border-spacing:3px;min-width:0}.lbt th{font-size:12.5px;font-weight:600;color:var(--muted);text-align:center;padding:4px 6px;vertical-align:bottom}
.lbt td{padding:5px 8px;border-radius:6px;font-size:14px;white-space:nowrap}.lbt td small{display:block;color:var(--muted);font-size:11.5px;font-weight:400}
.lbt td.c{text-align:center;background:color-mix(in srgb,var(--ok) var(--a),var(--surface));min-width:4.6em}.lbt td.c b{display:block;font-weight:500}
.lbt td.c span{font-size:11.5px;color:var(--muted)}.lbt td.best b{font-weight:800}.lbt td.best b::after{content:" ★";color:var(--accent);font-size:11px}
.lbt td.ref{background:color-mix(in srgb,var(--muted) 14%,var(--surface))}.lbt td.na{text-align:center;color:var(--muted)}
.lbt tr.me td:nth-child(2){font-weight:700}.lbt .rk{text-align:center;width:3em;color:var(--muted)}.lbt tr.refrow td{font-style:normal}
.lbt th.tot,.lbt.stack td:last-child{border-left:2px solid var(--line)}
.lbt td.c em{display:block;font-style:normal;font-size:11.5px;color:var(--fg);margin-top:2px;border-top:1px dashed color-mix(in srgb,var(--muted) 40%,transparent);padding-top:2px}.lbt.split td.pc{background:color-mix(in srgb,var(--accent) var(--a),var(--surface))}.lbt.split td.na.pc{background:none}.lbt.split th.grp{border-bottom:1px solid var(--line)}.lbt.split th.sub{font-size:11px;font-weight:500}.lbt.split td.c{min-width:3.6em}.lbt.split table{border-spacing:0 3px}.lbt.split td.c,.lbt.split td.na{border-radius:0}.lbt.split th.grp,.lbt.split .gs{border-left:3px solid color-mix(in srgb,var(--fg) 55%,transparent)}.lbt.split .gs{padding-left:10px}.lbmode{margin:14px 0 4px;font-size:15px;color:var(--accent)}
details.lbd{margin:6px 0}details.lbd>summary{cursor:pointer;font-size:14px;padding:4px 0}
"""


# 首页四项总分（12-16 用户：一打开就知道测了哪几项、各自排第几；四张图，Subtask 里链式、隔离都给）
LAYER4 = [("Task", "任务成功率", "task", "task.html", [("task", None, "整件事从头到尾做成的比例")]),
          ("Subtask", "分步得分", "sub", "subtask.html",
           [("chain", "链式", "整个任务连着做，平均做到了百分之几的步骤"), ("iso", "隔离", "从某一步的起点开始，单独做好这一步的比例")]),
          ("Instruction", "单个动作成功率", "ins", "instruction.html", [("instruction", None, "抓、抬、开门等动作，轮到它时做成的比例")]),
          ("Capability", "能力平均分", "cap", "capability.html", [("capability", None, "{n_cap} 项能力得分的平均，各项同权")])]


def iso_steps(data_dir):
    """isolation.json → {任务|检查点: [成功, 次数]}，只取被测方（参考解、空动作对照不算）。没跑隔离返回 {}。"""
    f = Path(data_dir) / "isolation.json"
    if not f.exists():
        return {}
    out = {}
    for t, r in (json.load(open(f, encoding="utf-8")).get("tasks") or {}).items():
        for key, v in (r.get("steps") or {}).items():
            cid, dec = (key.split("|") + ["?"])[:2]
            if dec in ("model", "?") and v.get("n"):
                out[f"{t}|{cid}"] = [v["success"], v["n"]]
    return out


def layer_scores(rows):
    """[{label, me, layers, iso}] → {项: [(label, me, 得分, 95% 区间 | None)]（从高到低）}, {"n_cap", "n_iso"}。
    能力、隔离都只算各方都有的项 / 步骤，否则测得少的一方会占便宜。"""
    L = [(r["label"], bool(r.get("me")), r.get("layers") or {}, r.get("iso") or {}) for r in rows]
    common = lambda xs: sorted(set.intersection(*xs)) if xs else []   # noqa: E731
    caps = common([c for c in ({k for k, v in (l.get("capability") or {}).items() if isinstance(v, dict) and v.get("score") is not None} for _, _, l, _ in L) if c])
    isos = common([set(i) for *_, i in L if i])

    def one(key, l, iso):
        if key == "task":
            return (l.get("task") or {}).get("strict_sr"), (l.get("task") or {}).get("strict_ci")
        if key == "chain":
            return (l.get("subtask") or {}).get("progress"), None
        if key == "iso":
            if not isos or not iso:
                return None, None
            k, n = sum(iso[x][0] for x in isos), sum(iso[x][1] for x in isos)
            return k / n, list(wilson(k, n))
        if key == "instruction":
            return (l.get("instruction") or {}).get("cond_rate"), (l.get("instruction") or {}).get("cond_ci")
        v = [((l.get("capability") or {}).get(c) or {}).get("score") for c in caps]
        return (sum(v) / len(v) if v and None not in v else None), None
    out = {key: sorted([(n, me, *one(key, l, i)) for n, me, l, i in L], key=lambda t: (t[2] is None, -(t[2] or 0)))
           for *_, parts in LAYER4 for key, *_ in parts}
    return out, {"n_cap": len(caps), "n_iso": len(isos)}


def _model_colors(rows):
    """颜色跟着模型走，四张图一致：本报告的被测方固定第一色，其余按名字排；超过 5 个的用灰（柱子下面都有名字）。"""
    rest = sorted(r["label"] for r in rows if not r.get("me"))
    order = [r["label"] for r in rows if r.get("me")] + rest
    return {n: (f"--m{i}" if i < 5 else "--mx") for i, n in enumerate(order)}


def _ranked(xs, many, colors=None):
    """一组竖柱：从高到低，柱顶是得分，柱下是名次和名字；浅色满格 = 100%。"""
    o, prev, rank = ["<ol class='l4c'>"], None, 0
    for i, (name, me, v, ci) in enumerate(xs, 1):
        cls, col = (" class='me'" if me else ""), f"--m:var({(colors or {}).get(name, '--m0')})"
        if v is None:
            o.append(f"<li{cls} style='{col}'><div class='t'><span class='nov'>没有数据</span></div><div class='n'>" + ("<span class='k'>—</span>" if many else "") + f"{E(name)}</div></li>"); continue
        if prev is None or _pct(v) != _pct(prev):      # 显示出来一样就并列，免得两个 44% 分出先后
            rank = i
        prev = v
        tip = f"{name}：{100 * v:.1f}%" + (f"，95% 区间 {_pct(ci[0])}–{_pct(ci[1])}" if ci and ci[0] is not None else "")
        at = f"top:calc({100 - 100 * v:.1f}% + 7px);color:#0d1716" if v > .86 else f"bottom:{100 * v:.1f}%"      # 快满格时数字放进柱子里，不顶出去
        o.append(f"<li{cls} style='{col}' title='{E(tip)}'><div class='t'><i style='height:{100 * v:.1f}%'></i><span class='v' style='{at}'>{100 * v:.0f}<small>%</small></span></div>"
                 "<div class='n'>" + (f"<span class='k'>第 {rank} 名</span>" if many else "") + f"{E(name)}</div></li>")
    return "".join(o) + "</ol>"


def four_html(rows):
    """首页四张图：每项一张，整张可点进这一项的明细页；Subtask 一张里分链式、隔离两组。"""
    sc, cnt = layer_scores(rows)
    if all(x[2] is None for v in sc.values() for x in v):
        return ""
    many, colors = len(rows) > 1, _model_colors(rows)
    o = [f"<h2 style='margin-top:18px'>四项总分</h2><div class='l4{' wide' if len(rows) > 3 else ''}'>"]
    for en, zh, _color, href, parts in LAYER4:
        o.append(f"<a class='l4p{' two2' if len(parts) > 1 else ''}' href='{href}'><h3><small>{en}</small>{zh}</h3><div class='l4s{' two' if len(parts) > 1 else ''}'>"
                 + "".join(f"<div><p>{f'<b>{t}</b><br>' if t else ''}{E(desc.format(**cnt))}</p>{_ranked(sc[key], many, colors)}</div>" for key, t, desc in parts)
                 + f"</div><div class='go'>看 {en} 明细 →</div></a>")
    ov = []
    for key, nm in (("task", "Task"), ("iso", "Subtask 隔离"), ("instruction", "Instruction")):
        c = [x[3] for x in sc[key] if x[3] and x[3][0] is not None]
        if len(c) > 1 and not any(a[0] > b[1] or b[0] > a[1] for a in c for b in c):
            ov.append(nm)
    o.append("</div><p class='note' style='margin-bottom:16px'>" + ("名字加粗的是本报告的被测方。" if many else "") + "浅色满格是 100%。各项口径不同，只在同一组柱子里比。"
             + (f"{'、'.join(ov)}：各方的 95% 区间都重叠，名次差距在误差内。" if ov else "")
             + (f"隔离只算各方都跑过的 {cnt['n_iso']} 个步骤，不含每个任务的第一步（它的起点就是开局），所以不要直接拿它减链式。" if cnt["n_iso"] else "") + "</p>")
    return "".join(o)


def render(rows, task_cat, task_zh, ref_tasks=None, bmk_code=None, group=None, n_bmk=None, modes=("split",), part="home", split=True):
    """part：home = 首页（一句话结论 + 四项总分）；cat = Task 明细页的按任务类别对比表（12-16 起从首页挪过去）。split=False（任务少）：不分类，列直接是各 Task。"""
    """modes：格子样式，12-15 选定 split（一格两栏：成功率 | 过程分）；stack = 一格两行。"""
    """首页：一句话结论 + 排行榜 + 每个任务组可展开的逐个 Task 表。"""
    order = build(rows, task_cat)
    me = next((r for r in rows if r.get("me")), rows[0])
    cols = order + ["__total__"]
    ref_row = None
    if ref_tasks:
        ref_row = {"label": "参考解", "tasks": ref_tasks}
        _agg(ref_row, task_cat)

    def g(r, c):
        if c == "__total__":
            return r.get("k", 0), r.get("n", 0), (None if r.get("p") is None else r["p"] * r.get("n", 0))
        v = r.get("by_cat", {}).get(c, [0, 0, None])
        return v[0], v[1], (v[2] if len(v) > 2 else None)
    title = lambda c: "总计" if c == "__total__" else E(c)   # noqa: E731
    o = [f"<style>{CSS}</style>"]
    rank = rows.index(me) + 1
    sent = (f"<b>{E(me['label'])}</b> 在 {n_bmk or len(me['tasks'])} 个 Task、{me['n']} 个有效回合上完成 "
            f"<b>{me['k']}/{me['n']}（{_pct(me['rate'])}）</b>"
            + (f"，过程分 <b>{_pct(me['p'])}</b>（平均做到判定步骤的 {_pct(me['p'])}）" if me.get("p") is not None else ""))
    if len(rows) > 1:      # 12-16 用户：只留到名次；误差说明在四项总分图下面，强弱项在详情页
        sent += f"，{E(group or '同组')} {len(rows)} 个参评方中排第 <b>{rank}</b>"
    o.append(f"<p class='lb-head'>{sent}。</p>")
    o.append(four_html(rows))
    if part == "home":
        return "".join(o)
    o = [f"<style>{CSS}</style><h3 style='margin-top:6px'>各参评方对比：{'按任务类别' if split else '逐个任务'}</h3>"
         "<p class='note'>成功率 = 严格成功 / 有效回合；过程分 = 平均做到了判定步骤的百分之几（成功算 100%，"
             "所以过程分不会低于成功率，两者差得越多说明常常做了一半）。颜色越深越高；★ = 这一列参评方里最高。"
             f"鼠标停在格子上看 95% 区间：{'每组只有十几个回合' if split else '每个 Task 只有几个回合'}，两方区间重叠就是差距在误差内。名次按总计成功率，相同时按过程分。"
             "各 Task 判定步骤数不同，过程分适合同一" + ("组内" if split else "个 Task 内") + "比较。参考解只记了成败，没有过程分。</p>"]
    gt = lambda r, s: (*r["tasks"].get(s, [0, 0]), (None if (r.get("prog") or {}).get(s) is None else r["prog"][s] * r["tasks"].get(s, [0, 0])[1]))   # noqa: E731
    ttl = lambda s: (f"<a href='{__import__('bmk_cards').cat_file(task_cat.get(s, '其他'))}#bk-{E(s)}'>{E((bmk_code or {}).get(s) or '')}<br>{E(strip_code(task_zh.get(s, s), (bmk_code or {}).get(s)))}</a>")   # noqa: E731
    if not split:
        specs = sorted({s for r in rows for s in r["tasks"]}, key=lambda s: ((bmk_code or {}).get(s) or "", s))
        o.append(_table(rows, ref_row, specs + ["__total__"], lambda r, s: g(r, s) if s == "__total__" else gt(r, s),
                        lambda s: title(s) if s == "__total__" else ttl(s), mode=modes[0]))
        return "".join(o)
    for mi, mode in enumerate(modes):
        if len(modes) > 1:
            o.append(f"<h3 class='lbmode'>方案{'一二三'[mi]}：" + ("一格两行（成功率在上，过程分小字在下）" if mode == "stack" else "一格两栏（成功率 | 过程分）") + "</h3>")
        o.append(_table(rows, ref_row, cols, g, title, mode=mode))
    # 每个任务组展开到逐个 BMK
    o.append("<h3 style='margin-top:16px'>按任务组展开到逐个任务</h3><div>")
    for c in order:
        specs = sorted({s for r in rows for s in r["tasks"] if task_cat.get(s, "其他") == c},
                       key=lambda s: ((bmk_code or {}).get(s) or "", s))
        if not specs:
            continue
        k_, n_ = me["by_cat"].get(c, [0, 0])[:2]
        o.append(f"<details class='lbd'><summary><b>{E(c)}</b>：{len(specs)} 个 Task，本报告 {k_}/{n_}</summary>"
                 + _table(rows, ref_row, specs, gt, ttl, first="参评方", mode=modes[0]) + "</details>")
    return "".join(o) + "</div>"
