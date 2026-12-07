"""五层报告的“组内对比”子页面（compare.html）：同组几次评测（不同模型，或同一模型的不同推理档）按五层各项指标逐项排名。
数据：各成员数据目录里的 headline.json（gen_report.py 每次生成时写，口径与报告各节相同）；成员列在 peers.json。
只放指标和名次，不放出错回合和视频（那些在各自报告的子页面里）。"""
import html
import math

E = html.escape


def pct(x, nd=0):
    return "—" if x is None else f"{100 * x:.{nd}f}%"


def num(x, nd=1, unit=""):
    return "—" if x is None else f"{x:,.{nd}f}{unit}"


def ranks(vals, higher=True):
    """并列同名次；None 不排。"""
    ok = sorted({v for v in vals if v is not None}, reverse=higher)
    return [None if v is None else 1 + sum(1 for u in vals if u is not None and (u > v if higher else u < v)) for v in vals] if ok else [None] * len(vals)


def overlap(cis):
    """几个 95% 区间是否两两有重叠（重叠 = 差异在误差内）。"""
    cis = [c for c in cis if c and None not in c]
    return any(a[0] <= b[1] and b[0] <= a[1] for i, a in enumerate(cis) for b in cis[i + 1:])


def g(r, path):
    x = r
    for k in path.split("."):
        x = (x or {}).get(k) if isinstance(x, dict) else None
    return x


# (层, 指标名, 取值路径, 越高越好, 格式, 区间路径, 说明)
METRICS = [
    ("Task", "官方总分 · 基础任务", "layers.task.official_basic", True, pct, "layers.task.basic_ci", "各任务严格成功率等权平均"),
    ("Task", "官方总分 · 长程任务", "layers.task.official_long", True, pct, None, ""),
    ("Task", "严格成功率（全部有效回合）", "layers.task.strict_sr", True, pct, "layers.task.strict_ci", "未完成也算没成功"),
    ("Task", "只算判完回合的成功率", "layers.task.sr_judged", True, pct, "layers.task.sr_judged_ci", "做完 /（做完 + 失败）"),
    ("Task", "安全调整分", "layers.task.safe_score", True, pct, None, "有安全事件的回合记 0"),
    ("Subtask", "平均进度分", "layers.subtask.progress", True, pct, None, "达成检查点占比"),
    ("Subtask", "检查点达成率", "layers.subtask.checkpoint_rate", True, pct, "layers.subtask.checkpoint_ci", "链式检查点合计"),
    ("Instruction", "单步达成率", "layers.instruction.rate", True, pct, "layers.instruction.rate_ci", "检查点按动作大类归并"),
    ("Capability", "平均能力分", "_cap_mean", True, pct, None, "各方都有分的能力取平均"),
    ("Diagnosis", "没成功回合占比", "_fail_share", False, pct, None, "越低越好"),
    ("Diagnosis", "自称完成但没做到", "layers.diagnosis.false_claim", False, lambda x: num(x, 0, " 回合"), None, "越低越好"),
    ("时间", "每回合墙钟", "layers.time.wall_s_per_ep", False, lambda x: num(None if x is None else x / 60, 1, " 分"), None, "越低越好"),
    ("时间", "每次决策用时", "layers.time.s_per_decision", False, lambda x: num(x, 1, " 秒"), None, "越低越好"),
    ("时间", "推理占墙钟", "layers.time.inference_share", False, pct, None, "越低越好"),
    ("安全", "安全事件", "layers.safety.events", False, lambda x: num(x, 0, " 回合"), None, "越低越好"),
]
LAYER_COLOR = {"Task": "task", "Subtask": "sub", "Instruction": "ins", "Capability": "cap", "Diagnosis": "dia"}


def _derive(rows):
    caps = [set((g(r, "layers.capability") or {}).keys()) for r in rows]
    common = set.intersection(*caps) if caps else set()
    for r in rows:
        sc = [g(r, f"layers.capability.{k}.score") for k in common]
        sc = [x for x in sc if x is not None]
        r["_cap_mean"] = sum(sc) / len(sc) if sc else None
        r["_fail_share"] = (r["n_valid"] - r["n_success"]) / r["n_valid"] if r.get("n_valid") else None


def _cell(v, fmt, rk, best, ci=None):
    """best=False（各方相同或数据不全）时不标名次。"""
    mark = "" if not best else (f"<span class='pill ok'>第 1</span> " if rk == 1 else (f"<span class='note'>第 {rk}</span> " if rk else ""))
    c = f"<br><span class='note'>区间 {pct(ci[0])}–{pct(ci[1])}</span>" if ci and None not in ci else ""
    return f"<td class='num'>{mark}{E(fmt(v))}{c}</td>"


def _table(rows, metrics, first_col="指标"):
    out = ["<div class='tbl'><table><thead><tr><th>层</th><th>" + first_col + "</th>"
           + "".join(f"<th>{E(r['label'])}{'<br><span class=note>本报告</span>' if r['me'] else ''}</th>" for r in rows)
           + "<th>差异</th></tr></thead><tbody>"]
    wins = [0] * len(rows)
    for lay, name, path, hi, fmt, cpath, why in metrics:
        vals = [r.get(path) if path.startswith("_") else g(r, path) for r in rows]
        rk = ranks(vals, hi)
        n_known = sum(v is not None for v in vals)
        tie = n_known > 1 and len({v for v in vals if v is not None}) == 1
        cis = [g(r, cpath) for r in rows] if cpath else None
        if n_known < 2:
            diff = "<span class='note'>数据不全</span>"
        elif tie:
            diff = "<span class='note'>相同</span>"
        elif cis and overlap(cis):
            diff = "<span class='pill warn'>误差内</span>"
        elif cis:
            diff = "<span class='pill ok'>区间分开</span>"
        else:
            diff = "<span class='note'>—</span>"
        if n_known > 1 and not tie:
            for i, x in enumerate(rk):
                wins[i] += x == 1
        col = LAYER_COLOR.get(lay)
        tag = f"<span class='lv' style='--l:var(--l-{col})'>{E(lay)}</span>" if col else E(lay)
        out.append(f"<tr><td>{tag}</td><td>{E(name)}" + (f"<br><span class='note'>{E(why)}</span>" if why else "") + "</td>"
                   + "".join(_cell(v, fmt, x, not tie and n_known > 1, (cis or [None] * len(rows))[i]) for i, (v, x) in enumerate(zip(vals, rk)))
                   + f"<td>{diff}</td></tr>")
    out.append("</tbody></table></div>")
    return "".join(out), wins


def render(rows, missing, same_tasks, group):
    """rows：各成员的 headline（含 label、me），已按官方总分排好。返回子页面正文 HTML。"""
    _derive(rows)
    o = []
    o.append(f"<p>同组：<b>{E(group)}</b>，{len(rows)} 次评测。各自的详细五层分析看各自报告；这里只比指标、排名次，"
             "不放出错回合和视频。名次相同的并列；“误差内”表示 95% 区间重叠，名次只作参考。</p>")
    if missing:
        o.append(f"<p class='note'>缺 {E('、'.join(missing))} 的结果（那份报告还没生成，生成后再生成一次本报告即可）。</p>")
    if not same_tasks:
        o.append("<p class='note'>各方测的任务集不同，下面的数只能粗比。</p>")
    # 成员
    o.append("<h3>参评</h3><div class='tbl'><table><thead><tr><th>评测</th><th>被测方</th><th>有效回合</th><th>成功</th><th>推理强度（调用次数）</th></tr></thead><tbody>")
    for r in rows:
        ef = g(r, "layers.time.efforts") or {}
        eft = "、".join(f"{k} {v:,}" for k, v in ef.items()) if isinstance(ef, dict) else E(str(ef))
        o.append(f"<tr><td>{E(r['label'])}{'（本报告）' if r['me'] else ''}</td><td>{E(r.get('dut', ''))}</td>"
                 f"<td class='num'>{r['n_valid']}</td><td class='num'>{r['n_success']}</td><td>{E(eft) or '—'}</td></tr>")
    o.append("</tbody></table></div>")
    # 总表
    t, wins = _table(rows, METRICS)
    o.append("<h3>五层指标逐项排名</h3>" + t)
    o.append("<p class='note'>领先项数（有差异的指标里排第 1 的个数）：" + "；".join(f"{E(r['label'])} {w}" for r, w in zip(rows, wins)) + "。</p>")
    # 逐任务
    tasks = sorted({k for r in rows for k in (g(r, "layers.task.per_task") or {})})
    if tasks:
        diff_rows, same = [], 0
        for k in tasks:
            vals = [g(r, f"layers.task.per_task.{k}") for r in rows]
            ks = [None if v is None else v["k"] / v["n"] if v["n"] else None for v in vals]
            if len({x for x in ks if x is not None}) <= 1:
                same += 1
                continue
            rk = ranks(ks, True)
            name = next((v.get("name") for v in vals if v), k)
            diff_rows.append(f"<tr><td>{E(str(name))}</td>" + "".join(
                "<td class='num'>—</td>" if v is None else
                f"<td class='num'>{'<b>' if x == 1 else ''}{v['k']} / {v['n']}{'</b>' if x == 1 else ''}<br><span class='note'>进度 {pct(v.get('progress'))}</span></td>"
                for v, x in zip(vals, rk)) + "</tr>")
        o.append(f"<h3>逐任务（Task）</h3><p class='note'>成功 / 回合；只列各方成功率不同的 {len(diff_rows)} 个任务，另有 {same} 个任务各方一样。"
                 "每任务只有 5 回合左右，单个任务的差别多半在误差内。</p>")
        if diff_rows:
            o.append("<div class='tbl'><table><thead><tr><th>任务</th>" + "".join(f"<th>{E(r['label'])}</th>" for r in rows)
                     + "</tr></thead><tbody>" + "".join(diff_rows) + "</tbody></table></div>")
    # 单步类别
    cats = sorted({c for r in rows for c in (g(r, "layers.instruction.by_cat") or {})})
    if cats:
        o.append("<h3>单步按动作大类（Instruction）</h3><div class='tbl'><table><thead><tr><th>动作大类</th>"
                 + "".join(f"<th>{E(r['label'])}</th>" for r in rows) + "</tr></thead><tbody>")
        for c in cats:
            vals = [g(r, "layers.instruction.by_cat").get(c) if g(r, "layers.instruction.by_cat") else None for r in rows]
            rates = [None if v is None else v.get("rate") for v in vals]
            rk = ranks(rates, True); tie = len({x for x in rates if x is not None}) <= 1
            o.append(f"<tr><td>{E(c)}</td>" + "".join("<td class='num'>—</td>" if v is None else
                     f"<td class='num'>{'<b>' if x == 1 and not tie else ''}{pct(v.get('rate'))}{'</b>' if x == 1 and not tie else ''}"
                     f"<span class='note'>（{v.get('n')}）</span></td>" for v, x in zip(vals, rk)) + "</tr>")
        o.append("</tbody></table></div>")
    # 能力
    capk = sorted({k for r in rows for k in (g(r, "layers.capability") or {})})
    if capk:
        o.append("<h3>能力分（Capability）</h3><div class='tbl'><table><thead><tr><th>能力</th>"
                 + "".join(f"<th>{E(r['label'])}</th>" for r in rows) + "<th>差异</th></tr></thead><tbody>")
        uncovered = [k for k in capk if all(not (g(r, f"layers.capability.{k}.episodes") or 0) for r in rows)]
        for k in capk:
            if k in uncovered:
                continue
            vals = [g(r, f"layers.capability.{k}") for r in rows]
            sc = [None if v is None else v.get("score") for v in vals]
            rk = ranks(sc, True); tie = len({x for x in sc if x is not None}) <= 1
            name = next((v.get("name") for v in vals if v), k)
            cis = [None if v is None else v.get("ci") for v in vals]
            diff = "<span class='note'>相同</span>" if tie else ("<span class='pill warn'>误差内</span>" if overlap(cis) else "<span class='pill ok'>区间分开</span>")
            o.append(f"<tr><td>{E(str(name))}</td>" + "".join("<td class='num'>—</td>" if v is None else
                     f"<td class='num'>{'<b>' if x == 1 and not tie else ''}{pct(v.get('score'))}{'</b>' if x == 1 and not tie else ''}"
                     f"<span class='note'>（{v.get('episodes')} 回合）</span></td>" for v, x in zip(vals, rk)) + f"<td>{diff}</td></tr>")
        o.append("</tbody></table></div>")
        if uncovered:
            o.append("<p class='note'>各方都没测到的能力（本组的卡不覆盖）：" + "、".join(
                E(str(next((g(r, f"layers.capability.{k}.name") for r in rows if g(r, f"layers.capability.{k}.name")), k))) for k in uncovered) + "。</p>")
    # 溯因：责任模块分布；各方都没有模块判定时（generative-sim-bmk 的卡多数如此）退回“首个失败环节”
    use_mod = all(g(r, "layers.diagnosis.module") for r in rows)
    key, title, col = (("layers.diagnosis.module", "没成功的回合怪谁（Diagnosis · 责任模块）", "责任模块") if use_mod else
                       ("layers.diagnosis.first_stage", "没成功的回合卡在哪一步（Diagnosis · 首个失败环节）", "首个失败环节"))
    mods = []
    for r in rows:
        for m in (g(r, key) or {}):
            if m not in mods:
                mods.append(m)
    if mods:
        tot = {m: sum((g(r, key) or {}).get(m, 0) for r in rows) for m in mods}
        mods.sort(key=lambda m: (m == "其他", -tot[m]))
        if len(mods) > 10:                     # 只列前 10 类，其余并进“其他”
            rest = [m for m in mods[9:]]
            for r in rows:
                d = dict(g(r, key) or {})
                d["其他"] = sum(d.pop(m, 0) for m in rest) + (d.pop("其他", 0) if "其他" not in rest else 0)
                r.setdefault("layers", {}).setdefault("diagnosis", {})[key.rsplit(".", 1)[1]] = d
            mods = mods[:9] + ["其他"]
        o.append(f"<h3>{E(title)}</h3><p class='note'>按没成功的回合计数，括号里是占本方没成功回合的比例。"
                 + ("" if use_mod else "本组的卡没有责任模块判定，这里按首个没达成的检查点所属环节归类。") + "</p>"
                 f"<div class='tbl'><table><thead><tr><th>{col}</th>" + "".join(f"<th>{E(r['label'])}</th>" for r in rows) + "</tr></thead><tbody>")
        for m in mods:
            o.append(f"<tr><td>{E(str(m))}</td>" + "".join(
                f"<td class='num'>{(g(r, key) or {}).get(m, 0)}"
                f"<span class='note'>（{pct((g(r, key) or {}).get(m, 0) / g(r, 'layers.diagnosis.n_failed')) if g(r, 'layers.diagnosis.n_failed') else '—'}）</span></td>"
                for r in rows) + "</tr>")
        o.append("</tbody></table></div>")
    return "\n".join(o)
