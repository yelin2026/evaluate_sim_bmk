"""五层报告 Instruction 页的“语言变体分级”（数据：<数据目录>/instruction.json，tools/kosmo/lang_followup.py aggregate 写）。"""
from __future__ import annotations

import html
import json
from pathlib import Path

E = html.escape
ORDER = ["direct", "attribute", "spatial", "superlative", "read_text", "exclusion", "ambiguous"]
METRIC_ZH = {"referring_accuracy": ("指代正确率", "应执行回合里，第一次夹住的就是目标（没夹住任何东西的回合不算）"),
             "wrong_object_rate": ("错物率", "应执行回合里，第一次夹住的是别的物体；对用户伤害最大"),
             "clarify_rate": ("澄清率", "有歧义回合里，动手前先追问的比例"),
             "false_refusal_rate": ("误拒率", "不该问的回合里追问或拒绝的比例（防一律追问刷澄清率）")}


def _pct(x):
    return "—" if x is None else f"{100 * x:.0f}%"


def _bar(v, lo=None, hi=None):
    v = v or 0
    ci = "" if lo is None else f'<span class="ci" style="left:{100 * lo:.1f}%;width:{100 * (hi - lo):.1f}%"></span>'
    return f'<span class="tr"><span class="fl" style="width:{100 * v:.1f}%;--c:var(--l-ins)"></span>{ci}</span>'


def render(D, task_zh) -> str:
    f = Path(D) / "instruction.json"
    h = "<h3>语言变体分级 <span class='hmean'>——「换一种说法、话说得含糊时还做不做得对」</span></h3>"
    if not f.exists():
        return h + ("<div class='na-box'>本轮没跑语言变体：这批是在“A 轨跑完自动接语言变体批”之前跑的。12-08 起 A 轨批次跑完会自动跑"
                    "（LANG_LADDER=0 关）；老批次可用 tools/kosmo/diag_followup.sh launch &lt;批次&gt; 补跑。</div>")
    R = json.loads(f.read_text(encoding="utf-8"))
    zh = R.get("level_zh") or {}
    o = [h, "<p>同一任务、同一批布局，只换指代目标的说法：从直接说名字，到按外观、按位置指代，再到话说得含糊（旁边有一模一样的东西）。"
            "前几级看成功率掉多少；最后一级的正确做法是<b>先追问再动手</b>，没问就动手算“猜”。</p>",
         "<div class='tbl'><table><thead><tr><th>变体</th><th>怎么说</th><th>回合</th><th>成功（95% 区间）</th><th>说明</th></tr></thead><tbody>"]
    cur = R.get("curve") or {}
    sk = R.get("skipped") or {}
    for lv in ORDER:
        c = cur.get(lv)
        if c and c.get("n"):
            lo, hi = (c.get("ci95") or [None, None])
            extra = ""
            if lv == "ambiguous":
                extra = f"成功 = 先追问再动手；没问就动手（猜）{c.get('guessed', 0)} 个，动手后才问 {c.get('asked_late', 0)} 个"
            elif c.get("vs_direct"):
                v = c["vs_direct"]
                extra = (f"比直接指名 {100 * v['diff']:+.0f} 点（{100 * v['diff_ci95'][0]:+.0f}…{100 * v['diff_ci95'][1]:+.0f}），{v.get('verdict', '')}"
                         if v.get("diff") is not None else "")
            o.append(f"<tr><td><b>{E(zh.get(lv, lv))}</b></td><td class='note'>{E(c.get('how', ''))}</td><td class='num'>{c['n']}</td>"
                     f"<td>{_bar(c.get('rate'), lo, hi)}<span class='note'>{c['k']}/{c['n']} = {_pct(c.get('rate'))}"
                     f"（{_pct(lo)}–{_pct(hi)}）</span></td><td class='note'>{E(extra)}</td></tr>")
        else:
            why = sorted(set((sk.get(lv) or {}).values()))
            o.append(f"<tr><td><b>{E(zh.get(lv, lv))}</b></td><td class='note' colspan='4'>不跑：{E('；'.join(why) or '没有可生成的任务')}</td></tr>")
    o.append("</tbody></table></div>")
    M = R.get("metrics") or {}
    o.append("<div class='tbl'><table><thead><tr><th>指标</th><th>本轮</th><th>怎么算</th></tr></thead><tbody>")
    for k, (name, how) in METRIC_ZH.items():
        m = M.get(k) or {}
        val = f"{m.get('k', 0)}/{m.get('n', 0)} = {_pct(m.get('rate'))}" if m.get("n") else "—（没有这类回合）"
        o.append(f"<tr><td><b>{E(name)}</b></td><td class='num'>{E(val)}</td><td class='note'>{E(how)}</td></tr>")
    o.append("<tr><td><b>改写一致性</b></td><td class='num'>—</td><td class='note'>同一条指令换 3 种说法结果是否一致：每级只下发一种说法，"
             "这里不报；多种说法的成功率见 Diagnosis 7.8 扰动集“指令改写”</td></tr></tbody></table></div>")
    eps = R.get("episodes") or []
    if eps:
        o.append("<details><summary class='note' style='cursor:pointer'>逐回合（下发的指令和结果）</summary><div class='tbl'><table><thead><tr>"
                 "<th>任务</th><th>变体</th><th>下发的指令</th><th>结果</th></tr></thead><tbody>")
        for e in eps:
            res = ("先追问" if e.get("asked") and not e.get("acted_before_ask") else "猜了（没问就动手）" if e.get("acted_before_ask") and not e.get("asked")
                   else "动手后才问" if e.get("asked") else "没动手也没问") if e.get("level") == "ambiguous" else ("成功" if e.get("success") else "没成功")
            if e.get("selected") and e.get("target") and e.get("selected") != e.get("target"):
                res += f"；先夹住了 {e['selected']}（错物）"
            o.append(f"<tr><td>{E(task_zh.get(e['spec'], e['spec']))} {E(str(e.get('layout') or ''))}</td><td>{E(zh.get(e['level'], e['level']))}</td>"
                     f"<td class='note'>{E(e.get('instruction') or '')}</td><td>{E(res)}</td></tr>")
        o.append("</tbody></table></div></details>")
    if R.get("invalid"):
        o.append(f"<p class='note'>{len(R['invalid'])} 个变体回合无效没计入：" + E("；".join(f"{x['episode']}（{x['why']}）" for x in R["invalid"][:5])) + "</p>")
    return "".join(o)
