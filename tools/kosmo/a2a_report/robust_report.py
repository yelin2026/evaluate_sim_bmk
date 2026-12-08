"""五层报告的“抗干扰与难例”一节：读 <数据目录>/robustness.json（tools/kosmo/robust_followup.py aggregate 写），返回 HTML。

  render(D, task_zh, num="") → str        num：小节编号（如 "5.2"），标题写成“<num> 抗干扰与难例 ——「…」”
没有 robustness.json 时返回一段说明（本轮没跑；A 轨批次跑完会自动跑，ROBUST=0 / CORNER=0 关闭）。
"""
from __future__ import annotations

import html
import json
from pathlib import Path

E = html.escape


def _p(x):
    return "—" if x is None else f"{100 * x:.0f}%"


def _diff(c):
    if not c or c.get("diff") is None:
        return "<td class='note'>—</td><td class='note'>—</td>"
    ci = c.get("diff_ci95") or [None, None]
    v = c.get("verdict") or "—"
    cls = {"明显下降": "bad", "明显上升": "ok"}.get(v, "")
    return (f"<td class='num'>{100 * c['diff']:+.0f} 点<br><span class='note'>（{100 * ci[0]:+.0f}…{100 * ci[1]:+.0f}）</span></td>"
            f"<td><span class='rv {cls}'>{E(v)}</span></td>")


def _row(name, how, c, ntask):
    if not c or not c.get("n"):
        return f"<tr><td><b>{E(name)}</b><br><span class='note'>{E(how)}</span></td><td colspan='5' class='note'>没有有效回合</td></tr>"
    return (f"<tr><td><b>{E(name)}</b><br><span class='note'>{E(how)}</span></td><td class='num'>{ntask}</td>"
            f"<td class='num'>{c['k']}/{c['n']} = {_p(c['sr'])}</td><td class='num'>{c['base_k']}/{c['base_n']} = {_p(c['base_sr'])}</td>"
            + _diff(c) + "</tr>")


STYLE = ("<style>.rv{font-size:12.5px;font-weight:600;padding:1px 8px;border-radius:4px;background:var(--sunk)}"
         ".rv.bad{background:color-mix(in srgb,var(--bad) 18%,transparent);color:var(--bad)}"
         ".rv.ok{background:color-mix(in srgb,var(--ok) 18%,transparent)}</style>")


def render(D: Path, task_zh: dict, num: str = "") -> str:
    D = Path(D)
    head = (f"<h3>{E(num) + ' ' if num else ''}抗干扰与难例 <span class='hmean'>——「换个说法、加点干扰、碰上难例还靠不靠得住」</span></h3>")
    f = D / "robustness.json"
    if not f.exists():
        return head + ("<div class='na-box'>本轮没跑扰动集和难例集：这批是在“A 轨批次跑完自动接扰动 / 难例批”之前跑的。"
                       "12-08 起 A 轨批次跑完会自动跑（ROBUST=0 关扰动集，CORNER=0 关难例集；老批次可用 "
                       "tools/kosmo/diag_followup.sh launch &lt;批次&gt; 补跑）。</div>")
    R = json.load(open(f, encoding="utf-8"))
    tz = lambda k: task_zh.get(k, k)   # noqa: E731
    o = [STYLE, head,
         "<p>每一组只改一样东西（指令说法、旁边的干扰物、物体和开局的位置、灯光，或一类难例），和<b>同一任务、同一批布局</b>的原始链式回合比成功率。"
         "差值区间整体在 0 以下才判“明显下降”；回合少时多数会是“没看出差别”，只说明没测出来，不等于真的不受影响。</p>"]
    dims = R.get("dims") or {}
    if dims:
        o.append("<h4>扰动集</h4><div class='tbl'><table><thead><tr><th>维度</th><th>任务</th><th>扰动后成功</th><th>原始（同布局）</th>"
                 "<th>差值（95% 区间）</th><th>判断</th></tr></thead><tbody>")
        for d, v in dims.items():
            o.append(_row(v.get("zh", d), v.get("how", ""), v.get("pooled"), len(v.get("tasks") or {})))
        o.append("</tbody></table></div>")
    cor = R.get("corner") or {}
    if cor:
        o.append("<h4>难例集（corner case）</h4><div class='tbl'><table><thead><tr><th>难例</th><th>任务</th><th>难例成功</th>"
                 "<th>原始（同布局）</th><th>差值（95% 区间）</th><th>判断</th></tr></thead><tbody>")
        for c, v in cor.items():
            o.append(_row(v.get("zh", c), v.get("how", ""), v.get("pooled"), len(v.get("tasks") or {})))
        o.append("</tbody></table></div>")
    # 逐任务明细
    o.append("<details><summary class='note' style='cursor:pointer'>逐任务明细（每个维度 / 难例在每个任务上的回合）</summary>"
             "<div class='tbl'><table><thead><tr><th>组</th><th>任务</th><th>布局</th><th>扰动后成功</th><th>原始（同布局）</th><th>回合</th></tr></thead><tbody>")
    for grp, title in ((dims, "扰动"), (cor, "难例")):
        for g, v in grp.items():
            for sp, t in sorted((v.get("tasks") or {}).items()):
                eps = "；".join(f"{e.get('layout')} {'成功' if e.get('success') else (e.get('end_reason') or '没成功')}"
                               + (f"（{e['note']}）" if e.get("note") else "") + ("，干扰物掉了" if e.get("fell") else "")
                               for e in t.get("episodes") or [])
                o.append(f"<tr><td>{E(title)}·{E(v.get('zh', g))}</td><td>{E(tz(sp))}</td><td>{E(' '.join(t.get('layouts') or []))}</td>"
                         f"<td class='num'>{t['k']}/{t['n']}</td><td class='num'>{t['base_k']}/{t['base_n']}</td><td class='note'>{E(eps)}</td></tr>")
    o.append("</tbody></table></div></details>")
    sk = [(v.get("zh", g), sp, why) for grp in (dims, cor) for g, v in grp.items() for sp, why in (v.get("skipped") or {}).items()]
    if sk:
        o.append("<details><summary class='note' style='cursor:pointer'>没跑的组合和原因（" + str(len(sk)) + " 项）</summary><ul class='note'>"
                 + "".join(f"<li>{E(a)} · {E(tz(sp))}：{E(w)}</li>" for a, sp, w in sk) + "</ul></details>")
    inv = R.get("invalid") or []
    if inv:
        o.append(f"<p class='note'>{len(inv)} 个回合不算（扰动没加上或判定无效）："
                 + E("；".join(f"{x['episode']}（{x['why']}）" for x in inv[:6])) + ("等" if len(inv) > 6 else "") + "。</p>")
    o.append(f"<p class='note'>{E(R.get('note', ''))}。隔离起点的扰动结果在 Subtask 页（隔离成功率按“原样 / 扰动”分开）。"
             f"批次：{E('、'.join(R.get('runs') or []))}。</p>")
    return "".join(o)
