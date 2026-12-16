"""总览页的一屏摘要、失败归属、评测可信度、效率与可部署性（12-08 用户：站在训模型的角度，报告要能快速看到结论，
看清强项和短板、各类别水平；分清哪些失败是模型的、哪些是评测器 / 执行器的；成绩可不可信；能不能部署）。
全部按本轮数据用规则算，不调大模型（诊断页 7.8 的结论才用大模型写）。"""
from __future__ import annotations

import html
from collections import Counter, defaultdict

E = html.escape
REJ_HEAVY = 0.3     # 执行器拒掉的候选占全部规划 ≥ 30%：这个回合受接口问题影响大


def _pct(x):
    return "—" if x is None else f"{100 * x:.0f}%"


def _rej_share(e):
    a = (e.get("diag") or {}).get("agent") or {}
    dec, rej = a.get("decisions", 0), a.get("rejected", 0)
    return rej / (dec + rej) if dec + rej else 0.0


def _online(e):
    oj = e.get("online_judge")
    return oj.get("success") if isinstance(oj, dict) else None


# ---------- 失败归属 ----------
OWNER = [
    ("model", "模型自己做错", "判定结束时没做成：没抓住、没放到位、谎报完成等，执行器正常执行了它的指令"),
    ("model_slow", "模型太慢，时限内没做完", "到了每回合墙钟上限还没做完；推理越慢越容易撞上（评测设置的墙钟上限也有影响）"),
    ("interface", "受执行器 / 接口影响大", f"≥ {100 * REJ_HEAVY:.0f}% 的规划被执行器拒掉（坐标系、超限、非法调用），或规划器连续出错被停；一部分要评测方 / 执行器修"),
    ("infra", "评测基础设施问题", "仿真或批跑出问题被停（不是模型的错，应补跑）"),
    ("judge", "判定存疑", "在线判定和离线重判不一致，或没有在线结果；需要人工看录像确认"),
]


def owner_of(e):
    if e["success"]:
        return None
    on = _online(e)
    if on is None or bool(on) != bool(e["success"]):
        return "judge"
    ec = e.get("end_class") or ""
    if ec in ("unfinished_other", "unfinished_segment", "unfinished_quota"):
        return "infra"
    if ec == "unfinished_planner" or _rej_share(e) >= REJ_HEAVY:
        return "interface"
    if ec == "unfinished_wall":
        return "model_slow"
    return "model"


def owners_html(valid, task_zh):
    fails = [e for e in valid if not e["success"]]
    c = Counter(owner_of(e) for e in fails)
    o = ["<h3>没成功的回合归谁</h3><p class='note'>先分清“模型的问题”和“评测器 / 执行器 / 仿真的问题”，模型团队只该改前者。"
         "按顺序判：判定存疑 → 基础设施 → 接口 → 时限 → 模型。</p><div class='tbl'><table><thead><tr><th>归属</th><th>回合</th><th>占没成功</th><th>怎么判的</th><th>例子</th></tr></thead><tbody>"]
    for k, name, how in OWNER:
        es = [e for e in fails if owner_of(e) == k]
        ex = "、".join(f"{task_zh.get(e['spec'], e['spec'])} {e['layout']}" for e in es[:3]) + (f" 等 {len(es)} 个" if len(es) > 3 else "")
        o.append(f"<tr><td><b>{E(name)}</b></td><td class='num'>{c[k]}</td><td class='num'>{_pct(c[k] / len(fails) if fails else None)}</td>"
                 f"<td class='note'>{E(how)}</td><td class='note'>{E(ex) or '—'}</td></tr>")
    o.append("</tbody></table></div>")
    fc = sum(1 for e in fails if e.get("end_reason") == "false_claim")
    if fc:
        o.append(f"<p class='note'>其中 {fc} 个回合是模型宣布“完成”时任务其实没做成（谎报完成），归在“模型自己做错”。</p>")
    return "".join(o), c


# ---------- 评测可信度 ----------
def trust_html(all_eps, valid, refs, mdd_task, mdd_all):
    n_all, n = len(all_eps), len(valid)
    agree = sum(1 for e in valid if _online(e) is not None and bool(_online(e)) == bool(e["success"]))
    no_on = sum(1 for e in valid if _online(e) is None)
    unf = sum(1 for e in valid if (e.get("end_class") or "").startswith("unfinished"))
    rej = [_rej_share(e) for e in valid]
    heavy = sum(1 for r in rej if r >= REJ_HEAVY)
    rows = [("有效回合", f"{n}/{n_all}", "仿真没起来、录像缺失等的回合不计分" if n < n_all else "全部有效", n == n_all or n / max(1, n_all) >= 0.95),
            ("在线判定与离线重判一致", f"{agree}/{n}" + (f"（{no_on} 个没有在线结果）" if no_on else ""),
             "两套判定口径相同；不一致的回合在“没成功的回合归谁”里标为判定存疑", agree >= 0.97 * n)]
    if refs:
        ok = sum(int(str(x).split("/")[0]) for x in refs.values() if "/" in str(x)); tot = sum(int(str(x).split("/")[1]) for x in refs.values() if "/" in str(x))
        rows.append(("参考解能做成（任务本身可行）", f"{ok}/{tot}", "创建 BMK 时读真值的参考解在参评布局上的验收结果", tot and ok == tot))
    rows += [("没做完被截断（不是做错）", f"{unf}/{n} = {_pct(unf / n if n else None)}",
              "截断多时，成功率是下限：给更多时间可能还能做成", unf / max(1, n) < 0.15),
             ("执行器拒绝占比 ≥ 30% 的回合", f"{heavy}/{n}", "这些回合的成绩混进了接口问题（坐标系、超限等），不全是模型能力", heavy / max(1, n) < 0.1),
             ("样本能分辨的差距", f"整体 {_pct(mdd_all)}，单任务 {_pct(mdd_task)}", "两个版本差距小于这个数时，看不出谁更好（见 Task 页统计口径）", (mdd_all or 1) <= 0.15)]
    o = ["<h3>这份成绩可信吗</h3><div class='tbl'><table><thead><tr><th>检查项</th><th>本轮</th><th>说明</th><th></th></tr></thead><tbody>"]
    ok_pill, warn_pill = "<span class='pill ok'>可信</span>", "<span class='pill warn'>注意</span>"
    for a, b, c, good in rows:
        o.append(f"<tr><td>{E(a)}</td><td class='num'>{E(b)}</td><td class='note'>{E(c)}</td><td>{ok_pill if good else warn_pill}</td></tr>")
    o.append("</tbody></table></div>")
    return "".join(o)


# ---------- 一屏摘要 ----------
def summary_html(valid, task_zh, cat, inst_rows, cap, mod_short, official_basic, ci, dut, page_task="task.html", ctrack=None, brief=False):
    """brief=True：只出强项 / 短板两栏（12-15 起放首页排行榜下面；一屏看懂整块不再出）。"""
    n = len(valid); k = sum(e["success"] for e in valid)
    by_t = defaultdict(list); by_c = defaultdict(list)
    for e in valid:
        by_t[e["spec"]].append(e); by_c[cat.get(e["spec"], "其他")].append(e)
    rate = lambda es: sum(x["success"] for x in es) / len(es)   # noqa: E731
    crow = sorted(((c, rate(es), es) for c, es in by_c.items()), key=lambda x: -x[1])
    good_t = sorted([(t, rate(es), es) for t, es in by_t.items() if rate(es) >= 0.6], key=lambda x: -x[1])
    strong = []
    if good_t:
        strong.append("稳定做成的任务：" + "、".join(f"{task_zh.get(t, t)}（{sum(x['success'] for x in es)}/{len(es)}）" for t, _, es in good_t[:4]))
    if crow and crow[0][1] > 0:
        strong.append(f"类别最好：{crow[0][0]} {sum(x['success'] for x in crow[0][2])}/{len(crow[0][2])}")
    # inst_rows：(原子动作, 样本, 原口径, 轮到的样本, 条件口径)；条件口径 = 轮到这一步时做成的比例（report_auto.atom_rates）
    hi_steps = sorted([r for r in inst_rows if r[4] is not None and r[3] >= 10 and r[4] >= 0.8], key=lambda r: -r[4])
    if hi_steps:
        strong.append("原子动作做得好：" + "、".join(f"{r[0]} {_pct(r[4])}" for r in hi_steps[:3]) + "（轮到这一步时的成功率）")
    caps = sorted([(cid, c) for cid, c in ((cap or {}).get("capabilities") or {}).items() if c.get("score") is not None], key=lambda x: -x[1]["score"])
    if caps and caps[0][1]["score"] >= 0.3:
        strong.append(f"能力分最高：{caps[0][1].get('name_zh', caps[0][0])} {caps[0][1]['score']:.2f}")
    if ctrack and ctrack.get("n"):
        strong.append(f"只看图答题（C 轨）答对 {ctrack['correct']}/{ctrack['n']}（{_pct(ctrack['accuracy'])}）：多数情况看得懂场景，失败多出在动手环节"
                      if (ctrack.get("accuracy") or 0) >= 0.75 else
                      f"只看图答题（C 轨）答对 {ctrack['correct']}/{ctrack['n']}（{_pct(ctrack['accuracy'])}）")
    zero_c = [c for c, r, _ in crow if r == 0]
    fails = [e for e in valid if not e["success"]]
    mods = Counter((e.get("diag") or {}).get("module") for e in fails if (e.get("diag") or {}).get("module"))
    weak = []
    if zero_c:
        weak.append("整类做不成：" + "、".join(f"{c}（0/{len(by_c[c])}）" for c in zero_c))
    if mods:
        weak.append("失败主要算在：" + "、".join(f"{mod_short.get(m, m)} {v} 个" for m, v in mods.most_common(3)) + f"（共 {len(fails)} 个没成功）")
    fc = sum(1 for e in fails if e.get("end_reason") == "false_claim")
    if fc:
        weak.append(f"谎报完成 {fc} 个回合：模型说做完了，实际没做成")
    if ctrack and ctrack.get("point_out_of_image") and ctrack.get("point_n") and ctrack["point_out_of_image"] / ctrack["point_n"] > 0.2:
        weak.append(f"指点题 {ctrack['point_out_of_image']}/{ctrack['point_n']} 个点落在图外：坐标按 0–1000 归一化答的，不是像素（接口格式不稳）")
    unf = sum(1 for e in valid if (e.get("end_class") or "").startswith("unfinished"))
    if unf:
        weak.append(f"没做完就被截断 {unf} 个回合（{_pct(unf / n)}）：太慢")
    if brief:
        return ("<div class='callout glance'><div class='gl-two'><div><p class='gl-h ok'>强项</p><ul>"
                + "".join(f"<li>{E(x)}</li>" for x in strong or ["本轮没有成功率 ≥ 60% 的任务"]) + "</ul></div>"
                + "<div><p class='gl-h bad'>短板</p><ul>" + "".join(f"<li>{E(x)}</li>" for x in weak or ["—"]) + "</ul></div></div></div>")
    lvl = ("基本不可用" if k / max(1, n) < 0.2 else "只能做简单任务" if k / max(1, n) < 0.5 else "大部分任务能做" if k / max(1, n) < 0.8 else "接近可用")
    o = ["<div class='callout glance'><h3>一屏看懂</h3>",
         f"<p class='gl-one'><b>{E(dut)}</b> 在 {len(by_t)} 个任务、{n} 个有效回合上严格成功 <b>{k}/{n}（{_pct(k / n if n else None)}）</b>，"
         f"官方总分 {_pct(official_basic)}（95% 区间 {_pct(ci[0])}–{_pct(ci[1])}）：<b>{lvl}</b>。</p>",
         "<div class='gl-two'><div><p class='gl-h ok'>强项</p><ul>" + "".join(f"<li>{E(s)}</li>" for s in strong or ["本轮没有成功率 ≥ 60% 的任务"]) + "</ul></div>",
         "<div><p class='gl-h bad'>短板</p><ul>" + "".join(f"<li>{E(s)}</li>" for s in weak) + "</ul></div></div>",
         "<p class='gl-h'>各类别整任务成功率</p><div class='gl-chips'>"]
    for c, r, es in crow:
        o.append(f"<a href='{page_task}' class='chip' style='--a:{12 + 60 * r:.0f}%'><b>{E(c)}</b><span>{sum(x['success'] for x in es)}/{len(es)} · {_pct(r)}</span></a>")
    atoms = [r for r in inst_rows if r[3]]
    if atoms:
        o.append("</div><p class='gl-h'>原子动作成功率（轮到这一步时做成的比例）</p>"
                 "<p class='note'>上面是整任务成功率，按任务类别算：一个任务要连续做对好几个原子动作，所以“抓取类”任务可能比“铰接类”低。"
                 "这里只看真正轮到这一步的样本，衡量动作本身；按全部样本算的原口径见 Instruction 页。</p><div class='gl-chips'>")
        for c, _n, raw, att, cond in atoms:
            ok = round(cond * att)
            o.append(f"<a href='instruction.html' class='chip' style='--a:{12 + 60 * cond:.0f}%'><b>{E(c)}</b><span>{ok}/{att} · {_pct(cond)}"
                     + (" · 样本少" if att < 10 else "") + "</span></a>")
    o.append("</div><p class='note'>点类别看 Task 页按类别 / 场景的明细；为什么失败见 Diagnosis 页，下一次迭代先改什么见 Diagnosis 7.9。</p></div>")
    return "".join(o)


# ---------- 效率与可部署性 ----------
def efficiency_html(valid, bridge):
    n = len(valid)
    inf_s = sum((e.get("agent2act") or {}).get("inference_s") or 0 for e in valid)
    calls = sum((e.get("agent2act") or {}).get("inference_ok") or 0 for e in valid)
    succ = [e for e in valid if e["success"]]
    wall = sum(e.get("wall_s") or 0 for e in valid); sim = sum(e.get("sim_s") or 0 for e in valid)
    cards = [("每次规划平均耗时", f"{inf_s / calls:.0f} s" if calls else "—", "真机上每次决策都要等这么久"),
             ("每回合规划次数", f"{calls / n:.0f}" if n else "—", "做一个任务要问模型几次"),
             ("墙钟 / 仿真时间", f"{wall / sim:.0f} 倍" if sim else "—", "推理时物理暂停；真机上没法暂停，倍数越大越难实时"),
             ("成功回合的仿真用时", f"{sum(e['sim_s'] for e in succ) / len(succ):.0f} s" if succ else "—", "机器人动作本身花的时间（不含推理）")]
    if bridge.get("out_tokens_total") and bridge.get("calls"):
        cards.append(("每次调用 token（输入 / 输出 / 思考）",
                      f"{bridge.get('in_tokens_total', 0) // bridge['calls']:,} / {bridge.get('out_tokens_total', 0) // bridge['calls']:,} / {bridge.get('thought_tokens_total', 0) // bridge['calls']:,}",
                      "按本机代理日志里的调用算"))
    return ("<h3>效率与可部署性</h3><div class='kpis'>" + "".join(
        f"<div><b>{E(v)}</b><span>{E(a)}</span><small>{E(c)}</small></div>" for a, v, c in cards) + "</div>")


CSS = """
.glance .gl-one{font-size:16px;line-height:1.6;margin:4px 0 10px}
.gl-two{display:grid;gap:12px;grid-template-columns:repeat(auto-fit,minmax(280px,1fr))}.gl-two ul{margin:2px 0;padding-left:1.2em;display:grid;gap:3px}
.gl-h{font-weight:700;margin:6px 0 2px}.gl-h.ok{color:var(--ok)}.gl-h.bad{color:var(--bad)}
.gl-chips{display:flex;flex-wrap:wrap;gap:6px}.gl-chips .chip{display:grid;padding:6px 10px;border-radius:6px;border:1px solid var(--line);text-decoration:none;color:var(--fg);
background:color-mix(in srgb,var(--ok) var(--a),var(--surface));min-width:7em}.gl-chips .chip span{font-size:12px;color:var(--muted)}
.kpis{display:grid;gap:10px;grid-template-columns:repeat(auto-fit,minmax(170px,1fr))}.kpis>div{background:var(--surface);border:1px solid var(--line);border-radius:8px;padding:10px 12px;display:grid;gap:2px}
.kpis b{font-family:var(--f-head);font-size:20px}.kpis span{font-size:13px}.kpis small{font-size:12px;color:var(--muted)}
.pill.ok{background:color-mix(in srgb,var(--ok) 18%,transparent);color:var(--ok)}.pill.warn{background:color-mix(in srgb,var(--warn) 22%,transparent);color:var(--fg)}
"""
