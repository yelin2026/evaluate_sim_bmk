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
        rows.append(("参考解能做成（任务本身可行）", f"{ok}/{tot}", "创建 Task 时读真值的参考解在参评布局上的验收结果", tot and ok == tot))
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


# ---------- 优势 / 不足 ----------
ATOM_GOOD = 0.7      # 原子动作轮到时做成 ≥ 70% 才算优势
MAX_ITEMS = 3


def pros_cons(valid, task_zh, cat, atoms, stuck, split, link):
    """详情页“本次测评结论”最前面的两栏（12-16 用户）。每栏最多 3 条，每条 = 结论 + 数据 + 明细 / 录像链接。
    不足只算模型自己的：owner_of 归到接口、基础设施、判定存疑的回合先剔除，没剔干净的写明个数。
    atoms：report_auto.atom_rates；stuck(e)：卡在哪（report_auto.fail_label）；link(spec, e, text)：录像链接（HTML）。返回 (优势, 不足)，都是 HTML。"""
    ATOM_MIN_N = 10      # 同 report_auto：轮到不足 10 次的动作不下结论
    by_t = defaultdict(list); by_c = defaultdict(list)
    for e in valid:
        by_t[e["spec"]].append(e); by_c[cat.get(e["spec"], "其他")].append(e)
    ok = lambda es: sum(bool(x["success"]) for x in es)   # noqa: E731
    more = lambda href, t: f" <a class='bl' href='{href}'>{t}</a>"   # noqa: E731
    vids = lambda es: " 录像：" + "、".join(link(e["spec"], e, f"{task_zh.get(e['spec'], e['spec'])} {e['layout']}") for e in es[:2])   # noqa: E731
    enough = [(c, r) for c, r in atoms.items() if r["att"] >= ATOM_MIN_N and r["cond"] is not None]
    pros, cons = [], []
    # 优势
    for c, r in sorted([x for x in enough if x[1]["cond"] >= ATOM_GOOD], key=lambda x: (-x[1]["cond"], -x[1]["att"]))[:2]:
        pros.append(f"<b>“{E(c)}”做得稳</b>：轮到这一步时，{r['att']} 次做成 {r['ok']} 次（{_pct(r['cond'])}）。" + more("instruction.html", "看明细"))
    if split:
        c, es = max(by_c.items(), key=lambda kv: (ok(kv[1]) / len(kv[1]), len(kv[1]))) if by_c else ("", [])
        if es and ok(es):
            low = "，但仍不到一半" if ok(es) / len(es) < 0.5 else ""
            pros.append(f"<b>“{E(c)}”类任务成功率最高</b>：整任务成功 {ok(es)}/{len(es)}（{_pct(ok(es) / len(es))}）{low}。" + more("task.html", "看明细"))
    else:
        good = sorted([(t, es) for t, es in by_t.items() if ok(es) / len(es) >= 0.6], key=lambda kv: -ok(kv[1]) / len(kv[1]))[:3]
        if good:
            pros.append("<b>多数回合能做成的任务</b>：" + "、".join(f"{link(t, None, task_zh.get(t, t))} {ok(es)}/{len(es)}" for t, es in good) + "。")
    # 不足
    fails = [e for e in valid if not e["success"]]
    own = [e for e in fails if owner_of(e) in ("model", "model_slow")]
    zero = []
    for k, es in (by_c if split else by_t).items():
        mine = sum(1 for e in es if owner_of(e) in ("model", "model_slow"))
        if not ok(es) and len(es) >= (5 if split else 1) and mine * 2 >= len(es):
            zero.append((k, len(es), len(es) - mine))
    if zero:
        zero.sort(key=lambda x: -x[1])
        oth = sum(z[2] for z in zero)
        nm = (lambda k: E(k)) if split else (lambda k: link(k, None, task_zh.get(k, k)))
        cons.append(f"<b>有{'整类' if split else ''}任务一次都没做成</b>：" + "、".join(f"{nm(k)} 0/{n}" for k, n, _ in zero[:4])
                    + (f" 等 {len(zero)} {'类' if split else '个'}" if len(zero) > 4 else "")
                    + (f"（其中 {oth} 个回合受接口或评测环境影响，不全怪模型）" if oth else "") + "。" + more("task.html", "看明细"))
    fc = [e for e in fails if owner_of(e) == "model" and e.get("end_reason") == "false_claim"]
    if fc:
        cons.append(f"<b>没做成却宣布“完成”</b>：{len(fc)} 个回合，占模型自己没做成的 {_pct(len(fc) / len(own))}。" + vids(fc))
    st = defaultdict(list)
    for e in own:
        st[stuck(e)].append(e)
    if st:
        k, es = max(st.items(), key=lambda kv: len(kv[1]))
        cut = len(fails) - len(own)
        cons.append(f"<b>最常卡在“{E(k)}”</b>：{len(own)} 个模型自己没做成的回合里有 {len(es)} 个"
                    + (f"（已剔除受接口、评测环境影响和判定存疑的 {cut} 个）" if cut else "") + "。" + more("diagnosis-7-2.html", "看归因"))
    for c, r in sorted([x for x in enough if x[1]["cond"] < 0.5], key=lambda x: x[1]["cond"]):
        cons.append(f"<b>“{E(c)}”轮到了也常做不成</b>：{r['att']} 次只做成 {r['ok']} 次（{_pct(r['cond'])}）。" + more("instruction.html", "看明细"))
    return pros[:MAX_ITEMS], cons[:MAX_ITEMS]


def pros_cons_html(pros, cons):
    ul = lambda xs, none: "<ul>" + "".join(f"<li>{x}</li>" for x in xs or [none]) + "</ul>"   # noqa: E731
    return ("<div class='gl-two'><div class='gl-box'><p class='gl-h ok'>优势</p>" + ul(pros, "本轮没有样本足够、做得稳的项目")
            + "</div><div class='gl-box'><p class='gl-h bad'>不足<small>（只算模型自己的问题）</small></p>" + ul(cons, "本轮没有归到模型自己的失败") + "</div></div>")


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
