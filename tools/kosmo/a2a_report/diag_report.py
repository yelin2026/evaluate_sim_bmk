"""五层报告 07 节（Diagnosis 溯因）的页面部分：gen_report.py 调 render(...)，数据来自 episodes.jsonl 里每回合的 "diag"
（tools/kosmo/a2a_report/diag_data.py 在 a2a_report_data.py 里算）。规则、措辞在 diag_data.py；这里只排版。

07 节结构（对应 docs/eval_framework.md 诊断层 D1–D3）：
  7.1 溯因方法与工作量        三层归因（现象 → 执行阶段 → 责任模块）、三类证据、本轮核对了多少帧 / 决策 / 合爪
  7.2 责任模块分布            没成功回合按责任模块；任务 × 模块交叉表；按判定检查点的现象归因（原表）
  7.3 执行阶段漏斗（D1）      每个任务各执行阶段到达的回合数，首个失败阶段落在哪
  7.4 逐回合溯因卡            每个没成功的回合：一句话结论、阶段条、时间线图、证据要点、模型当时的原话
  7.5 跨回合行为指标          抓空、误判抓空、滑脱后察觉、执行器拒绝、带物移动、决策粒度
  7.6 专题                    开微波炉门角曲线；跌倒前状态
  7.7 能力上限与边界（D2/D3） 有 diag_d2d3.json（tools/kosmo/diag_bench_report.py）时给实测：各真值开关的成功率、提升及区间、
                              是否瓶颈，O5 可行性，开局距离扫描的成功率曲线和能力边界；没有时只给补跑方案
"""
import html
from collections import Counter, defaultdict

E = html.escape
MOD_ZH = {"perception": "感知", "stance": "站位", "grasp_plan": "抓取规划", "control": "控制", "whole_body": "全身协调",
          "planning": "任务规划", "efficiency": "决策效率", "monitoring": "执行监控"}
MOD_DEF = {
    "perception": "找目标、判断手里有没有东西、看清相对位置出错（例：已经抓住却判断“合空了”松手）",
    "stance": "底盘停的位置不对：手臂够不着（逆解不收敛）或机身挡住门 / 物体的运动",
    "grasp_plan": "选的抓法、夹爪位姿不对，合爪抓空",
    "control": "执行中抓不牢、滑脱；门拉开后没保持住",
    "whole_body": "底盘和手臂配合出问题：拿着东西开底盘时掉落、急转 / 碰撞导致跌倒",
    "planning": "步骤、落点、路线选错（例：离目标很远就松手）",
    "efficiency": "每次决策推进太少，时限内做不完（门还在开、瓶还在放）",
    "monitoring": "东西掉了没察觉，继续执行原计划（次要责任，和主模块一起记）",
}
MOD_COLOR = {"perception": "#4338ca", "stance": "#a16207", "grasp_plan": "#0f6e64", "control": "#be123c", "whole_body": "#9a3412",
             "planning": "#7c3aed", "efficiency": "#0369a1", "monitoring": "#64748b"}
# 时间线的标记：图里和图例用同一份定义（形状 + 颜色），保证上下一致；每种事件颜色不同
MARK = {
    "decision": ("规划决策", "var(--accent)", "tick"),
    "reject": ("执行器拒绝", "#d97706", "circle"),
    "hold": ("物体在手里", "var(--ok)", "bar"),
    "empty": ("合爪抓空", "var(--bad)", "cross"),
    "slip": ("滑脱", "var(--bad)", "diamond"),
    "release": ("主动张开夹爪松手", "#7c3aed", "diamond"),
    "fall": ("跌倒", "var(--bad)", "fall"),
    "checkpoint": ("检查点达成", "#2563eb", "triangle"),
    "door": ("门角度", "#0891b2", "line"),
}


def mark_svg(kind, cx, cy, title=None):
    """在 (cx, cy) 画一个标记；图例用同一函数画小图标。"""
    _, c, shape = MARK[kind]
    t = f"<title>{E(title)}</title>" if title else ""
    if shape == "tick":
        return f"<line x1='{cx:.1f}' x2='{cx:.1f}' y1='{cy - 7:.1f}' y2='{cy + 7:.1f}' stroke='{c}' stroke-width='1.6'>{t}</line>"
    if shape == "circle":
        return f"<circle cx='{cx:.1f}' cy='{cy:.1f}' r='3.5' fill='{c}'>{t}</circle>"
    if shape == "bar":
        return f"<rect x='{cx - 7:.1f}' y='{cy - 5:.1f}' width='14' height='10' rx='2' fill='{c}' opacity='.75'>{t}</rect>"
    if shape == "cross":
        return f"<path d='M{cx - 4:.1f},{cy - 4:.1f} l8,8 m0,-8 l-8,8' stroke='{c}' stroke-width='1.8'>{t}</path>"
    if shape == "diamond":
        return f"<path d='M{cx:.1f},{cy - 6:.1f} l5,6 l-5,6 l-5,-6 z' fill='{c}'>{t}</path>"
    if shape == "triangle":
        return f"<path d='M{cx:.1f},{cy - 5:.1f} l5,9 l-10,0 z' fill='{c}'>{t}</path>"
    if shape == "fall":
        return (f"<g>{t}<rect x='{cx - 6:.1f}' y='{cy - 6:.1f}' width='12' height='12' rx='2' fill='{c}'/>"
                f"<path d='M{cx - 3:.1f},{cy - 3:.1f} l6,6 m0,-6 l-6,6' stroke='#fff' stroke-width='1.6'/></g>")
    if shape == "line":
        return f"<line x1='{cx - 8:.1f}' x2='{cx + 8:.1f}' y1='{cy:.1f}' y2='{cy:.1f}' stroke='{c}' stroke-width='2'/>"
    return ""


def legend(kinds):
    return "<div class='lg'>" + "".join(
        f"<span><svg width='18' height='16' viewBox='0 0 18 16' aria-hidden='true' style='vertical-align:-3px;margin-right:4px'>"
        f"{mark_svg(k, 9, 8)}</svg>{E(MARK[k][0])}</span>" for k in kinds) + "</div>"


EXTRA_CSS = """
.verdict{background:var(--surface);border-left:3px solid var(--accent,#3b6fd8);padding:8px 12px;margin:8px 0;border-radius:4px}
.chart{max-width:640px;margin:6px 0 14px}.chart svg{width:100%;height:auto}
h5{margin:14px 0 6px;font-size:14px}
.dgrp{border:1px solid var(--line);border-radius:10px;margin:10px 0;background:var(--bg)}
.dgrp>summary{cursor:pointer;padding:12px 16px;display:flex;flex-wrap:wrap;gap:8px 10px;align-items:center;list-style:none;font-size:16px}
.dgrp>summary::-webkit-details-marker{display:none}.dgrp>summary::before{content:"▸";color:var(--muted)}.dgrp[open]>summary::before{content:"▾"}
.dgrp[open]>summary{border-bottom:1px solid var(--line)}.dgrp>.dcards{padding:4px 14px 14px}.dgrp>.tbl{margin:0;border:0;border-radius:0 0 10px 10px}.dgrp{scroll-margin-top:76px}
.dbmk{margin:12px 0 0;font-size:15px}.dbmk small{font-weight:400;color:var(--muted);margin-left:8px}
a.bl{color:inherit;text-decoration:underline;text-decoration-color:color-mix(in srgb,var(--accent) 60%,transparent);text-underline-offset:3px}a.bl:hover{color:var(--accent)}
.dcard,.na-box[id^="dg-"]{scroll-margin-top:76px}.dcard.dg-hit,.na-box.dg-hit{outline:3px solid var(--l-dia);outline-offset:2px}
.dcards{display:grid;gap:10px}.dcard{background:var(--surface);border:1px solid var(--line);border-radius:8px;padding:0}
.dcard>summary{cursor:pointer;padding:10px 14px;display:flex;flex-wrap:wrap;gap:8px;align-items:center;list-style:none}
.dcard>summary::-webkit-details-marker{display:none}.dcard>summary::before{content:"▸";color:var(--muted);font-size:12px}
.dcard[open]>summary::before{content:"▾"}.dcard .body{padding:0 14px 14px;display:grid;gap:10px}
.mtag{display:inline-block;font-size:12px;font-weight:600;padding:0 8px;border-radius:4px;color:#fff;background:var(--mc)}
.stg{display:flex;flex-wrap:wrap;gap:4px}.stg span{font-size:12px;padding:1px 8px;border-radius:4px;border:1px solid var(--line);white-space:nowrap}
.stg .y{background:color-mix(in srgb,var(--ok) 14%,transparent);border-color:color-mix(in srgb,var(--ok) 40%,transparent)}
.stg .x{background:color-mix(in srgb,var(--bad) 14%,transparent);border-color:var(--bad);font-weight:600}.stg .n{color:var(--muted)}
.quote{border-left:3px solid var(--line);padding:4px 10px;font-size:12.5px;color:var(--muted);font-family:var(--f-mono);overflow-wrap:anywhere}
.quote b{font-family:var(--f-body);color:var(--fg);font-weight:600}
.tl{background:var(--surface);border:1px solid var(--line);border-radius:6px;overflow-x:auto}.tl svg{display:block;width:100%;min-width:620px;height:auto}
.lg{display:flex;flex-wrap:wrap;gap:4px 14px;font-size:12px;color:var(--muted)}.lg i{display:inline-block;width:10px;height:10px;border-radius:2px;margin-right:4px;vertical-align:-1px}
.mbars{display:grid;gap:6px}.mbar{display:grid;grid-template-columns:7.5em 1fr 3.5em;gap:8px;align-items:center;font-size:13.5px}
.mbar .tr{height:14px}.method{display:grid;gap:10px;grid-template-columns:repeat(auto-fit,minmax(210px,1fr))}
.method>div{background:var(--surface);border:1px solid var(--line);border-radius:8px;padding:10px 12px;display:grid;gap:4px;align-content:start}
.method .n{font-family:var(--f-head);font-size:22px;font-weight:700;font-variant-numeric:tabular-nums}
.defs{margin:6px 0;padding-left:1.2em;display:grid;gap:2px}
.dflow{display:flex;flex-wrap:wrap;align-items:stretch;gap:6px;margin:8px 0 12px}
.dflow .st{flex:1 1 120px;min-width:0;background:var(--surface);border:1px solid var(--line);border-top:3px solid var(--sc);border-radius:8px;padding:8px 10px;display:grid;gap:2px;align-content:start}
.dflow .st b{font-family:var(--f-head);font-size:13.5px}.dflow .st span{font-size:12px;color:var(--muted)}
.dflow .ar{align-self:center;color:var(--muted);font-size:16px}
.dflow .grp{flex-basis:100%;font-size:12px;color:var(--muted);letter-spacing:.04em;margin-top:2px}
.hm td.c{text-align:center;font-variant-numeric:tabular-nums;background:color-mix(in srgb,var(--mc) var(--a),transparent)}
.hm td.c b{font-size:14px}.hm td.c small{display:block;font-size:11px;color:var(--fg);opacity:.75;line-height:1.3}
.hm th.m{font-size:12px;white-space:nowrap}
.hmean{font-family:var(--f-body);font-size:14px;font-weight:500;color:var(--muted)}
.dconcl .dhead{font-family:var(--f-head);font-size:18px;font-weight:700;margin:2px 0 8px;line-height:1.45}
.dfind{margin:0;padding-left:1.4em;display:grid;gap:12px}.dfind>li>b{font-size:16px}
.dfind dl{display:grid;grid-template-columns:4.2em 1fr;gap:2px 10px;margin:4px 0 0;font-size:14.5px}
.dfind dt{color:var(--muted);font-size:13px;padding-top:2px}.dfind dd{margin:0;min-width:0}.dfind dd.nx{font-weight:600}
.dpri-h{font-weight:700;margin:12px 0 2px}.dpri{margin:0;padding-left:1.4em;display:grid;gap:4px;font-size:15px}
"""


def _pct(x):
    return "—" if x is None else f"{100 * x:.0f}%"


def _tn(k, task_zh):
    """任务显示名：有中文名（判定卡 name_zh）就只写中文名，不再把长英文 id 一起列出（12-08）。"""
    z = task_zh.get(k, "")
    return z if z and z != k else k


def _hold(e, d):
    """拿着东西这件事量不量得出来：ok / na（任务里没有）/ norec（布料没有接触记录）。12-16 以前的数据没有这个字段，
    那时只有 K02 / K03 真算了，其他卡的 0 是没算，不能当 0 显示。"""
    return d.get("hold") or ("ok" if e["spec"] in ("K02", "K03") else "na")


def _lab(e, task_zh):
    return f"{_tn(e['spec'], task_zh)} {e['layout']}"


def _intervals(series, key):
    out, t0 = [], None
    for r in series:
        if r.get(key) and t0 is None:
            t0 = r["t"]
        elif not r.get(key) and t0 is not None:
            out.append((t0, r["t"])); t0 = None
    if t0 is not None and series:
        out.append((t0, series[-1]["t"]))
    return out


def timeline_svg(e, d, stages_order):
    """一回合的时间线：横轴仿真秒；行：规划决策 / 被拒候选、各物体在手里的时段、合爪抓空、丢失、跌倒、检查点；K01 叠门角曲线。"""
    T = max(e.get("sim_s") or 1, 1)
    W, L, Rm = 900, 118, 12
    x = lambda t: L + (W - L - Rm) * min(max(t or 0, 0), T) / T
    rows = ["规划决策", "执行器拒绝"]
    objs = [k for k in ("o0", "o1", "o2") if d.get("series") and k in d["series"][0]]
    obj_names = {"o0": "物体 1", "o1": "物体 2", "o2": "物体 3"}
    if e["spec"] == "K02":
        obj_names["o0"] = "橘子在手里"
    elif e["spec"] != "K03" and len(objs) == 1:
        obj_names["o0"] = "物体在手里"
    elif e["spec"] == "K03":
        obj_names = {"o0": "第 1 瓶在手里", "o1": "第 2 瓶在手里", "o2": "第 3 瓶在手里"}
    rows += [obj_names[k] for k in objs]
    rows += ["合爪抓空", "丢失 / 跌倒", "检查点"]
    door = e["spec"] == "K01"
    H_row = 22
    top = 18
    H = top + H_row * len(rows) + (90 if door else 0) + 26
    o = [f"<svg viewBox='0 0 {W} {H}' xmlns='http://www.w3.org/2000/svg' role='img' aria-label='{E(e['spec'])} {E(e['layout'])} 时间线'>"]
    for i, name in enumerate(rows):
        y = top + i * H_row
        o.append(f"<text x='{L - 8}' y='{y + 14}' text-anchor='end' font-size='11.5' fill='var(--muted)'>{E(name)}</text>")
        o.append(f"<line x1='{L}' x2='{W - Rm}' y1='{y + 10}' y2='{y + 10}' stroke='var(--line)'/>")
    yr = lambda name: top + rows.index(name) * H_row
    for t in d.get("decision_times") or []:
        if t is not None:
            o.append(mark_svg("decision", x(t), yr('规划决策') + 10))
    for t in d.get("reject_times") or []:
        if t is not None:
            o.append(mark_svg("reject", x(t), yr('执行器拒绝') + 10, f"执行器拒绝 {t:.0f} s"))
    for k in objs:
        hk = "h" + k[1:]
        for a, b in _intervals(d["series"], hk):
            o.append(f"<rect x='{x(a):.1f}' y='{yr(obj_names[k]) + 4}' width='{max(2, x(b) - x(a)):.1f}' height='12' rx='2' fill='{MARK['hold'][1]}' opacity='.75'/>")
    for c in d.get("empty_closes") or []:
        o.append(mark_svg("empty", x(c['t']), yr('合爪抓空') + 10, f"合爪抓空 {c['t']:.0f} s"))
    for ev in d.get("events") or []:
        if ev["type"] in ("slip", "release"):
            o.append(mark_svg(ev["type"], x(ev['t']), yr('丢失 / 跌倒') + 10,
                              f"{'滑脱' if ev['type'] == 'slip' else '张开夹爪松手'} {ev['t']:.0f} s"))
    if d.get("first_fall_t") is not None:
        ft = d["first_fall_t"]
        o.append(mark_svg("fall", x(ft), yr('丢失 / 跌倒') + 10, f"跌倒 {ft:.0f} s"))
    for name, t in (d.get("stages") or {}).items():
        if t is not None:
            o.append(mark_svg("checkpoint", x(t), yr('检查点') + 10, f"{name} {t:.0f} s"))
    yb = top + H_row * len(rows)
    if door:
        y0, hh = yb + 8, 78
        yd = lambda v: y0 + hh - hh * min(max(v or 0, 0), 110) / 110
        o.append(f"<text x='{L - 8}' y='{y0 + 12}' text-anchor='end' font-size='11.5' fill='var(--muted)'>门角度</text>")
        o.append(f"<line x1='{L}' x2='{W - Rm}' y1='{yd(60):.1f}' y2='{yd(60):.1f}' stroke='var(--bad)' stroke-dasharray='4 3'/>"
                 f"<text x='{W - Rm}' y='{yd(60) - 3:.1f}' text-anchor='end' font-size='10.5' fill='var(--bad)'>60° 目标</text>")
        pts = " ".join(f"{x(r['t']):.1f},{yd(r.get('door')):.1f}" for r in d.get("series") or [] if r.get("door") is not None)
        o.append(f"<polyline points='{pts}' fill='none' stroke='{MARK['door'][1]}' stroke-width='1.8'/>")
        yb = y0 + hh
    for i in range(6):
        t = T * i / 5
        o.append(f"<text x='{x(t):.1f}' y='{yb + 18}' text-anchor='middle' font-size='11' fill='var(--muted)'>{t:.0f}s</text>")
    o.append("</svg>")
    return "".join(o)


def door_chart(k01):
    """开微波炉各回合的门角曲线（横轴仿真秒），60° 为成功线。"""
    if not k01:
        return ""
    T = max(e.get("sim_s") or 1 for e, _ in k01)
    W, H, L, B = 900, 300, 48, 32
    x = lambda t: L + (W - L - 14) * t / T
    y = lambda v: 14 + (H - 14 - B) * (1 - min(max(v or 0, 0), 110) / 110)
    cols = ["#0f6e64", "#9a3412", "#4338ca", "#be123c", "#a16207", "#0369a1", "#7c3aed"]
    o = [f"<svg viewBox='0 0 {W} {H}' xmlns='http://www.w3.org/2000/svg' role='img' aria-label='开微波炉门角曲线'>"]
    for v in (0, 20, 45, 60, 90):
        dash = " stroke-dasharray='4 3'" if v == 60 else ""
        o.append(f"<line x1='{L}' x2='{W - 14}' y1='{y(v):.1f}' y2='{y(v):.1f}' stroke='{'var(--bad)' if v == 60 else 'var(--line)'}'"
                 f"{dash}/><text x='{L - 6}' y='{y(v) + 4:.1f}' text-anchor='end' font-size='11' fill='var(--muted)'>{v}°</text>")
    for i in range(6):
        t = T * i / 5
        o.append(f"<text x='{x(t):.1f}' y='{H - 10}' text-anchor='middle' font-size='11' fill='var(--muted)'>{t:.0f}s</text>")
    leg = []
    for i, (e, d) in enumerate(k01):
        c = cols[i % len(cols)]
        pts = " ".join(f"{x(r['t']):.1f},{y(r.get('door')):.1f}" for r in d.get("series") or [] if r.get("door") is not None)
        o.append(f"<polyline points='{pts}' fill='none' stroke='{c}' stroke-width='2' opacity='.9'/>")
        leg.append(f"<span><i style='background:{c}'></i>{E(e['layout'])}{'（成功）' if e['success'] else ''}</span>")
    o.append("</svg>")
    return f"<div class='tl'>{''.join(o)}</div><div class='lg'>{''.join(leg)}</div>"


# 从录像页“为什么没做成 →”跳来（#dg-<回合>）：展开所在的组和卡片，滚过去，描边几秒（12-18 用户）
DG_JS = """<script>(()=>{const go=()=>{const h=decodeURIComponent(location.hash.slice(1)),el=h.startsWith('dg-')&&document.getElementById(h);if(!el)return;
for(let p=el;p;p=p.parentElement)if(p.tagName==='DETAILS')p.open=true;
document.querySelectorAll('.dg-hit').forEach(x=>x.classList.remove('dg-hit'));el.classList.add('dg-hit');el.scrollIntoView({block:'start'});
setTimeout(()=>el.classList.remove('dg-hit'),3000);};addEventListener('hashchange',go);go();})();</script>"""


def render(valid, task_zh, planner_tag, pill, bar, attr, attr_unf, n_unsucc, d2d3=None, concl=None, robust=None, d2d3_why=None,
           link=None, groups=None, split=True):
    """link(spec, e=None, text=None) → 链到录像页的名字（e 给了就链到这个回合的录像）；groups = [(任务组, [spec…])]，7.4 / 7.5 按它分组折叠；split=False（任务少）：不分组，全部直接展开。"""
    link = link or (lambda spec, e=None, text=None: E(text or _tn(spec, task_zh)))
    lab = lambda e: f"{link(e['spec'])} {link(e['spec'], e, e['layout'])}"   # noqa: E731
    o = []
    w = o.append
    fails = [e for e in valid if not e["success"]]
    D = {e["task"]: e.get("diag") or {} for e in valid}
    ok_diag = [e for e in valid if D[e["task"]] and not D[e["task"]].get("error")]
    tot_frames = sum(e.get("frames") or 0 for e in valid)
    tot_dec = sum((D[e["task"]].get("agent") or {}).get("decisions", 0) for e in ok_diag)
    tot_rej = sum((D[e["task"]].get("agent") or {}).get("rejected", 0) for e in ok_diag)
    tot_close = sum(len(D[e["task"]].get("closes") or []) for e in ok_diag)
    tot_loss = sum(len([v for v in D[e["task"]].get("events") or [] if v["type"] in ("slip", "release")]) for e in ok_diag)

    # 读图：这一页 7 节各回答什么、怎么串起来（12-08 用户：信息量大，要一张总图说明各节的意义和关系）
    _has76 = any(e["spec"] == "K01" or D[e["task"]].get("first_fall_t") is not None for e in ok_diag)   # 与下面 7.6 出不出现同一条件
    # 按评测体系“溯因诊断”的框架（三个问题：卡在哪一步 / 哪个环节出错 / 在什么条件下出错；定位 → 归因 → 定界）组织
    t76 = "、7.6 专题" if _has76 else ""
    w("<div class='callout'><h3 style='margin-top:0'>这一页怎么读：溯因回答三个问题</h3>"
      "<p class='note'>总览和 Task 页告诉你哪些回合没成功；这一页往下追原因。三个问题按顺序回答：先<b>定位</b>卡在哪一步，再<b>归因</b>是哪个模块的问题，最后<b>定界</b>在多难的条件下开始做不成。"
      "7.1–7.6 只读本轮回合的记录（观察和推断），7.7 是开开关重跑的实验（验证）。</p>"
      "<div class='dflow'>"
      "<div class='st' style='--sc:var(--muted)'><b>证据底座</b><span>7.1 数据量：后面每一节用到的原始记录</span></div><div class='ar'>→</div>"
      "<div class='st' style='--sc:var(--l-sub)'><b>① 定位：卡在哪一步</b><span>7.3 阶段漏斗（D1）：各任务在哪个检查点掉得最多<br>7.4 逐回合溯因：每个回合首个失败的时刻和证据</span></div><div class='ar'>→</div>"
      "<div class='st' style='--sc:var(--l-dia)'><b>② 归因：哪个模块出错</b><span>7.2 责任模块：把每个没成功的回合判给一个模块（推断）<br>7.5 行为指标" + t76 + "：跨回合的习惯，佐证为什么老犯同类错</span></div><div class='ar'>→</div>"
      "<div class='st' style='--sc:var(--accent)'><b>③ 验证与定界</b><span>7.7 D2 真值替换：把某模块换成真值重跑，成功率涨了才确认是瓶颈<br>7.7 D3 难度扫描：开局多难开始做不成（能力边界）<br>7.8 抗干扰与难例：换说法、加干扰、碰上难例还靠不靠得住</span></div><div class='ar'>→</div>"
      "<div class='st' style='--sc:var(--l-task)'><b>④ 诊断结论</b><span>7.9：把上面的证据收成几条结论和下一次迭代的改法</span></div>"
      "</div>"
      "<div class='tbl'><table><thead><tr><th>问题</th><th>小节</th><th>怎么得出</th><th>产出 / 给谁用</th></tr></thead><tbody>"
      "<tr><td>证据有多少</td><td>7.1 数据量</td><td>逐帧仿真状态、每次规划决策、合爪 / 丢失事件计数</td><td>判断后面结论的分量</td></tr>"
      "<tr><td rowspan='2'>① 卡在哪一步</td><td>7.3 阶段漏斗（D1）</td><td>按判定卡检查点拆阶段，数每一步走到 / 首个失败的回合</td><td>失败位置的分布：先改哪一步</td></tr>"
      "<tr><td>7.4 逐回合溯因</td><td>每个没成功回合的时间线（决策、抓放、跌倒）+ 模型当时的原话</td><td>具体案例；用来核对 7.2、7.3 判得对不对</td></tr>"
      "<tr><td rowspan='2'>② 哪个模块出错</td><td>7.2 责任模块</td><td>用首个失败的检查点 + 回合里的事件（抓空、滑脱、被拒、跌倒…），按条件表判一个模块</td><td>失败归因分布：模型团队知道主要输在哪个模块</td></tr>"
      "<tr><td>7.5 行为指标" + t76 + "</td><td>全部回合（含成功）的决策步长、被拒、抓空、察觉丢失等比例" + ("；专题画曲线 / 列跌倒前状态" if _has76 else "") + "</td><td>解释 7.2 里的错为什么反复出现</td></tr>"
      "<tr><td rowspan='3'>③ 验证与定界</td><td>7.7 D2 真值替换</td><td>同一批布局，每次只把一个模块换成真值重跑，和对照组比</td><td>能力上限增益表：确认 7.2 推断的瓶颈，被测方据此决定先补哪类数据</td></tr>"
      "<tr><td>7.7 D3 难度扫描</td><td>开局从参考站位逐档拉远重跑，看成功率在哪一档跌到 50%</td><td>能力边界表：补哪一档的难例</td></tr>"
      "<tr><td>7.8 抗干扰与难例</td><td>每组只改一样（指令说法、干扰物、物体和开局位姿、灯光，或一类难例）重跑，和同一批布局的原始回合比</td><td>抗干扰能力和难例表现：哪类扰动最伤成功率</td></tr>"
      "<tr><td>④ 结论</td><td>7.9 诊断结论</td><td>大模型读本页的数据写，数字逐个和数据核对</td><td>研发团队下一次迭代先改什么</td></tr>"
      "</tbody></table></div>"
      "<p class='note'>7.2 排在 7.3 前面，是因为它是归因的汇总结论，先给结论；它的依据在 7.3、7.4。7.2 是从记录推断的，7.7 是实验，两者一致时结论最可靠。"
      "整份测评的结论在详情页“本次测评结论”。</p></div>")

    # 7.1 本轮核对的数据量（方法说明 12-08 起不写，用户：只看数据）
    w("<h3>7.1 本轮核对的数据量</h3>")
    w("<div class='method'>"
      f"<div><span class='k'>仿真状态（20 Hz）逐帧扫描</span><span class='n'>{tot_frames:,}</span><span class='note'>帧：夹爪开合与接触、物体位姿、底盘速度 / 转速、跌倒标志、撞台面冲量、门角度</span></div>"
      f"<div><span class='k'>规划决策逐条对齐到仿真时间</span><span class='n'>{tot_dec:,}</span><span class='note'>次：每次的指令、理由、模型自述证据，按控制步对齐到状态</span></div>"
      f"<div><span class='k'>执行器拒掉的候选</span><span class='n'>{tot_rej:,}</span><span class='note'>次：逆解不收敛、超限位等，用来判“站位”</span></div>"
      f"<div><span class='k'>合爪事件逐次核对</span><span class='n'>{tot_close:,}</span><span class='note'>次：夹爪每合上一次，看 1 s 内是否接触到目标（抓到 / 抓空）</span></div>"
      f"<div><span class='k'>丢失事件逐次核对</span><span class='n'>{tot_loss:,}</span><span class='note'>次：手里的东西掉了（滑脱或主动张开夹爪），之后模型察觉没有</span></div>"
      "</div>")
    w("<div class='tbl'><table><thead><tr><th>责任模块</th><th>判给它的条件</th></tr></thead><tbody>"
      + "".join(f"<tr><td><span class='mtag' style='--mc:{MOD_COLOR[k]}'>{MOD_ZH[k]}</span></td><td>{E(v)}</td></tr>" for k, v in MOD_DEF.items())
      + "</tbody></table></div>")

    # 7.2 责任模块分布
    w("<h3>7.2 没成功回合的责任模块 <span class='hmean'>——「每个失败该算哪个模块，先改哪里」</span></h3>")
    mods = Counter(D[e["task"]].get("module") for e in fails if D[e["task"]].get("module"))
    sec = Counter(m for e in fails for m in D[e["task"]].get("secondary") or [])
    nf = len(fails)
    w("<div class='mbars'>")
    for m, n in mods.most_common():
        w(f"<div class='mbar'><span><span class='mtag' style='--mc:{MOD_COLOR[m]}'>{MOD_ZH[m]}</span></span>{bar(n / nf if nf else 0, color=MOD_COLOR[m])}"
          f"<span class='num note'>{n} 个</span></div>")
    w("</div>")
    if not mods:
        w("<div class='na-box'>本轮没成功的回合都没能判出责任模块（溯因数据缺失）。</div>")
    elif sum(mods.values()) < nf:
        w(f"<p class='note'>{nf} 个没成功的回合里 {nf - sum(mods.values())} 个没判出责任模块（溯因数据缺失）。</p>")
    if sec:
        w(f"<p class='note'>另有 {sum(sec.values())} 个回合同时记了次要责任“执行监控”：东西滑脱后，模型接下来的决策没有提到，按原计划继续。</p>")
    specs = sorted({e["spec"] for e in fails})
    ms = [m for m, _ in mods.most_common()]
    w("<p class='note'>按任务拆开（没成功多的任务排前面）：格子里大数字是判给该模块的没成功回合数（个），小字是这些回合的布局；颜色越深回合越多，空格 = 0。点任务名看这个 Task 的任务说明和录像，点布局号看那个回合的录像。</p>")
    w("<div class='tbl'><table class='hm'><thead><tr><th>任务</th>" + "".join(f"<th class='m'>{MOD_ZH[m]}</th>" for m in ms) + "<th>没成功（个）</th></tr></thead><tbody>")
    for k in sorted(specs, key=lambda k: (-sum(1 for e in fails if e["spec"] == k), _tn(k, task_zh))):
        fk = [e for e in fails if e["spec"] == k]
        cells = []
        for m in ms:
            lays = sorted(e["layout"] for e in fk if D[e["task"]].get("module") == m)
            by_l = {e["layout"]: e for e in fk}
            cells.append(f"<td class='c' style='--mc:{MOD_COLOR[m]};--a:{min(14 + 12 * len(lays), 62)}%'><b>{len(lays)}</b><small>{' '.join(link(k, by_l[x], x) for x in lays)}</small></td>"
                         if lays else "<td></td>")
        w(f"<tr><td>{link(k)}</td>" + "".join(cells) + f"<td class='num'>{len(fk)}</td></tr>")
    w("</tbody></table></div>")
    w(f"<details{'' if split else ' open'}><summary class='note' style='cursor:pointer'>按判定检查点的现象归因（首个没达成的检查点）</summary><div class='tbl'><table><thead><tr><th>首个没达成的检查点</th><th>回合数</th><th>其中失败 / 未完成</th><th>占没成功</th></tr></thead><tbody>")
    for a, n in attr.most_common():
        w(f"<tr><td>{E(a)}</td><td class='num'>{n}</td><td class='num'>{n - attr_unf[a]} / {attr_unf[a]}</td><td>{bar(n / n_unsucc if n_unsucc else 0, color='var(--l-dia)')}<span class='note'>{_pct(n / n_unsucc if n_unsucc else None)}</span></td></tr>")
    w("</tbody></table></div></details>")

    # 7.3 执行阶段漏斗
    w("<h3>7.3 执行阶段漏斗（D1） <span class='hmean'>——「任务流程在哪一步掉得最多」</span></h3><p class='note'>每个任务按判定卡的检查点拆成执行阶段（中文名按检查点的判定条件写）。"
      "“走到”= 全部回合里达成该阶段的回合数 / 回合总数；“首个失败”= 没成功的回合里，第一个没达成的就是这个阶段的回合数。</p>")
    by = defaultdict(list)
    for e in ok_diag:
        by[e["spec"]].append(e)
    w("<div class='two'>")
    for k in sorted(by):
        es = by[k]
        names = list((D[es[0]["task"]].get("stages") or {}).keys())
        if not names:
            continue
        w(f"<div><div class='tbl'><table style='min-width:0'><thead><tr><th>{link(k)}</th><th>走到（回合）</th><th>首个失败（回合）</th></tr></thead><tbody>")
        for nm in names:
            got = sum(1 for e in es if (D[e["task"]].get("stages") or {}).get(nm) is not None)
            ff = sum(1 for e in es if not e["success"] and D[e["task"]].get("first_failed_stage") == nm)
            w(f"<tr><td>{E(nm)}</td><td>{bar(got / len(es), color='var(--l-dia)')}<span class='note'>{got}/{len(es)}</span></td>"
              f"<td class='num'>{ff or '·'}</td></tr>")
        w("</tbody></table></div></div>")
    w("</div>")

    # 7.4 逐回合溯因卡
    w(f"<h3>7.4 逐回合溯因（{len(fails)} 个没成功的回合） <span class='hmean'>——「逐个核对：失败的那一刻发生了什么」</span></h3>")
    w(legend(["decision", "reject", "hold", "empty", "slip", "release", "fall", "checkpoint", "door"]))
    w("<p class='note'>门角度曲线只在开微波炉的回合出现；鼠标停在标记上能看到时刻。</p>")
    # 一百多张卡平铺没法看（12-16 用户）：任务组 → BMK → 回合，默认全部收起
    w("<p class='note'>" + ("按任务组折叠：点开一组看组内各 Task，再点开一个回合看它的时间线和证据。" if split else "") + "点 Task 名看任务说明和录像，点布局号看那个回合的录像。</p>")
    seq = []
    for c, ks in (groups or [("", sorted({e["spec"] for e in fails}))]):
        ges = [e for e in fails if e["spec"] in ks]
        if ges:
            seq += [("group", c, ges)]
            for k in ks:
                kes = sorted((e for e in ges if e["spec"] == k), key=lambda e: e["layout"])
                if kes:
                    seq += [("bmk", k, kes)] + [("ep", None, e) for e in kes]
    opened = False
    for typ, key, val in seq:
        if typ == "group":
            if not split:
                w("<div class='dcards'>"); opened = True
                continue
            if opened:
                w("</div></details>")
            mc = Counter(D[e["task"]].get("module") for e in val if D[e["task"]].get("module"))
            w(f"<details class='dgrp'{'' if groups and len(groups) > 1 else ' open'}><summary><b>{E(key or '全部任务')}</b><span class='note'>{len(val)} 个没成功</span>"
              + "".join(f"<span class='mtag' style='--mc:{MOD_COLOR[m]}'>{MOD_ZH[m]} {n}</span>" for m, n in mc.most_common()) + "</summary><div class='dcards'>")
            opened = True
            continue
        if typ == "bmk":
            w(f"<h4 class='dbmk'>{link(key)}<small>{len(val)} 个没成功</small></h4>")
            continue
        e = val
        d = D[e["task"]]
        if not d or d.get("error"):
            w(f"<div class='na-box' id='dg-{E(e['task'])}'>{lab(e)}：溯因数据缺失 {E(str(d.get('error', '')))}</div>"); continue
        m = d.get("module")
        w(f"<details class='dcard' id='dg-{E(e['task'])}'{'' if split else ' open'}><summary><b>{lab(e)}</b>{pill(e)}"
          + (f"<span class='mtag' style='--mc:{MOD_COLOR[m]}'>{MOD_ZH[m]}</span>" if m else "")
          + "".join(f"<span class='mtag' style='--mc:{MOD_COLOR[s]}'>次要：{MOD_ZH[s]}</span>" for s in d.get("secondary") or [])
          + f"<span class='note'>{E(planner_tag(e) or '')}</span></summary><div class='body'>")
        w(f"<p><b>结论：</b>{E(d.get('why') or '—')}</p>")
        st = d.get("stages") or {}
        ff = d.get("first_failed_stage")
        w("<div class='stg'>" + "".join(
            f"<span class='{'y' if t is not None else ('x' if nm == ff else 'n')}'>{E(nm)}{f' · {t:.0f}s' if t is not None else (' · 首个失败' if nm == ff else '')}</span>"
            for nm, t in st.items()) + "</div>")
        w(f"<div class='tl'>{timeline_svg(e, d, list(st))}</div>")
        if d.get("evidence"):
            w("<ul>" + "".join(f"<li>{E(x)}</li>" for x in d["evidence"]) + "</ul>")
        quotes = []
        for mj in (d.get("misjudged") or [])[:1]:
            quotes.append(("已抓住却判断合空、下令张开夹爪", mj["dec_t"], mj["instruction"], mj["reason"]))
        for a in [a for a in d.get("aware") or [] if a.get("noticed") is False][:1]:
            quotes.append((f"{a['t']:.0f} s 东西滑脱后的下一次决策（没提到掉了）", a["next_t"], a["next_instruction"], a.get("next_reason") or ""))
        for lbl, t, ins, rsn in quotes:
            w(f"<div class='quote'><b>{E(lbl)}（{t:.0f} s）</b><br>instruction: {E(ins or '')}<br>reason: {E((rsn or '')[:300])}{'…' if len(rsn or '') > 300 else ''}</div>")
        w("</div></details>")
    if opened:
        w("</div></details>" if split else "</div>")
    w(DG_JS)

    # 7.5 跨回合行为指标
    w("<h3>7.5 跨回合行为指标（全部回合） <span class='hmean'>——「不论成败的做事习惯，解释为什么反复犯错」</span></h3>")
    w("<p class='note'>" + ("按任务组折叠，点开一组看组内每个回合；标题行是这一组的合计。" if split else "") + "点 Task 名看任务说明和录像，点布局号看那个回合的录像。</p>")
    T = Counter()
    for c, ks in (groups or [("", sorted({e["spec"] for e in ok_diag}))]):
        rows, G = [], Counter()
        for k in ks:
            kes = sorted((e for e in ok_diag if e["spec"] == k), key=lambda e: e["layout"])
            for j, e in enumerate(kes):
                d = D[e["task"]]; a = d.get("agent") or {}
                hold = _hold(e, d)
                slips = [x for x in d.get("aware") or [] if x.get("noticed") is not None]
                noticed = sum(1 for x in slips if x["noticed"])
                n_slip = sum(1 for x in d.get("events") or [] if x["type"] == "slip")
                G.update({"n": 1, "dec": a.get("decisions", 0), "rej": a.get("rejected", 0), "close": len(d.get("closes") or []),
                          "empty": len(d.get("empty_closes") or []), "mis": a.get("misjudged_empty", 0), "slip": n_slip, "chk": len(slips), "noticed": noticed,
                          "base": a.get("base_decisions", 0), "hold": hold == "ok", "norec": hold == "norec"})
                rows.append(f"<tr{' class=first' if j == 0 else ''}>" + (f"<td rowspan='{len(kes)}' class='bn'>{link(k)}</td>" if j == 0 else "")
                            + f"<td>{link(k, e, e['layout'])}</td><td>{pill(e)}</td><td class='num'>{a.get('decisions', 0)}</td>"
                            f"<td class='num'>{a.get('rejected', 0)}</td><td class='num'>" + ("—" if hold == "norec" else f"{len(d.get('closes') or [])} / {len(d.get('empty_closes') or [])}") + "</td>"
                            + (f"<td class='num'>{a.get('misjudged_empty', 0) or '·'}</td><td class='num'>{n_slip} / {noticed if slips or not n_slip else '—'}</td>"
                               f"<td class='num'>{(d.get('carry_dist_m') or 0):.1f} m</td>" if hold == "ok" else "<td class='num'>—</td>" * 3) +
                            f"<td class='num'>{a.get('base_decisions', 0)}</td>"
                            f"<td class='num'>{a.get('sim_s_per_decision') or '—'} s</td></tr>")
        if not rows:
            continue
        T.update(G)
        w("" if not split else f"<details class='dgrp'{'' if groups and len(groups) > 1 else ' open'}><summary><b>{E(c or '全部任务')}</b><span class='note'>{G['n']} 个回合 · 规划决策 {G['dec']} 次 · 执行器拒绝 {G['rej']} 次"
          + (" · 布料没有夹爪接触记录" if G["norec"] else f" · 合爪 {G['close']} 次，抓空 {G['empty']} 次{'（' + _pct(G['empty'] / G['close']) + '）' if G['close'] else ''}")
          + (f" · 滑脱 {G['slip']} 次" + (f"，之后还有决策的 {G['chk']} 次里察觉 {G['noticed']} 次" if G["chk"] else "") if G["hold"] else "") + "</span></summary>")
        w("<div class='tbl'><table class='rec'><thead><tr><th>Task</th><th>布局</th><th>结束</th><th>规划决策</th><th>执行器拒绝</th><th>合爪 / 抓空</th><th>误判抓空松手</th>"
          "<th>滑脱 / 之后察觉</th><th>带物移动</th><th>底盘决策</th><th>每次决策推进（仿真 s）</th></tr></thead><tbody>" + "".join(rows) + "</tbody></table></div>" + ("</details>" if split else ""))
    if T["close"]:
        w(f"<ul><li>合爪 {T['close']} 次里抓空 {T['empty']} 次（{_pct(T['empty'] / T['close'])}）：抓取位姿对不准是普遍问题，不只出现在失败回合。</li>"
          + (f"<li>{T['mis']} 次其实已经抓住，模型却判断“合空了”并张开夹爪：手里有没有东西的判断不可靠（感知）。</li>" if T["mis"] else "")
          + (f"<li>东西滑脱 {T['slip']} 次；滑脱后还有决策的 {T['chk']} 次里，接下来两次决策提到的有 {T['noticed']} 次（{_pct(T['noticed'] / max(1, T['chk']))}）。</li>" if T["chk"] else "")
          + f"<li>执行器拒掉 {T['rej']} 次候选，占全部规划的 {_pct(T['rej'] / max(1, T['rej'] + T['dec']))}；底盘决策 {T['base']} 次，占 {_pct(T['base'] / max(1, T['dec']))}。</li></ul>")
    w("<ul class='note defs'>"
      "<li>抓空：夹爪合上后 1 s 内没接触到目标物体（开门、开抽屉类任务不计）。</li>"
      "<li>滑脱：夹爪合着却丢了和物体的接触；0.5 s 内又接上的不算。</li>"
      "<li>察觉：滑脱后的两次决策里，理由或模型自述证据提到东西掉了 / 滑了 / 没拿住。</li>"
      "<li>“—”：这一项不适用或没有记录。开门、开抽屉、拧盖、导航、问答类任务没有“拿着东西”这回事；布料任务没有夹爪接触记录。</li>"
      "<li>误判抓空：模型下令张开夹爪时，理由写着“合空了”，而当时的状态显示物体就在手里。</li></ul>")

    # 7.6 专题
    k01 = [(e, D[e["task"]]) for e in sorted(ok_diag, key=lambda e: e["layout"]) if e["spec"] == "K01"]
    if k01:
        w("<h3>7.6 专题：开微波炉的门角曲线 <span class='hmean'>——「门为什么没开够」</span></h3>")
        w(door_chart(k01))
        rows = []
        for e, d in k01:
            dr = d.get("door") or {}
            rows.append(f"<tr><td>{e['layout']}</td><td>{pill(e)}</td><td class='num'>{dr.get('max_deg', '—')}°</td><td class='num'>{dr.get('final_deg', '—')}°</td>"
                        f"<td class='num'>{dr.get('slope_last30_dps', '—')}</td><td>{E(d.get('why') or '')}</td></tr>")
        w("<div class='tbl'><table><thead><tr><th>布局</th><th>结束</th><th>最大门角</th><th>结束门角</th><th>最后 30 s 速度（°/s）</th><th>溯因</th></tr></thead><tbody>"
          + "".join(rows) + "</tbody></table></div>")
    falls = [e for e in ok_diag if D[e["task"]].get("first_fall_t") is not None]
    if falls:
        w("<h3>7.6 专题：跌倒前 3 s 的状态 <span class='hmean'>——「跌倒前机器人在做什么」</span></h3><div class='tbl'><table><thead><tr><th>回合</th><th>跌倒时刻</th><th>前 3 s 底盘最快</th><th>最快转速</th><th>手里有东西</th><th>撞台面</th><th>跌倒前最后一条指令</th></tr></thead><tbody>")
        for e in falls:
            d = D[e["task"]]; ft = d["first_fall_t"]
            pre = [r for r in d.get("series") or [] if ft - 3 <= r["t"] <= ft]
            v = max((abs(r.get("v") or 0) for r in pre), default=0); wy = max((abs(r.get("w") or 0) for r in pre), default=0)
            hold = any(r.get(k) for r in pre for k in ("h0", "h1", "h2"))
            hit = [h for h in d.get("hits") or [] if ft - 3 <= (h["t"] or 0) <= ft]
            w(f"<tr><td>{e['spec']} {e['layout']}</td><td class='num'>{ft:.1f} s</td><td class='num'>{v:.2f} m/s</td><td class='num'>{wy:.0f}°/s</td>"
              f"<td>{'是' if hold else '否'}</td><td>{'是' if hit else '否'}</td><td class='note'>{E(d.get('last_instruction_before_fall') or '—')}</td></tr>")
        w("</tbody></table></div><p class='note'>跌倒判定用仿真里的 robot_fallen（底盘倾斜超限）。G2 移动版底盘高、手臂前伸时重心前移，带着东西急转最容易翻。</p>")

    # 7.7 D2 / D3
    n_empty = sum(len(D[e["task"]].get("empty_closes") or []) for e in fails)
    stance_eps = [f"{e['spec']} {e['layout']}" for e in fails if D[e["task"]].get("module") == "stance"]
    wb_eps = [f"{e['spec']} {e['layout']}" for e in fails if D[e["task"]].get("module") == "whole_body"]
    perc_n = sum((D[e["task"]].get("agent") or {}).get("misjudged_empty", 0) for e in ok_diag)
    eff_eps = [f"{e['spec']} {e['layout']}" for e in fails if D[e["task"]].get("module") == "efficiency"]
    w("<h3>7.7 能力上限增益与能力边界（D2 / D3） <span class='hmean'>——「换成真值能涨多少、多难开始做不成」</span></h3>")
    if d2d3:
        w(d2d3_html(d2d3, task_zh))
    else:
        w(f"<div class='na-box'>本轮没有 D2 / D3 的回合。{d2d3_why or '这批没有起自动跟进'}。下表是按本轮溯因结果，每个开关针对哪些失败、能回答什么。</div>")
    _kosmo = any(str(k).startswith("K0") for k in task_zh)
    plan = [
        ("O1 真值目标", "每次决策把目标物体 / 目标点在当前底盘坐标系下的真值坐标接到指令后", f"感知类失败：误判抓空 {perc_n} 次", "成功率涨多少 = 找目标 / 看清相对位置的缺口"),
        ("O2 真值站位", "开局底盘直接放到参考操作位，并告诉模型已在站位", f"站位类失败：{'、'.join(stance_eps) or '无'}", "挡门、够不着是不是主因"),
        ("O3 真值接触位姿", "参考解的抓法、接触位姿写进提示（Agent2Act 执行器只执行模型给的位姿，所以是提示版）", f"抓空 {n_empty} 次（没成功回合里）", "抓取规划的缺口"),
        ("O4 真值子目标序列", "提示里给参考步骤", f"任务规划 / 决策效率：{'、'.join(eff_eps) or '无'}", "步骤拆分和每步推进量是不是瓶颈"),
        ("O5 特权控制器", ("不调模型，直接跑读真值的参考解（tools/kosmo/g2m/ref_*.py）" if _kosmo else
                           "不调模型，直接跑读真值的参考解（创建 Task 时验收用的那份，见版本信息里的创建报告）"),
         "全部布局", "场景可行性上界：O5 都做不到的布局不算模型的错"),
        ("D3 难度扫描", "开局位姿在参考站位和原始开局之间按 alpha 插值，逐档跑", f"全身协调类：{'、'.join(wb_eps) or '无'}", "成功率跌到 50% 的位置 = 能力边界（米）"),
    ]
    w("<h4>开关做法与针对的失败</h4>" if d2d3 else "")
    w("<div class='tbl'><table><thead><tr><th>开关</th><th>做法</th><th>本轮针对的失败</th><th>能回答</th></tr></thead><tbody>"
      + "".join(f"<tr><td>{E(a)}</td><td>{E(b)}</td><td>{E(c)}</td><td>{E(dd)}</td></tr>" for a, b, c, dd in plan) + "</tbody></table></div>")
    w("<p class='note'>判定规则：提升的 Newcombe 95% 区间下界 &gt; 0 才判为瓶颈（bmk/oracles.py）；O5 成功率区间上界 &lt; 50% 判场景不可行；D3 用单调拟合 + Jeffreys 抽样给边界区间（bmk/sweep.py）。每组回合数少时区间很宽，结论只作方向参考。</p>")
    if robust:
        w(robust)                   # 7.8 抗干扰与难例（robust_report.py，数据 robustness.json）
    w(conclusion_html(concl))
    return "".join(o)


def conclusion_html(c):
    """7.9 诊断结论：diag_llm.py 让大模型按本页数据写的（数字已与数据核对），见 <数据目录>/diag_conclusion.json。"""
    h = "<h3>7.9 诊断结论 <span class='hmean'>——「下一次迭代先改什么」</span></h3>"
    if not c or not c.get("ok"):
        why = (c or {}).get("why") or "这次出报告时没有生成（DIAG_LLM=0 或没有 diag_conclusion.json）"
        return h + f"<div class='na-box'>诊断结论没写成：{E(why)}。重新出报告时会再试。</div>"
    r = c["result"]
    o = [h, f"<div class='callout dconcl'><p class='dhead'>{E(r.get('headline', ''))}</p><ol class='dfind'>"]
    for x in r.get("findings") or []:
        o.append(f"<li><b>{E(x.get('title', ''))}</b><dl><dt>证据</dt><dd>{E(x.get('evidence', ''))}</dd>"
                 f"<dt>根因</dt><dd>{E(x.get('cause', ''))}</dd><dt>下次改</dt><dd class='nx'>{E(x.get('next', ''))}</dd></dl></li>")
    o.append("</ol>")
    if r.get("priorities"):
        o.append("<p class='dpri-h'>下一次迭代的顺序</p><ol class='dpri'>" + "".join(f"<li>{E(p)}</li>" for p in r["priorities"]) + "</ol>")
    if c.get("checked_by"):        # 人工核对后改写过的结论：不能再署原模型的名
        o.append(f"<p class='note'>由 {E(c['checked_by'])} 核对存档数据后改写；根因和改法是推断，请结合 7.2–7.7 的证据看。</p></div>")
        return "".join(o)
    o.append(f"<p class='note'>由 {E(c.get('model', '大模型'))} 根据本页的诊断数据撰写（{E(c.get('written_at', ''))}）；文中每个数字都已和数据核对过，"
             "根因和改法是模型的判断，请结合 7.2–7.7 的证据看。被测模型本身也是 Gemini 时，这段由同一家模型点评，注意这一点。</p></div>")
    return "".join(o)


GROUP_ZH = {"base": "对照（不开开关）", "O1": "O1 真值目标", "O2": "O2 真值站位", "O3": "O3 真值接触位姿", "O4": "O4 真值子目标",
            "O5": "O5 特权控制器（参考解）"}


def _gname(g):
    return GROUP_ZH.get(g) or " + ".join(GROUP_ZH.get(x, x).split(" ")[0] for x in g.split("+")) + "（组合）"


def _pct(v):
    return "—" if v is None else f"{v * 100:.0f}%"


def d2d3_html(r, task_zh=None):
    """7.7 实测部分：diag_bench_report.py 写的 diag_d2d3.json。"""
    o = []
    w = o.append
    d2, d3 = r.get("d2") or {}, r.get("d3") or {}
    w(f"<p>实测：{r.get('n_episodes', 0)} 个有效回合，来自 {len(r.get('runs') or [])} 个批次（同一规划模型；对照组是 05 节的同模型回合加补跑）。</p>")
    by_why = defaultdict(list)                     # 同一原因的排除合成一行
    for k, x in sorted((r.get("excluded") or {}).items()):
        by_why[x["why"]].append(f"{k} {x['n']} 个")
    for why, ks in by_why.items():
        w(f"<p class='note'>排除 {E('、'.join(ks))} 回合：{E(why)}</p>")
    order = lambda g: (g != "base", g == "O5", len(g), g)
    if d2:
        w("<h4>D2 真值替换：开了开关成功率涨多少</h4>")
        allr = d2.get("ALL") or {}
        b = allr.get("base")
        sig = [g for g, v in allr.items() if v.get("bottleneck")]
        o5 = allr.get("O5")
        lines = []
        if sig:
            lines.append("合计看，" + "、".join(_gname(g) for g in sig) + " 的提升区间下界 &gt; 0，是本轮的瓶颈。")
        elif b:
            lines.append("合计看，还没有哪个开关的提升区间下界 &gt; 0，回合数不够下“瓶颈”的结论。")
        if o5 and o5.get("n"):
            lines.append(f"O5 参考解 {o5['k']}/{o5['n']} 成功，场景{'可行' if o5.get('feasible') else '可能不可行'}"
                         + (f"；对照组 {b['k']}/{b['n']}，差距 = 模型离场景上界还有多远。" if b else "。"))
        if lines:
            w("<div class='verdict'>" + "".join(lines) + "</div>")
        for spec in sorted(d2, key=lambda s: (s == "ALL", s)):
            res = d2[spec]
            w(f"<h5>{'合计' if spec == 'ALL' else E(_tn(spec, task_zh or {}))}</h5><div class='tbl'><table><thead><tr><th>组</th><th>回合</th><th>成功</th>"
              "<th>成功率（Wilson 95%）</th><th>平均进度</th><th>比对照提升（Newcombe 95%）</th><th>判定</th></tr></thead><tbody>")
            for g in sorted(res, key=order):
                v = res[g]
                up = (f"{v['uplift'] * 100:+.0f} 点（{v['uplift_ci'][0] * 100:+.0f}…{v['uplift_ci'][1] * 100:+.0f}）"
                      if v.get("uplift") is not None else "—")
                if g == "base":
                    verdict = "对照"
                elif g == "O5":
                    verdict = "场景可行" if v.get("feasible") else ("场景可能不可行" if "feasible" in v else "—")
                elif "uplift" not in v:
                    verdict = "缺对照"
                else:
                    verdict = "<b>瓶颈</b>" if v.get("bottleneck") else "未达显著"
                w(f"<tr><td>{E(_gname(g))}</td><td class='num'>{v['n']}</td><td class='num'>{v['k']}</td>"
                  f"<td class='num'>{_pct(v['rate'])}（{_pct(v['ci'][0])}–{_pct(v['ci'][1])}）</td>"
                  f"<td class='num'>{_pct(v.get('progress'))}</td><td class='num'>{up}</td><td>{verdict}</td></tr>")
            w("</tbody></table></div>")
    if d3:
        w("<h4>D3 难度扫描：开局离参考站位越远，成功率怎么掉</h4>")
        w("<p class='note'>难度值 = 开局底盘到参考操作站位的距离（米）；0 = 开局就在站位，最远一档 = 原始开局（直接用对照组 / O5 的回合）。"
          + ("K02 原始开局就是抓取站位，没有这条轴；K03 的“站位”取推车终点，购物车随开局同步平移（0 = 车已推到吧台、人站在把手后），难度值 = 剩余推车距离。"
             if any(str(k).startswith("K0") for k in (r.get("d3", {}).get("sweep") or {})) else
             "参考站位取评测包清单里的目标站位；清单没给的，取链式回合里第一个检查点达成那一刻的底盘位置。")
          + "</p>")
        stz = {"inside": "在扫描范围内", "beyond_hardest": "最难一档仍 ≥ 50%（边界在更远处）", "below_easiest": "最容易一档已 &lt; 50%"}
        for kind in ("sweep", "sweep_ref"):
            for spec, rep in sorted((d3.get(kind) or {}).items(), key=lambda kv: (kv[0] == "ALL", kv[0])):
                who = "参考解" if kind == "sweep_ref" else "被测模型"
                bd = rep.get("boundary")
                ci = rep.get("boundary_ci95")
                bt = (f"能力边界 ≈ {bd:.2f} m" + (f"（95% 区间 {ci[0]:.2f}–{ci[1]:.2f} m）" if ci else "")) if bd is not None else stz.get(rep.get("boundary_status"), rep.get("boundary_status") or "—")
                w(f"<h5>{'合计' if spec == 'ALL' else E(_tn(spec, task_zh or {}))} · {who}：{bt}</h5>")
                w("<div class='tbl'><table><thead><tr><th>离站位（m，该档平均）</th><th>回合</th><th>成功</th><th>成功率（Wilson 95%）</th><th>单调拟合</th></tr></thead><tbody>"
                  + "".join(f"<tr><td class='num'>{lv['value']:.2f}</td><td class='num'>{lv['n']}</td><td class='num'>{lv['success']}</td>"
                            f"<td class='num'>{_pct(lv['sr'])}（{_pct(lv['ci95'][0])}–{_pct(lv['ci95'][1])}）</td><td class='num'>{_pct(lv['fit'])}</td></tr>"
                            for lv in rep.get("levels") or []) + "</tbody></table></div>")
                lv = rep.get("levels") or []
                if len(lv) >= 2 and lv[0]["sr"] < lv[-1]["sr"]:
                    w(f"<p class='note'>不单调：离站位最近一档成功率 {_pct(lv[0]['sr'])}，原始开局 {_pct(lv[-1]['sr'])}——开局越近反而越差，"
                      "说明失败不在“走过去”这段距离本身；单调拟合把它压平，边界没有意义，看逐档数字。</p>")
                if rep.get("svg"):
                    w(f"<div class='chart'>{rep['svg']}</div>")
    return "".join(o)
