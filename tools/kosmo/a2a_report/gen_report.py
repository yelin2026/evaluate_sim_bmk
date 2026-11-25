"""五层测评报告（Opus 5.5 + Agent2Act × kosmo G2）：summary.json + episodes.jsonl → report/index.html
  python3 gen_report.py <数据目录（summary.json、episodes.jsonl、capability.svg、clips/）> <输出 html>
版式按《商超具身 BMK 评测体系》第 2 页“测评报告模版”的 10 节；样本不够、本轮没测的项目写“本轮未测”，不编数字。"""
import html
import json
import math
import random
import sys
from collections import Counter, defaultdict
from pathlib import Path

D = Path(sys.argv[1]); OUTF = Path(sys.argv[2])
S = json.load(open(D / "summary.json"))
EP = [json.loads(l) for l in open(D / "episodes.jsonl") if l.strip()]
META = json.load(open(D / "meta.json")) if (D / "meta.json").exists() else {}
VALID = [e for e in EP if e.get("valid")]
TASK_ZH = {"K01": "开微波炉", "K02": "移保温壶", "K03": "饮料放进购物车"}
KIND_ZH = {"K01": "基础", "K02": "基础", "K03": "长程"}
CP_ZH = {"touch": "碰到门或把手", "door_20": "门开到 20°", "door_45": "门开到 45°", "door_60": "门开到 60°（目标）",
         "grasp": "抓住保温壶", "lifted": "抬起 ≥ 5 cm", "carried": "拿到目标台面 0.5 m 内", "placed": "放稳在目标台面上",
         "cart_held": "握住购物车", "cart_at_counter": "购物车到台前",
         "grasp_1": "抓住第 1 瓶", "lifted_1": "抬起第 1 瓶", "in_cart_1": "第 1 瓶进车",
         "grasp_2": "抓住第 2 瓶", "lifted_2": "抬起第 2 瓶", "in_cart_2": "第 2 瓶进车",
         "grasp_3": "抓住第 3 瓶", "lifted_3": "抬起第 3 瓶", "in_cart_3": "第 3 瓶进车"}
# 检查点 → 单步类别（Instruction 层按大类统计）
CP_CAT = {"touch": "接触 / 靠近", "door_20": "铰接开合", "door_45": "铰接开合", "door_60": "铰接开合",
          "grasp": "抓取", "grasp_1": "抓取", "grasp_2": "抓取", "grasp_3": "抓取",
          "lifted": "抬起", "lifted_1": "抬起", "lifted_2": "抬起", "lifted_3": "抬起",
          "carried": "搬运", "placed": "放置", "in_cart_1": "放入容器", "in_cart_2": "放入容器", "in_cart_3": "放入容器",
          "cart_held": "推车（G2 版不考）", "cart_at_counter": "推车（G2 版不考）"}
E = html.escape


def wilson(k, n, z=1.96):
    if n == 0:
        return (0.0, 1.0)
    p = k / n; d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d; h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def boot_mean(vals, n=4000, seed=0):
    if not vals:
        return (None, None)
    rnd = random.Random(seed); m = []
    for _ in range(n):
        s = [rnd.choice(vals) for _ in vals]; m.append(sum(s) / len(s))
    m.sort(); return (m[int(0.025 * n)], m[int(0.975 * n) - 1])


def pct(x, nd=0):
    return "—" if x is None else f"{100 * x:.{nd}f}%"


def bar(v, lo=None, hi=None, color="var(--l)", outline=False):
    v = 0 if v is None else v
    ci = "" if lo is None else f'<span class="ci" style="left:{100*lo:.1f}%;width:{100*(hi-lo):.1f}%"></span>'
    return f'<span class="tr"><span class="fl{" o" if outline else ""}" style="width:{100*v:.1f}%;--c:{color}"></span>{ci}</span>'


CART_CP = ("cart_held", "cart_at_counter")


def prog(e):
    """进度分：K03 的两个推车检查点在 G2 版里不考（车开局就停在台边、机器人不推车），只按 9 个装饮料检查点算。"""
    if e["spec"] != "K03":
        return e["progress"] or 0
    sub_t = {k: v for k, v in (e.get("subtasks") or {}).items() if k not in CART_CP}
    return sum(v is not None for v in sub_t.values()) / len(sub_t) if sub_t else 0


for e in VALID:
    e["progress_raw"] = e.get("progress")
    e["progress"] = prog(e)

by = defaultdict(list)
for e in VALID:
    by[e["spec"]].append(e)
for k in by:
    by[k].sort(key=lambda e: e["layout"])

# ---------- Task 层 ----------
task_rows = {}
for k in ("K01", "K02", "K03"):
    rs = by.get(k, [])
    n = len(rs); s = sum(e["success"] for e in rs)
    prog = [e["progress"] or 0 for e in rs]
    safe = [0.0 if e.get("safety_event") else (e["progress"] or 0) for e in rs]
    task_rows[k] = {"n": n, "k": s, "sr": s / n if n else None, "ci": wilson(s, n), "progress": sum(prog) / n if n else None,
                    "prog_ci": boot_mean(prog), "safe": sum(safe) / n if n else None}
basic_sr = [task_rows[k]["sr"] for k in ("K01", "K02") if task_rows[k]["n"]]
official_basic = sum(basic_sr) / len(basic_sr) if basic_sr else None
basic_eps = [float(e["success"]) for k in ("K01", "K02") for e in by.get(k, [])]
official_basic_ci = boot_mean(basic_eps)
official_long = task_rows["K03"]["sr"]

# ---------- Subtask 层 ----------
sub = S.get("subtask_layer", {})
# ---------- Instruction 层：检查点（单步）按类别，达成过 = 瞬时，回合结束时仍成立 = 稳定 ----------
inst = defaultdict(lambda: {"n": 0, "ever": 0, "stable": 0})
for e in VALID:
    cps = ((e.get("online_judge") or {}).get("checkpoints")) or []
    subt = e.get("subtasks") or {}
    for key, t in subt.items():
        cat = CP_CAT.get(key, key)
        if cat.startswith("推车"):
            continue
        rec = inst[cat]; rec["n"] += 1
        if t is not None:
            rec["ever"] += 1
    # 稳定：回合结束时仍满足（kosmo_metrics 的 subtasks 只给首次达成时刻，用 judge 的 checkpoints.ok_at_end，没有时退回“达成过且之后的检查点也达成”）
for e in VALID:
    j = e.get("judge_checkpoints") or []
inst_rows = []
for cat, r in sorted(inst.items(), key=lambda kv: -kv[1]["n"]):
    inst_rows.append((cat, r["n"], r["ever"] / r["n"] if r["n"] else None))

# ---------- Capability ----------
cap = S.get("capability_layer") or {}
# ---------- Diagnosis：失败归因 ----------
STAGE = {"touch": "感知 / 靠近：没碰到目标", "door_20": "开门：碰到了但拉不开", "door_45": "开门：开度不够", "door_60": "开门：开度不够",
         "grasp": "抓取失败", "grasp_1": "抓取失败", "grasp_2": "抓取失败", "grasp_3": "抓取失败",
         "lifted": "抓住后没抬起 / 滑脱", "lifted_1": "抓住后没抬起 / 滑脱", "lifted_2": "抓住后没抬起 / 滑脱", "lifted_3": "抓住后没抬起 / 滑脱",
         "carried": "搬运：没拿到目标处", "placed": "放置：没放稳 / 放错", "in_cart_1": "放置：没放进车", "in_cart_2": "放置：没放进车",
         "in_cart_3": "放置：没放进车", "cart_held": "推车（不考）", "cart_at_counter": "推车（不考）"}
attr = Counter()
for e in VALID:
    if e["success"]:
        continue
    ff = e.get("first_failed_step")
    # G2 版装饮料不推车：车一开始就停在台边，推车两个检查点跳过
    if e["spec"] == "K03" and ff in ("cart_held", "cart_at_counter"):
        sub_t = e.get("subtasks") or {}
        ff = next((c for c in ("grasp_1", "lifted_1", "in_cart_1", "grasp_2", "lifted_2", "in_cart_2", "grasp_3", "lifted_3", "in_cart_3")
                   if sub_t.get(c) is None), ff)
    attr[STAGE.get(ff, ff or "未知")] += 1
nfail = sum(attr.values())
trunc = sum(1 for e in VALID if e.get("truncated_by_deadline"))

# ---------- 时间 ----------
T = S.get("time", {})
bridge = S.get("bridge", {})
wall_total = sum(e.get("wall_s") or 0 for e in VALID)
inf_total = sum(e["agent2act"]["inference_s"] for e in VALID)

CSS = """
:root{--bg:#f5f7f6;--surface:#fff;--sunk:#eceff0;--fg:#18201f;--muted:#5b6866;--line:#d7dddc;--accent:#0f6e64;--accent-soft:#dcefeb;
--ok:#2f8a52;--bad:#be123c;--warn:#a16207;--l-task:#9a3412;--l-sub:#a16207;--l-ins:#0f6e64;--l-cap:#4338ca;--l-dia:#be123c;
--f-body:"Noto Sans SC","PingFang SC","Microsoft YaHei",system-ui,sans-serif;--f-head:"Space Grotesk","Noto Sans SC",system-ui,sans-serif;--f-mono:"JetBrains Mono",ui-monospace,Menlo,monospace}
@media (prefers-color-scheme:dark){:root:not([data-theme="light"]){--bg:#111615;--surface:#182020;--sunk:#1f2828;--fg:#e4ebe9;--muted:#9aa8a5;--line:#2e3a39;
--accent:#5cc4b5;--accent-soft:#1d3532;--ok:#6cc48f;--bad:#f2879e;--warn:#e0b44f;--l-task:#f0956a;--l-sub:#e0b44f;--l-ins:#5cc4b5;--l-cap:#a5a8f5;--l-dia:#f2879e;color-scheme:dark}}
:root[data-theme="dark"]{--bg:#111615;--surface:#182020;--sunk:#1f2828;--fg:#e4ebe9;--muted:#9aa8a5;--line:#2e3a39;
--accent:#5cc4b5;--accent-soft:#1d3532;--ok:#6cc48f;--bad:#f2879e;--warn:#e0b44f;--l-task:#f0956a;--l-sub:#e0b44f;--l-ins:#5cc4b5;--l-cap:#a5a8f5;--l-dia:#f2879e;color-scheme:dark}
*{box-sizing:border-box}body{background:var(--bg);color:var(--fg);font-family:var(--f-body);font-size:15px;line-height:1.7}
.wrap{max-width:1000px;margin:0 auto;padding-block:32px 64px;padding-left:max(16px,env(safe-area-inset-left,0px));padding-right:max(16px,env(safe-area-inset-right,0px))}
h1,h2,h3{font-family:var(--f-head);text-wrap:balance;line-height:1.3;margin:0}h1{font-size:clamp(24px,4vw,32px)}h2{font-size:21px;display:flex;gap:10px;align-items:baseline}h3{font-size:16px}
p{margin:0;max-width:72ch}.muted{color:var(--muted)}.note{font-size:12.5px;color:var(--muted)}
section{padding-top:32px;display:grid;gap:14px}.sec-n{font-family:var(--f-mono);font-size:13px;color:var(--muted)}
.lv{display:inline-flex;align-items:center;gap:6px;font-family:var(--f-mono);font-size:12px;font-weight:600;color:var(--l)}.lv::before{content:"";width:9px;height:9px;border-radius:2px;background:var(--l)}
.eyebrow{font-size:12px;letter-spacing:.1em;color:var(--accent);font-weight:700}
.cover{display:grid;gap:10px;grid-template-columns:2fr 1fr 1fr 1fr}.cover>div{background:var(--surface);border:1px solid var(--line);border-radius:8px;padding:14px 16px;display:grid;gap:6px;align-content:start;min-width:0}
.k{font-size:12px;color:var(--muted)}.big{font-family:var(--f-head);font-size:32px;font-weight:700;font-variant-numeric:tabular-nums;line-height:1.1}
dl.meta{display:grid;grid-template-columns:auto 1fr;gap:2px 12px;margin:0;font-size:13.5px}dl.meta dt{color:var(--muted)}dl.meta dd{margin:0;min-width:0}
.five{display:grid;gap:10px;grid-template-columns:repeat(auto-fit,minmax(170px,1fr))}.five a{display:grid;gap:4px;background:var(--surface);border:1px solid var(--line);border-top:4px solid var(--l);border-radius:8px;padding:12px 14px;text-decoration:none;color:var(--fg)}
.five .v{font-family:var(--f-head);font-size:22px;font-weight:700;font-variant-numeric:tabular-nums}.five .m{font-size:12.5px;color:var(--muted)}.five .c{font-size:13px}
.tbl{overflow-x:auto;background:var(--surface);border:1px solid var(--line);border-radius:8px}table{border-collapse:collapse;width:100%;font-size:13.5px;min-width:620px}
th,td{text-align:left;padding:8px 11px;border-bottom:1px solid var(--line);vertical-align:top}th{font-size:12.5px;color:var(--muted);background:var(--sunk);font-weight:600}tr:last-child td{border-bottom:0}
td.num{font-family:var(--f-mono);font-variant-numeric:tabular-nums;white-space:nowrap}
.tr{position:relative;display:block;height:12px;background:var(--sunk);border-radius:3px;min-width:120px}.fl{position:absolute;left:0;top:0;bottom:0;border-radius:3px;background:var(--c)}
.fl.o{background:transparent;border:1.5px solid var(--c)}.ci{position:absolute;top:50%;height:2px;margin-top:-1px;background:var(--fg);opacity:.6}
.pill{display:inline-block;font-size:12px;font-weight:600;padding:0 8px;border-radius:999px;white-space:nowrap}.pill.ok{background:color-mix(in srgb,var(--ok) 18%,transparent);color:var(--ok)}
.pill.bad{background:color-mix(in srgb,var(--bad) 15%,transparent);color:var(--bad)}.pill.na{background:var(--sunk);color:var(--muted)}.pill.warn{background:color-mix(in srgb,var(--warn) 18%,transparent);color:var(--warn)}
.na-box{border:1px dashed var(--line);border-radius:8px;padding:12px 14px;color:var(--muted);font-size:13.5px}
.callout{border-left:4px solid var(--accent);background:var(--accent-soft);padding:12px 16px;border-radius:0 8px 8px 0;display:grid;gap:6px}
.two{display:grid;gap:14px;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));align-items:start}.two>div{min-width:0;display:grid;gap:8px}
.radar svg{max-width:420px;width:100%;height:auto;display:block;margin:0 auto}
figure{margin:0;display:grid;gap:6px;min-width:0}video,figure img{width:100%;max-width:100%;border-radius:6px;border:1px solid var(--line);background:#000}figcaption{font-size:12.5px;color:var(--muted)}
.clips{display:grid;gap:12px;grid-template-columns:repeat(auto-fit,minmax(300px,1fr))}
ul{margin:0;padding-left:1.2em;display:grid;gap:4px;max-width:76ch}code{font-family:var(--f-mono);font-size:.88em;background:var(--sunk);border-radius:4px;padding:0 4px;overflow-wrap:anywhere}
@media (max-width:720px){.cover{grid-template-columns:1fr 1fr}.cover>div:first-child{grid-column:1/-1}}
"""

o = []
w = o.append
w('<title>Opus 5.5 Agent2Act 五层测评</title><meta name="claude:viewport-fit-sides" content="cover">')
w('<link rel="preconnect" href="https://fonts.googleapis.com"><link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Noto+Sans+SC:wght@400;500;700&family=Space+Grotesk:wght@500;700&family=JetBrains+Mono:wght@500;600&display=swap">')
w(f"<style>{CSS}</style><div class='wrap'>")
w("<div class='eyebrow'>商超具身 BMK · kosmo 家电店 · 五层测评报告</div>")
w("<h1>Opus 5.5 + Agent2Act × G2：kosmo 三任务五层测评</h1>")
w(f"<p class='muted'>{E(META.get('subtitle', ''))}</p>")

# 01 封面
w("<section id='cover'><h2><span class='sec-n'>01</span>报告封面</h2><div class='cover'>")
w("<div><span class='k'>被测模型</span><div class='big' style='font-size:20px'>Opus 5.5 + Agent2Act</div><dl class='meta'>")
for kk, vv in META.get("cover", {}).items():
    w(f"<dt>{E(kk)}</dt><dd>{E(str(vv))}</dd>")
w("</dl></div>")
lo, hi = official_basic_ci
w(f"<div><span class='k'>官方总分 · 基础任务</span><div class='big'>{pct(official_basic)}</div><span class='note'>K01 + K02 等权；bootstrap 95% 区间 {pct(lo)}–{pct(hi)}</span></div>")
lo3, hi3 = task_rows['K03']['ci']
w(f"<div><span class='k'>官方总分 · 长程任务</span><div class='big'>{pct(official_long)}</div><span class='note'>K03；Wilson 95% 区间 {pct(lo3)}–{pct(hi3)}</span></div>")
w("<div><span class='k'>组内排名</span><div class='big' style='font-size:20px'>—</div><span class='note'>本轮只测了这一个被测方，没有排名</span></div>")
w("</div><p class='note'>官方总分 = 各任务严格成功率的等权平均，基础与长程分开报。每任务只有 5 回合（5 个布局 × 1 个种子），区间很宽，只能看大致水平。</p></section>")

# 02 总览
sub_mean = [e["progress"] or 0 for e in VALID]
inst_any = [r for r in inst_rows if r[2] is not None]
w("<section id='overview'><h2><span class='sec-n'>02</span>五层结果总览</h2><div class='five'>")
for lvl, color, name, val, metric, concl in META.get("five", []):
    w(f"<a href='#{lvl}' style='--l:var(--l-{color})'><span class='lv' style='--l:var(--l-{color})'>{E(name)}</span><span class='v'>{E(val)}</span><span class='m'>{E(metric)}</span><span class='c'>{E(concl)}</span></a>")
w("</div></section>")

# 03 Task
w("<section id='task'><h2><span class='sec-n'>03</span><span class='lv' style='--l:var(--l-task)'>Task</span>逐任务结果</h2>")
w("<div class='tbl'><table><thead><tr><th>任务</th><th>类型</th><th>回合</th><th>严格成功率（细线为 95% 区间）</th><th>进度分</th><th>安全调整分</th></tr></thead><tbody>")
for k in ("K01", "K02", "K03"):
    r = task_rows[k]
    w(f"<tr><td>{k} {TASK_ZH[k]}</td><td>{KIND_ZH[k]}</td><td class='num'>{r['n']}</td>"
      f"<td>{bar(r['sr'], *r['ci'], color='var(--l-task)')}<span class='note'>{r['k']}/{r['n']} = {pct(r['sr'])}，区间 {pct(r['ci'][0])}–{pct(r['ci'][1])}</span></td>"
      f"<td>{bar(r['progress'], color='var(--l-task)', outline=True)}<span class='note'>{pct(r['progress'])}</span></td><td class='num'>{pct(r['safe'])}</td></tr>")
w("</tbody></table></div>")
w("<h3>按布局</h3><div class='tbl'><table><thead><tr><th>任务</th>" + "".join(f"<th>L{i}</th>" for i in range(5)) + "</tr></thead><tbody>")
for k in ("K01", "K02", "K03"):
    cells = {e["layout"]: e for e in by.get(k, [])}
    w(f"<tr><td>{k} {TASK_ZH[k]}</td>")
    for i in range(5):
        e = cells.get(f"L{i}")
        if not e:
            w("<td><span class='pill na'>无效 / 缺</span></td>"); continue
        tag = "<span class='pill ok'>成功</span>" if e["success"] else "<span class='pill bad'>失败</span>"
        w(f"<td>{tag}<br><span class='note'>进度 {pct(e['progress'])} · 仿真 {e['sim_s']:.0f} s</span></td>")
    w("</tr>")
w("</tbody></table></div><p class='note'>每任务 5 回合 = 5 个布局 × 1 个种子。单任务样本太少，只报区间、不单独排名。进度分 = 达成的检查点 ÷ 检查点数（K03 的两个推车检查点在 G2 版里不考，见下方说明）。</p></section>")

# 04 Subtask
w("<section id='subtask'><h2><span class='sec-n'>04</span><span class='lv' style='--l:var(--l-sub)'>Subtask</span>隔离与链式</h2>")
w("<div class='na-box'>隔离模式（从干净的起始快照单独测每个子任务）本轮未测：需要先有成功回合的存档，本轮只跑了链式。下表是链式结果：每个检查点的达成率，以及“前一个检查点达成时，这个检查点也达成”的条件成功率。</div>")
w("<div class='tbl'><table><thead><tr><th>任务</th><th>检查点</th><th>达成</th><th>达成率</th><th>链式条件成功率</th></tr></thead><tbody>")
for k in ("K01", "K02", "K03"):
    for r in sub.get(k, []):
        if r["checkpoint"] in ("cart_held", "cart_at_counter"):
            continue
        w(f"<tr><td>{k}</td><td>{E(CP_ZH.get(r['checkpoint'], r['checkpoint']))}</td><td class='num'>{r['achieved']}/{r['n']}</td>"
          f"<td>{bar(r['rate'], color='var(--l-sub)')}</td><td class='num'>{pct(r['chain_cond'])}</td></tr>")
w("</tbody></table></div><p class='note'>误差累积（隔离成功率 − 链式条件成功率）要隔离结果才能算，本轮不报。</p></section>")

# 05 Instruction
w("<section id='instruction'><h2><span class='sec-n'>05</span><span class='lv' style='--l:var(--l-ins)'>Instruction</span>单步结果</h2>")
w("<p>把三张任务卡的检查点按动作大类归并，看每一类单步做到的比例。</p>")
w("<div class='tbl'><table><thead><tr><th>单步类别</th><th>样本（检查点 × 回合）</th><th>达成率</th></tr></thead><tbody>")
for cat, n, rate in inst_rows:
    w(f"<tr><td>{E(cat)}</td><td class='num'>{n}</td><td>{bar(rate, color='var(--l-ins)')}<span class='note'>{pct(rate)}</span></td></tr>")
w("</tbody></table></div>")
w("<div class='na-box'>稳定成功率与瞬时成功率的拆分、按语言变体（直接指名 → 有歧义应追问）的分级曲线本轮未测：每个任务只下发了一种指令，也没有单独评原子操作卡。</div></section>")

# 06 Capability
w("<section id='capability'><h2><span class='sec-n'>06</span><span class='lv' style='--l:var(--l-cap)'>Capability</span>能力雷达与评级</h2><div class='two'>")
svg = (D / "capability.svg").read_text() if (D / "capability.svg").exists() else ""
w(f"<div class='radar'>{svg}</div><div><div class='tbl'><table><thead><tr><th>能力</th><th>分数</th><th>评级</th><th>来源任务</th></tr></thead><tbody>")
caps = cap.get("capabilities") or {}
nodata = []
for cid, c in (caps.items() if isinstance(caps, dict) else []):
    sc = c.get("score")
    if sc is None:
        nodata.append(f"{cid} {c.get('name_zh', '')}"); continue
    g = c.get("grade") or "—（不评级）"
    ci = c.get("ci95")
    ci_s = f"<br><span class='note'>区间 {ci[0]:.2f}–{ci[1]:.2f}</span>" if ci else ""
    w(f"<tr><td><code>{E(cid)}</code> {E(c.get('name_zh', ''))}</td><td class='num'>{sc:.2f}{ci_s}</td><td>{E(str(g))}</td>"
      f"<td class='note'>{E(', '.join(c.get('tasks_used', []) or []))} · {c.get('episodes', 0)} 回合</td></tr>")
w("</tbody></table></div><p class='note'>评级 A ≥ 0.90，B 0.75–0.90，C 0.50–0.75，D &lt; 0.50；基线集成功率低于 30% 的能力只报分数、不评级。“较上一版”一列本轮没有上一版，略去。</p>")
if nodata:
    w(f"<div class='na-box'>本轮三个任务覆盖不到、没有数据的能力：{E('、'.join(nodata))}。</div>")
w("</div></div></section>")

# 07 Diagnosis
w("<section id='diagnosis'><h2><span class='sec-n'>07</span><span class='lv' style='--l:var(--l-dia)'>Diagnosis</span>失败原因与能力边界</h2>")
w("<h3>失败归因分布（全部失败回合，按首个没达成的检查点）</h3><div class='tbl'><table><thead><tr><th>归因</th><th>回合</th><th>占失败</th></tr></thead><tbody>")
for a, n in attr.most_common():
    w(f"<tr><td>{E(a)}</td><td class='num'>{n}</td><td>{bar(n / nfail if nfail else 0, color='var(--l-dia)')}<span class='note'>{pct(n / nfail if nfail else None)}</span></td></tr>")
w(f"</tbody></table></div><p class='note'>{trunc} 个回合跑到截止时间（2026-11-25 07:00）被截断；其余是判定卡时限到或 genie_sim 结束回合。</p>")
w("<div class='na-box'>能力上限增益（打开感知 / 抓取等真值开关后救回的回合比例）与能力边界（成功率跌到 50% 的难度位置）本轮未测：需要额外的真值开关回合和难度扫描回合。</div>")
w(f"<div class='callout'><b>本次结论</b>{''.join(f'<p>{E(x)}</p>' for x in META.get('conclusions', []))}</div></section>")

# 08 时间
w("<section id='time'><h2><span class='sec-n'>08</span>时间消耗</h2>")
gpu_h = META.get("gpu_hours")
w("<div class='tbl'><table><thead><tr><th>层</th><th>回合数</th><th>仿真时长</th><th>环境墙钟（单环境累计）</th><th>GPU 时</th><th>平均每回合墙钟</th></tr></thead><tbody>")
w(f"<tr><td>Task（链式）</td><td class='num'>{len(VALID)}</td><td class='num'>{T.get('sim_s_total', 0)/60:.1f} min</td><td class='num'>{wall_total/3600:.1f} h</td>"
  f"<td class='num'>{'—' if gpu_h is None else f'{gpu_h:.1f}'}</td><td class='num'>{(wall_total/len(VALID)/3600 if VALID else 0):.1f} h</td></tr>")
w("</tbody></table></div>")
share = inf_total / wall_total if wall_total else None
w(f"<p>墙钟里模型推理（Opus 5.5 经 Agent2Act 规划）占 <b>{pct(share)}</b>：共 {T.get('inference_calls', 0)} 次规划请求，累计 {inf_total/3600:.1f} h，平均每次 {(inf_total / max(1, T.get('inference_calls', 1))):.0f} s。"
  f"同步步进模式下推理期间物理暂停，推理只拉长墙钟，不占任务时限。本机桥共 {bridge.get('calls', 0)} 次 claude -p 调用，出错 {bridge.get('errors', 0)} 次，折合 API 价 ${bridge.get('cost_usd_total', 0)}。</p>")
w("<h3>任务用时：与时限对比（只统计成功回合）</h3>")
succ = [e for e in VALID if e["success"]]
if succ:
    w("<div class='tbl'><table><thead><tr><th>回合</th><th>用时（仿真 s）</th><th>时限</th></tr></thead><tbody>")
    for e in succ:
        lim = {"K01": 60, "K02": 180, "K03": 300}[e["spec"]]
        w(f"<tr><td>{e['spec']} {e['layout']}</td><td class='num'>{e['sim_s']:.1f}</td><td class='num'>{lim} s</td></tr>")
    w("</tbody></table></div>")
else:
    w("<div class='na-box'>本轮没有成功回合，任务用时对比无数据。遥操作人类基线本轮也没有。</div>")
w("</section>")

# 09 出错视频
w("<section id='videos'><h2><span class='sec-n'>09</span>出错视频</h2>")
clips = META.get("clips", [])
if clips:
    w("<div class='clips'>")
    for c in clips:
        w(f"<figure><video src='{E(c['src'])}' controls muted playsinline preload='metadata'></video><figcaption>{E(c['caption'])}</figcaption></figure>")
    w("</div>")
w(f"<p class='note'>{E(META.get('clips_note', ''))}</p></section>")

# 10 安全、运营与版本
w("<section id='safety'><h2><span class='sec-n'>10</span>安全、运营与版本信息</h2><div class='two'><div><div class='tbl'><table><thead><tr><th>安全与运营</th><th>数值</th></tr></thead><tbody>")
viol = Counter(v.get("type") if isinstance(v, dict) else str(v) for e in VALID for v in (e.get("violations") or []))
n_safe = sum(1 for e in VALID if e.get("safety_event"))
w(f"<tr><td>安全事件回合</td><td class='num'>{n_safe}/{len(VALID)}</td></tr>")
w(f"<tr><td>违规事件</td><td>{E(', '.join(f'{k} ×{v}' for k, v in viol.items()) or '无')}</td></tr>")
w("<tr><td>错物率、扰动恢复率、人工介入率、能耗</td><td class='note'>本轮未测</td></tr>")
w("</tbody></table></div></div><div><div class='tbl'><table><thead><tr><th>版本与复现</th><th>内容</th></tr></thead><tbody>")
for kk, vv in META.get("versions", {}).items():
    w(f"<tr><td>{E(kk)}</td><td>{E(str(vv))}</td></tr>")
inval = [e for e in EP if not e.get("valid")]
w(f"<tr><td>无效回合</td><td>{len(inval)} 个" + (": " + E("; ".join(f"{e['task']}（{e.get('invalid_reason')}）" for e in inval)) if inval else "") + "</td></tr>")
w("</tbody></table></div></div></div></section>")

# 11 链路测试
w("<section id='pipeline'><h2><span class='sec-n'>11</span>仿真链路测试报告</h2>")
for h3, items in META.get("pipeline", []):
    w(f"<h3>{E(h3)}</h3><ul>" + "".join(f"<li>{E(x)}</li>" for x in items) + "</ul>")
w("</section>")

# 附录
w("<section id='appendix'><h2><span class='sec-n'>附</span>逐回合判定记录</h2><div class='tbl'><table><thead><tr><th>回合</th><th>结果</th><th>结束原因</th><th>进度</th><th>首个失败检查点</th><th>仿真 s</th><th>墙钟 h</th><th>规划次数</th><th>扣分标签</th></tr></thead><tbody>")
OKP, BADP = "<span class='pill ok'>成功</span>", "<span class='pill bad'>失败</span>"
for e in sorted(VALID, key=lambda e: (e["spec"], e["layout"])):
    w(f"<tr><td>{e['spec']} {e['layout']}</td><td>{OKP if e['success'] else BADP}</td>"
      f"<td class='num'>{E(str(e['end_reason']))}</td><td class='num'>{pct(e['progress'])}</td><td>{E(CP_ZH.get(e.get('first_failed_step') or '', e.get('first_failed_step') or '—'))}</td>"
      f"<td class='num'>{e['sim_s']:.1f}</td><td class='num'>{(e.get('wall_s') or 0)/3600:.1f}</td><td class='num'>{e['agent2act']['inference_ok']}</td>"
      f"<td class='note'>{E(', '.join(e.get('penalties') or []) or '—')}</td></tr>")
w("</tbody></table></div><p class='note'>完整字段（含连续指标、Agent2Act 最后一条指令、genie_sim 自带检查结果）见同目录 episodes.jsonl。</p></section></div>")
OUTF.parent.mkdir(parents=True, exist_ok=True)
OUTF.write_text("\n".join(o), encoding="utf-8")
print("wrote", OUTF)
