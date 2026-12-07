"""仿真链路测试报告（与五层测评报告分开）：genie_sim + 判定钩子 + Agent2Act + claude -p 批跑这条链路是否可用。
  python3 gen_pipeline_report.py <数据目录（summary.json、episodes.jsonl、meta.json、clips/）> <输出 html>
测试项、结论、时间线、遗留问题都按数据和看门狗日志自动判定（规则在本文件 TESTS / open_issues），不手写。"""
import html
import json
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from report_style import CSS, generator_note  # noqa: E402
from report_auto import TASK_ZH, END_ZH, END_DEF, efforts_txt, end_class, class_counts, unfinished_txt  # noqa: E402
import meta_static as MS  # noqa: E402

D = Path(sys.argv[1]); OUTF = Path(sys.argv[2])
S = json.load(open(D / "summary.json"))
EP = [json.loads(l) for l in open(D / "episodes.jsonl") if l.strip()]
__import__("report_auto").use_episodes(EP)   # K02 名字跟着数据里的任务走（保温壶 / 橘子）
META = json.load(open(D / "meta.json")) if (D / "meta.json").exists() else {}
V = [e for e in EP if e.get("valid")]
INV = [e for e in EP if not e.get("valid")]
E = html.escape
TZ = timezone(timedelta(hours=8))
B = S.get("bridge", {}); RUN = S.get("run") or {}
TMAX = META.get("t_max", {})


def ts(x, fmt="%m-%d %H:%M"):
    return datetime.fromtimestamp(x, TZ).strftime(fmt) if x else "—"


def short(t):
    return t.replace("g2op_manip_kosmo_", "").replace("g2m_manip_kosmo_", "").replace("g1a2a_", "")


n_launch, n_valid = len(EP), len(V)
rc0 = [e for e in V if str(e.get("sim_rc")) == "0"]
hard = [e for e in V if e.get("hard_stops")]
resumed = [e for e in V if len(e.get("segments") or []) > 1]
# 有录像 = 有全长评测视频（eval_video.py 的 <task>_full.mp4）或报告片段（pick_clips.py 的 _fail / _success，旧数据 _last11s），
# 或原始录像在（episodes.jsonl 的 has_video）。原来只认 _last11s，换成 pick_clips 命名后整轮显示 0/15（2026-11-30）
clips = {p.name.rsplit("_", 1)[0] for suf in ("full", "fail", "success", "last11s") for p in (D / "clips").glob(f"*_{suf}.mp4")}
clips |= {e["task"] for e in EP if e.get("has_video")}
no_clip = [e for e in V if e["task"] not in clips]
a2a_err = sum(e["agent2act"]["inference_err"] for e in V)
ik = sum(e.get("ik_events") or 0 if isinstance(e.get("ik_events"), int) else len(e.get("ik_events") or []) for e in V)
sim_total = sum(e["sim_s"] for e in V); wall_total = sum(e.get("wall_s") or 0 for e in V)
inf_total = sum(e["agent2act"]["inference_s"] for e in V)
dec_s = B["secs_total"] / B["calls"] if B.get("calls") else 0
err_rate = B["errors"] / B["calls"] if B.get("calls") else 0
ratio = [e["sim_s"] / TMAX[e["spec"]] for e in V if TMAX.get(e["spec"])]
short_eps = [e for e in V if TMAX.get(e["spec"]) and e["sim_s"] < 0.15 * TMAX[e["spec"]] and not str(e.get("end_reason", "")).startswith("violation")]
events = RUN.get("watchdog_events") or []
quota = [ev for ev in events if "额度用完" in ev]
wd_err = [ev for ev in events if "出错" in ev and "看门狗" in ev]
par_max = max((int(c.get("max_parallel") or 0) for c in (RUN.get("configs") or {}).values()), default=0)

P, F, W = "<span class='pill ok'>通过</span>", "<span class='pill bad'>未通过</span>", "<span class='pill warn'>部分</span>"


def pf(ok, part=False):
    return P if ok else (W if part else F)


TESTS = [
    ("场景与任务加载", "每个任务起一次仿真，看有没有状态记录",
     pf(not INV, n_valid > 0), f"{n_valid}/{n_launch} 有状态记录" + (f"；无效：{'、'.join(short(e['task']) + '（' + str(e.get('invalid_reason')) + '）' for e in INV)}" if INV else "")),
    ("判定与重判", "钩子在线判定，离线按判定卡重判", pf(n_valid > 0), f"{n_valid} 个回合重判出结果（检查点、违规、连续指标）"),
    ("规划器接入", "Agent2Act → 本机 Vertex 代理 → Vertex AI Gemini" if B.get("backend") == "vertex" else "Agent2Act → 本机桥 → claude -p", pf(a2a_err == 0 and B.get("calls", 0) > 0, B.get("calls", 0) > 0),
     f"{B.get('calls', 0):,} 次调用，桥报错 {B.get('errors', 0)} 次（{100 * err_rate:.1f}%），Agent2Act 侧最终失败 {a2a_err} 次"),
    ("运动执行", "Agent2Act 下发末端位姿，genie_sim IK 执行", pf(True), f"记录 IK 异常 {ik} 次"),
    ("回合正常收尾", "到时限 / 截止时回合自己结束，返回码 0", pf(len(rc0) == n_valid, bool(rc0)),
     f"{len(rc0)}/{n_valid} 返回码 0" + (f"；{len(hard)} 个有被硬停的段：{'、'.join(short(e['task']) for e in hard)}" if hard else "")),
    ("额度暂停与续跑", "看门狗检测额度、存档、恢复后续跑", pf(not quota or (resumed and not wd_err), bool(resumed)),
     (f"额度用完 {len(quota)} 次；续跑拼接 {len(resumed)} 个回合" if quota else "本轮没有碰到额度上限") + (f"；看门狗出错 {len(wd_err)} 次" if wd_err else "")),
    ("评测录像", "头部 + 右腕相机，叠加判定面板", pf(not no_clip, len(no_clip) < n_valid),
     f"{n_valid - len(no_clip)}/{n_valid} 有录像" + (f"；缺：{'、'.join(short(e['task']) for e in no_clip)}" if no_clip else "")),
    ("并行", "多卡多槽同时跑", pf(par_max > 1), f"批跑配置最大并行 {par_max or '—'}"),
    ("回合时长够用", "仿真推进时间对比判定卡时限", pf(bool(ratio) and sum(ratio) / len(ratio) >= 0.5),
     f"平均推进到时限的 {100 * sum(ratio) / len(ratio):.0f}%（{min(e['sim_s'] for e in V):.0f}–{max(e['sim_s'] for e in V):.0f} s）" if ratio else "—"),
]
if __import__("os").environ.get("A2A_ROBOT", "").lower() == "g1":   # G1 链路（tools/g1/a2a/）：桥 + G1 运行器，没有看门狗续跑
    _g1 = {"运动执行": ("Agent2Act 用 G1 URDF 解 IK（双臂 + 腰），G1 桥转成关节目标给 G1 运行器", None, None),
           "额度暂停与续跑": ("G1 批跑没有看门狗：额度用完时桥连续收到错误后结束回合（结束类别：未完成·额度），不存档续跑",
                         pf(not quota, True), "本轮没有碰到额度上限" if not quota else f"额度用完 {len(quota)} 次，没有续跑"),
           "评测录像": ("第三人称 + 头部相机（G1 运行器录像），报告片段由 g1_clips.py 剪", None, None)}
    TESTS = [(n, _g1[n][0], _g1[n][1] or st, _g1[n][2] or tx) if n in _g1 else (n, d, st, tx) for n, d, st, tx in TESTS]


def open_issues():
    out = []
    if ratio and sum(ratio) / len(ratio) < 0.5:
        out.append((f"规划太慢：每次决策约 {dec_s:.0f} 秒", f"平均只推进到时限的 {100 * sum(ratio) / len(ratio):.0f}%，成绩被时间截断",
                    "换更快的规划档或加大每次下发的步数；按判定卡时限反推每回合墙钟预算"))
    if quota:
        out.append((f"规划额度用完 {len(quota)} 次", "批跑暂停、部分回合被硬停或没跑", "正式评测走 API 计费，或按额度预估并行度"))
    if hard:
        out.append((f"{len(hard)} 个回合有被硬停的段", "这些段没有录像 / 判定记录不全", "暂停前先发墙钟截止信号，让回合正常收尾再停"))
    seg = [e for e in V if end_class(e) == "unfinished_segment"]
    if seg:
        out.append((f"{len(seg)} 个回合被 Genie Sim 分段步数上限截断", "、".join(short(e["task"]) for e in seg) + "：判定卡没判完回合就结束，算未完成",
                    "评测时开 BMK_CARD_END=1，回合长度交给判定卡"))
    if INV:
        out.append((f"{len(INV)} 个回合无效", "；".join(f"{short(e['task'])}：{e.get('invalid_reason')}" for e in INV), "查仿真日志后重跑"))
    for e in short_eps:
        out.append((f"{short(e['task'])} 只推进 {e['sim_s']:.1f} 秒就结束（{e.get('end_reason')}）", "该回合数据很短",
                    "查 genie_sim 各段 StepOut 是否提前触发"))
    if wd_err:
        out.append(("看门狗运行出错", "；".join(ev[:80] for ev in wd_err[:3]), "看 watchdog_<run>.log"))
    if err_rate > 0.1:
        out.append((f"本机桥报错率 {100 * err_rate:.0f}%", "重试拉长墙钟", "看 bridge.log"))
    return out


o = []; w = o.append
w('<title>仿真链路测试报告</title><meta name="claude:viewport-fit-sides" content="cover">')
w('<link rel="preconnect" href="https://fonts.googleapis.com"><link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Noto+Sans+SC:wght@400;500;700&family=Space+Grotesk:wght@500;700&family=JetBrains+Mono:wght@500;600&display=swap">')
w(f"<style>{CSS}.flow{{display:flex;flex-wrap:wrap;gap:8px;align-items:stretch}}.flow>div{{background:var(--surface);border:1px solid var(--line);border-radius:8px;padding:10px 12px;flex:1 1 150px;display:grid;gap:2px;align-content:start}}"
  ".flow b{{font-size:13.5px}}.flow span{{font-size:12px;color:var(--muted)}}.flow i{{align-self:center;font-style:normal;color:var(--muted);flex:0 0 auto}}"
  ".kpi{{display:grid;gap:10px;grid-template-columns:repeat(auto-fit,minmax(150px,1fr))}}.kpi>div{{background:var(--surface);border:1px solid var(--line);border-radius:8px;padding:12px 14px;display:grid;gap:2px}}"
  ".kpi .v{{font-family:var(--f-head);font-size:24px;font-weight:700;font-variant-numeric:tabular-nums}}</style><div class='wrap'>")
w(f"<div class='eyebrow'>{E(getattr(MS, 'EYEBROW', '商超具身 BMK · kosmo'))} · 仿真链路测试报告</div>")
w(f"<h1>{E(META.get('dut_short', ''))} 评测链路测试</h1>")
w(f"<p class='muted'>测的是链路本身能不能稳定跑完、留下可判定的数据，不评机器人做得好不好（成绩见五层测评报告）。"
  f"数据：{E(META.get('subtitle', ''))}</p>")
link = META.get("five_layer_report_url") or "../five_layer/index.html"
w(f"<p class='note'>配套：<a href='{E(link)}'>五层测评报告</a></p>")

# 01 结论（规则：测试项全部通过 = 可用；只有“时长 / 额度”类未通过 = 可用但受限）
fails = [t for t in TESTS if t[2] != P]
core_ok = all(t[2] == P for t in TESTS[:4])
w("<section id='verdict'><h2><span class='sec-n'>01</span>测试结论</h2><div class='callout concl'><b>"
  + ("链路可用，各项测试通过" if not fails else ("链路可用，能出可判定的数据；有 " + str(len(fails)) + " 项未完全通过" if core_ok else "链路有阻断问题，见下表"))
  + "</b><ul>")
for t in fails:
    w(f"<li>{E(t[0])}：{E(t[3])}</li>")
w(f"<li>规划器每次决策平均 {dec_s:.0f} 秒，占墙钟的 {100 * inf_total / wall_total:.0f}%；仿真时间是墙钟的 {100 * sim_total / wall_total:.1f}%</li>" if wall_total else "")
w("</ul></div><div class='kpi'>"
  f"<div><span class='k'>有效回合</span><span class='v'>{n_valid}/{n_launch}</span><span class='note'>有状态记录、可重判</span></div>"
  f"<div><span class='k'>正常收尾</span><span class='v'>{len(rc0)}/{n_valid}</span><span class='note'>返回码 0</span></div>"
  f"<div><span class='k'>有评测录像</span><span class='v'>{n_valid - len(no_clip)}/{n_valid}</span><span class='note'>头部 + 右腕 + 判定面板</span></div>"
  f"<div><span class='k'>存档续跑</span><span class='v'>{len(resumed)}</span><span class='note'>额度用完 {len(quota)} 次</span></div>"
  f"<div><span class='k'>规划调用</span><span class='v'>{B.get('calls', 0):,}</span><span class='note'>报错 {B.get('errors', 0)} 次，重试后失败 {a2a_err} 次</span></div>"
  f"<div><span class='k'>每次决策</span><span class='v'>{dec_s:.1f} s</span><span class='note'>推理强度 {E(efforts_txt(B) or '—')}，平均输出 {B.get('out_tokens_avg', 0):,} token</span></div>"
  f"<div><span class='k'>仿真 / 墙钟</span><span class='v'>{sim_total:.0f} s / {wall_total / 3600:.1f} h</span><span class='note'>推理期间物理暂停</span></div>"
  + (f"<div><span class='k'>Gemini token</span><span class='v'>{(B.get('in_tokens_total', 0) + B.get('out_tokens_total', 0) + B.get('thought_tokens_total', 0)) / 1e6:.1f} M</span><span class='note'>输入 + 输出 + 思考，Vertex AI 计费</span></div>"
     if B.get("backend") == "vertex" else
     f"<div><span class='k'>API 等价费用</span><span class='v'>${B.get('cost_usd_total', 0):.0f}</span><span class='note'>按 claude -p 报的价折算</span></div>")
  + "</div></section>")

# 02 链路组成
w("<section id='chain'><h2><span class='sec-n'>02</span>链路组成</h2>")
for row in (MS.CHAIN, MS.BATCH):
    w("<div class='flow'>" + "<i>→</i>".join(f"<div><b>{E(a)}</b><span>{E(b)}</span></div>" for a, b in row) + "</div>")
w("<div class='tbl'><table><thead><tr><th>组件</th><th>版本 / 位置</th></tr></thead><tbody>")
for k, v in META.get("versions", {}).items():
    w(f"<tr><td>{E(k)}</td><td>{E(str(v))}</td></tr>")
w("</tbody></table></div></section>")

# 03 测试项
w("<section id='tests'><h2><span class='sec-n'>03</span>测试项与结果</h2><div class='tbl'><table><thead><tr><th>测试项</th><th>怎么测</th><th>结果</th><th>依据</th></tr></thead><tbody>")
for a, b, c, d in TESTS:
    w(f"<tr><td>{E(a)}</td><td>{E(b)}</td><td>{c}</td><td>{E(d)}</td></tr>")
w("</tbody></table></div></section>")

# 04 运行记录
ORDER = {"open_microwave": "K01", "move_orange": "K02", "move_thermos": "K02", "cart_drinks": "K03"}


def _key(e):
    t = short(e["task"])
    return e.get("spec") or ORDER.get(t.rsplit("_", 1)[0], "K9"), e.get("layout") or t.rsplit("_", 1)[1].upper()


def ecell(e):
    c = end_class(e)
    cls = "ok" if c == "success" else ("warn" if c.startswith("unfinished") else ("na" if c == "invalid" else "bad"))
    why = e.get("end_class_why")
    return f"<span class='pill {cls}'>{E(END_ZH.get(c, c))}</span>" + (f"<br><span class='note'>{E(why)}</span>" if why else "")


_cd, _cf, _cu = class_counts(V)
w("<section id='runs'><h2><span class='sec-n'>04</span>逐回合运行记录</h2><div class='tbl'><table><thead><tr><th>回合</th><th>结束类别</th><th>批次</th><th>开始</th><th>返回码</th><th>仿真 s</th><th>墙钟 h</th><th>决策次数</th><th>每次决策 s</th><th>仿真 / 墙钟</th><th>录像</th></tr></thead><tbody>")
for e in sorted(EP, key=_key):
    sp, lay = _key(e)
    nm = f"{sp} {TASK_ZH.get(sp, '')} {lay}"
    if not e.get("valid"):
        w(f"<tr><td>{E(nm)}</td><td>{ecell(e)}</td><td colspan='9' class='note'>无效：{E(str(e.get('invalid_reason') or ''))}</td></tr>")
        continue
    a = e["agent2act"]; ws = e.get("wall_s") or 0
    segtxt = " → ".join(s["run"].replace("a2a_", "") + (f"（从 {s['restore_at_s']:.0f} s 续）" if s.get("restore_at_s") else "") for s in e.get("segments") or [])
    rc = "硬停" if e.get("hard_stops") and str(e.get("sim_rc")) != "0" else E(str(e.get("sim_rc")))
    vid = "有" if e["task"] in clips else "<span class='muted'>无</span>"
    st = ts((e.get("windows") or [[None]])[0][0])
    w(f"<tr><td>{E(nm)}</td><td>{ecell(e)}</td><td class='note'>{E(segtxt)}</td><td class='num'>{st}</td><td class='num'>{rc}</td><td class='num'>{e['sim_s']:.1f}</td>"
      f"<td class='num'>{ws / 3600:.2f}</td><td class='num'>{a['inference_ok']}</td><td class='num'>{a['inference_s'] / max(a['inference_ok'], 1):.1f}</td>"
      f"<td class='num'>{(100 * e['sim_s'] / ws) if ws else 0:.1f}%</td><td>{vid}</td></tr>")
w(f"</tbody></table></div><p class='note'>墙钟是各段运行时间之和，不含额度暂停。结束类别：{E(END_DEF)}"
  f"本轮做完 {_cd}，失败 {_cf}，未完成 {_cu}" + (f"（{E(unfinished_txt(V))}）" if _cu else "") + f"，无效 {len(INV)}。</p></section>")

# 05 时间线：各批次开始 + 看门狗事件
tl = []
for rid, c in (RUN.get("configs") or {}).items():
    if c.get("started"):
        tl.append((c["started"], ts(c["started"]), f"批次 {rid} 开始：配置 {c.get('a2a_config')}，并行 {c.get('max_parallel') or '—'}，截止 {c.get('deadline')}"))
for ev in events:
    if any(k in ev for k in ("额度", "起调度", "暂停", "截止", "全部完成", "出错", "看门狗启动", "并行")):
        try:
            t = datetime.strptime(f"{datetime.fromtimestamp(RUN.get('start_epoch') or 0, TZ).year}-{ev[:14]}", "%Y-%m-%d %H:%M:%S").replace(tzinfo=TZ).timestamp()
        except ValueError:
            t = 0
        tl.append((t, ev[:11], ev[15:]))
if RUN.get("end_epoch"):
    tl.append((RUN["end_epoch"], ts(RUN["end_epoch"]), "最后一个回合结束"))
w("<section id='timeline'><h2><span class='sec-n'>05</span>批跑时间线</h2>")
if tl:
    w("<div class='tbl'><table><thead><tr><th>时间</th><th>事件</th></tr></thead><tbody>")
    for _, t, ev in sorted(tl, key=lambda x: x[0]):
        w(f"<tr><td class='num'>{E(t)}</td><td>{E(ev[:220])}</td></tr>")
    w("</tbody></table></div>")
else:
    w("<div class='na-box'>没有批次配置和看门狗日志（早于记录功能的批次）。</div>")
w("<p class='note'>来自各批次 run_config.json 和看门狗日志 watchdog_&lt;run&gt;.json。</p></section>")

# 06 遗留问题
iss = open_issues()
w("<section id='open'><h2><span class='sec-n'>06</span>遗留问题与建议</h2>")
if iss:
    w("<div class='tbl'><table><thead><tr><th>问题</th><th>影响</th><th>建议</th></tr></thead><tbody>")
    for a, b, c in iss:
        w(f"<tr><td>{E(a)}</td><td>{E(b)}</td><td>{E(c)}</td></tr>")
    w("</tbody></table></div>")
else:
    w("<div class='na-box'>本轮没有发现遗留问题。</div>")
w("</section>")

# 07 环境
w("<section id='p110'><h2><span class='sec-n'>07</span>运行环境</h2><ul>" + "".join(f"<li>{E(x)}</li>" for x in MS.P110_ENV) + "</ul>"
  "<p class='note'>接入 genie_sim 和批跑中修过的问题记录在 docs/kosmo_tasks/a2a_g2_eval_log.md。</p></section></div>")

w(generator_note("gen_pipeline_report.py"))
OUTF.parent.mkdir(parents=True, exist_ok=True)
# 自带 doctype / 字符集：经不声明字符集的服务器或隧道打开时不乱码（12-07）；发布时外层骨架里的重复 doctype 会被忽略
OUTF.write_text("<!doctype html><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1,viewport-fit=cover'>"
                "<style>body{margin:0}</style>" + "\n".join(o), encoding="utf-8")
print("wrote", OUTF)
