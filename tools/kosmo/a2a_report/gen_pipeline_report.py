"""仿真链路测试报告（与五层测评报告分开）：genie_sim + 判定钩子 + Agent2Act + claude -p 在 P110 上批跑这一整条链路是否可用。
  python3 gen_pipeline_report.py <数据目录（summary.json、episodes.jsonl、meta.json、clips/）> <输出 html>
数字从回合数据算；接入 / 批跑中修的问题和 P110 环境来自 meta_static.py。"""
import html
import json
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from report_style import CSS  # noqa: E402
from meta_static import P110_ENV  # noqa: E402

D = Path(sys.argv[1]); OUTF = Path(sys.argv[2])
S = json.load(open(D / "summary.json"))
EP = [json.loads(l) for l in open(D / "episodes.jsonl") if l.strip()]
META = json.load(open(D / "meta.json")) if (D / "meta.json").exists() else {}
V = [e for e in EP if e.get("valid")]
E = html.escape
TZ = timezone(timedelta(hours=8))
TASK_ZH = {"K01": "开微波炉", "K02": "移保温壶", "K03": "饮料放进购物车"}

B = S.get("bridge", {}); T = S.get("time", {})
n_launch = len(EP); n_valid = len(V)
rc0 = sum(1 for e in V if str(e.get("sim_rc")) == "0")
hard = n_valid - rc0
resumed = [e for e in V if len(e.get("segments") or []) > 1]
clips = {p.name.replace("_last11s.mp4", "") for p in (D / "clips").glob("*_last11s.mp4")}
with_clip = sum(1 for e in V if e["task"] in clips)
a2a_err = sum(e["agent2act"]["inference_err"] for e in V)
ik = sum(len(e.get("ik_events") or []) for e in V)
sim_total = sum(e["sim_s"] for e in V); wall_total = sum(e.get("wall_s") or 0 for e in V)
inf_total = sum(e["agent2act"]["inference_s"] for e in V)
dec_s = B["secs_total"] / B["calls"] if B.get("calls") else 0
err_rate = B["errors"] / B["calls"] if B.get("calls") else 0

o = []; w = o.append
w('<title>仿真链路测试报告</title><meta name="claude:viewport-fit-sides" content="cover">')
w('<link rel="preconnect" href="https://fonts.googleapis.com"><link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Noto+Sans+SC:wght@400;500;700&family=Space+Grotesk:wght@500;700&family=JetBrains+Mono:wght@500;600&display=swap">')
w(f"<style>{CSS}.flow{{display:flex;flex-wrap:wrap;gap:8px;align-items:stretch}}.flow>div{{background:var(--surface);border:1px solid var(--line);border-radius:8px;padding:10px 12px;flex:1 1 150px;display:grid;gap:2px;align-content:start}}"
  ".flow b{{font-size:13.5px}}.flow span{{font-size:12px;color:var(--muted)}}.flow i{{align-self:center;font-style:normal;color:var(--muted);flex:0 0 auto}}"
  ".kpi{{display:grid;gap:10px;grid-template-columns:repeat(auto-fit,minmax(150px,1fr))}}.kpi>div{{background:var(--surface);border:1px solid var(--line);border-radius:8px;padding:12px 14px;display:grid;gap:2px}}"
  ".kpi .v{{font-family:var(--f-head);font-size:24px;font-weight:700;font-variant-numeric:tabular-nums}}</style><div class='wrap'>")
w("<div class='eyebrow'>商超具身 BMK · kosmo 家电店 · 仿真链路测试报告</div>")
w("<h1>genie_sim × Agent2Act × Opus 5.5：仿真评测链路测试</h1>")
w("<p class='muted'>测的是链路本身能不能稳定跑完、留下可判定的数据，不评机器人做得好不好（成绩见五层测评报告）。"
  "测试数据来自同一次批跑：P110，2026-11-24 22:11 至 11-25 07:55，15 个回合。</p>")
if META.get("five_layer_report_url"):
    w(f"<p class='note'>配套：<a href='{E(META['five_layer_report_url'])}'>五层测评报告</a></p>")

# 01 结论
w("<section id='verdict'><h2><span class='sec-n'>01</span>测试结论</h2>")
w("<div class='callout'><p><b>链路可用，能出可判定的数据；瓶颈在规划速度和额度，不在仿真。</b></p>"
  f"<p>15 个回合里 {n_valid} 个留下完整状态记录并能按判定卡重判，{rc0} 个仿真进程正常退出（返回码 0，另 {hard} 个是额度暂停时被硬停），"
  f"{len(resumed)} 个被额度打断后从存档接着跑并拼接成功。唯一无效的回合（保温壶 L2）刚启动就碰上额度用完被停掉，不是链路故障。"
  f"规划器每次决策平均 {dec_s:.0f} 秒，占墙钟的 {100 * inf_total / wall_total:.0f}%；仿真时间只有墙钟的 {100 * sim_total / wall_total:.1f}%。</p></div>")
w("<div class='kpi'>"
  f"<div><span class='k'>有效回合</span><span class='v'>{n_valid}/{n_launch}</span><span class='note'>有状态记录、可重判</span></div>"
  f"<div><span class='k'>仿真正常退出</span><span class='v'>{rc0}/{n_valid}</span><span class='note'>返回码 0；其余 {hard} 个为额度暂停硬停</span></div>"
  f"<div><span class='k'>有评测录像</span><span class='v'>{with_clip}/{n_valid}</span><span class='note'>缺的 2 个是额度暂停时硬停</span></div>"
  f"<div><span class='k'>存档续跑</span><span class='v'>{len(resumed)}</span><span class='note'>两段状态按存档点拼接</span></div>"
  f"<div><span class='k'>规划调用</span><span class='v'>{B.get('calls', 0):,}</span><span class='note'>桥报错 {B.get('errors', 0)} 次（{100 * err_rate:.1f}%），重试后 Agent2Act 侧失败 {a2a_err} 次</span></div>"
  f"<div><span class='k'>每次决策</span><span class='v'>{dec_s:.1f} s</span><span class='note'>推理强度 low，平均输出 {B.get('out_tokens_avg', 0):,} token</span></div>"
  f"<div><span class='k'>仿真 / 墙钟</span><span class='v'>{sim_total:.0f} s / {wall_total / 3600:.1f} h</span><span class='note'>推理期间物理暂停</span></div>"
  f"<div><span class='k'>API 等价费用</span><span class='v'>${B.get('cost_usd_total', 0):.0f}</span><span class='note'>走 Claude Code 额度，未实际计费</span></div>"
  "</div></section>")

# 02 链路组成
w("<section id='chain'><h2><span class='sec-n'>02</span>链路组成</h2><div class='flow'>"
  "<div><b>genie_sim 任务</b><span>15 个 g2op_manip_kosmo_*，Isaac Sim 6.2，物理 60 Hz / 控制 30 Hz</span></div><i>→</i>"
  "<div><b>判定钩子</b><span>BmkJudgeHook：20 Hz 读状态，按 K01–K03 在线判定、存档、录像、墙钟截止</span></div><i>→</i>"
  "<div><b>Agent2Act</b><span>genie_sim 自带，motion 模式，末端位姿 + 夹爪</span></div><i>→</i>"
  "<div><b>本机桥</b><span>claude_messages_bridge.py，端口 18996，记每次调用</span></div><i>→</i>"
  "<div><b>claude -p</b><span>Opus 5.5，P110 本机登录</span></div></div>"
  "<div class='flow'>"
  "<div><b>p110_a2a_launch.sh</b><span>Mac：把工作站代码、任务、genie_sim 改动同步到 P110</span></div><i>→</i>"
  "<div><b>p110_a2a_batch.sh</b><span>选卡、限并行、按截止时间分墙钟</span></div><i>→</i>"
  "<div><b>p110_a2a_episode.sh</b><span>每回合一个 ctr 容器：起 Agent2Act + 仿真</span></div><i>→</i>"
  "<div><b>看门狗</b><span>p110_a2a_watchdog.py：额度检测、暂停存档、恢复续跑</span></div><i>→</i>"
  "<div><b>离线</b><span>a2a_report_data.py 重判、p110_clips.py 剪视频</span></div></div>")
w("<div class='tbl'><table><thead><tr><th>组件</th><th>版本 / 位置</th></tr></thead><tbody>")
for k, v in META.get("versions", {}).items():
    w(f"<tr><td>{E(k)}</td><td>{E(str(v))}</td></tr>")
w("</tbody></table></div></section>")

# 03 测试项
P, F, W = "<span class='pill ok'>通过</span>", "<span class='pill bad'>未通过</span>", "<span class='pill warn'>部分</span>"
rows = [
    ("场景与任务加载", "15 个任务各起一次", W, f"{n_valid}/15 起来并有状态；保温壶 L2 启动时撞上额度暂停被停掉"),
    ("物体跟踪与判定", "钩子在线判定 + 离线按判定卡重判", P, "门角、物体位姿、抓持、违规事件都读得到；购物车朝上轴漏标导致误判倾倒，已修并重判"),
    ("规划器接入", "Agent2Act → 桥 → claude -p", P, f"{B.get('calls', 0):,} 次调用，桥报错 {B.get('errors', 0)} 次全部重试成功"),
    ("运动执行", "Agent2Act 下发末端位姿，genie_sim IK 执行", P, f"软 IK 模式下记录 IK 异常 {ik} 次"),
    ("墙钟截止", "BMK_WALL_DEADLINE 到点让回合正常结束", P, f"到截止的回合都返回码 0、录像 / frames.json / 判定记录齐全；{hard} 个被额度暂停硬停的没走到这一步"),
    ("额度暂停与续跑", "看门狗检测额度、存档、恢复后从存档续跑", W, f"{len(resumed)} 个回合续跑拼接成功；恢复时起新调度卡住 10 分钟、新一批没记进汇总（早上手工补）"),
    ("评测录像", "头部 + 右腕相机，叠加判定面板", W, f"{with_clip}/{n_valid} 有录像；额度暂停时硬停的回合段没有"),
    ("并行", "P110 5 张卡，每卡多槽", P, "15 个并行、6 个并行都跑起来过；本轮受额度限制最多用到 7 个"),
    ("回合时长是否够用", "仿真时间对比判定卡时限", F, "每回合只推进 2–57 秒仿真（时限 60 / 180 / 300 秒），规划太慢"),
]
w("<section id='tests'><h2><span class='sec-n'>03</span>测试项与结果</h2><div class='tbl'><table><thead><tr><th>测试项</th><th>怎么测</th><th>结果</th><th>依据</th></tr></thead><tbody>")
for a, b, c, d in rows:
    w(f"<tr><td>{E(a)}</td><td>{E(b)}</td><td>{c}</td><td>{E(d)}</td></tr>")
w("</tbody></table></div></section>")

# 04 运行记录
w("<section id='runs'><h2><span class='sec-n'>04</span>逐回合运行记录</h2><div class='tbl'><table><thead><tr><th>回合</th><th>批次</th><th>返回码</th><th>仿真 s</th><th>墙钟 h</th><th>决策次数</th><th>每次决策 s</th><th>仿真 / 墙钟</th><th>录像</th></tr></thead><tbody>")
ORDER = {"open_microwave": "K01", "move_thermos": "K02", "cart_drinks": "K03"}
def _key(e):
    t = e["task"].replace("g2op_manip_kosmo_", "")
    return e.get("spec") or ORDER.get(t.rsplit("_", 1)[0], "K9"), e.get("layout") or t.rsplit("_", 1)[1].upper()
for e in sorted(EP, key=_key):
    sp, lay = _key(e)
    name = f"{sp} {TASK_ZH.get(sp, '')} {lay}"
    if not e.get("valid"):
        w(f"<tr><td>{E(name)}</td><td colspan='8' class='note'>无效：{E(e.get('invalid_reason') or '')}</td></tr>")
        continue
    a = e["agent2act"]; ws = e.get("wall_s") or 0
    segs = e.get("segments") or []
    rc = "硬停" if e.get("sim_rc") is None else E(str(e.get("sim_rc")))
    vid = "有" if e["task"] in clips else "<span class='muted'>无</span>"
    segtxt = " → ".join(s["run"].replace("a2a_", "") + (f"（从 {s['restore_at_s']:.0f} s 续）" if s.get("restore_at_s") else "") for s in segs)
    w(f"<tr><td>{E(name)}</td><td class='note'>{E(segtxt)}</td><td class='num'>{rc}</td><td class='num'>{e['sim_s']:.1f}</td>"
      f"<td class='num'>{ws / 3600:.2f}</td><td class='num'>{a['inference_ok']}</td><td class='num'>{a['inference_s'] / max(a['inference_ok'], 1):.1f}</td>"
      f"<td class='num'>{100 * e['sim_s'] / ws:.1f}%</td><td>{vid}</td></tr>" if ws else
      f"<tr><td>{E(name)}</td><td class='note'>{E(segtxt)}</td><td class='num'>{rc}</td><td class='num'>{e['sim_s']:.1f}</td><td class='num'>—</td><td class='num'>{a['inference_ok']}</td><td class='num'>—</td><td class='num'>—</td><td>{vid}</td></tr>")
w("</tbody></table></div><p class='note'>批次：221054 = 24 日 22:11 首批；221054_w1 = 25 日 02:04 额度恢复后看门狗起的一批；071248 = 25 日 07:13 补跑。墙钟含被额度暂停前后的各段，不含暂停本身。</p></section>")

# 05 时间线
w("<section id='timeline'><h2><span class='sec-n'>05</span>批跑时间线</h2><div class='tbl'><table><thead><tr><th>时间</th><th>事件</th></tr></thead><tbody>")
for t, ev in [
    ("11-24 20:54", "开始配置 P110 环境（场景搭建窗口）"),
    ("21:26", "P110 上跑通开微波炉预览"),
    ("21:27", "首次 15 个并行、推理强度 high：一小时用掉 Claude Code 额度 53%，停下"),
    ("22:11", "降为推理强度 low、3 个并行，按布局交错起 L0 三个回合"),
    ("22:28", "额度用完：看门狗暂停、存档"),
    ("11-25 02:04", "额度恢复：从存档续跑 L0，并起 L1 / L2（6 个并行）；起调度时一次子进程调用卡住 10 分钟"),
    ("03:19", "额度再次用完：暂停（保温壶 L2 刚启动，被停，无数据）"),
    ("07:00", "额度恢复"),
    ("07:13", "补跑没跑过的 7 个回合（开门 L3/L4、保温壶 L3/L4、装饮料 L2–L4），各约 40 分钟，截止 07:55"),
    ("08:00 后", "离线重判（修正购物车朝上轴）、剪视频、出报告"),
]:
    w(f"<tr><td class='num'>{E(t)}</td><td>{E(ev)}</td></tr>")
w("</tbody></table></div></section>")

# 06 修过的问题
w("<section id='fixes'><h2><span class='sec-n'>06</span>发现并处理的问题</h2>")
for h3, items in META.get("pipeline", []):
    if h3.startswith("链路组成") or h3.startswith("P110"):
        continue
    w(f"<h3>{E(h3)}</h3><ul>" + "".join(f"<li>{E(x)}</li>" for x in items) + "</ul>")
w("</section>")

# 07 P110
w("<section id='p110'><h2><span class='sec-n'>07</span>P110 运行环境</h2><ul>" + "".join(f"<li>{E(x)}</li>" for x in P110_ENV) + "</ul></section>")

# 08 遗留
w("<section id='open'><h2><span class='sec-n'>08</span>遗留问题与下一步</h2><div class='tbl'><table><thead><tr><th>问题</th><th>影响</th><th>建议</th></tr></thead><tbody>")
for a, b, c in [
    ("规划太慢：每次决策约 21 秒", "每回合只推进 2–57 秒仿真，成绩被时间截断，只能当下限", "换更快的规划档或加大每次下发的步数；回合墙钟预算按判定卡时限反推"),
    ("Claude Code 额度", "high 档 15 并行约 2 小时用完；本轮停了约 8 小时", "正式评测改走 API key 计费，或按额度预估并行度"),
    ("看门狗恢复时的两个 bug", "起新调度卡 10 分钟；新一批不进汇总", "子进程调用加超时、不抓输出；起新批时写入运行列表"),
    ("装饮料 L4 在仿真第 8 秒被 genie_sim 结束", "该回合数据很短", "查 genie_sim 各段 StepOut 的计时起点（“靠近”通过后下一段提前超时）"),
    ("硬停的回合段没有录像", "开门 L1/L2 无视频", "暂停前先发墙钟截止信号，让回合正常收尾再停"),
    ("genie_sim 里 15 个任务配置未提交", "只在工作站本地，换机器要重新生成", "提交到我们自己的仓库（build_g2_layouts.py 可重新生成）"),
]:
    w(f"<tr><td>{E(a)}</td><td>{E(b)}</td><td>{E(c)}</td></tr>")
w("</tbody></table></div><p class='note'>复现：Mac 上 <code>bash tools/kosmo/p110_a2a_launch.sh '&lt;截止&gt;' '&lt;任务过滤&gt;'</code>；判定 <code>tools/kosmo/a2a_report_data.py</code>；本报告 <code>tools/kosmo/a2a_report/gen_pipeline_report.py</code>。</p></section></div>")

OUTF.parent.mkdir(parents=True, exist_ok=True)
OUTF.write_text("\n".join(o), encoding="utf-8")
print("wrote", OUTF)
