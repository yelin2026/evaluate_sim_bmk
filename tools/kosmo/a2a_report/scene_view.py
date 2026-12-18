"""按任务类别 / 场景看指标 + 统计口径（12-08 用户：要能按场景类别看哪里不足；样本能分辨多大差距要写清楚）。

任务类别：卡名编码（“NAV-1 …”“GRASP.X …”）的第一段；没有编码的按判定卡 id 前缀认（open_articulated → 铰链，dfm_ → 柔性，pour → 液体）；
          K01–K03 茶水间卡沿用 基础 / 长程。
场景：回合记录的 scene_bg（判定卡场景引用的背景资产），按 SCENE_ZH 译成中文，没收录的显示资产目录名。
参考解：创建这批 Task 时的验收结果（bmk_report.json 的 ref，如 5/5），有创建报告时才有，用来区分“任务本身做不成”和“模型做不成”。
"""
from __future__ import annotations

import html
import json
import math
import re
from collections import Counter, defaultdict
from pathlib import Path

E = html.escape
CAT_CODE = {"NAV": "导航", "GRS": "抓取", "GRASP": "抓取", "PLC": "放置", "PLACE": "放置", "ART": "铰链 / 按键", "FINE": "精细操作",
            "FRC": "力控 / 旋拧", "LIQ": "液体", "DFM": "柔性物体", "DEF": "柔性物体", "HRI": "人机交互", "DEX": "灵巧操作",
            "PER": "感知 / 作答", "MEM": "记忆", "LHZ": "长程"}
SPEC_PREFIX = (("open_articulated", "铰链 / 按键"), ("dfm_", "柔性物体"), ("pour", "液体"), ("liq_", "液体"), ("nav_", "导航"),
               ("grs", "抓取"), ("plc", "放置"), ("fine_", "精细操作"), ("frc_", "力控 / 旋拧"), ("hri_", "人机交互"))
CAT_DESC = {"导航": "走到指定位置并朝向目标", "抓取": "从台面 / 货架取物并搬运", "放置": "把物品放到指定位置", "铰链 / 按键": "开门、拉抽屉",
            "精细操作": "小物件对准插入、叠放", "力控 / 旋拧": "拧瓶盖、拧螺丝、开罐", "液体": "倒水、端水不洒", "柔性物体": "毛巾放入、对折、覆盖",
            "人机交互": "递物、澄清、理解间接请求"}
SCENE_ZH = {"kosmo_appliances/genie_g2": "家电店", "sandbox/store/return_juice": "超市饮料区",
            "sandbox/store/return_juice_tbl": "超市饮料区（带桌台）"}
Z = 1.96            # 95% 区间
Z_POW = 1.96 + 0.84  # 双侧 α = 0.05、功效 80% 的两组比较


def task_cat(spec, name_zh, kind_zh=None):
    m = re.match(r"^([A-Z]+)[-.]", str(name_zh or ""))
    if m and m.group(1) in CAT_CODE:
        return CAT_CODE[m.group(1)]
    for p, c in SPEC_PREFIX:
        if str(spec).startswith(p):
            return c
    return kind_zh or "其他"


def scene_of(e):
    bg = str(e.get("scene_bg") or "")
    k = re.sub(r"^.*?background/", "", bg)
    return SCENE_ZH.get(k) or (k.split("/")[-1] if k else "未记录")


def wilson(k, n):
    if not n:
        return (0.0, 1.0)
    p = k / n
    d = 1 + Z * Z / n
    c = (p + Z * Z / (2 * n)) / d
    h = Z * math.sqrt(p * (1 - p) / n + Z * Z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def mdd(p, n):
    """两个版本各跑 n 个回合、成功率在 p 附近时，80% 把握能分辨出的最小差距（正态近似）。"""
    if not n:
        return None
    q = min(max(p, 0.1), 0.9)
    return min(1.0, Z_POW * math.sqrt(2 * q * (1 - q) / n))


def n_for(p, delta):
    """要以 80% 把握分辨出 delta 的差距，每个版本需要的回合数。"""
    q = min(max(p + delta / 2, 0.1), 0.9)
    return math.ceil(Z_POW ** 2 * 2 * q * (1 - q) / delta ** 2)


def create_refs(meta):
    """创建报告里每个任务的参考解验收结果 {task_id: "5/5"}。"""
    d = (meta or {}).get("bmk_create_report_dir")
    f = Path(d) / "bmk_report.json" if d else None
    if not f or not f.is_file():
        return {}
    try:
        return {x["task_id"]: x.get("ref") or x.get("ref_all") for x in json.load(open(f, encoding="utf-8")) if x.get("task_id")}
    except Exception:
        return {}


def _pct(x):
    return "—" if x is None else f"{100 * x:.0f}%"


def _rate_cell(k, n, bar):
    lo, hi = wilson(k, n)
    return (f"<td class='num'>{k}/{n}</td><td>{bar(k / n if n else 0, lo, hi, color='var(--l-task)')}"
            f"<span class='note'>{_pct(k / n if n else None)}（{_pct(lo)}–{_pct(hi)}）</span></td>")


CAT_MIN_TASKS = 8      # 12-16 用户：一次测试的任务少于 8 个，不按任务类别分、也不折叠；8 个及以上才分类折叠


def split_cats(n_tasks):
    return n_tasks >= CAT_MIN_TASKS


def render(valid, task_zh, kind_zh, bar, fail_label, progress, module_short, refs=None, split=True):
    """Task 页：按任务类别、按场景、类别 × 场景；split=False（任务少）只按场景。返回 HTML。"""
    refs = refs or {}
    by_t = defaultdict(list)
    for e in valid:
        by_t[e["spec"]].append(e)
    cat = {k: task_cat(k, task_zh.get(k, k), kind_zh.get(k) if kind_zh else None) for k in by_t}
    scn = {k: Counter(scene_of(e) for e in es).most_common(1)[0][0] for k, es in by_t.items()}
    o = []
    w = o.append

    def table(title, note, key):
        groups = defaultdict(list)
        for k in by_t:
            groups[key(k)].append(k)
        rows = []
        for g, ks in groups.items():
            es = [e for k in ks for e in by_t[k]]
            kk = sum(e["success"] for e in es)
            rows.append((kk / len(es), g, ks, es, kk))
        rows.sort(key=lambda r: (-r[0], r[1]))
        w(f"<h3>{title}</h3><p class='note'>{note}</p><div class='tbl'><table><thead><tr><th>{'类别' if '类别' in title else '场景'}</th>"
          "<th>任务</th><th>成功 / 回合</th><th>严格成功率（95% 区间）</th><th>平均进度</th><th>最常卡在</th><th>主要责任模块</th>"
          + ("<th>参考解验收</th>" if refs else "") + "</tr></thead><tbody>")
        for r, g, ks, es, kk in rows:
            fails = [e for e in es if not e["success"]]
            fl = Counter(fail_label(e) for e in fails).most_common(2)
            md = Counter(module_short.get((e.get("diag") or {}).get("module"), "") for e in fails if (e.get("diag") or {}).get("module")).most_common(2)
            allz = sum(1 for k in ks if not any(e["success"] for e in by_t[k]))
            ref = ""
            if refs:
                rs = [refs.get(k) for k in ks if refs.get(k)]
                ok = sum(int(x.split("/")[0]) for x in rs if "/" in str(x)); tot = sum(int(x.split("/")[1]) for x in rs if "/" in str(x))
                ref = f"<td class='num'>{ok}/{tot}</td>" if tot else "<td class='note'>—</td>"
            desc = CAT_DESC.get(g, "")
            w(f"<tr><td><b>{E(g)}</b>" + (f"<br><span class='note'>{E(desc)}</span>" if desc and '类别' in title else "") + "</td>"
              f"<td class='num'>{len(ks)}" + (f"<br><span class='note'>{allz} 个全失败</span>" if allz else "") + "</td>"
              + _rate_cell(kk, len(es), bar)
              + f"<td class='num'>{_pct(sum(progress(e) for e in es) / len(es))}</td>"
              f"<td>{E('；'.join(f'{a} {n}' for a, n in fl)) or '—'}</td><td>{E('；'.join(f'{a} {n}' for a, n in md)) or '—'}</td>{ref}</tr>")
        w("</tbody></table></div>")

    w("<p>同一批回合按场景（在哪个环境里做）汇总，成功率从高到低排；" if not split else "<p>同一批回合按两个角度汇总：<b>任务类别</b>（这项任务考的是哪类动作）和<b>场景</b>（在哪个环境里做）。成功率从高到低排；")
    w("括号里是 95% 区间，回合少时区间很宽，差距落在区间里就不能当成真有差别。</p>")
    if split:
        table("按任务类别", "类别取判定卡编码（NAV、GRS…）；每类几个任务、每任务 4–8 个回合。“最常卡在”是没成功回合首个没达成的步骤，“主要责任模块”见 Diagnosis 7.2。"
              + (" “参考解验收”是创建 Task 时用读真值的参考解在参评布局上跑的结果：参考解能做成，说明任务本身可行，失败算被测方的。" if refs else ""), lambda k: cat[k])
    table("按场景", "场景是判定卡引用的背景资产（同一场景里布置了不同任务）。", lambda k: scn[k])
    cats = sorted({cat[k] for k in by_t}); scs = sorted({scn[k] for k in by_t})
    if split and len(scs) > 1 and len(cats) > 1:
        w("<h3>类别 × 场景</h3><p class='note'>每格：成功 / 回合（颜色越绿成功率越高，空格 = 这个场景没有这类任务）。</p>"
          "<div class='tbl'><table class='xs'><thead><tr><th>类别</th>" + "".join(f"<th>{E(s)}</th>" for s in scs) + "</tr></thead><tbody>")
        for c in cats:
            cells = []
            for s in scs:
                es = [e for k in by_t if cat[k] == c and scn[k] == s for e in by_t[k]]
                if not es:
                    cells.append("<td></td>"); continue
                kk = sum(e["success"] for e in es); r = kk / len(es)
                cells.append(f"<td class='c' style='--a:{12 + 60 * r:.0f}%'><b>{kk}/{len(es)}</b><small>{_pct(r)}</small></td>")
            w(f"<tr><td>{E(c)}</td>" + "".join(cells) + "</tr>")
        w("</tbody></table></div>")
    return "".join(o), cat, scn


def stats_html(valid, cat, split=True):
    """统计口径：主指标是什么、这批样本能分辨多大的差距、要分辨 10 / 20 个点需要多少回合。"""
    n = len(valid); k = sum(e["success"] for e in valid); p = k / n if n else 0
    by_c = defaultdict(list); by_t = defaultdict(list)
    for e in valid:
        by_c[cat[e["spec"]]].append(e); by_t[e["spec"]].append(e)
    nc = sorted(len(v) for v in by_c.values()); nt = sorted(len(v) for v in by_t.values())
    med = lambda xs: xs[len(xs) // 2] if xs else 0   # noqa: E731
    rows = [("全部回合", n, p), (f"每个类别（{len(by_c)} 类，中位数）", med(nc), p), (f"每个任务（{len(by_t)} 个，中位数）", med(nt), p)]
    rows = rows if split else [rows[0], rows[2]]
    o = ["<h3>统计口径：这批样本能看出多大的差别</h3>",
         "<p><b>主指标</b> = 严格成功率：在时限内完成全部检查点、保持住、没有致命违规的回合占全部有效回合的比例。"
         "封面的“官方总分”是各任务严格成功率的等权平均（每个任务分量一样，不受回合数多少影响），版本之间比较用它。"
         "进度分（达成的检查点占比）只作辅助，用来区分“差一点”和“完全不会”。</p>",
         "<div class='tbl'><table><thead><tr><th>看哪一级</th><th>回合数</th><th>本轮成功率的 95% 区间宽度</th>"
         "<th>两个版本对比时，能分辨的最小差距</th></tr></thead><tbody>"]
    for lab, m, pp in rows:
        lo, hi = wilson(round(pp * m), m)
        o.append(f"<tr><td>{E(lab)}</td><td class='num'>{m}</td><td class='num'>±{100 * (hi - lo) / 2:.0f} 点</td>"
                 f"<td class='num'>{_pct(mdd(pp, m))}</td></tr>")
    o.append(f"</tbody></table></div><p>反过来：不论看整体{'、某一类' if split else ''}还是某一个任务，想分辨出两个版本 <b>20 个点</b>的差距，这一级每个版本要有约 <b>{n_for(p, 0.2)} 个回合</b>；"
             f"分辨 <b>10 个点</b>要约 <b>{n_for(p, 0.1)} 个</b>。本轮每个任务 4–8 个回合，所以单任务的成绩只能看大致方向。</p>")
    return "".join(o)


GLOSSARY = [
    ("严格成功", "在判定卡时限内达成全部检查点，最后一步保持够规定时间，期间没有致命违规（如物品掉落、跌倒）。"),
    ("严格成功率", "严格成功的回合 ÷ 全部有效回合。没做完被截断的回合算没成功。"),
    ("只算判完的回合", "去掉“没做完就被截断”（墙钟预算、规划器出错等）的回合后再算的成功率，反映“做完的那些里做对了多少”。"),
    ("官方总分", "各任务严格成功率的等权平均；基础任务和长程任务分开报。"),
    ("95% 区间", "按本轮回合数，真实成功率有 95% 把握落在这个范围里；回合越少区间越宽。单个比例用 Wilson 区间，整体用 bootstrap。"),
    ("进度分", "达成的检查点 ÷ 检查点总数，0–100%。"),
    ("安全调整分", "进度分扣掉违规的罚分。"),
    ("检查点", "判定卡把任务拆成的几个可判定的步骤（如“抓住药瓶”“放进杯托”），按顺序判。"),
    ("未完成", "没做完就被停，比如到了每回合墙钟上限、规划器连续出错；不算做错，但也不算成功。"),
    ("链式 / 隔离", "链式 = 整个任务从头跑；隔离 = 从某一步的起始状态（存档）单独跑这一步。"),
    ("误差累积", "隔离成功率 − 链式条件成功率；明显为正说明前面步骤把状态带偏了。"),
    ("D1 / D2 / D3", "D1 阶段漏斗：卡在哪一步；D2 真值替换：把某个模块换成真值后成功率涨多少；D3 难度扫描：开局多难开始做不成。"),
    ("O1–O5", "真值替换的五个开关：O1 真值目标、O2 真值站位、O3 真值接触位姿、O4 真值子目标序列、O5 特权控制器（参考解）。"),
    ("责任模块", "给每个没成功的回合判的主要原因：感知、站位、抓取规划、控制、全身协调、任务规划、决策效率、执行监控。"),
    ("A 技能轨", "被测模型只能调用原子技能（导航、接近、合爪、移手等），由执行器去做；执行器不读物体真值，会真实失败。"),
]


def glossary_html():
    return ("<div class='tbl'><table><thead><tr><th>术语</th><th>意思</th></tr></thead><tbody>"
            + "".join(f"<tr><td><b>{E(a)}</b></td><td>{E(b)}</td></tr>" for a, b in GLOSSARY) + "</tbody></table></div>")
