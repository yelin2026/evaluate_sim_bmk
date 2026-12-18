"""五层测评报告：summary.json + episodes.jsonl + meta.json → index.html（评测跑完由 make_reports.sh 自动调用）
  python3 gen_report.py <数据目录（summary.json、episodes.jsonl、capability.svg、clips/）> <输出 html>
章节与写作规则见 report_spec.py（说明：docs/five_layer_report.md）；仿真链路测试另见 gen_pipeline_report.py。"""
import html
import json
import re
import os
import math
import random
import sys
from collections import Counter, defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from report_style import CSS, generator_note  # noqa: E402
import diag_report  # noqa: E402  07 节溯因（数据：episodes.jsonl 的 diag，由 diag_data.py 算）
from report_spec import SECTION, SHOW_CTRACK, check_conclusions  # noqa: E402
from report_auto import (TASK_ZH, KIND_ZH, CP_ZH, CP_CAT, STAGE, END_ZH, END_DEF, progress as prog, first_failed, fail_label,  # noqa: E402
                         end_class, is_unfinished, class_counts, unfinished_txt, penalty_zh)

D = Path(sys.argv[1]); OUTF = Path(sys.argv[2])
S = json.load(open(D / "summary.json"))
EP = [json.loads(l) for l in open(D / "episodes.jsonl") if l.strip()]
__import__("report_auto").use_episodes(EP)   # K02 名字跟着数据里的任务走（保温壶 / 橘子）
META = json.load(open(D / "meta.json")) if (D / "meta.json").exists() else {}
VALID = [e for e in EP if e.get("valid")]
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


CPZ = {}                     # 任务 → {检查点 id: 中文名}（a2a_report_data.py 按判定卡的判定式翻译，见 cp_names.py）
for e in EP:
    if e.get("cp_zh"):
        CPZ.setdefault(e.get("spec"), {}).update(e["cp_zh"])


def cpn(spec, cid):
    """检查点中文名：本任务判定卡翻译的优先，K01–K03 用 report_auto.CP_ZH。"""
    if not cid:
        return "—"
    return (CPZ.get(spec) or {}).get(cid) or CP_ZH.get(cid, cid)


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
_RA = __import__("report_auto")
TASKS = list(_RA.TASK_LIST)                       # 茶水间数据 = K01–K03；generative-sim-bmk 数据 = 数据里有的卡
BASIC = [k for k in TASKS if KIND_ZH[k] != "长程"]
LONG = [k for k in TASKS if KIND_ZH[k] == "长程"]
for k in TASKS:
    rs = by.get(k, [])
    n = len(rs); s = sum(e["success"] for e in rs)
    prog = [e["progress"] or 0 for e in rs]
    safe = [0.0 if e.get("safety_event") else (e["progress"] or 0) for e in rs]
    d, f, u = class_counts(rs)
    task_rows[k] = {"n": n, "k": s, "sr": s / n if n else None, "ci": wilson(s, n), "progress": sum(prog) / n if n else None,
                    "prog_ci": boot_mean(prog), "safe": sum(safe) / n if n else None,
                    "done": d, "failed": f, "unfinished": u, "unf_txt": unfinished_txt(rs),
                    "sr_judged": d / (d + f) if d + f else None, "ci_judged": wilson(d, d + f)}
basic_sr = [task_rows[k]["sr"] for k in BASIC if task_rows[k]["n"]]
official_basic = sum(basic_sr) / len(basic_sr) if basic_sr else None
basic_eps = [float(e["success"]) for k in BASIC for e in by.get(k, [])]
official_basic_ci = boot_mean(basic_eps)
_long_sr = [task_rows[k]["sr"] for k in LONG if task_rows[k]["n"]]
official_long = sum(_long_sr) / len(_long_sr) if _long_sr else None
TESTED = [k for k in TASKS if task_rows[k]["n"]]
REPS = Counter((e["spec"], e["layout"]) for e in VALID)
_per = sorted({(len({l for (kk, l) in REPS if kk == k}), max(c for (kk, _), c in REPS.items() if kk == k)) for k in TESTED})
if len(TESTED) <= 6:
    SAMPLE_TXT = "；".join(f"{k} {task_rows[k]['n']} 回合" for k in TESTED) + (
        f"（{_per[0][0]} 个布局 × 每布局最多 {_per[0][1]} 回合）" if len(_per) == 1 else "")
else:      # 任务多（generative-sim-bmk 评测包）：不逐个列
    _ns = sorted({task_rows[k]['n'] for k in TESTED})
    SAMPLE_TXT = (f"{len(TESTED)} 个任务共 {sum(task_rows[k]['n'] for k in TESTED)} 回合（每任务 "
                  + (f"{_ns[0]}" if len(_ns) == 1 else f"{_ns[0]}–{_ns[-1]}") + " 回合）")
UNTESTED = [k for k in TASKS if not task_rows[k]["n"]]

# ---------- Subtask 层 ----------
sub = S.get("subtask_layer", {})
# ---------- Instruction 层：原子动作（检查点按动作大类归并）；条件口径为主数，原口径并列（report_auto.atom_rates） ----------
from report_auto import atom_rates, ATOM_MIN_N  # noqa: E402
inst = atom_rates(VALID)
HAS_STABLE = any(r["n_end"] for r in inst.values())
# (类别, 样本, 原口径, 轮到的样本, 条件口径)；按轮到的样本排
inst_rows = [(cat, r["n"], r["rate"], r["att"], r["cond"]) for cat, r in sorted(inst.items(), key=lambda kv: (-kv[1]["att"], -kv[1]["n"]))]

# ---------- Capability ----------
cap = S.get("capability_layer") or {}
# ---------- Diagnosis：失败归因 ----------
attr = Counter(); attr_unf = Counter()
for e in VALID:
    if not e["success"]:
        ff = first_failed(e)
        # 有判定卡翻译名的（generative-sim-bmk）写“任务：检查点”，K01–K03 沿用现象名（STAGE）
        lab = (f"{TASK_ZH.get(e['spec'], e['spec'])}：{cpn(e['spec'], ff)}" if CPZ.get(e["spec"]) and ff
               else STAGE.get(ff, cpn(e["spec"], ff) if ff else "未知"))
        attr[lab] += 1
        attr_unf[lab] += is_unfinished(e)
nfail = sum(attr.values())
ALL_D, ALL_F, ALL_U = class_counts(VALID)

# ---------- 时间 ----------
T = S.get("time", {})
bridge = S.get("bridge", {})
wall_total = sum(e.get("wall_s") or 0 for e in VALID)
inf_total = sum(e["agent2act"]["inference_s"] for e in VALID)

def pill(e):
    """结束类别标签：做完绿、失败红、未完成黄。"""
    c = end_class(e)
    cls = "ok" if c == "success" else ("warn" if c.startswith("unfinished") else ("na" if c == "invalid" else "bad"))
    return f"<span class='pill {cls}'>{E(END_ZH.get(c, c))}</span>"


def head(sid):
    """章节标题统一来自 report_spec.SECTIONS（模版只在那里定义）。"""
    _, num, lv, lvname, title, _need = SECTION[sid]
    CUR[0] = PAGE_OF.get(sid, "index")      # 五层各一个子页面（详情下）；总览、时间、安全在详情页；封面不输出
    tag = f"<span class='lv' style='--l:var(--l-{lv})'>{lvname}</span>" if lv else ""
    return f"<section id='{sid}'><h2><span class='sec-n'>{num}</span>{tag}{title}</h2>"


_cerr = check_conclusions(META.get("conclusions", []))
if _cerr:
    sys.exit("conclusions.json 不符合 report_spec 的写法：\n  " + "\n  ".join(_cerr))

# 页面：总览（index.html：封面、总览、时间、安全与版本）+ 子页面（一页太长，12-07 拆开）
# 12-15 老板：首页 = 一句话结论 + 四项总分图；任务与录像；详情 = 五层结果，五层各层是详情下的子页面。
# 一屏看懂、封面、C 轨、组内对比、逐回合记录不再出（封面那段代码还要算 headline.json，内容写进不输出的 _drop）
LAYERS = [("task", "task.html"), ("subtask", "subtask.html"), ("instruction", "instruction.html"),
          ("capability", "capability.html"), ("diagnosis", "diagnosis.html")]
DET_EXTRA = ([("ctrack", "ctrack.html")] if SHOW_CTRACK else []) + [("appendix", "episodes.html")]   # 详情下、五层之外的子页面（12-15 用户：这两页保留；12-18 C 轨暂不放）
SUBPAGES = [("bmks", "bmks.html"), ("details", "details.html")] + LAYERS + DET_EXTRA
LAYER_FILES = {f for _, f in LAYERS}
DET_FILES = LAYER_FILES | {f for _, f in DET_EXTRA}
PAGE_OF = dict(SUBPAGES)
PAGE_OF.update({k: "details.html" for k in ("overview", "time")})   # 安全、运营与版本 12-15 起不出
PAGE_OF["cover"] = "_drop"
PAGES = {"index": [], "_drop": []}
PAGES.update({f: [] for _, f in SUBPAGES})
CUR = ["index"]


def w(x):
    PAGES[CUR[0]].append(x)


DUT = META.get("dut_short", "被测方")

from report_style import no_bmk  # noqa: E402,F811  报告里不说 BMK（12-18 用户）
from report_auto import planner_tag  # noqa: E402
MIXED = len({(e.get("planner") or {}).get("model") for e in VALID if (e.get("planner") or {}).get("model")}) > 1
# 报告名只写模型名（12-18 用户：去掉 Agent2Act 这类执行框架名）
REPORT_NAME = re.sub(r"\s*\+\s*Agent2\w*", "", DUT).strip() + " 五层测评报告"
w(f"<h1>{E(REPORT_NAME)}</h1>")
w(f"<p class='muted'>{E(META.get('subtitle', ''))}</p>")
if os.environ.get("BMK_PIPELINE_LINK", "1") != "0":      # 链路数据没收齐的批次（手工批跑）不放这个链接
    w(f"<p class='note'>仿真链路（接入、批跑、额度、运行环境）单独成报告：<a href='{E(META.get('pipeline_report_url') or '../pipeline/index.html')}'>仿真链路测试报告</a></p>")

# 按任务类别 / 场景（12-08 用户：要能按场景类别看哪里不足）+ 统计口径；总览的一屏摘要也用
import scene_view  # noqa: E402
import insights  # noqa: E402
from diag_data import MODULE_SHORT as _MS  # noqa: E402
REFS = scene_view.create_refs(META)
SPLIT = scene_view.split_cats(len(TASKS))      # 任务少于 8 个：各页不按任务类别分、不折叠（12-16 用户）
_sv, TASK_CAT, TASK_SCENE = scene_view.render(VALID, TASK_ZH, KIND_ZH, bar, fail_label, _RA.progress, _MS, REFS, split=SPLIT)


# 01 封面
w(head("cover") + "<div class='cover'>")
w(f"<div><span class='k'>被测模型</span><div class='big' style='font-size:20px'>{E(DUT)}</div><dl class='meta'>")
for kk, vv in META.get("cover", {}).items():
    w(f"<dt>{E(kk)}</dt><dd>{E(str(vv))}</dd>")
w("</dl></div>")
lo, hi = official_basic_ci
_bt = [k for k in BASIC if task_rows[k]["n"]]
_lt = [k for k in LONG if task_rows[k]["n"]]
_grp = lambda ks: " + ".join(ks) if len(ks) <= 3 else f"{len(ks)} 个任务"   # noqa: E731
w(f"<div><span class='k'>官方总分 · 基础任务</span><div class='big'>{pct(official_basic)}</div><span class='note'>{E(_grp(_bt))} 等权；bootstrap 95% 区间 {pct(lo)}–{pct(hi)}</span></div>")
if _lt:
    lo3, hi3 = task_rows[_lt[0]]['ci'] if len(_lt) == 1 else boot_mean([float(e["success"]) for k in _lt for e in by.get(k, [])])
    w(f"<div><span class='k'>官方总分 · 长程任务</span><div class='big'>{pct(official_long)}</div><span class='note'>{E(_grp(_lt))}；95% 区间 {pct(lo3)}–{pct(hi3)}</span></div>")
else:
    w("<div><span class='k'>官方总分 · 长程任务</span><div class='big' style='font-size:20px'>本轮未测</div><span class='note'>本轮没有长程任务回合</span></div>")
# 组内排名：数据目录里有 peers.json 时，和同组其他评测（各自数据目录的 headline.json）按官方总分 · 基础任务排
PEERS = json.load(open(D / "peers.json")) if (D / "peers.json").exists() else None
HEADLINE = {"label": (PEERS or {}).get("self") or DUT, "dut": DUT, "official_basic": official_basic,
            "basic_ci": list(official_basic_ci), "official_long": official_long,
            "n_valid": len(VALID), "n_success": sum(1 for e in VALID if e["success"]),
            "progress": (sum(e["progress"] or 0 for e in VALID) / len(VALID)) if VALID else None,
            "tasks": {k: [task_rows[k]["k"], task_rows[k]["n"]] for k in TESTED}}
# 五层各项指标（组内对比报告逐项排名用；口径与本报告各节相同）
_failed = [e for e in VALID if not e["success"]]
_cp_n = sum(c["n"] for v in sub.values() for c in v); _cp_k = sum(c["achieved"] for v in sub.values() for c in v)
_in_n = sum(r[1] for r in inst_rows); _in_k = sum(r[2] * r[1] for r in inst_rows if r[2] is not None)
_in_a = sum(r[3] for r in inst_rows); _in_o = sum(inst[r[0]]["ok"] for r in inst_rows)
_dec = sum(e["agent2act"].get("inference_ok") or 0 for e in VALID)
HEADLINE["layers"] = {
    "task": {"official_basic": official_basic, "basic_ci": list(official_basic_ci), "official_long": official_long,
             "strict_sr": HEADLINE["n_success"] / len(VALID) if VALID else None,
             "strict_ci": list(wilson(HEADLINE["n_success"], len(VALID))),
             "sr_judged": ALL_D / (ALL_D + ALL_F) if ALL_D + ALL_F else None, "sr_judged_ci": list(wilson(ALL_D, ALL_D + ALL_F)),
             "done": ALL_D, "failed": ALL_F, "unfinished": ALL_U,
             "safe_score": (sum(task_rows[k]["safe"] * task_rows[k]["n"] for k in TESTED) / len(VALID)) if VALID else None,
             "per_task": {k: {"k": task_rows[k]["k"], "n": task_rows[k]["n"], "progress": task_rows[k]["progress"],
                              "name": TASK_ZH.get(k, k)} for k in TESTED}},
    "subtask": {"progress": HEADLINE["progress"], "checkpoint_rate": _cp_k / _cp_n if _cp_n else None, "checkpoint_ci": list(wilson(_cp_k, _cp_n)), "checkpoints": _cp_n},
    "instruction": {"rate": _in_k / _in_n if _in_n else None, "rate_ci": list(wilson(round(_in_k), _in_n)), "n": _in_n,
                    "cond_rate": _in_o / _in_a if _in_a else None, "cond_ci": list(wilson(_in_o, _in_a)), "attempted": _in_a,
                    "by_cat": {r[0]: {"n": r[1], "rate": r[2], "attempted": r[3], "cond": r[4]} for r in inst_rows}},
    "capability": {k: {"name": v.get("name_zh", k), "score": v.get("score"), "ci": v.get("ci95"), "episodes": v.get("episodes"),
                       "grade": v.get("grade")} for k, v in (cap.get("capabilities") or {}).items()},
    "diagnosis": {"n_failed": len(_failed),
                  # 责任模块（有判定的回合才计；generative-sim-bmk 的卡多数没有模块判定，对比页就退回首个失败环节）
                  "module": dict(Counter(diag_report.MOD_ZH.get(m, m) for m in ((e.get("diag") or {}).get("module") for e in _failed) if m).most_common()),
                  # 首个失败环节：按 STAGE 现象名，没有的按单步动作大类（与 Instruction 层同一套），都没有记“其他”
                  "first_stage": dict(Counter(fail_label(e) if e.get("cp_zh") else (STAGE.get(ff) or (CP_CAT.get(ff) if CP_CAT.get(ff) != ff else None) or "其他")
                                              for e, ff in ((e, first_failed(e)) for e in _failed)).most_common()),
                  "false_claim": sum(1 for e in VALID if e.get("end_reason") == "false_claim")},
    "time": {"wall_s_per_ep": wall_total / len(VALID) if VALID else None, "sim_s_per_ep": (sum(e["sim_s"] for e in VALID) / len(VALID)) if VALID else None,
             "inference_share": inf_total / wall_total if wall_total else None,
             "decisions_per_ep": _dec / len(VALID) if VALID else None, "s_per_decision": inf_total / _dec if _dec else None,
             "efforts": bridge.get("efforts")},
    "safety": {"events": sum(1 for e in VALID if e.get("safety_event")),
               "violations": sum(len(e.get("violations") or []) for e in VALID)},
}
(D / "headline.json").write_text(json.dumps(HEADLINE, ensure_ascii=False))
RANK = None
if PEERS:
    rows, missing = [], []
    for m in PEERS.get("members", []):
        md = Path(m["dir"])
        if md.resolve() == D.resolve():
            rows.append(dict(HEADLINE, label=m.get("label") or HEADLINE["label"], me=True, dir=str(D))); continue
        hf = md / "headline.json"
        if hf.exists():
            rows.append(dict(json.load(open(hf)), label=m.get("label") or md.name, me=False, dir=str(md)))
        else:
            missing.append(m.get("label") or md.name)
    rows = [r for r in rows if r.get("official_basic") is not None]
    rows.sort(key=lambda r: (-r["official_basic"], -(r.get("progress") or 0)))
    if len(rows) > 1:
        me_i = next(i for i, r in enumerate(rows) if r["me"])
        same_tasks = len({json.dumps(sorted(r["tasks"]), ensure_ascii=False) for r in rows}) == 1
        RANK = {"rows": rows, "me": me_i, "missing": missing, "same_tasks": same_tasks, "group": PEERS.get("group", "同组")}
# 首页：一句话结论 + 四项总分图 + 两个入口（12-16 用户：优势 / 不足放详情页“本次测评结论”最前面；按任务类别的对比表挪到 Task 页）
import leaderboard  # noqa: E402
# 过程分：各参评方 headline.json 的 layers.task.per_task[spec].progress（Subtask 层的平均进度分）
_prog = lambda h: {s: v.get("progress") for s, v in ((h.get("layers") or {}).get("task", {}).get("per_task") or {}).items()}   # noqa: E731
_lb_rows = ([{"label": r["label"], "me": r["me"], "tasks": r["tasks"], "prog": _prog(r), "layers": r.get("layers"), "iso": leaderboard.iso_steps(r["dir"])} for r in RANK["rows"]] if RANK
            else [{"label": HEADLINE["label"], "me": True, "tasks": HEADLINE["tasks"], "prog": _prog(HEADLINE), "layers": HEADLINE["layers"], "iso": leaderboard.iso_steps(D)}])
_ref_t, _codes = leaderboard.bmk_meta(META, VALID)
import bmk_cards  # noqa: E402
_GROUPS = bmk_cards.ordered_groups({e["spec"] for e in VALID}, TASK_CAT, _codes, SPLIT)

_HAS = {e["spec"] for e in VALID}


def bmk_link(spec, e=None, text=None):
    """Task 名 → 录像页对应卡片；给了 e → 这个回合的那段录像。"""
    code = _codes.get(spec) or ""
    if spec not in _HAS:      # 没有有效回合 → 录像页没有它的卡片
        return E(text or TASK_ZH.get(spec, spec))
    t = text or (code + " " + leaderboard.strip_code(TASK_ZH.get(spec, spec), code)).strip()
    href = bmk_cards.ep_href(e) if e else bmk_cards.spec_href(spec)
    return f"<a class='bl' href='{E(href)}' title='{'看这个回合的录像' if e else '看这个 Task 的任务说明和录像'}'>{E(t)}</a>"
PAGES["index"].append(leaderboard.render(_lb_rows, TASK_CAT, TASK_ZH, _ref_t, _codes, (PEERS or {}).get("group"), len(TESTED),
                                         modes=tuple(os.environ.get("BMK_LB_MODES", "split").split(","))))
PAGES["index"].append(
    "<a class='bk-cta' href='bmks.html'><b>先看录像 →</b> 逐个任务：要做什么、参考解示范、被测模型每个布局的结果和录像</a>"
    "<a class='bk-cta sub' href='details.html'><b>详情 →</b> 五层测评结果：Task / Subtask / Instruction / Capability / Diagnosis，点每层看明细</a>"
    "<style>.bk-cta{display:block;margin:12px 0;padding:12px 16px;border-radius:8px;text-decoration:none;color:var(--fg);"
    "border:1px solid var(--accent);background:color-mix(in srgb,var(--accent) 10%,var(--surface));font-size:15px}"
    ".bk-cta b{color:var(--accent);margin-right:6px}.bk-cta:hover{background:color-mix(in srgb,var(--accent) 18%,var(--surface))}"
    ".bk-cta.sub{border-color:var(--line);background:var(--surface)}</style>")
if RANK:
    _me = RANK["rows"][RANK["me"]]
    _others = [r for r in RANK["rows"] if not r["me"]]
    # 区间不重叠才算分出高下；重叠就写“差异在误差内”
    _sep = all(r["basic_ci"][1] < _me["basic_ci"][0] or r["basic_ci"][0] > _me["basic_ci"][1] for r in _others)
    _list = "；".join(f"{i + 1}. {E(r['label'])} {pct(r['official_basic'])}" + ("（本报告）" if r["me"] else "")
                      for i, r in enumerate(RANK["rows"]))
    w(f"<div><span class='k'>组内排名 · {E(RANK['group'])}</span><div class='big'>{RANK['me'] + 1} / {len(RANK['rows'])}</div>"
      f"<span class='note'>按官方总分 · 基础任务：{_list}。"
      + ("95% 区间不重叠，排名可信。" if _sep else "95% 区间重叠，差异在误差内，排名只作参考。")
      + ("" if RANK["same_tasks"] else "各方测的任务集不同，只能粗比。")
      + (f"缺 {E('、'.join(RANK['missing']))} 的结果（还没生成）。" if RANK["missing"] else "")
      + "</span></div>")
else:
    w("<div><span class='k'>组内排名</span><div class='big' style='font-size:20px'>—</div><span class='note'>"
      + ("同组其他评测的结果还没生成，没有排名" if PEERS else "本轮只测了这一个被测方，没有排名（同组对比：数据目录放 peers.json）")
      + "</span></div>")
w("</div><p class='note'>官方总分 = 各任务严格成功率的等权平均，基础与长程分开报。样本：" + E(SAMPLE_TXT) + "，区间很宽，只能看大致水平。" + (f"本轮未测：{'、'.join(f'{k} {TASK_ZH[k]}' for k in UNTESTED)}（官方总分只按测了的任务算）。" if UNTESTED else "") + "</p>")

w("</section>")
# 02 总览
sub_mean = [e["progress"] or 0 for e in VALID]
inst_any = [r for r in inst_rows if r[2] is not None]
w(head("overview") + "<div class='five'>")
for lvl, color, name, val, metric, concl in META.get("five", []):
    w(f"<a href='{PAGE_OF.get(lvl, '#' + lvl)}' style='--l:var(--l-{color})'><span class='lv' style='--l:var(--l-{color})'>{E(name)}</span><span class='v'>{E(val)}</span><span class='m'>{E(metric)}</span><span class='c'>{E(concl)}</span></a>")
w("</div>")
import report_auto  # noqa: E402
_pc = insights.pros_cons(VALID, TASK_ZH, TASK_CAT, report_auto.atom_rates(VALID), report_auto.fail_label, SPLIT, bmk_link)
if META.get("conclusions"):
    w("<div class='callout concl big-concl'><h3>本次测评结论</h3>" + insights.pros_cons_html(*_pc) + "<ol>" + "".join(
        f"<li><b>{E(c['title'])}</b><ul>" + "".join(f"<li>{E(p)}</li>" for p in c["points"]) + "</ul></li>"
        for c in META.get("conclusions", [])) + "</ol><p class='note'>以上是整份测评（五层）的结论，由评测代码按本轮数据自动写出；"
      "各条的明细见对应子页面。</p></div>")
# 这一批的说明（人写的：样本怎么来的、判法、测评条件）：数据目录 notes.json 的 "_batch" 列表
_bn = json.load(open(D / "notes.json", encoding="utf-8")).get("_batch") if (D / "notes.json").exists() else None
if _bn:
    w("<div class='callout'><h3>读这份报告前要知道的几点</h3><ol>" + "".join(f"<li>{E(x)}</li>" for x in _bn) + "</ol></div>")
# 失败归属、可信度（12-08 用户：分清模型的问题和评测器 / 执行器的问题；成绩可不可信）
_own, _ = insights.owners_html(VALID, TASK_ZH)
w(_own)
_p_all = sum(e["success"] for e in VALID) / len(VALID) if VALID else 0
_nt = sorted(len([e for e in VALID if e["spec"] == k]) for k in {e["spec"] for e in VALID})
w(insights.trust_html(EP, VALID, {k: v for k, v in REFS.items() if k in TASK_CAT},
                      scene_view.mdd(_p_all, _nt[len(_nt) // 2] if _nt else 0), scene_view.mdd(_p_all, len(VALID))))
w("</section>")

# 03 Task
w(head("task"))
w(leaderboard.render(_lb_rows, TASK_CAT, TASK_ZH, _ref_t, _codes, (PEERS or {}).get("group"), len(TESTED), part="cat", split=SPLIT))
w("<h3 style='margin-top:22px'>本报告被测方的细分</h3>")
w(_sv)
w(scene_view.stats_html(VALID, TASK_CAT, SPLIT))
w("<h3>逐任务</h3>")
w("<div class='tbl'><table><thead><tr><th>任务</th><th>类型</th><th>回合</th><th>做完 / 失败 / 未完成</th><th>只算判完的回合：成功 / 样本</th><th>严格成功率（全部有效回合，细线为 95% 区间）</th><th>进度分</th><th>安全调整分</th></tr></thead><tbody>")
for k in TASKS:
    r = task_rows[k]
    if not r["n"]:
        w(f"<tr><td>{k} {TASK_ZH[k]}</td><td>{KIND_ZH[k]}</td><td class='num'>0</td><td colspan='5'><span class='pill na'>本轮未测</span></td></tr>")
        continue
    _tl = (f"{k} {TASK_ZH[k]}" if str(k).startswith("K0") else f"{E(TASK_ZH[k])}<br><span class='note'>{E(TASK_CAT.get(k, ''))} · {E(TASK_SCENE.get(k, ''))} · <code>{E(k)}</code></span>")
    w(f"<tr><td>{_tl}</td><td>{KIND_ZH[k]}</td><td class='num'>{r['n']}</td>"
      f"<td class='num'>{r['done']} / {r['failed']} / {r['unfinished']}" + (f"<br><span class='note'>未完成：{E(r['unf_txt'])}</span>" if r['unfinished'] else "") + "</td>"
      f"<td class='num'>{r['done']}/{r['done'] + r['failed']}" + (f" = {pct(r['sr_judged'])}" if r['sr_judged'] is not None else "（没有判完的回合）") + "</td>"
      f"<td>{bar(r['sr'], *r['ci'], color='var(--l-task)')}<span class='note'>{r['k']}/{r['n']} = {pct(r['sr'])}，区间 {pct(r['ci'][0])}–{pct(r['ci'][1])}</span></td>"
      f"<td>{bar(r['progress'], color='var(--l-task)', outline=True)}<span class='note'>{pct(r['progress'])}</span></td><td class='num'>{pct(r['safe'])}</td></tr>")
w("</tbody></table></div>")
_jd = ALL_D + ALL_F
w(f"<p class='note'>{E(END_DEF)}合计 {len(VALID)} 个有效回合：做完 {ALL_D}，失败 {ALL_F}，未完成 {ALL_U}。"
  f"严格成功率按全部有效回合算（未完成也算没成功）；只算判完的回合（做完 + 失败，共 {_jd} 个）的成功率 {ALL_D}/{_jd}"
  + (f" = {pct(ALL_D / _jd)}，Wilson 95% 区间 {pct(wilson(ALL_D, _jd)[0])}–{pct(wilson(ALL_D, _jd)[1])}" if _jd else "") + "。</p>")
# 列 = 这批实际出现的布局（kosmo 是 L0–L4；generative-sim-bmk 的包只留参考解成功的布局，编号不连续，各任务不同）
def _lay_key(x):
    return (0, int(x[1:])) if x[:1] == "L" and x[1:].isdigit() else (1, x)
_lays = sorted({e["layout"] for e in EP if e.get("spec") in TESTED and e.get("layout")}, key=_lay_key) or [f"L{i}" for i in range(5)]
w("<h3>按布局</h3><div class='tbl'><table><thead><tr><th>任务</th>" + "".join(f"<th>{E(x)}</th>" for x in _lays) + "</tr></thead><tbody>")
for k in TESTED:
    cells = defaultdict(list)
    for e in by.get(k, []):
        cells[e["layout"]].append(e)
    _ran = {e.get("layout") for e in EP if e.get("spec") == k}
    w(f"<tr><td>{k} {TASK_ZH[k]}</td>")
    for lay in _lays:
        es = cells.get(lay)
        if not es:
            w("<td><span class='pill na'>无效 / 缺</span></td>" if lay in _ran else "<td><span class='note'>—（本任务没有这个布局）</span></td>"); continue
        w("<td>" + "<br>".join(f"{pill(e)}<br><span class='note'>进度 {pct(e['progress'])} · 仿真 {e['sim_s']:.0f} s"
                               + (f"<br>{E(planner_tag(e))}" if MIXED else "") + "</span>" for e in es) + "</td>")
    w("</tr>")
w("</tbody></table></div><p class='note'>" + E(SAMPLE_TXT) + "。格子里是结束类别（做完 / 失败 / 未完成：被什么截断），同一布局的重复回合上下排列。单任务样本太少，只报区间、不单独排名。进度分 = 达成的检查点 ÷ 检查点数"
  + ("（K03 的两个推车检查点在 G2 版里不考，见下方说明）" if "K03" in TESTED else "") + "。</p>")
_st, _mv = {}, {}
for e in VALID:
    if isinstance(e.get("stance"), dict):          # 固定基座：开局直接放在参考解操作位
        _st.setdefault((e["spec"], e["layout"]), e)
    elif isinstance(e.get("stance"), list) and len(e.get("robot") or []) >= 3:   # 移动版：开局在过道，操作位只是参考
        _mv.setdefault((e["spec"], e["layout"]), e)
if _mv:
    w("<h3>站位（测评条件）</h3><div class='na-box'>本轮是移动版 G2：开局站在过道上，要由被测方自己开底盘走到操作位再开门。"
      "下表的“参考操作位”是参考解用的站位（BMK2 验证过能开门），只作对照，不要求被测方站在那里。</div>")
    w("<div class='tbl'><table><thead><tr><th>任务 / 布局</th><th>开局位置 x, y, 朝向</th><th>参考操作位 x, y, 朝向</th><th>开局离操作位</th></tr></thead><tbody>")
    for (k, lv), e in sorted(_mv.items()):
        r, sp = e["robot"], e["stance"]
        dist = ((r[0] - sp[0]) ** 2 + (r[1] - sp[1]) ** 2) ** 0.5
        w(f"<tr><td>{k} {lv}</td><td class='num'>{r[0]:.2f}, {r[1]:.2f}, {r[2]:.0f}°</td>"
          f"<td class='num'>{sp[0]:.2f}, {sp[1]:.2f}, {sp[2]:.0f}°</td><td class='num'>{dist:.2f} m</td></tr>")
    w("</tbody></table></div>")
if _st:
    w("<h3>站位（测评条件）</h3><div class='na-box'>本轮是“固定基座 + 参考解站位”测评：机器人骨盆焊在地上，开局直接放在 BMK2 参考解的操作位，"
      "不包含走到微波炉前这一步。layout 文件里的站位（离微波炉中心约 0.88 m）固定基座够不着把手；将来接上行走后由策略自己走过去，两种结果不能直接比较。</div>")
    w("<div class='tbl'><table><thead><tr><th>任务 / 布局</th><th>实际站位 x, y, 朝向</th><th>layout 文件站位</th><th>离微波炉中心</th><th>来源</th></tr></thead><tbody>")
    for (k, lv), e in sorted(_st.items()):
        r, rl, st = e.get("robot") or [], e.get("robot_layout") or [], e["stance"]
        w(f"<tr><td>{k} {lv}</td><td class='num'>{', '.join(f'{v:.3f}' for v in r[:2])}, {r[2]:.0f}°</td>"
          f"<td class='num'>{', '.join(f'{v:.3f}' for v in rl[:2])}, {rl[2]:.0f}°</td>"
          f"<td class='num'>{st.get('to_microwave_centre_m', 0):.3f} m（layout {st.get('layout_to_microwave_centre_m', 0):.3f} m）</td><td>{E(st.get('source', ''))}</td></tr>")
    w("</tbody></table></div>")
w("</section>")

# 04 Subtask
w(head("subtask"))
ISO = json.load(open(D / "isolation.json")) if (D / "isolation.json").exists() else None   # 隔离批（bmk.sh run 链式后自动接）
# 一个检查点可能有几组隔离回合：被测方、参考解（专家验收）、空动作对照。按被测方分开存，
# 否则后一组会把前一组顶掉（12-14：hold 和 reference 同一个键，页面上只剩一组）
BASELINE_DEC = {"scripted", "hold", "null"}
DEC_ZH = {"reference": "参考解", "hold": "空动作对照", "scripted": "脚本", "model": "被测方", "?": "被测方"}
_iso, _iso_order = {}, {}
for k, rep_ in ((ISO or {}).get("tasks") or {}).items():
    for key, v in (rep_.get("steps") or {}).items():
        cid, dec = (key.split("|") + ["?"])[:2]
        _iso.setdefault((k, cid), {})[dec] = v
        if cid not in _iso_order.setdefault(k, []):
            _iso_order[k].append(cid)


def _iso_main(per):
    """主口径（进「隔离成功率」和「误差累积」的那一组）：只取被测方，对照组（脚本专家、空动作）永远不当主口径。
    12-14 复查：原来全是对照组时会拿第一组顶上，于是脚本专家的成功率被当成被测方的，误差累积也拿它算"""
    for d in per:
        if d not in BASELINE_DEC:
            return d, per[d]
    return None, None


def _iso_cell(per):
    """隔离格子：(主口径那组 | None, 格子 HTML | None)。主口径一行在前，对照组各一行在后；
    只有对照组时主口径为 None（误差累积不算），格子照样列出对照组"""
    if not per:
        return None, None
    dec, iv = _iso_main(per)
    def one(d, v):
        bv = v.get("by_variant") or {}
        parts = [f" <span class='note'>{E(k_)} {sum(map(bool, v_))}/{len(v_)}</span>" for k_, v_ in bv.items() if v_]
        sub_ = "".join(parts) if len(parts) > 1 else ""
        return (f"<div>{E(DEC_ZH.get(d, d))} {v['success']}/{v['n']} = {pct(v['sr'])}"
                f"（{pct(v['ci95'][0])}–{pct(v['ci95'][1])}）{sub_}</div>")

    rows_ = (one(dec, iv) if iv is not None else "<div class='note'>被测方未跑</div>") \
        + "".join(one(d, v) for d, v in per.items() if d != dec)
    return iv, f"<td class='num'>{rows_}</td>"
if ISO:
    w("<p>两种模式：<b>链式</b> = 整个任务从头跑，统计每个检查点在“前一个检查点达成”的回合里的达成率；"
      "<b>隔离</b> = 从该检查点的起始快照（本批链式回合存档里、前一个检查点刚达成时的状态）单独开跑，只判这一步；有“扰动”的检查点同时从原样和小扰动（物体移 1–2 cm、转 ±5°）的起点各跑，格子里分开列出。"
      "误差累积 = 隔离成功率 − 链式条件成功率：明显为正说明前面步骤把状态带偏了。</p>")
    _sk = ISO.get("skipped") or {}
    if _sk:
        _by = {}
        for k, v in sorted(_sk.items()):
            _why = str(v)
            _why = ("液体 / 布料的状态存不进存档，没法从中途恢复" if "液体" in _why or "布料" in _why else
                    "只有一个检查点，隔离和链式相同" if "只有一个检查点" in _why else _why)
            _by.setdefault(_why, []).append(TASK_ZH.get(k, k))
        w("<p class='note'>这些任务不跑隔离：</p><div class='tbl'><table><thead><tr><th>原因</th><th>任务</th></tr></thead><tbody>"
          + "".join(f"<tr><td>{E(r_)}</td><td>{E('、'.join(ts_))}</td></tr>" for r_, ts_ in _by.items()) + "</tbody></table></div>")
else:
    from followup_status import why_missing as _why
    w(f"<div class='na-box'>这批只有链式结果。{_why(D, 'ISOLATION')}。"
      "下表是链式：每个检查点的达成率，以及“前一个检查点达成时，这个检查点也达成”的条件成功率。</div>")
_sub_rows = {}                # 任务 → 各检查点那几行（第一格 BMK 名留到最后按行数合并）
for k in TASKS:
    done_cps = set()
    _rw = _sub_rows.setdefault(k, []).append
    for _ri, r in enumerate(sub.get(k, [])):
        if r["checkpoint"] in ("cart_held", "cart_at_counter"):
            continue
        done_cps.add(r["checkpoint"])
        iv, cell = _iso_cell(_iso.get((k, r["checkpoint"])) or {})
        isoc = ""
        if ISO:
            isoc = ((cell
                     + (f"<td class='num'>{100 * iv['error_accumulation']:+.0f} 点（{100 * iv['error_accumulation_ci95'][0]:+.0f}…{100 * iv['error_accumulation_ci95'][1]:+.0f}）</td>"
                        if iv and iv.get("error_accumulation") is not None else "<td class='note'>—</td>"))
                    if cell else ("<td class='note'>起点就是开局，同链式</td><td class='note'>—</td>" if _ri == 0
                                else "<td class='note'>不跑（原因见上）</td><td class='note'>—</td>" if k in ((ISO or {}).get("skipped") or {})
                                else "<td class='note'>未跑</td><td class='note'>—</td>"))
        _rw(f"<td>{E(cpn(k, r['checkpoint']))}</td><td class='num'>{r['achieved']}/{r['n']}</td>"
          f"<td>{bar(r['rate'], color='var(--l-sub)')}</td><td class='num'>{pct(r['chain_cond'])}</td>{isoc}</tr>")
    # 只有隔离、链式里没有对应检查点的步：判定卡是一张原子卡时链式一个检查点都没有，隔离却是按任务
    # 自己的里程碑切的，照样列出来，否则整张表只剩表头（12-14）
    for cid in (_iso_order.get(k, []) if ISO else []):
        if cid in done_cps:
            continue
        iv, cell = _iso_cell(_iso.get((k, cid)) or {})
        if cell is None:
            continue
        _rw(f"<td>{E(cpn(k, cid))}</td>"
          f"<td class='note'>—</td><td class='note'>链式判定卡没有这个检查点</td><td class='note'>—</td>"
          f"{cell}<td class='note'>—</td></tr>")
# 按任务组折叠，默认收起（12-16 用户：表太长）
_sg = [(c, [k for k in ks if _sub_rows.get(k)]) for c, ks in bmk_cards.ordered_groups(TASKS, TASK_CAT, _codes, SPLIT)]
_sg = [(c, ks) for c, ks in _sg if ks]
_gp = lambda ks: [e["progress"] or 0 for e in VALID if e["spec"] in ks]   # noqa: E731
_gps = lambda ks: pct(sum(_gp(ks)) / len(_gp(ks))) if _gp(ks) else "—"   # noqa: E731
if _sg and not SPLIT:
    w("<p class='note'>点 Task 名看任务说明和录像。</p>")
elif _sg:
    w("<p class='note'>各任务组默认收起，点标题或下面的目录展开；小字是这一组的过程分（平均做到判定步骤的百分之几）。点 Task 名看任务说明和录像。</p>")
    w(bmk_cards.group_nav("sub", [(c, _gps(ks)) for c, ks in _sg]))
for i, (c, ks) in enumerate(_sg, 1):
    w("" if not SPLIT else f"<details class='dgrp' id='sub-{i}'{' open' if len(_sg) == 1 else ''}><summary><b>{E(c)}</b><span class='note'>{len(ks)} 个 Task · 过程分 {_gps(ks)} · "
      + "、".join(f"{E(_codes.get(k) or TASK_ZH.get(k, k))} {_gps([k])}" for k in ks) + "</span></summary>")
    w("<div class='tbl'><table class='rec'><thead><tr><th>Task</th><th>检查点</th><th>链式达成</th><th>达成率</th><th>链式条件成功率</th>"
      + ("<th>隔离成功率（Wilson 95%）</th><th>误差累积（Newcombe 95%）</th>" if ISO else "") + "</tr></thead><tbody>"
      + "".join(f"<tr{' class=first' if j == 0 else ''}>" + (f"<td rowspan='{len(_sub_rows[k])}' class='bn'>{bmk_link(k)}</td>" if j == 0 else "") + r_ + "</tr>"
                for k in ks for j, r_ in enumerate(_sub_rows[k]))
      + "</tbody></table></div>" + ("</details>" if SPLIT else ""))
if _sg and SPLIT:
    w(bmk_cards.fold_js("sub"))
w(("" if ISO else "<p class='note'>误差累积（隔离成功率 − 链式条件成功率）要有隔离结果才能算，这批不报。</p>"))
if ISO and not any(sub.get(k) for k in TASKS):
    # 只在确实有隔离结果时解释；原因写成「判定结果里没有分步检查点」，不替它断定是原子卡（12-14 复查）
    w("<p class='note'>链式那几列是空的：本轮回合的判定结果里没有分步检查点（判定卡是单张原子卡、整件事只判成 / 不成时就是这样），"
      "所以算不出链式达成率、条件成功率和误差累积；隔离那列的步是按任务自己的里程碑切的。</p>")
w("</section>")

# 05 Instruction
w(head("instruction"))
w(f"<p>把本轮 {len(TASKS)} 个任务（{len(TASKS)} 张判定卡）的检查点按原子动作归并，看每个原子动作本身做得怎样。</p>"
  "<p><b>条件成功率（主数）</b> = 轮到这一步时做成的比例：分母只算判定卡里排在它前面的检查点都已达成、真正轮到做这一步的样本。"
  "<b>原口径</b> = 全部样本里达成过的比例：上游没做成时下游根本没轮到，也算失败，所以排在后面的动作（抓取、放置）会被前面的导航、接触拖低，"
  "排在链首的动作（铰接开合常是第一步）反而显得高。两者差得多，说明这个动作本身不差，是前面的步骤没做成。"
  f"轮到的样本少于 {ATOM_MIN_N} 个的标“样本少”，不下结论。</p>")
w("<div class='tbl'><table><thead><tr><th>原子动作</th><th>条件成功率（轮到时做成）</th><th>轮到 / 做成</th><th>95% 区间</th>"
  "<th>原口径（全部样本）</th><th>样本（检查点 × 回合）</th>"
  + ("<th>稳定达成率</th><th>做到了但没保持住</th>" if HAS_STABLE else "") + "</tr></thead><tbody>")
for cat, n, rate, att, cond in inst_rows:
    r_ = inst[cat]
    st_ = ""
    if HAS_STABLE:
        sr_ = r_["stable"] / r_["n_end"] if r_["n_end"] else None
        lost_ = (r_["ever"] - r_["stable"]) / r_["ever"] if r_["ever"] and r_["n_end"] else None
        st_ = (f"<td>{bar(sr_, color='var(--l-ins)')}<span class='note'>{pct(sr_)}</span></td>"
               f"<td class='num'>{(r_['ever'] - r_['stable']) if r_['n_end'] else '—'} 个" + (f"（达成过的 {pct(lost_)}）" if lost_ else "") + "</td>")
    lo_, hi_ = wilson(r_["ok"], att) if att else (None, None)
    few_ = " <span class='pill warn'>样本少</span>" if att < ATOM_MIN_N else ""
    w(f"<tr><td>{E(cat)}{few_}</td><td>{bar(cond, lo_, hi_, color='var(--l-ins)')}<span class='note'>{pct(cond)}</span></td>"
      f"<td class='num'>{att} / {r_['ok']}</td><td class='num'>{pct(lo_)}–{pct(hi_)}</td>"
      f"<td>{bar(rate, color='var(--l-ins)', outline=True)}<span class='note'>{pct(rate)}</span></td><td class='num'>{n}</td>{st_}</tr>")
w("</tbody></table></div>")
if not HAS_STABLE:
    w("<div class='na-box'>稳定达成率这批没有：回合数据是在“离线重判记录结束时是否仍成立（subtasks_end）”之前汇总的，重出报告（tools/bmk.sh report）就有。</div>")
import lang_report  # noqa: E402  语言变体分级（instruction.json，lang_followup.py aggregate 写）
w(lang_report.render(D, TASK_ZH) + "</section>")

def _src_tasks(ts):
    """能力的来源任务：3 个以内直接列；多了按任务类别汇总（“抓取 3、放置 3 … 共 13 个任务”），名单收在可展开处。"""
    names = [TASK_ZH.get(t, t) for t in ts]
    if len(ts) <= 3 or not SPLIT:
        return E("、".join(names))
    from collections import Counter as _C
    cc = _C(TASK_CAT.get(t, "其他") for t in ts)
    by = {}
    for t in ts:
        by.setdefault(TASK_CAT.get(t, "其他"), []).append(TASK_ZH.get(t, t))
    return (E("、".join(f"{c} {n}" for c, n in cc.most_common())) + f"，共 {len(ts)} 个任务"
            + "<details><summary style='cursor:pointer'>任务名单</summary><ul class='tlist'>"
            + "".join(f"<li><b>{E(c)}</b>" + "".join(f"<span>{E(n)}</span>" for n in by[c]) + "</li>" for c, _ in cc.most_common())
            + "</ul></details>")


# 06 Capability
w(head("capability"))     # 雷达图单独占一行、按内容宽度放大，能力表放在图下面（并排时图太小看不清）
svg = (D / "capability.svg").read_text() if (D / "capability.svg").exists() else ""
w(f"<div class='radar'>{svg}</div><div class='tbl'><table><thead><tr><th>能力</th><th>分数</th><th>评级</th><th>来源任务</th></tr></thead><tbody>")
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
      f"<td class='note'>{_src_tasks(c.get('tasks_used') or [])} · {c.get('episodes', 0)} 回合</td></tr>")
w("</tbody></table></div><p class='note'>评级 A ≥ 0.90，B 0.75–0.90，C 0.50–0.75，D &lt; 0.50；基线集成功率低于 30% 的能力只报分数、不评级。“较上一版”一列本轮没有上一版，略去。</p>")
if nodata:
    w(f"<div class='na-box'>本轮 {len(TASKS)} 个任务的判定卡都没有标注下列能力，这些能力没有数据：{E('、'.join(nodata))}。</div>")
w("</section>")

# C 轨（离线推理题）：只看图答题，和 A 轨对照（详情下的子页面）
if SHOW_CTRACK:
    import ctrack_report  # noqa: E402
    w(head("ctrack"))
    w(ctrack_report.render(D, TASK_ZH, TASK_CAT, VALID, split=SPLIT))
    w("</section>")

# 07 Diagnosis
w(head("diagnosis"))
D2D3 = json.load(open(D / "diag_d2d3.json")) if (D / "diag_d2d3.json").exists() else None   # 7.7 实测（diag_bench_report.py）
DCON = json.load(open(D / "diag_conclusion.json", encoding="utf-8")) if (D / "diag_conclusion.json").exists() else None   # 7.8（diag_llm.py）
import robust_report  # noqa: E402  7.8 抗干扰与难例（robustness.json，扰动 / 难例跟进批次汇总）
w(diag_report.render(VALID, TASK_ZH, planner_tag, pill, bar, attr, attr_unf, nfail, D2D3, DCON, robust_report.render(D, TASK_ZH, "7.8"),
                       d2d3_why=__import__("followup_status").why_missing(D, "DIAG"),
                       link=bmk_link, groups=_GROUPS, split=SPLIT))
w(f"<p class='note'>没成功的 {ALL_F + ALL_U} 个回合里，失败（做错结束）{ALL_F} 个，未完成（没做完就被截断）{ALL_U} 个"
  + (f"：{E(unfinished_txt(VALID))}" if ALL_U else "") + "。" + (f"批跑截止 {E(META['deadline'])}。" if META.get("deadline") not in (None, "", "—") else "") + "</p>")
w("<p class='note'>整份测评的结论在<a href='details.html'>详情页</a>“本次测评结论”。</p></section>")

# 08 时间
w(head("time"))
w(insights.efficiency_html(VALID, S.get("bridge") or {}))
gpu_h = META.get("gpu_hours")
w("<div class='tbl'><table><thead><tr><th>层</th><th>回合数</th><th>仿真时长</th><th>环境墙钟（单环境累计）</th><th>GPU 时</th><th>平均每回合墙钟</th></tr></thead><tbody>")
w(f"<tr><td>Task（链式）</td><td class='num'>{len(VALID)}</td><td class='num'>{T.get('sim_s_total', 0)/60:.1f} min</td><td class='num'>{wall_total/3600:.1f} h</td>"
  f"<td class='num'>{'—' if gpu_h is None else f'{gpu_h:.1f}'}</td><td class='num'>{(wall_total/len(VALID)/3600 if VALID else 0):.1f} h</td></tr>")
w("</tbody></table></div>")
share = inf_total / wall_total if wall_total else None
w(f"<p>墙钟里模型推理（{E(DUT)} 规划）占 <b>{pct(share)}</b>：共 {T.get('inference_calls', 0)} 次规划请求，累计 {inf_total/3600:.1f} h，平均每次 {(inf_total / max(1, T.get('inference_calls', 1))):.0f} s。</p>")
w("<h3>任务用时：与时限对比（只统计成功回合）</h3>")
succ = [e for e in VALID if e["success"]]
if succ:
    # 时限按控制步计（判定卡 clock = control_steps，30 Hz）；推理期间物理暂停、执行时实测控制频率低于 30 Hz，
    # 仿真秒会比“控制步 ÷ 30”长，不能拿仿真秒和时限比（11-27 前的版本写成了 607 s 对 300 s）
    w("<div class='tbl'><table><thead><tr><th>Task</th><th>布局</th><th>用掉的控制步 / 时限</th><th>折合用时 / 时限</th><th>仿真时钟</th></tr></thead><tbody>")
    _sb = defaultdict(list)
    for e in succ:
        _sb[e["spec"]].append(e)
    for k in [x for x in TASKS if x in _sb]:
        es = sorted(_sb[k], key=lambda e: _lay_key(e["layout"]))
        for i, e in enumerate(es):
            su, tm, hz = e.get("steps_used"), e.get("t_max_steps"), e.get("control_hz") or 30
            lim = tm / hz if tm else (META.get("t_max", {}).get(e["spec"]) or None)
            used = f"{su} / {tm}（{100 * su / tm:.0f}%）" if su and tm else "—"
            first = (f"<td rowspan='{len(es)}'>{E(TASK_ZH.get(k, k)) if CPZ.get(k) else k}<br><span class='note'>{len(es)} 个成功回合</span></td>"
                     if i == 0 else "")
            w(f"<tr>{first}<td>{E(e['layout'])}</td><td class='num'>{used}</td>"
              f"<td class='num'>{(su / hz if su else 0):.1f} s / {('—' if lim is None else f'{float(lim):.0f} s')}</td>"
              f"<td class='num'>{e['sim_s']:.1f} s</td></tr>")
    _hzs = sorted({e.get("control_hz") for e in VALID if e.get("control_hz")}) or [30]
    _hz_txt = "、".join(f"{x:g}" for x in _hzs)
    w(f"</tbody></table></div><p class='note'>时限按控制步计（{_hz_txt} Hz）。仿真时钟更长，"
      f"因为每次规划时物理暂停、执行时实测控制频率低于 {_hz_txt} Hz。</p>")
else:
    w("<div class='na-box'>本轮没有成功回合，任务用时对比无数据。遥操作人类基线本轮也没有。</div>")
w("</section>")

# B 任务与录像（bmk_cards.py 出素材 clips/cards.json）
import bmk_cards  # noqa: E402
_bidx, _bpages = bmk_cards.render(D, VALID, TASK_ZH, TASK_CAT, pill, split=SPLIT)
w(head("bmks") + "<p class='note'>" + ("点一组只看这一组：" if SPLIT else "") + "每个 Task 要做什么、参考解示范、"
  "被测模型每个布局的录像，录像下面是这个回合做到了哪一步。录像是原画，没有缩放，点全屏看得最清楚。</p>" + _bidx + "</section>")
BSUB = [(f_, c_) for f_, c_, _ in _bpages]      # 任务组子页面，挂在“任务与录像”下
for f_, c_, body_ in _bpages:
    PAGES[f_] = [f"<section id='bmks-g'><h2>{E(c_)}</h2>", body_, "</section>"]

# 术语表：总览页最后（12-08 用户：不借助外部文献就能读懂）
w("<section id='glossary'><h2><span class='sec-n'>11</span>术语与指标口径</h2><p class='note'>报告里用到的指标和缩写；样本能分辨多大差距见 <a href='task.html'>Task 页</a>“统计口径”。</p>" + scene_view.glossary_html() + "</section>")
# 附 逐回合判定记录（详情下的子页面）：每个汇总数字都能追到具体回合；按任务组分表（12-16 用户：好查找）
w(head("appendix") + "<p class='note'>每个有效回合一行。报告里的所有汇总数字都由这些回合算出来；要核对某个数、"
  "找某个布局的情况、或拿回合编号去复现，从这里查。" + ("各任务组默认收起，点标题或下面的目录展开。" if SPLIT else "") + "点 Task 名看任务说明和录像，点布局号看那个回合的录像。</p>")
_rec = lambda ks: [e for e in VALID if e["spec"] in ks]   # noqa: E731
if SPLIT:
    w(bmk_cards.group_nav("rec", [(c, f"{sum(e['success'] for e in _rec(ks))}/{len(_rec(ks))}") for c, ks in _GROUPS]))
for i, (c, ks) in enumerate(_GROUPS, 1):
    ge = _rec(ks)
    _nf = sum(1 for e in ge if not e["success"] and not str(e.get("end_class") or "").startswith("unfinished"))
    _ns = sum(e["success"] for e in ge)
    w("" if not SPLIT else f"<details class='dgrp' id='rec-{i}'><summary><b>{E(c)}</b><span class='note'>{len(ks)} 个 Task，{len(ge)} 个回合：成功 {_ns}、失败 {_nf}、未完成 {len(ge) - _ns - _nf}"
      f" · {E('、'.join((_codes.get(k) or TASK_ZH.get(k, k)) for k in ks))}</span></summary>")
    w("<div class='tbl'><table class='rec'><thead><tr><th>Task</th><th>布局</th><th>结束类别</th><th>结束原因</th><th>进度</th><th>首个失败检查点</th><th>仿真 s</th><th>墙钟 h</th><th>规划次数</th><th>扣分标签</th><th>规划模型</th></tr></thead><tbody>")
    for k in ks:
        kes = sorted((e for e in ge if e["spec"] == k), key=lambda e: e["layout"])
        for j, e in enumerate(kes):
            why = e.get("end_class_why")
            w(f"<tr{' class=first' if j == 0 else ''}>"
              + (f"<td rowspan='{len(kes)}' class='bn'>{bmk_link(k)}<small>{E(k)}</small></td>" if j == 0 else "")
              + f"<td>{bmk_link(k, e, e['layout'])}</td><td>{pill(e)}" + (f"<br><span class='note'>{E(why)}</span>" if why else "") + "</td>"
              f"<td class='num'>{E(str(e['end_reason']))}</td><td class='num'>{pct(e['progress'])}</td><td>{E(cpn(e['spec'], e.get('first_failed_step')))}</td>"
              f"<td class='num'>{e['sim_s']:.1f}</td><td class='num'>{(e.get('wall_s') or 0)/3600:.1f}</td><td class='num'>{e['agent2act']['inference_ok']}</td>"
              f"<td class='note'>{E('、'.join(penalty_zh(t) for t in (e.get('penalties') or [])) or '—')}</td><td class='note'>{E(planner_tag(e) or '—')}</td></tr>")
    w("</tbody></table></div>" + ("</details>" if SPLIT else ""))
if SPLIT:
    w(bmk_cards.fold_js("rec"))
w("<p class='note'>完整字段（含连续指标、Agent2Act 最后一条指令、genie_sim 自带检查结果）见同目录 episodes.jsonl。</p></section>")

# Diagnosis 再分一级（12-08 用户：诊断页太长）：主页 = 读图总图 + 7.9 诊断结论；7.1–7.8 每节一个子页面
import re as _re  # noqa: E402
DSUB = []                     # [(文件, 小节号, 标题)]，按小节顺序


def _h3title(block):
    """小节标题：只取 <h3> 那一行，去掉“——「意义」”。"""
    m = _re.search(r"<h3>(.*?)</h3>", block, _re.S)
    return _re.sub(r"<[^>]+>", "", (m.group(1) if m else "").split("<span class='hmean'>")[0]).strip()


_dh = "".join(PAGES["diagnosis.html"])
_cuts = [(m.start(), int(m.group(1))) for m in _re.finditer(r"<h3>7\.(\d)", _dh)]
if _cuts:
    _blocks = {}
    for i_, (c_, n_) in enumerate(_cuts):
        end_ = _cuts[i_ + 1][0] if i_ + 1 < len(_cuts) else len(_dh)
        _blocks.setdefault(n_, []).append(_dh[c_:end_])
    _prefix = _dh[:_cuts[0][0]]
    for n_ in sorted(_blocks):
        if n_ == 9:
            continue
        t_ = _h3title(_blocks[n_][0])
        DSUB.append((f"diagnosis-7-{n_}.html", n_, t_))


    _CUR = " aria-current='page'"

    def _dnav(cur):
        return ("<nav class='dnav' aria-label='诊断小节'>"
                + f"<a href='diagnosis.html'{_CUR if cur == 'diagnosis.html' else ''}>7 总览与诊断结论</a>"
                + "".join(f"<a href='{f_}'{_CUR if cur == f_ else ''}>{E(t_)}</a>" for f_, _, t_ in DSUB) + "</nav>")
    # 读图总图表格里的小节名改成链接
    _prefix = _re.sub(r"<td>(7\.(\d)[^<]*)</td>", lambda m: (f"<td><a class='seclink' href='diagnosis-7-{m.group(2)}.html'>{m.group(1)}<span aria-hidden='true'>→</span></a></td>"
                                                              if any(n == int(m.group(2)) for _, n, _ in DSUB) else m.group(0)), _prefix)
    PAGES["diagnosis.html"] = [_prefix, _dnav("diagnosis.html")] + (_blocks.get(9) or ["</section>"])
    for f_, n_, t_ in DSUB:
        body_ = "".join(_blocks[n_])
        if n_ == 8:
            body_ = robust_report.STYLE + body_
        PAGES[f_] = [_dnav(f_), f"<section id='diag-7-{n_}'>", body_, "</section>"]
DSUB_FILES = [f_ for f_, _, _ in DSUB]


def resolve_why(pages):
    """录像页“为什么没做成 →”的占位 @DIAG@ 换成 7.4 所在页面；诊断页里没有这个回合的溯因卡就去掉链接。"""
    at = {m.group(1): f_ for f_, b_ in pages.items() if str(f_).startswith("diagnosis") for m in _re.finditer(r"id='dg-([^']+)'", "".join(b_))}
    pat = _re.compile(r"<a class='why' href='@DIAG@#dg-([^']+)'>([^<]*)</a>")
    fix = lambda m: f"<a class='why' href='{at[m.group(1)]}#dg-{m.group(1)}'>{m.group(2)}</a>" if m.group(1) in at else ""   # noqa: E731
    for f_, b_ in pages.items():
        pages[f_] = [pat.sub(fix, x) if "@DIAG@" in x else x for x in b_]


resolve_why(PAGES)

NAV_CSS = """.pnav{display:flex;flex-wrap:wrap;gap:6px;margin-top:14px;position:sticky;top:env(safe-area-inset-top,0px);z-index:5;background:var(--bg);padding-block:8px;border-bottom:1px solid var(--line)}
.pnav a{display:inline-flex;align-items:center;gap:8px;font-size:16px;font-weight:500;padding:7px 18px;border:1px solid var(--line);border-radius:999px;color:var(--fg);text-decoration:none;background:var(--surface)}
.pnav a::before{content:"";width:11px;height:11px;border-radius:3px;background:var(--l,var(--muted))}
.pnav a[aria-current]{background:var(--accent);border-color:var(--accent);color:#fff}.pnav a[aria-current]::before{background:#fff}
.pnav a:focus-visible{outline:2px solid var(--accent);outline-offset:2px}
.lnav{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin:10px 0 4px;font-size:15px;color:var(--muted)}.lnav a{display:inline-flex;align-items:center;gap:8px;padding:5px 15px;font-weight:500;border:1px solid var(--line);border-radius:6px;color:var(--fg);text-decoration:none;background:var(--surface)}.lnav a::before{content:'';width:10px;height:10px;border-radius:3px;background:var(--l,var(--muted))}.lnav .lsep{margin-left:10px}
.gjump{display:flex;flex-wrap:wrap;gap:8px;margin:10px 0}.gjump a{font-size:14px;padding:4px 12px;border:1px solid var(--line);border-radius:6px;color:var(--fg);text-decoration:none;background:var(--surface)}
.gjump .gall{font:inherit;font-size:14px;padding:4px 12px;border:1px dashed var(--line);border-radius:6px;background:none;color:var(--muted);cursor:pointer}
.gjump a:hover,.gjump .gall:hover{border-color:var(--accent)}.gjump small{color:var(--muted);font-weight:400;margin-left:4px}
table.rec td.bn{vertical-align:top;min-width:11em;font-weight:600}table.rec td.bn small{display:block;font-weight:400;font-size:11px;color:var(--muted);overflow-wrap:anywhere}
table.rec tr.first td{border-top:2px solid var(--line)}
.lnav a[aria-current]{background:var(--l,var(--accent));border-color:var(--l,var(--accent));color:#fff}.lnav a[aria-current]::before{background:#fff}
.pager{display:flex;justify-content:space-between;gap:12px;flex-wrap:wrap;padding-top:28px;font-size:14px}.pager a{color:var(--accent)}
body::before{content:"";position:fixed;inset:0 0 auto;height:env(safe-area-inset-top,0px);z-index:10;background:var(--bg)}
.dnav{display:flex;flex-wrap:wrap;gap:6px;margin:10px 0 16px}.dnav a{font-size:12.5px;padding:2px 10px;border:1px solid var(--line);border-radius:6px;color:var(--fg);text-decoration:none;background:var(--surface)}
.dnav a[aria-current]{background:var(--l-dia);border-color:var(--l-dia);color:#fff}
.seclink{display:inline-flex;align-items:center;gap:6px;white-space:nowrap;padding:3px 10px;border-radius:6px;font-weight:600;font-size:13.5px;
color:var(--fg);text-decoration:none;background:color-mix(in srgb,var(--l-dia) 9%,var(--surface));border:1px solid color-mix(in srgb,var(--l-dia) 30%,transparent)}
.seclink span{color:var(--l-dia);font-weight:700}.seclink:hover{background:var(--l-dia);border-color:var(--l-dia);color:#fff}.seclink:hover span{color:#fff}
.seclink:focus-visible{outline:2px solid var(--accent);outline-offset:2px}
.tlist{list-style:none;padding:6px 0 0;margin:0;display:grid;gap:6px;max-width:none}.tlist li{display:flex;flex-wrap:wrap;gap:4px 6px;align-items:baseline}
.tlist b{min-width:5.5em;color:var(--fg)}.tlist span{background:var(--sunk);border-radius:4px;padding:0 6px;color:var(--fg)}"""
NAV = [("index", "index.html", "总览", None)] + [
    (sid, f, SECTION[sid][3] or SECTION[sid][4], SECTION[sid][2]) for sid, f in SUBPAGES]
EYEBROW = f"{E(META.get('eyebrow', '商超具身测评 · kosmo 家电店'))} · 五层测评报告"


def frame(page):
    dsub = page in DSUB_FILES
    BF = dict(BSUB)
    bsub = page in BF
    i = [n[1] for n in NAV].index("index.html" if page == "index" else ("diagnosis.html" if dsub else "bmks.html" if bsub else page))
    sid, f, name, lv = NAV[i]
    in_det = f == "details.html" or f in DET_FILES
    _a = lambda f2, n2, lv2, cur: (f"<a href='{f2}'" + (f" style='--l:var(--l-{lv2})'" if lv2 else "")   # noqa: E731
                                    + (" aria-current='page'" if cur else "") + f">{E(n2)}</a>")
    nav = ("<nav class='pnav' aria-label='报告页面'>"
           + "".join(_a(f2, n2, lv2, f2 == f or (f2 == "details.html" and in_det)) for _, f2, n2, lv2 in NAV if f2 not in DET_FILES)
           + "</nav>")
    if f == "bmks.html" and BSUB:
        nav += ("<nav class='lnav' aria-label='任务组'><span>任务组：</span>"
                + "".join(_a(f2, c2, None, f2 == page) for f2, c2 in BSUB) + "</nav>")
    if in_det:
        nav += ("<nav class='lnav' aria-label='五层'><span>五层：</span>"
                + "".join(_a(f2, n2, lv2, f2 == f) for _, f2, n2, lv2 in NAV if f2 in LAYER_FILES)
                + "<span class='lsep'>│ 其他：</span>"
                + "".join(_a(f2, n2, lv2, f2 == f) for _, f2, n2, lv2 in NAV if f2 in DET_FILES - LAYER_FILES) + "</nav>")
    title = (f"{E(REPORT_NAME)}" + ("" if page == "index" else f" · {E(SECTION[sid][4])}") + (f" · {E(dict((a, c) for a, _, c in DSUB)[page])}" if dsub else "")
             + (f" · {E(BF[page])}" if bsub else ""))
    top = [f'<title>{title}</title><meta name="claude:viewport-fit-sides" content="cover">',
           '<link rel="preconnect" href="https://fonts.googleapis.com"><link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Noto+Sans+SC:wght@400;500;700&family=Space+Grotesk:wght@500;700&family=JetBrains+Mono:wght@500;600&display=swap">',
           f"<style>{CSS}{diag_report.EXTRA_CSS}{NAV_CSS}</style><div class='wrap'>",
           f"<div class='eyebrow'>{EYEBROW}</div>"]
    if page == "index":
        body = PAGES["index"][:3] + [nav] + PAGES["index"][3:]     # 大标题、副标题、链路报告链接之后放导航
    else:
        top.append(f"<p class='note'><a href='index.html'>{E(REPORT_NAME)}</a> / "
                   + ("<a href='details.html'>详情</a> / " if (dsub or page in DET_FILES) else "")
                   + (f"<a href='diagnosis.html'>{E(name)}</a> / {E(dict((a, c) for a, _, c in DSUB)[page])}" if dsub
                      else f"<a href='bmks.html'>{E(name)}</a> / {E(BF[page])}" if bsub else E(name)) + "</p>")
        body = [nav] + PAGES[page]
    prev_, next_ = NAV[i - 1] if i > 0 else None, NAV[i + 1] if i + 1 < len(NAV) else None
    if dsub or (page == "diagnosis.html" and DSUB):   # 诊断小节之间翻页：诊断主页 → 7.1 → … → 7.8 → 下一层
        seq = [("diagnosis", "diagnosis.html", "7 总览与诊断结论", None)] + [("diagnosis", a, c, None) for a, _, c in DSUB]
        j = [x[1] for x in seq].index(page)
        prev_ = seq[j - 1] if j > 0 else prev_
        next_ = seq[j + 1] if j + 1 < len(seq) else next_
    if bsub or (page == "bmks.html" and BSUB):        # 任务组之间翻页：目录 → 第一组 → … → 最后一组 → 详情
        seq = [("bmks", "bmks.html", "任务组目录", None)] + [("bmks", a, c, None) for a, c in BSUB]
        j = [x[1] for x in seq].index(page)
        prev_ = seq[j - 1] if j > 0 else prev_
        next_ = seq[j + 1] if j + 1 < len(seq) else next_
    pager = ("<div class='pager'>" + (f"<a href='{prev_[1]}'>← {E(prev_[2])}</a>" if prev_ else "<span></span>")
             + (f"<a href='{next_[1]}'>{E(next_[2])} →</a>" if next_ else "<span></span>") + "</div>")
    return "\n".join(top + body + [pager, "</div>", generator_note("gen_report.py")])


OUTF.parent.mkdir(parents=True, exist_ok=True)
for page in PAGES:
    if page == "_drop":
        continue
    f = OUTF if page == "index" else OUTF.parent / page
    # 每页都是独立的 HTML 文件（本地直接打开、经 http.server / 隧道看、或作为发布页面），都自带 doctype / 字符集 / 视口；
    # 总览页以前不带，经不声明字符集的服务器打开时中文乱码（12-07）。发布时外层骨架里再出现的 doctype 会被浏览器忽略
    pre = ("<!doctype html><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1,viewport-fit=cover'>"
           "<style>body{margin:0}</style>")
    _h = frame(page)
    f.write_text(no_bmk(pre + (_h if page.startswith("bmks") else bmk_cards.autolink(_h, VALID, TASK_ZH, _codes))), encoding="utf-8")
# 单文件版（standalone.py）按这个顺序把子页面合成一个文件
_pj = [["index", OUTF.name, "总览"]]
for sid, f, n, _ in NAV[1:]:
    _pj.append([sid, f, n])
    if f == "diagnosis.html":
        _pj += [[a.replace(".html", ""), a, c] for a, _, c in DSUB]
    if f == "bmks.html":
        _pj += [[a.replace(".html", ""), a, c] for a, c in BSUB]
if not SHOW_CTRACK:     # 上次出过的 C 轨页留在目录里会被打包、被链接到，删掉
    (OUTF.parent / "ctrack.html").unlink(missing_ok=True)
(OUTF.parent / "pages.json").write_text(json.dumps(_pj, ensure_ascii=False))
print("wrote", OUTF, "+", len(SUBPAGES), "个子页面" + (f"（Diagnosis 另有 {len(DSUB)} 个小节页）" if DSUB else ""))
