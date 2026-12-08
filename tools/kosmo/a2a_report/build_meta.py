"""meta.json：两份报告共用的封面、版本、五层卡片、结论、视频清单。
文字全部由 report_auto.py 的规则按 summary.json / episodes.jsonl / run_meta 生成，不读手写结论。
  python3 build_meta.py <数据目录> [代码目录（读判定卡时限；缺省本仓库）]"""
import json
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import meta_static as MS                                   # noqa: E402
from report_auto import short_err, five_cards, conclusions, progress, t_max, TASK_ZH, efforts_txt, END_ZH, end_class, class_counts, dut_short_of, model_short   # noqa: E402
from report_spec import check_conclusions                  # noqa: E402

D = Path(sys.argv[1])
CODE = Path(sys.argv[2]) if len(sys.argv) > 2 else Path(__file__).resolve().parents[3]
S = json.load(open(D / "summary.json"))
EP = [json.loads(l) for l in open(D / "episodes.jsonl") if l.strip()]
__import__("report_auto").use_episodes(EP)   # K02 名字跟着数据里的任务走（保温壶 / 橘子）
V = [e for e in EP if e.get("valid")]
INV = [e for e in EP if not e.get("valid")]
RUN = S.get("run") or {}
B = S.get("bridge") or {}
TZ = timezone(timedelta(hours=8))


def ts(x, fmt="%Y-%m-%d %H:%M"):
    return datetime.fromtimestamp(x, TZ).strftime(fmt) if x else "—"


concl = conclusions(V, INV, S, CODE)
err = check_conclusions(concl)
if err:
    sys.exit("自动结论不符合 report_spec 的写法（改 report_auto.py 的规则）：\n  " + "\n  ".join(err))

specs = sorted({e["spec"] for e in V})
layouts = sorted({e["layout"] for e in V})
# 每个任务各自的布局数（generative-sim-bmk 的包只留参考解成功的布局，编号不连续，各任务不同：并集会多算）
_nlay = sorted({len({e["layout"] for e in V if e["spec"] == sp}) for sp in specs})
_lay_txt = f"{_nlay[0]} 布局" if len(_nlay) == 1 else f"{'/'.join(map(str, _nlay))} 个布局"
cfgs = RUN.get("configs") or {}
a2a_cfgs = sorted({c.get("a2a_config") for c in cfgs.values() if c.get("a2a_config")})
deadlines = sorted({c.get("deadline") for c in cfgs.values() if c.get("deadline")})
pauses = [ev for ev in RUN.get("watchdog_events") or [] if "额度用完" in ev]

cover = dict(MS.COVER)
cover["评测时间"] = f"{ts(RUN.get('start_epoch'))} – {ts(RUN.get('end_epoch'), '%m-%d %H:%M')}" + (f"（额度暂停 {len(pauses)} 次）" if pauses else "")
_mods = {}
for e in V:
    pl = e.get("planner") or {}
    if pl.get("model"):
        _mods.setdefault(model_short(pl["model"]), set()).add(f"{e['spec']} {e['layout']}")
if len(_mods) > 1:
    cover["被测方"] = (cover["被测方"].replace("Claude Opus 5.5（规划）", " / ".join(_mods) + "（规划，按回合不同）")
                    + "。各回合用的模型：" + "；".join(f"{m}：{'、'.join(sorted(v))}" for m, v in _mods.items()))
elif len(_mods) == 1 and "Opus" not in next(iter(_mods)):
    cover["被测方"] = cover["被测方"].replace("Claude Opus 5.5", next(iter(_mods)))
if len(_mods) == 1:
    cover["被测方"] = cover["被测方"].replace("被测模型", next(iter(_mods)))
cover["规划器设置"] = (f"模型 {'、'.join(B.get('models') or ['—'])}，推理强度 {efforts_txt(B) or '—'}"
                    + (f"；Agent2Act 配置 {'、'.join(a2a_cfgs)}" if a2a_cfgs else ""))
versions = dict(MS.VERSIONS)
versions["评测代码"] = f"maxinsights_sim_self {RUN.get('code_version') or '（未记录版本）'}"
versions["批次"] = "、".join(RUN.get("runs") or []) or "—"

# 视频清单：读 pick_clips.py 出的 clips/clips_plan.json（按失败模式挑代表回合，剪判失败前 8 s 到后 3 s）
clips, skipped = [], []
PLAN = D / "clips" / "clips_plan.json"
plan = json.load(open(PLAN)) if PLAN.exists() else None
for it in (plan or {}).get("clips", []):
    p = D / "clips" / (it.get("file") or "")
    if it.get("file") and p.exists():
        a0, a1 = it["interval_sim"]
        bmk = f"{it['spec']} {TASK_ZH.get(it['spec'], '')}"
        err = short_err(it["mode"], it.get("end_class"))
        clips.append({"src": f"clips/{p.name}", "bmk": bmk, "layout": it.get("layout", ""), "err": err,
                      "caption": f"{bmk} {it.get('layout', '')} · {err}"})
    else:
        skipped.append(f"{it['name']}（{it['mode']}）：{it.get('skip_reason') or '片段文件不存在'}")
if plan is None:          # 旧数据目录（没有 clips_plan.json）：沿用每回合最后 11 s
    for e in V:
        p = D / "clips" / f"{e['task']}_last11s.mp4"
        if p.exists():
            clips.append({"src": f"clips/{p.name}",
                          "caption": f"{e['spec']} {TASK_ZH.get(e['spec'], '')} {e['layout']}：{END_ZH.get(end_class(e), end_class(e))}（{e.get('end_reason')}），进度 {100 * progress(e):.0f}%（回合最后 11 s）"})
    clips_note = ("本数据目录没有 clips_plan.json（旧数据），每个有录像的回合剪最后 11 s。"
                  "视频为头部相机 + 右腕相机，下方叠加判定面板（检查点、谓词状态、违规事件）。被硬停的回合段没有录像。")
else:
    groups = plan.get("groups") or []
    clips_note = (f"按模版选片：失败回合按失败模式（首个失败检查点的归因 + 致命违规类型）分成 {len([g for g in groups if g['mode'] != '成功' and not g['mode'].startswith('未完成')])} 组，"
                  "每组挑 2 个代表回合（先挑有录像的，再按进度从高到低），有成功回合再挑 1 个；"
                  + (f"没做完就被截断的回合（结束类别 unfinished_*）不进失败组，按截断原因另分 {len([g for g in groups if g['mode'].startswith('未完成')])} 组，同样每组 2 个；"
                     if plan.get("end_class_used") else "")
                  + "每段剪“判失败时刻前 8 s 到后 3 s”（截在回合时长内）。判失败时刻：有致命违规取违规时刻，"
                  "否则取首个失败检查点前一个检查点的达成时刻，再不行取回合末；截到回合末的片段带结尾 2 s 定格的最终判定。"
                  "被额度暂停打断、从存档续跑的回合只有最后一段有录像。"
                  "视频为头部相机 + 右腕相机，下方叠加判定面板（检查点、谓词状态、违规事件）。"
                  + (f"没剪成的：{'；'.join(skipped)}。" if skipped else ""))

_d, _f, _u = class_counts(V)
meta = {
    "end_class_counts": {"done": _d, "failed": _f, "unfinished": _u, "invalid": len(INV)},
    "dut_short": dut_short_of(V, MS.DUT_SHORT), "robot_short": MS.ROBOT_SHORT,
    "eyebrow": getattr(MS, "EYEBROW", "商超具身 BMK · kosmo 家电店"), "suite_short": getattr(MS, "SUITE_SHORT", "kosmo"),
    "subtitle": (f"{len(specs)} 任务 × {_lay_txt} = {len(EP)} 个回合，" if len(specs) <= 3 else f"{len(specs)} 个任务共 {len(EP)} 个回合，")
                + f"有效 {len(V)} 个（做完 {_d}、失败 {_f}、未完成 {_u}）；"
                f"{RUN.get('runs') and len(RUN['runs']) or 1} 个批次，{ts(RUN.get('start_epoch'))} 至 {ts(RUN.get('end_epoch'), '%m-%d %H:%M')}。",
    "deadline": "、".join(deadlines) or "—",
    "t_max": {k: t_max(k, CODE) for k in specs},
    "cover": cover, "versions": versions, "five": five_cards(V, S), "conclusions": concl,
    "clips": clips, "gpu_hours": sum(e.get("wall_s") or 0 for e in V) / 3600,
    "clips_note": clips_note,
}
if _cr:
    meta["bmk_create_report"] = "bmk_report/index.html"
    meta["bmk_create_report_dir"] = str(_cr)
# 创建这批 BMK 时的报告（generative-sim-bmk 的 bmk_report/：场景、布局、参考解验收视频）：版本表“评测集”链过去。
# 找法：BMK_CREATE_REPORT=<目录>；否则在 $SIM_ROOT/bmkgen_create_reports/*/bmk_report/（bmk.sh install-bmk 装包时拷来）里
# 找 bmk_report.json 列的项目和本轮回合的 project 重合最多的那份。make_reports.sh 把它链接到报告目录的 bmk_report/
def _create_report():
    import os
    projs = {e.get("project") for e in V if e.get("project")}
    cands = []
    if os.environ.get("BMK_CREATE_REPORT"):
        cands.append(Path(os.environ["BMK_CREATE_REPORT"]))
    for root in {Path(os.environ["SIM_ROOT"]) if os.environ.get("SIM_ROOT") else None, D.parent.parent}:
        if root and (root / "bmkgen_create_reports").is_dir():
            cands += sorted((root / "bmkgen_create_reports").glob("*/bmk_report"), reverse=True)
    best, hit = None, 0
    for c in cands:
        if not (c / "index.html").exists():
            continue
        try:
            rows = json.load(open(c / "bmk_report.json", encoding="utf-8"))
            have = {r.get(k) for r in rows for k in ("project", "package_name")}
            n = len(projs & have)
        except Exception:
            n = 0 if projs else 1
        if os.environ.get("BMK_CREATE_REPORT") and c == cands[0]:
            n = max(n, 10 ** 6)
        if n > hit:
            best, hit = c, n
    return best


_cr = _create_report() if any(e.get("project") for e in V) or __import__("os").environ.get("BMK_CREATE_REPORT") else None
# 报告发布到别处（如 claude.ai 页面）后互链用的地址：数据目录里放 links.json {"pipeline_report_url": …, "five_layer_report_url": …}
if (D / "links.json").exists():
    meta.update(json.load(open(D / "links.json")))
json.dump(meta, open(D / "meta.json", "w"), ensure_ascii=False, indent=1)
print(json.dumps(concl, ensure_ascii=False, indent=1))
