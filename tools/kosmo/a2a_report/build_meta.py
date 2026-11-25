"""meta.json：两份报告共用的封面、版本、五层卡片、结论、视频清单。
文字全部由 report_auto.py 的规则按 summary.json / episodes.jsonl / run_meta 生成，不读手写结论。
  python3 build_meta.py <数据目录> [代码目录（读判定卡时限；缺省本仓库）]"""
import json
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import meta_static as MS                                   # noqa: E402
from report_auto import five_cards, conclusions, progress, t_max, TASK_ZH, efforts_txt, END_ZH, end_class, class_counts   # noqa: E402
from report_spec import check_conclusions                  # noqa: E402

D = Path(sys.argv[1])
CODE = Path(sys.argv[2]) if len(sys.argv) > 2 else Path(__file__).resolve().parents[3]
S = json.load(open(D / "summary.json"))
EP = [json.loads(l) for l in open(D / "episodes.jsonl") if l.strip()]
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
cfgs = RUN.get("configs") or {}
a2a_cfgs = sorted({c.get("a2a_config") for c in cfgs.values() if c.get("a2a_config")})
deadlines = sorted({c.get("deadline") for c in cfgs.values() if c.get("deadline")})
pauses = [ev for ev in RUN.get("watchdog_events") or [] if "额度用完" in ev]

cover = dict(MS.COVER)
cover["评测时间"] = f"{ts(RUN.get('start_epoch'))} – {ts(RUN.get('end_epoch'), '%m-%d %H:%M')}" + (f"（额度暂停 {len(pauses)} 次）" if pauses else "")
cover["规划器设置"] = (f"模型 {'、'.join(B.get('models') or ['—'])}，推理强度 {efforts_txt(B) or '—'}"
                    + (f"；Agent2Act 配置 {'、'.join(a2a_cfgs)}" if a2a_cfgs else ""))
versions = dict(MS.VERSIONS)
versions["评测代码"] = f"maxinsights_sim_self {RUN.get('code_version') or '（未记录版本）'}"
versions["批次"] = "、".join(RUN.get("runs") or []) or "—"

clips = []
for e in V:
    p = D / "clips" / f"{e['task']}_last11s.mp4"
    if p.exists():
        clips.append({"src": f"clips/{p.name}",
                      "caption": f"{e['spec']} {TASK_ZH.get(e['spec'], '')} {e['layout']}：{END_ZH.get(end_class(e), end_class(e))}（{e.get('end_reason')}），进度 {100 * progress(e):.0f}%（回合最后 11 s）"})

_d, _f, _u = class_counts(V)
meta = {
    "end_class_counts": {"done": _d, "failed": _f, "unfinished": _u, "invalid": len(INV)},
    "dut_short": MS.DUT_SHORT, "robot_short": MS.ROBOT_SHORT,
    "subtitle": f"{len(specs)} 任务 × {len(layouts)} 布局 = {len(EP)} 个回合，有效 {len(V)} 个（做完 {_d}、失败 {_f}、未完成 {_u}）；"
                f"{RUN.get('runs') and len(RUN['runs']) or 1} 个批次，{ts(RUN.get('start_epoch'))} 至 {ts(RUN.get('end_epoch'), '%m-%d %H:%M')}。",
    "deadline": "、".join(deadlines) or "—",
    "t_max": {k: t_max(k, CODE) for k in specs},
    "cover": cover, "versions": versions, "five": five_cards(V, S), "conclusions": concl,
    "clips": clips, "gpu_hours": sum(e.get("wall_s") or 0 for e in V) / 3600,
    "clips_note": "每个有录像的回合剪最后 11 s（模版要求按失败模式挑代表回合、剪首个失败检查点前 8 s 到判失败后 3 s，待实现）。"
                  "视频为头部相机 + 右腕相机，下方叠加判定面板（检查点、谓词状态、违规事件）。被硬停的回合段没有录像。",
}
# 报告发布到别处（如 claude.ai 页面）后互链用的地址：数据目录里放 links.json {"pipeline_report_url": …, "five_layer_report_url": …}
if (D / "links.json").exists():
    meta.update(json.load(open(D / "links.json")))
json.dump(meta, open(D / "meta.json", "w"), ensure_ascii=False, indent=1)
print(json.dumps(concl, ensure_ascii=False, indent=1))
