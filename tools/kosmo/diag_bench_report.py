"""诊断层 D2 / D3 结果汇总（kosmo 移动版 G2）：把 p110_diag_bench.sh 各组批次的回合（a2a_report_data.py 出的 episodes.jsonl）
按组归并，算真值开关的能力上限增益和开局距离的能力边界，写 diag_d2d3.json；五层报告 7.7 节读它（tools/kosmo/a2a_report/diag_report.py）。

  python3 diag_bench_report.py <输出 diag_d2d3.json> --runs-root <out 目录> <episodes.jsonl>...
  一般不直接调，用 tools/kosmo/diag_d2d3_build.sh（每个批次单独出 episodes.jsonl 再汇总）。

组按各回合所在批次的 run_config.json 定：oracle（O1 / O1,O2…）、sweep_start_alpha、policy=ref（O5 / sweep_ref）；
A 轨的真值替换（skill_gt，诊断跟进 tools/kosmo/diag_followup.sh 起的）按含义并入同名组：navigate_to.goal = O2 真值站位，
reach.point / reach.approach = O3 真值接触位姿，其余记 GT:<参数>。站位：kosmo 任务按 kosmo_g2m.json，其它任务按诊断清单
（--manifest，诊断跟进写的跟进清单）条目自带的 stance。
- D2（bmk/oracles.py 同一套统计）：各组成功率 + Wilson 95% 区间、平均进度；提升 = 本组 − 对照组，Newcombe 95% 区间，
  下界 > 0 才判“瓶颈”；O5 成功率区间上界 < 0.5 判“场景不可行”。按任务和合计各算一份。
- D3（bmk/sweep.py）：难度值 = 开局到参考站位的距离（米，越远越难）；单调拟合后成功率跌破 50% 的位置 = 能力边界，
  Jeffreys 抽样给区间。被测模型（sweep）和参考解（sweep_ref）分开算；原始开局（alpha=1）那一档直接用对照组 / O5 的回合，不重跑。"""
import argparse
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

CODE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(CODE))
from bmk.oracles import newcombe, FEASIBLE_MIN   # noqa: E402
from bmk.scoring import wilson                  # noqa: E402
from bmk import sweep                           # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("out")
ap.add_argument("episodes", nargs="+")
ap.add_argument("--runs-root", required=True)
ap.add_argument("--planner", default="", help="只算这个 Agent2Act 配置的模型回合（各组须同一规划模型才可比）；参考解回合不受限。"
                "缺省取对照组回合里最多的那个配置")
ap.add_argument("--manifest", default="configs/kosmo_g2m/open_microwave.json,configs/kosmo_g2m/move_orange.json,configs/kosmo_g2m/cart_drinks.json")
a = ap.parse_args()
REF = json.load(open(CODE / "specs/diagnosis/reference/kosmo_g2m.json"))
MAN = {m["task"]: m for f in a.manifest.split(",") if f for m in json.load(open(CODE / f))}
_cfg = {}


def group_of(run):
    if run not in _cfg:
        f = Path(a.runs_root) / run / "run_config.json"
        _cfg[run] = json.load(open(f)) if f.exists() else {}
    c = _cfg[run]
    ref = c.get("policy") == "ref"
    if c.get("sweep_start_alpha"):
        return ("sweep_ref" if ref else "sweep"), float(c["sweep_start_alpha"])
    if ref:
        return "O5", None
    if c.get("skill_gt"):
        keys = sorted(k.strip() for k in c["skill_gt"].split(",") if k.strip())
        gs = sorted({"O2" if k == "navigate_to.goal" else ("O3" if k.startswith("reach.") else f"GT:{k}") for k in keys})
        return "+".join(gs), None
    return ("+".join(sorted(c["oracle"].split(","))) if c.get("oracle") else "base"), None


def stance_dist(task):
    m = MAN.get(task)
    if not m:
        return None
    cfg = REF.get(m.get("kosmo_task") or "", {})
    if cfg:
        st = m
        for k in cfg.get("stance", "").split("."):
            st = st.get(k) if isinstance(st, dict) else None
    else:
        st = m.get("stance") if isinstance(m.get("stance"), list) else None
    return math.hypot(m["robot"][0] - st[0], m["robot"][1] - st[1]) if st else None


rows = [json.loads(l) for f in a.episodes for l in open(f) if l.strip()]
rows = [r for r in rows if r.get("valid")]
_planner = lambda r: (r.get("planner") or {}).get("a2a_config")
if not a.planner:
    from collections import Counter as _C
    _pc = _C(_planner(r) for r in rows if group_of(r["run"])[0] == "base" and _planner(r))
    a.planner = _pc.most_common(1)[0][0] if _pc else "g2crsb90d_gemini4argon.json"
rows = [r for r in rows if group_of(r["run"])[0] in ("O5", "sweep_ref") or _planner(r) == a.planner]
# 开局传送对这个任务不成立（kosmo_g2m.json 的 stance_teleport=false，如 K03 推车）：O2 和扫描回合排除，记下原因
excluded = defaultdict(lambda: {"n": 0, "why": ""})


def _teleport_ok(r):
    g = group_of(r["run"])[0]
    if not (g.startswith("sweep") or "O2" in g.split("+")):
        return True
    cfg = REF.get((MAN.get(r["task"]) or {}).get("kosmo_task") or "", {})
    why = None
    if not cfg.get("stance_teleport", True):
        why = cfg.get("stance_teleport_why", "")
    elif cfg.get("carry") and not (Path(a.runs_root) / r["run"] / r["task"] / "obj_shift").exists():
        # 要跟着挪的物体（K03 购物车）没挪：11-29 加 BMK_OBJ_SHIFT 之前的回合，只挪了机器人，场景不成立
        why = (f"旧版开局：只传送机器人、{cfg['carry']['obj']} 没跟着挪（加 BMK_OBJ_SHIFT 之前跑的），场景不成立，"
               "参考解也做不成；用 11-29 起车随开局平移的回合")
    if why is None:
        return True
    x = excluded[f"{r['spec']} {g}"]
    x["n"] += 1
    x["why"] = why
    return False


rows = [r for r in rows if _teleport_ok(r)]
d2 = defaultdict(lambda: defaultdict(list))      # spec → group → [(success, progress, task)]
d3 = defaultdict(lambda: defaultdict(lambda: defaultdict(list)))   # kind → spec → alpha → [(dist, success)]
swept = defaultdict(set)                          # kind → 真跑过扫描（alpha < 1）的 spec；只有原始开局点的不画曲线


def add_sweep(kind, r, alpha):
    """按 alpha 分档（各布局站位距离不同，按实际距离分档每档只剩 1 回合）；横坐标 = 该档的平均距离。"""
    cfg = REF.get((MAN.get(r["task"]) or {}).get("kosmo_task") or "", {})
    dist = stance_dist(r["task"])
    if dist is None or dist <= 0.05 or not cfg.get("stance_teleport", True):   # K02 开局就是站位；K03 传送不成立
        return
    if alpha < 1:
        swept[kind].update((r["spec"], "ALL"))
    for k in (r["spec"], "ALL"):
        d3[kind][k][alpha].append((alpha * dist, bool(r["success"])))


for r in rows:
    g, alpha = group_of(r["run"])
    if g in ("sweep", "sweep_ref"):
        add_sweep(g, r, alpha)
        continue
    if g in ("base", "O5"):                        # 原始开局 = 扫描轴 alpha=1
        add_sweep("sweep" if g == "base" else "sweep_ref", r, 1.0)
    for k in (r["spec"], "ALL"):
        d2[k][g].append((bool(r["success"]), r.get("progress") or 0.0, r["task"]))


def group_stats(eps):
    n, k = len(eps), sum(s for s, _, _ in eps)
    lo, hi = wilson(k, n) if n else (0.0, 1.0)
    return {"n": n, "k": k, "rate": k / n if n else None, "ci": [lo, hi],
            "progress": sum(p for _, p, _ in eps) / n if n else None, "tasks": sorted({t for _, _, t in eps})}


out = {"d2": {}, "d3": {}}
for spec, groups in d2.items():
    res = {g: group_stats(e) for g, e in groups.items()}
    base = res.get("base")
    for g, s in res.items():
        if g in ("base",) or not base or not base["n"] or not s["n"]:
            continue
        lo, hi = newcombe(s["k"], s["n"], base["k"], base["n"])
        s["uplift"] = s["rate"] - base["rate"]
        s["uplift_ci"] = [lo, hi]
        s["bottleneck"] = lo > 0 and g != "O5"
    if "O5" in res and res["O5"]["n"]:
        res["O5"]["feasible"] = res["O5"]["ci"][1] >= FEASIBLE_MIN
    out["d2"][spec] = res
for kind, specs in d3.items():
    out["d3"][kind] = {}
    single = len([x for x in specs if x != "ALL" and x in swept[kind]]) == 1
    for spec, by_a in specs.items():
        if len(by_a) < 2 or spec not in swept[kind] or (spec == "ALL" and single):
            continue
        pts = {round(sum(d for d, _ in v) / len(v), 2): [ok for _, ok in v] for a_, v in sorted(by_a.items())}
        rep = sweep.sweep_report(pts, harder="up")
        rep["alphas"] = sorted(by_a)
        rep["svg"] = sweep.curve_svg(rep, "开局离参考站位的距离（m）", title=f"{spec} {'参考解' if kind == 'sweep_ref' else '被测模型'}")
        out["d3"][kind][spec] = rep
out["n_episodes"] = len(rows)
out["excluded"] = dict(excluded)
out["runs"] = sorted(_cfg)
Path(a.out).write_text(json.dumps(out, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
print(json.dumps({"d2": {s: {g: (v["k"], v["n"]) for g, v in r.items()} for s, r in out["d2"].items()},
                  "d3": {k: list(v) for k, v in out["d3"].items()}}, ensure_ascii=False))
