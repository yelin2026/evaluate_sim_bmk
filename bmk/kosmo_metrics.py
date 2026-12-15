"""Kosmo 任务卡 K01–K03 的一回合成绩：成功、部分得分（子任务）、扣分标签、连续指标。

CompositeJudge 的判定记录只在失败时写 failure_tags，也没有连续指标；BMK 报告要的是“不论成败都扣分”和
“门开到几度、橘子离目标桌多远、车里几瓶”。这里在同一个判定器跑完之后补上，判定本身不改：

  report = score_episode("K03", bindings, states, contract)
  report = {"task", "layout", "success", "progress", "end_reason", "end_t",
            "subtasks": {检查点: 达成时刻或 None},
            "partial": {任务相关的部分得分},           # 见 PARTIAL
            "penalties": [卡里 failure_tags 中此刻成立的名字（不论成败）+ 致命违规类型],
            "push_events": n, "metrics": {连续指标}, "judge": 判定记录原文}

离线重判一段录像（要 jsonschema：在容器里跑）：
  python -m bmk.kosmo_metrics <回合目录（含 states.jsonl）> <任务 USD 或 bindings.json> [--contract contracts/kosmo_g1.yaml]
  回合目录里有 meta.json 时，时限按其中的 control_hz 换成控制步数（与 tools/replay.py 一致）；G2 回合用 --contract contracts/placeholder_geniesim.yaml
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any, Callable, Dict, Iterable, List, Optional

from .composite import CompositeJudge, load_any_spec
from .contract import AssetContract
from .predicates import EvalContext, ExprError, eval_expr
from .spec import ROOT
from .state import WorldState, state_from_dict

CONTRACT_PATH = ROOT / "contracts/kosmo_g1.yaml"
DRINKS = ("d1", "d2", "d3")


def _spec(task: str) -> dict:
    return load_any_spec(ROOT / f"specs/tasks/{task}.yaml")


def _val(ctx: EvalContext, expr: dict, default=None):
    try:
        return eval_expr(expr, ctx)
    except (ExprError, KeyError, TypeError, ValueError):
        return default


def _over_history(ctx: EvalContext, expr: dict, agg: Callable[[Iterable[float]], float], since=None):
    """在历史每一帧上求连续值后聚合（max / min）；帧都求不出时为 None。"""
    vals = []
    saved = ctx._now
    try:
        for s in ctx.history:
            if since is not None and s.t < since - 1e-9:
                continue
            ctx._now = s
            v = _val(ctx, expr)
            if v is not None:
                vals.append(float(v))
    finally:
        ctx._now = saved
    return round(agg(vals), 4) if vals else None


def _r(v, n=4):
    return None if v is None else round(float(v), n)


# ---------------- 每个任务的部分得分与连续指标 ----------------
def _k01(j: CompositeJudge, ctx: EvalContext) -> Dict[str, Dict[str, Any]]:
    door = {"joint_deg": {"joint": "$mw.door"}}
    t0 = ctx.initial.t if ctx.initial else None
    partial = {"touched": j.trackers["touch"].first_t is not None,
               "door_max_deg": _over_history(ctx, door, max, t0)}
    # K01 0.1.2 起开局站在过道上、要先走到微波炉前：记骨盆到微波炉包围盒的水平距离（开局 / 全程最近）
    near = {"robot_dist": {"target": "$mw"}}
    metrics = {"door_final_deg": _r(_val(ctx, door)),
               "mw_disp_cm": _r(_val(ctx, {"start_disp_cm": {"obj": "$mw"}}), 2),
               "robot_start_dist_m": _over_history(ctx, near, lambda v: next(iter(v))),   # 录像第一帧
               "robot_min_dist_m": _over_history(ctx, near, min, t0)}
    return {"partial": partial, "metrics": metrics}


def _k02(j: CompositeJudge, ctx: EvalContext) -> Dict[str, Dict[str, Any]]:
    """K02 0.2.0（e96b569）起物体是橘子（参数 orange，没有朝向，final_tilt_deg 为 None）；0.1.0 的旧回合是保温壶
    （参数 thermos）。bottom_gap_cm = 物体底面 − 目标桌台面（放好时约 0）。"""
    tr = j.trackers
    ob = "$orange" if "orange" in (ctx.bindings or {}) else "$thermos"
    t0 = ctx.initial.t if ctx.initial else None
    partial = {k: tr[k].first_t is not None for k in ("grasp", "lifted", "carried", "placed")}
    partial["max_lift_cm"] = _over_history(ctx, {"lift_cm": {"obj": ob}}, max, t0)
    o = ctx.now.objects.get(ctx.obj(ob))
    gap = None
    top = ctx.bindings.get("geo", {}).get("goal_top_z") if isinstance(ctx.bindings.get("geo"), dict) else None
    if o is not None and top is not None:
        gap = (o.aabb.lo[2] - float(top)) * 100
    poly = {"polygon_dist_m": {"obj": ob, "polygon": "$geo.goal_polygon"}}
    metrics = {"goal_dist_m": _r(_val(ctx, poly), 3),
               "min_goal_dist_m": _over_history(ctx, poly, min, t0),
               "carry_cm": _r(_val(ctx, {"start_disp_cm": {"obj": ob}}), 1),
               "final_tilt_deg": _r(_val(ctx, {"up_tilt_deg": {"obj": ob}}), 1) if ob == "$thermos" else None,
               "bottom_gap_cm": _r(gap, 2)}
    return {"partial": partial, "metrics": metrics}


def _k03(j: CompositeJudge, ctx: EvalContext) -> Dict[str, Dict[str, Any]]:
    tr = j.trackers
    geo = "$geo"
    t0 = ctx.initial.t if ctx.initial else None
    box = {"frame": "$cart", "lo": f"{geo}.basket_lo", "hi": f"{geo}.basket_hi"}
    objs = [f"${d}" for d in DRINKS]
    partial = {"cart_held": tr["cart_held"].first_t is not None,
               "cart_at_counter": tr["cart_at_counter"].first_t is not None,
               "drinks_grasped": sum(tr[f"grasp_{k}"].first_t is not None for k in (1, 2, 3)),
               "drinks_lifted": sum(tr[f"lifted_{k}"].first_t is not None for k in (1, 2, 3)),
               "drinks_placed": sum(tr[f"in_cart_{k}"].first_t is not None for k in (1, 2, 3)),
               "drinks_in_cart": _val(ctx, {"local_box_count": {"objs": objs, **box}})}
    metrics = {"cart_counter_gap_cm": _r(_val(ctx, {"footprint_gap_cm": {"obj": "$cart", "lo": f"{geo}.cart_lo",
                                                                         "hi": f"{geo}.cart_hi",
                                                                         "polygon": f"{geo}.counter_polygon"}}), 1),
               "cart_max_tilt_deg": _over_history(ctx, {"up_tilt_deg": {"obj": "$cart"}}, max, t0),
               "cart_max_speed_mps": _over_history(ctx, {"speed_mps": {"obj": "$cart"}}, max, t0)}
    return {"partial": partial, "metrics": metrics}


PARTIAL = {"K01": _k01, "K02": _k02, "K03": _k03}


def stable_at_end(cps: List[dict]) -> Dict[str, Optional[bool]]:
    """稳定 / 瞬时拆分（12-08 用户：评测默认就要有）：{检查点: 是否“稳定”}，没达成过的为 None。
    瞬时 = 达成过（achieved_t 不为空）；稳定 = 达成过、之后没有“丢了还没恢复”，并且判定结束时仍成立，
    或者后面的检查点已经达成（中间步骤按任务流程会被后面的动作改掉，比如抓住之后按要求松手，不算没保持住）。"""
    out: Dict[str, Optional[bool]] = {}
    for i, c in enumerate(cps):
        if c.get("achieved_t") is None:
            out[c["id"]] = None
            continue
        still_lost = (c.get("lost") or 0) > (c.get("recovered") or 0)
        later = any(x.get("achieved_t") is not None for x in cps[i + 1:])
        out[c["id"]] = (not still_lost) and (bool(c.get("ok_at_end")) or later)
    return out


# ---------------- 主入口 ----------------
def score_episode(task: str, bindings: Dict[str, Any], states: Iterable[WorldState],
                  contract: Optional[AssetContract] = None, spec: Optional[dict] = None,
                  control_hz: Optional[float] = None) -> Dict[str, Any]:
    """control_hz：时限按控制步数计（与钩子、tools/replay.py 同一口径）；录像目录的 meta.json 里有。不给时按仿真时间。"""
    spec = spec or _spec(task)
    contract = contract or AssetContract.load(CONTRACT_PATH)
    if control_hz:
        import copy
        contract = copy.copy(contract)          # 不改调用方的契约对象
        contract.control_hz = float(control_hz)
    # 评测包（bmkgen-eval*）的任务卡常常就是一张原子卡：那种卡用 AtomJudge，没有子任务 / 完成度两个字段，这里补齐
    from .composite import is_composite, make_judge
    composite = is_composite(spec)
    j = make_judge(spec, bindings, contract)
    seen: List[WorldState] = []
    for s in states:
        seen.append(s)
        if j.step(s):
            break
    rec = j.result()
    ctx = j.ctx
    # 下面的扣分标签（ever …）和连续指标是回合结束后回看历史算的。判定器的 ctx.history 有长度上限
    # （deque maxlen 4000 = 20 Hz 下 200 s），K03 的 300 s 回合前面一段会被挤掉：车早早被推动 / 撞柜台，
    # 回看时就看不到了（BMK7 运行 20261125_163841：车 0.64 m/s，cart_max_speed_mps 却是 0）。
    # 所以这里换成整段录像再回看，并清掉 ever / always 的增量缓存（判定器在 result() 里可能已经按截断的历史求过）。
    if ctx.history and len(seen) > len(ctx.history):
        from collections import deque
        ctx.history = deque(seen)
        ctx._scan_cache.clear()
    if not composite:
        rec.setdefault("progress", 1.0 if rec["success"] else 0.0)
        rec.setdefault("checkpoints", [])
    penalties: List[str] = []
    if composite and ctx.history and ctx.settled:
        for name, tag in (spec.get("failure_tags") or {}).items():
            if j._eval(f"failure_tags.{name}", tag["when"], ctx):
                penalties.append(name)
    if not composite:
        # 原子卡的 failure_tags 第一项是结束原因（AtomJudge.result），扣分只取后面真正命中的标签
        penalties += [t for t in (rec.get("failure_tags") or [])[1:] if t and t not in penalties]
    for v in rec["violations"]:
        if f"violation:{v['type']}" not in penalties:
            penalties.append(f"violation:{v['type']}")
    # K01–K03 有专门的部分完成量 / 连续指标；其他卡（generative-sim-bmk 生成的等）只出通用的检查点、扣分、违规
    fn = PARTIAL.get(task)
    extra = fn(j, ctx) if fn and ctx.history and ctx.settled else {"partial": {}, "metrics": {}}
    geo = bindings.get("geo") if isinstance(bindings.get("geo"), dict) else {}
    return {"task": task, "layout": geo.get("layout"), "success": rec["success"], "progress": rec["progress"],
            "end_reason": rec["end_reason"], "end_t": rec["end_t"],
            "subtasks": {c["id"]: c["achieved_t"] for c in rec["checkpoints"]},
            "subtasks_end": stable_at_end(rec["checkpoints"]),
            "partial": extra["partial"], "penalties": penalties, "push_events": rec["push_events"],
            "metrics": extra["metrics"], "judge": rec}


def load_states(path) -> List[WorldState]:
    """states.jsonl（或 .jsonl.gz，或含 states.jsonl 的回合目录）→ WorldState 列表。"""
    import gzip
    p = Path(path)
    if p.is_dir():
        p = p / "states.jsonl"
    text = gzip.decompress(p.read_bytes()).decode("utf-8") if p.suffix == ".gz" else p.read_text(encoding="utf-8")
    return [state_from_dict(json.loads(line)) for line in text.splitlines() if line.strip()]


def main(argv: List[str]) -> int:
    if len(argv) < 2:
        print(__doc__)
        return 2
    contract = AssetContract.load(argv[argv.index("--contract") + 1]) if "--contract" in argv else None
    src = argv[1]
    if src.endswith((".usda", ".usd")):
        from .kosmo_layout import TASK_SPEC, bindings_for_usda
        b = bindings_for_usda(src)
        task, bindings = TASK_SPEC[b["task"]], b["bindings"]
    else:
        b = json.loads(Path(src).read_text(encoding="utf-8"))
        task, bindings = b["spec_id"], b["bindings"]
    meta = Path(argv[0]) / "meta.json"
    hz = json.loads(meta.read_text(encoding="utf-8")).get("control_hz") if meta.is_file() else None
    rep = score_episode(task, bindings, load_states(argv[0]), contract, control_hz=hz)
    rep["control_hz"] = hz
    rep.pop("judge")
    print(json.dumps(rep, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
