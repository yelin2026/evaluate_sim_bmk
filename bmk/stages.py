"""诊断层 D1：执行阶段打点与失败归因（阶段定义见 specs/diagnosis/stages.yaml）。

对一个回合的录像（states.jsonl）逐帧求各执行阶段是否“到过”，给出首个失败阶段和它归属的模块
（感知、语言、站位、抓取规划、控制、规划）；跨回合汇总成失败归因分布。只读录像和决策日志，不需要仿真。

- 原子操作回合：直接按这张卡拆阶段。
- 子任务 / 任务回合：先跑任务判定找到首个没达成的必需检查点，再按那个检查点的原子操作卡、在它的绑定下拆阶段。

  python -m bmk.stages <回合目录>... [--out 报告.json]
回合目录里要有 states.jsonl、meta.json（钩子写的，含 spec、bindings）；同名的 out/agent_work/<回合名>/ 里有 agent_log.jsonl
（Agent 的技能调用）和 ik_events.jsonl（逆解失败）时一起用上。
"""
from __future__ import annotations

import argparse
import copy
import math
import json
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any, Dict, List, Optional

from .composite import CompositeJudge, atom_spec, is_composite, load_any_spec
from .contract import AssetContract
from .judge import AtomJudge
from .predicates import EvalContext, eval_expr
from .spec import ROOT, load_yaml, local_path
from .state import WorldState, state_from_dict

STAGES_PATH = ROOT / "specs" / "diagnosis" / "stages.yaml"
MANIP_SKILLS = {"pick", "upright", "place", "push", "press", "open", "wipe"}


def stage_defs() -> dict:
    return load_yaml(STAGES_PATH.read_text(encoding="utf-8"))


def stages_for(atom: str, defs: Optional[dict] = None) -> List[dict]:
    defs = defs or stage_defs()
    cat = atom.split(".")[0]
    c = defs["categories"]["DEFAULT"] if atom in (defs.get("use_default") or []) else \
        (defs["categories"].get(cat) or defs["categories"]["DEFAULT"])
    out = copy.deepcopy(c["stages"])
    for st in out:
        ov = (c.get("overrides") or {}).get(atom, {}).get(st["id"])
        if ov is not None:
            st["expr"] = ov
    return out


def diag_bindings(atom: str, bindings: Dict[str, Any], defs: Optional[dict] = None) -> Dict[str, Any]:
    """原子操作卡的绑定 + 别名 $obj / $dest（stages.yaml 的 aliases）。卡里本来就有的参数不覆盖。"""
    defs = defs or stage_defs()
    b = dict(bindings)
    for alias, ref in (defs.get("aliases", {}).get(atom) or {}).items():
        if alias not in b and isinstance(ref, str) and ref.startswith("$") and ref[1:] in bindings:
            b[alias] = bindings[ref[1:]]
    return b


# ======================= 决策日志 =======================
def load_decisions(work_dir: Optional[Path]) -> Optional[List[dict]]:
    """Agent 的技能调用 [{skill, args}]；没有日志（端到端策略、自检）返回 None。"""
    if not work_dir:
        return None
    f = Path(work_dir) / "agent_log.jsonl"
    if not f.exists():
        return None
    out = []
    for line in f.read_text(encoding="utf-8").splitlines():
        try:
            d = json.loads(line)
        except json.JSONDecodeError:
            continue
        if d.get("event") == "decision" and isinstance(d.get("response"), dict):
            out.append({"skill": d["response"].get("skill"), "args": d["response"].get("args") or {}})
    return out


def ik_failures(work_dir: Optional[Path]) -> int:
    f = Path(work_dir) / "ik_events.jsonl" if work_dir else None
    if not f or not f.exists():
        return 0
    n = 0
    for line in f.read_text(encoding="utf-8").splitlines():
        try:
            n += bool(json.loads(line).get("error"))
        except json.JSONDecodeError:
            pass
    return n


def _decision_ok(kind: str, decisions: List[dict], ctx: EvalContext) -> bool:
    obj = ctx.bindings.get("obj")
    if kind == "skill_on_obj":      # 模型的操作技能作用到了目标物体上（找对了东西）
        return any(d["skill"] in MANIP_SKILLS and d["args"].get("object") == obj for d in decisions)
    if kind == "place_in_dest":     # 模型选的放置点落在目标表面 / 容器的水平范围内（选对了地方）
        dest = ctx.bindings.get("dest")
        if dest is None:
            return False
        box = ctx.region("$dest")
        for d in decisions:
            if d["skill"] != "place":
                continue
            a = d["args"]
            # on：目标本身，或目标部位所属的物体（"放到货架上" 而目标是 货架.第 2 层）
            if a.get("on") and (a["on"] == dest or dest.startswith(a["on"] + ".")):
                return True
            # near：放到某个参照物旁边——参照物本身在目标表面上，就算选对了地方
            ref = a.get("near")
            if ref and (ref == dest or (ref in ctx.now.objects and box.lo[0] - 0.02 <= ctx.now.objects[ref].pos[0] <= box.hi[0] + 0.02
                                        and box.lo[1] - 0.02 <= ctx.now.objects[ref].pos[1] <= box.hi[1] + 0.02)):
                return True
            xyz = a.get("xyz")
            if xyz:
                # 技能坐标是机器人 base_link 系（x 向前），包围盒是世界系：按底盘位姿换算（2026-11-24 GS01 底盘朝 180°，
                # 不换算时模型放在层板上的点被判成“落点选错”）
                bx, by, yaw = ctx.now.robot.base
                c, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
                wx, wy = bx + c * xyz[0] - s_ * xyz[1], by + s_ * xyz[0] + c * xyz[1]
                if box.lo[0] - 0.02 <= wx <= box.hi[0] + 0.02 and box.lo[1] - 0.02 <= wy <= box.hi[1] + 0.02:
                    return True
        return False
    raise ValueError(f"未知的决策阶段 {kind}")


# ======================= 单回合 =======================
def diagnose_atom(states: List[WorldState], atom: str, bindings: Dict[str, Any], contract: AssetContract,
                  decisions: Optional[List[dict]] = None, ik_fail: int = 0, in_task: bool = False,
                  defs: Optional[dict] = None) -> dict:
    """在一段录像上拆 atom 的执行阶段。in_task：这是任务里的一个检查点，原子操作卡的时限不适用（从回合开始算会先超时）。"""
    defs = defs or stage_defs()
    spec = copy.deepcopy(atom_spec(atom))
    if in_task:
        spec["t_max"] = 1e9
    stages = stages_for(atom, defs)
    b = diag_bindings(atom, bindings, defs)
    b.setdefault("difficulty", {k: v[0] for k, v in (spec.get("difficulty") or {}).items()})
    judge = AtomJudge(spec, b, contract)
    ctx = judge.ctx
    reached: Dict[str, Optional[float]] = {}
    unobs = {st["id"] for st in stages if "decision" in st and decisions is None}
    have = {"gripper_pos": any(g.pos is not None for x in states for g in x.grippers.values()),
            "motion_started": any(x.robot.motion_started_t is not None for x in states)}
    unobs |= {st["id"] for st in stages if st.get("needs") and not have.get(st["needs"], True)}
    ever_reachable = False
    checked_decisions = False
    state_failed = set()
    for s in states:
        done = judge.step(s)
        if not ctx.settled:
            continue
        if not checked_decisions:         # 决策阶段：落稳后第一帧核对一次（落点要用目标表面的包围盒）
            checked_decisions = True
            for st in stages:
                if "decision" in st and decisions is not None and _decision_ok(st["decision"], decisions, ctx):
                    reached[st["id"]] = None          # 到过，但没有仿真时刻
        ever_reachable |= bool(ctx.now.reachable and any(k.startswith(f"{b.get('obj')}|") for k in ctx.now.reachable))
        prev_ok = True
        for st in stages:
            sid = st["id"]
            if sid in unobs or "decision" in st:
                prev_ok = prev_ok and (sid in reached or sid in unobs)
                continue
            if sid not in reached and prev_ok:
                if st.get("success"):
                    hit = judge.done and judge.success
                elif st.get("success_raw"):
                    hit = bool(eval_expr(spec["success"], ctx))
                elif st["expr"] == {"answered_any": {}}:
                    hit = any(k not in ("clarify", "refuse") for k in ctx.now.answers)
                else:
                    try:
                        hit = bool(eval_expr(st["expr"], ctx))
                    except KeyError:              # 录像里没有这个物体 / 部位：这一阶段不可观测
                        unobs.add(sid)
                        hit = False
                if hit:
                    reached[sid] = s.t
            prev_ok = sid in reached or sid in unobs
        for st in stages:
            if st.get("state_fail") and st["id"] not in state_failed:
                try:
                    if eval_expr(st["state_fail"], ctx):
                        state_failed.add(st["id"])
                except KeyError:
                    pass
        if done:
            break
    # 决策阶段的仿真旁证：拿错了东西、且后面的阶段一个都没到过 → 这一阶段没过
    for i, st in enumerate(stages):
        later = [x["id"] for x in stages[i + 1:] if "decision" not in x]
        if st["id"] in state_failed and not any(l in reached for l in later):
            reached.pop(st["id"], None)
            unobs.discard(st["id"])
    rows, first = [], None
    for st in stages:
        sid = st["id"]
        status = "unobservable" if sid in unobs else ("reached" if sid in reached else "not_reached")
        rows.append({"id": sid, "name_zh": st["name_zh"], "module": st["module"], "status": status,
                     "t": reached.get(sid)})
        if first is None and status == "not_reached":
            first = st
    module = None
    if first is not None:
        module = first["module"]
        um = first.get("unreachable_module")
        # 站位：回合里目标始终不在可达范围（适配层写了 reachable 时），或执行中出现过逆解解不出
        if um and ((states and any(x.reachable for x in states) and not ever_reachable) or ik_fail > 0):
            module = um
        if first.get("wrong_same_category_module") and _answered_wrong_same_category(ctx, spec, b):
            module = first["wrong_same_category_module"]
    return {"atom": atom, "bindings": {k: v for k, v in b.items() if k != "difficulty"}, "stages": rows,
            "first_failed_stage": first["id"] if first else None,
            "first_failed_stage_zh": first["name_zh"] if first else None,
            "module": module, "success": bool(judge.success), "end_reason": judge.end_reason, "ik_failures": ik_fail}


def _answered_wrong_same_category(ctx: EvalContext, spec: dict, b: dict) -> bool:
    """PER：交的 object_id 是同类别的另一个物体（指代落错了，不是没看见）。"""
    a = ctx.now.answers.get("object_id") if ctx.history else None
    obj = b.get("obj")
    if a is None or obj is None or a.value == obj:
        return False
    inst = ctx.contract.instances
    return obj in inst and a.value in inst and inst[obj].category == inst[a.value].category


def diagnose_run(run_dir: Path, contract: Optional[AssetContract] = None, work_dir: Optional[Path] = None,
                 spec_path: Optional[str] = None, bindings: Optional[dict] = None) -> dict:
    run_dir = local_path(run_dir)
    meta = json.loads((run_dir / "meta.json").read_text(encoding="utf-8")) if (run_dir / "meta.json").exists() else {}
    spec_path = spec_path or meta.get("spec")
    if not spec_path:
        raise ValueError(f"{run_dir}: meta.json 没有规格卡（回合没设 BMK_SPEC），给 --spec")
    spec_path = str(local_path(spec_path))   # 容器路径（/workspace/output/maxinsights_sim_self/…，旧的 /maxinsight_sim/…）换成本机路径
    bindings = bindings if bindings is not None else meta.get("bindings") or {}
    contract = contract or AssetContract.load(ROOT / "contracts/placeholder_geniesim.yaml")
    if meta.get("control_hz"):
        contract.control_hz = float(meta["control_hz"])
    states = [state_from_dict(json.loads(l)) for l in (run_dir / "states.jsonl").read_text(encoding="utf-8").splitlines()
              if l.strip()]
    if work_dir is None:   # out/runs_agent/<回合名>/<子目录> ↔ out/agent_work/<回合名>
        cand = run_dir.parent.parent.parent / "agent_work" / run_dir.parent.name
        work_dir = cand if cand.exists() else None
    decisions, ikf = load_decisions(work_dir), ik_failures(work_dir)
    spec = load_any_spec(spec_path)
    out = {"run": str(run_dir), "spec": spec["id"]}
    if is_composite(spec):
        j = CompositeJudge(spec, {**bindings, "difficulty": bindings.get("difficulty", {})}, contract)
        for s in states:
            if j.step(s):
                break
        r = j.result()
        out.update(success=r["success"], first_failed_step=r["first_failed_step"], task_end_reason=r["end_reason"])
        if r["success"] or not r["first_failed_step"]:
            return {**out, "module": None, "first_failed_stage": None}
        st = next(x for x in j.steps if x["id"] == r["first_failed_step"])
        if st["kind"] != "atom":
            # 不对应原子操作的检查点（如 GS01 的 oj_upright）：没有执行阶段可拆，单列，不硬塞进某个模块
            return {**out, "module": "未细分", "first_failed_stage": st["id"], "first_failed_stage_zh": st["id"],
                    "note": "表达式检查点，没有执行阶段可拆"}
        d = diagnose_atom(states, st["atoms"][0], j._step_bindings(st), contract, decisions, ikf, in_task=True)
        return {**out, **{k: v for k, v in d.items() if k != "success"}}
    d = diagnose_atom(states, spec["id"], bindings, contract, decisions, ikf)
    return {**out, **d}


# ======================= 汇总 =======================
def attribution_report(diags: List[dict]) -> dict:
    fails = [d for d in diags if not d.get("success") and d.get("module")]
    mods = Counter(d["module"] for d in fails)
    by_stage = defaultdict(Counter)
    for d in fails:
        by_stage[d.get("atom") or d["spec"]][d.get("first_failed_stage_zh") or d.get("first_failed_stage")] += 1
    n = len(fails)
    return {"episodes": len(diags), "failures": n,
            "modules": {m: {"n": k, "share": round(k / n, 3)} for m, k in mods.most_common()},
            "first_failed_stage": {a: dict(c.most_common()) for a, c in by_stage.items()},
            "runs": diags}


def main(argv=None):
    ap = argparse.ArgumentParser(description="诊断层 D1：执行阶段打点、首个失败阶段、失败归因分布")
    ap.add_argument("runs", nargs="+", help="回合目录（含 states.jsonl、meta.json）")
    ap.add_argument("--spec", help="规格卡（meta.json 里没有时）")
    ap.add_argument("--bindings", help="绑定 JSON（meta.json 里没有时）")
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    diags = []
    for r in a.runs:
        try:
            d = diagnose_run(Path(r), spec_path=a.spec, bindings=json.loads(a.bindings) if a.bindings else None)
        except (ValueError, FileNotFoundError) as e:
            print(f"跳过 {r}：{e}")
            continue
        diags.append(d)
        stg = " → ".join(f"{x['name_zh']}{'✓' if x['status'] == 'reached' else ('?' if x['status'] == 'unobservable' else '✗')}"
                         for x in d.get("stages", []))
        print(f"{Path(r).parent.name[:15]} {d['spec']}{'/' + d['first_failed_step'] if d.get('first_failed_step') else ''}"
              f" {'成功' if d.get('success') else '失败'}  {stg}  → {d.get('module') or '-'}"
              + (f"  （回合因 {d['task_end_reason']} 结束）" if str(d.get("task_end_reason", "")).startswith("violation") else ""))
    rep = attribution_report(diags)
    print(f"失败 {rep['failures']}/{rep['episodes']}；归因：" +
          "，".join(f"{m} {v['n']}（{v['share'] * 100:.0f}%）" for m, v in rep["modules"].items()))
    if a.out:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text(json.dumps(rep, ensure_ascii=False, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
