"""子任务隔离模式：起始快照库、扰动派生、误差累积（《商超具身 BMK 评测体系》M3 起始快照库、指标计算 02）。

链式模式完整跑一遍，统计 SR(第 i 步 | 前一步成功)；隔离模式从预存的第 i 步起始快照直接开跑，测这一步自身的能力。
  误差累积(i) = SR_隔离(i) − SR_链式(i | 前一步成功)
例：放稳隔离 80%、链式 50%，说明前面的动作把状态带偏了，训练数据要覆盖非理想的中间状态。

起始快照库（build_library）：
- 用参考解（脚本专家）跑一遍完整任务、开着存档（钩子每 1 s 存一份完整仿真状态），在每个检查点的起点取快照：
  第 i 步的起点 = 第 i−1 步达成之后的第一份存档（物体、机器人、关节、手里拿着的东西都在里面）。
- 每个起始快照派生扰动版本，避免模型背轨迹：本步要操作的物体（不在手里的）水平 ± 1–2 cm、绕竖直轴 ± 5°；
  手里没东西时机器人底座再偏 ± 2 cm / ± 3°（手里有东西时不动底座，否则手里的物体会和夹爪错开）。
- 库是一个 JSON：每条 {step, atom, bindings, t, snapshot（单份存档文件）, variant, perturb, expert_script（参考解剩下的技能）}。
  运行用 BMK_RESTORE=<snapshot>@<t>（tools/isolation_bench.sh）。

验收（设计文档）：恢复后状态误差 < 1 mm（result.json 的 restore.at_release）；专家从快照继续执行的成功率 ≥ 95%。

  python -m bmk.isolation build <参考解回合目录> <参考解.json> [--variants 3] [--out out/isolation/<任务>]
  python -m bmk.isolation report <隔离清单.jsonl> [--chain <任务回合判定记录或回合目录>...] [--out 报告.json]
"""
from __future__ import annotations

import argparse
import copy
import json
import math
import random
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Optional

from .composite import CompositeJudge, load_any_spec
from .contract import AssetContract
from .oracles import newcombe
from .scoring import wilson
from .spec import ROOT, local_path
from .state import state_from_dict

OBJ_XY_CM = (1.0, 2.0)        # 物体水平偏移 1–2 cm
OBJ_YAW_DEG = 5.0
BASE_XY_CM = 2.0
BASE_YAW_DEG = 3.0
RESTORE_TOL_MM = 1.0
EXPERT_MIN_SR = 0.95


# ======================= 四元数（w, x, y, z） =======================
def _qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return [w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2]


def _yaw_q(deg):
    h = math.radians(deg) / 2
    return [math.cos(h), 0.0, 0.0, math.sin(h)]


# ======================= 起点 =======================
def step_starts(run_dir: Path, spec_path: str, bindings: dict, contract: Optional[AssetContract] = None) -> List[dict]:
    """参考解回合里各必需检查点的起点：第 i 步起点 = 前一步达成时刻（第一步 = 回合开始）。"""
    run_dir = local_path(run_dir)
    contract = contract or AssetContract.load(ROOT / "contracts/placeholder_geniesim.yaml")
    meta = json.loads((run_dir / "meta.json").read_text(encoding="utf-8")) if (run_dir / "meta.json").exists() else {}
    if meta.get("control_hz"):
        contract.control_hz = float(meta["control_hz"])
    states = [state_from_dict(json.loads(l)) for l in (run_dir / "states.jsonl").read_text(encoding="utf-8").splitlines() if l.strip()]
    spec = load_any_spec(str(local_path(spec_path)))
    j = CompositeJudge(spec, {**bindings, "difficulty": bindings.get("difficulty", {})}, contract)
    for s in states:
        if j.step(s):
            break
    r = j.result()
    ach = {c["id"]: c["achieved_t"] for c in r["checkpoints"]}
    out, prev_t = [], 0.0
    for st in j.steps:
        if not st["required"]:
            continue
        out.append({"step": st["id"], "kind": st["kind"], "atom": st["atoms"][0] if st["atoms"] else None,
                    "bindings": {k: v for k, v in j._step_bindings(st).items() if k != "difficulty"} if st["kind"] == "atom" else None,
                    "start_t": prev_t, "achieved_t": ach.get(st["id"])})
        if st["kind"] == "atom" and ach.get(st["id"]) is not None:   # 表达式检查点（如 oj_upright）不推进起点
            prev_t = ach[st["id"]]
    return out


def _snapshots(run_dir: Path) -> List[dict]:
    f = next(iter(sorted(local_path(run_dir).glob("snapshots.jsonl"))), None)
    if f is None:
        raise FileNotFoundError(f"{run_dir} 没有 snapshots.jsonl（参考解回合要开着存档跑，BMK_SNAPSHOT 缺省 1 s）")
    return [json.loads(l) for l in f.read_text(encoding="utf-8").splitlines() if l.strip()]


MAX_TILT_DEG = 20.0


def _tilt_deg(quat, up_local) -> float:
    """物体上方向（物体系 up_local）与世界竖直的夹角。quat = (w, x, y, z)。"""
    w, x, y, z = quat
    ux, uy, uz = up_local
    # 旋转矩阵第三行 · up_local = 世界系上方向的 z 分量
    r20, r21, r22 = 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)
    c = (r20 * ux + r21 * uy + r22 * uz) / max(math.sqrt(ux * ux + uy * uy + uz * uz), 1e-9)
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def perturb_snapshot(snap: dict, targets: List[str], rng: random.Random, move_base: bool,
                     up_axes: Optional[Dict[str, tuple]] = None) -> (dict, dict):
    """派生扰动版本：targets 里不在手里、且立得住（倾斜 < 20°）的物体水平偏 1–2 cm、绕竖直轴转 ±5°；手空时底座偏 ±2 cm / ±3°。
    斜靠、横躺在别的东西上的物体不挪：2026-11-24 实测把斜靠 41° 的葡萄汁平移 1–2 cm，靠不住了，物理引擎把它推开 1 cm，
    恢复后状态和存档对不上（扰动出来的是物理上不成立的状态）。up_axes：物体 id → 物体系上方向（契约 parts.up.normal，缺省 +Z）。"""
    s = copy.deepcopy(snap)
    held = {h["obj"] for h in (s.get("held") or {}).values()}       # 存档格式：held = {手: {obj, offset}}
    rec = {"objects": {}, "base": None, "skipped_tilted": []}
    for oid in targets:
        o = s["objects"].get(oid)
        if o is None or oid in held:
            continue
        if _tilt_deg(o["quat"], (up_axes or {}).get(oid, (0.0, 0.0, 1.0))) > MAX_TILT_DEG:
            rec["skipped_tilted"].append(oid)
            continue
        r = rng.uniform(*OBJ_XY_CM) / 100
        a = rng.uniform(0, 2 * math.pi)
        dyaw = rng.uniform(-OBJ_YAW_DEG, OBJ_YAW_DEG)
        o["pos"] = [o["pos"][0] + r * math.cos(a), o["pos"][1] + r * math.sin(a), o["pos"][2]]
        o["quat"] = _qmul(_yaw_q(dyaw), o["quat"])
        o["lin_vel"], o["ang_vel"] = [0.0] * 3, [0.0] * 3
        rec["objects"][oid] = {"dx_cm": round(r * 100 * math.cos(a), 2), "dy_cm": round(r * 100 * math.sin(a), 2), "dyaw_deg": round(dyaw, 2)}
    rb = s.get("robot") or {}
    if move_base and not held and rb.get("base_pos") and rb.get("base_quat"):     # 存档格式：base_pos [x,y,z]、base_quat [w,x,y,z]
        dx, dy = (rng.uniform(-BASE_XY_CM, BASE_XY_CM) / 100 for _ in range(2))
        dyaw = rng.uniform(-BASE_YAW_DEG, BASE_YAW_DEG)
        rb["base_pos"] = [rb["base_pos"][0] + dx, rb["base_pos"][1] + dy] + list(rb["base_pos"][2:])
        rb["base_quat"] = _qmul(_yaw_q(dyaw), rb["base_quat"])
        rec["base"] = {"dx_cm": round(dx * 100, 2), "dy_cm": round(dy * 100, 2), "dyaw_deg": round(dyaw, 2)}
    return s, rec


def build_library(run_dir, ref: dict, out_dir: Path, variants: int = 3, seed: int = 0) -> dict:
    """参考解回合 → 起始快照库。ref：specs/diagnosis/reference/<任务>.json（要有 step_of：脚本每一步对应哪个检查点）。"""
    run_dir = local_path(run_dir)
    starts = step_starts(run_dir, ref["spec"], ref["bindings"])
    snaps = _snapshots(run_dir)
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    step_of = ref.get("step_of") or []
    contract = AssetContract.load(ROOT / "contracts/placeholder_geniesim.yaml")
    ups = {oid: tuple(contract.part_attr(oid, "up", "normal") or (0.0, 0.0, 1.0)) for oid in snaps[0]["objects"]} if snaps else {}
    rng = random.Random(seed)
    entries, skipped = [], []
    for k, st in enumerate(starts):
        if st["kind"] != "atom":
            continue
        if k == 0:
            skipped.append({"step": st["step"], "why": "第一步的起点就是回合开始，隔离模式与链式相同"})
            continue
        if starts[k - 1]["achieved_t"] is None and st["start_t"] == 0.0:
            skipped.append({"step": st["step"], "why": "参考解回合里前一步没达成，没有起点"})
            continue
        snap = next((s for s in snaps if s["t"] >= st["start_t"] - 1e-9), None)
        if snap is None:
            skipped.append({"step": st["step"], "why": f"{st['start_t']} s 之后没有存档"})
            continue
        targets = [v for v in st["bindings"].values() if isinstance(v, str) and v in snap["objects"]]
        script = [x for x, sid in zip(ref["script"], step_of) if sid is None or _order(sid, starts) >= k]
        for v in range(variants + 1):
            if v == 0:
                s, rec = copy.deepcopy(snap), None
            else:
                s, rec = perturb_snapshot(snap, targets, rng, move_base=True, up_axes=ups)
                if not rec["objects"] and not rec["base"]:
                    # 本步的物体都在手里、目标是固定件（如放上货架层），底座又因为手里有东西不能动：没有可扰动的，不出重复副本
                    skipped.append({"step": st["step"], "why": "没有可扰动的：本步物体在手里、目标是固定件，只保留原样快照"})
                    break
            f = out_dir / f"{st['step']}.v{v}.jsonl"
            f.write_text(json.dumps(s, ensure_ascii=False) + "\n", encoding="utf-8")
            entries.append({"task": ref["task"], "step": st["step"], "atom": st["atom"], "bindings": st["bindings"],
                            "t": snap["t"], "snapshot": str(f), "variant": v, "perturb": rec,
                            "held_at_start": {h: v["obj"] for h, v in (snap.get("held") or {}).items()}, "expert_script": script,
                            "source_run": str(run_dir)})
    lib = {"task": ref["task"], "source_run": str(run_dir), "entries": entries, "skipped": skipped}
    (out_dir / "library.json").write_text(json.dumps(lib, ensure_ascii=False, indent=2), encoding="utf-8")
    return lib


def _order(step_id: str, starts: List[dict]) -> int:
    return next((i for i, s in enumerate(starts) if s["step"] == step_id), 10 ** 6)


# ======================= 误差累积 =======================
def chain_conditional(task_records: List[dict]) -> Dict[str, dict]:
    """链式：任务回合里第 i 个必需检查点在“前一个必需检查点达成”的回合里的达成率。"""
    st: Dict[str, List[int]] = defaultdict(lambda: [0, 0])
    for r in task_records:
        cps = [c for c in r.get("checkpoints") or [] if c.get("required")]
        prev_ok = True
        for c in cps:
            ok = c.get("achieved_t") is not None
            if prev_ok:
                st[c["id"]][0] += 1
                st[c["id"]][1] += int(ok)
            prev_ok = ok
    return {k: {"n": n, "success": s, "sr": s / n if n else None} for k, (n, s) in st.items()}


def isolation_report(iso_rows: List[dict], chain_records: Optional[List[dict]] = None) -> dict:
    """iso_rows：{step, variant, success, valid, restore_err_mm, decider}；chain_records：任务回合的判定记录。"""
    by = defaultdict(list)
    for r in iso_rows:
        if r.get("valid", True):
            by[(r["step"], r.get("decider", "?"))].append(r)
    chain = chain_conditional(chain_records or [])
    steps = {}
    for (step, dec), rs in sorted(by.items()):
        k, n = sum(bool(r["success"]) for r in rs), len(rs)
        errs = [r["restore_err_mm"] for r in rs if r.get("restore_err_mm") is not None]
        e = {"decider": dec, "n": n, "success": k, "sr": round(k / n, 4), "ci95": [round(x, 4) for x in wilson(k, n)],
             "restore_err_mm_max": round(max(errs), 3) if errs else None,
             "restore_ok": (max(errs) < RESTORE_TOL_MM) if errs else None,
             "by_variant": {"原样": [bool(r["success"]) for r in rs if r.get("variant") == 0],
                            "扰动": [bool(r["success"]) for r in rs if r.get("variant", 0) > 0]}}
        if dec == "scripted":
            e["expert_ok"] = k / n >= EXPERT_MIN_SR          # 验收：专家从快照继续，成功率 ≥ 95%
        c = chain.get(step)
        if c and c["n"]:
            lo, hi = newcombe(k, n, c["success"], c["n"])
            e["chain"] = {"n": c["n"], "success": c["success"], "sr": round(c["sr"], 4)}
            e["error_accumulation"] = round(k / n - c["sr"], 4)
            e["error_accumulation_ci95"] = [round(lo, 4), round(hi, 4)]
        steps[f"{step}|{dec}"] = e
    return {"steps": steps, "restore_tol_mm": RESTORE_TOL_MM, "expert_min_sr": EXPERT_MIN_SR}


def load_iso_manifest(paths) -> List[dict]:
    rows = []
    for p in paths:
        for line in Path(p).read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            m = json.loads(line)
            f = local_path(m["run_dir"]) / "result.json"
            if not f.exists():
                rows.append({**m, "valid": False, "success": None})
                continue
            d = json.loads(f.read_text(encoding="utf-8"))
            r = d.get("result") if isinstance(d.get("result"), dict) else d
            rel = ((d.get("restore") or {}).get("at_release") or {})
            err = rel["obj_max_err_m"] * 1000 if rel.get("obj_max_err_m") is not None else None   # 钩子记的是米
            rows.append({**m, "valid": d.get("valid", True) is not False, "success": bool(r.get("success")),
                         "end_reason": r.get("end_reason"), "restore_err_mm": err, "restore": d.get("restore")})
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description="子任务隔离模式：起始快照库、误差累积")
    sub = ap.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("build")
    b.add_argument("run_dir")
    b.add_argument("reference")
    b.add_argument("--variants", type=int, default=3)
    b.add_argument("--seed", type=int, default=0)
    b.add_argument("--out")
    r = sub.add_parser("report")
    r.add_argument("manifests", nargs="+")
    r.add_argument("--chain", nargs="*", default=[], help="链式模式的任务回合（回合目录或判定记录 JSONL）")
    r.add_argument("--out")
    a = ap.parse_args(argv)
    if a.cmd == "build":
        ref = json.loads(Path(a.reference).read_text(encoding="utf-8"))
        out = Path(a.out or ROOT / "out" / "isolation" / ref["task"])
        lib = build_library(a.run_dir, ref, out, a.variants, a.seed)
        for e in lib["entries"]:
            print(f"  {e['step']:12s} v{e['variant']} t={e['t']:.1f}  手里 {e['held_at_start'] or '空'}  扰动 {e['perturb']}")
        for s in lib["skipped"]:
            print(f"  跳过 {s['step']}：{s['why']}")
        print(f"库：{out / 'library.json'}（{len(lib['entries'])} 份起始快照）")
        return
    rows = load_iso_manifest(a.manifests)
    from .capability import load_records
    chain = [x for x in load_records(a.chain) if x.get("level") == "task"] if a.chain else []
    rep = isolation_report(rows, chain)
    for k, e in rep["steps"].items():
        print(f"{k:24s} 隔离 {e['success']}/{e['n']} = {e['sr'] * 100:.0f}% [{e['ci95'][0] * 100:.0f}, {e['ci95'][1] * 100:.0f}]"
              + (f"  恢复误差 ≤ {e['restore_err_mm_max']} mm" if e["restore_err_mm_max"] is not None else "")
              + (f"  专家验收 {'通过' if e['expert_ok'] else '不通过'}" if "expert_ok" in e else "")
              + (f"  链式 {e['chain']['success']}/{e['chain']['n']}，误差累积 {e['error_accumulation'] * 100:+.0f}"
                 f" [{e['error_accumulation_ci95'][0] * 100:+.0f}, {e['error_accumulation_ci95'][1] * 100:+.0f}]" if "chain" in e else ""))
    if a.out:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text(json.dumps(rep, ensure_ascii=False, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
