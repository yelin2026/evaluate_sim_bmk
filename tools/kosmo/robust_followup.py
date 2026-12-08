"""扰动集 + corner case 难例集（12-08 用户：评测时默认都测）：链式批跑完后由 tools/kosmo/diag_followup.sh 自动规划、起批、汇总。

扰动集（每个维度单独一组回合，只改一样东西，和同布局的链式回合比成功率掉了多少）：
  instr    指令改写：同义改写 / 口语化 / 中文三种说法轮换（tools/kosmo/robust_instr.py 离线生成并缓存），判定不变
  distract 干扰物：目标物体两侧各放一个别的商品（取自本批评测包里别的任务的物体资产），不挡判定区
  pose     位姿扰动：目标物体水平移 3–5 cm、绕竖直轴转 5–15°（正负随机）；机器人开局平移 ±5 cm、转 ±5°
  light    光照扰动：所有场景灯强度 ×0.4（暖光 3000 K）或 ×1.8（冷光 6500 K），两档轮换
  隔离起点扰动在 diag_followup.py（隔离回合的“扰动”变体，bmk/isolation.py perturb_snapshot），结果在 isolation.json
难例集（corner case，按任务类别自动生成）：
  similar     相似物紧挨着：复制一个和目标一模一样的物体放在旁边 9 cm（考指代和抓对对象）
  occluded    目标被遮挡：在机器人和目标之间 12 cm 处立一个纸盒（11 × 16 × 22 cm）
  deep        目标在更里面：目标往远离机器人的方向推 6 cm（货架深处 / 台面里侧，够取更难）
  facing_away 背对开局：机器人原地转 180° 开局（要先找到目标）
  narrow      窄通道：导航路线中点两侧各放一个固定纸箱，只留 0.95 m 宽的通道（机器人宽约 0.64 m）
物理上做不了的组合不跑，plan 里写原因：液体 / 布料任务不挪物体（粒子和布料网格不跟着刚体走）；铰接家具（冰箱、抽屉）不挪、
旁边不放干扰物（没有稳定放置面）；导航任务没有可抓的目标，不做 similar / occluded / deep。

  python3 robust_followup.py plan <链式 run 输出目录> --code <代码根> --manifest <清单,…> --out <目录> [--dims …] [--corners …]
      → <目录>/episodes.txt + 每回合 <tag>.bind.json / .env.json（BMK_ROBUST、BMK_ROBOT_START）/ .instr.txt，<目录>/robust_plan.json
  python3 robust_followup.py aggregate <报告数据目录> --plan <robust_plan.json> <扰动批次目录>...
      → <报告数据目录>/robustness.json（五层报告读，tools/kosmo/a2a_report/robust_report.py）
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import random
import re
import sys
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
CODE = HERE.parents[1]
sys.path.insert(0, str(HERE))
from diag_followup import UNRESTORABLE, episode_info, hook_dir, load_card, load_manifest, preds  # noqa: E402

DIMS = {"instr": "指令改写", "distract": "干扰物", "pose": "位姿扰动", "light": "光照扰动"}
DIM_HOW = {"instr": "同义改写 / 口语化 / 中文三种说法轮换，判定不变",
           "distract": "目标两侧各放一个别的商品（本批评测包里的物体资产）",
           "pose": "目标物体移 3–5 cm、转 5–15°；机器人开局移 ±5 cm、转 ±5°",
           "light": "场景灯强度 ×0.4 暖光 3000 K / ×1.8 冷光 6500 K 轮换"}
CORNERS = {"similar": "相似物紧挨着", "occluded": "目标被遮挡", "deep": "目标在更里面", "facing_away": "背对开局", "narrow": "窄通道"}
CORNER_HOW = {"similar": "复制一个和目标一样的物体放在旁边 9 cm，考指代和抓对对象",
              "occluded": "机器人和目标之间 12 cm 处立一个纸盒（11 × 16 × 22 cm）",
              "deep": "目标往远离机器人的方向推 6 cm（货架深处 / 台面里侧）",
              "facing_away": "机器人原地转 180° 开局，要先找到目标",
              "narrow": "导航路线中点两侧各放一个固定纸箱，只留 0.95 m 宽的通道"}
DEFAULT_DIMS = " ".join(DIMS)
DEFAULT_CORNERS = " ".join(CORNERS)
TARGET_KEYS = ("d1", "obj", "tool", "mark", "art")
SMALL = ("Cola", "Sprite", "Orange", "Apple", "Sponge", "BlockS", "MedBottle", "CanB", "CanC", "TwistBottle", "JamJar", "Cola_3", "Pen")
LIGHTS = [{"scale": 0.4, "temp_k": 3000}, {"scale": 1.8, "temp_k": 6500}]


def _rng(*parts) -> random.Random:
    return random.Random(int(hashlib.sha256("|".join(map(str, parts)).encode()).hexdigest()[:12], 16))


def task_kind(card: dict, b: dict) -> str:
    """nav / art / fluid / cloth / grasp（有可抓目标的一般操作）。"""
    p = preds([s.get("expr") for s in card.get("steps") or []] + [card.get("goal")])
    if p & {"fluid_ge", "fluid_le"}:
        return "fluid"
    if p & {"coverage_le", "coverage_ge"}:
        return "cloth"
    if isinstance(b.get("art"), str):
        return "art"
    if isinstance(b.get("mark"), str) and not any(isinstance(b.get(k), str) for k in ("d1", "obj", "tool")):
        return "nav"
    return "grasp"


def target_of(b: dict):
    return next((b[k] for k in TARGET_KEYS if isinstance(b.get(k), str)), None)


def goal_xy(b: dict):
    g = b.get("geo") or {}
    if g.get("goal_stance"):
        return float(g["goal_stance"][0]), float(g["goal_stance"][1])
    for k in ("goal_poly", "goal_polygon"):
        poly = g.get(k)
        if poly and isinstance(poly[0], (list, tuple)) and isinstance(poly[0][0], (int, float)):
            return sum(p[0] for p in poly) / len(poly), sum(p[1] for p in poly) / len(poly)
    return None


def instr_variants(code: Path, cache: str, task_id: str, original: str) -> list:
    """离线生成的指令改写（robust_instr.py）；查不到时用模板兜底（保证扰动集总能跑，报告里注明来源）。"""
    for f in filter(None, [cache, str(code / "configs/robust/instr_variants.json")]):
        p = Path(f)
        if p.is_file():
            v = (json.load(open(p, encoding="utf-8")).get(task_id) or {}).get("variants")
            if v:
                return [(x, "llm") for x in v]
    s = original.strip().rstrip(".")
    return [(f"Could you {s[0].lower()}{s[1:]}, please?", "template"), (f"Task: {s}. Do it now.", "template")]


def plan(chain: Path, code: Path, manifest: str, out: Path, dims: str = DEFAULT_DIMS, corners: str = DEFAULT_CORNERS,
         layouts: int = 2, corner_layouts: int = 1, instr_cache: str = "") -> dict:
    man = load_manifest(code, manifest)
    by_task = {m["task"]: m for m in man}
    ran = defaultdict(list)
    for ep in sorted(chain.iterdir()):
        if ep.is_dir() and ep.name in by_task:
            info = episode_info(ep)
            if info and info["valid"]:
                ran[Path(by_task[ep.name]["spec"]).stem].append(ep.name)
    pool = {}
    for m in man:
        for o in m.get("objects") or []:
            if o.get("name") in SMALL and o.get("usd"):
                pool.setdefault(o["name"], o["usd"])
    out.mkdir(parents=True, exist_ok=True)
    lines, mp = [], {}
    skipped = defaultdict(dict)
    dl = [d for d in dims.split() if d in DIMS]
    cl = [c for c in corners.split() if c in CORNERS]
    for sp, ts in sorted(ran.items()):
        ts = sorted(set(ts))
        m0 = by_task[ts[0]]
        try:
            card = load_card(code, m0["spec"])
        except Exception as ex:
            for d in dl + cl:
                skipped[d][sp] = f"判定卡读不出来：{ex!r}"[:160]
            continue
        b0 = m0.get("bindings") or {}
        kind = task_kind(card, b0)
        tgt = target_of(b0)
        mine = {v for v in b0.values() if isinstance(v, str)}
        cands = [n for n in pool if n not in mine]

        def emit(dim, case, t, k, cfg, start=None, instr=None, note=None):
            m = by_task[t]
            tag = f"{t}__ROB_{dim if dim != 'corner' else 'cc-' + case}_r{k}"
            gf, sc = m.get("gripper_force") or 4, m.get("stepout_scale") or 2
            lines.append(f"{tag} {m['spec']} {gf} {sc}")
            (out / f"{tag}.bind.json").write_text(json.dumps(m["bindings"], ensure_ascii=False), encoding="utf-8")
            env = dict(m.get("hook_env") or {})
            if cfg:
                env["BMK_ROBUST"] = json.dumps({"dim": dim, "case": case, **cfg}, ensure_ascii=False)
            if start:
                env["BMK_ROBOT_START"] = start
            if env:
                (out / f"{tag}.env.json").write_text(json.dumps(env, ensure_ascii=False), encoding="utf-8")
            if instr:
                (out / f"{tag}.instr.txt").write_text(instr, encoding="utf-8")
            mp[tag] = {"spec": sp, "task": t, "layout": m.get("layout"), "dim": dim, "case": case, "note": note}

        def start_of(t, dx=0.0, dy=0.0, dyaw=0.0):
            r = by_task[t].get("robot")
            if not r or len(r) < 3:
                return None
            return f"{r[0] + dx:.4f},{r[1] + dy:.4f},{r[2] + dyaw:.2f}"

        chosen = ts[:layouts]
        for d in dl:
            why = None
            if d == "distract" and (kind in ("art",) or not tgt):
                why = "铰接家具旁没有稳定的放置面，不放干扰物" if kind == "art" else "没有目标物体"
            if d == "distract" and not cands:
                why = "本批评测包里没有可用作干扰物的小商品资产"
            if why:
                skipped[d][sp] = why
                continue
            for k, t in enumerate(chosen):
                rng = _rng(sp, d, t, k)
                if d == "instr":
                    vs = instr_variants(code, instr_cache, by_task[t].get("task_id") or sp, by_task[t].get("instruction") or "")
                    text, src = vs[k % len(vs)]
                    emit(d, None, t, k, None, instr=text, note=f"指令（{'大模型改写' if src == 'llm' else '模板'}）：{text}")
                elif d == "distract":
                    picks = rng.sample(cands, min(2, len(cands)))
                    sp_items = [{"id": f"d{i}", "usd": pool[n], "near": tgt, "rel": [rng.uniform(-0.03, 0.05), s * rng.uniform(0.13, 0.17)],
                                 "yaw_deg": rng.uniform(0, 360)} for i, (n, s) in enumerate(zip(picks, (1, -1)))]
                    emit(d, None, t, k, {"spawn": sp_items}, note="干扰物：" + "、".join(picks))
                elif d == "pose":
                    cfg = {}
                    if kind == "grasp" and tgt:
                        r, a = rng.uniform(0.03, 0.05), rng.uniform(0, 2 * math.pi)
                        cfg["obj_jitter"] = [{"obj": tgt, "xy": [round(r * math.cos(a), 4), round(r * math.sin(a), 4)],
                                              "dyaw_deg": round(rng.choice((-1, 1)) * rng.uniform(5, 15), 1)}]
                    st = start_of(t, rng.uniform(-0.05, 0.05), rng.uniform(-0.05, 0.05), rng.uniform(-5, 5))
                    note = ("目标物体和机器人开局都扰动" if cfg else
                            "只扰动机器人开局（" + {"fluid": "液体任务挪容器时液体不跟着走", "cloth": "布料不能当刚体挪",
                                              "art": "铰接家具不挪", "nav": "导航任务没有可抓目标"}.get(kind, "没有目标物体") + "）")
                    emit(d, None, t, k, cfg or {"note": "robot_only"}, start=st, note=note)
                elif d == "light":
                    L = LIGHTS[k % len(LIGHTS)]
                    emit(d, None, t, k, {"light": L}, note=f"灯光 ×{L['scale']}，{L['temp_k']} K")
        cchosen = ts[:corner_layouts]
        for c in cl:
            why = None
            if c in ("similar", "occluded", "deep") and kind in ("nav", "art"):
                why = "导航任务没有可抓目标" if kind == "nav" else "铰接家具任务没有可抓目标"
            elif c == "deep" and kind in ("fluid", "cloth"):
                why = "液体 / 布料任务不能挪物体"
            elif c == "similar" and kind == "cloth":
                why = "布料不能复制成刚体"
            elif c == "narrow" and kind != "nav":
                why = "只对导航任务"
            elif c in ("similar", "occluded", "deep") and not tgt:
                why = "没有目标物体"
            if why:
                skipped["cc-" + c][sp] = why
                continue
            for k, t in enumerate(cchosen):
                if c == "similar":
                    emit("corner", c, t, k, {"spawn": [{"id": "twin", "copy": tgt, "near": tgt, "rel": [0.0, 0.09], "yaw_deg": 20}]},
                         note=f"复制一个 {tgt} 放在旁边")
                elif c == "occluded":
                    emit("corner", c, t, k, {"spawn": [{"id": "occ", "box": [0.055, 0.08, 0.11], "near": tgt, "rel": [-0.12, 0.0]}]},
                         note="机器人和目标之间立纸盒")
                elif c == "deep":
                    emit("corner", c, t, k, {"obj_jitter": [{"obj": tgt, "rel": [0.06, 0.0]}]}, note="目标往里推 6 cm")
                elif c == "facing_away":
                    emit("corner", c, t, k, {"note": "facing_away"}, start=start_of(t, dyaw=180.0), note="机器人原地转 180° 开局")
                elif c == "narrow":
                    r, g = by_task[t].get("robot"), goal_xy(by_task[t].get("bindings") or {})
                    if not r or not g:
                        skipped["cc-" + c][sp] = "清单里没有目标位置，算不出路线"
                        break
                    mx, my = (r[0] + g[0]) / 2, (r[1] + g[1]) / 2
                    ux, uy = g[0] - r[0], g[1] - r[1]
                    n = math.hypot(ux, uy) or 1.0
                    vx, vy = -uy / n, ux / n
                    off = 0.475 + 0.3
                    boxes = [{"id": f"wall{i}", "box": [0.3, 0.3, 0.5], "xy": [round(mx + s * off * vx, 3), round(my + s * off * vy, 3)],
                              "kinematic": True, "yaw_deg": math.degrees(math.atan2(uy, ux))} for i, s in enumerate((1, -1))]
                    emit("corner", c, t, k, {"spawn": boxes}, note="路线中点两侧放纸箱，留 0.95 m 通道")
    (out / "episodes.txt").write_text("\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")
    res = {"chain": str(chain), "map": mp, "skipped": {k: dict(v) for k, v in skipped.items()}, "episodes": len(lines),
           "dims": dl, "corners": cl, "layouts": layouts, "corner_layouts": corner_layouts,
           "dim_zh": DIMS, "dim_how": DIM_HOW, "corner_zh": CORNERS, "corner_how": CORNER_HOW}
    (out / "robust_plan.json").write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    return res


# ---------------------------------------------------------------- 汇总
def _wilson(k, n, z=1.96):
    if not n:
        return [0.0, 1.0]
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return [round(max(0.0, c - h), 4), round(min(1.0, c + h), 4)]


def _newcombe(k1, n1, k0, n0):
    """两比例差 p1 − p0 的 Newcombe（Wilson 混合）95% 区间。"""
    if not n1 or not n0:
        return None
    l1, u1 = _wilson(k1, n1)
    l0, u0 = _wilson(k0, n0)
    p1, p0 = k1 / n1, k0 / n0
    d = p1 - p0
    return [round(d - math.sqrt((p1 - l1) ** 2 + (u0 - p0) ** 2), 4), round(d + math.sqrt((u1 - p1) ** 2 + (p0 - l0) ** 2), 4)]


def _cmp(k1, n1, k0, n0) -> dict:
    ci = _newcombe(k1, n1, k0, n0)
    verdict = "—"
    if ci:
        verdict = "明显下降" if ci[1] < 0 else ("明显上升" if ci[0] > 0 else "没看出差别")
    return {"k": k1, "n": n1, "sr": round(k1 / n1, 4) if n1 else None, "ci95": _wilson(k1, n1),
            "base_k": k0, "base_n": n0, "base_sr": round(k0 / n0, 4) if n0 else None,
            "diff": round(k1 / n1 - k0 / n0, 4) if n1 and n0 else None, "diff_ci95": ci, "verdict": verdict}


def chain_by_layout(episodes_jsonl: Path) -> dict:
    """链式回合按 (判定卡, 布局) 的成功列表。"""
    out = defaultdict(list)
    if episodes_jsonl.exists():
        for line in open(episodes_jsonl, encoding="utf-8"):
            if line.strip():
                e = json.loads(line)
                if e.get("valid"):
                    out[(e.get("spec"), e.get("layout"))].append(bool(e.get("success")))
    return out


def aggregate(data: Path, plan_f: Path, runs: list) -> dict:
    P = json.load(open(plan_f, encoding="utf-8"))
    mp = P.get("map") or {}
    chain = chain_by_layout(data / "episodes.jsonl")
    eps, invalid = [], []
    for run in runs:
        for ep in sorted(Path(run).iterdir()) if Path(run).is_dir() else []:
            meta = mp.get(ep.name)
            if not meta or not ep.is_dir():
                continue
            hd = hook_dir(ep)
            if hd is None:
                invalid.append({"episode": ep.name, "why": "没有判定结果（仿真没起来或被截断）"})
                continue
            d = json.load(open(hd / "result.json"))
            r = d.get("result") if isinstance(d.get("result"), dict) else {}
            rb = d.get("robust") or {}
            cfg_needed = meta["dim"] != "instr" and not (meta["dim"] == "corner" and meta["case"] == "facing_away")
            if d.get("valid", True) is False or (cfg_needed and rb and not rb.get("ok", True)):
                invalid.append({"episode": ep.name, "why": "扰动没加上：" + "；".join(rb.get("errors") or []) if rb.get("errors") else "判定无效"})
                continue
            eps.append({**meta, "episode": ep.name, "success": bool(r.get("success")), "end_reason": r.get("end_reason"),
                        "applied": rb.get("applied"), "fell": rb.get("fell")})

    def group(key_of):
        G = defaultdict(lambda: defaultdict(list))
        for e in eps:
            k = key_of(e)
            if k:
                G[k][e["spec"]].append(e)
        res = {}
        for g, by_spec in G.items():
            tasks, K, N, K0, N0 = {}, 0, 0, 0, 0
            for sp, es in sorted(by_spec.items()):
                lays = sorted({e["layout"] for e in es})
                base = [x for L in lays for x in chain.get((sp, L), [])]
                k, n, k0, n0 = sum(e["success"] for e in es), len(es), sum(base), len(base)
                tasks[sp] = {**_cmp(k, n, k0, n0), "layouts": lays,
                             "episodes": [{x: e.get(x) for x in ("episode", "layout", "success", "end_reason", "note", "fell")} for e in es]}
                K, N, K0, N0 = K + k, N + n, K0 + k0, N0 + n0
            res[g] = {"pooled": _cmp(K, N, K0, N0), "tasks": tasks}
        return res

    dims = group(lambda e: e["dim"] if e["dim"] != "corner" else None)
    corner = group(lambda e: e["case"] if e["dim"] == "corner" else None)
    sk = P.get("skipped") or {}
    out = {"dims": {d: {**dims.get(d, {"pooled": None, "tasks": {}}), "zh": DIMS[d], "how": DIM_HOW[d], "skipped": sk.get(d, {})}
                    for d in P.get("dims") or []},
           "corner": {c: {**corner.get(c, {"pooled": None, "tasks": {}}), "zh": CORNERS[c], "how": CORNER_HOW[c], "skipped": sk.get("cc-" + c, {})}
                      for c in P.get("corners") or []},
           "invalid": invalid, "runs": [Path(r).name for r in runs], "n_episodes": len(eps),
           "baseline": "同一任务、同一批布局的链式回合（本报告 Task 层）",
           "note": "每个维度只改一样东西；成功率差的 95% 区间用 Newcombe 法，区间整体在 0 以下才判“明显下降”"}
    (data / "robustness.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("plan")
    p.add_argument("chain")
    p.add_argument("--code", default=str(CODE))
    p.add_argument("--manifest", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--dims", default=DEFAULT_DIMS)
    p.add_argument("--corners", default=DEFAULT_CORNERS)
    p.add_argument("--layouts", type=int, default=2)
    p.add_argument("--corner-layouts", type=int, default=1)
    p.add_argument("--instr-cache", default="")
    q = sub.add_parser("aggregate")
    q.add_argument("data")
    q.add_argument("runs", nargs="*")
    q.add_argument("--plan", required=True)
    a = ap.parse_args(argv)
    if a.cmd == "plan":
        r = plan(Path(a.chain), Path(a.code), a.manifest, Path(a.out), a.dims, a.corners, a.layouts, a.corner_layouts, a.instr_cache)
        cnt = defaultdict(int)
        for v in r["map"].values():
            cnt[v["dim"] if v["dim"] != "corner" else "cc-" + v["case"]] += 1
        print(json.dumps({"episodes": r["episodes"], "by_group": dict(cnt)}, ensure_ascii=False))
    else:
        r = aggregate(Path(a.data), Path(a.plan), a.runs)
        print(json.dumps({"episodes": r["n_episodes"], "invalid": len(r["invalid"])}, ensure_ascii=False))


if __name__ == "__main__":
    main()
