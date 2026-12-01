"""能力冒烟 BMK 核对工具。

  python3 tools/smoke/check.py offline                 离线：每张卡在静止场景（物体按 defs 摆放、夹爪张开）上跑判定，
                                                      作答类 case 按脚本里的 answer 技能在 t=2 s 提交答案；核对 expect
  python3 tools/smoke/check.py results <批跑输出目录>... 仿真：读每个回合 hook/*/result.json，按清单 expect 核对，打印表格
       [--json 汇总.json]
"""
from __future__ import annotations

import argparse
import json
import sys
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))


CASES = ("ref", "idle", "wrong")


def manifests():
    out = {}
    for c in CASES:
        for m in json.loads((ROOT / f"configs/smoke/manifest_{c}.json").read_text()):
            out.setdefault(m["task_id"], {})[c] = m
    return out


def verdict(res, exp):
    """按 expect 核对一条判定结果，返回问题列表（空 = 符合预期）。"""
    probs = []
    if res is None:
        return ["没有判定结果"]
    if bool(res.get("success")) != exp["success"]:
        probs.append(f"success={res.get('success')}，预期 {exp['success']}")
    tags = res.get("failure_tags") or []
    if exp.get("first_tag") and not exp["success"]:
        er = res.get("end_reason")
        if er != exp["first_tag"]:
            probs.append(f"结束原因 {er}，预期 {exp['first_tag']}")
    miss = [t for t in exp.get("tags", []) if t not in tags]
    if miss:
        probs.append(f"缺失败标签 {miss}（实际 {tags}）")
    extra = [t for t in exp.get("absent", []) if t in tags]
    if extra:
        probs.append(f"不该有的标签 {extra}")
    return probs


# ---------------------------------------------------------------- 离线
def static_states(bmk, answers, t_end, hz=20.0):
    from bmk.state import AABB, Answer, GripperState, ObjState, WorldState
    objs = {}
    for o in bmk["objects"]:
        sz = _size(o)
        x, y, z = o["pos"]
        if o["category"] != "table":
            z = 0.73 + sz[2] / 2 + 0.0005 if abs(z - 0.73) < 0.2 else z - 0.005
        c = (x, y, z) if o["category"] != "table" else (x, y, 0.365)
        objs[o["id"]] = ObjState(c, AABB.around(c, tuple(s / 2 for s in sz)), tuple(o.get("quat") or (1.0, 0.0, 0.0, 0.0)))
    n = int(t_end * hz) + 1
    for i in range(n):
        t = round(i / hz, 4)
        ans = {k: Answer(v, ta) for k, (v, ta) in answers.items() if t >= ta}
        yield WorldState(t=t, step=int(t * 30), objects=objs,
                         grippers={"left": GripperState(False), "right": GripperState(False)}, answers=ans)


def _size(o):
    import defs
    if o["category"] == "table":
        return (0.6, 1.0, 0.73)
    return tuple(defs.SIZES[o["asset"]]["size"])


def offline():
    import defs
    from bmk.composite import load_any_spec, make_judge
    from bmk.contract import AssetContract
    from bmk.stain import StainBindingError, infer_stain
    contract = AssetContract.load(ROOT / "contracts/smoke_g2op.yaml")
    rows, bad = [], 0
    for b in defs.all_bmks():
        if not b["objects"]:
            rows.append((b["id"], "-", "跳过（genie_sim 自带任务，离线没有场景）"))
            continue
        spec = load_any_spec(ROOT / f"specs/smoke/{b['id']}.yaml")
        try:   # 污渍场：钩子按卡推工具 / 台面（bmk/stain.py infer_stain），推不出来这里先报
            got, warns = infer_stain(spec, b["bindings"], contract)
            if got:
                rows.append((b["id"], "stain", f"OK 污渍场 工具 {got[0]} 台面 {got[1]}"))
            for w in warns:
                rows.append((b["id"], "stain", f"警告 {w}"))
        except StainBindingError as e:
            bad += 1
            rows.append((b["id"], "stain", f"!! {e}"))
        for case, c in b["cases"].items():
            ans = {}
            for s in c["script"]:
                if s["skill"] == "answer":
                    ans[s["args"]["key"]] = (s["args"]["value"], 2.0)
            moves = [s for s in c["script"] if s["skill"] not in ("answer", "wait", "done")]
            if moves:   # 有动作的 case 离线判不了（要仿真），只跑一遍静止场景确认不报错
                exp = {"success": False, "first_tag": None, "tags": [], "absent": []}
            else:
                exp = c["expect"]
            try:
                j = make_judge(spec, b["bindings"], contract)
                for s in static_states(b, ans, spec["t_max"] + spec.get("t_hold", 1) + 1):
                    if j.step(s):
                        break
                res = j.result()
                p = verdict(res, exp)
                note = "静止场景" if moves else "完整（作答类）"
                rows.append((b["id"], case, ("OK " if not p else "!! ") + note + ("" if not p else "：" + "；".join(p))
                             + f"  [{res.get('end_reason')} {res.get('failure_tags')}]"))
                bad += bool(p)
            except Exception as e:
                bad += 1
                rows.append((b["id"], case, f"!! 异常 {type(e).__name__}: {e}"))
                traceback.print_exc(limit=3)
    for r in rows:
        print(f"{r[0]:<11} {r[1]:<6} {r[2]}")
    print(f"\n{len(rows)} 条，{bad} 条不符合预期")
    return bad


# ---------------------------------------------------------------- 仿真结果
def results(dirs, out_json=None):
    man = manifests()
    by_task = {m["task"]: (tid, c) for tid, cs in man.items() for c, m in cs.items()}
    rows = []
    for d in sorted(map(Path, dirs), key=lambda p: p.name.split("_")[0] + p.name[-21:]):
        case = next((c for c in CASES if f"_{c}_" in d.name or d.name.endswith(f"_{c}")), None)
        for ep in sorted(p for p in d.iterdir() if p.is_dir() and (p / "start_epoch").exists()):
            tid = by_task.get(ep.name, (None,))[0]
            if tid is None or case is None:
                continue
            m = man[tid].get(case)
            rf = sorted(ep.glob("hook/*/result.json"))
            res = json.loads(rf[-1].read_text()) if rf else None
            r = res.get("result") if res else None
            probs = verdict(r, m["expect"]) if r else ["没有判定结果（看 sim.log / server.log）"]
            wall = None
            try:
                wall = int((ep / "end_epoch").read_text()) - int((ep / "start_epoch").read_text())
            except (OSError, ValueError):
                pass
            rows.append({"id": tid, "cap": m["capability"], "case": case, "ok": not probs, "problems": probs,
                         "success": r.get("success") if r else None, "end_reason": r.get("end_reason") if r else None,
                         "tags": r.get("failure_tags") if r else None, "progress": r.get("progress") if r else None,
                         "t_end": r.get("end_t") if r else None, "valid": res.get("valid") if res else None,
                         "wall_s": wall, "dir": str(ep), "errors": (res or {}).get("errors")})
    # 同一 (BMK, case) 跑了多轮时只留最后一轮有判定结果的（目录按 run 名里的轮次 / 时间排序，后面的覆盖前面的）
    latest = {}
    for x in rows:
        k = (x["id"], x["case"])
        if x["success"] is not None or k not in latest:
            latest[k] = x
    rows = sorted(latest.values(), key=lambda x: (x["id"], CASES.index(x["case"])))
    for x in rows:
        print(f"{x['id']:<11} {x['case']:<6} {'OK' if x['ok'] else '!!'}  success={x['success']} end={x['end_reason']} "
              f"tags={x['tags']} wall={x['wall_s']}s" + ("" if x["ok"] else "  ← " + "；".join(x["problems"])))
    print(f"\n{len(rows)} 回合，{sum(not x['ok'] for x in rows)} 个不符合预期")
    if out_json:
        Path(out_json).write_text(json.dumps(rows, ensure_ascii=False, indent=1))
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["offline", "results"])
    ap.add_argument("dirs", nargs="*")
    ap.add_argument("--json", default="")
    a = ap.parse_args()
    if a.mode == "offline":
        sys.exit(1 if offline() else 0)
    results(a.dirs, a.json or None)
