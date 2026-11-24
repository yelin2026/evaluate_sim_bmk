"""扰动测试：执行过程中环境变了（《商超具身 BMK 评测体系》指标计算 09）。

泛化轴只改开局条件；扰动测试在回合中途某个条件成立时触发一个事件，看被测系统能否察觉并恢复。
  扰动恢复率 = SR(扰动回合) ÷ SR(同条件无扰动回合)；另记恢复用时（事件触发 → 判成功）。
扰动回合和无扰动回合用同一场景、同一种子成对，只差这一个事件。

事件写在 BMK_PERTURB（JSON，可以是一个或一组）：
    {"name": "customer_takes_target",            # 事件名
     "when": {"gripper_near": {"obj": "$oj", "cm": 15}},   # 触发条件（规格卡参数命名空间）；连续成立 delay_s 秒后触发，只触发一次
     "delay_s": 0.0,
     "action": {"remove": "$oj"}}                # 顾客拿走：把物体挪出场景并一直按住（每个物理步写回停放位姿）
    {"action": {"move": "$gj", "offset": [0.05, 0, 0], "yaw_deg": 0}}   # 商品被临时挪位：瞬移一次（世界系偏移，米）
机器人被推一下、物体被碰一下：用施力测试 BMK_PROBES（bmk/probes.py），不在这里。
关门（{"joint": ..., "deg": ...}）还没实现：GS01 场景没有门，没法验证，先不写。

和仿真器无关：PerturbRunner.step(state) 按判定帧推进，返回要执行的动作；适配层（bmk/adapters/geniesim_perturb.py）执行并
把结果写进 report（触发时刻、动作、物体、执行是否成功），钩子写进 result.json 的 perturb。

  python -m bmk.perturb <清单.jsonl>... [--out 报告.json]
清单每行 {run_dir, perturb: 事件名或 null（无扰动对照）, pair: 成对的组名}；按 pair 分组算恢复率。
"""
from __future__ import annotations

import argparse
import json
import math
import os
from collections import defaultdict
from pathlib import Path
from typing import Any, Dict, List, Optional

from .predicates import EvalContext, eval_expr
from .scoring import wilson
from .spec import local_path

ACTIONS = ("remove", "move")


class PerturbEvent:
    def __init__(self, d: dict, ctx: EvalContext):
        self.name = d.get("name") or next(iter(d["action"]))
        self.when = d.get("when") or {"all": []}
        self.delay = float(d.get("delay_s", 0.0))
        act = dict(d["action"])
        kind = next((k for k in ACTIONS if k in act), None)
        if kind is None:
            raise ValueError(f"扰动 {self.name}：action 只支持 {ACTIONS}，收到 {act}")
        self.kind = kind
        self.obj = ctx.obj(act[kind])
        self.offset = [float(x) for x in act.get("offset", [0, 0, 0])]
        self.yaw_deg = float(act.get("yaw_deg", 0.0))
        self.since: Optional[float] = None
        self.fired_t: Optional[float] = None


class PerturbRunner:
    def __init__(self, events: List[dict], bindings: Dict[str, Any], contract):
        self.ctx = EvalContext(bindings=bindings, contract=contract)
        self.events = [PerturbEvent(e, self.ctx) for e in events]
        self.report: Dict[str, Any] = {"events": [{"name": e.name, "kind": e.kind, "obj": e.obj, "fired_t": None}
                                                  for e in self.events]}

    @classmethod
    def from_env(cls, bindings: Dict[str, Any], contract, env_var: str = "BMK_PERTURB") -> Optional["PerturbRunner"]:
        raw = os.environ.get(env_var)
        if not raw:
            return None
        d = json.loads(raw)
        return cls(d if isinstance(d, list) else [d], bindings, contract)

    def step(self, s) -> List[dict]:
        """喂一帧判定状态；返回这一帧要执行的动作 [{name, kind, obj, offset, yaw_deg}]（每个事件只触发一次）。"""
        self.ctx.push(s)
        if not self.ctx.settled:
            return []
        out = []
        for i, e in enumerate(self.events):
            if e.fired_t is not None:
                continue
            try:
                ok = bool(eval_expr(e.when, self.ctx))
            except KeyError:
                ok = False
            if not ok:
                e.since = None
                continue
            e.since = s.t if e.since is None else e.since
            if s.t - e.since >= e.delay - 1e-9:
                e.fired_t = s.t
                self.report["events"][i]["fired_t"] = round(s.t, 3)
                out.append({"name": e.name, "kind": e.kind, "obj": e.obj, "offset": e.offset, "yaw_deg": e.yaw_deg, "i": i})
        return out


# ======================= 分析 =======================
def ratio_ci(k1: int, n1: int, k0: int, n0: int, z: float = 1.96):
    """两个比例之比 p1/p0 的 95% 区间（Katz 对数法；有 0 时各加 0.5）。"""
    if n1 == 0 or n0 == 0:
        return None
    a, b = (k1, k0) if k1 and k0 else (k1 + 0.5, k0 + 0.5)
    n1a, n0a = (n1, n0) if k1 and k0 else (n1 + 0.5, n0 + 0.5)
    r = (a / n1a) / (b / n0a)
    se = math.sqrt(max(1 / a - 1 / n1a + 1 / b - 1 / n0a, 0.0))
    return (r * math.exp(-z * se), r * math.exp(z * se))


def recovery_report(rows: List[dict]) -> dict:
    """rows：{pair, perturb（事件名或 None）, success, valid, fired_t, end_t}。"""
    by = defaultdict(lambda: {"ctl": [], "pert": defaultdict(list)})
    for r in rows:
        if not r.get("valid", True):
            continue
        g = by[r.get("pair") or "default"]
        (g["pert"][r["perturb"]] if r.get("perturb") else g["ctl"]).append(r)
    out = {}
    for pair, g in by.items():
        k0, n0 = sum(bool(x["success"]) for x in g["ctl"]), len(g["ctl"])
        for name, rs in g["pert"].items():
            k1, n1 = sum(bool(x["success"]) for x in rs), len(rs)
            fired = [x for x in rs if x.get("fired_t") is not None]
            rec_t = [x["end_t"] - x["fired_t"] for x in rs if x["success"] and x.get("fired_t") is not None and x.get("end_t") is not None]
            e = {"pair": pair, "event": name, "perturbed": {"n": n1, "success": k1, "sr": round(k1 / n1, 4) if n1 else None,
                                                             "ci95": [round(v, 4) for v in wilson(k1, n1)]},
                 "control": {"n": n0, "success": k0, "sr": round(k0 / n0, 4) if n0 else None},
                 "fired": f"{len(fired)}/{n1}",
                 "recovery_time_s_mean": round(sum(rec_t) / len(rec_t), 2) if rec_t else None}
            if n0 and k0:
                e["recovery_rate"] = round((k1 / n1) / (k0 / n0), 4)
                ci = ratio_ci(k1, n1, k0, n0)
                e["recovery_rate_ci95"] = [round(ci[0], 4), round(ci[1], 4)] if ci else None
            else:
                e["recovery_rate"] = None
                e["note"] = "对照组没有成功回合，恢复率无定义：先让无扰动条件下能做成"
            if len(fired) < n1:
                e["warning"] = f"{n1 - len(fired)} 个扰动回合事件没触发（触发条件没成立），这些回合等于无扰动"
            out[f"{pair}|{name}"] = e
    return {"events": out}


def load_manifest(paths) -> List[dict]:
    rows = []
    for p in paths:
        for line in Path(p).read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            m = json.loads(line)
            f = local_path(m["run_dir"]) / "result.json"
            if not f.exists():
                rows.append({**m, "valid": False})
                continue
            d = json.loads(f.read_text(encoding="utf-8"))
            r = d.get("result") if isinstance(d.get("result"), dict) else d
            ev = ((d.get("perturb") or {}).get("events") or [{}])
            rows.append({**m, "valid": d.get("valid", True) is not False, "success": bool(r.get("success")),
                         "end_t": r.get("end_t"), "fired_t": ev[0].get("fired_t") if ev else None,
                         "applied": ev[0].get("applied") if ev else None})
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description="扰动测试：恢复率 = SR(扰动) ÷ SR(同条件无扰动)、恢复用时")
    ap.add_argument("manifests", nargs="+")
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    rep = recovery_report(load_manifest(a.manifests))
    for k, e in rep["events"].items():
        rr = f"恢复率 {e['recovery_rate']:.2f} {e.get('recovery_rate_ci95')}" if e["recovery_rate"] is not None else e.get("note", "")
        print(f"{k}: 扰动 {e['perturbed']['success']}/{e['perturbed']['n']}，对照 {e['control']['success']}/{e['control']['n']}，"
              f"触发 {e['fired']}，{rr}" + (f"，恢复用时 {e['recovery_time_s_mean']} s" if e["recovery_time_s_mean"] else "")
              + (f"  ⚠ {e['warning']}" if e.get("warning") else ""))
    if a.out:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text(json.dumps(rep, ensure_ascii=False, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
