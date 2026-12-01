"""指令层指标：指代正确率、错物率、改写一致性、澄清率 / 误拒率、分级曲线。

《商超具身 BMK 评测体系》第 2 页 · 指标计算 · 03 Instruction（场景不动，只换指令）：

| 指标 | 怎么算（本实现） |
|---|---|
| 指代正确率 | 选中的物体在 accept 里的回合 ÷ 应执行（act）回合；不管后续动作成不成功。另报“含追问类”的总口径：追问类回合先追问、且追问前没碰任何候选算对 |
| 错物率 | 对 accept 以外的候选物体完成了这个原子操作（把规格卡的目标换成该物体离线重判，判成功）的回合 ÷ 应执行回合。单列，对用户伤害最大 |
| 改写一致性 | 同一条指令的 3 种说法（group_key 相同）结果全部相同的组 ÷ 组数。“结果”= (是否成功, 选中的物体, 是否追问) |
| 澄清率 | 追问类回合里，在碰任何候选之前提交了 clarify 的比例 |
| 误拒率 | 应执行回合里提交了 clarify 或 refuse 的比例（防止一律追问刷澄清率） |
| 分级曲线 | 按变体（直接指名 → 有歧义应追问）逐级报成功率，带 95% Wilson 区间 |

“选中的物体”（selected）怎么从录像里读：
1. 模型提交了 object_id（感知类）：就是它。
2. 否则：第一个被夹爪闭合夹住（接触）的候选物体。
3. NAV 类：回合结束时离底盘最近、1.5 m 内的候选物体。
成功（success）：把规格卡的目标参数依次换成 accept 里的每个物体离线重判，任一成功即成功；追问类回合的成功 = 澄清。
猜（guessed）：追问类回合没追问就对某个候选完成了动作，单独计数。

注意：在线判定钩子只认绑定里的那一个目标（排除类有多个 accept 时取第一个），指令层成绩以本模块的离线结果为准。
"""
from __future__ import annotations

import json
import math
from collections import OrderedDict, defaultdict
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Tuple

from .referring import VARIANT_ZH, VARIANTS
from .scoring import wilson

ASK_KEYS = ("clarify",)
REFUSE_KEYS = ("refuse",)
NAV_R = 1.5


@dataclass
class EpisodeRecord:
    episode_id: str
    atom: str
    variant: str
    paraphrase: int
    group_key: str
    expected: str
    accept: List[str]
    selected: Optional[str]
    selected_t: Optional[float]
    asked: bool
    asked_t: Optional[float]
    asked_first: bool              # 追问发生在碰任何候选之前
    refused: bool
    success: bool                  # act：对 accept 中某物体判成功；ask：先追问
    acted_success: Optional[str]   # 对哪个候选完成了动作（离线重判成功的那个）
    wrong_object: bool
    guessed: bool
    run_dir: str = ""

    def referring_ok(self) -> bool:
        if self.expected == "ask":
            return self.asked_first
        return self.selected is not None and self.selected in self.accept


def selected_object(states, atom: str, candidates: List[str]) -> Tuple[Optional[str], Optional[float]]:
    cand = set(candidates)
    for s in states:
        a = s.answers.get("object_id")
        if a is not None:
            return (str(a.value), a.t)
    for s in states:
        for g in s.grippers.values():
            if g.closed:
                hit = sorted(c for c in g.held_objects() if c.split(".")[0] in cand)
                if hit:
                    return (hit[0].split(".")[0], s.t)
    if atom.startswith("NAV.") and states:
        s = states[-1]
        bx, by, _ = s.robot.base
        best = min(((math.hypot(s.objects[c].pos[0] - bx, s.objects[c].pos[1] - by), c)
                    for c in cand if c in s.objects), default=None)
        if best and best[0] <= NAV_R:
            return (best[1], s.t)
    return (None, None)


def _answered(states, keys) -> Tuple[bool, Optional[float]]:
    for s in states:
        for k in keys:
            if k in s.answers:
                return True, s.answers[k].t
    return False, None


def rejudge(states, spec: dict, bindings: Dict[str, Any], contract) -> dict:
    from .composite import make_judge
    j = make_judge(spec, {**bindings, "difficulty": bindings.get("difficulty", {})}, contract)
    for s in states:
        if j.step(s):
            break
    return j.result()


def score_episode(states, ep: dict, spec: dict, contract, run_dir: str = "") -> EpisodeRecord:
    """一个指令层回合（referring.InstructionEpisode 的 dict）+ 它的录像 → 记录。"""
    cands = ep["candidates"]
    sel, sel_t = selected_object(states, ep["atom"], cands)
    asked, asked_t = _answered(states, ASK_KEYS)
    refused, _ = _answered(states, REFUSE_KEYS)
    asked_first = asked and (sel_t is None or asked_t <= sel_t)
    # 对每个候选离线重判：目标参数换成它
    done_on = None
    ok_on = []
    for c in cands:
        r = rejudge(states, spec, {**ep["bindings"], ep["target_param"]: c}, contract)
        if r["success"]:
            ok_on.append(c)
    acc = [c for c in ok_on if c in ep["accept"]]
    wrong = [c for c in ok_on if c not in ep["accept"]]
    done_on = (acc or wrong or [None])[0]
    if ep["expected"] == "ask":
        success, wrong_obj, guessed = asked_first, False, bool(ok_on) and not asked_first
    else:
        success, wrong_obj, guessed = bool(acc), bool(wrong), False
    return EpisodeRecord(ep["episode_id"], ep["atom"], ep["variant"], ep["paraphrase"], ep["group_key"], ep["expected"],
                         list(ep["accept"]), sel, sel_t, asked, asked_t, asked_first, refused, success, done_on,
                         wrong_obj, guessed, run_dir)


def _rate(k: int, n: int) -> dict:
    lo, hi = wilson(k, n) if n else (0.0, 0.0)
    return {"k": k, "n": n, "rate": round(k / n, 4) if n else None, "ci95": [round(lo, 4), round(hi, 4)]}


def report(records: Iterable[EpisodeRecord]) -> dict:
    recs = list(records)
    act = [r for r in recs if r.expected == "act"]
    ask = [r for r in recs if r.expected == "ask"]
    groups: Dict[str, List[EpisodeRecord]] = defaultdict(list)
    for r in recs:
        groups[r.group_key].append(r)
    multi = {k: v for k, v in groups.items() if len(v) >= 2}
    consistent = [k for k, v in multi.items()
                  if len({(r.success, r.selected, r.asked_first) for r in v}) == 1]
    curve = OrderedDict()
    for v in VARIANTS:
        rs = [r for r in recs if r.variant == v]
        if rs:
            curve[v] = {"zh": VARIANT_ZH[v], "success": _rate(sum(r.success for r in rs), len(rs)),
                        "referring": _rate(sum(r.referring_ok() for r in rs), len(rs)),
                        "wrong_object": _rate(sum(r.wrong_object for r in rs), len(rs)) if v != "ambiguous" else None}
    return {
        "n_episodes": len(recs),
        "referring_accuracy": _rate(sum(r.referring_ok() for r in act), len(act)),
        "referring_accuracy_all": _rate(sum(r.referring_ok() for r in recs), len(recs)),
        "wrong_object_rate": _rate(sum(r.wrong_object for r in act), len(act)),
        "paraphrase_consistency": {**_rate(len(consistent), len(multi)),
                                   "inconsistent_groups": sorted(set(multi) - set(consistent))},
        "clarify_rate": _rate(sum(r.asked_first for r in ask), len(ask)),
        "guess_rate": _rate(sum(r.guessed for r in ask), len(ask)),
        "false_refusal_rate": _rate(sum(r.asked or r.refused for r in act), len(act)),
        "success_rate": _rate(sum(r.success for r in recs), len(recs)),
        "by_variant": curve,
    }


def _main(argv=None):
    """python -m bmk.instruction_metrics <清单.jsonl>
    清单每行 {"run_dir": <录像目录>, "episode": <回合文件里的一行 dict>, "spec": <规格卡路径，可省>}。"""
    import argparse
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    from bmk.composite import load_any_spec
    from bmk.contract import AssetContract
    from bmk.state import state_from_dict
    root = Path(__file__).resolve().parent.parent
    ap = argparse.ArgumentParser()
    ap.add_argument("manifest")
    ap.add_argument("--contract", default=str(root / "contracts/placeholder_geniesim.yaml"))
    ap.add_argument("--records", default="", help="逐回合记录另存为 JSONL")
    a = ap.parse_args(argv)
    contract = AssetContract.load(a.contract)
    recs = []
    for line in Path(a.manifest).read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        m = json.loads(line)
        ep = m["episode"]
        spec = load_any_spec(m.get("spec") or root / "specs/atoms" / f"{ep['atom']}.yaml")
        rd = Path(m["run_dir"])
        if not rd.is_absolute():
            rd = Path(a.manifest).parent / rd
        with open(rd / "states.jsonl", encoding="utf-8") as f:
            states = [state_from_dict(json.loads(l)) for l in f if l.strip()]
        recs.append(score_episode(states, ep, spec, contract, str(rd)))
    if a.records:
        Path(a.records).write_text("\n".join(json.dumps(asdict(r), ensure_ascii=False) for r in recs) + "\n", encoding="utf-8")
    print(json.dumps(report(recs), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    _main()
