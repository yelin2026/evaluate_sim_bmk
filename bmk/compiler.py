"""配置 → 回合清单 → Genie Sim 任务文件。

- sample_episodes：参数（按资产契约枚举）× 难度档 × 指令说法 × 随机种子，展开成回合清单。
- to_geniesim：把一个回合导出成 Genie Sim llm_task 目录能吃的 instructions.json / problems.json
  （ADER 只承担粗判定和 StepOut），外加 bmk_episode.json 给我们自己的判定钩子用。
"""
from __future__ import annotations

import hashlib
import itertools
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional

from .contract import AssetContract
from bmk.tmax import effective as _tmax


@dataclass
class Episode:
    episode_id: str
    atom: str
    spec_version: str
    contract_version: str
    level: int
    difficulty: Dict[str, Any]
    bindings: Dict[str, Any]          # 参数名 → 实例 id（以及 difficulty）
    instruction: str
    template_idx: int
    seed: int
    init: List[dict]                  # 已解析引用的初始化指令


def _resolve(v: Any, bindings: Dict[str, Any]) -> Any:
    if isinstance(v, dict):
        return {k: _resolve(x, bindings) for k, x in v.items()}
    if isinstance(v, list):
        return [_resolve(x, bindings) for x in v]
    if isinstance(v, str) and v.startswith("$"):
        head, _, part = v[1:].partition(".")
        base = bindings[head]
        if isinstance(base, dict):
            return base[part]
        return f"{base}.{part}" if part else base
    return v


def required_parts(spec: Dict[str, Any]) -> Dict[str, set]:
    """扫描判定相关字段里的 "$参数.部位" 引用：参数名 → 需要的部位集合（init 里的可选部位不算）。"""
    from .signals import OPTIONAL_PART_PREDICATES   # 部位缺失时按“不适用”处理的谓词，不算必需部位
    out: Dict[str, set] = {}

    def walk(v):
        if isinstance(v, dict):
            for k, x in v.items():
                if k not in OPTIONAL_PART_PREDICATES:
                    walk(x)
        elif isinstance(v, list):
            for x in v:
                walk(x)
        elif isinstance(v, str) and v.startswith("$") and "." in v:
            head, part = v[1:].split(".", 1)
            if head in spec["params"]:
                out.setdefault(head, set()).add(part)

    if spec.get("level") in ("subtask", "task"):
        return _composite_parts(spec)
    walk([spec["success"], spec.get("metrics"), spec.get("fail_fast"),
          [t.get("when") for t in spec["failure_tags"].values()]])
    return out


def _composite_parts(spec: Dict[str, Any]) -> Dict[str, set]:
    """子任务 / 任务卡：把每个检查点用到的原子操作的必需部位，按 with 映射回本卡参数；再加上 goal、表达式检查点里直接引用的部位。"""
    from .composite import atom_spec, subtask_spec
    out: Dict[str, set] = {}

    def add_ref(v, params):
        if isinstance(v, str) and v.startswith("$") and "." in v:
            head, part = v[1:].split(".", 1)
            if head in params:
                out.setdefault(head, set()).add(part)

    def map_atom(atom_id, with_, params) -> Dict[str, set]:
        got: Dict[str, set] = {}
        for ap, parts in required_parts(atom_spec(atom_id)).items():
            v = with_.get(ap)
            if isinstance(v, str) and v.startswith("$") and "." not in v and v[1:] in params:
                got.setdefault(v[1:], set()).update(parts)
        return got

    spec_tmp = {"params": spec["params"], "success": spec["goal"], "failure_tags": spec.get("failure_tags") or {}}
    for k, parts in _walk_parts(spec_tmp).items():
        out.setdefault(k, set()).update(parts)
    for st in spec["steps"]:
        if st.get("optional") or st.get("scored") is False:   # 只记录的检查点不对资产提要求
            continue
        w = st.get("with") or {}
        loop_var = (st.get("foreach") or {}).get("var")
        params = dict(spec["params"])
        if loop_var:                     # $item 的部位要求落到列表参数上
            params[loop_var] = None
        for v in w.values():
            add_ref(v, spec["params"])
        if "atom" in st:
            # 二选一的几个原子操作：只要求每一种做法都需要的部位（交集），否则“按键或旋钮”会要求两样都有
            alts = [map_atom(aid, w, params) for aid in ([st["atom"]] if isinstance(st["atom"], str) else st["atom"])]
            for k in set.intersection(*(set(a) for a in alts)):
                out.setdefault(k, set()).update(set.intersection(*(a[k] for a in alts)))
        elif "sub" in st:
            for sp, parts in required_parts(subtask_spec(st["sub"])).items():
                v = w.get(sp)
                if isinstance(v, str) and v.startswith("$") and "." not in v and v[1:] in params:
                    out.setdefault(v[1:], set()).update(parts)
        else:
            for k, parts in _walk_parts({"params": spec["params"], "success": st["expr"], "failure_tags": {}}).items():
                out.setdefault(k, set()).update(parts)
        if loop_var and loop_var in out:
            out.setdefault(st["foreach"]["in"], set()).update(out.pop(loop_var))
    return out


def _walk_parts(spec: Dict[str, Any]) -> Dict[str, set]:
    return required_parts({**spec, "metrics": None, "fail_fast": None})


def sample_episodes(spec: Dict[str, Any], contract: AssetContract, seeds: List[int],
                    levels: Optional[List[int]] = None) -> List[Episode]:
    difficulty = spec.get("difficulty") or {}
    n_levels = len(next(iter(difficulty.values()))) if difficulty else 1
    levels = list(range(n_levels)) if levels is None else levels

    obj_params = {k: p for k, p in spec["params"].items() if p["type"] == "object_ref"}
    list_params = {k: p for k, p in spec["params"].items() if p["type"] == "object_list"}
    needed = required_parts(spec)
    # 判定要用到的部位（如 $container.cavity），实例必须在契约里声明过，否则跳过
    choices = {k: [i for i in contract.candidates(p["category"]) if needed.get(k, set()) <= set(i.parts)]
               for k, p in obj_params.items()}
    for k, p in list_params.items():      # 列表参数：取契约里前 count 个可用实例（场景生成按需替换）
        cands = [i for i in contract.candidates(p["category"]) if needed.get(k, set()) <= set(i.parts)]
        choices[k] = cands if len(cands) >= p.get("count", 1) else []
    empty = [k for k, c in choices.items() if not c]
    if empty:
        raise ValueError(f"{spec['id']}: 资产契约 {contract.version} 里没有可用实例：{empty}"
                         f"（需要的部位：{ {k: sorted(needed.get(k, ())) for k in empty} }）")

    # 枚举型参数（如 hand: [right, left]）也参与组合；float / int / text 参数后续再做采样
    enum_params = {k: p["values"] for k, p in spec["params"].items() if p["type"] == "enum"}

    eps = []
    names = [k for k in choices if k in obj_params]
    lists = {k: [i.id for i in choices[k][:list_params[k].get("count", 1)]] for k in list_params}
    obj_combos = [c for c in itertools.product(*(choices[k] for k in names))
                  if len({i.id for i in c}) == len(c)]          # 同一实例不能同时充当两个参数
    for combo, enum_combo, lv in itertools.product(obj_combos, itertools.product(*enum_params.values()), levels):
        diff = {axis: vals[lv] for axis, vals in difficulty.items()}
        bindings: Dict[str, Any] = {k: i.id for k, i in zip(names, combo)}
        bindings.update(lists)
        bindings.update(zip(enum_params, enum_combo))
        bindings["difficulty"] = diff
        zh = {k: i.name_zh for k, i in zip(names, combo)}
        # 模板里还可能引用枚举参数、难度档取值、列表参数（中文名用顿号连起来）
        zh.update({k: v for k, v in bindings.items() if k in enum_params})
        zh.update({k: v for k, v in diff.items() if k not in zh})
        zh.update({k: "、".join(contract.instances[i].name_zh for i in ids) for k, ids in lists.items()})
        for ti, tpl in enumerate(spec["instructions"]):
            for seed in seeds:
                key = json.dumps([spec["id"], spec["version"], bindings, ti, seed], sort_keys=True)
                eps.append(Episode(
                    episode_id=f"{spec['id']}-{hashlib.sha1(key.encode()).hexdigest()[:10]}",
                    atom=spec["id"], spec_version=spec["version"], contract_version=contract.version,
                    level=lv, difficulty=diff, bindings=bindings, instruction=tpl.format(**zh),
                    template_idx=ti, seed=seed, init=_resolve(spec["init"], bindings)))
    return eps


# ADER 里有近似等价物的谓词，导出给 Genie Sim 做粗判 / 提前终止；正式成绩只用 AtomJudge。
# 其余谓词（stable、not_holding、outside、released …）只在我们的判定钩子里算。
def _ader_inside(args, contract):
    # ADER Inside 判 a 的中心是否落在 b 包围盒（乘 scale）内，比按体积占比判宽松
    return {"Inside": f"{args['a'].split('.')[0]}|{args['b'].split('.')[0]}|1.0"}


def _ader_lifted(args, contract):
    return {"LiftUp": f"{args['obj']}|{float(args.get('min_cm', 5)) / 100:g}"}


def _ader_holding(args, contract):
    hand = args.get("hand", "any")
    if hand == "any" or "." in args["obj"]:
        return None
    # ADER PickUpOnGripper 看“抬升 + 与夹爪参考点距离”，不看接触
    return {"PickUpOnGripper": f"{args['obj']}|{hand}_gripper"}


def _ader_joint_ge(args, contract):
    oid, _, part = args["joint"].partition(".")
    deg = args.get("deg")
    deg = float(contract.part_attr(oid, part, "open_deg") if deg is None else deg)
    idx = contract.part_attr(oid, part, "joint_index") or 0
    return {"PushPull": f"{oid}|{math.radians(deg):.6f}|{math.pi:.6f}|{idx}"}


ADER_MAP = {"inside": _ader_inside, "lifted": _ader_lifted, "holding": _ader_holding, "joint_ge": _ader_joint_ge}


def _ader_checks(expr: Dict[str, Any], bindings: Dict[str, Any], contract: AssetContract) -> List[Dict[str, str]]:
    (k, v), = expr.items()
    if k == "all":
        return [c for e in v for c in _ader_checks(e, bindings, contract)]
    if k in ADER_MAP:
        c = ADER_MAP[k](_resolve(v, bindings), contract)
        return [c] if c else []
    return []


def to_geniesim(ep: Episode, spec: Dict[str, Any], contract: AssetContract, out_dir: Path,
                sim_hz: float = 30.0) -> Path:
    """导出到 out_dir/<episode_id>/。scene.usda 和 scene_info.json 由场景生成侧提供，这里不生成。"""
    d = Path(out_dir) / ep.episode_id
    d.mkdir(parents=True, exist_ok=True)
    step_out = int(round((_tmax(spec["t_max"]) + spec["t_hold"]) * sim_hz))
    # 子任务 / 任务卡没有 success，用 goal；goal 里的 step_ok 之类 ADER 表达不了，多半只剩 StepOut 兜底
    checks = _ader_checks(spec.get("success") or spec["goal"], ep.bindings, contract)
    # 成功判据里没有 ADER 能表达的谓词（感知、人机类）时，ADER 只负责 StepOut 兜底
    checker = (checks[0] if len(checks) == 1 else {"ActionSetWaitAll": checks}) if checks else {"StepOut": step_out}

    instructions = {
        "task_id": ep.episode_id,
        "instructions": [{"instruction": ep.instruction}],
        "subtask_steps": [{"checker": checker, "instruction": ep.instruction, "step_out": step_out}],
    }
    problems = {"problem1": {
        "Problem": ep.atom,
        "Init": [], "Objects": [],
        "Acts": [{"ActionList": [{"ActionSetWaitAny": [checker, {"StepOut": step_out}]} if checks else checker]}],
    }}
    (d / "instructions.json").write_text(json.dumps(instructions, ensure_ascii=False, indent=2), encoding="utf-8")
    (d / "problems.json").write_text(json.dumps(problems, ensure_ascii=False, indent=2), encoding="utf-8")
    (d / "bmk_episode.json").write_text(json.dumps(asdict(ep), ensure_ascii=False, indent=2), encoding="utf-8")
    return d
