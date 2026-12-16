"""规格卡的 related：与本题直接相关、要被操作的物体参数。

J4 违规监控对它们的语义（两者互补，同一物体不会两边都漏）：
- knock_over / push / loose_disturbed 不监控 related 物体：被抓起来时本来就会倾斜、移动；
- drop_outside 只监控 related 物体：被操作的物体掉到地上判失败；无关物体掉落由 knock_over 的 drop_m 判；
- 被操作物体要求全程立着的（装了饮料的杯子），卡里另写 tipped: {obj: $obj}，否则它倒了不算违规。

2026-12-01（能力冒烟 BMK 问题 related 漏写）：related 漏写时判反：正常抓起的积木在手里转 32° 被判 knock_over（致命），
目标掉到地上又不报 drop_outside。框架层改为：
1. 卡里没写 related 键时，默认取全部物体参数（object_ref / object_list），与 tools/smoke/defs.py 的 bmk() 同义；
   写了 related（包括显式写 []，如导航、计数卡）的照旧，行为不变；
2. 加载校验时，被成功路径抓取（holding / lifted / hung 的 obj）的参数不在 related 里、
   又开了 knock_over / push / drop_outside，就发 RelatedWarning。
"""
from __future__ import annotations

import warnings
from typing import Any, Dict, List, Optional, Set

OBJECT_PARAM_TYPES = ("object_ref", "object_list")
# 成功路径里这些谓词的 obj 参数 = 机器人要抓 / 拿着的物体
MANIP_PREDICATES = ("holding", "lifted", "hung")   # released 只表示松手，开门卡会写 released: $appliance
WATCH_MONITORS = {"knock_over", "push", "drop_outside"}


class RelatedWarning(UserWarning):
    pass


def object_params(spec: Dict[str, Any]) -> List[str]:
    return [k for k, p in (spec.get("params") or {}).items()
            if isinstance(p, dict) and p.get("type") in OBJECT_PARAM_TYPES]


def spec_related(spec: Dict[str, Any], bindings: Optional[Dict[str, Any]] = None) -> List[str]:
    """判定器用的 related 引用列表：写了就用写的；没写 related 键时取全部物体参数（给了 bindings 时只取已绑定的，
    可选参数没给不报错）。"""
    if "related" in spec:
        return list(spec.get("related") or [])
    return [f"${k}" for k in object_params(spec) if bindings is None or bindings.get(k) not in (None, "", [])]


def _param_of(ref: Any) -> Optional[str]:
    """"$obj" / "$fridge.handle" → "obj" / "fridge"；不是参数引用返回 None。"""
    if not isinstance(ref, str) or not ref.startswith("$"):
        return None
    return ref[1:].split(".", 1)[0]


def manipulated_in_expr(expr: Any, out: Set[str]) -> Set[str]:
    """表达式里被抓取类谓词操作的参数名。"""
    if isinstance(expr, list):
        for e in expr:
            manipulated_in_expr(e, out)
    elif isinstance(expr, dict):
        for k, v in expr.items():
            if k in MANIP_PREDICATES and isinstance(v, dict):
                ref = v.get("obj")
                p = _param_of(ref)
                if p and "." not in ref:     # $fridge.handle：抓的是部位（门把手），物体本身不会被拿起倾斜
                    out.add(p)
            else:
                manipulated_in_expr(v, out)
    return out


def manipulated_params(spec: Dict[str, Any]) -> Set[str]:
    """成功路径（原子卡 success；组合卡各检查点、goal）里被抓取的本卡参数。failure_tags 不算（wrong_object 会写干扰物）。"""
    out: Set[str] = set()
    if "steps" not in spec:
        return manipulated_in_expr(spec.get("success"), out)
    manipulated_in_expr(spec.get("goal"), out)
    from .composite import _as_list, atom_spec, subtask_spec   # 避免循环导入
    for st in spec["steps"]:
        fe = st.get("foreach") or {}
        loop = {fe["var"]: fe["in"]} if fe.get("var") else {}
        loop.update({v: p for v, p in (fe.get("zip") or {}).items()})
        inner: Set[str] = set()
        if "expr" in st:
            manipulated_in_expr(st["expr"], inner)
        else:
            subs = [atom_spec(a) for a in _as_list(st["atom"])] if "atom" in st else [subtask_spec(st["sub"])]
            w = st.get("with") or {}
            for sub in subs:
                for p in manipulated_params(sub):
                    ref = w.get(p)
                    q = _param_of(ref)
                    if q and "." not in ref:     # with 传进去的是部位（$freezer.handle）：同上，不算
                        inner.add(q)
        manipulated_in_expr(st.get("keep"), inner)
        out |= {loop.get(p, p) for p in inner}
    return out & set((spec.get("params") or {}))


def check_related(spec: Dict[str, Any]) -> List[str]:
    """被抓取却不在 related 里的参数（开了 knock_over / push / drop_outside 时才算）；非空时发 RelatedWarning。"""
    names = {v if isinstance(v, str) else next(iter(v)) for v in spec.get("violations") or []}
    if not names & WATCH_MONITORS:
        return []
    rel = {_param_of(r) for r in spec_related(spec)}
    missing = sorted(manipulated_params(spec) - rel)
    if missing:
        warnings.warn(f"{spec.get('id', '?')}: 参数 {missing} 会被抓取，但不在 related 里："
                      f"抓起时的倾斜会被 knock_over 判成碰倒，掉到地上又不报 drop_outside。"
                      f"把它们写进 related（或删掉 related 键，默认取全部物体参数）", RelatedWarning, stacklevel=3)
    return missing
