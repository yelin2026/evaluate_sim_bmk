"""真值：作答类判据（answer_eq truth: count、truth_is key: ambiguous …）比对的标准答案。

两种来源，每帧合并进 WorldState.truth（只给评测用，不给被测模型看）：
1. 场景给的静态真值：BMK_TRUTH（JSON 字符串或 JSON 文件路径），如 ambiguous、candidates、report、spatial_confusers。
   场景生成 / 运行器知道而仿真状态里读不出来的，都走这里。
2. 按仿真状态算的真值（规格卡判据里引用到、且静态真值没给的才算）：

| 真值键 | 怎么算 | 用到它的卡 |
|---|---|---|
| count | 区域 $region 内与 $obj 同款（契约 attrs.sku，没有则同类别）的物体数 | PER.COUNT |
| distractors | 场景里与 $obj 同款 / 同类别的其他物体 id | PER.LOCATE、NAV.SEM |
| label | 契约里 $obj 的 attrs.<$field> | PER.READ |
| label_promo | 契约 attrs.<$field>_promo（促销价等干扰答案） | PER.READ |
| label_neighbors | 0.5 m 内同类别其他商品的同一字段 | PER.READ |
| state | question=door_state：门关节 ≥ open_deg 为 open，> 5° 为 ajar，否则 closed | PER.STATE |

区域内的判法：物体中心的水平投影落在区域里，且物体底面在区域顶面上下 3 cm 内（货架层这类薄的支撑面），
或物体中心在区域盒子里（篮子、冰柜格这类有高度的区域）。
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
from typing import Any, Dict, List, Optional

from .contract import AssetContract
from .state import AABB, WorldState

COMPUTED = ("count", "distractors", "label", "label_promo", "label_neighbors", "state")


def load_static(src: Optional[str]) -> Dict[str, Any]:
    if not src:
        return {}
    src = src.strip()
    if src.startswith("{"):
        return json.loads(src)
    return json.loads(Path(src).read_text(encoding="utf-8"))


def _region_box(contract: AssetContract, ref: str, objects) -> Optional[AABB]:
    if "." in ref:
        return contract.zone_box(ref, objects)
    inst = contract.instances.get(ref)
    if inst:
        for part in ("cavity", "top", *inst.parts.keys()):
            rule = inst.parts.get(part) or {}
            if rule.get("derive") in ("world_box", "aabb_shrink", "aabb_top_band"):
                b = contract.zone_box(f"{ref}.{part}", objects)
                if b is not None:
                    return b
    o = objects.get(ref)
    return o.aabb if o else None


def in_region(box: AABB, aabb: AABB, tol: float = 0.03) -> bool:
    c = aabb.center()
    if not box.contains_xy(c):
        return False
    if box.lo[2] <= c[2] <= box.hi[2]:
        return True
    return box.lo[2] - tol <= aabb.lo[2] <= box.hi[2] + tol


def same_kind(contract: AssetContract, a: str, b: str) -> bool:
    ia, ib = contract.instances.get(a), contract.instances.get(b)
    if ia is None or ib is None:
        return False
    sa, sb = ia.attrs.get("sku"), ib.attrs.get("sku")
    if sa is not None or sb is not None:
        return sa == sb
    return ia.category == ib.category


class TruthProvider:
    def __init__(self, contract: AssetContract, bindings: dict, keys: List[str], static: Optional[dict] = None):
        self.contract = contract
        self.b = {k: v for k, v in (bindings or {}).items() if k != "difficulty"}
        self.keys = list(keys)
        self.static = dict(static or {})
        self.missing = set()     # 规格卡要用、但既没静态给也算不出来的真值键

    @classmethod
    def from_env(cls, contract, bindings, spec) -> "TruthProvider":
        from .answers import truth_keys
        return cls(contract, bindings, truth_keys(spec), load_static(os.environ.get("BMK_TRUTH")))

    def fill(self, s: WorldState) -> Dict[str, Any]:
        out = dict(self.static)
        for k in self.keys:
            if k in out:
                continue
            v = self._compute(k, s)
            if v is None:
                self.missing.add(k)
            else:
                out[k] = v
                self.missing.discard(k)
        s.truth.update(out)
        return out

    def _compute(self, key: str, s: WorldState):
        c, b = self.contract, self.b
        obj = b.get("obj")
        if key == "count" and obj and b.get("region"):
            box = _region_box(c, b["region"], s.objects)
            if box is None:
                return None
            return sum(1 for oid, o in s.objects.items() if same_kind(c, oid, obj) and in_region(box, o.aabb))
        if key == "distractors" and obj:
            return sorted(oid for oid in s.objects if oid != obj and same_kind(c, oid, obj))
        if key in ("label", "label_promo", "label_neighbors") and obj and b.get("field"):
            f = b["field"]
            if key == "label":
                return c.attr(obj, f)
            if key == "label_promo":
                return c.attr(obj, f + "_promo")
            o = s.objects.get(obj)
            if o is None:
                return None
            inst = c.instances.get(obj)
            vals = []
            for oid, x in s.objects.items():
                xi = c.instances.get(oid)
                if oid == obj or xi is None or inst is None or xi.category != inst.category:
                    continue
                if math.dist(x.pos, o.pos) <= 0.5 and c.attr(oid, f) is not None:
                    vals.append(c.attr(oid, f))
            return vals
        if key == "state" and obj and b.get("question") == "door_state":
            jk = f"{obj}.door"
            if jk not in s.joints:
                return None
            ang = s.joints[jk]
            open_deg = c.part_attr(obj, "door", "open_deg") or 60
            return "open" if ang >= float(open_deg) else ("ajar" if ang > 5.0 else "closed")
        return None
