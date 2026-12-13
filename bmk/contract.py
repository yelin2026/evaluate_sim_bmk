"""资产契约：语义名（类别、部位）→ 仿真里的对象 id、prim 路径和物理属性。"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional

import yaml

from .state import AABB


@dataclass
class Instance:
    id: str
    category: str
    name_zh: str
    prim: str
    max_extra_force_n: Optional[float] = None   # 允许超出“正常受力基准”的力（N），见 monitors.grip_state
    max_grip_force_n: Optional[float] = None    # 可选：受力绝对上限（N）。一合爪就夹得过紧时，过大的力会被算进基准，靠它兜底
    force_source: str = ""                      # max_extra_force_n 从哪来：实例自己写的，或“类别默认：<来源>”
    parts: Dict[str, dict] = field(default_factory=dict)
    attrs: Dict[str, object] = field(default_factory=dict)   # 标签信息等：品名、价格、保质期、条码 …


# 自动当散放区的容器类别（契约没写 loose_zones 时）：购物篮 / 购物车。周转箱、纸箱不算（里面的东西通常要求不动）
LOOSE_ZONE_CATEGORIES = ("basket", "shopping_basket", "cart", "shopping_cart")


class AssetContract:
    def __init__(self, data: dict):
        self.version: str = data["version"]
        self.floor_z: float = float(data.get("floor_z", 0.0))
        # 机器人夹爪正常夹持力（N）：合爪后稳态压在物体上的力，按机器人 / 夹爪实测标定。
        # 可写一个数（两手相同），或 {left: .., right: ..}。不写则为 0，即按绝对受力判。
        g = data.get("grip_nominal_n", 0.0)
        self.grip_nominal_n: Dict[str, float] = ({k: float(v) for k, v in g.items()} if isinstance(g, dict)
                                                 else {"left": float(g), "right": float(g)})
        # 夹爪“闭合”阈值（rad）：关节离张开端超过它才算闭合（holding 需要闭合 + 指面接触）。不写则用钩子缺省 0.15
        # （omnipicker 标定）；G2 crsB 夹爪抓 65 mm 的柠檬只合拢 0.141，generative-sim-bmk 的契约写 0.03（2026-12-01）
        self.grip_delta: Optional[float] = float(data["grip_delta"]) if data.get("grip_delta") is not None else None
        # 支撑面：规格卡 place.on 用的语义名（counter / shelf_layer / path …）→ 契约里的物体或部位 "<id>.<part>"
        self.surfaces: Dict[str, str] = dict(data.get("surfaces") or {})
        # 填充商品：fill_container 往容器里预放的物体 id，按顺序取
        self.fillers: List[str] = list(data.get("fillers") or [])
        # 机器人底盘外接圆半径（m）：判“机身是否进入某区域”（如门扫过区域）。换机器人要改
        self.robot_radius_m: float = float(data.get("robot_radius_m", 0.35))
        # 控制频率（Hz）：每秒执行多少个控制步（策略动作）。判定时限 t_max（秒）按它换成控制步数。不写则按仿真时间判
        self.control_hz: Optional[float] = float(data["control_hz"]) if data.get("control_hz") else None
        # 散放区：购物车车筐、购物篮这类商品乱堆的地方（"<id>.<part>" 列表）。开局就在这里、且不是易损品的商品，
        # 被挤歪 / 挤倒 / 推动只计数（loose_disturbed），不判失败。部位一般用 world_box 或按物体包围盒 derive
        self.loose_zones: List[str] = list(data.get("loose_zones") or [])
        # 不能挤压的商品类别（易损品）：在散放区里被弄倒照旧判 knock_over。单件可用 instance.attrs.fragile 覆盖
        self.fragile_categories = set(data.get("fragile_categories") or [])
        self.instances: Dict[str, Instance] = {}
        self.by_category: Dict[str, List[Instance]] = {}
        # 类别默认受力上限（2026-11-24 起）：类别写 default_max_extra_force_n 和 force_source（公开数据来源），
        # 实例没写 max_extra_force_n 时继承；实例写了就以实例为准（真实商品实测 / 供应商数据按商品覆盖）
        self.category_force: Dict[str, tuple] = {}
        for cat, body in (data.get("categories") or {}).items():
            body = body or {}
            if body.get("default_max_extra_force_n") is not None:
                self.category_force[cat] = (float(body["default_max_extra_force_n"]), str(body.get("force_source", "")))
            lst = []
            for raw in body.get("instances") or []:
                if raw.get("max_extra_force_n") is not None:
                    f, src = raw["max_extra_force_n"], str(raw.get("force_source", "实例设定"))
                elif cat in self.category_force:
                    f, src = self.category_force[cat][0], "类别默认：" + self.category_force[cat][1]
                else:
                    f, src = None, ""
                inst = Instance(id=raw["id"], category=cat, name_zh=raw.get("name_zh", raw["id"]),
                                prim=raw.get("prim", ""), max_extra_force_n=f,
                                max_grip_force_n=raw.get("max_grip_force_n"), force_source=src,
                                parts=raw.get("parts") or {}, attrs=raw.get("attrs") or {})
                self.instances[inst.id] = inst
                lst.append(inst)
            self.by_category[cat] = lst
        # 契约没写 loose_zones（generative-sim-bmk 导出的契约就没有）：购物篮、购物车按 11-23 用户定的散放区处理 ——
        # 腔体按包围盒缩 10%、往上延 5 cm（敞口）。12-03 超市 r3：提篮走（篮里有可乐）时可乐在篮里歪 38° 被判 knock_over（致命）。
        # 契约里写了 loose_zones（哪怕是空列表）就按契约，不自动加
        if "loose_zones" not in data:
            for cat in LOOSE_ZONE_CATEGORIES:
                for inst in self.by_category.get(cat, []):
                    inst.parts.setdefault("cavity", {"derive": "aabb_shrink", "factor": 0.9, "extend_up_m": 0.05})
                    self.loose_zones.append(f"{inst.id}.cavity")

    @classmethod
    def load(cls, path: str | Path) -> "AssetContract":
        from .spec import load_yaml
        return cls(load_yaml(Path(path).read_text(encoding="utf-8")))

    def candidates(self, categories: List[str]) -> List[Instance]:
        return [i for c in categories for i in self.by_category.get(c, [])]

    def grip_nominal(self, hand: str) -> float:
        return self.grip_nominal_n.get(hand, 0.0)

    def attr(self, obj_id: str, key: str):
        inst = self.instances.get(obj_id)
        return inst.attrs.get(key) if inst else None

    def is_fragile(self, obj_id: str) -> bool:
        """易损品：契约 attrs.fragile 优先，其次看类别是否在 fragile_categories；契约里没有的物体按不易损处理。"""
        inst = self.instances.get(obj_id)
        if inst is None:
            return False
        if "fragile" in inst.attrs:
            return bool(inst.attrs["fragile"])
        return inst.category in self.fragile_categories

    def zone_box(self, ref: str, objects: Dict[str, "object"]) -> Optional[AABB]:
        """散放区等区域的包围盒。world_box 不需要物体在场；其余 derive 规则要用到物体当前包围盒，物体不在 objects 里时返回 None。"""
        oid, _, part = ref.partition(".")
        inst = self.instances.get(oid)
        rule = (inst.parts.get(part) or {}) if inst and part else {}
        if rule.get("derive") == "world_box":
            return AABB(tuple(map(float, rule["lo"])), tuple(map(float, rule["hi"])))
        o = objects.get(oid)
        if o is None:
            return None
        return self.derive_part(oid, part, o.aabb) if part else o.aabb

    def part_attr(self, obj_id: str, part: str, key: str):
        inst = self.instances.get(obj_id)
        return (inst.parts.get(part) or {}).get(key) if inst else None

    def derive_part(self, obj_id: str, part: str, obj_aabb: AABB) -> Optional[AABB]:
        """资产没有直接标注部位时，按契约里的 derive 规则从物体包围盒近似。"""
        inst = self.instances.get(obj_id)
        rule = inst.parts.get(part) if inst else None
        if not rule:
            return None
        kind = rule.get("derive")
        if kind == "aabb_shrink":
            box = obj_aabb.shrink(float(rule.get("factor", 0.9)))
            up = float(rule.get("extend_up_m", 0.0))
            if up > 0:
                # 敞口容器（碗、筐）：腔体往上延伸。2026-11-30 能力冒烟 BMK：碗里堆了 3 块积木，最上面那块中心高出
                # 缩小后的包围盒顶面，被算成“不在碗里”，于是放了 3 块也判“恰好 2 块”，放多了查不出来
                box = AABB(box.lo, (box.hi[0], box.hi[1], obj_aabb.hi[2] + up))
            return box
        if kind == "aabb_frac":
            # 部位按物体自身包围盒的比例给（挂钩任务里杯把的那一圈：既不在顶也不在底）。随物体移动，
            # top_band 只能取顶上一段，够不到杯身中部的把手孔。
            lof = rule.get("lo_frac", (0.0, 0.0, 0.0))
            hif = rule.get("hi_frac", (1.0, 1.0, 1.0))
            d = [obj_aabb.hi[i] - obj_aabb.lo[i] for i in range(3)]
            return AABB(tuple(obj_aabb.lo[i] + d[i] * float(lof[i]) for i in range(3)),
                        tuple(obj_aabb.lo[i] + d[i] * float(hif[i]) for i in range(3)))
        if kind == "aabb_top_band":
            h = float(rule.get("height_m", 0.02))
            lo, hi = obj_aabb.lo, obj_aabb.hi
            return AABB((lo[0], lo[1], hi[2] - h), hi)
        if kind == "world_box":   # 场景里固定不动的部位（如货架某一层的台面）：直接标世界坐标
            return AABB(tuple(map(float, rule["lo"])), tuple(map(float, rule["hi"])))
        if kind == "aabb_above":  # 物体顶面上方一段空间（如另一只手的操作区）
            h = float(rule.get("height_m", 0.10))
            lo, hi = obj_aabb.lo, obj_aabb.hi
            return AABB((lo[0], lo[1], hi[2]), (hi[0], hi[1], hi[2] + h))
        if kind == "door_swing":
            # 门扫过的地面区域：正面（front：+x / -x / +y / -y，世界系）外侧、深度 = 门宽的一块，
            # 横向覆盖整个正面，高度从地面到物体顶。门宽缺省取正面的横向宽度（单开门近似）。
            return door_swing_box(obj_aabb, rule.get("front", "+x"), rule.get("width_m"), self.floor_z)
        return None  # derive 缺省：说明该部位应由引擎直接给（WorldState.parts）


def door_swing_box(box: AABB, front: str, width_m: Optional[float], floor_z: float) -> AABB:
    axis = {"x": 0, "y": 1}[front[-1]]
    side = 1 if front[0] == "+" else -1
    other = 1 - axis
    w = float(width_m) if width_m is not None else box.hi[other] - box.lo[other]
    lo, hi = list(box.lo), list(box.hi)
    if side > 0:
        lo[axis], hi[axis] = box.hi[axis], box.hi[axis] + w
    else:
        lo[axis], hi[axis] = box.lo[axis] - w, box.lo[axis]
    lo[2] = floor_z
    return AABB(tuple(lo), tuple(hi))

