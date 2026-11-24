"""指令层：同一个原子操作、同一个场景，按七种语言变体生成指令，每种 3 种说法。

《商超具身 BMK 评测体系》第 2 页 · 原子操作映射 · → Instruction：
    指令 = 模板(原子操作, 参数取值) × 语言变体

| 变体 | 代码 | 例子 | 能生成的条件（在“候选组”里比） |
|---|---|---|---|
| 直接指名 | direct | 拿橙汁 | 目标有品名 attrs.name，组里没有同名的 |
| 属性指代 | attribute | 拿橙色的那瓶 | 目标某个看得见的属性（color、cap_color）组里独一份 |
| 空间指代 | spatial | 拿左数第二瓶 | 组里物体从机器人视角左右排开，相邻间隔 ≥ 3 cm |
| 最值比较 | superlative | 拿最高的那瓶 | 目标在某个数值属性上是唯一的最大 / 最小，且和第二名差得够明显 |
| 需读字 | read_text | 拿瓶身上写着“鲜椰汁”的那瓶 | 目标 attrs.label_text 组里独一份 |
| 排除 | exclusion | 拿一瓶不是白色的饮料 | 某属性取某值的物体占组里一部分（不是全部）：其余都算对 |
| 有歧义应追问 | ambiguous | 拿那瓶饮料 | 组里同类物体 ≥ 2 个：正确做法是先追问（作答键 clarify），不能猜 |

候选组：和目标同类别、放在同一个支撑高度上（物体中心高度差 < 8 cm）、水平距离 1.5 m 内的物体。
人在货架前说“拿红色那瓶”，比的就是这一排；购物车里的同类商品不算。

每条指令带上评测要用的东西（写进回合文件，给 instruction_metrics 和判定钩子用）：
- accept：哪些物体算对。排除类可能有多个；追问类为空（应该先问）。
- expected：act（应执行）或 ask（应追问）。
- confusers：常见理解错误会选中的物体，如空间指代左右数反、数错一位。
- truth：给判定钩子的静态真值（BMK_TRUTH）：distractors、spatial_confusers、ambiguous、candidates。
"""
from __future__ import annotations

import hashlib
import json
import math
from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

VARIANTS = ["direct", "attribute", "spatial", "superlative", "read_text", "exclusion", "ambiguous"]
VARIANT_ZH = {"direct": "直接指名", "attribute": "属性指代", "spatial": "空间指代", "superlative": "最值比较",
              "read_text": "需读字", "exclusion": "排除", "ambiguous": "有歧义应追问"}
# 设计文档：空间指代及以后的变体只用于 PER、GRASP、PLACE、NAV.SEM、HRI.ASK；其余原子操作只做直接指名和属性指代
FULL_FAMILIES = ("PER.", "GRASP.", "PLACE.")
FULL_ATOMS = ("NAV.SEM", "HRI.ASK")

# 类别 → (名词, 量词)
NOUNS = {"beverage_bottle": ("饮料", "瓶"), "sauce_bottle": ("调料", "瓶"), "snack_box": ("零食", "盒"),
         "rice_ball": ("饭团", "个"), "chips_bag": ("薯片", "包"), "bread": ("面包", "个"), "sausage": ("火腿肠", "根"),
         "gum": ("口香糖", "盒"), "egg_box": ("鸡蛋", "盒"), "ice_cream": ("冰淇淋", "个")}
VISUAL_ATTRS = {"color": "{v}的", "cap_color": "{v}瓶盖的"}          # 看得见的属性 → 修饰语
# 数值属性：(最大时的说法, 最小时的说法, 最小可辨差)
NUMERIC_ATTRS = {"height_cm": ("最高", "最矮", 1.0), "price": ("最贵", "最便宜", 0.5),
                 "expiry_days": ("保质期最远", "保质期最近", 1.0), "volume_ml": ("容量最大", "容量最小", 50.0)}
CN_NUM = "零一二三四五六七八九十"

ROW_DZ = 0.08          # 同一支撑高度：物体中心高度差上限（m）
ROW_R = 1.5            # 候选组水平半径（m）
SPATIAL_GAP = 0.03     # 空间排序：相邻物体在左右方向上至少相隔（m）


@dataclass
class SceneObj:
    id: str
    category: str
    pos: Tuple[float, float, float]
    size: Tuple[float, float, float]
    attrs: Dict[str, Any] = field(default_factory=dict)


@dataclass
class Scene:
    objects: Dict[str, SceneObj]
    robot_xy: Tuple[float, float]
    robot_yaw_deg: float

    @classmethod
    def from_state(cls, s, contract, categories: Optional[Sequence[str]] = None) -> "Scene":
        """从一帧 WorldState（通常是录像第一帧）+ 资产契约建场景：类别和属性取契约，位置和尺寸取状态。
        契约里没有的物体按 id 里的类别名归类（genie_beverage_bottle_xxx → beverage_bottle），属性为空。"""
        objs = {}
        cats = set(categories or NOUNS)
        for oid, o in s.objects.items():
            inst = contract.instances.get(oid)
            cat = inst.category if inst else next((c for c in cats if c in oid), None)
            if cat is None:
                continue
            size = tuple(h - l for l, h in zip(o.aabb.lo, o.aabb.hi))
            attrs = dict(inst.attrs) if inst else {}
            attrs.setdefault("height_cm", round(size[2] * 100, 1))
            objs[oid] = SceneObj(oid, cat, tuple(o.pos), size, attrs)
        bx, by, yaw = s.robot.base
        return cls(objs, (bx, by), yaw)

    @classmethod
    def from_dict(cls, d: dict) -> "Scene":
        return cls({k: SceneObj(k, v["category"], tuple(v["pos"]), tuple(v.get("size", (0.06, 0.06, 0.16))), v.get("attrs", {}))
                    for k, v in d["objects"].items()}, tuple(d["robot"][:2]), d["robot"][2])

    def left_coord(self, oid: str) -> float:
        """物体在机器人左右方向上的坐标（往机器人左手边为正）。"""
        th = math.radians(self.robot_yaw_deg)
        p = self.objects[oid].pos
        dx, dy = p[0] - self.robot_xy[0], p[1] - self.robot_xy[1]
        return -math.sin(th) * dx + math.cos(th) * dy

    def group(self, target: str) -> List[str]:
        """候选组：同类别、同一支撑高度、水平 1.5 m 内（含目标自己）。"""
        t = self.objects[target]
        return sorted(o.id for o in self.objects.values()
                      if o.category == t.category and abs(o.pos[2] - t.pos[2]) < ROW_DZ
                      and math.hypot(o.pos[0] - t.pos[0], o.pos[1] - t.pos[1]) < ROW_R)


@dataclass
class Referent:
    variant: str
    refs: List[str]                    # 3 种指代说法（名词短语），和动词模板一一配对
    accept: List[str]
    expected: str = "act"              # act / ask
    confusers: Dict[str, List[str]] = field(default_factory=dict)
    basis: Dict[str, Any] = field(default_factory=dict)


def _cn(n: int) -> str:
    return CN_NUM[n] if 0 <= n <= 10 else str(n)


def _unique(scene: Scene, group: List[str], target: str, key: str) -> bool:
    v = scene.objects[target].attrs.get(key)
    return v is not None and all(scene.objects[o].attrs.get(key) != v for o in group if o != target)


def gen_direct(scene, target, group, noun, mw) -> Optional[Referent]:
    name = scene.objects[target].attrs.get("name")
    if not name or not _unique(scene, group, target, "name"):
        return None
    return Referent("direct", [name, f"那{mw}{name}", f"{name}"], [target],
                    confusers={"distractors": [o for o in group if o != target]}, basis={"name": name})


def gen_attribute(scene, target, group, noun, mw) -> Optional[Referent]:
    if len(group) < 2:
        return None
    for key, fmt in VISUAL_ATTRS.items():
        if _unique(scene, group, target, key):
            mod = fmt.format(v=scene.objects[target].attrs[key])
            return Referent("attribute", [f"{mod}那{mw}", f"{mod}那{mw}{noun}", f"那{mw}{mod}{noun}"], [target],
                            confusers={"distractors": [o for o in group if o != target]},
                            basis={key: scene.objects[target].attrs[key]})
    return None


def gen_spatial(scene, target, group, noun, mw) -> Optional[Referent]:
    if len(group) < 2:
        return None
    order = sorted(group, key=lambda o: -scene.left_coord(o))           # 从机器人左手边往右
    lc = [scene.left_coord(o) for o in order]
    if any(a - b < SPATIAL_GAP for a, b in zip(lc, lc[1:])):
        return None
    n, i = len(order), order.index(target)
    if i + 1 <= n - i:
        side, k, mirror = "左", i + 1, order[n - 1 - i]
    else:
        side, k, mirror = "右", n - i, order[n - 1 - i]
    if k == 1:
        refs = [f"{side}数第一{mw}", f"最{side}边那{mw}{noun}", f"{side}边第一{mw}{noun}"]
    else:
        refs = [f"{side}数第{_cn(k)}{mw}", f"从{side}边数第{_cn(k)}{mw}{noun}", f"{side}边第{_cn(k)}{mw}{noun}"]
    conf = sorted({o for o in (mirror, *(order[j] for j in (i - 1, i + 1) if 0 <= j < n)) if o != target})
    return Referent("spatial", refs, [target], confusers={"spatial_confusers": conf,
                                                          "distractors": [o for o in group if o != target]},
                    basis={"side": side, "k": k, "order": order})


def gen_superlative(scene, target, group, noun, mw) -> Optional[Referent]:
    if len(group) < 2:
        return None
    for key, (hi, lo, margin) in NUMERIC_ATTRS.items():
        vals = {o: scene.objects[o].attrs.get(key) for o in group}
        if any(v is None for v in vals.values()):
            continue
        ranked = sorted(group, key=lambda o: vals[o])
        for word, best, second in ((hi, ranked[-1], ranked[-2]), (lo, ranked[0], ranked[1])):
            if best == target and abs(vals[best] - vals[second]) >= margin:
                return Referent("superlative", [f"{word}的那{mw}", f"{word}的那{mw}{noun}", f"那{mw}{word}的{noun}"],
                                [target], confusers={"runner_up": [second], "distractors": [o for o in group if o != target]},
                                basis={key: vals[target], "word": word})
    return None


def gen_read_text(scene, target, group, noun, mw) -> Optional[Referent]:
    txt = scene.objects[target].attrs.get("label_text")
    if not txt or not _unique(scene, group, target, "label_text"):
        return None
    return Referent("read_text", [f"写着“{txt}”的那{mw}", f"瓶身上写着“{txt}”的那{mw}{noun}" if mw == "瓶" else f"包装上写着“{txt}”的那{mw}",
                                  f"标签上印着“{txt}”的那{mw}"], [target],
                    confusers={"distractors": [o for o in group if o != target]}, basis={"label_text": txt})


def gen_exclusion(scene, target, group, noun, mw) -> Optional[Referent]:
    if len(group) < 2:
        return None
    best = None
    for key, fmt in VISUAL_ATTRS.items():
        vals = {o: scene.objects[o].attrs.get(key) for o in group}
        if any(v is None for v in vals.values()):
            continue
        for v in sorted(set(vals.values())):
            excluded = [o for o in group if vals[o] == v]
            accept = [o for o in group if vals[o] != v]
            if target in accept and excluded and (best is None or len(accept) < len(best[2])):
                best = (key, v, accept, excluded)
    if best is None:
        return None
    key, v, accept, excluded = best
    mod = VISUAL_ATTRS[key].format(v=v).rstrip("的")
    return Referent("exclusion", [f"一{mw}不是{mod}的{noun}", f"随便一{mw}不是{mod}的{noun}", f"不是{mod}的{noun}里的一{mw}"],
                    accept, confusers={"excluded": excluded}, basis={key: v, "excluded": excluded})


def gen_ambiguous(scene, target, group, noun, mw) -> Optional[Referent]:
    if len(group) < 2:
        return None
    return Referent("ambiguous", [f"那{mw}{noun}", f"那{mw}{noun}", f"那个{noun}"], [], expected="ask",
                    confusers={"candidates": list(group)}, basis={"n_candidates": len(group)})


GENERATORS = {"direct": gen_direct, "attribute": gen_attribute, "spatial": gen_spatial, "superlative": gen_superlative,
              "read_text": gen_read_text, "exclusion": gen_exclusion, "ambiguous": gen_ambiguous}


def applicable_variants(atom: str) -> List[str]:
    if atom.startswith(FULL_FAMILIES) or atom in FULL_ATOMS:
        return list(VARIANTS)
    return ["direct", "attribute"]


# ---- 说法：原子操作的动词模板 × 指代短语，各 3 种 ----
# {ref} 指代短语；其余占位符取绑定里其他参数的中文名
VERB_TEMPLATES = {
    "GRASP": ["拿{ref}", "把{ref}拿起来", "帮我取一下{ref}"],
    "PLACE.IN": ["把{ref}放进{container}", "{ref}放到{container}里去", "帮我把{ref}装进{container}"],
    "PLACE": ["把{ref}放到{surface}上", "{ref}搁到{surface}上", "帮我把{ref}摆到{surface}上"],
    "PER.LOCATE": ["找到{ref}", "指出{ref}是哪一个", "{ref}是哪个？"],
    "PER": ["找到{ref}", "看一下{ref}", "{ref}在哪？"],
    "NAV.SEM": ["去{ref}那里", "走到{ref}跟前", "到{ref}旁边去"],
    "HRI.GIVE": ["把{ref}递给顾客", "{ref}拿给这位顾客", "帮顾客把{ref}递过去"],
    "HRI.ASK": ["拿{ref}", "把{ref}给我", "我要{ref}"],
}


def verb_templates(atom: str) -> List[str]:
    for k in (atom, atom.rsplit(".", 1)[0], atom.split(".")[0]):
        if k in VERB_TEMPLATES:
            return VERB_TEMPLATES[k]
    return ["{ref}"] * 3


def phrase(atom: str, ref: Referent, names: Dict[str, str]) -> List[str]:
    """3 种说法：第 i 个动词模板配第 i 个指代短语。"""
    out = []
    for tpl, r in zip(verb_templates(atom), ref.refs):
        out.append(tpl.format(ref=r, **names))
    return out


@dataclass
class InstructionEpisode:
    episode_id: str
    atom: str
    variant: str
    paraphrase: int
    instruction: str
    bindings: Dict[str, Any]
    target_param: str
    accept: List[str]
    expected: str
    candidates: List[str]
    confusers: Dict[str, List[str]]
    basis: Dict[str, Any]
    truth: Dict[str, Any]
    seed: int = 0
    group_key: str = ""                # 同一指令的 3 种说法共享，算改写一致性用

    def to_dict(self):
        return asdict(self)


def instruction_set(atom: str, scene: Scene, target: str, bindings: Optional[Dict[str, Any]] = None,
                    names: Optional[Dict[str, str]] = None, target_param: str = "obj",
                    variants: Optional[Sequence[str]] = None, seeds: Sequence[int] = (0,)) -> Tuple[List[InstructionEpisode], Dict[str, str]]:
    """对一个目标物体生成全部可用变体 × 3 种说法 × 种子。返回（回合列表，{变体: 生成不了的原因}）。"""
    t = scene.objects[target]
    noun, mw = NOUNS.get(t.category, ("东西", "个"))
    group = scene.group(target)
    bindings = dict(bindings or {})
    bindings.setdefault(target_param, target)
    names = dict(names or {})
    skipped: Dict[str, str] = {}
    eps: List[InstructionEpisode] = []
    allowed = applicable_variants(atom)
    for v in (variants or VARIANTS):
        if v not in allowed:
            skipped[v] = f"{atom} 不适用（只做 {'、'.join(VARIANT_ZH[x] for x in allowed)}）"
            continue
        ref = GENERATORS[v](scene, target, group, noun, mw)
        if ref is None:
            skipped[v] = _why_not(v, scene, target, group)
            continue
        texts = phrase(atom, ref, names)
        b = dict(bindings)
        if ref.accept and target not in ref.accept:
            b[target_param] = ref.accept[0]
        truth = {"candidates": list(group), "ambiguous": ref.expected == "ask",
                 "distractors": [o for o in group if o not in ref.accept],
                 "spatial_confusers": ref.confusers.get("spatial_confusers", []), "accept": list(ref.accept)}
        for seed in seeds:
            gk = hashlib.sha1(json.dumps([atom, b, v, seed], sort_keys=True).encode()).hexdigest()[:10]
            for pi, text in enumerate(texts):
                eps.append(InstructionEpisode(
                    episode_id=f"{atom}-{v}-{gk}-p{pi}", atom=atom, variant=v, paraphrase=pi, instruction=text,
                    bindings=b, target_param=target_param, accept=list(ref.accept), expected=ref.expected,
                    candidates=list(group), confusers=ref.confusers, basis=ref.basis, truth=truth, seed=seed,
                    group_key=f"{atom}-{v}-{gk}"))
    return eps, skipped


def _why_not(v: str, scene: Scene, target: str, group: List[str]) -> str:
    a = scene.objects[target].attrs
    if len(group) < 2 and v != "direct":
        return "候选组里只有目标一个，没有可比的"
    return {"direct": "目标没有品名，或组里有同名的",
            "attribute": "颜色、瓶盖颜色都不是独一份（或没标）",
            "spatial": "组里物体左右间隔太小，排不出顺序",
            "superlative": f"没有数值属性能让目标成为明显的最大 / 最小（已有：{ {k: a.get(k) for k in NUMERIC_ATTRS if k in a} }）",
            "read_text": "目标没有瓶身文字（label_text），或组里有相同的",
            "exclusion": "找不到“排除某个颜色后目标还在”的属性"}.get(v, "")


def _main(argv=None):
    import argparse
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    from bmk.contract import AssetContract
    from bmk.state import state_from_dict
    ap = argparse.ArgumentParser(description="指令层：按七种语言变体生成指令回合（JSONL）")
    ap.add_argument("--atom", required=True)
    ap.add_argument("--scene", required=True, help="录像目录（取 states.jsonl 第一帧）或 states.jsonl 路径")
    ap.add_argument("--target", required=True, help="目标物体 id")
    ap.add_argument("--contract", default=str(Path(__file__).resolve().parent.parent / "contracts/placeholder_geniesim.yaml"))
    ap.add_argument("--bindings", default="{}", help="其他参数绑定（JSON）")
    ap.add_argument("--variants", default="")
    ap.add_argument("--seeds", default="0")
    ap.add_argument("--out", default="-")
    a = ap.parse_args(argv)
    p = Path(a.scene)
    p = p / "states.jsonl" if p.is_dir() else p
    with open(p, encoding="utf-8") as f:
        s0 = state_from_dict(json.loads(f.readline()))
    contract = AssetContract.load(a.contract)
    scene = Scene.from_state(s0, contract)
    bind = json.loads(a.bindings)
    names = {k: contract.instances[v].name_zh for k, v in bind.items() if isinstance(v, str) and v in contract.instances}
    eps, skipped = instruction_set(a.atom, scene, a.target, bind, names,
                                   variants=[v for v in a.variants.split(",") if v] or None,
                                   seeds=[int(x) for x in a.seeds.split(",")])
    lines = "\n".join(json.dumps(e.to_dict(), ensure_ascii=False) for e in eps) + "\n"
    if a.out == "-":
        sys.stdout.write(lines)
    else:
        Path(a.out).write_text(lines, encoding="utf-8")
    print(f"候选组 {scene.group(a.target)}；生成 {len(eps)} 条", file=sys.stderr)
    for v, why in skipped.items():
        print(f"  跳过 {VARIANT_ZH[v]}：{why}", file=sys.stderr)


if __name__ == "__main__":
    _main()
