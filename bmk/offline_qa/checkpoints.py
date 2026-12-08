"""C 轨按判定卡出题（2026-12-07，九类 27 个 BMK：导航 / 抓取 / 放置 / 精细 / 铰链 / 力反馈 / 液体 / 柔性 / 人机交互）。

题目和标准答案都从同一回合的判定卡（spec）+ 逐帧仿真状态（hook/states.jsonl）来，不为每个任务手写：
  checkpoint_state  “此刻 <检查点描述> 成立吗”（yes/no）。描述由检查点谓词自动生成（holding / lifted / on_polygon /
                    in_local_box / joint_ge / fluid_ge / coverage_le / robot_near / facing …，见 STATEMENTS），真值 =
                    判定卡谓词在该帧的取值（离线重放判定器，和在线判定同一套代码）。
  joint_bin         铰接 / 旋拧关节到了哪一档（选择题）。档位 = 判定卡里同一关节的阈值阶梯（开冰箱 20 / 45 / 60°，
                    抽屉 5 / 10 / 15 cm，拧瓶盖 30 / 180°，拧螺丝 90 / 720°，开罐 20 / 150°）。
  nav_distance_bin  机器人离 <目标物> 多远（< 1 m / 1-2 m / 2-4 m / > 4 m），导航卡（robot_near / facing / robot_in_polygons）。
（液体、柔性的检查点走 checkpoint_state：fluid_ge / fluid_le 读 bmk/fluid.py 写进 coverage 的 fluid.*；
 毛巾读 runtime/bmkgen_cloth.py 的 cloth.out / corner_d / area / uncover / pinned / lift。）

判分边界附近不出题（标签本身有争议的不要）：
  1. 阈值留余量：带数值阈值的谓词各算一个“收紧版”和“放宽版”（PERTURB），收紧版成立才标 yes，放宽版不成立才标 no，
     之间不出题（如门 ≥ 60°：≥ 66° 才是 yes，< 54° 才是 no）。not 里面收紧 / 放宽互换。
  2. 时间留余量：前后 STABLE_S 秒内每一帧的标签都一样才出题（接触、夹持这类没有数值阈值的谓词靠这一条）。
只出图里看得见的：检查点涉及的物体（或导航目标物）要在 visible 列表里、中心投影在画面内、不在顶部字幕条里。
作答类谓词（answered / answer_eq …）、引用其它检查点状态的（step_ok / step_done）、看历史的（ever / always）不出题。
"""
from __future__ import annotations

import copy
import json
import math
import re
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

STABLE_S = 0.6                 # 前后 0.6 s 内标签不变才出题
OVERLAY_TOP_PX = 75            # 缺省字幕条高度；出题时按指令文字算（generic.overlay_top_px）
NAV_BINS = [(0.0, 1.0, "<1 m"), (1.0, 2.0, "1-2 m"), (2.0, 4.0, "2-4 m"), (4.0, 1e9, ">4 m")]
NAV_MARGIN_M = 0.15
SKIP_PREDS = {"answered", "answer_eq", "answer_in", "facts_match", "truth_is", "step_ok", "step_done", "step_lost",
              "ever", "always", "ever_for", "event", "others_moved", "moved_from_start", "local_box_count_ge"}
LOGIC = {"all", "any", "not"}

# 物体 id → 题目里的叫法（id 本身有歧义或带变体字母的；其余用 readable()）
NAME_HINTS = {"BlockS": "small red block", "BlockB": "big blue block", "FridgeB": "fridge", "TwistBottle": "bottle",
              "ScrewBoard": "screw board", "JamJar": "jam jar", "CartonA": "first carton", "CartonB": "second carton",
              "CanB": "left neighbouring can", "CanC": "right neighbouring can"}
JOINT_PART = {"TwistBottle": "cap", "ScrewBoard": "screw", "JamJar": "lid"}


def readable(oid: str) -> str:
    if oid in NAME_HINTS:
        return NAME_HINTS[oid]
    s = re.sub(r"^(doc_same_|doc_|obj_)", "", oid)
    s = re.sub(r"_?\d+$", "", s)
    s = re.sub(r"(?<=[a-z])(?=[A-Z])", " ", s)
    return s.replace("_", " ").strip().lower()


def _num(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool)


# ------------------------------------------------------------------ 阈值收紧 / 放宽
def _shift_box(lo, hi, d):
    return [float(x) + d for x in lo], [float(x) - d for x in hi]


def perturb(expr: Any, strict: bool, resolve) -> Any:
    """返回收紧版（strict=True，更难成立）或放宽版表达式。不带数值阈值的谓词原样返回。"""
    if isinstance(expr, list):
        return [perturb(e, strict, resolve) for e in expr]
    if not isinstance(expr, dict) or len(expr) != 1:
        return expr
    (k, v), = expr.items()
    if k in ("all", "any"):
        return {k: [perturb(e, strict, resolve) for e in v]}
    if k == "not":
        return {"not": perturb(v, not strict, resolve)}
    if not isinstance(v, dict):
        return expr
    a = dict(v)
    s = 1.0 if strict else -1.0

    def get(key, default):
        x = a.get(key, default)
        x = resolve(x) if isinstance(x, str) else x
        return float(x) if _num(x) else None

    if k in ("joint_ge", "joint_le") and get("deg", None) is not None:
        d = get("deg", None)
        m = 0.01 if abs(d) < 1.0 else max(3.0, abs(d) * 0.1)
        a["deg"] = d + s * m if k == "joint_ge" else d - s * m
    elif k == "lifted":
        a["min_cm"] = get("min_cm", 5.0) + s * 1.5
    elif k == "displaced":
        a["min_cm"] = max(0.5, get("min_cm", 3.0) + s * 3.0)
    elif k == "tilted":
        a["min_deg"] = max(1.0, get("min_deg", 30.0) + s * 5.0)
    elif k == "robot_near":
        a["dist_m"] = max(0.05, get("dist_m", 1.0) - s * NAV_MARGIN_M)
    elif k == "facing":
        md = get("max_deg", 15.0)
        a["max_deg"] = max(1.0, md - s * max(3.0, 0.25 * md))
    elif k == "robot_in_polygons":
        a["radius_m"] = max(0.02, get("radius_m", 0.10) - s * 0.08)
    elif k == "near_polygon":
        a["dist_m"] = max(0.0, get("dist_m", 0.5) - s * 0.05)
    elif k in ("near_point",):
        a["dist_m"] = get("dist_m", 1.0) * (0.6 if strict else 1.5)
    elif k == "centered":
        a["max_cm"] = get("max_cm", 3.0) * (0.6 if strict else 1.5)
    elif k == "on_polygon":
        a["gap_cm"] = get("gap_cm", 2.0) * (0.5 if strict else 1.5)
    elif k == "in_local_box":
        lo, hi = resolve(a["lo"]), resolve(a["hi"])
        a["lo"], a["hi"] = _shift_box(lo, hi, 0.01 * s)
    elif k == "fluid_ge":
        mn = get("min", 0.0)
        a["min"] = max(mn * 1.5, mn + 0.03) if strict else mn * 0.5
    elif k == "fluid_le":
        mx = get("max", 1.0)
        a["max"] = mx * 0.5 if strict else min(1.0, mx * 1.5)
    elif k == "coverage_le":
        reg = resolve(a.get("region"))
        if reg != "cloth.pinned":                      # 夹着几只手（0 / 1 / 2）不是连续量，不加余量
            r = get("max_ratio", 0.1)
            a["max_ratio"] = r * 0.7 if strict else r * 1.3 + 0.02
    else:
        return expr
    return {k: a}


# ------------------------------------------------------------------ 检查点描述
def _leaves(expr, out=None):
    out = [] if out is None else out
    if isinstance(expr, list):
        for e in expr:
            _leaves(e, out)
    elif isinstance(expr, dict) and len(expr) == 1:
        (k, v), = expr.items()
        if k in LOGIC:
            _leaves(v, out)
        else:
            out.append((k, v))
    return out


def askable(expr) -> bool:
    return bool(_leaves(expr)) and all(k not in SKIP_PREDS and k in STATEMENTS for k, _ in _leaves(expr))


def _pct(x) -> str:
    return f"{float(x) * 100:.0f}%"


def _g(x) -> str:
    return f"{float(x):g}"


def _joint_phrase(oid: str, part: str, d: float, ge: bool, task_id: str) -> str:
    name = readable(oid)
    if oid in JOINT_PART:                               # 力反馈：瓶盖 / 螺丝 / 罐盖（关节值单位：转角度，滑动米）
        p = JOINT_PART[oid]
        if part != "door" and abs(d) < 1.0:
            return f"the {p} of the {name} has been lifted at least {abs(d) * 100:g} cm off the {name}"
        sense = "clockwise (tightening)" if d < 0 else "counter-clockwise (loosening)"
        return f"the {p} of the {name} has been turned at least {abs(d):g} degrees {sense}"
    if abs(d) < 1.0:                                    # 滑动关节（抽屉）：米
        return f"the {name} drawer is pulled out at least {abs(d) * 100:g} cm" if ge else \
            f"the {name} drawer is pulled out less than {abs(d) * 100:g} cm"
    return f"the {name} door is open at least {abs(d):g} degrees" if ge else \
        f"the {name} door is open less than {abs(d):g} degrees"


def statement(expr, names: Dict[str, str], ctx_task: str = "", neg: bool = False) -> Optional[str]:
    """检查点表达式 → 英文陈述（问“此刻是否成立”）。不认识的谓词返回 None（该检查点不出题）。"""
    if isinstance(expr, list):
        expr = {"all": expr}
    (k, v), = expr.items()
    if k == "all":
        parts = [statement(e, names, ctx_task) for e in v]
        return None if None in parts else " and ".join(parts)
    if k == "any":
        parts = [statement(e, names, ctx_task) for e in v]
        return None if None in parts else " or ".join(parts)
    if k == "not":
        return statement(v, names, ctx_task, neg=True)
    f = STATEMENTS.get(k)
    if f is None:
        return None
    try:
        return f(v or {}, names, neg, ctx_task)
    except (KeyError, TypeError, ValueError):
        return None


def _o(a, names, key="obj"):
    return names[a[key]]


def _st_holding(a, n, neg, t):
    return f"the robot is {'not ' if neg else ''}holding the {_o(a, n)} in a gripper"


def _st_released(a, n, neg, t):
    return f"a robot gripper is touching the {_o(a, n)}" if neg else f"neither robot gripper is touching the {_o(a, n)}"


def _st_lifted(a, n, neg, t):
    c = _g(a.get("min_cm", 5.0))
    if neg:
        return f"the {_o(a, n)} is still near its starting height (raised less than {c} cm)"
    return f"the {_o(a, n)} is lifted at least {c} cm above its starting height"


def _st_displaced(a, n, neg, t):
    c = _g(a.get("min_cm", 3.0))
    if neg:
        return f"the {_o(a, n)} has stayed within {c} cm (horizontally) of where it started"
    return f"the {_o(a, n)} has been moved at least {c} cm (horizontally) from where it started"


def _st_tilted(a, n, neg, t):
    d = _g(a.get("min_deg", 30.0))
    if a.get("absolute"):
        return (f"the {_o(a, n)} is standing upright (tilted less than {d} degrees from vertical)" if neg
                else f"the {_o(a, n)} is tilted at least {d} degrees from vertical")
    return (f"the {_o(a, n)} is not tilted more than {d} degrees compared with how it started" if neg
            else f"the {_o(a, n)} is tilted at least {d} degrees compared with how it started")


def _st_on_polygon(a, n, neg, t):
    return f"the {_o(a, n)} is {'not ' if neg else ''}resting on the target surface"


def _st_near_polygon(a, n, neg, t):
    return f"the {_o(a, n)} is {'not ' if neg else ''}within {float(a.get('dist_m', 0.5)) * 100:g} cm of the target surface"


def _st_near_point(a, n, neg, t):
    return f"the {_o(a, n)} is {'not ' if neg else ''}at its designated spot (within {float(a.get('dist_m', 1.0)) * 100:g} cm)"


def _st_in_local_box(a, n, neg, t):
    rel = "stacked on top of" if "stack" in t else "inside"
    return f"the {_o(a, n)} is {'not ' if neg else ''}{rel} the {_o(a, n, 'frame')}"


def _st_centered(a, n, neg, t):
    return (f"the {n[a['a']]} is {'not ' if neg else ''}centered on the {n[a['b']]} "
            f"(within {_g(a.get('max_cm', 3.0))} cm)")


def _joint_ref(a, n):
    ref = a["joint"]                         # 已解析成 "<物体 id>.<部位>"
    oid, _, part = ref.partition(".")
    return oid, part


def _st_joint_ge(a, n, neg, t):
    oid, part = _joint_ref(a, n)
    s = _joint_phrase(oid, part, float(a["deg"]), True, t)
    return f"it is not the case that {s}" if neg else s


def _st_joint_le(a, n, neg, t):
    oid, part = _joint_ref(a, n)
    d = float(a["deg"])
    if d < 0 or oid in JOINT_PART:                     # 负角度阈值 = 往负方向至少转了 |d|
        s = _joint_phrase(oid, part, d, True, t)
    else:
        s = _joint_phrase(oid, part, d, False, t)
    return f"it is not the case that {s}" if neg else s


def _st_fluid_ge(a, n, neg, t):
    key = a["key"]
    if key == "in_dst":
        c = n.get("@container", "target container")
        s = f"at least {_pct(a['min'])} of the liquid has been poured into the {c}"
    else:
        s = f"the fluid measure '{key}' is at least {_pct(a['min'])}"
    return f"it is not the case that {s}" if neg else s


def _st_fluid_le(a, n, neg, t):
    if a["key"] == "spilled":
        s = f"no more than {_pct(a['max'])} of the liquid has been spilled"
    else:
        s = f"the fluid measure '{a['key']}' is at most {_pct(a['max'])}"
    return f"it is not the case that {s}" if neg else s


def _st_coverage_le(a, n, neg, t):
    reg, r = a["region"], float(a.get("max_ratio", 0.1))
    cloth = n.get("@obj", "towel")
    cont = n.get("@container", "container")
    if reg == "cloth.pinned":
        return f"the robot is {'' if neg else 'not '}holding the {cloth}"
    if reg == "cloth.lift":
        return (f"the {cloth} has been lifted more than {r * 100:g} cm" if neg
                else f"the {cloth} has not been lifted more than {r * 100:g} cm")
    if reg == "cloth.out":
        s = f"at least {_pct(1 - r)} of the {cloth} is inside the {cont}"
    elif reg == "cloth.corner_d":
        s = f"the {cloth} is folded in half (its opposite corners are within {r * 100:g} cm of each other)"
    elif reg == "cloth.area":
        s = f"the {cloth} covers at most {_pct(r)} of the table area it covered when spread out"
    elif reg == "cloth.uncover":
        s = f"the {cloth} covers at least {_pct(1 - r)} of the {cont}'s opening"
    else:
        return None
    return f"it is not the case that {s}" if neg else s


def _st_robot_near(a, n, neg, t):
    return f"the robot is {'not ' if neg else ''}within {_g(a.get('dist_m', 1.0))} m of the {_o(a, n, 'target')}"


def _st_facing(a, n, neg, t):
    return (f"the robot's base is {'not ' if neg else ''}facing the {_o(a, n, 'target')} "
            f"(within {_g(a.get('max_deg', 15.0))} degrees)")


def _st_robot_in_polygons(a, n, neg, t):
    return f"the robot is {'not ' if neg else ''}standing in the marked goal area"


def _st_robot_still(a, n, neg, t):
    return "the robot is moving" if neg else "the robot has stopped moving"


STATEMENTS = {"holding": _st_holding, "released": _st_released, "lifted": _st_lifted, "displaced": _st_displaced,
              "tilted": _st_tilted, "on_polygon": _st_on_polygon, "near_polygon": _st_near_polygon,
              "near_point": _st_near_point, "in_local_box": _st_in_local_box, "centered": _st_centered,
              "joint_ge": _st_joint_ge, "joint_le": _st_joint_le, "fluid_ge": _st_fluid_ge, "fluid_le": _st_fluid_le,
              "coverage_le": _st_coverage_le, "robot_near": _st_robot_near, "facing": _st_facing,
              "robot_in_polygons": _st_robot_in_polygons}
# robot_still（“停下了吗”）单帧图看不出来，不出题（_st_robot_still 留着备查）
OBJ_KEYS = ("obj", "frame", "target", "a", "b")


def resolve_expr(expr, resolve):
    """把表达式里的 $引用 换成实际值（物体 id、"<id>.<部位>"、geo 里的数值），出题文字和余量都用解析后的值。"""
    if isinstance(expr, list):
        return [resolve_expr(e, resolve) for e in expr]
    if isinstance(expr, dict):
        return {k: resolve_expr(v, resolve) for k, v in expr.items()}
    if isinstance(expr, str) and expr.startswith("$"):
        try:
            return resolve(expr)
        except Exception:
            return expr
    return expr


def expr_objects(expr) -> List[str]:
    out = []
    for k, v in _leaves(expr):
        if isinstance(v, dict):
            for key in OBJ_KEYS:
                x = v.get(key)
                if isinstance(x, str) and not x.startswith("$"):
                    oid = x.split(".", 1)[0]
                    if oid not in out:
                        out.append(oid)
            if k in ("joint_ge", "joint_le") and isinstance(v.get("joint"), str):
                oid = v["joint"].split(".", 1)[0]
                if oid not in out:
                    out.append(oid)
    return out


# ------------------------------------------------------------------ 关节阶梯
def joint_ladders(steps: List[dict]) -> Dict[Tuple[str, str], List[float]]:
    """同一关节、同一方向的阈值 ≥ 2 个 → 一道分档题。键 (关节, op)。"""
    lad: Dict[Tuple[str, str], set] = {}
    for st in steps:
        for k, v in _leaves(st.get("expr") or {}):
            if k in ("joint_ge", "joint_le") and isinstance(v, dict) and _num(v.get("deg")):
                lad.setdefault((v["joint"], k), set()).add(float(v["deg"]))
    return {k: sorted(v, key=abs) for k, v in lad.items() if len(v) >= 2}


def ladder_labels(th: List[float]) -> List[str]:
    cm = all(abs(x) < 1.0 for x in th)
    f = (lambda x: f"{abs(x) * 100:g}") if cm else (lambda x: f"{abs(x):g}")
    labels = [f"0-{f(th[0])}"] + [f"{f(a)}-{f(b)}" for a, b in zip(th, th[1:])] + [f"{f(th[-1])}+"]
    return labels


def ladder_question(joint: str, th: List[float]) -> str:
    oid, _, part = joint.partition(".")
    name = readable(oid)
    labels = ", ".join(ladder_labels(th))
    if oid in JOINT_PART:
        sense = "clockwise" if th[0] < 0 else "counter-clockwise"
        return (f"How far has the {JOINT_PART[oid]} of the {name} been turned {sense} from its starting position? "
                f"Choose one: {labels} (degrees).")
    if all(abs(x) < 1.0 for x in th):
        return f"How far is the {name} drawer pulled out? Choose one: {labels} (cm)."
    return f"How far is the {name} door open? Choose one: {labels} (degrees)."


# ------------------------------------------------------------------ 逐帧真值
class CardTruth:
    """离线重放判定卡：逐帧记录每个可出题检查点的（收紧版, 放宽版）取值、关节阶梯、导航距离。"""

    def __init__(self, spec: dict, bindings: dict, contract, task_id: str = ""):
        from bmk.composite import make_judge
        self.spec, self.task_id = spec, task_id
        self.judge = make_judge(spec, {**bindings, "difficulty": bindings.get("difficulty", {})}, contract)
        self.ok = hasattr(self.judge, "trackers")
        self.bindings = bindings
        self.rows: List[dict] = []          # 每帧 {"t", "cp": {step_id: (strict, loose)}, "lad": {...}, "nav": d}
        self.items: List[dict] = []          # 可出题的检查点：{"id", "expr"(已解析), "strict", "loose", "stmt", "objs"}
        self.ladders: Dict[Tuple[str, str], List[float]] = {}
        self.nav_target: Optional[str] = None
        if not self.ok:
            return
        names = {}
        for st in self.judge.steps:
            tr = self.judge.trackers[st["id"]]
            if not askable(st["expr"]):
                continue
            rx = resolve_expr(st["expr"], tr.ctx.resolve)
            objs = expr_objects(rx)
            for o in objs:
                names[o] = readable(o)
            n = dict(names)
            for key in ("obj", "container"):
                if isinstance(bindings.get(key), str):
                    n[f"@{key}"] = readable(bindings[key])
            stmt = statement(rx, n, task_id)
            if not stmt:
                continue
            self.items.append({"id": st["id"], "expr": rx, "stmt": stmt, "objs": objs, "ctx": tr.ctx,
                               "strict": perturb(rx, True, tr.ctx.resolve), "loose": perturb(rx, False, tr.ctx.resolve)})
        rsteps = [{"expr": resolve_expr(st["expr"], self.judge.trackers[st["id"]].ctx.resolve)} for st in self.judge.steps]
        self.ladders = joint_ladders(rsteps)
        for k, v in _leaves([s["expr"] for s in rsteps]):
            if k in ("robot_near", "facing") and isinstance(v, dict) and isinstance(v.get("target"), str):
                self.nav_target = v["target"].split(".", 1)[0]
        if self.nav_target is None and isinstance(bindings.get("mark"), str) and any(
                k == "robot_in_polygons" for k, _ in _leaves([s["expr"] for s in rsteps])):
            self.nav_target = bindings["mark"]

    def _ev(self, expr, ctx) -> Optional[bool]:
        from bmk.predicates import ExprError, eval_expr
        try:
            return bool(eval_expr(expr, ctx))
        except (ExprError, KeyError, TypeError, ValueError, ZeroDivisionError):
            return None

    def run(self, states) -> "CardTruth":
        if not self.ok:
            return self
        j = self.judge
        for s in states:
            j.ctx.push(s)
            if not j.ctx.settled:
                continue
            for tr in j.trackers.values():
                tr.ctx.initial = j.ctx.initial
                tr.ctx.settled = True
            row = {"t": s.t, "cp": {}, "lad": {}, "nav": None}
            for it in self.items:
                row["cp"][it["id"]] = (self._ev(it["strict"], it["ctx"]), self._ev(it["loose"], it["ctx"]))
            ctx0 = self.items[0]["ctx"] if self.items else next(iter(j.trackers.values())).ctx
            for (joint, op), th in self.ladders.items():
                res = []
                for d in th:
                    e = {op: {"joint": joint, "deg": d}}
                    res.append((self._ev(perturb(e, True, ctx0.resolve), ctx0),
                                self._ev(perturb(e, False, ctx0.resolve), ctx0)))
                row["lad"][f"{joint}|{op}"] = res
            if self.nav_target and self.nav_target in s.objects:
                o = s.objects[self.nav_target]
                bx, by, _ = s.robot.base
                row["nav"] = math.hypot(o.pos[0] - bx, o.pos[1] - by)
            self.rows.append(row)
        return self

    # -- 标签 --
    def _window(self, t):
        return [r for r in self.rows if abs(r["t"] - t) <= STABLE_S]

    @staticmethod
    def _label(pair) -> Optional[str]:
        strict, loose = pair
        if strict is True:
            return "yes"
        if loose is False:
            return "no"
        return None

    def checkpoint_labels(self, t) -> Dict[str, str]:
        win = self._window(t)
        if not win:
            return {}
        out = {}
        for it in self.items:
            labs = {self._label(r["cp"].get(it["id"], (None, None))) for r in win}
            if len(labs) == 1 and None not in labs:
                out[it["id"]] = labs.pop()
        return out

    def ladder_labels_at(self, t) -> Dict[str, str]:
        win = self._window(t)
        out = {}
        for key, th in ((f"{j}|{op}", th) for (j, op), th in self.ladders.items()):
            bins = set()
            for r in win:
                res = r["lad"].get(key)
                if not res:
                    bins.add(None)
                    continue
                labs = [self._label(p) for p in res]
                bins.add(None if None in labs else sum(1 for x in labs if x == "yes"))
            if len(bins) == 1 and None not in bins:
                k = bins.pop()
                # 阶梯要单调（过了 60° 一定过了 45°）；不单调说明阈值方向写反了，不出题
                out[key] = ladder_labels(th)[k]
        return out

    def nav_label(self, t) -> Optional[Tuple[str, float]]:
        win = self._window(t)
        ds = [r["nav"] for r in win]
        if not ds or None in ds:
            return None
        labs = set()
        for d in ds:
            lab = None
            for lo, hi, name in NAV_BINS:
                if lo + (NAV_MARGIN_M if lo > 0 else 0) <= d < hi - (NAV_MARGIN_M if hi < 1e8 else 0):
                    lab = name
            labs.add(lab)
        if len(labs) == 1 and None not in labs:
            return labs.pop(), ds[len(ds) // 2]
        return None


# ------------------------------------------------------------------ 出题
def _in_view(oid, st, cam, top=OVERLAY_TOP_PX, need_visible=True) -> bool:
    import numpy as np
    from bmk.offline_qa.generic import hidden_by_overlay
    objs = st.get("objects") or {}
    o = objs.get(oid)
    if not o:
        return False
    vis = st.get("visible")
    if need_visible and vis and oid not in vis:
        return False
    aabb = np.asarray(o.get("aabb") or [o["pos"], o["pos"]], float)
    c = cam.project((aabb[0] + aabb[1]) / 2)
    return c is not None and cam.inside(c) and not hidden_by_overlay(c[0], c[1], top, cam.K["width"], cam.K["height"])


def load_truth(m: dict, states_ws, code: Path, control_hz=None) -> Optional[CardTruth]:
    from bmk.composite import load_any_spec
    from bmk.contract import AssetContract
    if not m.get("spec") or not m.get("contract"):
        return None
    spec = load_any_spec(code / m["spec"])
    if "steps" not in spec:
        return None
    contract = AssetContract.load(code / m["contract"])
    if control_hz:
        contract.control_hz = float(control_hz)
    return CardTruth(spec, m.get("bindings") or {}, contract, m.get("task_id") or m.get("task", "")).run(states_ws)


def items(truth: CardTruth, st: dict, cam, m: dict, base_id: str) -> List[dict]:
    if truth is None or not truth.ok:
        return []
    from bmk.offline_qa.generic import overlay_top_px
    t = st["t"]
    instr = m.get("instruction") or ""
    top = overlay_top_px(instr, cam.K["width"], cam.K["height"])
    pre = f'The robot was given this task: "{instr}". ' if instr else ""
    out = []
    labs = truth.checkpoint_labels(t)
    for it in truth.items:
        if it["id"] not in labs:
            continue
        b = m.get("bindings") or {}
        # 毛巾 / 液体（coverage、fluid 谓词，不带物体参数）：看绑定的物体和容器。毛巾是布料，钩子的 visible 列表里
        # 没有它（12-07 查参考解回合），这类只要求投影在画面里
        objs = it["objs"] or [b[k] for k in ("obj", "container") if isinstance(b.get(k), str)]
        if not objs or not all(_in_view(o, st, cam, top, need_visible=bool(it["objs"])) for o in objs[:2]):
            continue
        key = re.sub(r"\W", "", it["id"])[:16]
        out.append({"type": "checkpoint_state", "question": f"{pre}Looking at this image from the robot's head camera, "
                    f"is the following true right now: {it['stmt']}? Answer yes or no.", "answer_format": "choice",
                    "choices": ["yes", "no"], "gt": {"answer": labs[it["id"]], "checkpoint": it["id"]},
                    "checkpoint": it["id"], "id": f"{base_id}_cp{key}"})
    for key, lab in truth.ladder_labels_at(t).items():
        joint, op = key.split("|")
        oid = joint.split(".", 1)[0]
        if not _in_view(oid, st, cam, top):
            continue
        th = truth.ladders[(joint, op)]
        out.append({"type": "joint_bin", "question": ladder_question(joint, th), "answer_format": "choice",
                    "choices": ladder_labels(th), "gt": {"answer": lab, "joint": joint}, "object": oid,
                    "id": f"{base_id}_jb{re.sub(r'[^A-Za-z0-9]', '', joint + op)[:20]}"})
    nv = truth.nav_label(t)
    if nv and truth.nav_target and _in_view(truth.nav_target, st, cam, top):
        lab, d = nv
        name = readable(truth.nav_target)
        out.append({"type": "nav_distance_bin", "question": f"How far is the robot (its base) from the {name}? "
                    f"Choose one: {', '.join(b[2] for b in NAV_BINS)}.", "answer_format": "choice",
                    "choices": [b[2] for b in NAV_BINS], "gt": {"answer": lab, "dist_m": round(d, 2)},
                    "object": truth.nav_target, "id": f"{base_id}_nd"})
    return out


def card_key_times(truth: Optional[CardTruth]) -> List[float]:
    """检查点谓词翻转的时刻（取翻转前后 1.5 s），让题目覆盖“刚做到 / 还没做到”两边，而不只是均匀取样。"""
    if truth is None or not truth.rows:
        return []
    ts = []
    prev = {}
    for r in truth.rows:
        for k, pair in r["cp"].items():
            lab = CardTruth._label(pair)
            if lab is None:
                continue
            if k in prev and prev[k] != lab:
                ts += [r["t"] - 1.5, r["t"] + 1.5]
            prev[k] = lab
    return ts
