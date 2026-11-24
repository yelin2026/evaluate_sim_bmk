"""前置状态初始化（规格卡的 init）：与引擎无关的部分。

分三步，只有第 2 步依赖引擎：
1. plan_init：把规格卡 init 里的 $引用、难度参数、契约属性解析成具体步骤（物体 id、关节号、目标角度、站位距离）。
   契约或引擎暂时做不到的步骤带 blocker 说明原因，不静默跳过。
2. 适配层按步骤执行（Genie Sim 见 adapters/geniesim_hook.py）。站位、抓持摆放的几何计算在本文件，适配层只管读写引擎。
3. check_init：初始化完成、物理稳定后，按每步的 check 表达式逐条核对前置状态是否真的达成，
   写进判定记录。没达成的回合是“场景无效”，不能算到模型头上。
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

from .contract import AssetContract
from .predicates import EvalContext, ExprError, eval_expr
from .state import AABB, WorldState

OPS = ("robot_pose", "joint_state", "holding", "place", "fill_container")

# 核对容差
STANCE_TOL_M = 0.05
FACING_TOL_DEG = 15.0
JOINT_TOL_DEG = 3.0
JOINT_TOL_M = 0.01


@dataclass
class InitStep:
    op: str
    args: Dict[str, Any]                  # 解析后的参数：物体 id、目标值等
    optional: bool = False                # 规格卡写了 optional：做不到就跳过，不影响回合有效性
    check: Optional[Dict[str, Any]] = None   # 初始化后核对用的表达式；None 表示无法自动核对
    blocker: Optional[str] = None         # 现在做不到的原因（缺契约标注 / 引擎能力）；None 表示可执行
    ignored: List[str] = field(default_factory=list)   # 解析了但适配层暂不处理的参数（如摆放姿态、紧密度）

    def to_dict(self) -> Dict[str, Any]:
        return {"op": self.op, "args": self.args, "optional": self.optional, "check": self.check,
                "blocker": self.blocker, "ignored": self.ignored}


# ---------------- 1. 解析 ----------------
def plan_init(spec: Dict[str, Any], bindings: Dict[str, Any], contract: AssetContract,
              seed: int = 0) -> List[InitStep]:
    ctx = EvalContext(bindings, contract)
    rng = random.Random(seed)
    steps = []
    for raw in spec.get("init") or []:
        (op, params), = raw.items()
        params = dict(params or {})
        if op not in OPS:
            raise ExprError(f"{spec['id']}: 未知的 init 操作 {op}")
        try:
            args = {k: _res(ctx, v) for k, v in params.items()}
        except (ExprError, KeyError) as e:
            raise ExprError(f"{spec['id']}: init.{op} 参数解析失败：{e}") from None
        optional = bool(args.pop("optional", False))
        step = InitStep(op, args, optional)
        globals()[f"_plan_{op}"](step, contract, rng)
        if step.op != "skip":
            steps.append(step)
    return steps


def _res(ctx: EvalContext, v: Any) -> Any:
    if isinstance(v, list):
        return [_res(ctx, x) for x in v]
    return ctx.resolve(v)


def _plan_robot_pose(step: InitStep, contract: AssetContract, rng: random.Random) -> None:
    a = step.args
    d = a.pop("dist", 0.5)
    lo, hi = (float(d[0]), float(d[1])) if isinstance(d, list) else (float(d), float(d))
    a["dist_m"] = round(rng.uniform(lo, hi), 3)
    a["dist_range_m"] = [lo, hi]
    a["offset_m"] = float(a.pop("offset_cm", 0) or 0) / 100
    a.setdefault("facing", True)
    for k in ("still", "target_in_view"):
        if k in a:
            step.ignored.append(k)
    checks = [{"robot_dist_in": {"target": a["near"], "min_m": lo - STANCE_TOL_M, "max_m": hi + STANCE_TOL_M}}]
    if a["facing"] and not a["offset_m"]:
        checks.append({"facing": {"target": a["near"], "max_deg": FACING_TOL_DEG}})
    step.check = {"all": checks}


def _plan_joint_state(step: InitStep, contract: AssetContract, rng: random.Random) -> None:
    a = step.args
    target = a["target"]
    oid, _, part = target.partition(".")
    inst = contract.instances.get(oid)
    if inst is None:
        step.blocker = f"契约里没有 {oid}"
        return
    pinfo = inst.parts.get(part) if part else None
    if pinfo is None or pinfo.get("joint_index") is None:
        step.blocker = f"契约里 {target} 没有标 joint_index"
        return
    unit = pinfo.get("unit", "deg")
    v = a["value"]
    if isinstance(v, bool) or v in ("on", "off"):
        step.blocker = f"{target} 是开关量（{v}），适配层还不支持设置开关状态"
        return
    if v == "open":
        val = a.get("deg", pinfo.get("open_deg"))
        if val is None:
            step.blocker = f"{target} 要求打开，但没给角度，契约里也没有 open_deg"
            return
    elif v == "closed":
        val = 0.0
    else:
        val = v
    a.update(obj=oid, part=part, joint_index=int(pinfo["joint_index"]), target_value=float(val), unit=unit)
    tol = JOINT_TOL_M if unit == "m" else JOINT_TOL_DEG
    step.check = {"joint_near": {"joint": target, "value": float(val), "tol": tol}}


def _plan_holding(step: InitStep, contract: AssetContract, rng: random.Random) -> None:
    a = step.args
    oid, _, part = a["obj"].partition(".")
    if a.pop("optional_fixture", False):
        step.optional = True   # “可以用夹具代替手”：夹具不在场景里时这一步可省
    if oid not in contract.instances:
        step.blocker = f"契约里没有 {oid}"
        return
    if part:
        if part not in contract.instances[oid].parts:
            step.blocker = f"契约里 {oid} 没有标注部位 {part}"
            return
        step.blocker = f"握持部位（{part}）需要部位的抓取位姿标注，适配层还不支持"
    step.ignored = [k for k in ("grasp", "mode") if k in a]   # 抓法类型暂不区分；yaw_offset_deg 由适配层处理
    step.check = {"holding": {"obj": a["obj"], "hand": a["hand"]}}


def _plan_place(step: InitStep, contract: AssetContract, rng: random.Random) -> None:
    a = step.args
    obj = a["obj"]
    oid = obj.split(".", 1)[0]
    known = {"obj", "on", "in"}
    step.ignored = [k for k in a if k not in known]
    if oid not in contract.instances:
        step.blocker = f"{obj} 不是契约里的物体，需要场景生成器（障碍物、地形、污渍等）"
        return
    if "in" in a:
        step.check = {"inside": {"a": obj, "b": a["in"], "ratio": 0.9}}
        return
    if "on" in a:
        surf = contract.surfaces.get(a["on"])
        if surf is None:
            step.blocker = f"契约 surfaces 里没有支撑面 {a['on']}"
            return
        a["surface"] = surf
        step.check = {"on": {"a": obj, "b": surf}}
        return
    if "hang_on" in a:
        step.blocker = "挂钩摆放需要挂孔 / 钩杆标注，适配层还不支持"
        return
    step.blocker = "place 既没有 on 也没有 in，不知道放到哪"


def _plan_fill_container(step: InitStep, contract: AssetContract, rng: random.Random) -> None:
    a = step.args
    if int(a["count"]) <= 0:
        step.op = "skip"   # 难度档为 0 件时这一步不存在
        return
    if not contract.fillers:
        step.blocker = "契约里没有 fillers（往容器里预放的填充商品）"
        return
    a["fillers"] = contract.fillers[: int(a["count"])]
    if len(a["fillers"]) < int(a["count"]):
        step.blocker = f"契约 fillers 只有 {len(contract.fillers)} 件，不够 {a['count']} 件"
        return
    step.check = {"inside_count_ge": {"objs": a["fillers"], "container": a["container"], "n": int(a["count"])}}


# ---------------- 2. 几何（适配层调用） ----------------
def stance_pose(target: AABB, from_xy: Tuple[float, float], dist_m: float,
                offset_m: float = 0.0) -> Tuple[float, float, float]:
    """站位：底座放在“目标 → 当前底座”方向上、离目标包围盒 dist_m 处，朝向目标。

    保持机器人原来所在的那一侧（场景布局决定了能站哪），只调距离和朝向；offset_m 为横向偏移（左正）。
    距离按底座原点到包围盒最近点算（和 robot_dist 一致），偏移时也严格等于 dist_m。返回 (x, y, yaw°)。
    """
    cx, cy, _ = target.center()
    dx, dy = from_xy[0] - cx, from_xy[1] - cy
    n = math.hypot(dx, dy)
    ux, uy = (dx / n, dy / n) if n > 1e-6 else (-1.0, 0.0)
    nx, ny = -uy, ux                     # u 的左法向，横向偏移方向

    def gap(r):                          # 底座在 r 处时到包围盒最近点的水平距离
        x, y = cx + ux * r + nx * offset_m, cy + uy * r + ny * offset_m
        return math.hypot(max(target.lo[0] - x, 0.0, x - target.hi[0]), max(target.lo[1] - y, 0.0, y - target.hi[1]))

    lo, hi = 0.0, math.hypot(target.hi[0] - target.lo[0], target.hi[1] - target.lo[1]) + dist_m + 1.0
    for _ in range(60):                  # gap 随 r 单调不减，二分求 gap(r) = dist_m
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if gap(mid) < dist_m else (lo, mid)
    x, y = cx + ux * hi + nx * offset_m, cy + uy * hi + ny * offset_m
    yaw = math.degrees(math.atan2(cy - y, cx - x))
    return x, y, yaw


def hold_placement(obj_pos, obj_aabb: AABB, grip_center) -> Tuple[float, float, float]:
    """把物体平移到包围盒中心与夹爪中心重合的位置，返回新的物体位置（姿态不变）。"""
    c = obj_aabb.center()
    return tuple(p + g - cc for p, g, cc in zip(obj_pos, grip_center, c))


# ---------------- 3. 核对 ----------------
def check_init(steps: List[InitStep], bindings: Dict[str, Any], contract: AssetContract,
               state: WorldState) -> Dict[str, Any]:
    """返回 {status, steps}。status：ok / partial（只有可选步骤没做成）/ invalid（必需步骤没做成或被阻塞）。"""
    ctx = EvalContext(bindings, contract)
    ctx.push(state)
    rows, status = [], "ok"
    for s in steps:
        row = {"op": s.op, "args": s.args, "optional": s.optional}
        if s.blocker:
            row.update(ok=False, reason=f"blocked: {s.blocker}")
        elif s.check is None:
            row.update(ok=None, reason="无法自动核对")
        else:
            try:
                row["ok"] = bool(eval_expr(s.check, ctx))
            except (ExprError, KeyError) as e:
                row.update(ok=False, reason=f"核对出错：{e}")
        if row["ok"] is False:
            if not s.optional:
                status = "invalid"
            elif status == "ok":
                status = "partial"
        rows.append(row)
    return {"status": status, "steps": rows}
