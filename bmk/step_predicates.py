"""子任务 / 任务卡的 goal、failure_tags 里引用检查点的谓词（由 CompositeJudge 提供状态）。"""
from __future__ import annotations

from .predicates import PREDICATES, EvalContext, ExprError


def _judge(ctx: EvalContext):
    j = getattr(ctx, "composite", None)
    if j is None:
        raise ExprError("step_ok / step_done / step_lost 只能用在子任务、任务卡里")
    return j


def step_ok(ctx: EvalContext, id: str) -> bool:
    """该检查点的谓词此刻成立（不要求已保持够 hold_s）。"""
    return _judge(ctx).step_value(id, ctx)


def step_done(ctx: EvalContext, id: str) -> bool:
    """该检查点到此刻为止达成过（保持够了 hold_s）。"""
    t = _judge(ctx).trackers[id].first_t
    return t is not None and t <= ctx.now.t + 1e-9


def step_lost(ctx: EvalContext, id: str) -> bool:
    """该检查点达成后在持续期内丢失过（如抓起后、放下前掉了）。"""
    j = _judge(ctx)
    return any(l["step"] == id and l["t"] <= ctx.now.t + 1e-9 for l in j.losses)


def group_ok(ctx: EvalContext, id: str, step: str = None) -> bool:
    """foreach / sub 展开出来的同一组检查点此刻全部成立（如“每件商品都在篮子里”）。step 限定组内哪一个子检查点。
    组为空（列表参数没有元素）时为假。"""
    j = _judge(ctx)
    steps = j.group_steps(id, step)
    return bool(steps) and all(j.step_value(st["id"], ctx) for st in steps)


def group_done(ctx: EvalContext, id: str, step: str = None) -> bool:
    j = _judge(ctx)
    steps = j.group_steps(id, step)
    return bool(steps) and all(j.trackers[st["id"]].first_t is not None
                               and j.trackers[st["id"]].first_t <= ctx.now.t + 1e-9 for st in steps)


_new = {"step_ok": step_ok, "step_done": step_done, "step_lost": step_lost, "group_ok": group_ok, "group_done": group_done}
assert not (set(_new) & set(PREDICATES)), "检查点谓词与已有谓词重名"
PREDICATES.update(_new)
