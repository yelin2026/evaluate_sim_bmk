"""原子操作判定器：成功 = J1 谓词达成 ∧ J2 在 t_max 内 ∧ J3 连续保持 t_hold ∧ J4 无违规。

用法：每个判定周期（≥ 20 Hz）调用 step(state)，回合结束调用 result()。
判定器只读 WorldState，不碰引擎，因此同一套代码可用于在线评测、录制回放和单元测试。
"""
from __future__ import annotations

from typing import Any, Dict, List, Optional

from .contract import AssetContract
from .monitors import build_monitors
from .predicates import EvalContext, eval_expr, warm_scans
from .related import spec_related
from .state import WorldState
from bmk.tmax import effective as _tmax

_LOGIC = {"all", "any", "not"}


def _answer_only(expr) -> bool:
    """判据表达式里的谓词是否全是作答类（answer_eq、answered、facts_match …、truth_is）。"""
    from .answers import ANSWER_PREDICATES
    if isinstance(expr, list):
        return all(_answer_only(x) for x in expr)
    if not isinstance(expr, dict) or len(expr) != 1:
        return False
    (k, v), = expr.items()
    if k in _LOGIC:
        return _answer_only(v)
    return k in ANSWER_PREDICATES or k == "truth_is"


def related_ids(ctx, refs) -> set:
    """related 里的参数解析成物体 id；参数是物体列表（object_list）时展开成每个成员（2026-11-30 能力冒烟 BMK：
    原来 ctx.obj 对列表参数直接报错，计数类任务只能不写 related，抓起的物体就被 knock_over 误判）。"""
    out = set()
    for r in refs:
        v = ctx.resolve(r)
        out.update(ctx.obj(x) for x in v) if isinstance(v, (list, tuple)) else out.add(ctx.obj(r))
    return out


class AtomJudge:
    def __init__(self, spec: Dict[str, Any], bindings: Dict[str, Any], contract: AssetContract):
        self.spec = spec
        self.t_max = _tmax(float(spec["t_max"]))
        # J2 时限按控制步数计（2026-11-23 用户定）：规格卡里 t_max 仍写秒，按契约的 control_hz 换成步数，
        # 状态里有 step（钩子数的控制步）时用 step / control_hz 当“时限时钟”；模型推理多慢都不占时限。
        # 没有 step（旧录像、合成轨迹）或契约没写 control_hz 时，退回仿真时间。J3 保持、去抖仍用仿真（物理）时间。
        self.control_hz = getattr(contract, "control_hz", None)
        self.steps_used: Optional[int] = None
        self.t_hold = float(spec["t_hold"])
        self.debounce = float(spec.get("debounce_s", 0.1))
        self.ctx = EvalContext(bindings=bindings, contract=contract)
        related = related_ids(self.ctx, spec_related(spec, bindings))   # 没写 related 键 → 全部物体参数（bmk/related.py）
        self.monitors = build_monitors(spec["violations"], related)

        self.done = False
        self.success = False
        self.end_reason: Optional[str] = None
        self.first_achieved_t: Optional[float] = None
        self.seg_start: Optional[float] = None     # 当前保持段起点
        self.last_true_t: Optional[float] = None
        self.max_hold = 0.0
        self.transient = False                    # 达成过但没保持够就中断
        self.events: List[dict] = self.ctx.events  # 与谓词 event() 共用
        # 只产生信息的卡（没有违规监控、成功判据只看提交的答案）不等场景落稳：答案和物体滑没滑停无关。
        # 2026-11-24 实测：Agent 0.2 s 就交了答案并结束回合，market_00 购物车里的瓶子 0.6 s 时还没落稳，整回合一帧没判。
        self.info_only = not spec["violations"] and _answer_only(spec["success"])
        self.platform_end = False                 # 平台（Genie Sim）判完成、当场结束了回合
        self.hold_truncated = False               # 判成功时保持时间被平台截断

    # ------------------------------------------------------------------
    def step(self, s: WorldState) -> bool:
        """喂入一帧；返回回合是否已结束（可提前停止仿真）。"""
        if self.done:
            return True
        self.ctx.push(s)
        t = s.t
        el = self.elapsed(s)          # 时限时钟：控制步 / control_hz，或仿真时间
        if not self.ctx.settled and not self.info_only:   # 场景还在落稳：物体的移动不是被测模型造成的，先不判
            return False

        # 失败标签里的 ever / always 每帧增量求值（回合比 history 上限长时，结束时回看会漏掉开头）
        for tag in (self.spec.get("failure_tags") or {}).values():
            if "when" in tag:
                warm_scans(tag["when"], self.ctx)

        # J4：违规事件
        for m in self.monitors:
            for ev in m.update(self.ctx):
                self.events.append(ev)
                if ev["fatal"]:
                    return self._finish(False, f"violation:{ev['type']}")

        # J1 + 去抖动：谓词变假不到 debounce 秒，视为仍然成立
        # stable 不给 window_s 时以保持段起点为基准，从而和 J3 合成一条“保持期间位移 < 阈值”
        self.ctx.hold_anchor_t = self.seg_start
        raw = bool(eval_expr(self.spec["success"], self.ctx))
        if raw:
            self.last_true_t = t
            if self.seg_start is None and el <= self.t_max + 1e-9:   # J2：保持段必须在时限内开始
                self.seg_start = t
                if self.first_achieved_t is None:
                    self.first_achieved_t = t
        elif self.seg_start is not None and t - self.last_true_t >= self.debounce:
            self.max_hold = max(self.max_hold, self.last_true_t - self.seg_start)
            self.seg_start = None
            self.transient = True

        # 提前判失败（答错、动作前没追问等）：成功检查之后再看，保证同一帧既成功又触发时按成功计
        if self.seg_start is None:
            for name, cond in (self.spec.get("fail_fast") or {}).items():
                if eval_expr(cond, self.ctx):
                    return self._finish(False, f"fail:{name}")

        # J3：保持够了即成功
        if self.seg_start is not None:
            held = (self.last_true_t if not raw else t) - self.seg_start
            self.max_hold = max(self.max_hold, held)
            if held >= self.t_hold - 1e-9:
                return self._finish(True, "success")
        elif el > self.t_max:
            return self._finish(False, "timeout")
        return False

    def elapsed(self, s: WorldState) -> float:
        if self.control_hz and s.step is not None:
            self.steps_used = s.step
            return s.step / float(self.control_hz)
        return s.t

    @property
    def clock(self) -> str:
        return "control_steps" if self.control_hz and self.steps_used is not None else "sim_time"

    def _finish(self, ok: bool, reason: str) -> bool:
        self.done, self.success, self.end_reason = True, ok, reason
        return True

    def platform_finished(self) -> None:
        """平台自己判完成、当场结束回合时调用（Genie Sim 检查树根节点 FINISHED；与 CompositeJudge 同名同口径，
        2026-11-23 用户定）：成功判据此刻成立、只是保持时间被截断，判成功（end_reason = success_platform_end，
        记 hold_truncated）。已经判完（成功 / 违规 / 超时）的不改；此刻判据不成立的照常按回合提前结束处理。"""
        self.platform_end = True
        if self.done or not self.ctx.history or self.seg_start is None:
            return
        if self.last_true_t is None or self.ctx.now.t - self.last_true_t > 1e-6:
            return
        self.hold_truncated = (self.ctx.now.t - self.seg_start) < self.t_hold - 1e-9
        self._finish(True, "success_platform_end")

    # ------------------------------------------------------------------
    def result(self) -> Dict[str, Any]:
        if not self.done:
            self._finish(False, "episode_ended")   # 仿真提前停了，按失败处理
        tags: List[str] = []
        if not self.success:
            tags.append(self.end_reason)
            kind = "violation" if self.end_reason.startswith(("violation:", "fail:")) else "timeout"
            if self.ctx.history:
                for name, tag in self.spec["failure_tags"].items():
                    if kind not in tag.get("applies_to", ["timeout", "violation"]):
                        continue
                    if "when" in tag and eval_expr(tag["when"], self.ctx):
                        tags.append(name)
        metrics = {}
        if self.ctx.history:
            for k, e in (self.spec.get("metrics") or {}).items():
                v = eval_expr(e, self.ctx)
                metrics[k] = None if v is None else round(float(v), 4)
        return {
            "atom": self.spec["id"],
            "spec_version": self.spec["version"],
            "success": self.success,
            "end_reason": self.end_reason,
            "first_achieved_t": self.first_achieved_t,
            "hold_s": round(self.max_hold, 3),
            "transient_success": self.transient and not self.success,
            "end_t": round(self.ctx.now.t, 3) if self.ctx.history else None,
            "metrics": metrics,
            "failure_tags": tags,
            "violations": [e for e in self.events if e["fatal"]],
            "push_events": sum(1 for e in self.events if e["type"] == "push"),
            "clock": self.clock,
            "platform_end": self.platform_end,
            "hold_truncated": self.hold_truncated,
            "steps_used": self.steps_used,
            "t_max_steps": round(self.t_max * self.control_hz) if self.control_hz else None,
            "loose_disturbed_events": sum(1 for e in self.events if e["type"] == "loose_disturbed"),
        }
