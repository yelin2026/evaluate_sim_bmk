"""前置条件满足后才开始计时的原子操作判定（2026-11-23 用户定）。

原子操作卡按“一张卡 = 一个回合、回合从前置状态开始”设计，t_max 指满足前置条件之后的用时。
把原子卡套到一个多步长回合上（如先抓再放）时，各张卡的时钟不能都从回合开始算：
上架卡应该从“物体已经在手里”那一刻起算。

做法：
- 前置条件取规格卡 init 里“物体状态”类步骤的核对表达式（plan_init 给出的 check）：holding、joint_state、place、fill_container。
  不含 robot_pose（站位是导航那一步的事；底盘固定的场景里站位可能永远对不上）；跳过 optional 和有 blocker 的步骤。
- 没有可用前置条件的卡：和 AtomJudge 完全一样，从回合开始计时。
- 有前置条件的卡：场景落稳后，前置条件第一次全部成立的那一帧记为起点 t0；从这帧起把状态时间平移 −t0 喂给 AtomJudge，
  初始状态取这一帧（不再等落稳）。之后前置条件不再要求一直成立（比如上架时松手是正常的）。
- 前置条件始终没满足：结论记为 not_started（这张卡在这个回合里没被执行），不是失败。
对外的时间（first_achieved_t、事件时刻、done_t）都换回回合时间，并给出 started_t。

起点有三种（start 参数），默认按业界做法（2026-11-23 用户定“按业界方式”）：
- "settle"：场景落稳那一刻（单张卡 = 一个回合时的“回合开始”；落稳前约 1 s 不计入，类似 LIBERO 评测开头空等的几步）。
- "at"：从给定时刻 start_at 起（多张原子卡串成一条链时，第 k 张从第 k−1 张判成功的时刻起，同 CALVIN / Genie Sim ADER；
  start_at=None 表示上一步没完成，这张卡不开始，记 not_started）。
- "precondition"：前置条件第一次全部成立的那一刻（本模块最早的做法，保留为可选）。
"""
from __future__ import annotations

import dataclasses
from typing import Any, Dict, List, Optional

from .contract import AssetContract
from .init import plan_init
from .judge import AtomJudge
from .predicates import EvalContext, eval_expr
from .state import WorldState
from bmk.tmax import effective as _tmax

GATE_OPS = ("holding", "joint_state", "place", "fill_container")


def start_conditions(spec: Dict[str, Any], bindings: Dict[str, Any], contract: AssetContract,
                     ops=GATE_OPS) -> List[Dict[str, Any]]:
    """规格卡 init 里能当“开始计时条件”的核对表达式。"""
    out = []
    for st in plan_init(spec, bindings, contract):
        if st.op in ops and not st.optional and st.blocker is None and st.check:
            out.append(st.check)
    return out


class GatedAtomJudge:
    def __init__(self, spec: Dict[str, Any], bindings: Dict[str, Any], contract: AssetContract, ops=GATE_OPS,
                 start: str = "precondition", start_at: Optional[float] = None):
        self.spec, self.bindings, self.contract = spec, bindings, contract
        self.start, self.start_at = start, start_at
        self.gate = start_conditions(spec, bindings, contract, ops) if start == "precondition" else []
        if start == "precondition" and not self.gate:
            self.start = "settle"                       # 没有物体类前置条件：从落稳（回合开始）算
        self.pre = EvalContext(bindings, contract)      # 落稳检测和前置条件都在这里判
        self.started_t: Optional[float] = None
        self.started_step: Optional[int] = None
        self.done_t: Optional[float] = None
        self.judge: Optional[AtomJudge] = None
        self.t_max, self.t_hold = _tmax(float(spec["t_max"])), float(spec["t_hold"])

    # ---- 喂帧 ----
    def step(self, s: WorldState) -> bool:
        if self.judge is None:
            self.pre.push(s)
            if not self.pre.settled or not self._triggered(s):
                return False
            self.started_t = s.t
            self.started_step = s.step
            self.judge = AtomJudge(self.spec, self.bindings, self.contract)
            self.judge.ctx.settled = True                  # 起点之前的落稳已经由 self.pre 处理过
            self.judge.ctx.initial = self._shift(s)
        done = self.judge.step(self._shift(s))
        if done and self.done_t is None:
            self.done_t = s.t           # 判定结束的回合时刻（之后 observe() 继续喂帧也不变）
        return done

    def _triggered(self, s: WorldState) -> bool:
        if self.start == "settle":
            return True
        if self.start == "at":
            return self.start_at is not None and s.t >= self.start_at - 1e-9
        return all(bool(eval_expr(g, self.pre)) for g in self.gate)

    @property
    def waiting_for(self) -> str:
        """还没开始时在等什么（给可视化用）。"""
        if not self.pre.settled:
            return "settle"
        if self.start == "at":
            return "previous_failed" if self.start_at is None else "previous"
        return "precondition"

    def platform_finished(self) -> None:
        """平台判完成、当场结束回合：转给内部的 AtomJudge（还没开始的卡不受影响，仍记 not_started）。"""
        if self.judge is not None:
            self.judge.platform_finished()

    def observe(self, s: WorldState) -> None:
        """判定结束后继续喂帧（只为可视化里显示判据当前值，不影响结论）。"""
        if self.judge:
            self.judge.ctx.push(self._shift(s))
        else:
            self.pre.push(s)

    def _shift(self, s: WorldState) -> WorldState:
        if not self.started_t:
            return s
        step = None if s.step is None or self.started_step is None else s.step - self.started_step
        return dataclasses.replace(s, t=round(s.t - self.started_t, 6), step=step)

    # ---- 状态（回合时间） ----
    @property
    def started(self) -> bool:
        return self.judge is not None

    @property
    def done(self) -> bool:
        return bool(self.judge and self.judge.done)

    @property
    def success(self) -> bool:
        return bool(self.judge and self.judge.success)

    @property
    def end_reason(self) -> Optional[str]:
        return self.judge.end_reason if self.judge else None

    @property
    def seg_start(self) -> Optional[float]:
        if not self.judge or self.judge.seg_start is None:
            return None
        return self.judge.seg_start + (self.started_t or 0.0)

    @property
    def ctx(self) -> EvalContext:
        return self.judge.ctx if self.judge else self.pre

    @property
    def events(self) -> List[dict]:
        if not self.judge:
            return []
        off = self.started_t or 0.0
        return [{**e, "t": round(e["t"] + off, 3)} for e in self.judge.events]

    def gate_status(self) -> List[tuple]:
        """[(前置条件表达式, 当前是否成立)]，给可视化用。"""
        out = []
        for g in self.gate:
            try:
                out.append((g, bool(eval_expr(g, self.pre))))
            except Exception:
                out.append((g, None))
        return out

    def result(self) -> Dict[str, Any]:
        if self.judge is None:
            why = "previous_step_failed" if self.start == "at" and self.start_at is None else "precondition_not_met"
            return {"atom": self.spec["id"], "spec_version": self.spec["version"], "success": False,
                    "end_reason": "not_started", "started_t": None, "first_achieved_t": None, "hold_s": 0.0,
                    "transient_success": False, "end_t": None, "metrics": {}, "failure_tags": ["not_started", why],
                    "violations": [], "push_events": 0, "loose_disturbed_events": 0,
                    "start_conditions": self.gate}
        r = self.judge.result()
        off = self.started_t or 0.0
        if r.get("first_achieved_t") is not None:
            r["first_achieved_t"] = round(r["first_achieved_t"] + off, 3)
        if self.done_t is not None:
            r["end_t"] = round(self.done_t, 3)
        elif r.get("end_t") is not None:
            r["end_t"] = round(r["end_t"] + off, 3)
        r["violations"] = [{**e, "t": round(e["t"] + off, 3)} for e in r.get("violations", [])]
        r["started_t"] = self.started_t
        r["start_mode"] = self.start
        r["start_conditions"] = self.gate
        return r
