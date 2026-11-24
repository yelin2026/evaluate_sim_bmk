"""运行器施加的测试（probe）：如“握住提手后给篮子加 5 N 向下的拉力 1 秒，看会不会脱手”。

规格卡 probes: 段定义（BMK_PROBES 环境变量可以补充 / 覆盖，JSON 同结构）：

    probes:
      handle_pull_5n:
        obj: $obj                                   # 受力物体（部位引用取它所属的物体）
        when: {holding: {obj: $obj.handle}}         # 触发条件，连续成立 settle_s 秒后开始施力
        settle_s: 0.5
        force_n: 5                                  # 可以写 $difficulty.partner_force_n
        dir: [0, 0, -1]                             # 世界系方向；缺省竖直向下
        duration_s: 1.0
        pass: {holding: {obj: $obj.handle}}         # 施力结束时要成立的条件；缺省 true
        max_slip_cm: 2                              # 施力期间物体相对握着它的夹爪最多滑多少；不写不判

结果写进 WorldState.probes[名称]：施力结束时 pass 成立且滑移不超限为 true，否则 false；还没测完时没有这个键（谓词 probe 判不成立）。
触发条件断开后重新成立会再测一次，结果以最近一次为准（模型可以重新抓好再测），每次都记进 log。

和仿真器无关：ProbeRunner.step(state) 按 20 Hz 判定帧推进，返回当前要施加的力 [(物体 id, 力向量 N)]；
适配层在每个物理步把力加到刚体上（Genie Sim：geniesim_hook 用 PhysX apply_force_at_pos）。
"""
from __future__ import annotations

import json
import math
import os
from typing import Any, Dict, List, Optional, Tuple

from .predicates import EvalContext, eval_expr

RAMP_S = 0.1       # 力在 0.1 s 内从 0 加到设定值，避免冲击


class _Probe:
    def __init__(self, name: str, d: dict, ctx: EvalContext):
        self.name = name
        self.d = d
        self.ctx = ctx
        ref = ctx.resolve(d.get("obj", "$obj"))
        self.obj = str(ref).split(".", 1)[0]
        self.when = d.get("when")
        self.settle_s = float(d.get("settle_s", 0.5))
        self.force_n = float(ctx.resolve(d.get("force_n", 5.0)))
        v = [float(x) for x in d.get("dir", [0, 0, -1])]
        n = math.sqrt(sum(x * x for x in v)) or 1.0
        self.dir = [x / n for x in v]
        self.duration_s = float(d.get("duration_s", 1.0))
        self.pass_expr = d.get("pass")
        self.max_slip_cm = d.get("max_slip_cm")
        self.phase = "idle"          # idle → armed → applying → idle（等触发条件断开）/ done
        self.since: Optional[float] = None
        self.t0: Optional[float] = None
        self.rel0 = None
        self.max_slip = 0.0
        self.result: Optional[bool] = None
        self.log: List[dict] = []
        self.cond_dropped = True     # 上一次测完后触发条件断开过，才允许再测

    def _rel(self, s) -> Optional[Tuple[float, float, float]]:
        """物体相对握着它的夹爪的位置（没有夹爪位置时用物体世界位置）。"""
        o = s.objects.get(self.obj)
        if o is None:
            return None
        for g in s.grippers.values():
            if g.pos is not None and any(c == self.obj or c.startswith(self.obj + ".") for c in g.contacts):
                return tuple(a - b for a, b in zip(o.pos, g.pos))
        return tuple(o.pos)

    def _cond(self) -> bool:
        return True if self.when is None else bool(eval_expr(self.when, self.ctx))

    def step(self, s) -> Optional[List[float]]:
        t = s.t
        if self.phase == "applying":
            rel = self._rel(s)
            if rel is not None and self.rel0 is not None:
                self.max_slip = max(self.max_slip, math.dist(rel, self.rel0))
            # 通过条件中途不成立（如已经脱手）：立即停力、判不通过。不停的话脱手的物体会被继续加速，穿过地面
            broke = self.pass_expr is not None and t > self.t0 and not bool(eval_expr(self.pass_expr, self.ctx))
            if broke or t - self.t0 >= self.duration_s:
                ok = (not broke) and (True if self.pass_expr is None else bool(eval_expr(self.pass_expr, self.ctx)))
                slip_cm = self.max_slip * 100
                if self.max_slip_cm is not None and slip_cm > float(self.max_slip_cm):
                    ok = False
                self.result = ok
                self.log.append({"t0": round(self.t0, 3), "t1": round(t, 3), "force_n": self.force_n, "dir": self.dir,
                                 "slip_cm": round(slip_cm, 2), "pass": ok})
                self.phase, self.since, self.cond_dropped = "idle", None, False
                return None
            k = min(1.0, (t - self.t0) / RAMP_S)
            return [self.force_n * k * x for x in self.dir]
        c = self._cond()
        if not c:
            self.cond_dropped = True
            self.since = None
            return None
        if not self.cond_dropped:
            return None
        if self.since is None:
            self.since = t
        if t - self.since >= self.settle_s - 1e-9:
            self.phase, self.t0, self.rel0, self.max_slip = "applying", t, self._rel(s), 0.0
            return [0.0, 0.0, 0.0]
        return None


class ProbeRunner:
    def __init__(self, defs: Dict[str, dict], bindings: dict, contract):
        self.ctx = EvalContext(bindings, contract)
        self.probes = [_Probe(k, v, self.ctx) for k, v in (defs or {}).items()]
        self.forces: List[Tuple[str, List[float]]] = []

    @classmethod
    def from_spec(cls, spec: dict, bindings: dict, contract) -> Optional["ProbeRunner"]:
        defs = dict(spec.get("probes") or {})
        extra = os.environ.get("BMK_PROBES")
        if extra:
            for k, v in json.loads(extra).items():
                defs[k] = {**defs.get(k, {}), **v}
        return cls(defs, bindings, contract) if defs else None

    def step(self, s) -> List[Tuple[str, List[float]]]:
        """推进一帧；把已有结果写进 s.probes，返回本帧起要施加的力。"""
        self.ctx.push(s)
        self.forces = []
        for p in self.probes:
            f = p.step(s)
            if f is not None:
                self.forces.append((p.obj, f))
            if p.result is not None:
                s.probes[p.name] = p.result
        return self.forces

    def summary(self) -> dict:
        return {p.name: {"obj": p.obj, "result": p.result, "runs": p.log, "phase": p.phase} for p in self.probes}
