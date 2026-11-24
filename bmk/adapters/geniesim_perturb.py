"""扰动测试的 Genie Sim 执行（bmk/perturb.py 决定何时触发，这里在物理线程里执行）。

钩子接法（和施力测试 probes 一样）：
- 回合开始：self.perturb = PerturbAdapter.from_env(self.reader, bind, self.contract)，没设 BMK_PERTURB 时为 None；
- 判定帧：self.perturb.step(s) —— 只排队，不碰物理；
- 每个物理步：self.perturb.tick() —— 执行排队的动作；被“拿走”的物体每步写回停放位姿、速度清零（一直按住，不让它掉下去或飞回来）；
- 写结果：result["perturb"] = self.perturb.report。
物体读不到刚体（_rigid 返回 None，比如被禁用的购物车）时记错误，不静默跳过（另一窗口 2026-11-24 提醒）。
"""
from __future__ import annotations

import math
from typing import Any, Dict, List, Optional

from ..perturb import PerturbRunner
from .geniesim_snapshot import _rigid

PARK_OFFSET = (30.0, 30.0, 0.0)      # “拿走”：挪到场景外 30 m、同一高度，每步按住


def _yaw_q(deg):
    h = math.radians(deg) / 2
    return (math.cos(h), 0.0, 0.0, math.sin(h))


def _qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


class PerturbAdapter:
    def __init__(self, reader, runner: PerturbRunner):
        self.reader, self.runner = reader, runner
        self.queue: List[dict] = []
        self.locks: Dict[str, tuple] = {}

    @classmethod
    def from_env(cls, reader, bindings: Dict[str, Any], contract) -> Optional["PerturbAdapter"]:
        r = PerturbRunner.from_env(bindings, contract)
        return cls(reader, r) if r else None

    @property
    def report(self) -> Dict[str, Any]:
        return self.runner.report

    def step(self, s) -> None:
        self.queue += self.runner.step(s)

    def tick(self) -> None:
        import numpy as np
        while self.queue:
            a = self.queue.pop(0)
            ev = self.runner.report["events"][a["i"]]
            rp = _rigid(self.reader.objects.get(a["obj"], ""))
            if rp is None:
                ev["applied"] = False
                ev["error"] = f"{a['obj']} 读不到刚体（不是刚体、或物理里没有对应刚体），没法{'拿走' if a['kind'] == 'remove' else '挪动'}"
                continue
            try:
                p, q = rp.get_world_pose()
                p, q = [float(v) for v in p], tuple(float(v) for v in q)
                if a["kind"] == "move":
                    p2 = [p[0] + a["offset"][0], p[1] + a["offset"][1], p[2] + a["offset"][2]]
                    q2 = _qmul(_yaw_q(a["yaw_deg"]), q)
                    rp.set_world_pose(np.array(p2), np.array(q2))
                    ev.update(applied=True, from_pos=[round(v, 4) for v in p], to_pos=[round(v, 4) for v in p2])
                else:   # remove
                    p2 = [p[0] + PARK_OFFSET[0], p[1] + PARK_OFFSET[1], p[2] + PARK_OFFSET[2]]
                    self.locks[a["obj"]] = (np.array(p2), np.array(q))
                    rp.set_world_pose(np.array(p2), np.array(q))
                    ev.update(applied=True, from_pos=[round(v, 4) for v in p], parked_at=[round(v, 4) for v in p2])
                rp.set_linear_velocity(np.zeros(3))
                rp.set_angular_velocity(np.zeros(3))
            except Exception as e:
                ev["applied"] = False
                ev["error"] = f"{type(e).__name__}: {e}"[:200]
        for oid, (p, q) in self.locks.items():
            rp = _rigid(self.reader.objects.get(oid, ""))
            if rp is None:
                continue
            try:
                import numpy as np
                rp.set_world_pose(p, q)
                rp.set_linear_velocity(np.zeros(3))
                rp.set_angular_velocity(np.zeros(3))
            except Exception:
                pass
