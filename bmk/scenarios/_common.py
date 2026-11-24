"""合成轨迹的公共工具。"""
from __future__ import annotations

from typing import Callable, List

from ..state import WorldState

HZ = 20.0
GRIP_N = 91.5   # 与替身契约 grip_nominal_n 一致：被夹着的物体，正常受力就有这么大


def lerp(a, b, u):
    u = max(0.0, min(1.0, u))
    return tuple(x + (y - x) * u for x, y in zip(a, b))


def ramp(t, t0, t1):
    """t 在 [t0, t1] 上从 0 线性升到 1。"""
    return max(0.0, min(1.0, (t - t0) / (t1 - t0)))


def run(fn: Callable[[float], WorldState], duration: float) -> List[WorldState]:
    """按 HZ 采样 [0, duration]。"""
    return [fn(i / HZ) for i in range(int(duration * HZ) + 1)]
