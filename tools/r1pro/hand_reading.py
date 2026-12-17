"""Measured hand closure (0 = open, 1 = closed) from joint positions. No Isaac import, so it can be tested offline."""
from __future__ import annotations


def closure(joints, pos, opened, closed):
    """mean closure over `joints`, each between its open and closed preset value, clamped to 0..1.

    The two fingers of the R1 Pro gripper slide independently: around an object that sits off-centre one finger can stay
    at its open end while the other does all the travel. Their mean is the real gap between the pads
    (closure = 1 - gap / full gap); one finger alone can read "open" with an object held.
    Returns None when no joint can be read."""
    vals = []
    for j in joints:
        a, b, p = opened.get(j), closed.get(j), pos.get(j)
        if a is None or b is None or p is None or abs(float(b) - float(a)) < 1e-9:
            continue
        vals.append((float(p) - float(a)) / (float(b) - float(a)))
    return min(1.0, max(0.0, sum(vals) / len(vals))) if vals else None
