"""Rate limit and joint-limit margin for arm / torso targets (same two functions as Agent2FootAct's arm_rate.py,
kept here so the R1 Pro bridge does not depend on the legged repo).

The runner holds each row for one control step, so a row that jumps far from the previous target makes the joint PD
controller yank the arm; with 1e7 drives on the R1 Pro that shakes a held object loose. limit_rows() inserts
linearly interpolated rows so no joint target moves more than max_step (rad) from one row to the next, starting from
the last target the runner was given.
"""
from __future__ import annotations

import math


def limit_rows(last, names, rows, max_step, max_extra=500):
    """last: {joint: last commanded target} (missing joints are not limited on the first row)
    names: joint names of the q rows; rows: list of (q, extra) with q a list in `names` order and extra anything
    carried along (hand closures ...; an inserted row carries the extra of the row it leads into).
    Returns (rows_out, n_inserted). Raises ValueError if more than max_extra rows would be inserted."""
    if max_step <= 0:
        return list(rows), 0
    prev = [last.get(n) for n in names]
    out, extra_n = [], 0
    for q, extra in rows:
        known = [(p, v) for p, v in zip(prev, q) if p is not None]
        d = max((abs(v - p) for p, v in known), default=0.0)
        n = math.ceil(d / max_step - 1e-9)
        if n > 1:
            extra_n += n - 1
            if extra_n > max_extra:
                raise ValueError(f"arm rate limit would insert more than {max_extra} rows (jump {d:.3f} rad)")
            for k in range(1, n):
                out.append(([v if p is None else p + (v - p) * k / n for p, v in zip(prev, q)], extra))
        out.append((list(q), extra))
        prev = list(q)
    return out, extra_n


def keep_off_limits(names, rows, limits, margin, joints):
    """Pull arm targets at least `margin` rad inside the URDF joint limits (only joints in `joints`). A target at a
    hard limit leaves the drive no room and the planned pose is not reached anyway.
    Returns (rows, {joint: most extreme planned value})."""
    if margin <= 0:
        return list(rows), {}
    box = []
    for n in names:
        lo, hi = limits.get(n, (None, None)) if n in joints else (None, None)
        box.append((lo + margin, hi - margin) if lo is not None and hi - lo > 2 * margin else None)
    out, hit = [], {}
    for q, extra in rows:
        q2 = list(q)
        for i, b in enumerate(box):
            if b is not None and not (b[0] <= q2[i] <= b[1]):
                v = q2[i]
                prev = hit.get(names[i])
                if prev is None or abs(v - (b[0] + b[1]) / 2) > abs(prev - (b[0] + b[1]) / 2):
                    hit[names[i]] = round(v, 4)
                q2[i] = min(b[1], max(b[0], v))
        out.append((q2, extra))
    return out, hit
