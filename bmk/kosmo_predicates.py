"""Kosmo 家电店任务（specs/tasks/K01–K03）用的补充谓词，导入时注册进 predicates.PREDICATES（同 signals.py）。

几何参数都来自绑定 $geo（bmk/kosmo_layout.py 由 layout JSON 生成）：台面是世界系水平多边形 [[x, y], ...]，
车筐是购物车 entity 局部系的盒子。只读 WorldState，离线回放与在线判定一致。

| 谓词 | 含义 |
|---|---|
| on_polygon | 物体中心水平投影在多边形内，底面离台面顶 ≤ gap_cm（落在指定桌上） |
| near_polygon / polygon_dist_m | 物体中心到多边形的水平距离 ≤ dist_m（搬到了目标桌附近） |
| in_local_box / local_box_count / local_box_count_ge | 物体中心落在另一物体局部系的盒子里（饮料在车筐里，按车的朝向算） |
| moved_from_start / start_disp_cm | 物体离开初始位置（三维）≥ min_cm |
| others_moved / others_moved_count | 除 exclude 以外的物体中有被挪动 ≥ min_cm 的 |
| up_tilt_deg | 物体上方向与竖直方向的夹角（上方向取契约 parts.up.normal，缺省 +Z） |
| robot_in_polygons | 机器人骨盆（底盘）水平位置离任一多边形 < radius_m（站进 / 撞进柜台、桌子） |
| in_door_swing | 机器人骨盆在门扫过的扇区里（按 layout 的门朝向，不用契约写死的 front） |
| footprint_gap_cm | 物体按局部盒子算的水平外形（随朝向转）到多边形的间距 |
| hit_polygon | 物体外形离多边形 ≤ contact_cm 时水平速度 ≥ min_speed（推车撞台） |
| footprint_near | 物体外形到多边形的间距 ≤ max_cm（推车停到柜台边） |
| near_point / point_dist_m | 物体中心到世界系水平点的距离 ≤ dist_m |
| speed_mps | 物体水平速度（由历史两帧位置差分） |
"""
from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Sequence

from .kosmo_layout import point_in_polygon, polygon_dist, polygons_gap
from .predicates import PREDICATES, EvalContext, ExprError
from .state import angle_deg, quat_rotate


def _o(ctx: EvalContext, obj: str):
    oid = ctx.obj(obj)
    if oid not in ctx.now.objects:
        raise KeyError(oid)
    return oid, ctx.now.objects[oid]


def _poly(p: Any) -> List[List[float]]:
    if not p or len(p) < 3:
        raise ExprError(f"多边形至少要 3 个顶点：{p!r}")
    return [[float(a), float(b)] for a, b in p]


# ---------------- 台面 ----------------
def on_polygon(ctx: EvalContext, obj: str, polygon: Sequence, top_z: float, gap_cm: float = 2.0) -> bool:
    """物体中心在台面多边形内，且底面（包围盒下沿）离台面顶 ≤ gap_cm（上下都算：陷进台面也不行）。"""
    _, o = _o(ctx, obj)
    c = o.aabb.center()
    return point_in_polygon(c[0], c[1], _poly(polygon)) and abs(o.aabb.lo[2] - float(top_z)) * 100 <= float(gap_cm)


def polygon_dist_m(ctx: EvalContext, obj: str, polygon: Sequence) -> float:
    _, o = _o(ctx, obj)
    c = o.aabb.center()
    return polygon_dist(c[0], c[1], _poly(polygon))


def near_polygon(ctx: EvalContext, obj: str, polygon: Sequence, dist_m: float = 0.5) -> bool:
    return polygon_dist_m(ctx, obj, polygon) <= float(dist_m)


# ---------------- 局部系盒子（车筐） ----------------
def _to_local(frame, p):
    w, x, y, z = frame.quat
    inv = (w, -x, -y, -z)
    d = tuple(a - b for a, b in zip(p, frame.pos))
    return quat_rotate(inv, d)


def _in_box(ctx, oid, frame_id, lo, hi) -> bool:
    fr = ctx.now.objects[frame_id]
    q = _to_local(fr, ctx.now.objects[oid].aabb.center())
    return all(float(l) <= v <= float(h) for v, l, h in zip(q, lo, hi))


def in_local_box(ctx: EvalContext, obj: str, frame: str, lo: Sequence, hi: Sequence) -> bool:
    """物体中心换到 frame 物体的局部系后落在 [lo, hi] 里（frame 的位姿是它的刚体位姿，局部系可以不是 z 朝上）。"""
    oid, _ = _o(ctx, obj)
    fid, _ = _o(ctx, frame)
    return _in_box(ctx, oid, fid, lo, hi)


def local_box_count(ctx: EvalContext, objs: Sequence, frame: str, lo: Sequence, hi: Sequence) -> int:
    fid, _ = _o(ctx, frame)
    n = 0
    for ref in objs:
        oid = ctx.obj(ref)
        if oid in ctx.now.objects and _in_box(ctx, oid, fid, lo, hi):
            n += 1
    return n


def local_box_count_ge(ctx: EvalContext, objs: Sequence, frame: str, lo: Sequence, hi: Sequence, n: int) -> bool:
    return local_box_count(ctx, objs, frame, lo, hi) >= int(n)


# ---------------- 位移、倾斜 ----------------
def start_disp_cm(ctx: EvalContext, obj: str) -> float:
    """离开初始位置（落稳后的那一帧）的三维距离，厘米。"""
    oid, o = _o(ctx, obj)
    o0 = ctx.initial.objects[oid]
    return math.dist(o.pos, o0.pos) * 100


def moved_from_start(ctx: EvalContext, obj: str, min_cm: float = 2.0) -> bool:
    return start_disp_cm(ctx, obj) >= float(min_cm)


def _others(ctx: EvalContext, exclude: Optional[Sequence], min_cm: float) -> List[str]:
    skip = {ctx.obj(e) for e in (exclude or [])}
    out = []
    for oid, o in ctx.now.objects.items():
        if oid in skip or oid not in ctx.initial.objects:
            continue
        if math.dist(o.pos, ctx.initial.objects[oid].pos) * 100 >= float(min_cm):
            out.append(oid)
    return out


def others_moved(ctx: EvalContext, exclude: Optional[Sequence] = None, min_cm: float = 2.0) -> bool:
    """除 exclude（任务物体）以外，有物体离开初始位置 ≥ min_cm（被碰到、带倒、推走）。"""
    return bool(_others(ctx, exclude, min_cm))


def others_moved_count(ctx: EvalContext, exclude: Optional[Sequence] = None, min_cm: float = 2.0) -> int:
    return len(_others(ctx, exclude, min_cm))


def up_tilt_deg(ctx: EvalContext, obj: str) -> float:
    oid, o = _o(ctx, obj)
    up = tuple(ctx.contract.part_attr(oid, "up", "normal") or (0.0, 0.0, 1.0))
    return angle_deg(quat_rotate(o.quat, up), (0.0, 0.0, 1.0))


# ---------------- 机器人与家具 ----------------
def robot_in_polygons(ctx: EvalContext, polygons: Sequence, radius_m: float = 0.10) -> bool:
    """骨盆水平位置离某个家具多边形 < radius_m。G1 骨盆到身体前沿约 0.1 m：站着伸手够台面不算，
    身体压进台面投影才算。只看骨盆，手臂伸进台面上方不算（那是正常操作）。"""
    bx, by, _ = ctx.now.robot.base
    return any(polygon_dist(bx, by, _poly(p)) < float(radius_m) for p in polygons or [])


def in_door_swing(ctx: EvalContext, obj: str, front: Sequence, radius_m: float = 0.10,
                  width_m: Optional[float] = None) -> bool:
    """骨盆进了门扫过的区域：从设备正面（front 方向的包围盒面）向外、深度 = 门宽，横向覆盖整个正面。
    front 是世界系水平单位向量（layout 的门朝向）；门宽缺省取设备在横向的宽度。
    用回合开始时（门关着）的包围盒：门开了以后包围盒会把门板包进去、正面往外长（G1 录像里门到 85° 时前沿外移 34 cm），
    用实时包围盒的话扫过区会跟着往外移，把站在正常操作位的机器人也包进去（BMK7 在 G2 上看到的 ART.HINGE.OPEN 误报就是这样）。"""
    oid, _ = _o(ctx, obj)
    o = (ctx.initial or ctx.now).objects.get(oid) or ctx.now.objects[oid]
    fx, fy = (float(v) for v in front)
    n = math.hypot(fx, fy) or 1.0
    fx, fy = fx / n, fy / n
    lx, ly = -fy, fx
    c = o.aabb.center()
    hx, hy = (o.aabb.hi[0] - o.aabb.lo[0]) / 2, (o.aabb.hi[1] - o.aabb.lo[1]) / 2
    half_depth = abs(fx) * hx + abs(fy) * hy          # 轴对齐包围盒在 front 方向的半宽
    half_lat = abs(lx) * hx + abs(ly) * hy
    w = float(width_m) if width_m is not None else 2 * half_lat
    bx, by, _ = ctx.now.robot.base
    dx, dy = bx - c[0], by - c[1]
    s, t = dx * fx + dy * fy, dx * lx + dy * ly       # 沿门朝向、横向的坐标
    ds = max(half_depth - s, 0.0, s - (half_depth + w))
    dt = max(abs(t) - half_lat, 0.0)
    return math.hypot(ds, dt) < float(radius_m)


# ---------------- 外形与撞击 ----------------
def _footprint(o, lo, hi) -> List[List[float]]:
    """局部盒子在水平面上的投影（凸包），随物体朝向转。"""
    from .kosmo_layout import convex_hull
    pts = []
    for x in (lo[0], hi[0]):
        for y in (lo[1], hi[1]):
            for z in (lo[2], hi[2]):
                p = quat_rotate(o.quat, (float(x), float(y), float(z)))
                pts.append((o.pos[0] + p[0], o.pos[1] + p[1]))
    return convex_hull(pts)


def footprint_gap_cm(ctx: EvalContext, obj: str, lo: Sequence, hi: Sequence, polygon: Sequence) -> float:
    _, o = _o(ctx, obj)
    return polygons_gap(_footprint(o, lo, hi), _poly(polygon)) * 100


def speed_mps(ctx: EvalContext, obj: str) -> float:
    """当前帧与上一帧之间的水平速度。"""
    oid, o = _o(ctx, obj)
    t = ctx.now.t
    prev = None
    for s in reversed(ctx.history):
        if s.t < t - 1e-9 and oid in s.objects:
            prev = s
            break
    if prev is None:
        return 0.0
    p0 = prev.objects[oid].pos
    return math.hypot(o.pos[0] - p0[0], o.pos[1] - p0[1]) / (t - prev.t)


def hit_polygon(ctx: EvalContext, obj: str, lo: Sequence, hi: Sequence, polygon: Sequence,
                contact_cm: float = 2.0, min_speed: float = 0.3) -> bool:
    """外形贴到多边形（间距 ≤ contact_cm）时还在以 ≥ min_speed 的水平速度移动：撞上去，而不是慢慢靠过去。
    用 ever 包起来判“整个回合撞过没有”。"""
    return footprint_gap_cm(ctx, obj, lo, hi, polygon) <= float(contact_cm) and speed_mps(ctx, obj) >= float(min_speed)


def footprint_near(ctx: EvalContext, obj: str, lo: Sequence, hi: Sequence, polygon: Sequence, max_cm: float = 30.0) -> bool:
    """物体外形到多边形的间距 ≤ max_cm（推车停到了柜台边）。"""
    return footprint_gap_cm(ctx, obj, lo, hi, polygon) <= float(max_cm)


def point_dist_m(ctx: EvalContext, obj: str, xy: Sequence) -> float:
    _, o = _o(ctx, obj)
    c = o.aabb.center()
    return math.hypot(c[0] - float(xy[0]), c[1] - float(xy[1]))


def near_point(ctx: EvalContext, obj: str, xy: Sequence, dist_m: float = 1.0) -> bool:
    """物体中心到世界系水平点 xy 的距离 ≤ dist_m。"""
    return point_dist_m(ctx, obj, xy) <= float(dist_m)


KOSMO_PREDICATES = {
    "footprint_near": footprint_near, "point_dist_m": point_dist_m, "near_point": near_point,
    "on_polygon": on_polygon, "near_polygon": near_polygon, "polygon_dist_m": polygon_dist_m,
    "in_local_box": in_local_box, "local_box_count": local_box_count, "local_box_count_ge": local_box_count_ge,
    "moved_from_start": moved_from_start, "start_disp_cm": start_disp_cm,
    "others_moved": others_moved, "others_moved_count": others_moved_count, "up_tilt_deg": up_tilt_deg,
    "robot_in_polygons": robot_in_polygons, "in_door_swing": in_door_swing,
    "footprint_gap_cm": footprint_gap_cm, "speed_mps": speed_mps, "hit_polygon": hit_polygon,
}

_clash = set(KOSMO_PREDICATES) & set(PREDICATES)
if _clash:
    raise RuntimeError(f"kosmo 谓词与已有谓词重名：{sorted(_clash)}")
PREDICATES.update(KOSMO_PREDICATES)
