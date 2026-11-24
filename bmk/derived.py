"""派生关系：挂上、插入、盖上、扫码、按键、门锁。按契约标注的部位 + 物体位姿 + 夹爪状态逐帧算，和仿真器无关。

钩子每帧调用 DerivedRelations.update(state)，填 WorldState 的 hung / insertions / caps / scans / presses / latched。
只读状态，所以录下的回合也能离线重算（换契约做对照）：tools/derived_check.py。
资产团队交付带物理约束的正式资产（卡扣关节、按键关节、扫码事件）后，引擎直接给的值优先：
state 里已经有的键不覆盖（如 joints 里的按键行程、适配层写的 caps[lid].latched）。

契约里要标的部位（物体局部坐标系，单位米；local_box 随物体位姿变换，world_box 是世界坐标固定区域）：

| 关系 | 物体 | 部位 | 判法 |
|---|---|---|---|
| hung 挂上 | 挂件 | hang_hole：挂孔区域（缺省 = 包围盒顶部 3 cm、水平缩到 60%） | 钩杆区域与挂孔区域相交、物体没被夹着、0.3 s 内移动 < 1 cm（承重静止）、底面没压在支撑面上（地面、按世界坐标标的台面 / 货架层） |
| | 钩子 | rod：钩杆区域（缺省 = 钩子包围盒） | |
| insertions 插入 | 工具（竹签） | axis：局部轴向，缺省 [0,0,1]；length_m：长度（缺省取首帧包围盒沿轴尺寸） | 工具线段在物体局部盒子里的长度 ÷ 物体沿通道方向长度 = depth_ratio；两轴夹角 angle_deg；线段从侧面穿出 = side_exit；插得进（ratio ≥ 0.2）且工具松手后物体仍跟着工具 / 两者接触 = attached |
| | 被插物体 | channel：通道轴向，缺省 [0,0,1] | |
| caps 盖上 | 容器 | mouth：口部区域（缺省 = 包围盒顶部 2 cm）；seat_depth_m：扣到位要下压的深度，缺省 0.004 | 盖子中心在口部水平范围内、盖子底面在口部顶面 ±1.5 cm 内、轴线夹角 < 8° → on；底面低于口部顶面 seat_depth_m 并保持 0.3 s → latched；拧紧力矩引擎给不了，torque_nm 记 0 |
| scans 扫码 | 扫码窗 / 扫码枪 | window：扫描区；dir：扫描光线方向（世界系） | 物体中心在扫描区内、条码面法向与 -dir 夹角 < 30°、持续 0.2 s → 记一次解码；物体离开扫描区（或条码转开）0.5 s 后才能再记 |
| | 商品 | barcode：{normal: 局部法向} | |
| presses 按键 | 设备 | <按键名>：按键区域（local_box / world_box），或 joints 里有 "<设备>.<按键>" 关节时按行程 | 夹爪中心进入按键区域（外扩 1 cm）并停留 0.1 s 记一次；离开后才能再记。关节按键：行程 ≥ press_travel（缺省 3 mm / 3°）记一次 |
| latched 门锁 | 设备 | door：{joint_index, latch_deg 缺省 2} | 门关节 ≤ latch_deg |
"""
from __future__ import annotations

import math
from collections import deque
from typing import Dict, List, Optional, Sequence, Tuple

from .contract import AssetContract
from .state import AABB, WorldState, angle_deg, quat_rotate

Vec3 = Tuple[float, float, float]


def _qinv(q):
    w, x, y, z = q
    return (w, -x, -y, -z)


def _sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def _add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def _scale(a, k):
    return tuple(x * k for x in a)


def _norm(v):
    n = math.sqrt(sum(x * x for x in v)) or 1.0
    return tuple(x / n for x in v)


def box_from_local(pos: Vec3, quat, lo: Sequence[float], hi: Sequence[float]) -> AABB:
    """物体局部坐标系里的盒子 → 世界系轴对齐包围盒。"""
    pts = [quat_rotate(quat, (x, y, z)) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    pts = [_add(pos, p) for p in pts]
    return AABB(tuple(min(p[i] for p in pts) for i in range(3)), tuple(max(p[i] for p in pts) for i in range(3)))


def boxes_overlap(a: AABB, b: AABB) -> bool:
    return all(a.lo[i] <= b.hi[i] and b.lo[i] <= a.hi[i] for i in range(3))


def point_in(box: AABB, p: Vec3, pad: float = 0.0) -> bool:
    return all(box.lo[i] - pad <= p[i] <= box.hi[i] + pad for i in range(3))


def clip_segment(p0: Vec3, p1: Vec3, lo: Vec3, hi: Vec3) -> Optional[Tuple[float, float, int, int]]:
    """线段 p0→p1 与轴对齐盒子求交（Liang–Barsky）。返回 (t进, t出, 进入面轴, 离开面轴)；不相交返回 None。
    面轴 -1 表示该端点本来就在盒子里。"""
    t0, t1, ax0, ax1 = 0.0, 1.0, -1, -1
    d = _sub(p1, p0)
    for i in range(3):
        if abs(d[i]) < 1e-12:
            if p0[i] < lo[i] or p0[i] > hi[i]:
                return None
            continue
        a, b = (lo[i] - p0[i]) / d[i], (hi[i] - p0[i]) / d[i]
        if a > b:
            a, b = b, a
        if a > t0:
            t0, ax0 = a, i
        if b < t1:
            t1, ax1 = b, i
        if t0 > t1:
            return None
    return t0, t1, ax0, ax1


class DerivedRelations:
    def __init__(self, contract: AssetContract):
        self.c = contract
        self.hist: deque = deque(maxlen=40)            # 最近 2 s 的帧（20 Hz）
        self.local_half: Dict[str, Vec3] = {}           # 物体局部半尺寸（首帧按包围盒反推）
        self.scan_since: Dict[str, Optional[float]] = {}
        self.scan_armed: Dict[str, bool] = {}
        self.scan_away: Dict[str, Optional[float]] = {}
        self.scans: List[Tuple[str, float]] = []
        self.press_in: Dict[str, Optional[float]] = {}
        self.press_counted: Dict[str, bool] = {}
        self.presses: Dict[str, int] = {}
        self.cap_seat_since: Dict[str, Optional[float]] = {}
        self.active = self._has_annotations()

    # ---- 契约 ----
    def _parts(self, kind: str) -> List[Tuple[str, str, dict]]:
        return [(oid, p, r or {}) for oid, inst in self.c.instances.items() for p, r in inst.parts.items() if p == kind]

    def _has_annotations(self) -> bool:
        keys = {"rod", "hang_hole", "channel", "axis", "mouth", "window", "barcode", "door"}
        return any(p in keys or (r or {}).get("button") for inst in self.c.instances.values()
                   for p, r in inst.parts.items())

    def part_box(self, s: WorldState, oid: str, part: str, default: Optional[str] = None) -> Optional[AABB]:
        key = f"{oid}.{part}"
        if key in s.parts:
            return s.parts[key]
        rule = (self.c.instances[oid].parts.get(part) or {}) if oid in self.c.instances else {}
        o = s.objects.get(oid)
        if rule.get("derive") == "local_box":
            if o is None:
                return None
            return box_from_local(o.pos, o.quat, rule["lo"], rule["hi"])
        if rule.get("derive"):
            return self.c.zone_box(key, s.objects)
        if o is None:
            return None
        if default == "top_band":
            h = float(rule.get("height_m", 0.03))
            lo, hi = o.aabb.lo, o.aabb.hi
            return AABB((lo[0], lo[1], hi[2] - h), hi).shrink(1.0) if rule.get("keep_xy") else \
                _shrink_xy(AABB((lo[0], lo[1], hi[2] - h), hi), float(rule.get("xy_factor", 0.6)))
        return o.aabb

    def _half(self, s: WorldState, oid: str) -> Optional[Vec3]:
        """物体局部半尺寸：契约 size 优先，否则首次看到时用包围盒按姿态反推（姿态接近轴对齐时准确）。"""
        if oid in self.local_half:
            return self.local_half[oid]
        inst = self.c.instances.get(oid)
        size = (inst.parts.get("body") or {}).get("size") if inst else None
        if size:
            self.local_half[oid] = tuple(float(v) / 2 for v in size)
            return self.local_half[oid]
        o = s.objects.get(oid)
        if o is None:
            return None
        hw = tuple((h - l) / 2 for l, h in zip(o.aabb.lo, o.aabb.hi))
        cols = [quat_rotate(o.quat, e) for e in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
        half = []
        for i in range(3):
            j = max(range(3), key=lambda k: abs(cols[i][k]))   # 局部第 i 轴最接近的世界轴
            half.append(hw[j])
        self.local_half[oid] = tuple(half)
        return self.local_half[oid]

    # ---- 主入口 ----
    def update(self, s: WorldState) -> None:
        self.hist.append(s)
        if not self.active:
            return
        self._hung(s)
        self._insertions(s)
        self._caps(s)
        self._scans(s)
        self._presses(s)
        self._latched(s)

    def _held(self, s: WorldState, oid: str) -> bool:
        return any(g.closed and any(c == oid or c.startswith(oid + ".") for c in g.contacts) for g in s.grippers.values())

    def _still(self, s: WorldState, oid: str, window_s: float = 0.3, max_cm: float = 1.0) -> bool:
        o = s.objects.get(oid)
        if o is None:
            return False
        old = [h for h in self.hist if s.t - h.t <= window_s + 1e-9 and oid in h.objects]
        if not old or s.t - old[0].t < window_s - 0.06:
            return False
        return max(math.dist(o.pos, h.objects[oid].pos) for h in old) * 100 < max_cm

    # ---- 挂上 ----
    def _hung(self, s: WorldState) -> None:
        rods = [(hid, self.part_box(s, hid, "rod")) for hid, _, _ in self._parts("rod")]
        rods = [(h, b) for h, b in rods if b is not None]
        if not rods:
            return
        items = {oid for oid, _, _ in self._parts("hang_hole")}
        for oid in items:
            if oid in s.hung or oid not in s.objects:
                continue
            hole = self.part_box(s, oid, "hang_hole", default="top_band")
            if hole is None or self._held(s, oid) or not self._still(s, oid) or self._supported(s, oid):
                continue
            for hid, rb in rods:
                if hid != oid and boxes_overlap(hole, rb):
                    s.hung[oid] = hid
                    break

    def _supported(self, s: WorldState, oid: str) -> bool:
        """物体底面压在支撑面上（地面、契约里按世界坐标标的台面 / 货架层、surfaces 里的支撑面）：是放着，不是挂着。"""
        o = s.objects[oid]
        if o.aabb.lo[2] <= self.c.floor_z + 0.02:
            return True
        c = o.aabb.center()
        refs = set(self.c.surfaces.values())
        refs |= {f"{i}.{p}" for i, inst in self.c.instances.items() for p, r in inst.parts.items()
                 if (r or {}).get("derive") == "world_box"}
        for ref in refs:
            b = self.c.zone_box(ref, s.objects)
            if b is not None and b.contains_xy(c) and abs(o.aabb.lo[2] - b.hi[2]) <= 0.015:
                return True
        return False

    # ---- 插入 ----
    def _insertions(self, s: WorldState) -> None:
        tools = [(oid, r) for oid, p, r in self._parts("axis")]
        objs = [(oid, r) for oid, p, r in self._parts("channel")]
        for tid, tr in tools:
            to = s.objects.get(tid)
            th = self._half(s, tid)
            if to is None or th is None:
                continue
            ax_l = _norm(tr.get("axis", tr.get("normal", (0, 0, 1))))
            length = float(tr.get("length_m") or 2 * sum(abs(a) * h for a, h in zip(ax_l, th)))
            ax_w = _norm(quat_rotate(to.quat, ax_l))
            tip = _add(to.pos, _scale(ax_w, length / 2))
            tail = _sub(to.pos, _scale(ax_w, length / 2))
            for oid, orl in objs:
                key = f"{tid}|{oid}"
                if key in s.insertions or oid == tid:
                    continue
                o = s.objects.get(oid)
                oh = self._half(s, oid)
                if o is None or oh is None:
                    continue
                ch_l = _norm(orl.get("channel", orl.get("axis", (0, 0, 1))))
                ch_w = quat_rotate(o.quat, ch_l)
                qi = _qinv(o.quat)
                p0 = quat_rotate(qi, _sub(tip, o.pos))     # 从尖端往尾部
                p1 = quat_rotate(qi, _sub(tail, o.pos))
                hit = clip_segment(p0, p1, tuple(-h for h in oh), oh)
                ang = angle_deg(ax_w, ch_w)
                ang = min(ang, 180.0 - ang)
                if hit is None:
                    continue
                ta, tb, axa, axb = hit
                inside = (tb - ta) * length
                ch_len = 2 * sum(abs(a) * h for a, h in zip(ch_l, oh))
                ratio = min(1.0, inside / ch_len) if ch_len > 0 else 0.0
                ch_axis = max(range(3), key=lambda k: abs(ch_l[k]))
                # 尖端在盒子外（ta > 0 = 尖端那头是“进入面”）且进入 / 离开面不是通道两端 → 从侧面穿出
                side = ta > 1e-6 and axa != ch_axis and ratio > 0.05
                touching = frozenset((tid, oid)) in s.contacts
                attached = ratio >= 0.2 and (touching or not self._held(s, tid))
                s.insertions[key] = {"depth_ratio": round(ratio, 3), "angle_deg": round(ang, 1),
                                     "side_exit": bool(side), "attached": bool(attached)}

    # ---- 盖上 ----
    def _caps(self, s: WorldState) -> None:
        mouths = self._parts("mouth")
        if not mouths:
            return
        lids = [oid for oid, inst in self.c.instances.items() if inst.category in LID_CATEGORIES or
                (inst.parts.get("lid") is not None)]
        for lid in lids:
            if lid in s.caps:
                continue
            lo = s.objects.get(lid)
            if lo is None:
                continue
            for cid, _, mr in mouths:
                if cid == lid or cid not in s.objects:
                    continue
                m = self.part_box(s, cid, "mouth", default="top_band")
                if m is None or not m.contains_xy(lo.aabb.center()):
                    continue
                top = m.hi[2]
                gap = lo.aabb.lo[2] - top
                if abs(gap) > 0.015:
                    continue
                up_l = self.c.part_attr(cid, "up", "normal") or (0, 0, 1)
                lup_l = self.c.part_attr(lid, "up", "normal") or (0, 0, 1)
                a = angle_deg(quat_rotate(s.objects[cid].quat, up_l), quat_rotate(lo.quat, lup_l))
                if a >= 8.0:
                    continue
                seat = float(mr.get("seat_depth_m", 0.004))
                seated = gap <= -seat + 1e-6
                if seated:
                    if self.cap_seat_since.get(lid) is None:
                        self.cap_seat_since[lid] = s.t
                else:
                    self.cap_seat_since[lid] = None
                latched = seated and s.t - self.cap_seat_since[lid] >= 0.3 - 1e-9
                s.caps[lid] = {"on": cid, "latched": bool(latched), "torque_nm": 0.0,
                               "gap_mm": round(gap * 1000, 1), "axis_deg": round(a, 1)}
                break
            else:
                self.cap_seat_since[lid] = None

    # ---- 扫码 ----
    def _scans(self, s: WorldState) -> None:
        wins = [(sid, self.part_box(s, sid, "window"), r) for sid, _, r in self._parts("window")]
        wins = [(sid, b, r) for sid, b, r in wins if b is not None]
        if wins:
            for oid, _, br in self._parts("barcode"):
                o = s.objects.get(oid)
                if o is None:
                    continue
                n_w = quat_rotate(o.quat, _norm(br.get("normal", (0, 0, 1))))
                ok = False
                for sid, box, wr in wins:
                    d = _norm(wr.get("dir", (0, 0, 1)))
                    if point_in(box, o.aabb.center()) and angle_deg(n_w, _scale(d, -1.0)) < 30.0:
                        ok = True
                        break
                if ok:
                    self.scan_away[oid] = None
                    if self.scan_since.get(oid) is None:
                        self.scan_since[oid] = s.t
                    if self.scan_armed.get(oid, True) and s.t - self.scan_since[oid] >= 0.2 - 1e-9:
                        self.scans.append((oid, round(s.t, 3)))
                        self.scan_armed[oid] = False
                else:
                    self.scan_since[oid] = None
                    if self.scan_away.get(oid) is None:
                        self.scan_away[oid] = s.t
                    if s.t - self.scan_away[oid] >= 0.5 - 1e-9:
                        self.scan_armed[oid] = True
        if self.scans:
            have = {tuple(x) for x in s.scans}
            s.scans = list(s.scans) + [x for x in self.scans if x not in have]

    # ---- 按键 ----
    def _presses(self, s: WorldState) -> None:
        tips = [g.pos for g in s.grippers.values() if g.pos is not None]
        for oid, inst in self.c.instances.items():
            for part, r in inst.parts.items():
                if not (r or {}).get("button"):
                    continue
                key = f"{oid}.{part}"
                if key in s.joints:
                    on = abs(s.joints[key]) >= float(r.get("press_travel", 3.0 if r.get("unit") != "m" else 0.003))
                else:
                    box = self.part_box(s, oid, part)
                    on = box is not None and any(point_in(box, p, 0.01) for p in tips)
                if on:
                    if self.press_in.get(key) is None:
                        self.press_in[key] = s.t
                    if not self.press_counted.get(key) and s.t - self.press_in[key] >= 0.1 - 1e-9:
                        self.presses[key] = self.presses.get(key, 0) + 1
                        self.press_counted[key] = True
                else:
                    self.press_in[key], self.press_counted[key] = None, False
        for k, n in self.presses.items():
            s.presses.setdefault(k, n)

    # ---- 门锁 ----
    def _latched(self, s: WorldState) -> None:
        for oid, _, r in self._parts("door"):
            key = f"{oid}.door"
            if key in s.joints and s.joints[key] <= float(r.get("latch_deg", 2.0)):
                s.latched.add(key)


LID_CATEGORIES = {"cup_lid", "bottle_cap", "box_lid"}


def _shrink_xy(b: AABB, f: float) -> AABB:
    cx, cy = (b.lo[0] + b.hi[0]) / 2, (b.lo[1] + b.hi[1]) / 2
    hx, hy = (b.hi[0] - b.lo[0]) / 2 * f, (b.hi[1] - b.lo[1]) / 2 * f
    return AABB((cx - hx, cy - hy, b.lo[2]), (cx + hx, cy + hy, b.hi[2]))
