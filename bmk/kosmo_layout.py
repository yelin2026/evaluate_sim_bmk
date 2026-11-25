"""Kosmo 家电店 3 个任务（K01 开微波炉、K02 把橘子拿到卡座桌、K03 推车装饮料）：layout JSON → 判定绑定（BMK_BINDINGS）。

任务 USD（tasks/<task>/L*.usda，以及 BMK3 的变体 tasks/<task>/variants/<L>_s<seed>.usda）根层 customLayerData
里有 layout_json（kosmo/layouts.py 生成，变体里是采样值）。判定卡 specs/tasks/K0*.yaml 的几何参数都从这里来，
所以同一张卡对 5 个 layout 和随机变体都适用，卡里不写任何世界坐标。

绑定里的几何放在一个扁平的 dict 参数 geo 里（卡里写 $geo.<键>），台面 / 台子都是世界系水平多边形 [[x, y], ...]：

  K01 open_microwave         {mw: Microwave, geo: {mw_front, support, furniture}}
  K02 move_orange_to_table   {orange: Orange, goal_table: T07–T11, geo: {goal_table, goal_polygon, goal_top_z, furniture}}
  K03 cart_drinks_to_cart    {cart: ShoppingCart, d1, d2, d3: 饮料（layout 顺序）, geo: {basket_lo, basket_hi, cart_lo, cart_hi,
                              counter_polygon, drinks_xy, furniture}}

台面多边形（specs/kosmo/surfaces.json）：
- 卡座桌 T07–T11：tasks/free_space.json（kosmo/free_space_probe.py 竖直射线探测的空闲格）最大连通块的凸包，
  向外扩半格（1 cm）。台面高度取探测值。这是“能放东西的台面”，比桌子外沿略小 1–5 cm。
- 水吧台、岛台：collision.usdc 里的支撑面 WallCounterSurface / IslandSinkSurface / IslandWing+MiddleSurface 的水平范围
  （collision 层 y 朝上，世界 x = 局部 x、世界 y = 局部 z），高度取 layouts.py 的 WALL_Z / ISLAND_Z。
重新生成：python -m bmk.kosmo_layout surfaces <free_space.json>  （把 COUNTERS 合进去写到 specs/kosmo/surfaces.json）

用法：
  python -m bmk.kosmo_layout bindings <task.usda>          打印 {"task", "spec", "layout", "bindings"}
  python -m bmk.kosmo_layout bindings --only <task.usda>   只打印 bindings（BMK_BINDINGS / tools/replay.py 直接用）
  from bmk.kosmo_layout import bindings_for_usda, bindings_for
"""
from __future__ import annotations

import json
import math
import re
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

ROOT = Path(__file__).resolve().parents[1]   # 不经 bmk.spec：宿主机 python 没有 jsonschema 也能用（BMK3 生成变体时调用）

SURFACES_PATH = ROOT / "specs/kosmo/surfaces.json"

# K02 0.2.0：move_orange_to_table 取代 move_thermos_to_table（旧保温壶场景不再有判定卡）
TASK_SPEC = {"open_microwave": "K01", "move_orange_to_table": "K02", "cart_drinks_to_cart": "K03"}

# 购物车车筐（collision 层 simple_collision 的 floor / wall_* 立方体，换算到 ShoppingCart/entity 的局部系，y 朝上）：
# 内腔 x ±0.369、z ±0.199，底板顶面 y 0.07、车沿 y 0.41。entity 原点离地 0.413 m → 底板顶面离地 0.483、车沿 0.823。
# 判“在车里”用物体中心：内腔四周各收 1 cm，底边放宽到底板顶面下 1 cm（躺着的饮料中心比底板高 3–6 cm），
# 上边到车沿上方 5 cm（竖着插在车里的瓶子中心可能略高于车沿）。
BASKET_LO = [-0.359, 0.06, -0.189]
BASKET_HI = [0.359, 0.46, 0.189]
# 购物车整体水平外形（entity 局部系 x、z，含把手）：包围盒 x ±0.413、z ±0.224
CART_LO = [-0.413, 0.0, -0.224]
CART_HI = [0.413, 0.0, 0.224]

# 柜台类支撑面（世界系水平范围 + 顶面高度），见模块说明
COUNTERS = {
    "wall_counter": {"polygon": [[-3.839, -3.584], [-3.236, -3.584], [-3.236, 1.863], [-3.839, 1.863]], "top_z": 0.836},
    "island_sink": {"polygon": [[-6.180, -0.475], [-5.381, -0.475], [-5.381, 3.700], [-6.180, 3.700]], "top_z": 1.094},
    "island_wing": {"polygon": [[-6.143, -3.715], [-4.646, -3.715], [-4.646, -2.065], [-6.143, -2.065]], "top_z": 1.092},
}
TABLES = ("T07", "T08", "T09", "T10", "T11")


# ======================= 几何 =======================
def convex_hull(pts: Sequence[Tuple[float, float]]) -> List[List[float]]:
    """单调链凸包，逆时针。"""
    p = sorted(set(map(tuple, pts)))
    if len(p) <= 2:
        return [list(q) for q in p]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower: list = []
    for q in p:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], q) <= 0:
            lower.pop()
        lower.append(q)
    upper: list = []
    for q in reversed(p):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], q) <= 0:
            upper.pop()
        upper.append(q)
    return [[round(x, 3), round(y, 3)] for x, y in lower[:-1] + upper[:-1]]


def point_in_polygon(x: float, y: float, poly: Sequence[Sequence[float]]) -> bool:
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def _seg_dist(px, py, ax, ay, bx, by) -> float:
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - ax - u * dx, py - ay - u * dy)


def polygon_dist(x: float, y: float, poly: Sequence[Sequence[float]]) -> float:
    """点到多边形的水平距离（米），点在多边形内为 0。"""
    if point_in_polygon(x, y, poly):
        return 0.0
    n = len(poly)
    return min(_seg_dist(x, y, *poly[i], *poly[(i + 1) % n]) for i in range(n))


def polygons_gap(a: Sequence[Sequence[float]], b: Sequence[Sequence[float]]) -> float:
    """两个多边形的水平间距（米）；相交（含包含）为 0。"""
    if any(point_in_polygon(x, y, b) for x, y in a) or any(point_in_polygon(x, y, a) for x, y in b):
        return 0.0
    for i in range(len(a)):          # 边相交
        p1, p2 = a[i], a[(i + 1) % len(a)]
        for j in range(len(b)):
            q1, q2 = b[j], b[(j + 1) % len(b)]
            if _segments_cross(p1, p2, q1, q2):
                return 0.0
    d = min(polygon_dist(x, y, b) for x, y in a)
    return min(d, min(polygon_dist(x, y, a) for x, y in b))


def _segments_cross(p1, p2, q1, q2) -> bool:
    def orient(a, b, c):
        v = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        return 0 if abs(v) < 1e-12 else (1 if v > 0 else -1)
    return orient(p1, p2, q1) * orient(p1, p2, q2) < 0 and orient(q1, q2, p1) * orient(q1, q2, p2) < 0


def mw_front(yaw_deg: float) -> List[float]:
    """微波炉门朝向（世界系单位向量），与 kosmo/layouts.py 的 mw_front 一致：L0 yaw -90° → -x。"""
    a = math.radians(yaw_deg + 90.0)
    return [round(-math.cos(a), 6), round(-math.sin(a), 6)]


# ======================= 台面数据 =======================
def surfaces_from_free_space(free_space: dict) -> Dict[str, dict]:
    """卡座桌台面多边形：空闲格最大连通块（格心）的凸包，向外扩半格。"""
    out = {}
    for name in TABLES:
        v = free_space[name]
        s = float(v["step"])
        cells = {(i, j) for i, row in enumerate(v["free"]) for j, c in enumerate(row) if c}
        best: list = []
        seen: set = set()
        for c in cells:
            if c in seen:
                continue
            stack, comp = [c], []
            seen.add(c)
            while stack:
                a = stack.pop()
                comp.append(a)
                for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    b = (a[0] + di, a[1] + dj)
                    if b in cells and b not in seen:
                        seen.add(b)
                        stack.append(b)
            if len(comp) > len(best):
                best = comp
        h = s / 2
        pts = [(v["x0"] + i * s + dx, v["y0"] + j * s + dy) for i, j in best for dx in (-h, h) for dy in (-h, h)]
        out[name] = {"polygon": convex_hull(pts), "top_z": float(v["z"]), "source": "free_space hull"}
    for name, c in COUNTERS.items():
        out[name] = {**c, "source": "collision.usdc support surface"}
    return out


_SURF_CACHE: Optional[Dict[str, dict]] = None


def surfaces() -> Dict[str, dict]:
    global _SURF_CACHE
    if _SURF_CACHE is None:
        _SURF_CACHE = json.loads(SURFACES_PATH.read_text(encoding="utf-8"))
    return _SURF_CACHE


def surface_at(x: float, y: float, z: Optional[float] = None, tol_z: float = 0.05) -> Optional[str]:
    """(x, y)（可选高度 z）落在哪个台面上；不在任何台面上返回 None。"""
    best = None
    for name, s in surfaces().items():
        if not point_in_polygon(x, y, s["polygon"]) and polygon_dist(x, y, s["polygon"]) > 0.05:
            continue
        if z is not None and abs(z - s["top_z"]) > tol_z:
            continue
        best = name
    return best


# ======================= layout → 绑定 =======================
_LAYOUT_RE = re.compile(r"layout_json\s*=\s*'((?:[^'\\]|\\.)*)'", re.S)


def read_layout(usda: str) -> dict:
    """从任务 USD（文本 .usda）读 customLayerData.layout_json。只读文本，不依赖 pxr。"""
    text = Path(usda).read_text(encoding="utf-8")
    m = _LAYOUT_RE.search(text)
    if not m:
        raise ValueError(f"{usda}: 没有 layout_json")
    raw = m.group(1).replace("\\'", "'").replace("\\\\", "\\")
    return json.loads(raw)


def task_of_layout(layout: dict) -> str:
    if "microwave" in layout:
        return "open_microwave"
    if "orange_xy" in layout:
        return "move_orange_to_table"
    if "drinks" in layout:
        return "cart_drinks_to_cart"
    raise ValueError(f"认不出 layout 属于哪个任务：{sorted(layout)}")


def _surf(name: str) -> dict:
    s = surfaces().get(name)
    if s is None:
        raise ValueError(f"surfaces.json 里没有台面 {name}")
    return s


def bindings_for(layout: dict, task: Optional[str] = None) -> Dict[str, Any]:
    """layout dict → K0x 卡的绑定。"""
    task = task or task_of_layout(layout)
    if task == "open_microwave":
        mw = layout["microwave"]
        x, y = mw["xy"]
        support = surface_at(x, y) or ""
        furn = [_surf(support)["polygon"]] if support else []
        return {"mw": "Microwave",
                "geo": {"layout": layout.get("name"), "mw_front": mw_front(float(mw["yaw"])), "support": support,
                        "furniture": furn}}
    if task == "move_orange_to_table":
        table = layout["table"]
        s = _surf(table)
        ox, oy = layout["orange_xy"]
        start = surface_at(ox, oy) or "wall_counter"
        furn = [s["polygon"]] + ([_surf(start)["polygon"]] if start else [])
        return {"orange": "Orange", "goal_table": table,
                "geo": {"layout": layout.get("name"), "goal_table": table, "goal_polygon": s["polygon"],
                        "goal_top_z": float(layout.get("goal_z", s["top_z"])), "goal_xy": list(layout.get("goal_xy") or []),
                        "furniture": furn}}
    if task == "cart_drinks_to_cart":
        drinks = layout["drinks"]
        names = [d[0] for d in drinks]
        cx = sum(d[1] for d in drinks) / len(drinks)
        cy = sum(d[2] for d in drinks) / len(drinks)
        counter = surface_at(drinks[0][1], drinks[0][2]) or ""
        poly = _surf(counter)["polygon"] if counter else []
        return {"cart": "ShoppingCart", **{f"d{i + 1}": n for i, n in enumerate(names)},
                "geo": {"layout": layout.get("name"), "basket_lo": BASKET_LO, "basket_hi": BASKET_HI,
                        "cart_lo": CART_LO, "cart_hi": CART_HI, "counter": counter, "counter_polygon": poly,
                        "drinks_xy": [round(cx, 3), round(cy, 3)], "furniture": [poly] if poly else []}}
    raise ValueError(f"未知任务 {task}")


def bindings_for_usda(usda: str) -> Dict[str, Any]:
    """任务 USD → {"task", "spec", "layout", "bindings"}。"""
    layout = read_layout(usda)
    task = task_of_layout(layout)
    return {"task": task, "spec": f"specs/tasks/{TASK_SPEC[task]}.yaml", "layout": layout.get("name"),
            "bindings": bindings_for(layout, task)}


def main(argv: List[str]) -> int:
    if len(argv) >= 2 and argv[0] == "surfaces":
        data = surfaces_from_free_space(json.loads(Path(argv[1]).read_text(encoding="utf-8")))
        SURFACES_PATH.parent.mkdir(parents=True, exist_ok=True)
        SURFACES_PATH.write_text(json.dumps(data, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
        print(f"写了 {SURFACES_PATH}（{len(data)} 个台面）")
        return 0
    if len(argv) >= 2 and argv[0] == "bindings":
        only = "--only" in argv          # 只打印 bindings，可直接当 BMK_BINDINGS / tools/replay.py 的绑定参数
        for p in [a for a in argv[1:] if a != "--only"]:
            b = bindings_for_usda(p)
            print(json.dumps(b["bindings"] if only else b, ensure_ascii=False))
        return 0
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
