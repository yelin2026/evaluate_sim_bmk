"""超市（genie sandbox store）地名表：每件家具正面一个站位（底盘中心离台边 ~0.5 m、车头朝家具），在导航栅格上验净空。
12-03：原来 configs/nav/places/sandbox_store.json 是空的，“按名字走到区域”的 BMK 模型无名可用、只能猜相对目标。
家具多边形来自 create_bmk 的 s2_scene/scene_meta.json（surfaces）；工作台变体（return_juice_tbl / _thr）多一张工作台。

  python3 tools/nav/make_store_places.py <scene_meta.json> [--out configs/nav/places/sandbox_store.json] [--table]
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
from navigation.grid import OccupancyGrid  # noqa: E402

# 名字 → (surface 名, 给模型的说明, 别名)
PLACES = [
    ("checkout_counter", "checkout_counter_main", "in front of the checkout counter (cash register, items for checkout lie on it)", ["checkout", "checkout area", "cashier"]),
    ("north_wall_shelf_1", "north_wall_shelf_1_lower", "in front of north-wall shelf bay 1 (west end of the north wall)", []),
    ("north_wall_shelf_2", "north_wall_shelf_2_lower", "in front of north-wall shelf bay 2", []),
    ("north_wall_shelf_3", "north_wall_shelf_3_lower", "in front of north-wall shelf bay 3", []),
    ("north_wall_shelf_4", "north_wall_shelf_4_lower", "in front of north-wall shelf bay 4 (east end of the north wall)", []),
    ("central_gondola_west_north", "central_gondola_west_north_bottom", "west face of the central gondola shelf, north part", []),
    ("central_gondola_west_middle", "central_gondola_west_middle_bottom", "west face of the central gondola shelf, middle part", []),
    ("central_gondola_west_south", "central_gondola_west_south_bottom", "west face of the central gondola shelf, south part", []),
    ("central_gondola_east_north", "central_gondola_east_north_bottom", "east face of the central gondola shelf, north part", []),
    ("central_gondola_east_middle", "central_gondola_east_middle_bottom", "east face of the central gondola shelf, middle part", []),
    ("central_gondola_east_south", "central_gondola_east_south_bottom", "east face of the central gondola shelf, south part", []),
    ("west_wall_rack", "west_wall_north_rack_middle", "in front of the rack on the west wall (north part)", []),
    ("west_wall_cabinet", "west_wall_south_cabinet_lower", "in front of the tall cabinet on the west wall (south part)", []),
    ("east_aisle_rack", "east_aisle_rack_top", "in front of the rack in the east aisle", []),
    ("south_wall_shelf", "south_wall_shelf_top", "in front of the low shelf on the south wall", []),
    ("southwest_corner_counter", "southwest_corner_counter", "in front of the counter in the south-west corner", []),
    ("southeast_corner_shelf", "southeast_corner_shelf_lower", "in front of the shelf in the south-east corner", []),
]
TABLE = ("work_table", [[-1.31, -2.7025], [-0.31, -2.7025], [-0.31, -3.3025], [-1.31, -3.3025]],
         "in front of the free-standing work table (waist high, south of the central gondola)", ["table", "work table area"])


def inside(poly, x, y):
    c = False
    n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-12) + x1:
            c = not c
    return c


def stance(grid, poly, clear_min, dists=(0.5, 0.55, 0.6, 0.65, 0.7)):
    """多边形外侧一个站位：试每条够长的边、边上几个点、几个离边距离，取净空够的里面边最长、离中点近、离边近的。"""
    best = None
    n = len(poly)
    for i in range(n):
        a, b = np.array(poly[i], float), np.array(poly[(i + 1) % n], float)
        L = float(np.linalg.norm(b - a))
        if L < 0.3:
            continue
        t = (b - a) / L
        nrm = np.array([t[1], -t[0]])
        mid = (a + b) / 2
        if inside(poly, *(mid + 0.05 * nrm)):
            nrm = -nrm
        for f in (0.5, 0.35, 0.65, 0.2, 0.8):
            e = a + f * (b - a)
            for d in dists:
                p = e + d * nrm
                if inside(poly, *p):
                    continue
                c = float(grid.clearance(p[0], p[1]))
                if c < clear_min:
                    continue
                score = (-min(L, 1.2), abs(f - 0.5), d)
                if best is None or score < best[0]:
                    yaw = math.degrees(math.atan2(-nrm[1], -nrm[0]))
                    best = (score, [round(float(p[0]), 3), round(float(p[1]), 3), round(yaw, 1)], round(c, 3))
                break
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scene_meta")
    ap.add_argument("--map", default=str(REPO / "configs/nav/maps/sandbox_store"))
    ap.add_argument("--out", default=str(REPO / "configs/nav/places/sandbox_store.json"))
    ap.add_argument("--table", action="store_true", help="工作台变体：栅格加上工作台、地名表加 work_table")
    ap.add_argument("--clear", type=float, default=0.37, help="站位中心离障碍的最小距离（G2 底盘内切半径 0.368）")
    a = ap.parse_args()
    surf = {s["name"]: s["polygon"] for s in json.load(open(a.scene_meta))["surfaces"]}
    grid = OccupancyGrid.load(a.map)
    items = [(k, surf[s], d, al) for k, s, d, al in PLACES if s in surf]
    if a.table:
        tp = np.array(TABLE[1])
        cx, cy = tp.mean(0)
        hx, hy = (tp[:, 0].max() - tp[:, 0].min()) / 2, (tp[:, 1].max() - tp[:, 1].min()) / 2
        grid = grid.with_obstacles(boxes=[(cx, cy, hx, hy, 0.0)])
        items.append(TABLE)
    places, missing = {}, []
    for k, poly, desc, al in items:
        r = stance(grid, poly, a.clear)
        if r is None:
            missing.append(k)
            continue
        places[k] = {"pose": r[1], "desc": desc + ", facing it", "aliases": al}
        print(f"{k:30s} {r[1]}  clearance {r[2]}")
    scene = "genie sandbox store" + (" + work table (return_juice_tbl / _thr)" if a.table else " (return_juice)")
    out = {"scene": scene, "map": "configs/nav/maps/sandbox_store",
           "_doc": "tools/nav/make_store_places.py 生成（12-03）：每件家具正面一个站位（底盘中心离台边约 0.5 m、车头朝家具，"
                   "栅格上净空 >= %.2f m）。不是任务的参考站位：到了以后用 base_move 微调。yaw 单位度。" % a.clear,
           "places": places}
    Path(a.out).write_text(json.dumps(out, ensure_ascii=False, indent=1))
    print("missing:", missing)


if __name__ == "__main__":
    main()
