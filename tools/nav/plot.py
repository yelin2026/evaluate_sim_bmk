"""画导航地图：栅格 + 1 m 网格 + 路径 / 轨迹 / 点（matplotlib）。

  python3 tools/nav/plot.py <地图前缀> <输出.png> [--paths a.json ...] [--points="x,y,标签;..."] [--inflate 0.368]
paths 文件：{"name": [[x, y], ...]} 或 nav_log.jsonl（取 hop 的 pose 连成轨迹，plan 的路径画虚线）。
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
from navigation.grid import OccupancyGrid  # noqa: E402


def load_tracks(p):
    p = Path(p)
    out = {}
    if p.suffix == ".jsonl":
        hops, plans = [], []
        for ln in p.read_text().splitlines():
            try:
                e = json.loads(ln)
            except ValueError:
                continue
            if e.get("event") == "hop":
                hops.append(e["pose"][:2])
                last = e["target"][:2]
            if e.get("event") == "plan":
                plans.append(e)
        if hops:
            out[p.parent.name + " 轨迹"] = hops + [last]
        return out, plans
    return json.loads(p.read_text()), []


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map")
    ap.add_argument("out")
    ap.add_argument("--paths", nargs="*", default=[])
    ap.add_argument("--points", default="", help="\"x,y,标签;x,y,标签\"（分号分隔，避免负数被当成选项）")
    ap.add_argument("--inflate", type=float, default=0.0)
    ap.add_argument("--title", default="")
    a = ap.parse_args()
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    g = OccupancyGrid.load(a.map)
    x0, y0, x1, y1 = g.bounds
    fig, ax = plt.subplots(figsize=(max(6, (x1 - x0) * 0.9), max(6, (y1 - y0) * 0.9)))
    img = np.where(g.data > 0, 0.15, 1.0)
    if a.inflate > 0:
        img = np.where((g.data == 0) & g.inflated(a.inflate), 0.8, img)
    ax.imshow(img, origin="lower", extent=(x0, x1, y0, y1), cmap="gray", vmin=0, vmax=1)
    ax.set_xticks(np.arange(np.ceil(x0), x1, 1.0))
    ax.set_yticks(np.arange(np.ceil(y0), y1, 1.0))
    ax.grid(True, lw=0.3, alpha=0.6)
    for f in a.paths:
        tracks, plans = load_tracks(f)
        for pl in plans[:1]:
            pass
        for name, pts in tracks.items():
            pts = np.asarray(pts)
            ax.plot(pts[:, 0], pts[:, 1], "-o", ms=2, lw=1.2, label=name)
    for s in [p for p in a.points.split(";") if p.strip()]:
        x, y, *lab = s.split(",")
        ax.plot(float(x), float(y), "r*", ms=10)
        if lab:
            ax.annotate(lab[0], (float(x), float(y)), fontsize=8, xytext=(3, 3), textcoords="offset points")
    if a.title:
        ax.set_title(a.title)
    if a.paths:
        ax.legend(fontsize=7, loc="upper right")
    fig.tight_layout()
    fig.savefig(a.out, dpi=110)


if __name__ == "__main__":
    main()
