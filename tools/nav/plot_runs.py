"""一轮导航测评的实际轨迹图：地图 + 每个用例的底盘轨迹（钩子 states.jsonl）+ 起终点 + 临时障碍 / 行人路线。

  python3 tools/nav/plot_runs.py <run 目录> <输出.png> [--map 地图前缀] [--cases 用例文件] [--only id1,id2]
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("out")
    ap.add_argument("--map", default="")
    ap.add_argument("--cases", default=str(REPO / "configs/nav/store_cases.json"))
    ap.add_argument("--only", default="")
    ap.add_argument("--title", default="")
    a = ap.parse_args()
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    doc = json.load(open(a.cases))
    g = OccupancyGrid.load(a.map or str(REPO / (doc.get("map") or "configs/nav/maps/sandbox_store")))
    x0, y0, x1, y1 = g.bounds
    fig, ax = plt.subplots(figsize=(max(7, (x1 - x0) * 0.85), max(7, (y1 - y0) * 0.85)))
    ax.imshow(np.where(g.data > 0, 0.2, 1.0), origin="lower", extent=(x0, x1, y0, y1), cmap="gray", vmin=0, vmax=1)
    cmap = plt.get_cmap("tab20")
    only = set(a.only.split(",")) if a.only else None
    for k, c in enumerate(doc["cases"]):
        if only and c["id"] not in only:
            continue
        W = Path(a.run) / c["id"]
        hooks = sorted(W.glob("hook/2*/states.jsonl"))
        res = json.loads((W / "case_result.json").read_text()) if (W / "case_result.json").exists() else {}
        col = cmap(k % 20)
        if hooks:
            P = np.array([json.loads(l)["robot"]["base"][:2] for l in open(hooks[-1])])
            ax.plot(P[:, 0], P[:, 1], "-", color=col, lw=1.6,
                    label=f"{c['id']} {'✓' if res.get('success') else '✗'} SPL {res.get('spl', 0):.2f}")
        s, e = c["start"], c["goal"]
        ax.plot(s[0], s[1], "o", color=col, ms=6)
        ax.annotate("", (e[0] + 0.3 * math.cos(math.radians(e[2])), e[1] + 0.3 * math.sin(math.radians(e[2]))), (e[0], e[1]),
                    arrowprops=dict(arrowstyle="->", color=col, lw=1.5))
        ax.plot(e[0], e[1], "*", color=col, ms=11)
        for act in c.get("actors", []):
            if act.get("kind") == "box":
                cx, cy = act["pos"]
                hx, hy = act["half"][:2]
                ax.add_patch(plt.Rectangle((cx - hx, cy - hy), 2 * hx, 2 * hy, angle=0, color="saddlebrown", alpha=0.7))
            elif act.get("kind") == "human":
                pp = np.array(act["path"])
                ax.plot(pp[:, 0], pp[:, 1], "--", color="peru", lw=2)
                ax.plot(pp[0, 0], pp[0, 1], "o", color="peru", ms=9)
    ax.set_xticks(np.arange(math.ceil(x0), x1, 1.0))
    ax.set_yticks(np.arange(math.ceil(y0), y1, 1.0))
    ax.grid(True, lw=0.3, alpha=0.5)
    ax.legend(fontsize=7, loc="upper right")
    if a.title:
        ax.set_title(a.title)
    fig.tight_layout()
    fig.savefig(a.out, dpi=110)


if __name__ == "__main__":
    main()
