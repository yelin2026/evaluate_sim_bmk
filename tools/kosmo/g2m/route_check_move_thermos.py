"""移动版 G2 "移保温壶" 路线的底盘碰撞核对（只用 CPU）：把 kosmo 场景碰撞网格里 3–42 cm 高（底盘高度 0.39 m）的三角面
栅格化成 2 cm 占据图，G2 底盘外壳矩形（底座系 x -0.375~+0.382、y ±0.318）沿 起点 → 抓取站位 → 路线 每 5 cm / 3° 采样，
打印最小间隙，并画一张路线图（*：放置点）。台面 / 桌面在 0.72 m 以上、底盘伸在下面，不算。
  docker exec -u isaac-sim geniesim4 python3 $MSS_CTR/tools/kosmo/g2m/route_check_move_thermos.py $MSS_CTR/configs/kosmo_g2m/move_thermos.json <png>
"""
import json, math, sys
import numpy as np
from pxr import Usd, UsdGeom
st = Usd.Stage.Open("/geniesim_assets/background/kosmo_appliances/genie_g2/background.usda")
m = UsdGeom.Mesh(st.GetPrimAtPath("/World/Aligned/Collision/Mesh"))
T = np.array(UsdGeom.Xformable(m.GetPrim()).ComputeLocalToWorldTransform(0))
P = np.array(m.GetPointsAttr().Get(), float); P = (np.c_[P, np.ones(len(P))] @ T)[:, :3]
cnt = np.array(m.GetFaceVertexCountsAttr().Get()); idx = np.array(m.GetFaceVertexIndicesAttr().Get())
x0, x1, y0, y1, res = -10.0, -3.0, -8.5, 4.0, 0.02
W, H = int((x1 - x0) / res), int((y1 - y0) / res)
occ = np.zeros((H, W), np.uint8)
off = 0
for c in cnt:
    tri = P[idx[off:off + c]]; off += c
    if tri[:, 2].max() < 0.03 or tri[:, 2].min() > 0.42: continue
    a = tri[0]
    for k in range(1, c - 1):
        b, d = tri[k], tri[k + 1]
        n = int(max(np.linalg.norm(b - a), np.linalg.norm(d - a)) / (res / 2)) + 2
        U, V = np.meshgrid(np.linspace(0, 1, n), np.linspace(0, 1, n))
        msk = U + V <= 1
        pts = a + U[msk, None] * (b - a) + V[msk, None] * (d - a)
        pts = pts[(pts[:, 2] >= 0.03) & (pts[:, 2] <= 0.42)]
        i = ((pts[:, 1] - y0) / res).astype(int); j = ((pts[:, 0] - x0) / res).astype(int)
        ok = (i >= 0) & (i < H) & (j >= 0) & (j < W)
        occ[i[ok], j[ok]] = 1
occ_pts = np.argwhere(occ)
ox = x0 + (occ_pts[:, 1] + 0.5) * res; oy = y0 + (occ_pts[:, 0] + 0.5) * res
man = json.load(open(sys.argv[1]))
def clearance(x, y, yaw):
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    dx, dy = ox - x, oy - y
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    sel = (np.abs(lx) < 1.0) & (np.abs(ly) < 1.0)
    lx, ly = lx[sel], ly[sel]
    if not len(lx): return 9.0
    ex = np.maximum(np.maximum(-0.375 - lx, lx - 0.382), 0); ey = np.maximum(np.abs(ly) - 0.318, 0)
    return float(np.min(np.hypot(ex, ey)))
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
fig, ax = plt.subplots(figsize=(9, 16))
ax.imshow(occ, origin="lower", extent=[x0, x1, y0, y1], cmap="Greys")
cols = ["tab:red", "tab:blue", "tab:green", "tab:orange", "tab:purple"]
for mi, mm in enumerate(man):
    Pn = mm["plan"]
    wps = [Pn["start"], Pn["grasp_stance"]] + Pn["route"]
    worst = (9, None)
    for p, q in zip(wps[:-1], wps[1:]):
        n = max(2, int(math.hypot(q[0] - p[0], q[1] - p[1]) / 0.05), int(abs(q[2] - p[2]) / 3))
        for t in np.linspace(0, 1, n):
            x, y, yw = p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t, p[2] + (q[2] - p[2]) * t
            cl = clearance(x, y, yw)
            if cl < worst[0]: worst = (cl, (round(x, 2), round(y, 2), round(yw)))
    print(mm["layout"], "底盘最小间隙 %.3f m 于" % worst[0], worst[1], "| 起点 %.3f 抓取站位 %.3f 桌前 %.3f" % (
        clearance(*Pn["start"]), clearance(*Pn["grasp_stance"]), clearance(*Pn["stand"])))
    ax.plot([w[0] for w in wps], [w[1] for w in wps], "-o", color=cols[mi], ms=3, label=mm["layout"] + " " + mm["bindings"]["goal_table"])
    ax.plot(*Pn["place_xy"], "*", color=cols[mi], ms=12)
ax.legend(); ax.grid(alpha=0.3)
plt.savefig(sys.argv[2] if len(sys.argv) > 2 else "/tmp/g2m_thermos_routes.png", dpi=70, bbox_inches="tight")
