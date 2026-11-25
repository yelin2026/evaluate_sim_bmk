"""BMK 8：kosmo 三任务的布局图集（不需要 Isaac）。

输出到 <out_dir>：
  <task>_contact.jpg  每个任务一张 contact sheet：行 = L0–L4，列 = 该任务的各个视角（来自 kosmo/layout_stills.py 的现成截图）
  <task>_topdown.png  俯视示意：台面 / 桌面（free_space.json 的射线网格）+ 物体、机器人起点朝向、目标、路线

用法（任何装了 pillow + matplotlib 的 Python）：
  python docs/kosmo_tasks/make_gallery.py --stills <layout_stills 目录> \
      --free-space <kosmo_appliances/tasks/free_space.json> --out docs/kosmo_tasks/img [--font <CJK 字体>]
截图来源：容器里 /tmp/kosmo_out/layout_stills/（docker cp 拷出）。坐标取自 kosmo/layouts.py。
"""
import argparse
import json
import math
import os
import sys

from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "kosmo"))
import layouts  # noqa: E402

VIEWS = {
    "open_microwave": [("main", "微波炉近景"), ("orig_spot", "水吧台原位（已移走）")],
    "move_orange_to_table": [("start", "起始：水吧台上的橘子"), ("table", "目标桌")],
    "cart_drinks_to_cart": [("aisle", "通道（推车段）"), ("counter", "台面（放饮料段）")],
}
# stills rendered before a layout change (kosmo/layouts.py) and not re-rendered yet: (task, layout, view) -> label
STALE = {
    # e.g. ("move_orange_to_table", "L2", "start"): "旧截图：……",
}
FONT_CANDIDATES = [
    "/System/Library/Fonts/Hiragino Sans GB.ttc",
    "/System/Library/Fonts/STHeiti Medium.ttc",
    os.path.join(HERE, "..", "..", "out", "fonts", "NotoSansCJK-Regular.ttc"),
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
]


def find_font(user):
    for f in ([user] if user else []) + FONT_CANDIDATES:
        if f and os.path.exists(f):
            return f
    raise SystemExit("找不到中文字体，用 --font 指定")


# ---------------------------------------------------------------- contact sheet
def contact_sheet(task, stills, out, font_path, tw=480, th=270):
    views = VIEWS[task]
    label_w, head_h, pad = 230, 44, 6
    rows = layouts.TASKS[task]
    W = label_w + len(views) * (tw + pad) + pad
    H = head_h + len(rows) * (th + pad) + pad
    sheet = Image.new("RGB", (W, H), (245, 245, 245))
    d = ImageDraw.Draw(sheet)
    f_head = ImageFont.truetype(font_path, 20)
    f_big = ImageFont.truetype(font_path, 30)
    f_small = ImageFont.truetype(font_path, 16)
    for j, (_, title) in enumerate(views):
        d.text((label_w + pad + j * (tw + pad), 10), title, fill=(30, 30, 30), font=f_head)
    for i, L in enumerate(rows):
        y = head_h + pad + i * (th + pad)
        d.text((12, y + 8), L["name"], fill=(20, 20, 20), font=f_big)
        # wrap the Chinese note by characters
        note, line, ly = L["note"], "", y + 52
        for ch in note:
            if d.textlength(line + ch, font=f_small) > label_w - 24:
                d.text((12, ly), line, fill=(70, 70, 70), font=f_small)
                line, ly = "", ly + 22
            line += ch
        d.text((12, ly), line, fill=(70, 70, 70), font=f_small)
        for j, (view, _) in enumerate(views):
            x = label_w + pad + j * (tw + pad)
            p = os.path.join(stills, f"{task}_{L['name']}_{view}.png")
            if os.path.exists(p):
                sheet.paste(Image.open(p).convert("RGB").resize((tw, th), Image.LANCZOS), (x, y))
                stale = STALE.get((task, L["name"], view))
                if stale:
                    w = d.textlength(stale, font=f_small)
                    d.rectangle([x, y, x + w + 16, y + 28], fill=(200, 30, 30))
                    d.text((x + 8, y + 4), stale, fill=(255, 255, 255), font=f_small)
            else:
                d.rectangle([x, y, x + tw, y + th], fill=(220, 220, 220))
                txt = "L0 即扫描原位，无此视角" if view == "orig_spot" else "无截图"
                d.text((x + 20, y + th // 2 - 10), txt, fill=(110, 110, 110), font=f_head)
    sheet.save(out, quality=88)
    return out


# ---------------------------------------------------------------- top-down
def draw_surfaces(ax, fs, np):
    """free_space.json：hits = 射线命中高度 − 台面 z（-1 = 没打到；≈0 = 台面；>0.03 = 台面上有东西）"""
    for name, s in fs.items():
        h = np.array(s["hits"], dtype=float)          # shape [nx, ny]
        free = np.array(s["free"], dtype=float)
        step = s["step"]
        img = np.zeros(h.shape + (4,))
        surf = np.abs(h) < 0.03
        occ = h >= 0.03
        img[surf] = (0.80, 0.80, 0.80, 1)
        img[occ] = (0.45, 0.45, 0.45, 1)
        img[free > 0] = (0.72, 0.88, 0.72, 1)
        x0, y0 = s["x0"], s["y0"]
        x1, y1 = x0 + h.shape[0] * step, y0 + h.shape[1] * step
        # imshow wants [rows=y, cols=x]; flip so +y is up
        ax.imshow(np.transpose(img, (1, 0, 2)), origin="lower", extent=(x0, x1, y0, y1), zorder=1,
                  interpolation="nearest")
        ax.text((x0 + x1) / 2, y1 + 0.05, f"{name}  z={s['z']:.2f}", ha="center", va="bottom", fontsize=6,
                color="#555", zorder=5, clip_on=True)


def robot_marker(ax, xy, yaw_deg, color, label=None):
    a = math.radians(yaw_deg)
    ax.plot(*xy, "o", ms=7, color=color, zorder=8, mec="k", mew=0.6, label=label)
    ax.annotate("", xy=(xy[0] + 0.45 * math.cos(a), xy[1] + 0.45 * math.sin(a)), xytext=xy,
                arrowprops=dict(arrowstyle="->", color=color, lw=1.6), zorder=8)


def topdown(task, fs, out, font_path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    import numpy as np
    font_manager.fontManager.addfont(font_path)
    plt.rcParams["font.family"] = font_manager.FontProperties(fname=font_path).get_name()
    plt.rcParams["axes.unicode_minus"] = False

    rows = layouts.TASKS[task]
    colors = ["#d62728", "#1f77b4", "#2ca02c", "#9467bd", "#ff7f0e"]
    figsize = {"cart_drinks_to_cart": (9, 10)}.get(task, (8, 11))
    fig, ax = plt.subplots(figsize=figsize, dpi=130)
    draw_surfaces(ax, fs, np)
    for L, c in zip(rows, colors):
        n = L["name"]
        if task == "open_microwave":
            m = L["microwave"]
            mx, my = m["xy"]
            fx, fy = layouts.mw_front(m["yaw"])
            ax.add_patch(plt.Rectangle((mx - 0.24, my - 0.24), 0.48, 0.48, angle=0, color=c, alpha=0.5, zorder=6))
            ax.annotate("", xy=(mx + 0.4 * fx, my + 0.4 * fy), xytext=(mx, my),
                        arrowprops=dict(arrowstyle="-|>", color=c, lw=1.2, ls="--"), zorder=7)
            robot_marker(ax, L["robot_xy"], L["robot_yaw_deg"], c, f"{n} {L['note']}")
            ax.text(mx, my, n, ha="center", va="center", fontsize=8, weight="bold", zorder=9)
        elif task == "move_orange_to_table":
            src = L["orange_xy"]
            gx, gy = L["goal_xy"]
            ax.plot(*src, "o", ms=8, color=c, mec="k", mew=0.6, zorder=8)
            ax.plot(gx, gy, "*", ms=14, color=c, mec="k", mew=0.6, zorder=8)
            robot_marker(ax, L["robot_xy"], L["robot_yaw_deg"], c, f"{n} {L['note']}")
            ax.annotate("", xy=(gx, gy), xytext=src,
                        arrowprops=dict(arrowstyle="->", color=c, lw=1.0, ls=":", connectionstyle="arc3,rad=0.15"),
                        zorder=7)
            ax.text(gx + 0.12, gy + 0.12, n, fontsize=8, weight="bold", color=c, zorder=9)
        else:
            sx, sy = L["start"]
            gx, gy = L["goal"]
            a = math.radians(L["walk_yaw"])
            cart0 = (sx + 0.66 * math.cos(a), sy + 0.66 * math.sin(a))   # cart 0.66 m ahead of the pelvis
            ax.add_patch(plt.Rectangle((cart0[0] - 0.25, cart0[1] - 0.3), 0.5, 0.6, color=c, alpha=0.25, zorder=6))
            ax.plot([sx, gx, L["final"][0]], [sy, gy, L["final"][1]], "-", color=c, lw=1.4, zorder=7)
            robot_marker(ax, L["start"], L["walk_yaw"], c, f"{n} {L['note']}")
            robot_marker(ax, L["final"], L["face_yaw"], c)
            for dn, dx, dy, _, _ in L["drinks"]:
                mk = {"GrapeJuice": "P", "OrangeJuice": "o", "Cola": "^"}[dn]
                ax.plot(dx, dy, mk, ms=6, color=c, mec="k", mew=0.5, zorder=8)
            ax.text(sx - 0.12, sy, n, ha="right", fontsize=8, weight="bold", color=c, zorder=9)

    if task == "move_orange_to_table":  # the kettles stay home as distractors
        for kx, ky in layouts.KETTLES.values():
            ax.plot(kx, ky, "s", ms=5, color="#888", mec="k", mew=0.4, zorder=7)

    # framing per task
    lim = {"open_microwave": ((-9.5, -2.6), (-8.4, 3.8)),
           "move_orange_to_table": ((-9.5, -2.6), (-8.4, 3.8)),
           "cart_drinks_to_cart": ((-9.5, -3.0), (-4.4, 3.4))}[task]
    ax.set_xlim(*lim[0])
    ax.set_ylim(*lim[1])
    ax.set_aspect("equal")
    ax.grid(True, lw=0.3, alpha=0.5)
    ax.set_xlabel("x / m（世界系）")
    ax.set_ylabel("y / m")
    legend_extra = {
        "open_microwave": "方块 = 微波炉（虚线箭头 = 门朝向）；圆点+箭头 = G1 起点与朝向",
        "move_orange_to_table": "大圆点 = 橘子起点；灰方块 = 原地不动的 4 只壶；星 = 桌面目标点；点线 = 搬运示意（非真实路径）；圆点+箭头 = G1 起点",
        "cart_drinks_to_cart": "淡色框 = 购物车起点；实线 = 推车路线→停车→转身；+ 葡萄汁 ○ 橙汁 △ 可乐",
    }[task]
    ax.set_title(f"{task}：L0–L4 俯视示意\n{legend_extra}\n灰 = 台面（射线网格）  深灰 = 台面上已有物体  绿 = 可放置空区",
                 fontsize=9)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.07), ncol=2, fontsize=7, framealpha=0.9)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stills", required=True)
    ap.add_argument("--free-space", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--font")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    font = find_font(a.font)
    fs = json.load(open(a.free_space))
    for task in layouts.TASKS:
        print(contact_sheet(task, a.stills, os.path.join(a.out, f"{task}_contact.jpg"), font))
        print(topdown(task, fs, os.path.join(a.out, f"{task}_topdown.png"), font))


if __name__ == "__main__":
    main()
