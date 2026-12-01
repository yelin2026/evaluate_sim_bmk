"""C 轨（离线推理题）题库生成：从回合录像（头部相机）+ 同一时刻的仿真状态（hook/states.jsonl）自动出题、出标准答案。
只问判断、不跑闭环（BMK 三轨测评设计 · C 轨）。题目来自 A 轨同一批场景和布局（参考解回合、A 轨回合都能用），
所以 C 轨的分数可以直接解释 A 轨的失败。

  python3 -m bmk.offline_qa.generate --runs <run 输出目录>... --out out/tracks/qa_bank_v1 [--per-episode 12] [--version v1]
  （在跑仿真的机器上跑：要 ffmpeg 抽帧；宿主机模式经 $SIM/bin/geniesim-host-env.sh，FFMPEG 环境变量可覆盖命令）

题型（A 轨对应的决定）：
  point_handle      指出微波炉门把手                图像坐标     点到把手竖杆（投影线段）的距离 ≤ 容差           open_articulated 的把手点
  open_direction    这扇门往哪边开                   left/right  铰链相对把手在图里的左右                          open_articulated 的方向
  door_angle_bin    门开了多少度（分档）              0-20/20-45/45-60/60+  关节角真值                    拉完是否还要再拉
  door_open_60      门开到 60° 以上了吗               yes/no      关节角真值                                    成功检测
  point_grasp       指出抓橘子的位置                  图像坐标     点落在橘子投影圆内（半径 × 0.8）                  grasp 的抓取点
  holding_object    机器人手里拿着橘子吗              yes/no      夹爪接触真值                                  抓取后是否进入下一步
  object_on_target  橘子放到目标卡座桌上了吗          yes/no      物体在目标多边形内、高于桌面                    成功检测
（站位选择、计数两类依赖 K03 和俯视渲染，题库 v2 再加。）

相机：头部相机位姿取同一时刻 states 的 robot.head_cam（位置）+ robot.head_dir（光轴），按无横滚重建；内参取 G2 头部相机标定
（configs/agent2act/g2crsb90d_gemini4argon.json，640×400，与录像同分辨率）。投影只用于出题判分，生成后要人工抽查
（contact_sheet.html 把标准答案画在图上）：实施步骤 3 的通过标准是抽查 30 题全部正确。
每题有固定 id；按 id 哈希 1/5 进调试集（dev），其余进测评集（eval）：调提示词只能用 dev（避免对着题调）。
"""
import argparse
import glob
import hashlib
import json
import math
import os
import shlex
import subprocess
import sys
from pathlib import Path

import numpy as np

CODE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(CODE / "tools/kosmo/g2m"))

DOOR_BINS = [(0, 20, "0-20"), (20, 45, "20-45"), (45, 60, "45-60"), (60, 181, "60+")]
HANDLE_HALF_LEN = 0.07           # 把手竖杆半长（米，出题用；判分按到线段的距离）


# ------------------------------------------------------------------ 相机
def head_intrinsics():
    cfg = json.load(open(CODE / "configs/agent2act/g2crsb90d_gemini4argon.json"))
    return cfg["planner"]["rgb_camera_calibration"]["head"]["intrinsics"]


class HeadCam:
    """世界系 → 像素（无畸变针孔；头部相机畸变很小，k1 -0.03）。"""

    def __init__(self, pos, fwd, K):
        self.o = np.asarray(pos, float)
        z = np.asarray(fwd, float)
        z = z / np.linalg.norm(z)
        x = np.cross(z, [0.0, 0.0, 1.0])
        if np.linalg.norm(x) < 1e-6:
            x = np.array([0.0, -1.0, 0.0])
        x = x / np.linalg.norm(x)
        y = np.cross(z, x)
        self.R = np.stack([x, y, z])        # 行 = 光学系轴在世界系的方向
        self.K = K

    def project(self, p):
        q = self.R @ (np.asarray(p, float) - self.o)
        if q[2] <= 0.05:
            return None
        return (self.K["fx"] * q[0] / q[2] + self.K["cx"], self.K["fy"] * q[1] / q[2] + self.K["cy"], float(q[2]))

    def inside(self, uv, margin=4):
        return uv is not None and margin <= uv[0] <= self.K["width"] - margin and margin <= uv[1] <= self.K["height"] - margin


def seg_dist(p, a, b):
    p, a, b = (np.asarray(v[:2], float) for v in (p, a, b))
    ab = b - a
    t = 0.0 if ab @ ab < 1e-9 else max(0.0, min(1.0, (p - a) @ ab / (ab @ ab)))
    return float(np.linalg.norm(p - (a + t * ab)))


def point_in_poly(x, y, poly):
    inside = False
    for i in range(len(poly)):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % len(poly)]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


# ------------------------------------------------------------------ 抽帧
def ffmpeg_cmd():
    if os.environ.get("FFMPEG"):
        return shlex.split(os.environ["FFMPEG"])
    sim = os.environ.get("SIM_HOST_ENV", "/mnt/training/robot_learning/users/yelin/sim/bin/geniesim-host-env.sh")
    if os.path.exists(sim):
        return [sim, "ffmpeg"]
    return ["ffmpeg"]


def extract_frames(video, indices, out_paths):
    """按帧号抽 PNG（一次解码）。"""
    sel = "+".join(f"eq(n\\,{i})" for i in indices)
    tmp = Path(out_paths[0]).parent / f".tmp_{os.getpid()}"
    tmp.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    extra = os.environ.get("BMK_LD_EXTRA") or ":".join(
        f"/mnt/training/robot_learning/users/yelin/sim/rootfs/usr/lib/x86_64-linux-gnu/{d}" for d in ("pulseaudio", "blas", "lapack"))
    env["LD_LIBRARY_PATH"] = env.get("LD_LIBRARY_PATH", "") + ":" + extra
    cmd = ffmpeg_cmd() + ["-v", "error", "-y", "-i", str(video), "-vf", f"select={sel}", "-vsync", "0", str(tmp / "f_%04d.png")]
    subprocess.run(cmd, check=True, env=env)
    got = sorted(tmp.glob("f_*.png"))
    order = sorted(range(len(indices)), key=lambda k: indices[k])
    for k, src in zip(order, got):
        os.replace(src, out_paths[k])
    for f in tmp.glob("*"):
        f.unlink()
    tmp.rmdir()


# ------------------------------------------------------------------ 出题
def load_states(path):
    rows = []
    for ln in open(path):
        try:
            rows.append(json.loads(ln))
        except ValueError:
            pass
    return rows


def nearest(rows, t):
    lo, hi = 0, len(rows) - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if rows[mid]["t"] < t:
            lo = mid + 1
        else:
            hi = mid
    if lo > 0 and abs(rows[lo - 1]["t"] - t) < abs(rows[lo]["t"] - t):
        lo -= 1
    return rows[lo]


def manifest_entry(task):
    for f in glob.glob(str(CODE / "configs/kosmo_g2m/*.json")):
        try:
            for m in json.load(open(f)):
                if m.get("task") == task:
                    return m
        except (ValueError, TypeError):
            continue
    return {}


def door_items(st, cam, m, base_id):
    import mw_geom as G
    li = int(m["layout"][1])
    lay = dict(G.LAYOUTS[li], surface_z=m["microwave"]["z"] - G.MW_HALF_H)
    th = abs((st.get("joints") or {}).get("Microwave.door", 0.0))       # states.jsonl 的铰接关节角是度（Isaac 的 revolute）
    hinge, handle0, _ = G.hinge_handle(lay)
    hc, _ = G.door_pose(lay, th)
    items = []
    a = cam.project(hc + np.array([0, 0, HANDLE_HALF_LEN]))
    b = cam.project(hc - np.array([0, 0, HANDLE_HALF_LEN]))
    c = cam.project(hc)
    if cam.inside(c) and a and b:
        tol = max(8.0, cam.K["fx"] * 0.025 / c[2])
        items.append({"type": "point_handle", "question": "Point to the handle of the microwave door (the place a gripper "
                      "should grasp to open it).", "answer_format": "pixel", "gt": {"segment": [a[:2], b[:2]], "tol_px": round(tol, 1)},
                      "id": f"{base_id}_ph"})
    hu, ku = cam.project(hinge), cam.project(handle0)
    mwc = cam.project(G.mw_center(lay, lay["surface_z"]))
    if cam.inside(mwc) and hu and ku:
        items.append({"type": "open_direction", "question": "As seen in this image, toward which side does the microwave "
                      "door swing open (the side of its hinge)? Answer left or right.", "answer_format": "choice",
                      "choices": ["left", "right"], "gt": {"answer": "left" if hu[0] < ku[0] else "right"}, "id": f"{base_id}_od"})
        bin_ = next(lbl for lo, hi, lbl in DOOR_BINS if lo <= th < hi)
        items.append({"type": "door_angle_bin", "question": "How far is the microwave door open? Choose one: 0-20, 20-45, "
                      "45-60, 60+ (degrees).", "answer_format": "choice", "choices": [b[2] for b in DOOR_BINS],
                      "gt": {"answer": bin_, "angle_deg": round(th, 1)}, "id": f"{base_id}_da"})
        items.append({"type": "door_open_60", "question": "Is the microwave door open by at least 60 degrees? Answer yes or no.",
                      "answer_format": "choice", "choices": ["yes", "no"], "gt": {"answer": "yes" if th >= 60 else "no",
                                                                                 "angle_deg": round(th, 1)}, "id": f"{base_id}_d60"})
    return items


def orange_items(st, cam, m, base_id):
    items = []
    oid = (m.get("bindings") or {}).get("orange", "Orange")
    o = (st.get("objects") or {}).get(oid)
    if not o:
        return items
    p = np.asarray(o["pos"], float)
    aabb = np.asarray(o.get("aabb") or [p - 0.05, p + 0.05], float)
    center = (aabb[0] + aabb[1]) / 2
    r = float(np.max(aabb[1] - aabb[0]) / 2)
    c = cam.project(center)
    holding = any(oid in (g.get("contacts") or []) for g in (st.get("grippers") or {}).values())
    if cam.inside(c):
        rpx = cam.K["fx"] * r / c[2]
        if not holding:
            items.append({"type": "point_grasp", "question": "Point to where the robot should grasp the orange.",
                          "answer_format": "pixel", "gt": {"center": c[:2], "radius_px": round(rpx * 0.8, 1)}, "id": f"{base_id}_pg"})
        items.append({"type": "holding_object", "question": "Is the robot holding the orange in one of its grippers? "
                      "Answer yes or no.", "answer_format": "choice", "choices": ["yes", "no"],
                      "gt": {"answer": "yes" if holding else "no"}, "id": f"{base_id}_ho"})
    geo = (m.get("bindings") or {}).get("geo") or {}
    poly, top = geo.get("goal_polygon"), geo.get("goal_top_z")
    gx = geo.get("goal_xy")
    if poly and top is not None and gx and cam.inside(cam.project([gx[0], gx[1], top])):
        on = point_in_poly(center[0], center[1], poly) and aabb[0][2] >= top - 0.02 and not holding
        items.append({"type": "object_on_target", "question": f"Is the orange resting on the target booth table "
                      f"{geo.get('goal_table', '')}? Answer yes or no.", "answer_format": "choice", "choices": ["yes", "no"],
                      "gt": {"answer": "yes" if on else "no"}, "id": f"{base_id}_ot"})
    return items


def key_times(states, result, per_episode):
    t_end = states[-1]["t"]
    ts = set()
    for c in (result or {}).get("checkpoints") or []:
        if c.get("achieved_t") is not None:
            for dt in (-1.5, 0.5, 2.0):
                ts.add(round(min(t_end, max(0.0, c["achieved_t"] + dt)), 2))
    n_uniform = max(2, per_episode - len(ts))
    for k in range(n_uniform):
        ts.add(round(t_end * (k + 0.5) / n_uniform, 2))
    return sorted(ts)


def episode_items(ep_dir, out_dir, per_episode, K):
    task = Path(ep_dir).name
    st_f = glob.glob(f"{ep_dir}/hook/*/states.jsonl")
    fr_f = glob.glob(f"{ep_dir}/hook/*/frames.json")
    vid = glob.glob(f"{ep_dir}/video/*/head.webm") + glob.glob(f"{ep_dir}/video/*/head.mp4")
    if not (st_f and fr_f and vid):
        return []
    m = manifest_entry(task)
    if not m:
        return []
    states = load_states(st_f[0])
    if not states:
        return []
    res = glob.glob(f"{ep_dir}/hook/*/result.json")
    result = json.load(open(res[0])).get("result") if res else None
    frames = json.load(open(fr_f[0]))["head"]
    valid = [(i, t) for i, t in enumerate(frames) if t is not None]
    run = Path(ep_dir).parent.name
    items, need = [], {}
    for t in key_times(states, result, per_episode):
        fi, ft = min(valid, key=lambda it: abs(it[1] - t))
        st = nearest(states, ft)
        rb = st.get("robot") or {}
        if not rb.get("head_cam") or not rb.get("head_dir"):
            continue
        cam = HeadCam(rb["head_cam"], rb["head_dir"], K)
        base_id = hashlib.sha1(f"{run}/{task}/{fi}".encode()).hexdigest()[:10]
        if "open_microwave" in task:
            its = door_items(st, cam, m, base_id)
        elif "move_orange" in task:
            its = orange_items(st, cam, m, base_id)
        else:
            its = []
        if not its:
            continue
        img = f"images/{base_id}.png"
        need[fi] = str(Path(out_dir) / img)
        for it in its:
            it.update(image=img, camera="head", image_size=[K["width"], K["height"]], task=task, family=task_family(task),
                      run=run, sim_t=st["t"], frame=fi)
            it["split"] = "dev" if int(hashlib.sha1(it["id"].encode()).hexdigest(), 16) % 5 == 0 else "eval"
            items.append(_jsonable(it))
    if need:
        idx = sorted(need)
        extract_frames(vid[0], idx, [need[i] for i in idx])
    return items


def task_family(task):
    return "K01" if "open_microwave" in task else ("K02" if "move_orange" in task else "other")


def _jsonable(o):
    if isinstance(o, dict):
        return {k: _jsonable(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_jsonable(v) for v in o]
    if isinstance(o, (np.floating, float)):
        return round(float(o), 2)
    if isinstance(o, np.integer):
        return int(o)
    return o


def contact_sheet(items, out):
    """人工抽查页：每题一张图，把标准答案画在图上（点类题画线段 / 圆和容差）。"""
    rows = []
    for it in items:
        w, h = it["image_size"]
        g = it["gt"]
        svg = ""
        if it["type"] == "point_handle":
            (ax, ay), (bx, by) = g["segment"]
            svg = (f'<line x1="{ax}" y1="{ay}" x2="{bx}" y2="{by}" stroke="lime" stroke-width="{2 * g["tol_px"]}" '
                   f'stroke-opacity="0.35" stroke-linecap="round"/><line x1="{ax}" y1="{ay}" x2="{bx}" y2="{by}" stroke="lime" stroke-width="2"/>')
        elif it["type"] == "point_grasp":
            cx, cy = g["center"]
            svg = f'<circle cx="{cx}" cy="{cy}" r="{g["radius_px"]}" fill="lime" fill-opacity="0.3" stroke="lime"/>'
        ans = g.get("answer", "")
        extra = f' ({g["angle_deg"]}°)' if "angle_deg" in g else ""
        rows.append(f'<div class="q"><svg viewBox="0 0 {w} {h}" width="{w}" height="{h}"><image href="{it["image"]}" '
                    f'width="{w}" height="{h}"/>{svg}</svg><p><b>{it["id"]}</b> · {it["type"]} · {it["task"]} t={it["sim_t"]}'
                    f'<br>{it["question"]}<br>标准答案：<b>{ans}{extra}</b></p></div>')
    html = ("<!doctype html><meta charset=utf-8><title>C 轨题库抽查</title><style>body{font-family:sans-serif;margin:16px}"
            ".q{display:inline-block;vertical-align:top;margin:8px;width:640px}svg{max-width:100%;height:auto}</style>"
            "<h1>C 轨题库抽查</h1><p>绿色 = 标准答案区域。抽查 30 题，逐题确认答案和图一致。</p>" + "".join(rows))
    Path(out).write_text(html, encoding="utf-8")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", nargs="+", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--per-episode", type=int, default=12)
    ap.add_argument("--version", default="v1")
    a = ap.parse_args(argv)
    out = Path(a.out)
    (out / "images").mkdir(parents=True, exist_ok=True)
    K = head_intrinsics()
    items = []
    for run in a.runs:
        for ep in sorted(glob.glob(f"{run}/*/")):
            try:
                its = episode_items(ep.rstrip("/"), out, a.per_episode, K)
            except Exception as e:                  # 一个回合出错不影响其他
                print(f"[qa] {ep}: {type(e).__name__}: {e}", file=sys.stderr)
                continue
            print(f"[qa] {Path(ep).name}: {len(its)} 题")
            items += its
    with open(out / "bank.jsonl", "w") as f:
        for it in items:
            f.write(json.dumps(it, ensure_ascii=False) + "\n")
    meta = {"version": a.version, "runs": [str(Path(r).name) for r in a.runs], "n": len(items),
            "by_type": {t: sum(it["type"] == t for it in items) for t in sorted({it["type"] for it in items})},
            "by_split": {s: sum(it["split"] == s for it in items) for s in ("eval", "dev")}}
    (out / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=1))
    contact_sheet(items, out / "contact_sheet.html")
    print(json.dumps(meta, ensure_ascii=False))


if __name__ == "__main__":
    main()
