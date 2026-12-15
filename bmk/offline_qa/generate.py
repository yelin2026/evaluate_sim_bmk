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
其余任务（generative-sim-bmk 生成的 bmkgen_* 等，清单在 configs/bmkgen/*/manifest.json）出通用题型：
point_object / holding_object / object_lifted / object_upright，见 bmk/offline_qa/generic.py；
再按该回合的判定卡出 checkpoint_state（检查点此刻成立吗）/ joint_bin（门、抽屉、瓶盖、螺丝、罐盖到了哪一档）/
nav_distance_bin（离目标多远），见 bmk/offline_qa/checkpoints.py（2026-12-07，九类 27 个 BMK：导航 / 抓取 / 放置 /
精细 / 铰链 / 力反馈 / 液体 / 柔性 / 人机交互；真值 = 离线重放判定卡，阈值和时间都留余量）。取帧时刻另加检查点翻转前后。
扩大题量：--per-episode 调高（每回合取更多时刻，同一帧不重复出题），--runs 给更多回合（参考解、各模型 A 轨回合都能用）。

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

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from bmk.offline_qa import checkpoints, generic  # noqa: E402

CODE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(CODE / "tools/kosmo/g2m"))

DOOR_BINS = [(0, 20, "0-20"), (20, 45, "20-45"), (45, 60, "45-60"), (60, 181, "60+")]
HANDLE_HALF_LEN = 0.07           # 把手竖杆半长（米，出题用；判分按到线段的距离）


# ------------------------------------------------------------------ 相机
def head_intrinsics():
    cfg = json.load(open(CODE / "configs/agent2act/g2crsb90d_gemini4argon.json"))
    return cfg["planner"]["rgb_camera_calibration"]["head"]["intrinsics"]


def g1_head_intrinsics():
    """宇树 G1 头部 D435i（configs/g1_interface.yaml cameras.head，运行器按这份设相机；12-09 G1 并进统一流程）。"""
    import yaml
    c = yaml.safe_load(open(CODE / "configs/g1_interface.yaml"))["cameras"]["head"]
    K = c["K"]
    return {"fx": float(K[0][0]), "fy": float(K[1][1]), "cx": float(K[0][2]), "cy": float(K[1][2]),
            "width": int(c["width"]), "height": int(c["height"])}


def episode_meta(ep_dir) -> dict:
    """回合自己的 episode.json（评测包自带的运行器会写内参、录像有没有字幕条）。"""
    f = Path(ep_dir) / "episode.json"
    try:
        return json.load(open(f)) if f.exists() else {}
    except (ValueError, OSError):
        return {}


def is_g1_episode(ep_dir) -> bool:
    """G1 回合（tools/g1/a2a/episode.sh 写 episode.json，robot g1_dex1_*）。"""
    f = Path(ep_dir) / "episode.json"
    try:
        return f.exists() and str(json.load(open(f)).get("robot", "")).startswith("g1")
    except Exception:          # noqa: BLE001
        return False


class HeadCam:
    """世界系 → 像素（无畸变针孔；头部相机畸变很小，k1 -0.03）。"""

    def __init__(self, pos, fwd, K, right=None):
        self.o = np.asarray(pos, float)
        z = np.asarray(fwd, float)
        z = z / np.linalg.norm(z)
        if right is not None:      # 相机真实右轴（states 的 robot.head_right）：带横滚的相机不能按无横滚重建
            x = np.asarray(right, float)
            x = x - z * (x @ z)
        else:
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
    for f in glob.glob(str(CODE / "configs/kosmo_g2m/*.json")) + glob.glob(str(CODE / "configs/bmkgen/*/manifest.json")):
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


STATIC_WINDOW_S = 0.3          # 指点题只在相机静止时出：前后 0.3 s 内头部相机移动 < 1 cm、转动 < 1°
STATIC_POS_M, STATIC_ROT_DEG = 0.01, 1.0


def camera_static(states, t):
    """录像帧和仿真状态之间有几十毫秒的对时误差；相机在动时投影出来的答案框会整体偏几十像素（12-02 抽查发现），
    所以指点题只在相机静止的时刻出。"""
    a, b = nearest(states, t - STATIC_WINDOW_S), nearest(states, t + STATIC_WINDOW_S)
    ra, rb = a.get("robot") or {}, b.get("robot") or {}
    if not (ra.get("head_cam") and rb.get("head_cam") and ra.get("head_dir") and rb.get("head_dir")):
        return False
    dp = float(np.linalg.norm(np.asarray(ra["head_cam"], float) - np.asarray(rb["head_cam"], float)))
    da, db = np.asarray(ra["head_dir"], float), np.asarray(rb["head_dir"], float)
    cos = float(da @ db / (np.linalg.norm(da) * np.linalg.norm(db)))
    return dp < STATIC_POS_M and math.degrees(math.acos(max(-1.0, min(1.0, cos)))) < STATIC_ROT_DEG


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
    meta = episode_meta(ep_dir)
    # 任务名 = 回合目录名（题号、dev/eval 划分、按任务汇总都按它）。目录名查不到清单时才退回 episode.json 记的 task：
    # 12-14 复查——原来一律先认 episode.json，G1 回合的 episode.json 也写 task，重出老批次的题库时题号和划分都会变
    task = Path(ep_dir).name
    if not manifest_entry(task) and meta.get("task"):
        task = meta["task"]
    st_f = glob.glob(f"{ep_dir}/hook/*/states.jsonl")
    fr_f = glob.glob(f"{ep_dir}/hook/*/frames.json")
    vid = glob.glob(f"{ep_dir}/video/*/head.webm") + glob.glob(f"{ep_dir}/video/*/head.mp4")
    g1 = is_g1_episode(ep_dir)
    generic.NO_OVERLAY = g1 or meta.get("video_overlay") is False
    if meta.get("head_intrinsics"):      # 评测包自带运行器录的是那台机器人自己的相机，不是 G2 标定
        K = dict(meta["head_intrinsics"])
    if g1:   # G1：录像 video/head.mp4，帧时间 video/frames.json {t: [...]}，内参是 G1 头部 D435i，录像不带字幕条
        K = g1_head_intrinsics()
        vid = vid or glob.glob(f"{ep_dir}/video/head.mp4")
        vf = Path(ep_dir) / "video" / "frames.json"
        if not fr_f and vf.exists():
            fr_f = [str(vf)]
    if not (st_f and fr_f and vid):
        return []
    m = manifest_entry(task)
    if not m and meta.get("project") and meta.get("layout"):
        for f in glob.glob(str(CODE / f"configs/bmkgen/{meta['project']}/manifest.json")):
            m = next((e for e in json.load(open(f)) if e.get("layout") == meta["layout"]), {})
    if not m:
        return []
    states = load_states(st_f[0])
    if not states:
        return []
    truth = None
    if "open_microwave" not in task and "move_orange" not in task:
        truth = card_truth(st_f[0], states, m)
    res = glob.glob(f"{ep_dir}/hook/*/result.json")
    result = json.load(open(res[0])).get("result") if res else None
    fr = json.load(open(fr_f[0]))
    frames = fr["head"] if "head" in fr else fr.get("t") or []      # G1：video/frames.json 只有一条时间轴 t
    valid = [(i, t) for i, t in enumerate(frames) if t is not None]
    run = Path(ep_dir).parent.name
    items, need, seen = [], {}, set()
    for t in key_times(states, result, per_episode) + extra_times(truth, states, per_episode):
        fi, ft = min(valid, key=lambda it: abs(it[1] - t))
        if fi in need or fi in seen:          # 两个时刻落到同一帧：只出一次题（否则题号重复）
            continue
        seen.add(fi)
        st = nearest(states, ft)
        rb = st.get("robot") or {}
        if not rb.get("head_cam") or not rb.get("head_dir"):
            continue
        cam = HeadCam(rb["head_cam"], rb["head_dir"], K, rb.get("head_right"))
        base_id = hashlib.sha1(f"{run}/{task}/{fi}".encode()).hexdigest()[:10]
        if "open_microwave" in task:
            its = door_items(st, cam, m, base_id)
        elif "move_orange" in task:
            its = orange_items(st, cam, m, base_id)
        else:
            its = generic.items(st, cam, m, base_id, states[0]) + checkpoints.items(truth, st, cam, m, base_id)
        # 相机在动时丢掉指点题：录像帧和状态只是按时间最近配上的，相机一动就对不准。
        # 回合声明 video_synced（物理暂停时渲的帧，和这条状态严格同帧）时不必丢（12-14）
        if its and not meta.get("video_synced") and not camera_static(states, ft):
            its = [it for it in its if it["answer_format"] != "pixel"]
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


def card_truth(states_path, rows, m):
    """判定卡逐帧真值（bmk/offline_qa/checkpoints.py）；卡、契约读不到或重放出错时返回 None（只出通用题）。"""
    from bmk.state import state_from_dict
    meta = Path(states_path).parent / "meta.json"
    hz = None
    try:
        hz = json.load(open(meta)).get("control_hz") if meta.exists() else None
        return checkpoints.load_truth(m, [state_from_dict(r) for r in rows], CODE, hz)
    except Exception as e:          # noqa: BLE001 - 一个回合的卡出问题不能拖垮整个题库
        # 12-14：这里原来写成 m.get(task)，变量 task 不在作用域里 → 兜底分支自己抛 NameError，
        # 本该“卡重放失败就只出通用题”的降级，变成整个回合一道题都不出
        print(f"[qa] {m.get('task')}: 判定卡重放失败 {type(e).__name__}: {e}")
        return None


def extra_times(truth, states, per_episode):
    """检查点谓词翻转前后的时刻（同一秒内只取一个，最多 per_episode 个），和 key_times 一起取帧。"""
    t_end = states[-1]["t"]
    out = []
    for t in sorted(checkpoints.card_key_times(truth)):
        t = round(min(t_end, max(0.0, t)), 2)
        if not out or t - out[-1] >= 1.0:
            out.append(t)
    return out[:per_episode]


def task_family(task):
    if "open_microwave" in task:
        return "K01"
    if "move_orange" in task:
        return "K02"
    return (manifest_entry(task) or {}).get("task_id") or "other"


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
        elif it["type"] == "point_object":
            x0, y0, x1, y1 = g["box"]
            svg = f'<rect x="{x0}" y="{y0}" width="{x1 - x0}" height="{y1 - y0}" fill="lime" fill-opacity="0.3" stroke="lime"/>'
        elif it["type"] == "point_grasp":
            cx, cy = g["center"]
            svg = f'<circle cx="{cx}" cy="{cy}" r="{g["radius_px"]}" fill="lime" fill-opacity="0.3" stroke="lime"/>'
        ans = g.get("answer", "")
        extra = f' ({g["angle_deg"]}°)' if "angle_deg" in g else (f' ({g["dist_m"]} m)' if "dist_m" in g else "")
        rows.append(f'<div class="q"><svg viewBox="0 0 {w} {h}" width="{w}" height="{h}"><image href="{it["image"]}" '
                    f'width="{w}" height="{h}"/>{svg}</svg><p><b>{it["id"]}</b> · {it["type"]} · {it["task"]} t={it["sim_t"]}'
                    f'<br>{it["question"]}<br>标准答案：<b>{ans}{extra}</b></p></div>')
    html = ("<!doctype html><meta charset=utf-8><title>C 轨题库抽查</title><style>body{font-family:sans-serif;margin:16px}"
            ".q{display:inline-block;vertical-align:top;margin:8px;width:640px}svg{max-width:100%;height:auto}</style>"
            "<h1>C 轨题库抽查</h1><p>绿色 = 标准答案区域。抽查 30 题，逐题确认答案和图一致。</p>" + "".join(rows))
    Path(out).write_text(html, encoding="utf-8")


def _h(key):
    return int(hashlib.sha1(key.encode()).hexdigest(), 16)


def balance(items, max_per_episode_type=0, ratio=1.0):
    """扩量后防两件事：
    1. 同一回合相邻帧的题高度相关，题多不等于证据多：每个（回合, 题型）最多留 max_per_episode_type 题（0 = 不限），按题号哈希取，可复现。
    2. 是非题答案失衡（“手里拿着吗”大多是 no），一律答 no 也能拿高分：每种题型的多数答案最多留少数答案的 ratio 倍。"""
    out = items
    if max_per_episode_type:
        grp = {}
        for it in sorted(out, key=lambda it: _h(it["id"])):
            k = (it["run"], it["task"], it["type"])
            grp.setdefault(k, [])
            if len(grp[k]) < max_per_episode_type:
                grp[k].append(it)
        out = [it for v in grp.values() for it in v]
    if ratio:
        by = {}
        for it in out:
            if it["answer_format"] == "choice":
                by.setdefault((it["type"], it["gt"]["answer"]), []).append(it)
        keep = {id(it) for it in out if it["answer_format"] != "choice"}
        for t in {k[0] for k in by}:
            groups = [sorted(v, key=lambda it: _h(it["id"])) for k, v in by.items() if k[0] == t]
            cap = max(1, int(min(len(v) for v in groups) * ratio)) if len(groups) > 1 else 0
            for v in groups:
                keep.update(id(it) for it in (v[:cap] if cap else []))
        out = [it for it in out if id(it) in keep]
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", nargs="+", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--per-episode", type=int, default=12)
    ap.add_argument("--version", default="v1")
    ap.add_argument("--max-per-episode-type", type=int, default=0, help="每个（回合, 题型）最多留几题；0 = 不限")
    ap.add_argument("--balance", type=float, default=0.0,
                    help="是非题多数答案最多留少数答案的几倍（1 = 完全平衡；0 = 不平衡）。只有一种答案的题型整类去掉")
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
    n_raw = len(items)
    if a.max_per_episode_type or a.balance:
        items = balance(items, a.max_per_episode_type, a.balance)
    with open(out / "bank.jsonl", "w") as f:
        for it in items:
            f.write(json.dumps(it, ensure_ascii=False) + "\n")
    meta = {"version": a.version, "runs": [str(Path(r).name) for r in a.runs], "n": len(items),
            "by_type": {t: sum(it["type"] == t for it in items) for t in sorted({it["type"] for it in items})},
            "by_split": {s: sum(it["split"] == s for it in items) for s in ("eval", "dev")},
            "by_answer": {f"{t}={v}": sum(it["type"] == t and it["gt"].get("answer") == v for it in items)
                          for t, v in sorted({(it["type"], it["gt"]["answer"]) for it in items if "answer" in it["gt"]})},
            "episodes": len({(it["run"], it["task"]) for it in items}), "n_before_balance": n_raw,
            "max_per_episode_type": a.max_per_episode_type, "balance": a.balance}
    (out / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=1))
    contact_sheet(items, out / "contact_sheet.html")
    print(json.dumps(meta, ensure_ascii=False))


if __name__ == "__main__":
    main()
