"""移动版 G2（g2crsb90d）开微波炉 5 个布局的参考解：读仿真真值的闭环脚本，只用来验证 BMK 可行（资产 + 判定链路），不是策略。
核心从 tools/kosmo/ref_server.py 复制（EEF_ABS 闭环走路点、夹爪、关节保持），加了底盘移动：

  1. 底盘：起点 → mw_geom.base_path() 的几个路点 → 操作站位（POSE_DELTA：每次推理发“到当前路点还差多少”（base 系），
     限幅后发出去，下一次按新位姿再算，闭环）。底盘移动时两臂保持开局位姿
  2. 到站位后左手捏住门上的竖杆把手、绕门轴走圆弧把门拉开到 85°，松手、手往后退（同 ref_server.plan_microwave，
     把手 / 门轴几何按该布局的微波炉位姿换算，见 mw_geom.door_pose）。开门期间底盘一直闭环守住站位（手拉门的反作用会推底盘）

路点都写在世界系；每次推理按钩子写的目标文件（BMK_TARGET_FILE：底座世界位姿、夹爪中心位置 / 姿态，base_link 系）换算到 base_link。
  python3 tools/kosmo/g2m/ref_open_microwave.py --manifest-task g2m_manip_kosmo_open_microwave_l0 --port 18995 --targets-file <目标文件>
（P110 批跑：MANIFEST=configs/kosmo_g2m/open_microwave.json REF_SERVER=tools/kosmo/g2m/ref_open_microwave.py，见 tools/kosmo/p110_a2a_launch.sh）
"""
import argparse
import json
import math
import os
import sys
import time

import msgpack
import numpy as np
from scipy.spatial.transform import Rotation as R
from websockets.sync.server import serve

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mw_geom as G   # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--manifest-task", required=True, help="g2m_manip_kosmo_open_microwave_l<i>")
ap.add_argument("--manifest", default="", help="configs/kosmo_g2m/open_microwave.json（缺省按本文件位置找）")
ap.add_argument("--port", type=int, default=18995)
ap.add_argument("--targets-file", required=True)
ap.add_argument("--closed", type=float, default=-0.91, help="G2 · 90d 平行夹爪：-0.91 全合")
ap.add_argument("--open", type=float, default=0.0, help="G2 · 90d 平行夹爪：0 全开")
ap.add_argument("--chunk", type=int, default=5)
ap.add_argument("--latency", type=float, default=0.3)
ap.add_argument("--gain", type=float, default=0.8)
ap.add_argument("--max-step", type=float, default=0.04)
ap.add_argument("--max-rot-deg", type=float, default=8.0, help="每次推理姿态最多转多少度")
ap.add_argument("--grasp-depth", type=float, default=0.015, help="捏把手时夹爪中心停在杆中心前多少米（沿手指方向）")
ap.add_argument("--open-deg", type=float, default=85.0, help="门拉到多少度")
ap.add_argument("--base-step", type=float, default=0.10, help="底盘每次推理最多走多少米（POSE_DELTA 限幅）")
ap.add_argument("--base-yaw-step", type=float, default=10.0, help="底盘每次推理最多转多少度")
ap.add_argument("--base-tol", type=float, default=0.02, help="到站位的位置容差（m）")
ap.add_argument("--log", default="")
a = ap.parse_args()

_REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
M = next(m for m in json.load(open(a.manifest or os.path.join(_REPO, "configs/kosmo_g2m/open_microwave.json")))
         if m["task"] == a.manifest_task)
LI = int(M["layout"][1])
LAY = dict(G.LAYOUTS[LI], surface_z=M["microwave"]["z"] - G.MW_HALF_H)
STANCE = tuple(M["stance"])
ARM = "left"          # 门轴在机器人左侧，门开到 80° 以上时把手在左前方、手指朝右，左臂顺手（同 ref_server）


def mv(pos, rot, grip, tol=0.012, steps=30, step=None, flip_ok=True):
    return {"kind": "move", "pos": np.asarray(pos, float), "rot": rot, "grip": grip, "tol": tol, "steps": steps,
            "step": step, "flip_ok": flip_ok}


def grip(g, n=8):
    return {"kind": "grip", "grip": g, "n": n}


def base(x, y, yaw, tol=None, steps=150, sync=False):
    """sync：转角按剩余距离比例限幅，转身和平移同时做完（最后一段走到站位用）"""
    return {"kind": "base", "goal": (float(x), float(y), math.radians(yaw)), "tol": tol or a.base_tol * 4, "steps": steps, "sync": sync}


def plan():
    steps = [base(*p) for p in G.base_path(LAY, tuple(M["robot"]))]
    steps.append(base(*STANCE, tol=a.base_tol, steps=200, sync=True))
    steps.append({"kind": "settle", "n": 6})
    p0, R0 = G.door_pose(LAY, 0)
    # 90d 平行夹爪两指沿夹爪 y 开合、把手杆只有 1.6 cm 宽：先在杆前 4 cm 侧向对准到 4 mm 以内，再沿手指方向直推到杆中心前
    # 1.5 cm（指尖到杆深一半，不顶门板）。2026-11-25 P110 ref_20261125_131430：一步推到杆前 0.5 cm、到点误差 1.4 cm 时
    # L0/L1 一根手指落在杆子正面上，夹爪只合到 -0.1 就被顶开，门没动
    steps += [mv(p0 - R0.apply([0, 0, 0.12]), R0, "open", steps=40),
              mv(p0 - R0.apply([0, 0, 0.04]), R0, "open", tol=0.004, step=0.015, steps=40),
              mv(p0 - R0.apply([0, 0, a.grasp_depth]), R0, "open", tol=0.006, step=0.01, steps=30),
              grip("closed", 10)]
    for th in np.arange(5, a.open_deg + 0.1, 5):
        p, Rt = G.door_pose(LAY, th)
        steps.append(mv(p, Rt, "closed", tol=0.015, steps=12, step=0.02, flip_ok=False))
    p, Rt = G.door_pose(LAY, a.open_deg)
    steps += [grip("open", 6), mv(p - Rt.apply([0, 0, 0.10]), Rt, "open", steps=20, flip_ok=False)]
    return steps


PLAN = plan()
LOG = open(a.log, "a") if a.log else None


def log(**kw):
    line = json.dumps(kw, ensure_ascii=False, default=lambda o: np.round(np.asarray(o, float), 4).tolist())
    print(line, flush=True)
    if LOG:
        LOG.write(line + "\n")
        LOG.flush()


def new_state():
    return {"i": 0, "n": 0, "q0": None, "flip": None, "grip": a.open, "hold_base": None, "k": 0}


st = new_state()


def read_targets():
    try:
        with open(a.targets_file) as f:
            return json.load(f)
    except (OSError, json.JSONDecodeError):
        return None


def hold(cur):
    res = {}
    for s in ("left", "right"):
        res[f"{s}_arm"] = {"values": [list(cur[s][0]) + list(st["q0"][s])] * a.chunk, "kind": "EEF_ABS", "base_link": "base_link"}
        res[f"{s}_effector"] = [[st["grip"] if s == ARM else a.open]] * a.chunk
    return res


def base_cmd(tg, goal, lim=None, ylim=None):
    """到世界系目标 (x, y, yaw) 还差多少（base 系 dx, dy, dyaw），限幅；返回 (指令, 距离 m, 角差 rad)"""
    bp, Rb = np.array(tg["base"]["pos"]), np.array(tg["base"]["rot"])
    yaw = math.atan2(Rb[1][0], Rb[0][0])
    d = Rb.T @ np.array([goal[0] - bp[0], goal[1] - bp[1], 0.0])
    dyaw = (goal[2] - yaw + math.pi) % (2 * math.pi) - math.pi
    dist = float(np.hypot(d[0], d[1]))
    lim = lim or a.base_step; ylim = math.radians(ylim or a.base_yaw_step)
    v = d[:2] * (min(1.0, lim / dist) if dist > 1e-9 else 1.0)
    return [float(v[0]), float(v[1]), float(np.clip(dyaw, -ylim, ylim))], dist, dyaw


def step(req):
    time.sleep(a.latency)
    p = req.get("params", {})
    S = p.get("states", {})
    ee = (S.get("end_pose") or {}).get("base_link", {})
    cur = {s: (np.array(ee[f"{s}_arm"]["position"], float), list(ee[f"{s}_arm"]["orientation"])) for s in ("left", "right")}
    if st["q0"] is None:
        st["q0"] = {s: cur[s][1] for s in cur}
    tg = read_targets()
    st["k"] += 1
    if tg and st["k"] % 20 == 1:          # 柜体 / 底盘的世界位姿记一笔（柜体位移核对用）
        bp, Rb = np.array(tg["base"]["pos"]), R.from_matrix(np.array(tg["base"]["rot"]))
        objs = {k: (bp + Rb.apply(np.array(v, float))).round(4).tolist() for k, v in (tg.get("objects") or {}).items()}
        log(event="pose", base=bp, base_yaw_deg=math.degrees(math.atan2(Rb.as_matrix()[1][0], Rb.as_matrix()[0][0])), objects=objs)
    if st["i"] >= len(PLAN) or not tg or "base" not in tg or ARM not in tg.get("gripper_center", {}):
        if st["i"] >= len(PLAN) and st["n"] == 0:
            log(event="plan_done")
            st["n"] = 1
        res = hold(cur)
        if tg and st["hold_base"] is not None:
            res["wheels"] = {"values": [base_cmd(tg, st["hold_base"], 0.03, 3.0)[0]] * a.chunk, "kind": "POSE_DELTA"}
        return res
    w = PLAN[st["i"]]
    bp, Rb = np.array(tg["base"]["pos"]), R.from_matrix(np.array(tg["base"]["rot"]))
    hand_b = np.array(tg["gripper_center"][ARM])
    Rc_b = R.from_matrix(np.array(tg["gripper_rot"][ARM]))
    Ree = R.from_quat(list(cur[ARM][1]))
    st["n"] += 1
    if w["kind"] == "base":
        res = hold(cur)
        cmd, dist, dyaw = base_cmd(tg, w["goal"])
        if w.get("sync") and dist > a.base_step:     # 这一步只转“剩余转角 × 本步平移 / 剩余距离”（至少 2°）
            k = max(math.radians(2.0), abs(dyaw) * a.base_step / dist)
            cmd[2] = float(np.clip(dyaw, -k, k))
        res["wheels"] = {"values": [cmd] * a.chunk, "kind": "POSE_DELTA"}
        adv = (dist < w["tol"] and abs(dyaw) < math.radians(2.0)) or st["n"] >= w["steps"]
        info = {"dist_cm": dist * 100, "dyaw_deg": math.degrees(dyaw), "base": bp[:2]}
        if adv:
            st["hold_base"] = w["goal"]
    elif w["kind"] == "settle":
        res = hold(cur)
        adv = st["n"] >= w["n"]
        info = {}
    elif w["kind"] == "grip":
        st["grip"] = a.closed if w["grip"] == "closed" else a.open
        res = hold(cur)
        res[f"{ARM}_arm"] = {"values": [list(cur[ARM][0]) + list(cur[ARM][1])] * a.chunk, "kind": "EEF_ABS", "base_link": "base_link"}
        adv = st["n"] >= w["n"]
        info = {}
    else:
        goal_b = Rb.inv().apply(w["pos"] - bp)
        Rg_b = Rb.inv() * w["rot"]
        if w["flip_ok"] and st["flip"] is None:
            alt = Rg_b * R.from_euler("z", 180, degrees=True)
            st["flip"] = (alt * Rc_b.inv()).magnitude() < (Rg_b * Rc_b.inv()).magnitude()
        if st["flip"]:
            Rg_b = Rg_b * R.from_euler("z", 180, degrees=True)
        d = goal_b - hand_b
        err = float(np.linalg.norm(d))
        lim = w["step"] or a.max_step
        move = a.gain * d
        if np.linalg.norm(move) > lim:
            move *= lim / np.linalg.norm(move)
        dR = Rg_b * Rc_b.inv()
        ang = np.degrees(dR.magnitude())
        frac = min(1.0, a.max_rot_deg / ang) if ang > 1e-6 else 1.0
        Rcmd = R.from_rotvec(dR.as_rotvec() * frac) * Rc_b
        off = Ree.inv() * Rc_b                       # 末端 → 夹爪中心（姿态）
        o = Ree.inv().apply(hand_b - cur[ARM][0])    # 夹爪中心在末端系里的位置
        Ree_cmd = Rcmd * off.inv()
        ee_cmd = (hand_b + move) - Ree_cmd.apply(o)
        res = hold(cur)
        res[f"{ARM}_arm"] = {"values": [list(ee_cmd) + list(Ree_cmd.as_quat())] * a.chunk, "kind": "EEF_ABS", "base_link": "base_link"}
        adv = (err < w["tol"] and ang < 3.0) or st["n"] >= w["steps"]
        e_g = Rg_b.inv().apply(d) * 100              # 误差在目标夹爪系：x 竖向、y 两指开合方向（侧向）、z 手指方向（深度）
        info = {"err_cm": err * 100, "ang_deg": ang, "err_xyz_grip_cm": e_g}
    if w["kind"] != "base" and st["hold_base"] is not None:
        res["wheels"] = {"values": [base_cmd(tg, st["hold_base"], 0.03, 3.0)[0]] * a.chunk, "kind": "POSE_DELTA"}
    log(event="step", i=st["i"], kind=w["kind"], n=st["n"], **info)
    if adv:
        log(event="waypoint_done", i=st["i"], kind=w["kind"], n=st["n"], **info)
        st["i"] += 1
        st["n"] = 0
        st["q0"] = {s_: cur[s_][1] for s_ in cur} if w["kind"] in ("base", "settle") else st["q0"]
    return res


def handle(ws):
    global st
    st = new_state()
    log(event="connect", task=a.manifest_task, arm=ARM, waypoints=len(PLAN), stance=STANCE, start=M["robot"])
    try:
        for msg in ws:
            ws.send(msgpack.packb({"result": step(msgpack.unpackb(msg, raw=False))}))
    except Exception as e:
        log(event="closed", error=f"{type(e).__name__}: {e}")


with serve(handle, "0.0.0.0", a.port, max_size=None) as server:
    print(f"[kosmo-g2m-ref] open_microwave {a.manifest_task} listening on {a.port}", flush=True)
    server.serve_forever()
