"""kosmo 家电店两个任务的参考解（读仿真真值的闭环脚本，只用来验证资产 + 判定链路，不是策略）。

  open_microwave：左手捏住门上的竖杆把手 silver_pull，绕门轴走圆弧把门拉开到 85°，松手、退出。
                  门轴在机器人左侧（+y），开到 80° 以上时把手在左前方、手指朝右，左臂比右臂顺手。
  move_thermos：  右手从侧面捏住保温壶的把手，抬起、收回胸前、转腰 ~170°，放到身后岛台侧翼上，松手、退出。
                  转腰期间两臂改发 JOINT_ABS 保持关节角不动（发 EEF_ABS 会让逆解和腰部转动互相抵消）。

路点都写在世界系（几何取自资产碰撞体，见 contracts/placeholder_geniesim.yaml 的 kosmo 条目），每次推理按钩子写的
目标文件（BMK_TARGET_FILE：底座世界位姿、夹爪中心位置 / 姿态，base_link 系）换算到 base_link 下，按 EEF_ABS 发。
夹爪中心系（gripper_*_center_link）：+z = 手指伸出方向，x = 两指开合方向。

  python3 tools/kosmo/ref_server.py --task open_microwave --port 18995 --targets-file <目标文件>
"""
import argparse
import json
import time

import msgpack
import numpy as np
from scipy.spatial.transform import Rotation as R
from websockets.sync.server import serve

ap = argparse.ArgumentParser()
ap.add_argument("--task", choices=["open_microwave", "move_thermos", "idle"], required=True)
ap.add_argument("--port", type=int, default=18995)
ap.add_argument("--targets-file", required=True)
ap.add_argument("--closed", type=float, default=0.0)
ap.add_argument("--open", type=float, default=-0.785)
ap.add_argument("--chunk", type=int, default=5)
ap.add_argument("--latency", type=float, default=0.3)
ap.add_argument("--gain", type=float, default=0.8)
ap.add_argument("--max-step", type=float, default=0.04)
ap.add_argument("--max-rot-deg", type=float, default=8.0, help="每次推理姿态最多转多少度")
ap.add_argument("--open-deg", type=float, default=85.0, help="open_microwave：门拉到多少度")
ap.add_argument("--waist-deg", type=float, default=170.0, help="move_thermos：转腰角度（腰 yaw 限位 ±174.75°）")
ap.add_argument("--place", default="-4.80,-3.0", help="move_thermos：保温壶（杯底中心）放到岛台上的世界 xy")
ap.add_argument("--grasp-z", type=float, default=0.99, help="move_thermos：捏把手的高度（世界 z）")
ap.add_argument("--tuck-r", type=float, default=0.50, help="move_thermos：转腰前手在底座前方多远（m，base 系）")
ap.add_argument("--tuck-z", type=float, default=1.30, help="move_thermos：转腰前手的高度（m）")
ap.add_argument("--waist-rate", type=float, default=0.12, help="move_thermos：转腰每次推理转多少弧度（0.06 时 170° 要约 9 s，PLACE.ON 的 15 s 时限不够）")
ap.add_argument("--carry-step", type=float, default=0.03, help="move_thermos：拿着壶移动时每次推理最多走多少米")
ap.add_argument("--log", default="")
a = ap.parse_args()


def rz(deg):
    return R.from_euler("z", deg, degrees=True)


def frame(z, x):
    """由手指方向 z、开合方向 x（世界系）组出夹爪中心姿态。"""
    z = np.asarray(z, float) / np.linalg.norm(z)
    x = np.asarray(x, float)
    x = x - (x @ z) * z
    x /= np.linalg.norm(x)
    return R.from_matrix(np.column_stack([x, np.cross(z, x), z]))


def mv(pos, rot, grip, tol=0.012, steps=30, step=None, flip_ok=True):
    return {"kind": "move", "pos": np.asarray(pos, float), "rot": rot, "grip": grip, "tol": tol, "steps": steps,
            "step": step, "flip_ok": flip_ok}


def grip(g, n=8):
    return {"kind": "grip", "grip": g, "n": n}


def waist(index, delta_deg, grip_state):
    return {"kind": "waist", "index": index, "delta": np.radians(delta_deg), "grip": grip_state}


def plan_microwave():
    # 把手竖杆 silver_pull：x -3.625~-3.602，y -2.862~-2.846，z 0.901~1.068（中心取 z 0.985）
    # 门轴（door_hinge 在世界系的位置，cabinet 局部 (-0.217,-0.17,0.135) 换算）：x -3.604，y -2.527，竖直
    hinge = np.array([-3.604, -2.527, 0.985])
    h0 = np.array([-3.6135, -2.854, 0.985])
    r = h0 - hinge

    def at(th):                      # 门开 th 度时把手位置与夹爪姿态（门绕 z 转 -th）
        q = rz(-th)
        return hinge + q.apply(r), frame(q.apply([1, 0, 0]), q.apply([0, 1, 0]))

    p0, R0 = at(0)
    steps = [mv(p0 - R0.apply([0, 0, 0.12]), R0, "open", steps=40),
             mv(p0 - R0.apply([0, 0, 0.005]), R0, "open", tol=0.008, step=0.015),
             grip("closed", 8)]
    for th in np.arange(5, a.open_deg + 0.1, 5):
        p, Rt = at(th)
        steps.append(mv(p, Rt, "closed", tol=0.015, steps=12, step=0.02, flip_ok=False))
    p, Rt = at(a.open_deg)
    steps += [grip("open", 6), mv(p - Rt.apply([0, 0, 0.10]), Rt, "open", steps=20, flip_ok=False)]
    return "left", steps


def plan_thermos():
    # 把手 fixed_handle：x -3.574~-3.503，y -3.176~-3.12，z 0.949~1.107；壶身中心 (-3.486,-3.111)，杯底 z 0.835
    # 2026-11-24 第一版：抬起后收到胸前 z 1.35 → 逆解不收敛（右手在 base 系 x 0.44 m 处最高约 1.30 m）。
    # 第二版：收到 base 系 (0.25,-0.08,1.105) 仍不收敛。改为先离线算可达图（tools/kosmo/reach.py），在可达区里选路点；
    # 捏把手偏下的位置（z --grasp-z），让后面各路点低 4 cm。
    body = np.array([-3.486, -3.111])
    hc = np.array([-3.538, -3.148, a.grasp_z])
    d = np.r_[body - hc[:2], 0.0]
    d /= np.linalg.norm(d)                      # 从把手指向壶身（水平）
    Rg = frame(d, np.cross([0, 0, 1.0], d))     # 手指水平指向壶身，两指水平开合（垂直于把手所在的竖直面）
    up = hc[2] - 0.835                          # 捏的位置比杯底高多少
    base = np.array([-4.259, -3.047, 0.0])      # G2 底座（实测）
    island_z = 1.092
    # 收手位姿取自离线可达图（tools/kosmo/reach.py）：此姿态下右手 z 1.30 时 base 系 x ≥ 0.45 才解得出；
    # 杯底在岛台面以上 ~5 cm，转腰时壶从岛台上方扫过。转 170° 后手在世界 (-4.52,-2.90,1.46)（腰轴不在底座原点、躯干前倾）
    tuck = base + np.array([a.tuck_r, -0.08, a.tuck_z])
    px, py = (float(v) for v in a.place.split(","))
    q = rz(a.waist_deg)
    off = q.apply(np.r_[hc[:2] - body, 0.0])    # 转腰后把手相对壶身的偏移也转过去了
    Rp = q * Rg
    above = np.array([px, py, island_z + 0.035 + up]) + off
    down = np.array([px, py, island_z + 0.006 + up]) + off
    steps = [mv(hc - Rg.apply([0, 0, 0.12]), Rg, "open", steps=40),
             mv(hc - Rg.apply([0, 0, 0.01]), Rg, "open", tol=0.008, step=0.015),
             grip("closed", 8),
             mv(hc + [0, 0, 0.06], Rg, "closed", step=0.015, flip_ok=False),
             mv(tuck, Rg, "closed", step=a.carry_step, steps=40, flip_ok=False),
             waist(4, a.waist_deg, "closed"),
             mv(above, Rp, "closed", step=a.carry_step, steps=40, flip_ok=False),
             mv(down, Rp, "closed", tol=0.01, step=0.012, steps=25, flip_ok=False),
             grip("open", 6),
             mv(down - Rp.apply([0, 0, 0.10]) + [0, 0, 0.03], Rp, "open", steps=25, flip_ok=False)]
    return "right", steps


ARM, PLAN = {"open_microwave": plan_microwave, "move_thermos": plan_thermos, "idle": lambda: ("right", [])}[a.task]()
LOG = open(a.log, "a") if a.log else None


def log(**kw):
    line = json.dumps(kw, ensure_ascii=False, default=lambda o: np.round(np.asarray(o, float), 4).tolist())
    print(line, flush=True)
    if LOG:
        LOG.write(line + "\n")
        LOG.flush()


def new_state():
    return {"i": 0, "n": 0, "q0": None, "flip": None, "joints": None, "waist_goal": None, "grip": a.open}


st = new_state()


def read_targets():
    try:
        with open(a.targets_file) as f:
            return json.load(f)
    except (OSError, json.JSONDecodeError):
        return None


def q2R(q):
    return R.from_quat(list(q))          # end_pose 四元数 xyzw（scripted_pick_server 实测）


def hold(cur, joints=None):
    res = {}
    if joints is not None:
        h = len(joints) // 2
        res["left_arm"] = {"values": [joints[:h]] * a.chunk, "kind": "JOINT_ABS"}
        res["right_arm"] = {"values": [joints[h:]] * a.chunk, "kind": "JOINT_ABS"}
    else:
        for s in ("left", "right"):
            res[f"{s}_arm"] = {"values": [list(cur[s][0]) + list(st["q0"][s])] * a.chunk, "kind": "EEF_ABS", "base_link": "base_link"}
    for s in ("left", "right"):
        res[f"{s}_effector"] = [[st["grip"] if s == ARM else a.open]] * a.chunk
    return res


def step(req):
    time.sleep(a.latency)
    p = req.get("params", {})
    S = p.get("states", {})
    ee = (S.get("end_pose") or {}).get("base_link", {})
    cur = {s: (np.array(ee[f"{s}_arm"]["position"], float), list(ee[f"{s}_arm"]["orientation"])) for s in ("left", "right")}
    if st["q0"] is None:
        st["q0"] = {s: cur[s][1] for s in cur}
    tg = read_targets()
    if st["i"] >= len(PLAN) or not tg or "base" not in tg or ARM not in tg.get("gripper_center", {}):
        if st["i"] >= len(PLAN) and st["n"] == 0:
            log(event="plan_done")
            st["n"] = 1
        return hold(cur, st["joints"])
    w = PLAN[st["i"]]
    bp, Rb = np.array(tg["base"]["pos"]), R.from_matrix(np.array(tg["base"]["rot"]))
    hand_b = np.array(tg["gripper_center"][ARM])
    Rc_b = R.from_matrix(np.array(tg["gripper_rot"][ARM]))
    Ree = q2R(cur[ARM][1])
    st["n"] += 1
    adv = False
    res = None
    if w["kind"] == "grip":
        st["grip"] = a.closed if w["grip"] == "closed" else a.open
        st["joints"] = None
        res = hold(cur)
        res[f"{ARM}_arm"] = {"values": [list(cur[ARM][0]) + list(cur[ARM][1])] * a.chunk, "kind": "EEF_ABS", "base_link": "base_link"}
        adv = st["n"] >= w["n"]
        info = {}
    elif w["kind"] == "waist":
        ws = list(S.get("waist_joint_states") or [])
        if st["waist_goal"] is None:
            st["joints"] = list(S.get("arm_joint_states"))
            st["waist_goal"] = list(ws)
            st["waist_goal"][w["index"]] += w["delta"]
            st["waist_from"] = list(ws)
        k = w["index"]
        u = min(1.0, st["n"] * a.waist_rate / abs(w["delta"]))   # 每次推理转 waist_rate 弧度
        cmd = list(st["waist_from"])
        cmd[k] = st["waist_from"][k] + (st["waist_goal"][k] - st["waist_from"][k]) * u
        res = hold(cur, st["joints"])
        res["waist"] = {"values": [cmd] * a.chunk, "kind": "JOINT_ABS"}
        err = abs(ws[k] - st["waist_goal"][k]) if ws else 0.0
        adv = (u >= 1.0 and err < np.radians(2)) or st["n"] >= 120
        info = {"waist": ws[k] if ws else None, "goal": st["waist_goal"][k], "err_deg": float(np.degrees(err))}
        if adv:
            st["joints"] = None
            st["q0"] = {s: cur[s][1] for s in cur}
            st["waist_hold"] = cmd
    else:
        goal_b = Rb.inv().apply(w["pos"] - bp)
        Rg_b = Rb.inv() * w["rot"]
        if w["flip_ok"] and st["flip"] is None:
            # 开合方向正负两种都行：选离当前姿态近的那个，之后整段沿用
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
        info = {"err_cm": err * 100, "ang_deg": ang}
    if "waist_hold" in st and "waist" not in res:
        res["waist"] = {"values": [st["waist_hold"]] * a.chunk, "kind": "JOINT_ABS"}
    log(event="step", i=st["i"], kind=w["kind"], n=st["n"], **info)
    if adv:
        log(event="waypoint_done", i=st["i"], kind=w["kind"], n=st["n"], **info)
        st["i"] += 1
        st["n"] = 0
    return res


def handle(ws):
    global st
    st = new_state()
    log(event="connect", task=a.task, arm=ARM, waypoints=len(PLAN))
    try:
        for msg in ws:
            ws.send(msgpack.packb({"result": step(msgpack.unpackb(msg, raw=False))}))
    except Exception as e:
        log(event="closed", error=f"{type(e).__name__}: {e}")


with serve(handle, "0.0.0.0", a.port, max_size=None) as server:
    print(f"[kosmo-ref] {a.task} listening on {a.port}", flush=True)
    server.serve_forever()
