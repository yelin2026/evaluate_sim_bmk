"""移动底盘 G2（g2crsb90d）"移保温壶"5 个布局的参考解（读仿真真值的闭环脚本，只用来验证布局 / 资产 / 判定链路可行，不是策略）。
核心（末端闭环、夹爪、按壶真实位置闭环放下）复制自 tools/kosmo/ref_server.py 的 move_thermos，另加底盘移动。

流程（路点全部来自 configs/kosmo_g2m/move_thermos.json 的 plan，由 tools/kosmo/g2m/build_move_thermos.py 生成、
reach_move_thermos.py 离线核对过可达）：
  走到壶前（底盘横移到抓取站位）→ 右手从侧面捏把手 → 抬 6 cm → 斜着收到身前右侧（搬运位姿；L0 离右边那只壶最近约 6 cm）
  → 停一下等壶不晃 → 底盘沿路线慢走到目标卡座桌前（过道里只横移，出过道后在空地上转身）
  → 停一下 → 到放置点上方小步闭环对准 → 按壶底真实高度放下 → 松手 → 手退开
底盘：wheels POSE_DELTA（底座系 [dx, dy, dyaw]，相对每段开头的位姿；genie_sim 每次观测前等底盘到位停稳）。
  走路段每次推理发 --drive-chunk 步（缺省 90 步 = 3 s），每段最多走 --drive-step 米、转 --drive-yaw 度；两臂发 JOINT_ABS
  保持走路开始时的关节角（发 EEF_ABS 时逆解会跟着底盘晃动来回修正）。
  不走路的阶段每次推理都按真值把底盘拉回计划站位（手臂往前伸时反作用力会把自由滚动的底盘往后推，genie_sim pi_env 注释里有实测）。
夹爪：G2 · 90d 平行夹爪，0 全开、-0.91 全合（tools/agent_bench.sh）；夹持力由批跑的 gripper_drive_max_force 给（保温壶 15 = 资产原值）。

  python3 tools/kosmo/g2m/ref_move_thermos.py --manifest-task g2m_manip_kosmo_move_thermos_l0 --manifest configs/kosmo_g2m/move_thermos.json \
      --port 18995 --targets-file <BMK_TARGET_FILE>
"""
import argparse
import json
import math
import os
import time

import msgpack
import numpy as np
from scipy.spatial.transform import Rotation as R
from websockets.sync.server import serve

ap = argparse.ArgumentParser()
ap.add_argument("--manifest-task", required=True)
ap.add_argument("--manifest", default="")
ap.add_argument("--port", type=int, default=18995)
ap.add_argument("--targets-file", required=True)
ap.add_argument("--closed", type=float, default=-0.91, help="合拢指令：全合 -0.91 时顶在把手上（实测停在 -0.74）力矩饱和、指头每帧来回抖，genie_sim 观测前的落稳判据过不了，每次白等 2 仿真秒；-0.84 时驱动不饱和")
ap.add_argument("--open", type=float, default=0.0)
ap.add_argument("--chunk", type=int, default=5)
ap.add_argument("--latency", type=float, default=0.05)
ap.add_argument("--gain", type=float, default=0.8)
ap.add_argument("--max-step", type=float, default=0.02)
ap.add_argument("--max-rot-deg", type=float, default=6.0)
ap.add_argument("--carry-step", type=float, default=0.05, help="拿着壶时手每次推理最多移动多少米")
ap.add_argument("--hold-chunk", type=int, default=15, help="拿着壶时每次推理执行多少步：带载时腕关节实测比指令差 ~0.012 rad（判据 0.01），每次观测都要等满 2 仿真秒，所以少推理几次、每次多走几步")
ap.add_argument("--drive-chunk", type=int, default=90, help="走路段每次推理执行多少步（30 Hz）：拿着壶时每次观测前都要等满 2 仿真秒（带载落不稳），每段走长一点才划得来")
ap.add_argument("--drive-step", type=float, default=0.75, help="走路段每段最多走多少米（拿着壶；90 步 3 s 内走完，约 0.25 m/s）")
ap.add_argument("--drive-step-empty", type=float, default=0.5, help="空手走到壶前每段最多走多少米")
ap.add_argument("--drive-yaw", type=float, default=45.0, help="走路段每段最多转多少度（90 步 3 s，约 15°/s）")
ap.add_argument("--settle-n", type=int, default=3, help="搬运前 / 放下前原地停几次推理（每次 --hold-chunk 步 + 观测前等落稳），让壶不晃")
ap.add_argument("--hold-base", type=int, default=1, help="非走路阶段按真值把底盘拉回计划站位")
ap.add_argument("--upto", type=int, default=0, help="子测试用：只执行前 N 个路点（0 = 全部）")
ap.add_argument("--soft-close", type=int, default=0, help="力控合爪：每次推理合 --soft-step，夹爪指面一碰到壶就停在当时指令再多合 --soft-extra"
                "（全合 -0.91 时角度式 90d 指尖走圆弧，先碰把手盒外棱把它楔出去，2026-11-25 本地实测）")
ap.add_argument("--soft-step", type=float, default=0.05)
ap.add_argument("--soft-extra", type=float, default=0.08, help="碰到后多合多少（指令 - 实际 ≈ 挤压量；驱动刚度 100 → 约 8 的力，上限 15）")
ap.add_argument("--grip-back", type=float, default=None, help="子测试用：覆盖 plan.grip.back（夹爪中心在把手中心前多少米）")
ap.add_argument("--grasp-z", type=float, default=None, help="子测试用：覆盖 plan.grasp_z")
ap.add_argument("--lift", type=float, default=0.06, help="捏住后竖直抬多高（米），再收到搬运位姿")
ap.add_argument("--carry-rel", default="", help="子测试用：搬运位姿改成 抓取点 + (dx, dz)（底座系，米），例 \"0,0.06\"")
ap.add_argument("--log", default="")
a = ap.parse_args()

_REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
M = next(m for m in json.load(open(a.manifest or os.path.join(_REPO, "configs/kosmo_g2m/move_thermos.json")))
         if m["task"] == a.manifest_task)
P = M["plan"]
ARM = "right"
KETTLE_YAW = {"KettleFrontLeft": 15.6, "KettleFrontRight": 18.0, "KettleRearLeft": -27.7, "KettleRearRight": 66.0}


def rz(deg):
    return R.from_euler("z", deg, degrees=True)


def frame(z, x):
    z = np.asarray(z, float) / np.linalg.norm(z)
    x = np.asarray(x, float)
    x = x - (x @ z) * z
    x /= np.linalg.norm(x)
    return R.from_matrix(np.column_stack([x, np.cross(z, x), z]))


def mv(pos, rot, tol=0.012, steps=30, step=None, flip_ok=True, **kw):
    return {"kind": "move", "pos": np.asarray(pos, float), "rot": rot, "tol": tol, "steps": steps, "step": step, "flip_ok": flip_ok, **kw}


def grip(g, n=8, chunk=None):
    return {"kind": "grip", "grip": g, "n": n, "chunk": chunk}


def drive(x, y, yaw, step, tol=0.03, steps=80):
    return {"kind": "drive", "goal": (float(x), float(y), float(yaw)), "step": step, "tol": tol, "steps": steps}


def world(stance, pb):
    """底座系的点 → 世界（按计划站位）。"""
    x, y, yaw = stance
    v = rz(yaw).apply([pb[0], pb[1], 0.0])
    return np.array([x + v[0], y + v[1], pb[2]])


def plan():
    k = M["bindings"]["thermos"]
    kx, ky, kyaw = P["kettle"]
    kyaw = KETTLE_YAW[k] if kyaw is None else kyaw
    body = np.array([kx, ky])
    # 夹爪几何（plan.grip，build_move_thermos.py 定）：把手碰撞体在壶本体系 x -0.083~-0.021、y -0.042~-0.002（沿 -x 伸出、厚 4 cm），
    # 手指方向 = 本体 +x 转 delta（从壶的右前方斜着夹，右手留在身体右前方），夹爪中心在把手露出段中心前 back
    # （G2 · 90d 指腹在中心前 0.6–7.5 cm，开合方向是中心系 y 轴，OmniPicker 是 x 轴）
    G = P["grip"]
    dl = np.array([math.cos(math.radians(G["delta"])), math.sin(math.radians(G["delta"])), 0.0])
    back = G["back"] if a.grip_back is None else a.grip_back
    off = rz(kyaw).apply(np.r_[G["handle_local"], 0.0] - back * dl)   # 夹爪中心相对壶身（世界系）
    hc = np.array([body[0] + off[0], body[1] + off[1], P["grasp_z"] if a.grasp_z is None else a.grasp_z])
    d = rz(kyaw).apply(dl)                                    # 手指方向（水平）
    Rg = frame(d, [0, 0, 1.0])                                # x 竖直 → 90d 两指（中心系 y）水平开合，夹住把手 4 cm 厚的方向
    up = hc[2] - 0.835                                        # 夹爪中心比壶底高多少
    gs = P["grasp_stance"]; carry = P["carry_b"]
    if a.carry_rel:
        dx, dz = (float(v) for v in a.carry_rel.split(","))
        hb = rz(-gs[2]).apply(np.r_[hc[:2] - gs[:2], 0.0])
        carry = [hb[0] + dx, hb[1], hc[2] + dz]
    lift = hc + [0, 0, a.lift]
    steps = [drive(gs[0], gs[1], gs[2], a.drive_step_empty, tol=0.015),
             mv(hc - Rg.apply([0, 0, 0.12]) + [0, 0, 0.06], Rg, steps=60),   # 预抓取点上方：不让手斜着切下来压到台面
             mv(hc - Rg.apply([0, 0, 0.12]), Rg, steps=30, flip_ok=False),
             mv(hc, Rg, tol=0.008, step=0.015),
             dict(grip("closed", 40 if a.soft_close else 8), soft=bool(a.soft_close)),
             grip("closed", 4),
             mv(lift, Rg, step=0.03, flip_ok=False, chunk=a.hold_chunk),
             mv(world(gs, carry), Rg, step=a.carry_step, steps=20, flip_ok=False, chunk=a.hold_chunk),
             grip("closed", a.settle_n, chunk=a.hold_chunk)]
    for x, y, yaw in P["route"]:
        steps.append(drive(x, y, yaw, a.drive_step, tol=0.03))
    sx, sy, syaw = P["stand"]
    steps[-1]["tol"] = 0.015                                  # 桌前站位要准一点
    q = rz(syaw - gs[2]); o2 = q.apply(off); Rp = q * Rg     # 转身后壶和夹爪一起转了
    gx, gy = P["place_xy"]; gz = M["bindings"]["geo"]["goal_top_z"]
    above = np.array([gx, gy, gz + 0.05 + up]) + o2
    down = np.array([gx, gy, gz + 0.008 + up]) + o2
    # 放下前两段按真值闭环（ref_server 的经验：壶捏着把手会在手里转，按壶身实际位置修正手的目标，按真实壶底高度下放）
    steps += [grip("closed", a.settle_n, chunk=a.hold_chunk),
              mv(world(P["stand"], [carry[0], carry[1], carry[2] - 0.24]), Rp, step=a.carry_step, steps=20, flip_ok=False, chunk=a.hold_chunk),   # 先把手从搬运高度降下来
              mv(above, Rp, tol=0.012, step=0.03, steps=20, flip_ok=False, chunk=a.hold_chunk, place=(k, (gx, gy), gz + 0.04)),
              mv(down, Rp, tol=0.01, step=0.015, steps=20, flip_ok=False, chunk=a.hold_chunk, place=(k, (gx, gy), gz + 0.008)),
              grip("open", 3, chunk=a.hold_chunk),
              mv(down - Rp.apply([0, 0, 0.10]) + [0, 0, 0.04], Rp, steps=25, flip_ok=False)]
    return steps


PLAN = plan()
if a.upto:
    PLAN = PLAN[:a.upto]
LOG = open(a.log, "a") if a.log else None


def log(**kw):
    line = json.dumps(kw, ensure_ascii=False, default=lambda o: np.round(np.asarray(o, float), 4).tolist())
    print(line, flush=True)
    if LOG:
        LOG.write(line + "\n")
        LOG.flush()


def new_state():
    return {"i": 0, "n": 0, "q0": None, "flip": None, "drive_q": None, "grip": a.open, "base_goal": None}


st = new_state()


def read_targets():
    try:
        with open(a.targets_file) as f:
            return json.load(f)
    except (OSError, json.JSONDecodeError):
        return None


def wrap(x):
    return (x + math.pi) % (2 * math.pi) - math.pi


def base_pose(tg):
    bp, Rb = np.array(tg["base"]["pos"], float), np.array(tg["base"]["rot"], float)
    return bp, Rb, math.atan2(Rb[1][0], Rb[0][0])


def wheels_to(tg, goal, lim, lim_yaw_deg, gain=1.0):
    """底座系 [dx, dy, dyaw]：朝世界目标 (x, y, yaw) 走，平移 / 转角各自限幅。返回 (指令, 剩余距离, 剩余角度)。"""
    bp, Rb, yaw = base_pose(tg)
    ew = np.array([goal[0] - bp[0], goal[1] - bp[1]])
    c, s = math.cos(yaw), math.sin(yaw)
    eb = np.array([c * ew[0] + s * ew[1], -s * ew[0] + c * ew[1]])
    dyaw = wrap(math.radians(goal[2]) - yaw)
    mvb = gain * eb
    if np.linalg.norm(mvb) > lim:
        mvb *= lim / np.linalg.norm(mvb)
    dy = float(np.clip(dyaw, -math.radians(lim_yaw_deg), math.radians(lim_yaw_deg)))
    return [float(mvb[0]), float(mvb[1]), dy], float(np.linalg.norm(ew)), float(abs(dyaw))


def hold(cur, joints=None, n=None):
    n = n or a.chunk
    res = {}
    if joints is not None:
        h = len(joints) // 2
        res["left_arm"] = {"values": [joints[:h]] * n, "kind": "JOINT_ABS"}
        res["right_arm"] = {"values": [joints[h:]] * n, "kind": "JOINT_ABS"}
    else:
        for s in ("left", "right"):
            res[f"{s}_arm"] = {"values": [list(cur[s][0]) + list(st["q0"][s])] * n, "kind": "EEF_ABS", "base_link": "base_link"}
    for s in ("left", "right"):
        res[f"{s}_effector"] = [[st["grip"] if s == ARM else a.open]] * n
    return res


def add_base_hold(res, tg, n):
    """非走路阶段：底盘按真值拉回计划站位（小步：每次推理最多 2 cm、1°）。"""
    if not a.hold_base or st["base_goal"] is None or not tg or "base" not in tg:
        return
    cmd, dist, dyaw = wheels_to(tg, st["base_goal"], 0.02, 1.0)
    if dist < 0.004 and dyaw < math.radians(0.3):
        cmd = [0.0, 0.0, 0.0]
    res["wheels"] = {"values": [cmd] * n, "kind": "POSE_DELTA"}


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
        res = hold(cur, st["drive_q"])
        add_base_hold(res, tg, a.chunk)
        return res
    w = PLAN[st["i"]]
    bp, Rb_m, byaw = base_pose(tg)
    Rb = R.from_matrix(Rb_m)
    hand_b = np.array(tg["gripper_center"][ARM])
    Rc_b = R.from_matrix(np.array(tg["gripper_rot"][ARM]))
    Ree = R.from_quat(list(cur[ARM][1]))
    st["n"] += 1
    if w["kind"] == "drive":
        if st["drive_q"] is None:
            st["drive_q"] = list(S.get("arm_joint_states"))   # 走路时两臂关节角保持不动
        cmd, dist, dyaw = wheels_to(tg, w["goal"], w["step"], a.drive_yaw)
        n = a.drive_chunk
        res = hold(cur, st["drive_q"], n)
        res["wheels"] = {"values": [cmd] * n, "kind": "POSE_DELTA"}
        adv = (dist < w["tol"] and dyaw < math.radians(2.0)) or st["n"] >= w["steps"]
        info = {"base": [round(float(bp[0]), 3), round(float(bp[1]), 3), round(math.degrees(byaw), 1)], "goal": w["goal"],
                "dist_cm": dist * 100, "dyaw_deg": math.degrees(dyaw), "cmd": cmd}
        th = M["bindings"]["thermos"]
        if th in (tg.get("objects") or {}):
            info["thermos_w"] = (bp + Rb.apply(np.array(tg["objects"][th], float))).tolist()
        if adv:
            st["base_goal"] = w["goal"]
    elif w["kind"] == "grip":
        th = M["bindings"]["thermos"]
        touching = th in ((tg.get("gripper_contacts") or {}).get(ARM) or [])
        if w.get("soft"):                        # 力控合爪：逐步合，碰到就停
            if "soft_cmd" not in st:
                st["soft_cmd"] = a.open
            if st.get("soft_hold") is None:
                if touching:
                    st["soft_hold"] = max(a.closed, st["soft_cmd"] - a.soft_extra)
                    st["n"] = max(st["n"], w["n"] - 4)        # 碰到后再停 4 次推理就进下一步
                else:
                    st["soft_cmd"] = max(a.closed, st["soft_cmd"] - a.soft_step)
                    if st["soft_cmd"] <= a.closed:
                        st["soft_hold"] = a.closed
            st["grip"] = st["soft_cmd"] if st.get("soft_hold") is None else st["soft_hold"]
        elif w["grip"] == "closed":
            st["grip"] = st["soft_hold"] if st.get("soft_hold") is not None else a.closed
        else:
            st["grip"] = a.open
            st["soft_hold"] = None
        n = w.get("chunk") or a.chunk
        if st["drive_q"] is not None:            # 刚走完路：继续保持关节角（停一下等壶不晃）
            res = hold(cur, st["drive_q"], n)
        else:
            res = hold(cur)
            res[f"{ARM}_arm"] = {"values": [list(cur[ARM][0]) + list(cur[ARM][1])] * n, "kind": "EEF_ABS", "base_link": "base_link"}
        add_base_hold(res, tg, n)
        adv = st["n"] >= w["n"]
        info = {"grip_cmd": st["grip"], "touching": touching}
    else:
        if st["drive_q"] is not None:            # 从关节保持切回末端控制：以当前姿态为准
            st["drive_q"] = None
            st["q0"] = {s_: cur[s_][1] for s_ in cur}
        if w.get("place") and w["place"][0] in (tg.get("objects") or {}):
            # 闭环放置：目标 xy = 手现在的位置 + (放置点 − 壶身实际中心)；z 按壶底真实高度
            obj_w = bp + Rb.apply(np.array(tg["objects"][w["place"][0]], float))
            hand_w = bp + Rb.apply(hand_b)
            corr = np.array(w["place"][1], float) - obj_w[:2]
            if np.linalg.norm(corr) > 0.15:
                corr *= 0.15 / np.linalg.norm(corr)
            z = w["pos"][2]
            if w["place"][0] in (tg.get("objects_size") or {}):
                bottom = obj_w[2] - 0.5 * float(tg["objects_size"][w["place"][0]][2])
                z = hand_w[2] + float(np.clip(w["place"][2] - bottom, -0.05, 0.05))
            w = dict(w, pos=np.array([hand_w[0] + corr[0], hand_w[1] + corr[1], z]))
        goal_b = Rb.inv().apply(w["pos"] - bp)
        Rg_b = Rb.inv() * w["rot"]
        if w["flip_ok"] and st["flip"] is None:
            alt = Rg_b * R.from_euler("z", 180, degrees=True)
            st["flip"] = (alt * Rc_b.inv()).magnitude() < (Rg_b * Rc_b.inv()).magnitude()
        if st["flip"]:
            Rg_b = Rg_b * R.from_euler("z", 180, degrees=True)
        dvec = goal_b - hand_b
        err = float(np.linalg.norm(dvec))
        lim = w["step"] or a.max_step
        dR = Rg_b * Rc_b.inv()
        ang = np.degrees(dR.magnitude())
        # 位置、姿态按同一比例走（同离线可达核对 reach_move_thermos.py 的同步插值）：各自限幅时路径偏离核对过的那条，
        # 2026-11-25 本地实测从收手姿态去预抓取点途中逆解不收敛（残差 1.4 mm，Genie Sim 直接判回合失败）
        s = min(1.0, a.gain, lim / err if err > 1e-9 else 1.0, a.max_rot_deg / ang if ang > 1e-6 else 1.0)
        move = dvec * s
        Rcmd = R.from_rotvec(dR.as_rotvec() * s) * Rc_b
        off = Ree.inv() * Rc_b
        o = Ree.inv().apply(hand_b - cur[ARM][0])
        Ree_cmd = Rcmd * off.inv()
        ee_cmd = (hand_b + move) - Ree_cmd.apply(o)
        n = w.get("chunk") or a.chunk
        res = hold(cur, n=n)
        res[f"{ARM}_arm"] = {"values": [list(ee_cmd) + list(Ree_cmd.as_quat())] * n, "kind": "EEF_ABS", "base_link": "base_link"}
        add_base_hold(res, tg, n)
        adv = (err < w["tol"] and ang < 3.0) or st["n"] >= w["steps"]
        info = {"err_cm": err * 100, "ang_deg": ang, "hand_b": hand_b, "ee_b": cur[ARM][0], "ee_q": cur[ARM][1], "ee_cmd": ee_cmd, "ee_cmd_q": Ree_cmd.as_quat(), "arm_q": S.get("arm_joint_states")}
    log(event="step", i=st["i"], kind=w["kind"], n=st["n"], **info)
    if adv:
        log(event="waypoint_done", i=st["i"], kind=w["kind"], n=st["n"], **info)
        st["i"] += 1
        st["n"] = 0
    return res


def handle(ws):
    global st
    st = new_state()
    log(event="connect", task=a.manifest_task, arm=ARM, waypoints=len(PLAN))
    try:
        for msg in ws:
            ws.send(msgpack.packb({"result": step(msgpack.unpackb(msg, raw=False))}))
    except Exception as e:
        log(event="closed", error=f"{type(e).__name__}: {e}")


with serve(handle, "0.0.0.0", a.port, max_size=None) as server:
    print(f"[kosmo-g2m-ref] move_thermos {a.manifest_task} listening on {a.port}", flush=True)
    server.serve_forever()
