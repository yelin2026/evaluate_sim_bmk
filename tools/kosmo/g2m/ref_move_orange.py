"""移动底盘 G2（g2crsb90d）K02 v0.2"把橘子拿到卡座桌上"5 个布局的参考解（读仿真真值的闭环脚本，只用来验证布局 / 资产 / 判定链路可行，
不是策略）。底盘控制、软合爪同 ref_move_thermos.py；手臂改成关节轨迹（见下）。

流程（路点全部来自 configs/kosmo_g2m/move_orange.json 的 plan，由 build_move_orange.py 生成、reach_move_orange.py 离线核对过可达）：
  起点即抓取站位（橘子在底座前 0.53 m、右 0.10 m）→ 关节插值到预抓取（抓取点上方 12 cm，手指朝下）→ 竖直下到抓取点
  （夹爪中心在橘子实际球心下方 2.4 cm、往前 1 cm）→ 合爪（夹持力上限 4）→ 抬 10 cm → 斜着收到搬运位姿（再高 15 cm、往回 20 cm：
  橘子在过道上方，避开水吧台南端的立面）→ 停一下 → 底盘沿路线走到目标卡座桌前（过道里只横移，出过道后在空地上转身）→ 停一下
  → 手降 15 cm → 放置点上方 6 cm → 放到橘子底离台面 5 mm → 松手 → 竖直退 10 cm → 原地等判定

手臂：启动时用 orange_ik.plan_all（和离线核对 reach_move_orange.py 同一个函数、同样的输入）把整条关节轨迹算好，按 JOINT_ABS 执行。
  末端闭环（EEF_ABS 每步从实测姿态出发）跟不上大幅转腕的路径；从收手姿态连续求解又会落到肘部内收、顶到躯干的分支
  （2026-11-25 本地 L0 实测，见 orange_ik.py）。
底盘：wheels POSE_DELTA（底座系 [dx, dy, dyaw]）；走路时两臂保持最后的关节指令；不走路时按真值把底盘拉回计划站位。
夹爪：G2 · 90d，0 全开、-0.91 全合；夹持力由批跑的 gripper_drive_max_force 给（橘子 4，tools/kosmo/p110_a2a_batch.sh）。

  python3 tools/kosmo/g2m/ref_move_orange.py --manifest-task g2m_manip_kosmo_move_orange_l0 --manifest configs/kosmo_g2m/move_orange.json \\
      --port 18991 --targets-file <BMK_TARGET_FILE>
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

ap = argparse.ArgumentParser()
ap.add_argument("--manifest-task", required=True)
ap.add_argument("--manifest", default="")
ap.add_argument("--port", type=int, default=18991)
ap.add_argument("--targets-file", required=True)
ap.add_argument("--closed", type=float, default=-0.91, help="合拢指令下限（全合）")
ap.add_argument("--open", type=float, default=0.0)
ap.add_argument("--chunk", type=int, default=6, help="手臂段每次推理执行多少步（30 Hz）")
ap.add_argument("--latency", type=float, default=0.0)
ap.add_argument("--pts-per-call", type=int, default=4, help="手臂段每次推理走几个轨迹点（每点 2 cm / 6°，关节插值段每点每关节 ≤ 0.06 rad）")
ap.add_argument("--slow-pts", type=int, default=2, help="拿着橘子 / 最后贴近时每次推理走几个轨迹点")
ap.add_argument("--hold-chunk", type=int, default=15, help="停一下 / 合爪时每次推理执行多少步")
ap.add_argument("--drive-chunk", type=int, default=90, help="走路段每次推理执行多少步（30 Hz）。判定卡按控制步数计时（t_max 5400 步），"
                "观测前的落稳等待不计：150 步 / 1.5 m 时 L4 用 3718 步，90 步 / 1.0 m 用 2936 步")
ap.add_argument("--drive-step", type=float, default=1.0, help="走路段每段最多走多少米")
ap.add_argument("--drive-yaw", type=float, default=90.0, help="走路段每段最多转多少度（45° 时原地转 90° 用了约 30 s）")
ap.add_argument("--settle-n", type=int, default=1, help="搬运前 / 放下前原地停几次推理，让橘子不晃")
ap.add_argument("--hold-base", type=int, default=1, help="非走路阶段按真值把底盘拉回计划站位")
ap.add_argument("--upto", type=int, default=0, help="子测试用：只执行前 N 个路点（0 = 全部）")
ap.add_argument("--soft-close", type=int, default=0, help="力控合爪：每次推理合 --soft-step，夹爪一碰到橘子就停在当时指令再多合 --soft-extra"
                "（同 ref_move_thermos.py；橘子用直接合拢：指尖先碰到球面上部时软合爪就停住了，夹不起）")
ap.add_argument("--soft-step", type=float, default=0.05)
ap.add_argument("--soft-extra", type=float, default=0.10, help="碰到后多合多少")
ap.add_argument("--pad", type=float, default=None, help="子测试用：覆盖 plan.pad（夹爪中心在球心上方多少米）")
ap.add_argument("--release-dz", type=float, default=0.005, help="松手时橘子底离台面多高（米）")
ap.add_argument("--log", default="")
a = ap.parse_args()

_REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
M = next(m for m in json.load(open(a.manifest or os.path.join(_REPO, "configs/kosmo_g2m/move_orange.json")))
         if m["task"] == a.manifest_task)
P = M["plan"]
ARM = "right"
OBJ = M["bindings"]["orange"]
LOG = open(a.log, "a") if a.log else None


def log(**kw):
    line = json.dumps(kw, ensure_ascii=False, default=lambda o: np.round(np.asarray(o, float), 4).tolist())
    print(line, flush=True)
    if LOG:
        LOG.write(line + "\n")
        LOG.flush()


def rz(deg):
    return R.from_euler("z", deg, degrees=True)


def frame(z, x):
    z = np.asarray(z, float) / np.linalg.norm(z)
    x = np.asarray(x, float)
    x = x - (x @ z) * z
    x /= np.linalg.norm(x)
    return R.from_matrix(np.column_stack([x, np.cross(z, x), z]))


# ---------------- 路点 ----------------
def jt(traj, slow=False, name="", fix=None):
    """关节轨迹段（预先解好的 14 维关节点列）。fix=(预抓取点, 抓取点, 姿态, 名义球心)（底座系）：进入时按橘子实际球心把抓取点挪过去，
    从这段第一个关节点连续重解（同 orange_ik.Arm.chain）。"""
    return {"kind": "jt", "traj": traj, "slow": slow, "name": name, "fix": fix}


def grip(g, n=8, chunk=None, soft=False):
    return {"kind": "grip", "grip": g, "n": n, "chunk": chunk, "soft": soft}


def drive(x, y, yaw, step, tol=0.03, steps=80):
    return {"kind": "drive", "goal": (float(x), float(y), float(yaw)), "step": step, "tol": tol, "steps": steps}


def plan():
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import orange_ik as OI
    import reach_move_orange as RM
    PP = dict(P, pad=P["pad"] if a.pad is None else a.pad)
    global ARM_IK
    ARM_IK = OI.Arm()
    pk = RM.check(ARM_IK, PP, M["bindings"]["geo"]["goal_top_z"])      # 同离线核对
    o_nom = RM.to_base(P["grasp_stance"], [P["orange_xy"][0], P["orange_xy"][1], P["orange_z"]])
    log(event="plan", yaw=pk["yaw"], g=pk["g"], carry=pk["carry"], gd=pk["gd"], n_cands=pk["n_cands"],
        lens=[len(pk[k]) for k in ("approach", "descend", "lift", "above", "down", "retreat")])
    gs = P["grasp_stance"]
    steps = [drive(gs[0], gs[1], gs[2], a.drive_step, tol=0.015),
             jt(pk["approach"], name="approach"),
             jt(pk["descend"], slow=True, name="descend", fix=(pk["g"] + [0, 0, 0.12], pk["g"], pk["Rc"], o_nom)),
             grip("closed", 40 if a.soft_close else 4, chunk=a.hold_chunk, soft=bool(a.soft_close)),
             grip("closed", 2, chunk=a.hold_chunk),
             jt(pk["lift"], slow=True, name="lift_carry"),
             grip("closed", a.settle_n, chunk=a.hold_chunk)]
    for x, y, yaw in P["route"]:
        steps.append(drive(x, y, yaw, a.drive_step, tol=0.03))
    steps[-1]["tol"] = 0.015                                     # 桌前站位要准一点
    steps += [grip("closed", a.settle_n, chunk=a.hold_chunk),
              jt(pk["above"], slow=True, name="above"),
              jt(pk["down"], slow=True, name="down"),
              grip("open", 3, chunk=a.hold_chunk),
              jt(pk["retreat"], name="retreat")]
    return steps


PLAN = plan()
if a.upto:
    PLAN = PLAN[:a.upto]


def new_state():
    return {"i": 0, "n": 0, "jhold": None, "grip": a.open, "base_goal": None, "soft_cmd": None, "soft_hold": None}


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


def arms(res, qs, n):
    """qs：一个或几个 14 维关节点，在 n 步里依次发（每点重复 n // len(qs) 步）。"""
    qs = [np.asarray(q, float) for q in qs]
    rep = max(1, n // len(qs))
    seq = [q for q in qs for _ in range(rep)]
    seq += [qs[-1]] * (n - len(seq))
    res["left_arm"] = {"values": [list(q[:7]) for q in seq], "kind": "JOINT_ABS"}
    res["right_arm"] = {"values": [list(q[7:]) for q in seq], "kind": "JOINT_ABS"}
    res["left_effector"] = [[a.open]] * n
    res["right_effector"] = [[st["grip"]]] * n


def add_base_hold(res, tg, n):
    """非走路阶段：底盘按真值拉回计划站位（小步：每次推理最多 2 cm、1°）。"""
    if not a.hold_base or st["base_goal"] is None or not tg or "base" not in tg:
        return
    cmd, dist, dyaw = wheels_to(tg, st["base_goal"], 0.02, 1.0)
    if dist < 0.004 and dyaw < math.radians(0.3):
        cmd = [0.0, 0.0, 0.0]
    res["wheels"] = {"values": [cmd] * n, "kind": "POSE_DELTA"}


def obj_world(tg, bp, Rb):
    if OBJ in (tg.get("objects") or {}):
        return bp + Rb.apply(np.array(tg["objects"][OBJ], float))
    return None


def step(req):
    if a.latency:
        time.sleep(a.latency)
    S = req.get("params", {}).get("states", {})
    q = np.array(S.get("arm_joint_states") or [], float)
    if st["jhold"] is None and len(q) == 14:
        st["jhold"] = q.copy()
    tg = read_targets()
    res = {}
    if st["i"] >= len(PLAN) or not tg or "base" not in tg or ARM not in tg.get("gripper_center", {}):
        if st["i"] >= len(PLAN) and st["n"] == 0:
            log(event="plan_done")
            st["n"] = 1
        if st["jhold"] is not None:
            arms(res, [st["jhold"]], a.chunk)
        add_base_hold(res, tg, a.chunk)
        if tg and "base" in tg and st["i"] >= len(PLAN):
            bp, Rb_m, _ = base_pose(tg)
            ow = obj_world(tg, bp, R.from_matrix(Rb_m))
            if ow is not None and st["n"] % 10 == 1:
                log(event="after", orange_w=ow)          # 松手后橘子会不会滚
            st["n"] += 1
        return res
    w = PLAN[st["i"]]
    bp, Rb_m, byaw = base_pose(tg)
    Rb = R.from_matrix(Rb_m)
    st["n"] += 1
    ow = obj_world(tg, bp, Rb)
    info = {"orange_w": ow}
    if w["kind"] == "drive":
        cmd, dist, dyaw = wheels_to(tg, w["goal"], w["step"], a.drive_yaw)
        n = a.drive_chunk
        arms(res, [st["jhold"]], n)
        res["wheels"] = {"values": [cmd] * n, "kind": "POSE_DELTA"}
        adv = (dist < w["tol"] and dyaw < math.radians(2.0)) or st["n"] >= w["steps"]
        info.update(base=[round(float(bp[0]), 3), round(float(bp[1]), 3), round(math.degrees(byaw), 1)], goal=w["goal"],
                    dist_cm=dist * 100, dyaw_deg=math.degrees(dyaw))
        if adv:
            st["base_goal"] = w["goal"]
    elif w["kind"] == "grip":
        touching = OBJ in ((tg.get("gripper_contacts") or {}).get(ARM) or [])
        if w["soft"]:                            # 力控合爪：逐步合，碰到就停
            if st["soft_hold"] is None:
                st["soft_cmd"] = a.open if st["soft_cmd"] is None else st["soft_cmd"]
                if touching:
                    st["soft_hold"] = max(a.closed, st["soft_cmd"] - a.soft_extra)
                    st["n"] = max(st["n"], w["n"] - 3)        # 碰到后再停 3 次推理就进下一步
                else:
                    st["soft_cmd"] = max(a.closed, st["soft_cmd"] - a.soft_step)
                    if st["soft_cmd"] <= a.closed:
                        st["soft_hold"] = a.closed
            st["grip"] = st["soft_cmd"] if st["soft_hold"] is None else st["soft_hold"]
        elif w["grip"] == "closed":
            st["grip"] = st["soft_hold"] if st["soft_hold"] is not None else a.closed
        else:
            st["grip"] = a.open
            st["soft_hold"] = st["soft_cmd"] = None
        n = w.get("chunk") or a.chunk
        arms(res, [st["jhold"]], n)
        add_base_hold(res, tg, n)
        adv = st["n"] >= w["n"]
        info.update(grip_cmd=st["grip"], touching=touching, grip_q=S.get("gripper_states"))
    else:                                        # jt：关节轨迹
        if st["n"] == 1:
            st["k"] = 0
            st["traj"] = w["traj"]
            if w.get("fix") is not None and ow is not None:
                pre_b, g_b, Rc, o_nom = w["fix"]
                xy = rz(-math.degrees(byaw)).apply([ow[0] - bp[0], ow[1] - bp[1], 0.0])
                delta = np.array([xy[0], xy[1], ow[2]]) - o_nom       # 橘子实际球心 − 名义球心（底座系 xy、世界 z，同 RM.to_base）
                delta = np.clip(delta, -0.03, 0.03)
                if np.linalg.norm(delta) > 0.002:
                    try:
                        st["traj"] = ARM_IK.chain(w["traj"][0], [pre_b + delta, g_b + delta], Rc)
                        info["fix_cm"] = delta * 100
                    except Exception as e:
                        log(event="fix_fail", error=str(e)[:160])
        traj = st["traj"]
        per = a.slow_pts if w["slow"] else a.pts_per_call
        nxt = traj[st["k"]:st["k"] + per]
        st["k"] += len(nxt)
        if nxt:
            st["jhold"] = np.array(nxt[-1], float)
        arms(res, nxt or [st["jhold"]], a.chunk)
        add_base_hold(res, tg, a.chunk)
        jerr = float(np.abs(st["jhold"] - q).max()) if len(q) == 14 else 0.0
        adv = (st["k"] >= len(traj) and jerr < 0.03) or st["n"] >= len(traj) // max(1, per) + 25
        info.update(name=w["name"], k=st["k"], jerr=jerr, hand_b=tg["gripper_center"][ARM], q=q, qcmd=st["jhold"])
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
    print(f"[kosmo-g2m-ref] move_orange {a.manifest_task} listening on {a.port}", flush=True)
    server.serve_forever()
