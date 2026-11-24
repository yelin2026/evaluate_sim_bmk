"""闭环脚本：从上往下抓取并放置（只用于验证判定，不是策略；用的是仿真真值位置）。

读钩子写出的目标文件（BMK_TARGET_FILE：base_link 系下物体中心 / 姿态、夹爪中心 / 姿态、底座世界位姿），按阶段输出 EEF_ABS 动作。
夹爪中心连杆（gripper_*_center_link）：+z = 手指伸出方向，x = 两指开合方向（URDF：center = gripper_base 绕 z 转 -90°，
手指在 gripper_base 的 ±y 上）。从上往下抓：z 朝下，x 水平且垂直于瓶身长轴。

阶段（位置都是夹爪中心的目标，base_link 系）：
  approach  移到物体正上方 --pre 米，同时姿态逐步转到“朝下”
  descend   下到物体中心 + --grasp-dz
  close     合爪，停 --close-steps 次推理
  lift      抬到抓取点上方 --lift 米
  transport 移到放置点（--place 世界坐标）上方 --place-pre 米      （不给 --place 时抬起后就保持）
  lower     下到放置点 + --place-dz
  release   张开夹爪，停 --release-steps 次推理
  retreat   回到放置点上方 --place-pre 米
  hold      保持
每次推理：新末端目标 = 当前末端位置 + gain ·（阶段目标 − 当前夹爪中心），每次最多移动 --max-step 米。
--probe：不动，只把收到的末端位姿和目标文件打印出来（用来核对四元数顺序和夹爪轴向）。
"""
import argparse
import json
import time

import msgpack
import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp
from websockets.sync.server import serve

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=18999)
ap.add_argument("--target", required=True)
ap.add_argument("--arm", choices=["left", "right"], default="right")
ap.add_argument("--targets-file", default="/tmp/bmk_targets.json")
ap.add_argument("--long-axis", default="0,1,0", help="物体系里瓶身长轴（Genie Sim 饮料瓶 +Y）")
ap.add_argument("--quat-order", choices=["xyzw", "wxyz"], default="xyzw", help="end_pose / EEF_ABS 的四元数顺序")
ap.add_argument("--pre", type=float, default=0.15)
ap.add_argument("--grasp-dz", type=float, default=0.0)
ap.add_argument("--lift", type=float, default=0.25)
ap.add_argument("--place", default="", help="放置点世界坐标 x,y,z（物体中心应到的位置）")
ap.add_argument("--place-pre", type=float, default=0.10)
ap.add_argument("--place-dz", type=float, default=0.01)
ap.add_argument("--place-pitch", type=float, default=0.0,
                help="运送 / 放置时夹爪向前倾多少度（绕底座 y 轴，即横躺瓶子的长轴转，瓶子仍是横躺）；远处够不着时用")
ap.add_argument("--rot-steps", type=int, default=8, help="approach 阶段用几次推理把姿态转过去")
ap.add_argument("--tol", type=float, default=0.012)
ap.add_argument("--gain", type=float, default=0.8)
ap.add_argument("--max-step", type=float, default=0.05)
ap.add_argument("--carry-max-step", type=float, default=0.0, help="夹着东西时（lift / transport / lower）每次推理最多移动多少米；0 = 同 --max-step")
ap.add_argument("--max-steps", type=int, default=30)
ap.add_argument("--close-steps", type=int, default=6)
ap.add_argument("--release-steps", type=int, default=5)
ap.add_argument("--closed", type=float, default=0.0)
ap.add_argument("--open", type=float, default=-0.785)
ap.add_argument("--chunk", type=int, default=5)
ap.add_argument("--latency", type=float, default=0.3)
ap.add_argument("--probe", action="store_true")
a = ap.parse_args()

PHASES = ["approach", "descend", "close", "lift", "transport", "lower", "release", "retreat", "hold"]
if not a.place:
    PHASES = ["approach", "descend", "close", "lift", "hold"]
MOVE = {"approach", "descend", "lift", "transport", "lower", "retreat"}
LONG = np.array([float(v) for v in a.long_axis.split(",")])


def q2R(q):
    q = list(q)
    return R.from_quat(q if a.quat_order == "xyzw" else q[1:] + q[:1])


def R2q(r):
    q = r.as_quat().tolist()   # xyzw
    return q if a.quat_order == "xyzw" else q[3:] + q[:3]


def new_state():
    return {"phase": 0, "n": 0, "q0": None, "off": None, "Rd": None, "grasp_at": None, "place_base": None, "k": 0}


st = new_state()


def read_targets():
    try:
        with open(a.targets_file) as f:
            return json.load(f)
    except (OSError, json.JSONDecodeError):
        return None


def handle(ws):
    global st
    st = new_state()
    try:
        for msg in ws:
            ws.send(msgpack.packb({"result": step(msgpack.unpackb(msg, raw=False))}))
    except Exception as e:
        print(f"[pick] connection closed: {type(e).__name__} {e}", flush=True)


def desired_rot(tg, cur_center_R):
    """夹爪中心的目标姿态：z 朝下，x 水平且垂直于瓶身长轴（两种符号里选离当前姿态近的）。"""
    axis = np.array(tg["objects_rot"][a.target]) @ LONG
    h = np.array([axis[0], axis[1], 0.0])
    h = h / (np.linalg.norm(h) + 1e-9) if np.linalg.norm(h) > 1e-3 else np.array([1.0, 0.0, 0.0])
    best = None
    for sgn in (1, -1):
        x = sgn * np.array([-h[1], h[0], 0.0])
        z = np.array([0.0, 0.0, -1.0])
        y = np.cross(z, x)
        Rd = R.from_matrix(np.column_stack([x, y, z]))
        ang = (Rd * cur_center_R.inv()).magnitude()
        if best is None or ang < best[0]:
            best = (ang, Rd)
    return best[1]


def step(req):
    time.sleep(a.latency)
    p = req.get("params", {})
    ee = (p.get("states", {}).get("end_pose") or {}).get("base_link", {})
    cur = {s: (np.array(ee[f"{s}_arm"]["position"], dtype=float), list(ee[f"{s}_arm"]["orientation"]))
           for s in ("left", "right")}
    tg = read_targets()
    if st["q0"] is None:
        st["q0"] = {s: cur[s][1] for s in cur}
    if a.probe or not tg or a.target not in tg.get("objects", {}):
        st["k"] += 1
        if st["k"] <= 3 or a.probe and st["k"] % 10 == 0:
            print(f"[pick] probe k={st['k']} ee={ {s: (cur[s][0].round(3).tolist(), np.round(cur[s][1], 4).tolist()) for s in cur} }", flush=True)
            if tg:
                print(f"[pick]   targets: center={tg.get('gripper_center')} center_rot={tg.get('gripper_rot', {}).get(a.arm)} "
                      f"obj={tg['objects'].get(a.target)} obj_size={tg.get('objects_size', {}).get(a.target)} base={tg.get('base')}", flush=True)
        return hold(cur, a.open)

    hand = np.array(tg["gripper_center"][a.arm])
    Rc = R.from_matrix(np.array(tg["gripper_rot"][a.arm]))
    Ree = q2R(cur[a.arm][1])
    if st["off"] is None:
        st["off"] = Ree.inv() * Rc          # 末端姿态 → 夹爪中心姿态（固定偏差）
        st["Rd"] = desired_rot(tg, Rc)
        st["R0"] = Rc
        print(f"[pick] ee→center 偏差 {np.round(st['off'].as_rotvec(), 3).tolist()} rad；目标转角 "
              f"{np.degrees((st['Rd'] * Rc.inv()).magnitude()):.1f}°", flush=True)
    obj = np.array(tg["objects"][a.target])
    phase = PHASES[st["phase"]]
    if a.place and st["place_base"] is None and "base" in tg:
        bp, br = np.array(tg["base"]["pos"]), np.array(tg["base"]["rot"])
        st["place_base"] = br.T @ (np.array([float(v) for v in a.place.split(",")]) - bp)

    if phase in ("approach", "descend"):
        anchor = obj
    else:
        if st["grasp_at"] is None:
            st["grasp_at"] = obj.copy()
        anchor = st["grasp_at"]
    goal = {"approach": anchor + [0, 0, a.pre], "descend": anchor + [0, 0, a.grasp_dz],
            "close": hand, "lift": anchor + [0, 0, a.lift]}.get(phase)
    if a.place:
        pb = st["place_base"]
        goal = {"transport": pb + [0, 0, a.place_pre], "lower": pb + [0, 0, a.place_dz],
                "release": hand, "retreat": pb + [0, 0, a.place_pre]}.get(phase, goal)
    if goal is None:
        goal = hand
    d = goal - hand
    err = float(np.linalg.norm(d))
    move = a.gain * d
    n = np.linalg.norm(move)
    lim = a.carry_max_step if a.carry_max_step and phase in ("lift", "transport", "lower") else a.max_step
    if n > lim:
        move *= lim / n
    # 姿态：approach 阶段从初始姿态逐步插值到朝下；transport 阶段再逐步前倾 --place-pitch，之后保持
    u = min(1.0, (st["n"] + 1) / a.rot_steps) if phase == "approach" else 1.0
    Rcen = Slerp([0, 1], R.concatenate([st["R0"], st["Rd"]]))([u])[0]
    if a.place_pitch and phase in ("transport", "lower", "release", "retreat"):
        w = min(1.0, (st["n"] + 1) / a.rot_steps) if phase == "transport" else 1.0
        Rcen = R.from_rotvec([0, -np.radians(a.place_pitch) * w, 0]) * st["Rd"]
    q_cmd = R2q(Rcen * st["off"].inv())
    grip = a.closed if phase in ("close", "lift", "transport", "lower") or (phase == "hold" and not a.place) else a.open

    st["n"] += 1
    adv = False
    rot_done = u >= 1.0 and (phase != "transport" or not a.place_pitch or st["n"] + 1 >= a.rot_steps)
    if phase in MOVE and ((err < a.tol and rot_done) or st["n"] >= a.max_steps):
        adv = True
    if phase == "close" and st["n"] >= a.close_steps:
        adv = True
    if phase == "release" and st["n"] >= a.release_steps:
        adv = True
    if adv and st["phase"] < len(PHASES) - 1:
        st["phase"] += 1
        st["n"] = 0
    ang = np.degrees((st["Rd"] * Rc.inv()).magnitude())
    print(f"[pick] {phase:9s} err={err:.3f} 姿态差={ang:5.1f}° grip={grip} hand={np.round(hand, 3).tolist()} "
          f"obj={np.round(obj, 3).tolist()}", flush=True)
    res = hold(cur, a.open)
    vals = list(cur[a.arm][0] + move) + q_cmd
    res[f"{a.arm}_arm"] = {"values": [vals] * a.chunk, "kind": "EEF_ABS", "base_link": "base_link"}
    res[f"{a.arm}_effector"] = [[grip]] * a.chunk
    return res


def hold(cur, grip):
    res = {}
    for s in ("left", "right"):
        vals = list(cur[s][0]) + list(st["q0"][s])
        res[f"{s}_arm"] = {"values": [vals] * a.chunk, "kind": "EEF_ABS", "base_link": "base_link"}
        res[f"{s}_effector"] = [[grip]] * a.chunk
    return res


with serve(handle, "0.0.0.0", a.port, max_size=None) as server:
    print(f"[pick] listening on {a.port}", flush=True)
    server.serve_forever()
