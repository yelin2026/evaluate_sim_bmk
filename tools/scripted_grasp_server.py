"""闭环脚本抓取服务（只用于验证 GRASP 类判定，不是策略）。

读钩子写出的目标文件（BMK_TARGET_FILE，base_link 系下物体中心、夹爪中心），按阶段输出 EEF_ABS 动作：
  approach：夹爪中心移到物体前方 --approach 米处（沿 base x 向机器人一侧退）
  reach   ：夹爪中心移到物体中心（可用 --reach-offset 调前后）
  close   ：合夹爪，停 --close-steps 次推理
  lift    ：抬高 --lift 米
  hold    ：保持
每次推理：新末端目标 = 当前末端位姿 + (阶段目标 − 当前夹爪中心)，姿态保持回合开始时的末端姿态。
阶段在误差 < --tol 或超过 --max-steps 次推理后推进。

  python3 tools/scripted_grasp_server.py --target benchmark_beverage_bottle_0fe25dfa --arm left \
      --targets-file /tmp/bmk_targets.json --port 18999
"""
import argparse
import json
import time

import msgpack
import numpy as np
from websockets.sync.server import serve

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=18999)
ap.add_argument("--target", required=True)
ap.add_argument("--arm", choices=["left", "right"], default="left")
ap.add_argument("--targets-file", default="/tmp/bmk_targets.json")
ap.add_argument("--approach", type=float, default=0.12)
ap.add_argument("--reach-offset", type=float, default=0.0)
ap.add_argument("--lift", type=float, default=0.12)
ap.add_argument("--tol", type=float, default=0.015)
ap.add_argument("--gain", type=float, default=0.8, help="每次推理朝目标走误差的多少")
ap.add_argument("--max-step", type=float, default=0.05, help="每次推理末端最多移动多少米")
ap.add_argument("--max-steps", type=int, default=25)
ap.add_argument("--close-steps", type=int, default=6)
ap.add_argument("--closed", type=float, default=0.0, help="omnipicker：0 合上")
ap.add_argument("--open", type=float, default=1.0, help="omnipicker：1 张开")
ap.add_argument("--skip-close", action="store_true", help="反例：不合夹爪")
ap.add_argument("--skip-lift", action="store_true", help="反例：合上后不抬")
ap.add_argument("--release-after", type=int, default=0, help="反例：进入 lift 后第 N 次推理张开夹爪（0 表示不松），用来制造“抬起后在保持期内滑落”")
ap.add_argument("--chunk", type=int, default=5)
ap.add_argument("--latency", type=float, default=0.3)
a = ap.parse_args()

PHASES = ["approach", "reach", "close", "lift", "hold"]


def new_state():
    return {"phase": 0, "n_in_phase": 0, "quat": None, "goal_base": None, "log": []}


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
        print(f"[grasp] connection closed: {type(e).__name__} {e}", flush=True)


def step(req):
    time.sleep(a.latency)
    p = req.get("params", {})
    ee = (p.get("states", {}).get("end_pose") or {}).get("base_link", {})
    cur = {s: (np.array(ee[f"{s}_arm"]["position"]), np.array(ee[f"{s}_arm"]["orientation"])) for s in ("left", "right")}
    if st["quat"] is None:
        st["quat"] = {s: cur[s][1] for s in cur}
    tg = read_targets()
    phase = PHASES[st["phase"]]
    grip = a.open
    goal_ee = {s: cur[s][0] for s in cur}          # 默认原地
    err = None
    if tg and a.target in tg["objects"] and a.arm in tg.get("gripper_center", {}):
        obj = np.array(tg["objects"][a.target])
        hand = np.array(tg["gripper_center"][a.arm])
        if st["goal_base"] is None:
            st["goal_base"] = obj.copy()
        base = st["goal_base"]
        if phase == "approach":
            goal = base + np.array([-a.approach, 0, 0])
        elif phase in ("reach", "close"):
            goal = base + np.array([a.reach_offset, 0, 0])
        else:
            goal = base + np.array([a.reach_offset, 0, a.lift])
        d = goal - hand
        err = float(np.linalg.norm(d))
        move = a.gain * d
        n = np.linalg.norm(move)
        if n > a.max_step:
            move *= a.max_step / n
        goal_ee[a.arm] = cur[a.arm][0] + move
        if phase in ("close", "lift", "hold") and not a.skip_close:
            grip = a.closed
        st.setdefault("since_lift", 0)
        if phase in ("lift", "hold"):
            st["since_lift"] += 1
        if a.release_after and st["since_lift"] >= a.release_after:
            grip = a.open
    st["n_in_phase"] += 1
    adv = False
    if phase in ("approach", "reach", "lift") and err is not None and (err < a.tol or st["n_in_phase"] >= a.max_steps):
        adv = True
    if phase == "close" and st["n_in_phase"] >= a.close_steps:
        adv = True
    if phase == "lift" and a.skip_lift:
        adv = True
    if adv and st["phase"] < len(PHASES) - 1:
        st["phase"] += 1
        st["n_in_phase"] = 0
    print(f"[grasp] {phase:8s} err={err if err is None else round(err, 3)} grip={grip} "
          f"hand={None if not tg else [round(v, 3) for v in tg['gripper_center'].get(a.arm, [])]}", flush=True)
    res = {}
    for s in ("left", "right"):
        vals = list(goal_ee[s]) + list(st["quat"][s])
        res[f"{s}_arm"] = {"values": [vals] * a.chunk, "kind": "EEF_ABS", "base_link": "base_link"}
        g = grip if s == a.arm else a.open
        res[f"{s}_effector"] = [[g]] * a.chunk
    return res


with serve(handle, "0.0.0.0", a.port, max_size=None) as server:
    print(f"[grasp] listening on {a.port}", flush=True)
    server.serve_forever()
