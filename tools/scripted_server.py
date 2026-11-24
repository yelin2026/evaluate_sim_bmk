"""按脚本出动作的最小推理服务（Genie Sim corobot 协议：WebSocket + msgpack），用来不接真实模型也能让回合跑起来。

动作：两臂保持当前关节角；夹爪在 CLOSE_AT 秒合上、OPEN_AT 秒张开；END_AT 秒回 episode_done 结束回合。
时间按服务端收到本回合第一个请求起的墙钟计（够用来验证状态读取，不用于评分）。

  python3 tools/scripted_server.py --port 18999 --close-at 3 --open-at 6 --end-at 10 --closed 1.0 --open 0.0
"""
import argparse
import time

import msgpack
from websockets.sync.server import serve

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=18999)  # 8999 在工作站上已被别的服务占用
ap.add_argument("--chunk", type=int, default=10)
ap.add_argument("--close-at", type=float, default=3.0)
ap.add_argument("--open-at", type=float, default=6.0)
ap.add_argument("--end-at", type=float, default=10.0)
ap.add_argument("--closed", type=float, default=1.0)
ap.add_argument("--open", type=float, default=0.0)
ap.add_argument("--latency", type=float, default=0.3, help="模拟推理耗时（秒）。回得太快时 Genie Sim 的动作步会远快于物理时间，StepOut 提前结束回合")
a = ap.parse_args()

state = {"episode": None, "t0": None, "n": 0}


def handle(ws):
    state.update(episode=object(), t0=None, n=0)   # 每个新连接重新计时（一次运行一个连接）
    try:
        _handle(ws)
    except Exception as e:  # 客户端断开不影响服务继续监听
        print(f"[scripted] connection closed: {type(e).__name__}", flush=True)


def _handle(ws):
    for msg in ws:
        req = msgpack.unpackb(msg, raw=False)
        p = req.get("params", {})
        ep = p.get("episode_idx")
        if ep != state["episode"]:
            state.update(episode=ep, t0=time.time(), n=0)
        state["n"] += 1
        t = time.time() - state["t0"]
        arm = list(p.get("states", {}).get("arm_joint_states", []))
        half = len(arm) // 2
        g = a.closed if a.close_at <= t < a.open_at else a.open
        n = a.chunk
        res = {
            "left_arm": {"values": [arm[:half]] * n, "kind": "JOINT_ABS"},
            "right_arm": {"values": [arm[half:]] * n, "kind": "JOINT_ABS"},
            "left_effector": [[g]] * n,
            "right_effector": [[g]] * n,
        }
        if t >= a.end_at or p.get("episode_done"):
            res["episode_done"] = True
        if state["n"] % 10 == 1:
            print(f"[scripted] ep={ep} n={state['n']} t={t:.1f}s gripper={g} arm_dim={len(arm)}", flush=True)
        time.sleep(a.latency)
        ws.send(msgpack.packb({"result": res}))



with serve(handle, "0.0.0.0", a.port, max_size=None) as server:
    print(f"[scripted] listening on {a.port}", flush=True)
    server.serve_forever()
