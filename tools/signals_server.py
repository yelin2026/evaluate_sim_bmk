"""按脚本出动作的推理服务，用来在仿真里制造“补充信号”的失败场景（不是策略）。

两臂默认保持回合开始时的关节角；夹爪按 --grip 保持开 / 合。可以让某个手臂关节在一段时间内线性转动：
  --ramp 13:+4.0:3:6      第 13 号关节（arm_joint_states 拼接顺序，左 7 + 右 7，右腕 = 13）在 3–6 s 内转 +4 rad
                          （超过限位时物理会停在限位上，用来制造“关节到极限”）
可给多个 --ramp。回合在 --end-at 秒后结束。默认端口 18998，避免和另一个窗口的 18999 冲突。

  python3 tools/signals_server.py --port 18998 --end-at 15 --ramp 13:+4.0:3:6
"""
import argparse
import time

import msgpack
from websockets.sync.server import serve

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=18998)
ap.add_argument("--chunk", type=int, default=10)
ap.add_argument("--end-at", type=float, default=15.0)
ap.add_argument("--grip", choices=["open", "closed"], default="open")
ap.add_argument("--closed", type=float, default=0.0, help="omnipicker：0 合上")
ap.add_argument("--open", type=float, default=-0.785, help="omnipicker：-0.785 张开")
ap.add_argument("--ramp", action="append", default=[], help="关节序号:增量rad:开始s:结束s")
ap.add_argument("--latency", type=float, default=0.3, help="模拟推理耗时，太快时 Genie Sim 的 StepOut 会提前结束回合")
a = ap.parse_args()
RAMPS = []
for r in a.ramp:
    i, d, t0, t1 = r.split(":")
    RAMPS.append((int(i), float(d), float(t0), float(t1)))

state = {"episode": None, "t0": None, "n": 0, "q0": None}


def handle(ws):
    state.update(episode=object(), t0=None, n=0, q0=None)
    try:
        for msg in ws:
            req = msgpack.unpackb(msg, raw=False)
            p = req.get("params", {})
            ep = p.get("episode_idx")
            arm = [float(v) for v in p.get("states", {}).get("arm_joint_states", [])]
            if ep != state["episode"] or state["q0"] is None:
                state.update(episode=ep, t0=time.time(), n=0, q0=list(arm))
            state["n"] += 1
            t = time.time() - state["t0"]
            q = list(state["q0"])
            for i, d, t0, t1 in RAMPS:
                if i < len(q):
                    q[i] += d * min(max((t - t0) / (t1 - t0), 0.0), 1.0)
            half = len(q) // 2
            g = a.closed if a.grip == "closed" else a.open
            n = a.chunk
            res = {"left_arm": {"values": [q[:half]] * n, "kind": "JOINT_ABS"},
                   "right_arm": {"values": [q[half:]] * n, "kind": "JOINT_ABS"},
                   "left_effector": [[g]] * n, "right_effector": [[g]] * n}
            if t >= a.end_at or p.get("episode_done"):
                res["episode_done"] = True
            if state["n"] % 10 == 1:
                print(f"[signals] n={state['n']} t={t:.1f}s arm_dim={len(arm)} q={[round(v, 2) for v in q]}", flush=True)
            time.sleep(a.latency)
            ws.send(msgpack.packb({"result": res}))
    except Exception as e:
        print(f"[signals] connection closed: {type(e).__name__}", flush=True)


with serve(handle, "0.0.0.0", a.port, max_size=None) as server:
    print(f"[signals] listening on {a.port}", flush=True)
    server.serve_forever()
