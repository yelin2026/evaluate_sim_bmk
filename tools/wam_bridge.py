"""Genie Sim（CoRobot 推理协议）↔ OpenWAM 推理服务的转接层。用来测“端到端策略”这条评测链路是否通畅。

  .venv_agent/bin/python tools/wam_bridge.py --port 18998 --work out/agent_work/<回合> --wam ws://127.0.0.1:18848
  .venv_agent/bin/python tools/wam_bridge.py --port 18998 --work ... --mock     # 不连模型：手原地小幅摆动，只测仿真这一侧

被测模型：OpenWAM-Alpha-Sim-RoboTwin-Full（RoboTwin 2.0 全任务微调，aloha-agilex 双臂，末端位姿动作）。
服务端协议（openwam/deploy/server.py）：发 {"type":"obs","images":{head_camera,left_wrist_camera,right_wrist_camera}
(base64 图片),"prompt","state"}，回 {"type":"action","action":[...]}，每次回一步动作；服务端缓存一个动作块，用完才重新推理。
状态 / 动作 20 维 = 每臂 [xyz(3) + rot6d(6) + 夹爪(1, 0 合 ~ 1 开)]，在 RoboTwin 世界系里（统一成 80 维时取 0:10 和 34:44）。
这份权重没在 G2 上训练过，动作对 G2 没有意义，这里只验证链路：画面和状态送得进去、动作拿得回来、仿真照着执行、判定和录像照常产出。

坐标映射（2026-11-23，链路测试用，不是标定）：
- G2 base_link：x 前、y 左、z 上。RoboTwin 世界：x 右、y 前、z 上，原点在桌面中央附近。
  位置：rt = (-y, x - DX, z - DZ)，DX / DZ 让 G2 手的初始位置落到 RoboTwin 训练数据的均值附近（左手约 (-0.22,-0.18,0.95)）。
- 姿态：R_rt = A · R_g2 · T，A 是绕 z 转 +90°（G2 底座系 → RoboTwin 世界系），T 把 RoboTwin 工具系的 x（接近方向）对到
  G2 末端的 z（夹爪伸出方向）；工具系约定未核对。
- 用夹爪中心（end_link 沿 z 0.148 m）当末端点，发回 G2 时再换回 end_link。
- 安全：每个控制步位置最多走 --max-dp 米、姿态最多转 --max-dr 度（相对上一步指令累计限幅），位置再夹到 G2 手够得着的盒子里。
"""
import argparse
import base64
import io
import json
import time
from pathlib import Path

import msgpack
import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation as R
from websockets.sync.client import connect
from websockets.sync.server import serve

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=18998)
ap.add_argument("--work", required=True)
ap.add_argument("--wam", default="ws://127.0.0.1:18848")
ap.add_argument("--mock", action="store_true")
ap.add_argument("--exec", type=int, default=8, help="每个 Genie Sim 请求回几步动作")
ap.add_argument("--max-dp", type=float, default=0.01, help="每控制步位置最大变化（米）")
ap.add_argument("--max-dr", type=float, default=3.0, help="每控制步姿态最大变化（度）")
ap.add_argument("--open", type=float, default=-0.785)
ap.add_argument("--closed", type=float, default=0.0)
ap.add_argument("--max-requests", type=int, default=600)
ap.add_argument("--prompt", default="")
a = ap.parse_args()
WORK = Path(a.work)
WORK.mkdir(parents=True, exist_ok=True)
LOG = WORK / "wam_log.jsonl"

CENTER_OFF = np.array([0.0, 0.0, 0.00537 + 0.14308])
A = R.from_euler("z", 90, degrees=True)                       # G2 底座系 → RoboTwin 世界系
T = R.from_matrix(np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]], dtype=float))   # 列：RT 工具 x→G2 z、y→G2 x、z→G2 y
RT_LEFT_MEAN = np.array([-0.219, -0.181, 0.954])              # normalization_stats.npy 里左手位置均值
CHUNK = 32                                                    # 服务端动作块长度（num_frames 33 - 1，inference_horizon 缺省 = 整块）
_b = io.BytesIO()
Image.new("RGB", (8, 8)).save(_b, "JPEG")
TINY = {"head_camera": base64.b64encode(_b.getvalue()).decode(), "left_wrist_camera": None, "right_wrist_camera": None}
BOX_LO, BOX_HI =np.array([0.25, -0.55, 0.75]), np.array([0.75, 0.55, 1.45])   # G2 夹爪中心安全盒（底座系）


def log(**kw):
    kw["wall"] = round(time.time(), 3)
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(json.dumps(kw, ensure_ascii=False, default=str) + "\n")
    print("[wam]", json.dumps(kw, ensure_ascii=False, default=str)[:240], flush=True)


def rot6d(r):
    m = r.as_matrix()
    return np.concatenate([m[:, 0], m[:, 1]])               # 旋转矩阵前两列（openwam rotation.py 的约定）


def from6d(v):
    a1, a2 = np.asarray(v[:3], float), np.asarray(v[3:6], float)
    b1 = a1 / (np.linalg.norm(a1) + 1e-9)
    b2 = a2 - b1 * (b1 @ a2)
    b2 /= np.linalg.norm(b2) + 1e-9
    return R.from_matrix(np.stack([b1, b2, np.cross(b1, b2)], axis=1))


class Bridge:
    def __init__(self):
        self.n = 0
        self.off = None             # (DX, DZ)：首个请求时按左手位置定
        self.prev = None            # 限幅起点 {arm: (center, R)}：每个请求重置为实测位姿，同一请求内逐步累计
        self.ws = None
        self.k = 0                  # 已向服务端要过几步动作
        if not a.mock:
            self.ws = connect(a.wam, max_size=None, open_timeout=30, ping_interval=None)
            self.ws.send(json.dumps({"type": "ping"}))
            log(event="wam_connected", pong=json.loads(self.ws.recv()))
            self.ws.send(json.dumps({"type": "reset"}))
            self.ws.recv()

    def g2_to_rt(self, c, r):
        return np.array([-c[1], c[0] - self.off[0], c[2] - self.off[1]]), A * r * T

    def rt_to_g2(self, p, r):
        return np.array([p[1] + self.off[0], -p[0], p[2] + self.off[1]]), A.inv() * r * T.inv()

    def step(self, req):
        p = req.get("params", {})
        st = p.get("states", {})
        ee = (st.get("end_pose") or {}).get("base_link") or {}
        self.n += 1
        if not all(f"{s}_arm" in ee for s in ("left", "right")):
            log(event="no_end_pose", keys=list(ee))
            return {"episode_done": True}
        grip = np.array(st.get("gripper_states") or [a.open, a.open], dtype=float).ravel()
        if grip.size > 2:
            grip = np.array([grip[0], grip[grip.size // 2]])
        cur = {}
        for s in ("left", "right"):
            pe = np.array(ee[f"{s}_arm"]["position"], float)
            re = R.from_quat(ee[f"{s}_arm"]["orientation"])     # xyzw
            cur[s] = (pe + re.apply(CENTER_OFF), re)
        if self.off is None:
            c = cur["left"][0]
            self.off = (c[0] - RT_LEFT_MEAN[1], c[2] - RT_LEFT_MEAN[2])
            log(event="frame_offset", dx=round(self.off[0], 3), dz=round(self.off[1], 3))
        # 限幅以实测位姿为起点：手被关节限位 / 逆解不收敛挡住时，指令不会越积越远（第一次链路测试里右手就是这样卡死的）
        self.prev = dict(cur)
        state = []
        for k, s in enumerate(("left", "right")):
            pr, rr = self.g2_to_rt(*cur[s])
            g = (grip[k] - a.closed) / (a.open - a.closed)
            state += list(pr) + list(rot6d(rr)) + [float(np.clip(g, 0, 1))]
        imgs = p.get("images") or {}
        b64 = {}
        for key, cam in (("head_camera", "head"), ("left_wrist_camera", "hand_left"), ("right_wrist_camera", "hand_right")):
            im = imgs.get(cam)
            b64[key] = base64.b64encode(im["image_data"]).decode() if isinstance(im, dict) and im.get("image_data") else None
        prompt = a.prompt or p.get("prompt") or ""
        t = time.time()
        acts, lat = [], []
        for i in range(a.exec):
            if a.mock:
                v = np.array(state)
                v[0] += 0.03 * np.sin(self.n * 0.3)
                acts.append(v)
                continue
            # 服务端只在动作块用完时（每 CHUNK 步）才看画面重新推理，其余请求只是从缓存里取一步：
            # 那些请求发一张极小的占位图，省掉经 Mac 中转的传图时间
            fresh = self.k % CHUNK == 0
            self.k += 1
            self.ws.send(json.dumps({"type": "obs", "images": b64 if fresh else TINY, "prompt": prompt, "state": state}))
            r = json.loads(self.ws.recv())
            if r.get("type") != "action":
                log(event="wam_error", resp=r)
                return {"episode_done": True}
            v = np.asarray(r["action"], float)
            if v.size == 80:
                v = np.concatenate([v[0:10], v[34:44]])
            acts.append(v)
            lat.append(r.get("latency_ms"))
        wall = time.time() - t
        out = {"left": [], "right": []}, {"left": [], "right": []}
        raw_dp = 0.0
        for v in acts:
            for k, s in enumerate(("left", "right")):
                seg = v[k * 10:(k + 1) * 10]
                tc, tr = self.rt_to_g2(seg[:3], from6d(seg[3:9]))
                pc, prr = self.prev[s]
                raw_dp = max(raw_dp, float(np.linalg.norm(tc - pc)))
                d = tc - pc
                n = np.linalg.norm(d)
                c = np.clip(pc + (d * min(1.0, a.max_dp / n) if n > 1e-9 else d), BOX_LO, BOX_HI)
                dr = tr * prr.inv()
                ang = np.degrees(dr.magnitude())
                rr = (R.from_rotvec(dr.as_rotvec() * min(1.0, a.max_dr / ang)) if ang > 1e-6 else dr) * prr
                self.prev[s] = (c, rr)
                endp = c - rr.apply(CENTER_OFF)
                out[0][s].append(list(endp) + list(rr.as_quat()))
                out[1][s].append([a.closed + float(np.clip(seg[9], 0, 1)) * (a.open - a.closed)])
        rec = dict(event="infer", n=self.n, prompt=prompt[:80], cams=[k for k, v in b64.items() if v],
                   state=np.round(state, 3).tolist(), act0=np.round(acts[0], 3).tolist(), raw_step_max_m=round(raw_dp, 3),
                   wall_s=round(wall, 3), server_ms=lat)
        if self.n <= 3 or self.n % 10 == 0:
            log(**rec)
        else:
            with open(LOG, "a", encoding="utf-8") as f:
                f.write(json.dumps(rec, default=str) + "\n")
        res = {}
        for s in ("left", "right"):
            res[f"{s}_arm"] = {"values": out[0][s], "kind": "EEF_ABS", "base_link": "base_link"}
            res[f"{s}_effector"] = out[1][s]
        if self.n >= a.max_requests:
            res["episode_done"] = True
            log(event="max_requests")
        return res


def handle(ws):
    """和 Genie Sim 的连接断开（回合结束时通常不发 close 帧）记 connection_closed；连不上 / 调不通 OpenWAM 记
    service_error 并让回合结束——bmk.validity 据此把回合判为无效、重跑，不算进被测模型的成绩。"""
    log(event="connect", mock=a.mock)
    try:
        b = Bridge()
    except Exception as e:
        log(event="service_error", where="connect_wam", error=f"{type(e).__name__}: {e}")
        return
    try:
        for msg in ws:
            req = msgpack.unpackb(msg, raw=False)
            try:
                res = b.step(req)
            except Exception as e:
                log(event="service_error", where="step", n=b.n, error=f"{type(e).__name__}: {e}")
                res = {"episode_done": True}
            ws.send(msgpack.packb({"result": res}))
    except Exception as e:
        log(event="connection_closed", error=f"{type(e).__name__}: {e}", requests=b.n)


with serve(handle, "0.0.0.0", a.port, max_size=None) as server:
    print(f"[wam] listening on {a.port}，{'mock' if a.mock else a.wam}", flush=True)
    server.serve_forever()
