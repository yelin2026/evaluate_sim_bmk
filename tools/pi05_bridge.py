"""Genie Sim（CoRobot 推理协议）↔ openpi π0.5 推理服务的转接层。用来测“端到端策略”这条评测链路是否通畅。

  .venv_agent/bin/python tools/pi05_bridge.py --port 18998 --work out/agent_work/<回合> --pi-port 18997
  .venv_agent/bin/python tools/pi05_bridge.py --port 18998 --work ... --mock      # 不连模型：原地小幅摆动，只测仿真这一侧

被测模型：openpi 公开的 pi05_base 权重 + 它的 ALOHA 双臂配置（pi05_aloha_pen_uncap：三路相机 cam_high /
cam_left_wrist / cam_right_wrist，状态 14 维 = 每臂 6 关节 + 1 夹爪，归一化用 pi05_base 自带的 trossen 统计量）。
这份权重没在 G2 上训练过，动作对 G2 没有意义，这里只验证链路：画面和状态送得进去、动作块拿得回来、仿真照着执行、
判定和录像照常产出。

映射（2026-11-23，链路测试用，不是标定）：
- G2 每臂 7 关节，ALOHA 6 关节：去掉 G2 第 3 个关节（下标 2），送入其余 6 个；输出的 6 个写回原位，第 3 个保持当前值。
- 夹爪：G2 关节值按 --open / --closed 线性换成 ALOHA 的 0（合）~ 1（开）。
- 安全：每个控制步每个关节最多变化 --max-dq 弧度（相对上一步指令累计限幅），防止未训练的输出把仿真搞崩；
  每个动作块只执行前 --exec 步，执行完再推理。
"""
import argparse
import io
import json
import time
from pathlib import Path

import msgpack
import numpy as np
from PIL import Image
from websockets.sync.server import serve

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=18998)
ap.add_argument("--work", required=True)
ap.add_argument("--pi-host", default="127.0.0.1")
ap.add_argument("--pi-port", type=int, default=18997)
ap.add_argument("--mock", action="store_true", help="不连 π0.5，输出当前关节 + 小幅正弦摆动")
ap.add_argument("--exec", type=int, default=10, help="每个动作块执行前几步")
ap.add_argument("--max-dq", type=float, default=0.03, help="每控制步每关节最大变化（弧度）")
ap.add_argument("--open", type=float, default=-0.785)
ap.add_argument("--closed", type=float, default=0.0)
ap.add_argument("--max-requests", type=int, default=600, help="推理请求上限，到了就发 episode_done")
ap.add_argument("--prompt", default="", help="覆盖任务指令（缺省用 Genie Sim 发来的指令）")
a = ap.parse_args()
WORK = Path(a.work)
WORK.mkdir(parents=True, exist_ok=True)
LOG = WORK / "pi05_log.jsonl"
DROP = 2          # G2 每臂去掉的关节下标


def log(**kw):
    kw["wall"] = round(time.time(), 3)
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(json.dumps(kw, ensure_ascii=False, default=str) + "\n")
    print("[pi05]", json.dumps(kw, ensure_ascii=False, default=str)[:240], flush=True)


def jpeg_to_chw(img, size=224):
    im = Image.open(io.BytesIO(img["image_data"])).convert("RGB")
    # 等比缩放后补黑边到 size×size（openpi 训练时的做法）
    w, h = im.size
    s = size / max(w, h)
    im = im.resize((max(1, round(w * s)), max(1, round(h * s))), Image.BILINEAR)
    canvas = Image.new("RGB", (size, size))
    canvas.paste(im, ((size - im.size[0]) // 2, (size - im.size[1]) // 2))
    return np.transpose(np.asarray(canvas, dtype=np.uint8), (2, 0, 1))


def g2_to_aloha(arm14, grip2):
    """G2：arm14 = 左 7 + 右 7，grip2 = [左, 右] 关节值 → ALOHA 14 维状态。"""
    out = []
    for k, side in enumerate((arm14[:7], arm14[7:])):
        six = [v for i, v in enumerate(side) if i != DROP]
        g = (grip2[k] - a.closed) / (a.open - a.closed)
        out += six + [float(np.clip(g, 0.0, 1.0))]
    return np.array(out, dtype=np.float32)


def aloha_to_g2(act14, cur_arm14):
    """ALOHA 14 维动作 → G2 左右各 7 关节 + 夹爪关节值。"""
    arms, grips = [], []
    for k in range(2):
        seg = act14[k * 7:(k + 1) * 7]
        six, g = list(seg[:6]), float(seg[6])
        full = list(six[:DROP]) + [float(cur_arm14[k * 7 + DROP])] + list(six[DROP:])
        arms.append(full)
        grips.append(a.closed + float(np.clip(g, 0.0, 1.0)) * (a.open - a.closed))
    return arms, grips


class Bridge:
    def __init__(self):
        self.client = None
        self.n = 0
        self.t0 = time.time()
        if not a.mock:
            from openpi_client import websocket_client_policy
            self.client = websocket_client_policy.WebsocketClientPolicy(host=a.pi_host, port=a.pi_port)
            log(event="pi_connected", meta=self.client.get_server_metadata())

    def step(self, req):
        p = req.get("params", {})
        st = p.get("states", {})
        arm = np.array(st.get("arm_joint_states") or [], dtype=float)
        grip = np.array(st.get("gripper_states") or [a.open, a.open], dtype=float).ravel()
        if grip.size > 2:                      # 有的夹爪每只手报多个关节，取第一个
            grip = np.array([grip[0], grip[grip.size // 2]])
        self.n += 1
        if arm.size != 14:
            log(event="bad_state", arm_len=int(arm.size))
            return {"episode_done": True}
        imgs = p.get("images") or {}
        cams = {"cam_high": "head", "cam_left_wrist": "hand_left", "cam_right_wrist": "hand_right"}
        obs_imgs = {k: jpeg_to_chw(imgs[v]) for k, v in cams.items() if isinstance(imgs.get(v), dict)}
        state = g2_to_aloha(arm, grip)
        prompt = a.prompt or p.get("prompt") or ""
        t = time.time()
        if a.mock:
            acts = np.tile(state, (50, 1))
            ph = self.n * 0.3
            acts[:, 0] += 0.05 * np.sin(ph)                   # 左臂第 1 关节小幅摆动
            acts[:, 7] -= 0.05 * np.sin(ph)
            infer_s, server_ms = 0.0, None
        else:
            out = self.client.infer({"images": obs_imgs, "state": state, "prompt": prompt})
            acts = np.asarray(out["actions"], dtype=float)
            infer_s = time.time() - t
            server_ms = (out.get("server_timing") or {}).get("infer_ms")
        # 执行前 exec 步，相对上一步累计限幅
        prev_arms = [arm[:7].copy(), arm[7:].copy()]
        L, Rr, Lg, Rg = [], [], [], []
        raw_dmax = 0.0
        for row in acts[: a.exec]:
            arms, grips = aloha_to_g2(row[:14], arm)
            for k in range(2):
                tgt = np.array(arms[k])
                raw_dmax = max(raw_dmax, float(np.max(np.abs(tgt - prev_arms[k]))))
                prev_arms[k] = prev_arms[k] + np.clip(tgt - prev_arms[k], -a.max_dq, a.max_dq)
            L.append(prev_arms[0].tolist()); Rr.append(prev_arms[1].tolist())
            Lg.append([grips[0]]); Rg.append([grips[1]])
        rec = dict(event="infer", n=self.n, prompt=prompt[:80], cams=sorted(obs_imgs), state=np.round(state, 3).tolist(),
                   act_shape=list(acts.shape), act0=np.round(acts[0, :14], 3).tolist(), raw_step_max=round(raw_dmax, 3),
                   infer_s=round(infer_s, 3), server_ms=server_ms)
        if self.n <= 3 or self.n % 10 == 0:
            log(**rec)
        else:
            with open(LOG, "a", encoding="utf-8") as f:
                f.write(json.dumps(rec, default=str) + "\n")
        res = {"left_arm": {"values": L, "kind": "JOINT_ABS"}, "right_arm": {"values": Rr, "kind": "JOINT_ABS"},
               "left_effector": Lg, "right_effector": Rg}
        if self.n >= a.max_requests:
            res["episode_done"] = True
            log(event="max_requests")
        return res


def handle(ws):
    log(event="connect", mock=a.mock)
    b = Bridge()
    try:
        for msg in ws:
            ws.send(msgpack.packb({"result": b.step(msgpack.unpackb(msg, raw=False))}))
    except Exception as e:
        log(event="connection_closed", error=f"{type(e).__name__}: {e}", requests=b.n)


with serve(handle, "0.0.0.0", a.port, max_size=None) as server:
    print(f"[pi05] listening on {a.port}，{'mock' if a.mock else f'π0.5 @ {a.pi_host}:{a.pi_port}'}", flush=True)
    server.serve_forever()
