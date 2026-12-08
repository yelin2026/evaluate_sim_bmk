#!/usr/bin/env python3
"""测速 A/B 用的“模型回放”代理：Gemini generateContent 接口，按任务指令把一轮旧评测里录下的模型回复按顺序原样回给
Agent2Act（不调真模型、零等待）。两组配置看到的决策完全一样，墙钟差只来自仿真 / 技能 / 基础设施改动。

  python3 tools/llm_replay_proxy.py --port 19861 --episodes <回合目录>[,<回合目录>…] [--delay-s 0] [--log calls.jsonl]
回合目录 = 旧批次 $SIM/bmk/out/<run>/<task>（读 agent2act.jsonl 定顺序，agent2act.trace/ 里的 *-llm-tool-round-response.json 是
原始 HTTP 回复）。同一条指令只能对应一个回合（按指令文本认回合）。录的回复用完后回一条 status=abandon 的决策让回合结束。
POST /reset 清计数（下一轮重放从头开始）。
"""
import argparse
import glob
import json
import os
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, required=True)
ap.add_argument("--episodes", required=True, help="逗号分隔的旧回合目录")
ap.add_argument("--delay-s", type=float, default=0.0, help="每次回复前等这么久（模拟模型延迟；缺省 0）")
ap.add_argument("--log", default="")
a = ap.parse_args()


def _ts(s):
    return datetime.fromisoformat(s).timestamp()


def load_episode(w):
    t0 = float(open(f"{w}/start_epoch").read())
    t1 = float(open(f"{w}/end_epoch").read())
    order = []                       # inference_id，按第一次成功的模型调用时间
    for line in open(f"{w}/agent2act.jsonl"):
        try:
            d = json.loads(line)
        except Exception:
            continue
        if d.get("message") != "llm_http_finished" or d.get("http_status") != 200:
            continue
        t = _ts(d["timestamp"])
        if t0 - 5 <= t <= t1 and d.get("inference_id") not in order:
            order.append(d["inference_id"])
    bodies, instr = [], None
    for iid in order:
        dirs = glob.glob(f"{w}/agent2act.trace/*/{iid}")
        if not dirs:
            continue
        d = dirs[0]
        if instr is None:
            for rq in sorted(glob.glob(f"{d}/*-llm-request.json")):
                req = json.load(open(rq))
                instr = json.loads(req["contents"][0]["parts"][0]["text"])["instruction"]
                break
        for f in sorted(glob.glob(f"{d}/*-llm-tool-round-response.json")):
            bodies.append(json.load(open(f))["body"])
    return instr, bodies


def abandon_body(last):
    text = json.loads(last["candidates"][0]["content"]["parts"][0]["text"])
    dec = {"mode": "motion", "instruction": "stop (replay exhausted)", "reason": "replay exhausted",
           "motion": {"frame": "base_link", "waypoints": []}, "success_condition": "", "status": "abandon"}
    if "diagnostics" in text:
        dec["diagnostics"] = text["diagnostics"]
    out = json.loads(json.dumps(last))
    out["candidates"][0]["content"]["parts"] = [{"text": json.dumps(dec)}]
    return out


EPI = {}
for w in a.episodes.split(","):
    w = w.strip().rstrip("/")
    if not w:
        continue
    ins, bodies = load_episode(w)
    if not ins or not bodies:
        raise SystemExit(f"{w}: 没读到指令或回复")
    if ins in EPI:
        raise SystemExit(f"指令重复：{ins!r}（{EPI[ins]['src']} 和 {w}）")
    EPI[ins] = {"src": w, "bodies": bodies, "n": 0}
    print(f"[replay] {os.path.basename(w)}: {len(bodies)} 条回复  指令 {ins[:60]!r}", flush=True)
LOCK = threading.Lock()


def log(**kw):
    if a.log:
        with LOCK, open(a.log, "a") as f:
            f.write(json.dumps({**kw, "wall": round(time.time(), 2)}, ensure_ascii=False) + "\n")


class H(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def _send(self, code, obj):
        raw = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("content-type", "application/json")
        self.send_header("content-length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_POST(self):
        body = self.rfile.read(int(self.headers.get("content-length", 0)) or 0)
        if self.path.startswith("/reset"):
            with LOCK:
                for e in EPI.values():
                    e["n"] = 0
            return self._send(200, {"ok": True})
        try:
            req = json.loads(body)
            ins = json.loads(req["contents"][0]["parts"][0]["text"])["instruction"]
        except Exception as e:
            return self._send(400, {"error": {"code": 400, "message": f"看不懂请求：{e}"}})
        e = EPI.get(ins)
        if e is None:
            log(event="unknown", instruction=ins[:80])
            return self._send(404, {"error": {"code": 404, "message": "没有这条指令的录音"}})
        with LOCK:
            k = e["n"]
            e["n"] += 1
        if a.delay_s > 0:
            time.sleep(a.delay_s)
        if k < len(e["bodies"]):
            log(event="replay", src=os.path.basename(e["src"]), k=k, n=len(e["bodies"]), bytes=len(body))
            return self._send(200, e["bodies"][k])
        log(event="exhausted", src=os.path.basename(e["src"]), k=k, bytes=len(body))
        return self._send(200, abandon_body(e["bodies"][-1]))


if __name__ == "__main__":
    ThreadingHTTPServer(("127.0.0.1", a.port), H).serve_forever()
