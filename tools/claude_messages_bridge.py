#!/usr/bin/env python3
"""本机桥：把 Anthropic Messages API 请求转成 Claude Code 无界面调用（claude -p），用 Claude Code 的登录令牌跑 Opus。

为什么要它：genie_sim 自带的 Agent2Act 用 Anthropic 规划器直接发 HTTP 请求（要 API 密钥 sk-ant-api…）；工作站上只有
Claude Code 的登录令牌（~/.config/robodojo/claude-experiment.token，sk-ant-oat…），和我们的 agent_server、RAX 一样只能经
Claude Code 命令行用。这个桥让 Agent2Act 原样不改：规划器的 endpoint 指到 http://127.0.0.1:<端口>/v1/messages 即可。

每个请求：
- system → --system-prompt-file（替换 Claude Code 的缺省系统提示，尽量贴近直接调 API 的语义）；
- messages 里的文字照抄；图片两种送法（--images）：
  read（缺省，旧行为）存成文件、提示里列出路径，让模型用 Read 逐张看（--allowedTools Read，每张图多一轮，约 7 轮）；
  inline 原样放进一条用户消息（--input-format stream-json，不给工具，一轮完成）。11-26 回放 4 个真实决策点：
  每次 $0.30 → $0.20、64 s → 42 s，动作基本一致（见 docs/kosmo_tasks/a2a_g2_eval_log.md）；
- 不支持工具调用（Agent2Act 的深度像素查询）：请求里带 tools 直接回 400，配置里要关掉深度查询、改成把深度图当图片发；
- 每次独立会话（不 --resume），和 API 一样无记忆，历史由 Agent2Act 自己拼进请求；
- 回复包成 Messages 格式 {type: message, content: [{type: text}], stop_reason: end_turn, usage}；
  另记一行到 --log（用时、花费、轮数），落地运营指标的“含推理”口径用。
只监听 127.0.0.1。端口别用 8999（禁用）、18998（另一个窗口）、18999（我们的仿真推理端口）。

  .venv_agent/bin/python tools/claude_messages_bridge.py --port 18996 --work out/agent2act_bridge/<回合> --log <...>.jsonl
  P110 上 G2m 用内联版：端口 18995、--images inline（p110_a2a_batch.sh 按 A2A 配置里的 endpoint 端口自动起）
"""
import argparse
import base64
import json
import os
import subprocess
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=18996)
ap.add_argument("--work", required=True, help="存图片、系统提示文件、Claude Code 配置目录")
ap.add_argument("--log", default="", help="每个请求一行 JSON（用时、花费、轮数、是否出错）")
ap.add_argument("--token-file", default="~/.config/robodojo/claude-experiment.token")
ap.add_argument("--effort", default="", help="claude --effort；缺省用请求里的 output_config.effort")
ap.add_argument("--timeout", type=float, default=290,
                help="claude -p 的上限（秒）。要短于 Agent2Act planner.timeout_s（300）：原来 600 时 Agent2Act 放弃重发后，"
                     "旧的 claude -p 还在跑，白占额度和并发（2026-11-30）")
ap.add_argument("--images", choices=["read", "inline"], default="read",
                help="read：图片存文件让模型用 Read 看（旧）；inline：图片直接放进消息，一轮完成，省额度")
a = ap.parse_args()
if a.port in (8999, 18998):
    raise SystemExit(f"端口 {a.port} 不能用")
WORK = Path(a.work).resolve()
WORK.mkdir(parents=True, exist_ok=True)
ENV = {k: v for k, v in os.environ.items() if not k.startswith(("ANTHROPIC_", "CLAUDE_"))}
ENV.update(CLAUDE_CODE_OAUTH_TOKEN=Path(a.token_file).expanduser().read_text().strip(),
           CLAUDE_CONFIG_DIR=str(WORK / "claude_home"), PATH=os.path.expanduser("~/.local/bin") + ":" + ENV.get("PATH", ""))
(WORK / "claude_home").mkdir(exist_ok=True)
LOCK = threading.Lock()
N = [0]
# 请求目录名带本次启动的标记：计数器每次启动从 0 开始，同一个 --work 下重启桥时 reqNNNNN 会和上一次的撞名，
# mkdir 抛 FileExistsError、连接被直接断开，调用方只看到 RemoteDisconnected（12-14：C 轨 174 题里 60 题这样丢了）
RUN_TAG = f"{time.strftime('%m%d%H%M%S')}_{os.getpid()}"


def log(**kw):
    if a.log:
        with LOCK, open(a.log, "a", encoding="utf-8") as f:
            f.write(json.dumps({**kw, "wall": round(time.time(), 2)}, ensure_ascii=False) + "\n")


def _text_of(system):
    if isinstance(system, str):
        return system
    return "\n".join(p.get("text", "") for p in system or [] if isinstance(p, dict))


def build(body):
    """Messages 请求 → (系统提示, 用户提示, 图片文件列表)。"""
    if body.get("tools") and (body.get("tool_choice") or {}).get("type") != "none":
        raise ValueError("桥不支持工具调用：Agent2Act 配置里关掉 enable_raw_depth_query / enable_depth_measurement，改 send_raw_depth_image: true")
    with LOCK:
        N[0] += 1
        k = N[0]
    d = WORK / f"req{RUN_TAG}_{k:05d}"
    d.mkdir()
    parts, imgs = [], []
    for m in body.get("messages") or []:
        role = m.get("role")
        content = m.get("content")
        if isinstance(content, str):
            content = [{"type": "text", "text": content}]
        if role != "user":
            parts.append(f"[之前你的回复]\n" + "".join(c.get("text", "") for c in content if c.get("type") == "text"))
            continue
        for c in content:
            if c.get("type") == "text":
                parts.append(c["text"])
            elif c.get("type") == "image":
                src = c.get("source") or {}
                ext = {"image/png": "png", "image/jpeg": "jpg", "image/webp": "webp"}.get(src.get("media_type"), "png")
                f = d / f"image{len(imgs) + 1:02d}.{ext}"
                f.write_bytes(base64.b64decode(src.get("data", "")))
                imgs.append(f)
                parts.append(f"[图片 {len(imgs)}：{f}]")
            elif c.get("type") == "tool_result":
                raise ValueError("桥不支持工具调用（收到 tool_result）")
    head = ""
    if imgs:
        head = ("这次请求附带的图片已存成文件，按顺序在下文用 [图片 n：路径] 标出位置。先用 Read 工具逐个查看全部图片"
                "（每张都要看，不要跳过），再按要求作答。最终回复只输出要求的内容，不要描述你读了哪些文件。\n\n")
    return _text_of(body.get("system")), head + "\n\n".join(parts), imgs, d


def build_inline(body):
    """Messages 请求 → (系统提示, stream-json 的一条用户消息, 图片数, 目录)：图片原样内联，助手历史转成文字。"""
    if body.get("tools") and (body.get("tool_choice") or {}).get("type") != "none":
        raise ValueError("桥不支持工具调用：Agent2Act 配置里关掉 enable_raw_depth_query / enable_depth_measurement，改 send_raw_depth_image: true")
    with LOCK:
        N[0] += 1
        k = N[0]
    d = WORK / f"req{RUN_TAG}_{k:05d}"
    d.mkdir()
    blocks, n_img = [], 0
    for m in body.get("messages") or []:
        content = m.get("content")
        if isinstance(content, str):
            content = [{"type": "text", "text": content}]
        if m.get("role") != "user":
            blocks.append({"type": "text", "text": "[之前你的回复]\n" + "".join(c.get("text", "") for c in content if c.get("type") == "text")})
            continue
        for c in content:
            if c.get("type") == "text":
                blocks.append({"type": "text", "text": c["text"]})
            elif c.get("type") == "image":
                blocks.append({"type": "image", "source": c.get("source") or {}})
                n_img += 1
            elif c.get("type") == "tool_result":
                raise ValueError("桥不支持工具调用（收到 tool_result）")
    msg = json.dumps({"type": "user", "message": {"role": "user", "content": blocks}}, ensure_ascii=False)
    return _text_of(body.get("system")), msg, n_img, d


def parse_stream(out):
    """stream-json 输出里最后一个 result 事件（字段和 --output-format json 的结果相同）。"""
    res = None
    for line in out.splitlines():
        try:
            e = json.loads(line)
        except json.JSONDecodeError:
            continue
        if e.get("type") == "result":
            res = e
    if res is None:
        raise json.JSONDecodeError("没有 result 事件", out[-200:], 0)
    return res


class H(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def _send(self, code, obj):
        b = json.dumps(obj, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("content-type", "application/json")
        self.send_header("content-length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_POST(self):
        if not self.path.rstrip("/").endswith("/v1/messages"):
            return self._send(404, {"type": "error", "error": {"type": "not_found", "message": self.path}})
        body = json.loads(self.rfile.read(int(self.headers.get("content-length", 0))) or b"{}")
        rid = uuid.uuid4().hex[:12]
        inline = a.images == "inline"
        try:
            if inline:
                system, stdin_msg, n_img, d = build_inline(body)
            else:
                system, prompt, imgs, d = build(body)
                n_img, stdin_msg = len(imgs), None
        except ValueError as e:
            log(id=rid, error=str(e))
            return self._send(400, {"type": "error", "error": {"type": "invalid_request_error", "message": str(e)}})
        except OSError as e:            # 建请求目录 / 写图片失败：回 500，别让连接无响应地断掉
            log(id=rid, error=f"{type(e).__name__}: {e}")
            return self._send(500, {"type": "error", "error": {"type": "api_error", "message": f"bridge: {type(e).__name__}: {e}"[:300]}})
        (d / "system.txt").write_text(system, encoding="utf-8")
        effort = a.effort or (body.get("output_config") or {}).get("effort")
        model = body.get("model") or "claude-opus-5-5"
        if inline:
            cmd = ["claude", "-p", "--input-format", "stream-json", "--output-format", "stream-json", "--verbose",
                   "--model", model, "--system-prompt-file", str(d / "system.txt"), "--tools", "", "--permission-mode", "dontAsk"]
        else:
            cmd = ["claude", "-p", prompt, "--model", model, "--output-format", "json",
                   "--system-prompt-file", str(d / "system.txt"), "--allowedTools", "Read", "--permission-mode", "dontAsk"]
        if effort:
            cmd += ["--effort", effort]
        t = time.time()
        try:
            p = subprocess.run(cmd, cwd=d, env=ENV, capture_output=True, text=True, timeout=a.timeout,
                               input=(stdin_msg + "\n") if inline else None)
            r = parse_stream(p.stdout) if inline else json.loads(p.stdout)
        except subprocess.TimeoutExpired:
            log(id=rid, error="timeout", secs=round(time.time() - t, 1))
            return self._send(504, {"type": "error", "error": {"type": "timeout_error", "message": "claude -p 超时"}})
        except json.JSONDecodeError:
            log(id=rid, error=f"claude 输出不是 JSON（退出码 {p.returncode}）", stderr=p.stderr[-400:], secs=round(time.time() - t, 1))
            return self._send(502, {"type": "error", "error": {"type": "api_error", "message": "claude -p 输出不是 JSON"}})
        dt = round(time.time() - t, 1)
        u = r.get("usage") or {}
        log(id=rid, req=d.name, images=n_img, image_mode=a.images, secs=dt, cost_usd=r.get("total_cost_usd"), turns=r.get("num_turns"),
            is_error=r.get("is_error"), model=body.get("model"), effort=effort,
            in_tokens=u.get("input_tokens"), out_tokens=u.get("output_tokens"))
        if r.get("is_error") or not (r.get("result") or "").strip():
            return self._send(502, {"type": "error", "error": {"type": "api_error", "message": (r.get("result") or "空回复")[:500]}})
        (d / "reply.txt").write_text(r["result"], encoding="utf-8")
        return self._send(200, {
            "id": f"msg_bridge_{rid}", "type": "message", "role": "assistant", "model": body.get("model"),
            "content": [{"type": "text", "text": r["result"]}], "stop_reason": "end_turn", "stop_sequence": None,
            "usage": {"input_tokens": u.get("input_tokens") or 0, "output_tokens": u.get("output_tokens") or 0},
        })


if __name__ == "__main__":
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), H)
    print(f"[bridge] listening on 127.0.0.1:{a.port}，工作目录 {WORK}", flush=True)
    srv.serve_forever()
