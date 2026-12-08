#!/usr/bin/env python3
"""本机代理：把 Gemini API 形式的 generateContent 请求转到 Vertex AI（用工作站的 gcloud ADC 登录，不要 API key）。

为什么要它：Agent2Act 自带 Gemini 规划器（planner.type=gemini），发的是 generativelanguage.googleapis.com 的
generateContent 请求、用 x-goog-api-key；我们只有 gcloud 的 application_default_credentials.json（authorized_user，
refresh_token）。这个代理把同样的请求体转发到
  https://aiplatform.googleapis.com/v1/projects/<quota_project_id>/locations/global/publishers/google/models/<模型>:generateContent
带 Bearer 令牌（refresh_token 换 access_token，过期前自动续）和 x-goog-user-project。请求体格式两边相同（contents、
systemInstruction、generationConfig.thinkingConfig.thinkingLevel 等）。

两种用法：
- 工作站上用 ADC（--adc，缺省）：长期凭证 refresh_token 只在工作站。
- P110 上用短期访问令牌（--token-file + --project）：tools/p110/push_vertex_token.sh 在 Mac 上每 45 分钟让工作站
  换一个 1 小时有效的 access_token 推到 P110（refresh_token 不离开工作站）。11-26 实测经 Mac 隧道转 5 MB 请求
  300 s 都传不完，所以代理放在 P110 上直连 Vertex。只监听 127.0.0.1。
每个请求记一行到 --log（用时、token 用量、是否出错），汇总 / 报告的“含推理”口径用（字段和 claude_messages_bridge 的日志对齐）。
慢请求补发（2026-11-30）：首发 --hedge-after 秒没回就补发一份同样的请求，先成功的那份回给 Agent2Act；出错的那路立即重发；
整个请求在 --timeout（280 s，短于 Agent2Act 的 300 s）内结束。日志多三个字段：attempts（发了几路）、hedged、winner（第几路先回）。

  python3 tools/vertex_gemini_proxy.py --port 19800 --log out/gemini_proxy/bridge_calls.jsonl
Agent2Act 配置：planner.type=gemini、model=gemini-4-argon、endpoint=http://127.0.0.1:19800/v1beta/models/gemini-4-argon:generateContent、
api_key_env=null。
"""
import argparse
import json
import queue
import re
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=19800)
ap.add_argument("--adc", default="~/.config/gcloud/application_default_credentials.json")
ap.add_argument("--token-file", default="", help="短期 access_token 文件（每次请求重读）；给了就不用 ADC")
ap.add_argument("--project", default="", help="配 --token-file 用：Vertex 项目（ADC 里的 quota_project_id）")
ap.add_argument("--location", default="global")
ap.add_argument("--api-key-file", default="", help="API 密钥文件（绑定服务账号的授权密钥，每次请求重读）；默认 <令牌文件所在目录>/api_key，存在就优先用")
ap.add_argument("--log", default="")
ap.add_argument("--timeout", type=float, default=280,
                help="整个请求的截止（秒，含补发）。要短于 Agent2Act planner.timeout_s（300）：原来 600 s 时 Agent2Act "
                     "超时放弃、重发了，这边那一路还在等 Vertex，白占并发和配额")
ap.add_argument("--hedge-after", type=float, default=120,
                help="首发请求这么久还没回就补发一份同样的请求，谁先成功用谁（0 = 不补发）。11-26/27 的 1964 次成功调用"
                     "有 7.5%% 超过 120 s；130 次失败（Vertex 断开连接 / 读超时）都在等了 13–600 s 之后才报错")
ap.add_argument("--max-attempts", type=int, default=3, help="一次请求最多发几路（首发 + 补发 + 出错重发）")
ap.add_argument("--no-hedge-efforts", default="high",
                help="这些推理档（逗号分隔，thinkingLevel 小写）不补发。12-07 n27：high 档 962 次请求补发了 524 次，"
                     "补发那路先回只有 24 次（4.6%%），等于白白多一倍请求；low 档补发 20 次赢 10 次，照常补发。空串 = 都补发")
a = ap.parse_args()
if a.port in (8999, 18998, 18999):
    raise SystemExit(f"端口 {a.port} 不能用")
TOKEN_FILE = Path(a.token_file).expanduser() if a.token_file else None
if TOKEN_FILE:
    ADC, PROJECT = {}, a.project or (Path(str(TOKEN_FILE) + ".project").read_text().strip() if Path(str(TOKEN_FILE) + ".project").exists() else "")
else:
    ADC = json.loads(Path(a.adc).expanduser().read_text())
    PROJECT = ADC.get("quota_project_id") or ""
if not PROJECT:
    raise SystemExit("没有 Vertex 项目（ADC 的 quota_project_id，或 --project / <token-file>.project）")
HOST = "aiplatform.googleapis.com" if a.location == "global" else f"{a.location}-aiplatform.googleapis.com"
LOCK = threading.Lock()
TOK = {"token": "", "exp": 0.0}


def log(**kw):
    if a.log:
        with LOCK, open(a.log, "a", encoding="utf-8") as f:
            f.write(json.dumps({**kw, "wall": round(time.time(), 2)}, ensure_ascii=False) + "\n")


API_KEY_FILE = Path(a.api_key_file).expanduser() if a.api_key_file else (TOKEN_FILE.parent / "api_key" if TOKEN_FILE else None)


def access_token():
    # 有 API 密钥文件（绑定服务账号的授权密钥）就优先用它：不过期，不受账号“定期重新登录”策略影响（12-07）。
    # 令牌文件照旧留给还在用老代码的代理，两种并存。
    if API_KEY_FILE and API_KEY_FILE.exists():
        k = API_KEY_FILE.read_text().strip()
        if k:
            return "key:" + k
    if TOKEN_FILE:
        return TOKEN_FILE.read_text().strip()
    with LOCK:
        if TOK["token"] and time.time() < TOK["exp"] - 120:
            return TOK["token"]
        data = urllib.parse.urlencode({"client_id": ADC["client_id"], "client_secret": ADC["client_secret"],
                                       "refresh_token": ADC["refresh_token"], "grant_type": "refresh_token"}).encode()
        r = json.loads(urllib.request.urlopen("https://oauth2.googleapis.com/token", data=data, timeout=60).read())
        TOK["token"], TOK["exp"] = r["access_token"], time.time() + float(r.get("expires_in", 3600))
        return TOK["token"]


RETRYABLE = (429, 500, 502, 503, 504)


def _attempt(url, body, deadline):
    """发一路请求，返回 (状态码, 响应体)。网络错误包成 502。"""
    for auth_try in range(2):
        try:
            tok = access_token()
            # API 密钥（绑定服务账号的授权密钥，AQ.… / AIza…，12-07）走 x-goog-api-key；否则是 OAuth 访问令牌
            hdr = {"x-goog-api-key": tok[4:]} if tok.startswith("key:") else {"authorization": f"Bearer {tok}", "x-goog-user-project": PROJECT}
            rq = urllib.request.Request(url, data=body, method="POST", headers={"content-type": "application/json", **hdr})
            return 200, urllib.request.urlopen(rq, timeout=max(5.0, deadline - time.time())).read()
        except urllib.error.HTTPError as e:
            if e.code == 401 and auth_try == 0:
                with LOCK:
                    TOK["token"] = ""
                continue
            return e.code, e.read()
        except Exception as e:
            return 502, json.dumps({"error": {"code": 502, "message": f"{type(e).__name__}: {e}"[:300]}}).encode()
    return 502, b'{"error": {"code": 502, "message": "unreachable"}}'


NO_HEDGE = {e.strip().lower() for e in a.no_hedge_efforts.split(",") if e.strip()}


def forward(url, body, hedge_after=None):
    """首发一路；--hedge-after 秒没回再补发一路同样的请求；某一路网络出错 / 5xx / 429 且离截止还早就再发一路。
    谁先成功用谁，剩下的在后台自己结束（截止时间相同，不会拖过 --timeout）。返回 (状态码, 响应体, 日志字段)。"""
    q = queue.Queue()
    start = time.time()
    deadline = start + a.timeout
    st = {"launched": 0, "pending": 0, "hedged": False}

    def launch():
        st["launched"] += 1
        st["pending"] += 1
        k = st["launched"]
        threading.Thread(target=lambda: q.put((k, *_attempt(url, body, deadline))), daemon=True).start()

    def meta(winner=None):
        return {"attempts": st["launched"], "hedged": st["hedged"], "winner": winner}

    launch()
    last = (504, json.dumps({"error": {"code": 504, "message": f"代理截止 {a.timeout:g} s 内没有拿到回复"}}).encode())
    while True:
        now = time.time()
        if now >= deadline:
            return last[0], last[1], meta()
        wait = deadline - now
        ha = a.hedge_after if hedge_after is None else hedge_after
        can_hedge = ha > 0 and not st["hedged"] and st["launched"] < a.max_attempts
        if can_hedge:
            wait = min(wait, start + ha - now)
        try:
            k, code, raw = q.get(timeout=max(0.05, wait))
        except queue.Empty:
            if can_hedge and time.time() >= start + ha:
                st["hedged"] = True
                launch()
            continue
        st["pending"] -= 1
        if code == 200:
            return code, raw, meta(k)
        last = (code, raw)
        if code in RETRYABLE and st["launched"] < a.max_attempts and deadline - time.time() > 20:
            launch()
            continue
        if code in RETRYABLE and st["pending"]:
            continue          # 另一路还在等，别急着报错
        return code, raw, meta()


class H(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def _send(self, code, raw):
        self.send_response(code)
        self.send_header("content-type", "application/json")
        self.send_header("content-length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_POST(self):
        m = re.search(r"models/([^/:]+):(generateContent|countTokens)", self.path)
        if not m:
            return self._send(404, json.dumps({"error": {"code": 404, "message": self.path}}).encode())
        model, op = urllib.parse.unquote(m.group(1)), m.group(2)
        body = self.rfile.read(int(self.headers.get("content-length", 0)) or 0)
        rid = uuid.uuid4().hex[:12]
        try:
            req = json.loads(body or b"{}")
        except json.JSONDecodeError:
            req = {}
        n_img = sum(1 for c in req.get("contents") or [] for p in c.get("parts") or [] if "inlineData" in p or "inline_data" in p)
        effort = ((req.get("generationConfig") or {}).get("thinkingConfig") or {}).get("thinkingLevel")
        url = f"https://{HOST}/v1/projects/{PROJECT}/locations/{a.location}/publishers/google/models/{urllib.parse.quote(model)}:{op}"
        t = time.time()
        code, raw, meta = forward(url, body, hedge_after=0 if (effort or "").lower() in NO_HEDGE else None)
        dt = round(time.time() - t, 1)
        usage = {}
        if code == 200:
            try:
                usage = json.loads(raw).get("usageMetadata") or {}
            except Exception:
                pass
        log(id=rid, provider="vertex", model=model, op=op, images=n_img, effort=(effort or "").lower() or None, secs=dt,
            is_error=code != 200, http_status=code, error=None if code == 200 else raw[:300].decode("utf-8", "replace"),
            in_tokens=usage.get("promptTokenCount"), out_tokens=usage.get("candidatesTokenCount"),
            thought_tokens=usage.get("thoughtsTokenCount"), turns=1, **meta)
        return self._send(code, raw)


if __name__ == "__main__":
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), H)
    print(f"[vertex-proxy] 127.0.0.1:{a.port} → {HOST} 项目 {PROJECT[:4]}…，location {a.location}", flush=True)
    srv.serve_forever()
