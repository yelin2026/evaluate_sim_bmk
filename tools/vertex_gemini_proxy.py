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

  python3 tools/vertex_gemini_proxy.py --port 19800 --log out/gemini_proxy/bridge_calls.jsonl
Agent2Act 配置：planner.type=gemini、model=gemini-4-argon、endpoint=http://127.0.0.1:19800/v1beta/models/gemini-4-argon:generateContent、
api_key_env=null。
"""
import argparse
import json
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
ap.add_argument("--log", default="")
ap.add_argument("--timeout", type=float, default=600)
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


def access_token():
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
        for attempt in range(2):
            try:
                rq = urllib.request.Request(url, data=body, method="POST", headers={
                    "content-type": "application/json", "authorization": f"Bearer {access_token()}",
                    "x-goog-user-project": PROJECT})
                raw = urllib.request.urlopen(rq, timeout=a.timeout).read()
                code = 200
                break
            except urllib.error.HTTPError as e:
                raw, code = e.read(), e.code
                if code == 401 and attempt == 0:
                    with LOCK:
                        TOK["token"] = ""
                    continue
                break
            except Exception as e:     # 网络错误：回 502，Agent2Act 自己重试
                raw, code = json.dumps({"error": {"code": 502, "message": f"{type(e).__name__}: {e}"[:300]}}).encode(), 502
                break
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
            thought_tokens=usage.get("thoughtsTokenCount"), turns=1)
        return self._send(code, raw)


if __name__ == "__main__":
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), H)
    print(f"[vertex-proxy] 127.0.0.1:{a.port} → {HOST} 项目 {PROJECT[:4]}…，location {a.location}", flush=True)
    srv.serve_forever()
