#!/usr/bin/env python3
"""Local Gemini generateContent endpoint backed by Vertex AI (user decision 2026-11-26: experiments use Gemini on
Vertex AI instead of Claude Code tokens).

Agent2Act's `gemini` planner speaks the Gemini API REST protocol (POST .../models/<model>:generateContent with an
x-goog-api-key). Vertex AI takes the same request body but needs an OAuth bearer token and a project/location URL.
This proxy listens on 127.0.0.1, takes any POST whose path ends in /models/<model>:generateContent, and forwards it to

    https://aiplatform.googleapis.com/v1/projects/<project>/locations/<location>/publishers/google/models/<model>:generateContent

with a bearer token refreshed from the gcloud application-default credentials (authorized_user: refresh_token;
no google-auth needed). The credentials file is re-read whenever its mtime changes, so after
`gcloud auth application-default login` (e.g. an expired refresh token, 400 invalid_rapt) the proxy picks up the new
login on the next call without a restart. Status codes and bodies are passed through unchanged (429/5xx reach Agent2Act as they are,
so the G1 bridge pauses on them). One jsonl line per call: model, status, seconds, usage tokens, modelVersion.

    python3 tools/gemini_vertex_proxy.py --port 18990 [--log calls.jsonl] [--location global] [--project P]
    planner config: {"kind": "gemini", "model": "gemini-4-argon",
                     "endpoint": "http://127.0.0.1:18990/v1beta/models/gemini-4-argon:generateContent",
                     "api_key_env": null, ...}
"""
import argparse
import json
import os
import re
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=18990)
ap.add_argument("--host", default="127.0.0.1")
ap.add_argument("--adc", default=os.path.expanduser("~/.config/gcloud/application_default_credentials.json"))
ap.add_argument("--project", default=None, help="default: quota_project_id of the credentials file")
ap.add_argument("--location", default="global")
ap.add_argument("--timeout", type=float, default=600)
ap.add_argument("--allow-models", default="gemini-4-argon,gemini-4-hydrogen")
ap.add_argument("--log", default=None)
args = ap.parse_args()

ADC = json.load(open(args.adc))
_adc_mtime = [os.path.getmtime(args.adc)]
if ADC.get("type") != "authorized_user":
    raise SystemExit(f"credentials type {ADC.get('type')!r} not supported (need authorized_user)")
PROJECT = args.project or ADC["quota_project_id"]
HOST = "aiplatform.googleapis.com" if args.location == "global" else f"{args.location}-aiplatform.googleapis.com"
ALLOWED = {m for m in args.allow_models.split(",") if m}
PATH_RE = re.compile(r"/models/([A-Za-z0-9._-]+):generateContent$")
_tok = {"value": None, "exp": 0.0}
_lock = threading.Lock()
_log_lock = threading.Lock()
LOG = open(args.log, "a", encoding="utf-8") if args.log else None


def _reload_adc_if_changed():
    """Re-read the credentials file after a re-login; drop the cached access token so the new one is used."""
    try:
        mt = os.path.getmtime(args.adc)
        if mt == _adc_mtime[0]:
            return
        new = json.load(open(args.adc))
    except (OSError, ValueError):
        return      # mid-write or missing: keep the old credentials, try again next call
    if new.get("type") == "authorized_user":
        ADC.clear()
        ADC.update(new)
        _tok.update(value=None, exp=0.0)
        _adc_mtime[0] = mt
        log({"adc_reloaded": True, "adc_mtime": round(mt, 1)})


def token():
    with _lock:
        _reload_adc_if_changed()
        if _tok["value"] and time.time() < _tok["exp"] - 120:
            return _tok["value"]
        data = urllib.parse.urlencode({"grant_type": "refresh_token", "client_id": ADC["client_id"],
                                       "client_secret": ADC["client_secret"],
                                       "refresh_token": ADC["refresh_token"]}).encode()
        with urllib.request.urlopen("https://oauth2.googleapis.com/token", data=data, timeout=60) as r:
            d = json.load(r)
        _tok.update(value=d["access_token"], exp=time.time() + float(d.get("expires_in", 3600)))
        return _tok["value"]


def log(rec):
    line = json.dumps({"wall": round(time.time(), 3), **rec}, ensure_ascii=False)
    print(line, flush=True)
    if LOG:
        with _log_lock:
            LOG.write(line + "\n")
            LOG.flush()


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json"):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        try:
            self.wfile.write(body)
        except BrokenPipeError:
            pass

    def do_POST(self):
        t0 = time.time()
        body = self.rfile.read(int(self.headers.get("Content-Length") or 0))
        m = PATH_RE.search(urllib.parse.urlparse(self.path).path)
        if not m:
            return self._send(404, json.dumps({"error": {"code": 404, "message": f"no route {self.path}"}}).encode())
        model = m.group(1)
        if ALLOWED and model not in ALLOWED:
            return self._send(400, json.dumps({"error": {"code": 400, "message": f"model {model} not allowed"}}).encode())
        url = (f"https://{HOST}/v1/projects/{PROJECT}/locations/{args.location}/publishers/google/models/"
               f"{model}:generateContent")
        try:
            req = urllib.request.Request(url, data=body, method="POST", headers={
                "Authorization": f"Bearer {token()}", "Content-Type": "application/json",
                "x-goog-user-project": PROJECT})
            with urllib.request.urlopen(req, timeout=args.timeout) as r:
                code, out = r.status, r.read()
        except urllib.error.HTTPError as e:
            code, out = e.code, e.read()
        except Exception as e:      # network / token refresh failure -> 502, the caller retries
            code, out = 502, json.dumps({"error": {"code": 502, "message": f"proxy: {type(e).__name__}: {e}"}}).encode()
        rec = {"model": model, "status": code, "secs": round(time.time() - t0, 1), "req_bytes": len(body)}
        try:
            d = json.loads(out)
            if code == 200:
                u = d.get("usageMetadata") or {}
                c = (d.get("candidates") or [{}])[0]
                rec.update(model_version=d.get("modelVersion"), finish=c.get("finishReason"),
                           in_tokens=u.get("promptTokenCount"), out_tokens=u.get("candidatesTokenCount"),
                           thought_tokens=u.get("thoughtsTokenCount"), total_tokens=u.get("totalTokenCount"))
            else:
                rec["error"] = str((d.get("error") or {}).get("message", d))[:300]
        except Exception:
            rec["error"] = out[:300].decode("utf-8", "replace") if code != 200 else "non-json 200"
        log(rec)
        self._send(code, out)


if __name__ == "__main__":
    token()   # fail early if the credentials do not work
    log({"start": True, "port": args.port, "project": PROJECT, "location": args.location, "models": sorted(ALLOWED)})
    ThreadingHTTPServer((args.host, args.port), H).serve_forever()
