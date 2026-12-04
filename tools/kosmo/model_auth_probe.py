"""探测被测模型的接口能不能用（鉴权是否有效），批处理在回合因 401 / 403 失败后用它判断能不能继续取回合（12-04）。

  python3 tools/kosmo/model_auth_probe.py configs/agent2act/<配置>.json
退出码：0 = 能用（或这种规划器不用探测：脚本规划器、经本机桥的 Claude）；1 = 鉴权失败（401 / 403）；2 = 别的错误（网络、5xx）。

只发一个极小的请求（一句话、最多 8 个输出 token），不带图。目前探测 Gemini（planner.type = gemini，经本机 Vertex 代理或直连）。
"""
import json
import os
import sys
import urllib.error
import urllib.request


def main(cfg_path):
    cfg = json.load(open(cfg_path))
    pl = cfg.get("planner") or {}
    if pl.get("type") != "gemini" or not pl.get("endpoint"):
        print(f"planner.type={pl.get('type')}：不探测，按能用处理")
        return 0
    body = {"contents": [{"role": "user", "parts": [{"text": "ping"}]}],
            "generationConfig": {"maxOutputTokens": 8}}
    headers = {"content-type": "application/json"}
    key_env = pl.get("api_key_env")
    if key_env and os.environ.get(key_env):
        headers["x-goog-api-key"] = os.environ[key_env]
    req = urllib.request.Request(pl["endpoint"], data=json.dumps(body).encode(), headers=headers, method="POST")
    try:
        urllib.request.urlopen(req, timeout=60).read()
        print("模型接口能用")
        return 0
    except urllib.error.HTTPError as e:
        print(f"模型接口 HTTP {e.code}：{e.read()[:200]!r}")
        return 1 if e.code in (401, 403) else 2
    except Exception as e:      # noqa: BLE001
        print(f"模型接口连不上：{e!r}")
        return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
