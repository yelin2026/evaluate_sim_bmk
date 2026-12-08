"""C 轨：把题库发给被测模型作答（每题一张图 + 一句问题，要求只回 JSON）。只用标准库。

  python3 -m bmk.offline_qa.run --bank out/tracks/qa_bank_v1 --model gemini [--split eval] [--out out/tracks/qa_runs] [--limit N]
<模型>：
  gemini   Vertex Gemini 4 Argon，经本机 Vertex 代理（GEMINI_ENDPOINT，缺省 http://127.0.0.1:19800/v1beta/models/gemini-4-argon:generateContent）
  opus     Opus 5.5，经内联本机桥（CLAUDE_ENDPOINT，缺省 http://127.0.0.1:18995/v1/messages，tools/claude_messages_bridge.py --images inline）
  或 --endpoint 直接给 URL + --api gemini|anthropic
--effort low|medium|high：Gemini 推理强度（generationConfig.thinkingConfig.thinkingLevel，与 A 轨 Agent2Act 配置的
reasoning_effort 同一映射；不给 = 模型缺省）。输出目录名带上它（gemini-high_…），同一题库可以并排比两档。
输出 <out>/<模型>_<题库版本>_<时间>/answers.jsonl（每题：原始回复、解析出的答案、耗时），之后 python3 -m bmk.offline_qa.score。
同一套问法对所有模型相同。
"""
import argparse
import base64
import json
import os
import re
import sys
import time
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

SYSTEM = ("You are the perception module of a mobile robot with two arms. You see one image from the robot's head camera. "
          "Answer the question about this image. Reply with a single JSON object only, no other text.")


def prompt(item):
    w, h = item["image_size"]
    if item["answer_format"] == "pixel":
        fmt = (f"The image is {w}x{h} pixels; u goes right from the left edge, v goes down from the top edge. "
               'Reply {"u": <number>, "v": <number>}.')
    else:
        fmt = "Reply {\"answer\": \"<one of: " + ", ".join(item["choices"]) + ">\"}."
    return f"{item['question']}\n{fmt}"


def call_gemini(endpoint, img_b64, text, timeout, effort=None):
    body = {"systemInstruction": {"parts": [{"text": SYSTEM}]},
            "contents": [{"role": "user", "parts": [{"inline_data": {"mime_type": "image/png", "data": img_b64}},
                                                    {"text": text}]}],
            "generationConfig": {"temperature": 0.0, "maxOutputTokens": 4096}}
    if effort:
        body["generationConfig"]["thinkingConfig"] = {"thinkingLevel": effort.upper()}
        body["generationConfig"]["maxOutputTokens"] = 16384        # 推理 token 也算在输出里，high 档 4096 会截断
    req = urllib.request.Request(endpoint, data=json.dumps(body).encode(), headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        d = json.loads(r.read())
    parts = (d.get("candidates") or [{}])[0].get("content", {}).get("parts") or []
    return "".join(p.get("text", "") for p in parts if not p.get("thought"))


def call_anthropic(endpoint, img_b64, text, timeout, model="claude-opus-5-5"):
    body = {"model": model, "max_tokens": 2048, "system": SYSTEM,
            "messages": [{"role": "user", "content": [
                {"type": "image", "source": {"type": "base64", "media_type": "image/png", "data": img_b64}},
                {"type": "text", "text": text}]}]}
    req = urllib.request.Request(endpoint, data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json", "anthropic-version": "2023-06-01"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        d = json.loads(r.read())
    return "".join(c.get("text", "") for c in d.get("content") or [] if c.get("type") == "text")


def parse(item, text):
    m = re.search(r"\{.*\}", text or "", re.S)
    if not m:
        return None
    try:
        d = json.loads(m.group(0))
    except ValueError:
        return None
    if item["answer_format"] == "pixel":
        try:
            return [float(d["u"]), float(d["v"])]
        except (KeyError, TypeError, ValueError):
            return None
    a = str(d.get("answer", "")).strip().lower()
    return a if a in [c.lower() for c in item["choices"]] else None


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--bank", required=True)
    ap.add_argument("--model", default="gemini")
    ap.add_argument("--endpoint")
    ap.add_argument("--api", choices=["gemini", "anthropic"])
    ap.add_argument("--split", default="eval")
    ap.add_argument("--out", default="out/tracks/qa_runs")
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--timeout", type=float, default=280)
    ap.add_argument("--effort", choices=["low", "medium", "high"], help="Gemini 推理强度（thinkingLevel）")
    a = ap.parse_args(argv)
    api = a.api or ("anthropic" if a.model == "opus" else "gemini")
    ep = a.endpoint or (os.environ.get("CLAUDE_ENDPOINT", "http://127.0.0.1:18995/v1/messages") if api == "anthropic" else
                        os.environ.get("GEMINI_ENDPOINT",
                                       "http://127.0.0.1:19800/v1beta/models/gemini-4-argon:generateContent"))
    bank = Path(a.bank)
    meta = json.loads((bank / "meta.json").read_text())
    items = [json.loads(l) for l in open(bank / "bank.jsonl")]
    items = [it for it in items if a.split == "all" or it["split"] == a.split]
    if a.limit:
        items = items[:a.limit]
    tag = f"{a.model}-{a.effort}" if a.effort else a.model
    out = Path(a.out) / f"{tag}_{meta['version']}_{a.split}_{time.strftime('%Y%m%d_%H%M%S')}"
    out.mkdir(parents=True, exist_ok=True)
    (out / "run.json").write_text(json.dumps({"model": a.model, "effort": a.effort, "api": api, "endpoint": ep, "bank": str(bank),
                                              "bank_version": meta["version"], "split": a.split, "n": len(items)}, indent=1))

    def one(it):
        img = base64.b64encode((bank / it["image"]).read_bytes()).decode()
        text = prompt(it)
        t0 = time.time()
        raw, err = None, None
        for attempt in range(3):
            try:
                raw = call_anthropic(ep, img, text, a.timeout) if api == "anthropic" else call_gemini(ep, img, text, a.timeout, a.effort)
                break
            except Exception as e:                       # 网络 / 代理抖动：重试
                err = f"{type(e).__name__}: {e}"
                time.sleep(2 + 3 * attempt)
        return {"id": it["id"], "type": it["type"], "raw": raw, "error": None if raw is not None else err,
                "answer": parse(it, raw) if raw is not None else None, "latency_s": round(time.time() - t0, 2)}

    with ThreadPoolExecutor(a.workers) as ex, open(out / "answers.jsonl", "w") as f:
        for k, r in enumerate(ex.map(one, items), 1):
            f.write(json.dumps(r, ensure_ascii=False) + "\n")
            f.flush()
            if k % 20 == 0:
                print(f"[qa] {k}/{len(items)}", file=sys.stderr)
    print(out)


if __name__ == "__main__":
    main()
