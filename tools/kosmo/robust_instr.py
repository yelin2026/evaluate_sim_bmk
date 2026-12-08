"""扰动集“指令改写”的离线生成：每个任务三种说法（同义改写、口语化、中文），判定不变（12-08）。

  python3 robust_instr.py ensure --code <代码根> --manifest <清单,…> --cache <缓存 JSON> [--model gemini-4-argon]

缓存是 {task_id: {"original": 原指令, "variants": [三条], "model": …}}；原指令没变就沿用，不重复调用。生成用 Vertex AI（凭据同
tools/kosmo/a2a_report/diag_llm.py：~/.config/vertex/api_key + token.project 或 ~/.config/gemini/api_key）；调不通时这个任务不写缓存，
robust_followup.py 退回模板改写，报告里注明。要求：只换说法不加信息（不给位置、不给步骤提示），物体和目标与原指令一致。
仓库里 configs/robust/instr_variants.json 存一份生成好的（换机器 / 没凭据时也能复现同一组说法）。
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "a2a_report"))
sys.path.insert(0, str(HERE))

PROMPT = """You rewrite robot task instructions for a robustness test. Keep the meaning, the objects and the goal exactly the same;
do not add locations, steps, hints or any new information, and do not drop any requirement.
Original instruction: "{orig}"
Return JSON: {{"variants": [<1: a different English wording, same formality>, <2: casual spoken English, like a shopper talking>,
<3: natural Simplified Chinese>]}}"""


def _call(orig: str, model: str, key: str, proj: str) -> list:
    url = f"https://aiplatform.googleapis.com/v1/projects/{proj}/locations/global/publishers/google/models/{model}:generateContent"
    body = {"contents": [{"role": "user", "parts": [{"text": PROMPT.format(orig=orig)}]}],
            "generationConfig": {"responseMimeType": "application/json", "temperature": 0.7, "maxOutputTokens": 2048,
                                 "thinkingConfig": {"thinkingLevel": "low"}}}
    rq = urllib.request.Request(url, data=json.dumps(body).encode(), method="POST",
                                headers={"content-type": "application/json", "x-goog-api-key": key})
    r = json.loads(urllib.request.urlopen(rq, timeout=300).read())
    parts = ((r.get("candidates") or [{}])[0].get("content") or {}).get("parts") or []
    txt = re.sub(r"^```(?:json)?\s*|\s*```$", "", "".join(p.get("text", "") for p in parts if not p.get("thought")).strip())
    v = [str(x).strip() for x in (json.loads(txt).get("variants") or []) if str(x).strip()]
    v = [x for x in v if x.lower() != orig.strip().lower()]
    if len(v) < 2:
        raise ValueError("改写不足两条")
    return v[:3]


def ensure(code: Path, manifest: str, cache: Path, model: str = "gemini-4-argon") -> dict:
    from diag_followup import load_manifest
    from diag_llm import _creds
    man = load_manifest(code, manifest)
    data = json.load(open(cache, encoding="utf-8")) if cache.is_file() else {}
    key, proj = _creds()
    todo = {}
    for m in man:          # 同一任务的几个布局指令相同，只生成一次
        tid, orig = m.get("task_id") or m["task"], (m.get("instruction") or "").strip()
        if orig and (data.get(tid) or {}).get("original") != orig:
            todo.setdefault(tid, orig)
    done = fail = 0
    if todo and not key:
        fail = len(todo)
    elif todo:
        from concurrent.futures import ThreadPoolExecutor

        def one(item):
            tid, orig = item
            for _ in range(2):
                try:
                    return tid, orig, _call(orig, model, key, proj)
                except Exception as e:
                    err = type(e).__name__
            print(f"[robust_instr] {tid} 没生成：{err}", file=sys.stderr)
            return tid, orig, None
        with ThreadPoolExecutor(8) as pool:
            for tid, orig, v in pool.map(one, todo.items()):
                if v:
                    data[tid] = {"original": orig, "variants": v, "model": model}
                    done += 1
                else:
                    fail += 1
    cache.parent.mkdir(parents=True, exist_ok=True)
    cache.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")
    return {"generated": done, "failed": fail, "cached": len(data)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("ensure")
    p.add_argument("--code", default=str(HERE.parents[1]))
    p.add_argument("--manifest", required=True)
    p.add_argument("--cache", required=True)
    p.add_argument("--model", default="gemini-4-argon")
    a = ap.parse_args(argv)
    print(json.dumps(ensure(Path(a.code), a.manifest, Path(a.cache), a.model), ensure_ascii=False))


if __name__ == "__main__":
    main()
