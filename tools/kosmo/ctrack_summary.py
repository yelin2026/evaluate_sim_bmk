"""C 轨（离线推理题）汇总进五层报告的数据目录（12-08 用户：C 轨结果并进这份报告）。

  python3 tools/kosmo/ctrack_summary.py <题库目录> <作答目录> <报告数据目录>   → <报告数据目录>/ctrack.json

逐题判分（bmk.offline_qa.score.judge，和 C 轨单独判分同一口径），按题型、按任务汇总；指点题另记作答是否落在图内：
模型用 0–1000 归一化坐标作答（不是像素）时，大部分点会落到图外，单独报出来，并给“按 0–1000 换算成像素后”的准确率作参考。
"""
from __future__ import annotations

import json
import os
import sys
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from bmk.offline_qa.score import judge, wilson  # noqa: E402


def main(bank_dir, run_dir, out_dir):
    bank, out = Path(bank_dir), Path(out_dir)
    if not run_dir or not (Path(run_dir) / "answers.jsonl").exists():      # 没出成题 / 没作答：只记原因（报告 C 轨页显示）
        why = os.environ.get("CTRACK_WHY") or "C 轨没有作答结果"
        out.mkdir(parents=True, exist_ok=True)
        (out / "ctrack.json").write_text(json.dumps({"bank": str(bank), "run_dir": run_dir or "", "why": why,
                                                     "all": {"n": 0, "correct": 0, "accuracy": None, "wilson95": [None, None]},
                                                     "by_type": {}, "by_task": {}}, ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"[ctrack] 没有题 / 作答：{why}")
        return
    run = Path(run_dir)
    items = {}
    for ln in open(bank / "bank.jsonl", encoding="utf-8"):
        it = json.loads(ln)
        items[it["id"]] = it
    meta = json.loads((run / "run.json").read_text()) if (run / "run.json").exists() else {}
    rows = []
    for ln in open(run / "answers.jsonl", encoding="utf-8"):
        r = json.loads(ln)
        it = items.get(r["id"])
        if it is None:
            continue
        ok, err = judge(it, r["answer"])
        row = {"id": it["id"], "type": it["type"], "task": it.get("family") or "", "run": it.get("run") or "",
               "correct": bool(ok), "unparsed": r["answer"] is None, "latency_s": r.get("latency_s")}
        if it.get("answer_format") == "pixel" and isinstance(r["answer"], list) and len(r["answer"]) == 2:
            w, h = it.get("image_size") or (640, 400)
            u, v = r["answer"]
            row["in_image"] = 0 <= u <= w and 0 <= v <= h
            row["px_err"] = None if err is None else round(err, 1)
            if not row["in_image"] and 0 <= u <= 1000 and 0 <= v <= 1000:     # 0–1000 归一化坐标换算成像素再判
                row["correct_rescaled"] = bool(judge(it, [u * w / 1000, v * h / 1000])[0])
            else:
                row["correct_rescaled"] = row["correct"]
        rows.append(row)

    def agg(rs):
        k, n = sum(r["correct"] for r in rs), len(rs)
        p, lo, hi = wilson(k, n)
        d = {"n": n, "correct": k, "accuracy": p, "wilson95": [lo, hi], "unparsed": sum(r["unparsed"] for r in rs)}
        px = [r for r in rs if "in_image" in r]
        if px:
            d["pixel_out_of_image"] = sum(not r["in_image"] for r in px)
            d["correct_rescaled"] = sum(r["correct_rescaled"] for r in px)
            errs = [r["px_err"] for r in px if r.get("px_err") is not None and r["in_image"]]
            if errs:
                d["px_err_mean"] = round(sum(errs) / len(errs), 1)
        lat = [r["latency_s"] for r in rs if r.get("latency_s")]
        if lat:
            d["latency_s_mean"] = round(sum(lat) / len(lat), 1)
        return d

    by_type, by_task = defaultdict(list), defaultdict(list)
    for r in rows:
        by_type[r["type"]].append(r)
        by_task[r["task"]].append(r)
    res = {"bank": str(bank), "run_dir": str(run), "model": meta.get("model"), "effort": meta.get("effort"),
           "bank_version": meta.get("bank_version"), "split": meta.get("split"), "all": agg(rows),
           "by_type": {t: agg(rs) for t, rs in sorted(by_type.items())},
           "by_task": {t: dict(agg(rs), by_type={tt: agg([r for r in rs if r["type"] == tt]) for tt in sorted({r["type"] for r in rs})})
                       for t, rs in sorted(by_task.items())}}
    out.mkdir(parents=True, exist_ok=True)
    (out / "ctrack.json").write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    a = res["all"]
    print(f"[ctrack] {len(rows)} 题，答对 {a['correct']}（{100 * (a['accuracy'] or 0):.0f}%）→ {out / 'ctrack.json'}")


if __name__ == "__main__":
    main(*sys.argv[1:4])
