"""C 轨判分：每种题型的准确率 + Wilson 95% 区间；指点题另报平均像素误差。只用标准库。

  python3 -m bmk.offline_qa.score <题库目录> <作答目录> [--json out.json] [--md out.md]
判分规则（和题库里的 gt 一起定，见 bmk/offline_qa/generate.py）：
  pixel 题：point_handle 点到把手竖杆投影线段的距离 ≤ tol_px；point_grasp 点到橘子投影圆心 ≤ radius_px；
           point_object 点落在物体投影框（缩到 80%）内，误差记到框中心的距离
  选择题：和标准答案一致（大小写不敏感）；没解析出答案算错
"""
import json
import math
import sys
from collections import defaultdict
from pathlib import Path


def wilson(k, n, z=1.96):
    if n == 0:
        return None, None, None
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return round(p, 3), round(max(0.0, c - h), 3), round(min(1.0, c + h), 3)


def seg_dist(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 < 1e-9 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def judge(item, ans):
    """(对不对, 像素误差或 None)"""
    g = item["gt"]
    if ans is None:
        return False, None
    if item["type"] == "point_handle":
        e = seg_dist(ans, *g["segment"])
        return e <= g["tol_px"], e
    if item["type"] == "point_grasp":
        e = math.hypot(ans[0] - g["center"][0], ans[1] - g["center"][1])
        return e <= g["radius_px"], e
    if item["type"] == "point_object":
        x0, y0, x1, y1 = g["box"]
        e = math.hypot(ans[0] - g["center"][0], ans[1] - g["center"][1])
        return x0 <= ans[0] <= x1 and y0 <= ans[1] <= y1, e
    return str(ans).lower() == str(g["answer"]).lower(), None


def score(bank_dir, run_dir):
    items = {json.loads(l)["id"]: json.loads(l) for l in open(Path(bank_dir) / "bank.jsonl")}
    by = defaultdict(lambda: {"n": 0, "k": 0, "err": [], "unparsed": 0, "lat": []})
    for ln in open(Path(run_dir) / "answers.jsonl"):
        r = json.loads(ln)
        it = items.get(r["id"])
        if it is None:
            continue
        ok, e = judge(it, r["answer"])
        for key in (it["type"], "_all"):
            s = by[key]
            s["n"] += 1
            s["k"] += ok
            s["unparsed"] += r["answer"] is None
            s["lat"].append(r.get("latency_s") or 0)
            if e is not None:
                s["err"].append(e)
    out = {}
    for t, s in sorted(by.items()):
        p, lo, hi = wilson(s["k"], s["n"])
        out[t] = {"n": s["n"], "correct": s["k"], "accuracy": p, "wilson95": [lo, hi], "unparsed": s["unparsed"],
                  "latency_s_mean": round(sum(s["lat"]) / len(s["lat"]), 2) if s["lat"] else None}
        if s["err"]:
            out[t]["pixel_error_mean"] = round(sum(s["err"]) / len(s["err"]), 1)
    return out


def to_md(res, run_dir):
    L = [f"C 轨作答 {Path(run_dir).name}", "", "| 题型 | 题数 | 答对 | 准确率 [Wilson 95%] | 平均像素误差 | 没解析出 | 每题耗时 s |",
         "|---|---|---|---|---|---|---|"]
    for t, r in res.items():
        lo, hi = r["wilson95"]
        L.append(f"| {'合计' if t == '_all' else t} | {r['n']} | {r['correct']} | {r['accuracy']:.0%} [{lo:.0%}, {hi:.0%}] | "
                 f"{r.get('pixel_error_mean', '—')} | {r['unparsed']} | {r['latency_s_mean']} |")
    return "\n".join(L) + "\n"


def main(argv):
    bank, run = argv[0], argv[1]
    res = score(bank, run)
    if "--json" in argv:
        json.dump(res, open(argv[argv.index("--json") + 1], "w"), ensure_ascii=False, indent=1)
    md = to_md(res, run)
    if "--md" in argv:
        open(argv[argv.index("--md") + 1], "w").write(md)
    print(md)


if __name__ == "__main__":
    main(sys.argv[1:])
