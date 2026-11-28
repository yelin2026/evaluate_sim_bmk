"""汇总一轮超市导航测评：<run>/*/case_result.json → <run>/summary.json + 控制台表格。

  python3 tools/nav/summarize.py <run 目录> [<run 目录> ...]    # 多个目录时同 id 取后面的
指标：成功率、平均 SPL、碰撞次数、最小障碍距离、最小行人距离、跌倒、用时；按用例类型（p2p / aisle / avoid / carry）分组。
"""
import json
import sys
from pathlib import Path


def main():
    rows = {}
    for d in sys.argv[1:]:
        for f in sorted(Path(d).glob("*/case_result.json")):
            r = json.loads(f.read_text())
            rows[r["id"]] = r
    rows = [rows[k] for k in sorted(rows)]
    if not rows:
        print("没有结果")
        return

    def agg(rs):
        n = len(rs)
        ok = [r for r in rs if r.get("success")]
        mins = [r["min_obstacle_m"] for r in rs if r.get("min_obstacle_m") is not None]
        hum = [r["min_human_m"] for r in rs if r.get("min_human_m") is not None]
        return {"n": n, "success": len(ok), "success_rate": round(len(ok) / n, 3), "spl": round(sum(r.get("spl", 0) for r in rs) / n, 3),
                "collisions": sum(r.get("collisions", 0) for r in rs), "fallen": sum(1 for r in rs if r.get("fallen")),
                "min_obstacle_m": round(min(mins), 3) if mins else None, "min_human_m": round(min(hum), 3) if hum else None,
                "mean_time_s_success": round(sum(r["time_s"] for r in ok) / len(ok), 1) if ok else None}
    out = {"overall": agg(rows), "by_kind": {k: agg([r for r in rows if r["kind"] == k]) for k in sorted({r["kind"] for r in rows})},
           "cases": rows}
    Path(sys.argv[-1], "summary.json").write_text(json.dumps(out, ensure_ascii=False, indent=1))
    hdr = f"{'用例':10s} {'成功':4s} {'SPL':>5s} {'碰撞':>4s} {'离障m':>6s} {'离人m':>6s} {'跌倒':4s} {'用时s':>6s} {'路径m':>6s} {'最短m':>6s}  结束原因"
    print(hdr)
    for r in rows:
        print(f"{r['id']:10s} {'✓' if r.get('success') else '✗':4s} {r.get('spl', 0):5.2f} {r.get('collisions', 0):4d} "
              f"{(r.get('min_obstacle_m') if r.get('min_obstacle_m') is not None else float('nan')):6.3f} "
              f"{(r.get('min_human_m') if r.get('min_human_m') is not None else float('nan')):6.2f} {'是' if r.get('fallen') else '否':4s} "
              f"{r.get('time_s', 0):6.1f} {r.get('path_m', 0):6.2f} {r.get('shortest_m', 0):6.2f}  {r.get('end_reason')} "
              f"{','.join(v for v in r.get('violations') or [])}")
    print(json.dumps(out["overall"], ensure_ascii=False))


if __name__ == "__main__":
    main()
