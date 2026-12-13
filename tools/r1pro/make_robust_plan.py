"""把“起点扰动”的链式回合整理成扰动集规划（robust_followup.py aggregate 读的格式）。

  python3 make_robust_plan.py <链式批次目录> <robust_plan.json> [spec]

每个回合目录的 episode.json 里 start_perturb > 0 的，算 pose 维度（位姿扰动）的一条；
start_perturb = 0 的是原样回合，留给主成绩，不进扰动集。
"""
import json
import sys
from pathlib import Path

run = Path(sys.argv[1])
out = Path(sys.argv[2])
spec_cli = sys.argv[3] if len(sys.argv) > 3 else None

m = {}
for ep in sorted(p for p in run.iterdir() if p.is_dir()):
    f = ep / "episode.json"
    if not f.is_file():
        continue
    e = json.loads(f.read_text(encoding="utf-8"))
    if not e.get("start_perturb"):
        continue
    res = ep / "result.json"
    amt = ""
    if res.is_file():
        objs = (json.loads(res.read_text(encoding="utf-8")).get("start_perturb") or {}).get("objects") or {}
        amt = "；".join(f"{k} 移 {1000 * (v['dx_m'] ** 2 + v['dy_m'] ** 2) ** 0.5:.0f} mm、转 {v['dyaw_deg']:+.1f}°"
                        for k, v in objs.items())
    m[ep.name] = {"dim": "pose", "case": f"start_v{e['start_perturb']}", "spec": spec_cli or Path(e["spec"]).stem,
                  "layout": e.get("layout", "L0"), "note": "开局物体位姿扰动：" + (amt or "1–2 cm / ±5°")}
out.write_text(json.dumps({"map": m, "dims": ["pose"], "corners": [], "skipped": {},
                           "episodes": len(m)}, ensure_ascii=False, indent=1), encoding="utf-8")
print(json.dumps({"episodes": len(m), "out": str(out)}, ensure_ascii=False))
