#!/usr/bin/env bash
# 跑一整批子任务隔离回合（tools/r1pro/package_isolation.py），并写出五层报告要的 plan.json。
#   package_isolation.sh <project> <ref result.json> <out_dir> [decider ...]
#   decider: reference（专家验收）、hold（空动作对照）或实现 act(observation) 的 .py
# env: CODE、ASSETS（默认 /geniesim_assets）、PY（Isaac python，默认 python3）、VARIANTS（默认 0 1 2）、JOBS（默认 4）
set -uo pipefail
PROJ=$1; REF=$2; OUT=$3; shift 3
DECIDERS=("$@"); [ ${#DECIDERS[@]} -gt 0 ] || DECIDERS=(reference hold)
CODE=${CODE:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}
ASSETS=${ASSETS:-/geniesim_assets}
PY=${PY:-python3}
VARIANTS=${VARIANTS:-0 1 2}
JOBS=${JOBS:-4}
CFG=$CODE/configs/bmkgen/$PROJ
mkdir -p "$OUT"
jobs_running=0
for DEC in "${DECIDERS[@]}"; do
  TAG=$(basename "$DEC" .py)
  for S in 1 2 3 4; do
    for V in $VARIANTS; do
      W=$OUT/${PROJ}_s${S}_${TAG}_v${V}
      mkdir -p "$W/hook/iso"
      ( PYTHONPATH="$CODE:${PYTHONPATH:-}" "$PY" "$CODE/tools/r1pro/package_isolation.py" \
          --manifest "$CFG/manifest.json" --assets "$ASSETS" --layout L0 --subtask "$S" --variant "$V" \
          --policy "$DEC" --ref-result "$REF" --out "$W/hook/iso/result.json" > "$W/sim.log" 2>&1
        echo $? > "$W/rc" ) &
      jobs_running=$((jobs_running + 1))
      if [ "$jobs_running" -ge "$JOBS" ]; then wait -n 2>/dev/null || wait; jobs_running=$((jobs_running - 1)); fi
    done
  done
done
wait
# plan.json：回合目录 -> 这一步是哪个检查点（五层报告 Subtask 页按它汇总）
"$PY" - "$OUT" "$CFG/manifest.json" > "$OUT/plan.json" <<'PY'
import json, sys
from pathlib import Path
out, man = Path(sys.argv[1]), json.load(open(sys.argv[2]))
spec = Path(man[0]["spec"]).stem
m, planned = {}, {}
for ep in sorted(out.iterdir()):
    hs = sorted(ep.glob("hook/*/result.json"))
    if not hs:
        continue
    r = hs[-1]
    d = json.loads(r.read_text())
    m[ep.name] = {"step": d["subtask"], "spec": spec, "variant": d["variant"], "source": "reference_replay",
                  "decider": d["policy"], "start_step": d["start_step"]}
    planned[spec] = planned.get(spec, 0) + 1
print(json.dumps({"isolation": {"decider": "评测包自带参考解（开环重放）/ 空动作对照",
                                "start": "参考解确定性重放到该步起点（这份包没有存档恢复）", "map": m, "planned": {spec: list({v["step"] for v in m.values()})},
                                "skipped": {}, "skipped_steps": {}}}, ensure_ascii=False, indent=1))
PY
"$PY" - "$OUT" <<'PY'
import json, sys
from pathlib import Path
out = Path(sys.argv[1])
rows = []
for ep in sorted(out.iterdir()):
    hs = sorted(ep.glob("hook/*/result.json"))
    if hs:
        d = json.loads(hs[-1].read_text())
        rows.append((d["policy"], d["subtask"], d["variant"], d["success"], d["result"]["end_reason"],
                     d["steps_used"], d["budget_steps"]))
print(f"{'decider':<10}{'subtask':<9}{'var':<5}{'ok':<7}{'end':<18}steps/budget")
for r in rows:
    print(f"{r[0]:<10}{r[1]:<9}{r[2]:<5}{str(r[3]):<7}{r[4]:<18}{r[5]}/{r[6]}")
by = {}
for p, s, v, ok, *_ in rows:
    by.setdefault((p, s), []).append(ok)
print("\n成功率：")
for (p, s), v in sorted(by.items()):
    print(f"  {p:<10}{s:<9}{sum(v)}/{len(v)}")
PY
