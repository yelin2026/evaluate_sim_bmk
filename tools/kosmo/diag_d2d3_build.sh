#!/usr/bin/env bash
# 诊断层 D2 / D3 数据：p110_diag_bench.sh 跑出的各批次 → <报告数据目录>/diag_d2d3.json，五层报告 7.7 节读它（make_reports.sh）。
#   在 P110 上：bash tools/kosmo/diag_d2d3_build.sh <报告数据目录> <run 输出目录>...
# 报告数据目录里已有的 episodes.jsonl（05 节的同模型回合）当对照组一起算。
# 每个批次单独跑 a2a_report_data.py：它会把不同 run 里同名的回合当成看门狗续跑的分段拼起来，诊断各组的回合不能拼。
# 依赖 jsonschema / pyyaml：默认用 /mnt/data/yelin/sim/venv_report 的 python（P110 宿主机 python3 是 3.6）。
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
D="${1:?报告数据目录}"; shift
PY=${PY:-/mnt/data/yelin/sim/venv_report/bin/python}
export MANIFEST=${MANIFEST:-configs/kosmo_g2m/open_microwave.json,configs/kosmo_g2m/move_orange.json,configs/kosmo_g2m/cart_drinks.json}
mkdir -p "$D/d2d3"
EPS=()
[ -f "$D/episodes.jsonl" ] && EPS+=("$D/episodes.jsonl")
for run in "$@"; do
  run=${run%/}; n=$(basename "$run")
  "$PY" "$HERE/a2a_report_data.py" "$D/d2d3/$n" "$run" > "$D/d2d3/$n.log" 2>&1 || { echo "跳过 $n（见 $D/d2d3/$n.log）" >&2; continue; }
  EPS+=("$D/d2d3/$n/episodes.jsonl")
done
RUNS_ROOT=$(dirname "${1%/}")
"$PY" "$HERE/diag_bench_report.py" "$D/diag_d2d3.json" --runs-root "$RUNS_ROOT" "${EPS[@]}"
