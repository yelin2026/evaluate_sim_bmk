#!/usr/bin/env bash
# 诊断层 D2 / D3 数据：p110_diag_bench.sh 跑出的各批次 → <报告数据目录>/diag_d2d3.json，五层报告 7.7 节读它（make_reports.sh）。
#   在 P110 上：bash tools/kosmo/diag_d2d3_build.sh <报告数据目录> <run 输出目录>...
# 报告数据目录里已有的 episodes.jsonl（05 节的同模型回合）当对照组一起算。
# 每个批次单独跑 a2a_report_data.py：它会把不同 run 里同名的回合当成看门狗续跑的分段拼起来，诊断各组的回合不能拼。
# 依赖 jsonschema / pyyaml：缺省在镜像的 python3.12 里跑（tools/kosmo/site.sh 的 site_py，按站点配置）；PY=<解释器> 可指定。
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
D="${1:?报告数据目录}"; shift
if [ -n "${PY:-}" ]; then PYCMD=($PY); else . "$HERE/site.sh"; PYCMD=(site_py); fi
export MANIFEST=${MANIFEST:-configs/kosmo_g2m/open_microwave.json,configs/kosmo_g2m/move_orange.json,configs/kosmo_g2m/cart_drinks.json}
mkdir -p "$D/d2d3"
EPS=()
[ -f "$D/episodes.jsonl" ] && EPS+=("$D/episodes.jsonl")
for run in "$@"; do
  run=${run%/}; n=$(basename "$run")
  "${PYCMD[@]}" "$HERE/a2a_report_data.py" "$D/d2d3/$n" "$run" > "$D/d2d3/$n.log" 2>&1 || { echo "跳过 $n（见 $D/d2d3/$n.log）" >&2; continue; }
  EPS+=("$D/d2d3/$n/episodes.jsonl")
done
RUNS_ROOT=$(dirname "${1%/}")
# DIAG_MANIFEST：带站位的诊断清单（诊断跟进的 followup/add/configs/followup/manifest.json，D3 按它算开局到站位的距离）；
# DIAG_PLANNER：只算这个 A2A 配置的模型回合（缺省取对照组里最多的那个）
"${PYCMD[@]}" "$HERE/diag_bench_report.py" "$D/diag_d2d3.json" --runs-root "$RUNS_ROOT" --manifest "${DIAG_MANIFEST:-$MANIFEST}" \
  ${DIAG_PLANNER:+--planner "$DIAG_PLANNER"} "${EPS[@]}"
