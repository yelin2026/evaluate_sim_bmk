#!/bin/bash
# Walking-integration test inside the geniesim4 container: start the scripted nav policy, run one floating-base
# episode, stop the policy.   usage (in the container, from the repo mirror):
#   bash tools/g1/loco_test.sh <tag> <task> <max_s> <runner args...> -- <loco_nav_policy args...>
# e.g. bash tools/g1/loco_test.sh stand move_thermos_to_table 32 -- --route stand --hold-s 30
# LOCO_CLIENT=tools/g1/ee_probe_policy.py picks another test client (same --port convention)
set -u
cd "$(dirname "$0")/../.."
TAG=$1 TASK=$2 MAXS=$3; shift 3
RUN=(); while [ $# -gt 0 ] && [ "$1" != "--" ]; do RUN+=("$1"); shift; done; [ $# -gt 0 ] && shift
PORT=${LOCO_PORT:-18990}
OUT=${LOCO_OUT:-$PWD/out/loco}; mkdir -p "$OUT"
python3 "${LOCO_CLIENT:-tools/g1/loco_nav_policy.py}" --port "$PORT" "$@" > "$OUT/$TAG.nav.log" 2>&1 &
NAV=$!; trap 'kill $NAV 2>/dev/null' EXIT; sleep 2
BMK_OUT=${BMK_OUT:-$PWD/out/runs_g1} python3 tools/g1/run_episode.py --task "$TASK" --base floating \
  --policy "localhost:$PORT" --max-s "$MAXS" "${RUN[@]}" > "$OUT/$TAG.run.log" 2>&1
echo "exit $?"; grep -E "^\[g1\]|Traceback|Error" "$OUT/$TAG.run.log" | tail -25; echo "--- nav"; tail -6 "$OUT/$TAG.nav.log"
