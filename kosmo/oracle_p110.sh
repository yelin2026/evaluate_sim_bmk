#!/usr/bin/env bash
# FROM THE MAC: BMK-2 oracle runs on P110 (one P110 job per task x layout, REPS repeats inside it).
#   bash oracle_p110.sh <mw|or|th> <L> [reps=3]      (get run_on_p110.sh from tools/p110/ first)
# Plans are read from kosmo/oracle_plans/<mw|or|th>_<L>.json (make them first: oracle_plan.py <kosmo> plan ...).
# Keeps only the RESULT json + a filtered log per run (P110 -> Mac is slow); outputs land on the
# workstation in out/p110/<run_id>/ via --fetch.
set -uo pipefail
T=$1; L=$2; REPS=${3:-3}
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
case "$T" in
  mw) S=oracle_open_microwave.py; TASK=open_microwave ;;
  or) S=oracle_move_orange.py; TASK=move_orange_to_table ;;
  *)  S=oracle_move_thermos.py; TASK=move_thermos_to_table ;;
esac
CMD="for r in \$(seq 1 $REPS); do timeout 1500 /isaac-sim/python.sh \$CODE/kosmo/$S \$KOSMO/tasks/$TASK/$L.usda --out \$OUT/${T}_${L}_r\$r.json --plan \$CODE/kosmo/oracle_plans/${T}_${L}.json > /tmp/bmk2_\$\$.log 2>&1; grep -E '^\\[|^   \\[|pull cmd|RESULT|Traceback|Error|error' /tmp/bmk2_\$\$.log | grep -v -E '^\\[[0-9.]+s\\]|Warning' > \$OUT/${T}_${L}_r\$r.txt; [ -f \$OUT/${T}_${L}_r\$r.json ] || { echo '--- no result json, log tail:' >> \$OUT/${T}_${L}_r\$r.txt; grep -v -E 'Warning|^\[[0-9.]+s\] \[ext' /tmp/bmk2_\$\$.log | tail -60 >> \$OUT/${T}_${L}_r\$r.txt; }; rm -f /tmp/bmk2_\$\$.log; done"
# the Mac<->P110 ssh drops now and then: retry when the run never started (no run id printed)
for try in 1 2 3; do
  bash "${RUN_ON_P110:-$HERE/run_on_p110.sh}" --fetch "$CMD" 2> >(tee /tmp/oracle_p110_$$.err >&2) && break
  grep -q "run id" /tmp/oracle_p110_$$.err && break
  echo "[oracle_p110] launch failed (try $try), retrying in 30 s" >&2; sleep 30
done
rm -f /tmp/oracle_p110_$$.err
