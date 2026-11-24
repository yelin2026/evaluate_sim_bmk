#!/usr/bin/env bash
# FROM THE MAC: BMK-2 oracle runs on P110 (one P110 job per task x layout, REPS repeats inside it).
#   bash oracle_p110.sh <mw|th> <L> [reps=3]      (get run_on_p110.sh from tools/p110/ first)
# Keeps only the RESULT json + a filtered log per run (P110 -> Mac is slow); outputs land on the
# workstation in out/p110/<run_id>/ via --fetch.
set -uo pipefail
T=$1; L=$2; REPS=${3:-3}
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ "$T" = mw ]; then S=oracle_open_microwave.py; TASK=open_microwave; else S=oracle_move_thermos.py; TASK=move_thermos_to_table; fi
CMD="for r in \$(seq 1 $REPS); do timeout 1500 /isaac-sim/python.sh \$CODE/kosmo/$S \$KOSMO/tasks/$TASK/$L.usda --out \$OUT/${T}_${L}_r\$r.json --plan \$OUT/plan_${T}_${L}.json > /tmp/bmk2_\$\$.log 2>&1; grep -E '^\\[|^   \\[|pull cmd|RESULT|Traceback|Error|error' /tmp/bmk2_\$\$.log | grep -v -E '^\\[[0-9.]+s\\]|Warning' > \$OUT/${T}_${L}_r\$r.txt; tail -30 /tmp/bmk2_\$\$.log | grep -i -E 'error|traceback' >> \$OUT/${T}_${L}_r\$r.txt; rm -f /tmp/bmk2_\$\$.log; done"
bash "${RUN_ON_P110:-$HERE/run_on_p110.sh}" --fetch "$CMD"
