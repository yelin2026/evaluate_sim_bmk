#!/usr/bin/env bash
# Run a bmkgen-eval-r1pro package end to end: check, install, reference episode, null-action control, summary.
# The package ships its own runner (its manifest's `runner` field, policy interface act(observation) -> 64 joint
# targets); judging is this repo's AtomJudge, so the episodes feed the five-layer report like any other batch.
#
#   tools/r1pro/eval_package.sh <package.tar.gz | package dir> <out_dir> [layout ...]
# env: CODE (repo root), ASSETS (default /geniesim_assets), GENIE_SIM (default $CODE/genie_sim_maxinsights),
#      PY (Isaac python, default python3), POLICIES (default "reference hold"), SNAPSHOT=1 (store for isolation),
#      BMK_GPU
set -uo pipefail
PKG=$1; OUT=$2; shift 2
CODE=${CODE:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}
ASSETS=${ASSETS:-/geniesim_assets}
GENIE_SIM=${GENIE_SIM:-$CODE/genie_sim_maxinsights}
PY=${PY:-python3}
POLICIES=${POLICIES:-reference hold}
mkdir -p "$OUT"
cd "$CODE"

echo "== check"
"$PY" tools/bmk_package.py check "$PKG" --validate --validate-python "$PY" 2>&1 | tee "$OUT/check.log" | tail -5
echo "== install"
"$PY" tools/bmk_package.py install "$PKG" --repo "$CODE" --assets "$ASSETS" --genie-sim "$GENIE_SIM" 2>&1 \
  | tee "$OUT/install.log" | tail -4
PROJ=$(sed -n 's/^装好了：\([^，]*\)，.*/\1/p' "$OUT/install.log" | tail -1)
[ -n "$PROJ" ] || { echo "could not read the project name from install.log"; exit 2; }
CFG=configs/bmkgen/$PROJ
MAN=$CFG/manifest.json
RUNNER=$(ls "$CFG"/ref/run_episode.py 2>/dev/null || true)
[ -n "$RUNNER" ] || { echo "no runner at $CFG/ref/run_episode.py"; exit 2; }
LAYOUTS=("$@")
[ ${#LAYOUTS[@]} -gt 0 ] || mapfile -t LAYOUTS < <("$PY" -c "
import json,sys;print('\n'.join(sorted({e['layout'] for e in json.load(open('$MAN'))})))")
echo "== project $PROJ, layouts ${LAYOUTS[*]}, policies $POLICIES"

for L in "${LAYOUTS[@]}"; do
  for POL in $POLICIES; do
    W=$OUT/${PROJ}_${L}_${POL}
    mkdir -p "$W/hook"
    cat > "$W/episode.json" <<JSON
{"task": "${PROJ}_${L}", "robot": "r1pro_wuji_dual", "policy": "$POL", "planner_stack": "package runner ($POL)",
 "layout": "$L", "project": "$PROJ", "package": "$(basename "$PKG")", "host": "$(hostname)", "gpu": "${BMK_GPU:-}"}
JSON
    date +%s > "$W/start_epoch"
    echo "== $PROJ $L $POL"
    BMK_OUT="$W/hook" BMK_SNAPSHOT="${SNAPSHOT:-0}" PYTHONPATH="$CODE:${PYTHONPATH:-}" \
      "$PY" "$CODE/$RUNNER" --manifest "$CODE/$MAN" --assets "$ASSETS" --layout "$L" \
      --policy "$POL" --out "$W/result.json" > "$W/sim.log" 2>&1
    echo $? > "$W/sim_rc"
    date +%s > "$W/end_epoch"
    tail -3 "$W/sim.log"
    "$PY" -c "
import json,sys
from pathlib import Path
r=Path('$W/result.json')
d=json.loads(r.read_text()) if r.exists() else {}
print('  judge:', d.get('success'), d.get('end_reason'), (d.get('tags') or [])[:4])" 2>/dev/null
  done
done

echo "== summary"
"$PY" tools/bmk_package.py summary "$OUT" --manifest "$CODE/$MAN" --code "$CODE" --out "$OUT/summary" 2>&1 | tail -8
