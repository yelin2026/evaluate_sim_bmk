#!/usr/bin/env bash
# BMK-2 oracle bench: physics-only reference solutions for open_microwave / move_thermos_to_table.
#   kosmo/run_oracles.sh <mw|th|all> [repeats=3] [L0 L1 ...]
# Each Isaac run is wrapped in tools/gpu_slot.sh (one at a time from here). The repo is copied to a private
# container dir (not the shared $CODE of run_in_container.sh, which other sessions re-sync mid-run).
# Results: out/bmk2_oracles/<task>_<L>_r<k>.json + .log, plan caches in out/bmk2_oracles/plans/.
set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
C=geniesim4
DST=/home/isaac-sim/bmk2_oracles_code
CO=/tmp/bmk2_oracles_out
KOSMO=/geniesim_assets/background/kosmo_appliances
OUT="$HERE/out/bmk2_oracles"
WHICH=${1:-all}
REP=${2:-3}
shift 2 2>/dev/null || shift $#
LAYOUTS=${*:-"L0 L1 L2 L3 L4"}
mkdir -p "$OUT"
tar -C "$HERE" --exclude=.git --exclude=__pycache__ --exclude=out -cf - . \
  | docker exec -i -u isaac-sim "$C" bash -c "rm -rf $DST && mkdir -p $DST $CO/plans && tar -C $DST -xf -"

run() {  # task script short L rep
  local task=$1 script=$2 short=$3 L=$4 r=$5 extra=""
  [ "$short" = th ] && extra="--plan $CO/plans/th_$L.json"
  [ "$short" = mw ] && extra="--plan $CO/plans/mw_$L.json"
  local tag="${short}_${L}_r${r}"
  echo "=== $tag $(date +%T)"
  "$HERE/tools/gpu_slot.sh" docker exec -u isaac-sim "$C" bash -lc \
    "cd /tmp && timeout 1500 /isaac-sim/python.sh $DST/kosmo/$script $KOSMO/tasks/$task/$L.usda --out $CO/$tag.json $extra" \
    > "$OUT/$tag.log" 2>&1
  docker cp "$C:$CO/$tag.json" "$OUT/$tag.json" >/dev/null 2>&1 || echo "{\"layout\":\"$L\",\"ok\":false,\"fail\":\"crashed, see log\"}" > "$OUT/$tag.json"
  grep -E "^RESULT" "$OUT/$tag.log" | cut -c1-400 || tail -5 "$OUT/$tag.log"
}

for r in $(seq 1 "$REP"); do
  for L in $LAYOUTS; do
    [[ $WHICH == mw || $WHICH == all ]] && run open_microwave oracle_open_microwave.py mw "$L" "$r"
    [[ $WHICH == th || $WHICH == all ]] && run move_thermos_to_table oracle_move_thermos.py th "$L" "$r"
  done
done
docker cp "$C:$CO/plans" "$OUT/" >/dev/null 2>&1
python3 "$HERE/kosmo/oracle_table.py" "$OUT" > "$OUT/summary.md" && cat "$OUT/summary.md"
