#!/usr/bin/env bash
# Run one kosmo/physics test inside the geniesim4 container while holding a shared GPU slot.
#   kosmo/physics/run.sh grasp_test.py --obj cola
# The kosmo/ folder is copied to a private container dir (tools/run_in_container.sh's shared copy gets rm -rf'd
# by other sessions). The JSON result each test writes is copied back to kosmo/physics/results/.
set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
REPO="$(cd "$HERE/../.." && pwd -P)"
C=geniesim4
DST=${BMK1_DST:-/home/isaac-sim/bmk1_physics}
script=$1; shift
# specs/kosmo/surfaces.json: table-top polygons (place_test.py)
tar -C "$REPO" --exclude=__pycache__ -cf - kosmo specs/kosmo/surfaces.json \
  | docker exec -i -u isaac-sim "$C" bash -c "mkdir -p $DST/out && rm -rf $DST/kosmo $DST/specs && tar -C $DST -xf -"
args=""
[ $# -gt 0 ] && args=$(printf '%q ' "$@")
"$REPO/tools/gpu_slot.sh" docker exec -u isaac-sim "$C" bash -lc \
  "cd /tmp && PHYS_OUT=$DST/out /isaac-sim/python.sh $DST/kosmo/physics/$script $args"
rc=$?
mkdir -p "$HERE/results"
docker exec -u isaac-sim "$C" bash -c "cd $DST/out && tar -cf - *.json 2>/dev/null" | tar -C "$HERE/results" -xf - 2>/dev/null
exit $rc
