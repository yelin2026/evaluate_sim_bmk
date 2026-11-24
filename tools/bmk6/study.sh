#!/usr/bin/env bash
# BMK 6: launch one det_study process in the background (logs on the host in ~/bmk6/<name>.log,
# results in the container /tmp/bmk6/<name>.json, copied to ~/bmk6/ when done).
#   tools/bmk6/study.sh <name> <variants.json under tools/bmk6/variants> [task usda rel. to $KOSMO]
set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd -P)"
NAME=$1; VAR=$2; TASK=${3:-tasks/cart_drinks_to_cart/L0.usda}
mkdir -p ~/bmk6; docker exec -u isaac-sim geniesim4 mkdir -p /tmp/bmk6
"$HERE/tools/bmk6/run.sh" "/isaac-sim/python.sh \$CODE/tools/bmk6/det_study.py \$KOSMO/$TASK /tmp/bmk6/$NAME.json --variants @\$CODE/tools/bmk6/variants/$VAR" > ~/bmk6/$NAME.log 2>&1
docker cp geniesim4:/tmp/bmk6/$NAME.json ~/bmk6/$NAME.json
echo "[study.sh] done $NAME" >> ~/bmk6/$NAME.log
