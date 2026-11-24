#!/usr/bin/env bash
# BMK 6 asset/version manifest, run from the workstation host.
#   tools/bmk6/manifest.sh generate [out=configs/bmk_manifest.json]   # needs pxr -> runs in geniesim4 (no GPU)
#   tools/bmk6/manifest.sh verify   [manifest=configs/bmk_manifest.json] [--task <rel usda>]...
# verify hashes on the host (plain python3) and also checks the container's Isaac Sim version and image.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd -P)"
C=geniesim4
ASSETS_HOST=/home/yelin/codes/genie_sim_assets
IMAGE=$(docker inspect "$C" --format '{{.Config.Image}}@{{.Image}}')
COMMIT=$(git -C "$HERE" rev-parse HEAD)
TASKS=("background/kosmo_appliances/tasks/*.usda" "background/kosmo_appliances/tasks/*/L*.usda")
cmd=${1:?generate|verify}; shift
case "$cmd" in
generate)
  OUT=${1:-configs/bmk_manifest.json}
  DST=/home/isaac-sim/bmk6_manifest
  tar -C "$HERE" --exclude=.git --exclude=__pycache__ --exclude=out --exclude='.venv*' -cf - bmk/manifest.py \
    | docker exec -i -u isaac-sim "$C" bash -c "rm -rf $DST && mkdir -p $DST && tar -C $DST -xf -"
  docker exec -u isaac-sim -e BMK_HOSTNAME="$(hostname)" -e BMK_CONTAINER_IMAGE="$IMAGE" -e BMK_CODE_COMMIT="$COMMIT" "$C" bash -lc \
    "cd $DST && L=\$(ls -d /isaac-sim/extscache/omni.usd.libs*) && export PYTHONPATH=\$L LD_LIBRARY_PATH=\$L/bin:\${LD_LIBRARY_PATH:-} \
     && /isaac-sim/python.sh -m bmk.manifest generate --assets-root /geniesim_assets \
       --tasks ${TASKS[*]@Q} --out $DST/manifest.json"
  docker cp "$C:$DST/manifest.json" "$HERE/$OUT"
  echo "wrote $HERE/$OUT"
  ;;
verify)
  M=${1:-configs/bmk_manifest.json}; shift || true
  ISAAC=$(docker exec "$C" cat /isaac-sim/VERSION)
  cd "$HERE"
  BMK_CONTAINER_IMAGE="$IMAGE" BMK_ISAAC_VERSION="$ISAAC" python3 -m bmk.manifest verify "$M" \
    --assets-root "$ASSETS_HOST" --repo "$HERE" "$@"
  ;;
*) echo "usage: $0 generate|verify" >&2; exit 2 ;;
esac
