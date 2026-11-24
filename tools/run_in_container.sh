#!/usr/bin/env bash
# Sync this repo into the geniesim4 container, then run a command there as isaac-sim.
# The container only mounts genie_sim / genie_sim_assets / maxinsight_sim, and mounts can't be
# added after creation, so the code is copied in (to /home/isaac-sim/maxinsights_sim_self).
#   tools/run_in_container.sh '/isaac-sim/python.sh $CODE/kosmo/render_task.py ...'
# Inside the command: $CODE = repo copy in the container, $KOSMO = scene data dir.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
C=geniesim4
DST=/home/isaac-sim/maxinsights_sim_self
tar -C "$HERE" --exclude=.git --exclude=__pycache__ --exclude=out -cf - . \
  | docker exec -i -u isaac-sim "$C" bash -c "rm -rf $DST && mkdir -p $DST && tar -C $DST -xf -"
docker exec -u isaac-sim "$C" bash -lc "export CODE=$DST KOSMO=/geniesim_assets/background/kosmo_appliances; cd /tmp; $*"
