#!/usr/bin/env bash
# Copy this repo into the geniesim4 container, then run a command there as isaac-sim.
# The container only mounts genie_sim / genie_sim_assets / maxinsight_sim, and mounts can't be
# added after creation, so the code is copied in. Every call gets its OWN copy
# (/home/isaac-sim/mss_runs/<id>), removed when the command ends, so parallel sessions
# never delete each other's code mid-run.
#   tools/run_in_container.sh '/isaac-sim/python.sh $CODE/kosmo/render_task.py ...'
# Inside the command: $CODE = this call's repo copy, $KOSMO = scene data dir.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
C=geniesim4
DST=/home/isaac-sim/mss_runs/$(date +%Y%m%d%H%M%S)_$$
tar -C "$HERE" --exclude=.git --exclude=__pycache__ --exclude=out -cf - . \
  | docker exec -i -u isaac-sim "$C" bash -c "mkdir -p $DST && tar -C $DST -xf -"
trap 'docker exec -u isaac-sim "$C" rm -rf "$DST" >/dev/null 2>&1 || true' EXIT
docker exec -u isaac-sim "$C" bash -lc "export CODE=$DST KOSMO=/geniesim_assets/background/kosmo_appliances; cd /tmp; $*"
