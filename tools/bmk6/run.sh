#!/usr/bin/env bash
# BMK 6 helper: copy the repo into the container under a session-private dir (so we never rm -rf
# the shared /home/isaac-sim/maxinsights_sim_self a peer may be running from), then run a command
# while holding a shared GPU slot.
#   tools/bmk6/run.sh '/isaac-sim/python.sh $CODE/tools/bmk6/det_study.py ...'
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd -P)"
C=geniesim4
DST=${BMK6_DST:-/home/isaac-sim/bmk6_mss}
tar -C "$HERE" --exclude=.git --exclude=__pycache__ --exclude=out --exclude=.venv_agent --exclude='.venv*' -cf - . \
  | docker exec -i -u isaac-sim "$C" bash -c "rm -rf $DST && mkdir -p $DST && tar -C $DST -xf -"
exec "$HERE/tools/gpu_slot.sh" docker exec -u isaac-sim "$C" bash -lc \
  "export CODE=$DST KOSMO=/geniesim_assets/background/kosmo_appliances PYTHONPATH=$DST; cd /tmp; $*"
