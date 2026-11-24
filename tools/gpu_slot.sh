#!/usr/bin/env bash
# Run a command while holding one of N shared GPU slots (default 2), so parallel sessions
# don't start more Isaac Sim processes than the shared RTX 5090 can hold.
#   tools/gpu_slot.sh tools/run_in_container.sh '/isaac-sim/python.sh ...'
# Waits (polling every 15 s) until a slot is free. GPU_SLOTS=N overrides the slot count.
set -uo pipefail
N=${GPU_SLOTS:-2}
while true; do
  for i in $(seq 1 "$N"); do
    exec 9>"/tmp/isaac_gpu_slot_$i.lock"
    if flock -n 9; then
      echo "[gpu_slot] got slot $i/$N" >&2
      "$@"
      exit $?
    fi
    exec 9>&-
  done
  sleep 15
done
