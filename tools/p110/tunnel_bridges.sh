#!/usr/bin/env bash
# FROM THE MAC: expose model bridges running on the GPU workstation to P110.
# P110 can't reach the workstation and has no Claude Code login (we don't copy credentials there),
# so a bridge such as tools/claude_messages_bridge.py runs on the workstation on port 19900+GPU, and this
# script forwards P110 127.0.0.1:19900+GPU -> Mac -> workstation 127.0.0.1:19900+GPU for GPUs 0 2 3 6 7.
# Keep it running (and the Mac awake) while P110 episodes call the model. Ctrl-C stops both tunnels.
set -euo pipefail
GPUS=${P110_GPUS:-"0 2 3 6 7"}
L=(); R=()
for g in $GPUS; do p=$((19900 + g)); L+=(-L "$p:127.0.0.1:$p"); R+=(-R "$p:127.0.0.1:$p"); done
OPTS=(-N -o ExitOnForwardFailure=yes -o ServerAliveInterval=30 -o ServerAliveCountMax=4)
ssh "${OPTS[@]}" "${L[@]}" "${WS_HOST:-gpu}" & A=$!
ssh "${OPTS[@]}" "${R[@]}" "${P110_HOST:-P110}" & B=$!
trap 'kill $A $B 2>/dev/null' EXIT INT TERM
echo "[tunnel] P110 127.0.0.1:{19900+GPU} -> workstation for GPUs: $GPUS (pids $A $B)" >&2
wait -n $A $B
