#!/usr/bin/env bash
# WORKSTATION: one G1 Agent2Act episode in the geniesim4 container (gpu_slot, one Isaac at a time).
#   tools/g1/a2a/ws_episode.sh <task> <level> <out name> [port_base]
# Starts the Claude Messages bridge on 127.0.0.1:18996 on the host if nothing listens there.
set -uo pipefail
HERE=$(cd "$(dirname "$0")/../../.." && pwd -P)
. "$HERE/tools/_env.sh"
TASK=$1; LEVEL=$2; NAME=$3; PB=${4:-18981}
mss_sync
OUTH=$MSS_MIRROR/out/g1_a2a/$NAME
mkdir -p "$OUTH"
if ! (exec 3<>/dev/tcp/127.0.0.1/18996) 2>/dev/null; then
  mkdir -p "$MSS_MIRROR/out/g1_a2a/llm_bridge"
  nohup "$HERE/.venv_agent/bin/python" "$HERE/tools/claude_messages_bridge.py" --port 18996 --work "$MSS_MIRROR/out/g1_a2a/llm_bridge" \
    --log "$MSS_MIRROR/out/g1_a2a/llm_bridge/calls.jsonl" > "$MSS_MIRROR/out/g1_a2a/llm_bridge/bridge.log" 2>&1 &
  sleep 3
fi
GPU_SLOTS=1 "$HERE/tools/gpu_slot.sh" docker exec -u isaac-sim -e CODE="$MSS_CTR" -e VIDEO="${VIDEO:-1}" -e MAX_S="${MAX_S:-95}" \
  -e START_POSE="${START_POSE:-oracle}" -e CAMS="${CAMS:-head,left_wrist,right_wrist}" geniesim4 \
  bash "$MSS_CTR/tools/g1/a2a/episode.sh" "$TASK" "$LEVEL" "$MSS_CTR/out/g1_a2a/$NAME" "$PB"
