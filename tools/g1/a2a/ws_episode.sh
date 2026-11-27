#!/usr/bin/env bash
# WORKSTATION: one G1 Agent2FootAct episode in the geniesim4 container (gpu_slot, one Isaac at a time).
#   tools/g1/a2a/ws_episode.sh <task> <level> <out name> [port_base]
#   env: BASE (fixed | floating), A2A_CFG (template in Agent2FootAct robots/g1_dex1, default g1_dex1_gemini_argon.json),
#        START_POSE, MAX_S, CAMS, VIDEO, CONTROL_HZ, LLM_PORT, SPEC (specs/tasks/K0x.yaml; default K01), GPU_SLOTS (default 1)
# Puts the pinned Agent2FootAct commit into third_party/ (fetch_agent2footact.sh). Gemini planners go through
# tools/gemini_vertex_proxy.py on 127.0.0.1:${LLM_PORT:-18990} (workstation gcloud ADC), started here if not running.
# Claude planners are refused unless ALLOW_CLAUDE=1 (2026-11-26: experiments do not use Claude Code tokens).
set -uo pipefail
HERE=$(cd "$(dirname "$0")/../../.." && pwd -P)
. "$HERE/tools/_env.sh"
TASK=$1; LEVEL=$2; NAME=$3; PB=${4:-18981}
A2A_CFG=${A2A_CFG:-g1_dex1_gemini_argon.json}
bash "$HERE/tools/g1/a2a/fetch_agent2footact.sh" || exit 3
mss_sync
OUTH=$MSS_MIRROR/out/g1_a2a/$NAME
mkdir -p "$OUTH"
PTYPE=$(python3 -c "import json;print(json.load(open('$HERE/third_party/Agent2FootAct/src/agent2footact/robots/g1_dex1/$A2A_CFG'))['planner']['type'])")
if [ "$PTYPE" = gemini ]; then
  LLM_PORT=${LLM_PORT:-18990}
  if ! (exec 3<>/dev/tcp/127.0.0.1/$LLM_PORT) 2>/dev/null; then
    mkdir -p "$MSS_MIRROR/out/g1_a2a/llm_proxy"
    ( nohup python3 "$HERE/tools/gemini_vertex_proxy.py" --port "$LLM_PORT" --log "$MSS_MIRROR/out/g1_a2a/llm_proxy/gemini_calls.jsonl" \
      > "$MSS_MIRROR/out/g1_a2a/llm_proxy/proxy.log" 2>&1 < /dev/null & )
    for _ in $(seq 60); do (exec 3<>/dev/tcp/127.0.0.1/$LLM_PORT) 2>/dev/null && break; sleep 1; done
  fi
elif [ "${ALLOW_CLAUDE:-0}" != 1 ]; then
  echo "planner $PTYPE uses Claude tokens; set ALLOW_CLAUDE=1 to run it anyway"; exit 3
else
  LLM_PORT=${LLM_PORT:-18996}
fi
(exec 3<>/dev/tcp/127.0.0.1/$LLM_PORT) 2>/dev/null || { echo "LLM endpoint 127.0.0.1:$LLM_PORT not up"; exit 3; }
GPU_SLOTS=${GPU_SLOTS:-1} "$HERE/tools/gpu_slot.sh" docker exec -u isaac-sim -e CODE="$MSS_CTR" ${SPEC:+-e SPEC="$SPEC"} -e VIDEO="${VIDEO:-1}" -e MAX_S="${MAX_S:-95}" \
  -e BASE="${BASE:-fixed}" -e A2A_CFG="$A2A_CFG" -e LLM_PORT="$LLM_PORT" ${CONTROL_HZ:+-e CONTROL_HZ="$CONTROL_HZ"} \
  ${START_POSE:+-e START_POSE="$START_POSE"} -e CAMS="${CAMS:-head,left_wrist,right_wrist}" geniesim4 \
  bash "$MSS_CTR/tools/g1/a2a/episode.sh" "$TASK" "$LEVEL" "$MSS_CTR/out/g1_a2a/$NAME" "$PB"
