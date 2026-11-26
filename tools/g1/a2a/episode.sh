#!/usr/bin/env bash
# One K01 episode: Opus 5.5 + genie_sim Agent2Act on the Unitree G1 (fixed base, Dex1), judged online.
# Runs INSIDE the geniesim4 environment (workstation container or a P110 ctr container):
#   episode.sh <task> <level> <out_dir> <port_base> [deadline_epoch]
#   env: CODE (repo root), KOSMO (kosmo_appliances dir), A2A_CFG (default g1_dex1_opus55.json),
#        LLM_PORT (LLM endpoint on this host: Claude Messages bridge 18996 for planner type anthropic, the Vertex
#        Gemini proxy tools/gemini_vertex_proxy.py 18990 for type gemini; default by planner type), CAMS (default head,left_wrist,right_wrist),
#        MAX_S (default 65), VIDEO=1 (save third-person + head frames), START_POSE ("x,y,yaw" or "oracle" = BMK2
#        reference stance from kosmo/oracle_plans/mw_<L>.json, default; "layout" = the task file's pose)
# Processes: Agent2Act serve_llm.py on port_base (CoRobot), tools/g1/a2a/g1_a2a_bridge.py on port_base+1
# (g1-bmk/0.1), tools/g1/run_episode.py as the client. Outputs in <out_dir>:
#   hook/<run>/ (result.json, states.jsonl ... from the judge hook), sim.log, server.log, bridge.log,
#   bridge.jsonl (one line per decision), agent2act.jsonl + agent2act.trace/, a2a_config.json, bindings.json,
#   video/ (png frames), start_epoch, end_epoch, sim_rc, episode.json
set -uo pipefail
TASK=$1; LEVEL=$2; W=$3; PB=$4; DEADLINE=${5:-0}
CODE=${CODE:?}; KOSMO=${KOSMO:-/geniesim_assets/background/kosmo_appliances}
A2A_CFG=${A2A_CFG:-g1_dex1_opus55.json}; LLM_PORT=${LLM_PORT:-}
CAMS=${CAMS:-head,left_wrist,right_wrist}; MAX_S=${MAX_S:-95}; START_POSE=${START_POSE:-oracle}
SPEC=${SPEC:-specs/tasks/K01.yaml}
A2A_DIR=${A2A_DIR:-/workspace/source/agent2act}
mkdir -p "$W"
date +%s > "$W/start_epoch"
# ports must be free: a stale server on the port would answer for another episode (2026-11-25: three episodes
# talked to a leftover Agent2Act on 18800). Shift by 100 until both PB and PB+1 are free.
busy() { (exec 3<>/dev/tcp/127.0.0.1/"$1") 2>/dev/null; }
for _ in 1 2 3 4 5; do
  if busy "$PB" || busy $((PB + 1)); then echo "port $PB/$((PB + 1)) busy, trying $((PB + 100))" >> "$W/ports.log"; PB=$((PB + 100)); else break; fi
done
if busy "$PB" || busy $((PB + 1)); then echo "no free port pair" > "$W/preflight_failed"; exit 3; fi
cd "$CODE"
python3 - "$CODE" "$A2A_CFG" "$W" "$LLM_PORT" <<'PY'
import json, sys
code, cfg, w, llm = sys.argv[1:5]
c = json.load(open(f"{code}/configs/agent2act/{cfg}"))
c["motion_backend"]["path"] = f"{code}/configs/agent2act/g1_dex1_fixed.urdf"
c["embodiment"]["path"] = f"{code}/configs/agent2act/{c['embodiment']['path']}"
p = c["planner"]
if p["type"] == "gemini":
    p["endpoint"] = f"http://127.0.0.1:{llm or 18990}/v1beta/models/{p['model']}:generateContent"
else:
    p["endpoint"] = f"http://127.0.0.1:{llm or 18996}/v1/messages"
json.dump(c, open(f"{w}/a2a_config.json", "w"), indent=1, ensure_ascii=False)
PY
python3 -m bmk.kosmo_layout bindings --only "$KOSMO/tasks/$TASK/$LEVEL.usda" > "$W/bindings.json" || { echo "bindings failed" > "$W/preflight_failed"; exit 3; }
SP=""
if [ "$START_POSE" = oracle ]; then
  SP=$(python3 -c "import json;d=json.load(open('$CODE/kosmo/oracle_plans/mw_$LEVEL.json'));print('%.4f,%.4f,%.2f'%(d['base'][0],d['base'][1],d['yaw']))")
elif [ "$START_POSE" != layout ]; then
  SP=$START_POSE
fi
cat > "$W/episode.json" <<JSON
{"task": "$TASK", "level": "$LEVEL", "robot": "g1_dex1_base_fix", "policy": "agent2act", "a2a_config": "$A2A_CFG",
 "planner": $(python3 -c "import json;p=json.load(open('$W/a2a_config.json'))['planner'];print(json.dumps({k:p.get(k) for k in ('type','model','endpoint','reasoning_effort')}))"),
 "cams": "$CAMS", "max_s": $MAX_S, "start_pose": "$SP", "start_pose_source": "$START_POSE", "spec": "$SPEC",
 "port_base": $PB, "host": "$(hostname)", "gpu": "${P110_GPU:-}"}
JSON
cd "$A2A_DIR"
PYTHONPATH=src nohup /usr/bin/python3.12 scripts/serve_llm.py --config "$W/a2a_config.json" --port "$PB" \
  --log-file "$W/agent2act.jsonl" --trace-dir "$W/agent2act.trace" > "$W/server.log" 2>&1 &
A2A=$!
for _ in $(seq 120); do (exec 3<>/dev/tcp/127.0.0.1/"$PB") 2>/dev/null && break; sleep 1; done
(exec 3<>/dev/tcp/127.0.0.1/"$PB") 2>/dev/null || { echo "Agent2Act not listening on $PB" > "$W/preflight_failed"; tail -20 "$W/server.log" >> "$W/preflight_failed"; kill $A2A; exit 3; }
A2A_SRC="$A2A_DIR/src" nohup /usr/bin/python3.12 "$CODE/tools/g1/a2a/g1_a2a_bridge.py" --port $((PB + 1)) --a2a "127.0.0.1:$PB" \
  --urdf "$CODE/configs/agent2act/g1_dex1_fixed.urdf" --task-name "$TASK" --log "$W/bridge.jsonl" > "$W/bridge.log" 2>&1 &
BR=$!
for _ in $(seq 60); do (exec 3<>/dev/tcp/127.0.0.1/$((PB + 1))) 2>/dev/null && break; sleep 1; done
(exec 3<>/dev/tcp/127.0.0.1/$((PB + 1))) 2>/dev/null || { echo "bridge not listening" > "$W/preflight_failed"; tail -20 "$W/bridge.log" >> "$W/preflight_failed"; kill $A2A $BR; exit 3; }
LEFT=86400; [ "$DEADLINE" -gt 0 ] && LEFT=$(( DEADLINE - $(date +%s) ))
cd "$CODE"
VID=(); [ "${VIDEO:-1}" = 1 ] && VID=(--video "$W/video")
SPA=(); [ -n "$SP" ] && SPA=("--start-pose=$SP")
BMK_OUT="$W/hook" BMK_SPEC="$CODE/$SPEC" BMK_BINDINGS="$(cat "$W/bindings.json")" \
  timeout "$LEFT" python3 "$CODE/tools/g1/run_episode.py" --task "$TASK" --level "$LEVEL" --policy "127.0.0.1:$((PB + 1))" \
  --cams "$CAMS" --depth --max-s "$MAX_S" "${SPA[@]}" "${VID[@]}" > "$W/sim.log" 2>&1
echo $? > "$W/sim_rc"
date +%s > "$W/end_epoch"
kill $BR $A2A 2>/dev/null
# png frames -> mp4 per camera (third-person, head, wrists), then drop the pngs (about 1 GB per minute of sim)
if [ -d "$W/video" ] && command -v ffmpeg > /dev/null; then
  FPS=$(python3 -c "import json;print(json.load(open('$W/video/frames.json'))['fps'])" 2>/dev/null || echo 15)
  for d in "$W"/video/*/; do
    c=$(basename "$d")
    ffmpeg -loglevel error -y -framerate "$FPS" -i "$d%05d.png" -c:v libx264 -pix_fmt yuv420p -crf 23 "$W/video/$c.mp4" \
      && rm -rf "$d"
  done
fi
grep -E "RESULT_DIR|done:" "$W/sim.log" | tail -2
exit 0
