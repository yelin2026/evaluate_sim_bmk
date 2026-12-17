#!/usr/bin/env bash
# One R1 Pro episode: Agent2Act (motion track) driving the Galaxea R1 Pro + two Wuji Hand 2.2 hands, judged online.
# Runs INSIDE the geniesim4 environment (workstation container or a devbox ctr container):
#   episode.sh <task> <scene USD> <out_dir> <port_base> [deadline_epoch]
#   env: CODE (repo root), A2A_CFG (default r1pro_wuji_gemini_argon.json), LLM_PORT (Claude Messages bridge 18996
#        for planner type anthropic, the Vertex Gemini proxy 18990 for gemini; default by planner type),
#        CAMS (default head,left_wrist,right_wrist), MAX_S (default 180), CONTROL_HZ (default 30),
#        GRASP (power | pinch, default power), HAND_CFG (default configs/r1pro_dual_wuji.json),
#        BINDINGS_FILE + CONTRACT + SPEC (judge card), VIDEO=1, BMK_GPU
# Processes: Agent2Act serve_llm.py on port_base (CoRobot), tools/r1pro/a2a/bridge.py on port_base+1
# (r1pro-bmk/0.1), tools/r1pro/run_episode.py as the client. Outputs in <out_dir>:
#   hook/<run>/ (result.json, states.jsonl), sim.log, server.log, bridge.log, bridge.jsonl, a2a_config.json,
#   agent2act.jsonl + agent2act.trace/, video/, start_epoch, end_epoch, sim_rc, episode.json
set -uo pipefail
TASK=$1; SCENE=$2; W=$3; PB=$4; DEADLINE=${5:-0}
CODE=${CODE:?}
ROBOT=${ROBOT:-r1pro_wuji}      # robots/<ROBOT>/ ; r1pro_gripper = the robot's own right parallel gripper
A2A_CFG=${A2A_CFG:-${ROBOT}_gemini_argon.json}; LLM_PORT=${LLM_PORT:-}
CONTROL_HZ=${CONTROL_HZ:-30}; CAMS=${CAMS:-head,left_wrist,right_wrist}; MAX_S=${MAX_S:-180}
GRASP=${GRASP:-power}; HAND_CFG=${HAND_CFG:-$CODE/configs/r1pro_dual_wuji.json}
ROBOT_USD=${ROBOT_USD:-}      # two-hand build for a task file written for one hand
SPEC=${SPEC:-}; BINDINGS_FILE=${BINDINGS_FILE:-}; CONTRACT=${CONTRACT:-}
A2A_DIR=${A2A_DIR:-/workspace/source/agent2act}
A2A=$CODE/tools/r1pro/a2a
URDF=${URDF:-$A2A/robots/$ROBOT/$ROBOT.urdf}
INTERFACE=${INTERFACE:-$CODE/configs/r1pro_interface.yaml}
mkdir -p "$W"
date +%s > "$W/start_epoch"
# ports must be free: a stale server on the port would answer for another episode
busy() { (exec 3<>/dev/tcp/127.0.0.1/"$1") 2>/dev/null; }
for _ in 1 2 3 4 5; do
  if busy "$PB" || busy $((PB + 1)); then echo "port $PB/$((PB + 1)) busy, trying $((PB + 100))" >> "$W/ports.log"; PB=$((PB + 100)); else break; fi
done
if busy "$PB" || busy $((PB + 1)); then echo "no free port pair" > "$W/preflight_failed"; exit 3; fi
[ -f "$URDF" ] || { echo "kinematics URDF missing: $URDF (tools/r1pro/a2a/make_r1pro_urdf.py)" > "$W/preflight_failed"; exit 3; }
[ -f "$HAND_CFG" ] || { echo "hand config missing: $HAND_CFG (tools/r1pro/make_dual_hand_cfg.py)" > "$W/preflight_failed"; exit 3; }
PTYPE=$(python3 -c "import json;print(json.load(open('$A2A/robots/$ROBOT/$A2A_CFG'))['planner']['type'])") || {
  echo "no template $A2A_CFG" > "$W/preflight_failed"; exit 3; }
[ -n "$LLM_PORT" ] || LLM_PORT=$([ "$PTYPE" = gemini ] && echo 18990 || echo 18996)
python3 "$A2A/config.py" --robot "$ROBOT" --template "$A2A_CFG" --control-hz "$CONTROL_HZ" --llm-port "$LLM_PORT" \
  --urdf "$URDF" --out "$W/a2a_config.json" || { echo "a2a config failed" > "$W/preflight_failed"; exit 3; }
cat > "$W/episode.json" <<JSON
{"task": "$TASK", "robot": "$ROBOT", "policy": "agent2act", "planner_stack": "Agent2Act (motion)",
 "a2a_config": "$A2A_CFG", "control_hz": $CONTROL_HZ, "grasp": "$GRASP", "torso_ready": "${TORSO_READY:-}", "cams": "$CAMS", "max_s": $MAX_S,
 "planner": $(python3 -c "import json;p=json.load(open('$W/a2a_config.json'))['planner'];print(json.dumps({k:p.get(k) for k in ('type','model','endpoint','reasoning_effort')}))"),
 "scene": "$SCENE", "spec": "$SPEC", "contract": "$CONTRACT", "urdf": "$URDF", "hand_cfg": "$HAND_CFG",
 "arc": "${A2A_ARC:-1}", "port_base": $PB, "host": "$(hostname)", "gpu": "${BMK_GPU:-}"}
JSON
cd "$A2A_DIR"
export A2A_ARC=${A2A_ARC:-1}     # arc motion (tools/tracks/a2a_arc.py); 0 = without it, as before 2026-12-16
PYTHONPATH="$A2A_DIR/src${PYTHONPATH:+:$PYTHONPATH}" nohup /usr/bin/python3.12 "$CODE/tools/tracks/a2a_usage_serve.py" \
  "$CODE/tools/tracks/a2a_replan_fix.py" "$A2A/torso.py" "$A2A_DIR/scripts/serve_llm.py" --config "$W/a2a_config.json" --port "$PB" \
  --log-file "$W/agent2act.jsonl" --trace-dir "$W/agent2act.trace" > "$W/server.log" 2>&1 &
SRV=$!
for _ in $(seq 120); do busy "$PB" && break; sleep 1; done
busy "$PB" || { echo "Agent2Act not listening on $PB" > "$W/preflight_failed"; tail -20 "$W/server.log" >> "$W/preflight_failed"; kill $SRV; exit 3; }
PYTHONPATH="$A2A_DIR/src${PYTHONPATH:+:$PYTHONPATH}" A2A_SRC="$A2A_DIR/src" nohup /usr/bin/python3.12 "$A2A/bridge.py" \
  --port $((PB + 1)) --a2a "127.0.0.1:$PB" --urdf "$URDF" --control-hz "$CONTROL_HZ" --grasp "$GRASP" \
  --robot-type "$ROBOT" --torso-ready "${TORSO_READY:-}" --task-name "$TASK" --log "$W/bridge.jsonl" > "$W/bridge.log" 2>&1 &
BR=$!
for _ in $(seq 60); do busy $((PB + 1)) && break; sleep 1; done
busy $((PB + 1)) || { echo "bridge not listening" > "$W/preflight_failed"; tail -20 "$W/bridge.log" >> "$W/preflight_failed"; kill $SRV $BR; exit 3; }
LEFT=86400; [ "$DEADLINE" -gt 0 ] && LEFT=$(( DEADLINE - $(date +%s) ))
cd "$CODE"
VID=(); [ "${VIDEO:-1}" = 1 ] && VID=(--video "$W/video" ${VIDEO_CAMS:+--video-cams "$VIDEO_CAMS"} ${VIDEO_SIZE:+--video-size "$VIDEO_SIZE"})
RU=(); [ -n "$ROBOT_USD" ] && RU=(--robot-usd "$ROBOT_USD")
[ -n "$CONTRACT" ] && export BMK_CONTRACT="$CONTRACT"
[ -n "$BINDINGS_FILE" ] && export BMK_BINDINGS="$(cat "$BINDINGS_FILE")"
[ -n "$SPEC" ] && export BMK_SPEC="$SPEC"
BMK_OUT="$W/hook" timeout "$LEFT" python3 "$CODE/tools/r1pro/run_episode.py" --task "$TASK" --scene "$SCENE" \
  --policy "127.0.0.1:$((PB + 1))" --control-hz "$CONTROL_HZ" --cams "$CAMS" --depth --max-s "$MAX_S" \
  --hand-cfg "$HAND_CFG" --interface "$INTERFACE" "${RU[@]}" "${VID[@]}" > "$W/sim.log" 2>&1
echo $? > "$W/sim_rc"
date +%s > "$W/end_epoch"
kill $BR $SRV 2>/dev/null
# png frames -> a preview mp4 per camera. The frames stay: the joined third-person + head video is made from them at native
# quality (join_video.py); KEEP_PNG=0 drops them
if [ -d "$W/video" ] && command -v ffmpeg > /dev/null; then
  # devboxes: the image's ffmpeg finds these only through LD_LIBRARY_PATH
  R=${SIM:-}/rootfs/usr/lib/x86_64-linux-gnu
  [ -d "$R/pulseaudio" ] && export LD_LIBRARY_PATH="$R/pulseaudio:$R/blas:$R/lapack${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  FPS=$(python3 -c "import json;print(json.load(open('$W/video/frames.json'))['fps'])" 2>/dev/null || echo 10)
  for d in "$W"/video/*/; do
    c=$(basename "$d")
    ffmpeg -loglevel error -y -framerate "$FPS" -i "$d%05d.png" -c:v libx264 -pix_fmt yuv420p -crf 23 "$W/video/$c.mp4" \
      || { echo "video $c: no mp4, the png frames stay in $d" >> "$W/video_failed"; continue; }
    [ "${KEEP_PNG:-1}" = 1 ] || rm -rf "$d"
  done
fi
grep -E "RESULT_DIR|done:" "$W/sim.log" | tail -2
exit 0
