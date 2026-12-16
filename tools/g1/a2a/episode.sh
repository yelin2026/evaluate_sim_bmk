#!/usr/bin/env bash
# One K01 episode: Opus 5.5 + genie_sim Agent2Act on the Unitree G1 (fixed base, Dex1), judged online.
# Runs INSIDE the geniesim4 environment (workstation container or a P110 ctr container):
#   episode.sh <task> <level> <out_dir> <port_base> [deadline_epoch]
#   env: CODE (repo root), KOSMO (kosmo_appliances dir), A2A_CFG (default g1_dex1_opus55.json),
#        LLM_PORT (LLM endpoint on this host: Claude Messages bridge 18996 for planner type anthropic, the Vertex
#        Gemini proxy tools/gemini_vertex_proxy.py 18990 for type gemini; default by planner type), CAMS (default head,left_wrist,right_wrist),
#        MAX_S (default 65), VIDEO=1 (save third-person + head frames), START_POSE ("x,y,yaw" or "oracle" = BMK2
#        reference stance from kosmo/oracle_plans/mw_<L>.json, default; "layout" = the task file's pose)
#   generated tasks (generative-sim-bmk, not kosmo): SCENE (task USD, run_episode.py --scene), BINDINGS_FILE (judge
#        bindings json instead of bmk.kosmo_layout), CONTRACT (BMK_CONTRACT); START_POSE then defaults to "layout"
# Processes: Agent2Act serve_llm.py on port_base (CoRobot), tools/g1/a2a/g1_a2a_bridge.py on port_base+1
# (g1-bmk/0.1), tools/g1/run_episode.py as the client. Outputs in <out_dir>:
#   hook/<run>/ (result.json, states.jsonl ... from the judge hook), sim.log, server.log, bridge.log,
#   bridge.jsonl (one line per decision), agent2act.jsonl + agent2act.trace/, a2a_config.json, bindings.json,
#   video/ (png frames), start_epoch, end_epoch, sim_rc, episode.json
set -uo pipefail
TASK=$1; LEVEL=$2; W=$3; PB=$4; DEADLINE=${5:-0}
CODE=${CODE:?}; KOSMO=${KOSMO:-/geniesim_assets/background/kosmo_appliances}
A2A_CFG=${A2A_CFG:-g1_dex1_gemini_argon.json}; LLM_PORT=${LLM_PORT:-}
BASE=${BASE:-fixed}                                   # fixed | floating (walking G1, SONIC; Agent2FootAct legged parts)
CONTROL_HZ=${CONTROL_HZ:-$([ "$BASE" = floating ] && echo 25 || echo 30)}
# floating starts where the task file puts the robot (aisle start); fixed uses the BMK2 reference stance
CAMS=${CAMS:-head,left_wrist,right_wrist}; MAX_S=${MAX_S:-95}
SCENE=${SCENE:-}; BINDINGS_FILE=${BINDINGS_FILE:-}; CONTRACT=${CONTRACT:-}
START_POSE=${START_POSE:-$([ "$BASE" = floating ] || [ -n "$SCENE" ] && echo layout || echo oracle)}
A2F=${A2F:-$CODE/third_party/Agent2FootAct}           # tools/g1/a2a/fetch_agent2footact.sh puts the pinned commit there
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
[ -f "$A2F/src/agent2footact/__init__.py" ] || { echo "Agent2FootAct missing at $A2F (tools/g1/a2a/fetch_agent2footact.sh)" > "$W/preflight_failed"; exit 3; }
A2F_COMMIT=$(cat "$A2F/COMMIT" 2>/dev/null || echo unknown)
A2F_PY="$A2A_DIR/src:$A2F/src"
FL=(); [ "$BASE" = floating ] && FL=(--floating)
PTYPE=$(python3 -c "import json;print(json.load(open('$A2F/src/agent2footact/robots/g1_dex1/$A2A_CFG'))['planner']['type'])")
[ -n "$LLM_PORT" ] || LLM_PORT=$([ "$PTYPE" = gemini ] && echo 18990 || echo 18996)
PYTHONPATH="$A2F_PY${PYTHONPATH:+:$PYTHONPATH}" /usr/bin/python3.12 -m agent2footact.config --template "$A2A_CFG" --control-hz "$CONTROL_HZ" "${FL[@]}" \
  --llm-port "$LLM_PORT" --out "$W/a2a_config.json" || { echo "a2a config failed" > "$W/preflight_failed"; exit 3; }
cd "$CODE"
if [ -n "$BINDINGS_FILE" ]; then
  cp "$BINDINGS_FILE" "$W/bindings.json" || { echo "bindings file $BINDINGS_FILE missing" > "$W/preflight_failed"; exit 3; }
else
  python3 -m bmk.kosmo_layout bindings --only "${SCENE:-$KOSMO/tasks/$TASK/$LEVEL.usda}" > "$W/bindings.json" || { echo "bindings failed" > "$W/preflight_failed"; exit 3; }
fi
SP=""
if [ "$START_POSE" = oracle ]; then
  SP=$(python3 -c "import json;d=json.load(open('$CODE/kosmo/oracle_plans/mw_$LEVEL.json'));print('%.4f,%.4f,%.2f'%(d['base'][0],d['base'][1],d['yaw']))")
elif [ "$START_POSE" != layout ]; then
  SP=$START_POSE
fi
cat > "$W/episode.json" <<JSON
{"task": "$TASK", "level": "$LEVEL", "track": "${TRACK:-}", "robot": "$([ "$BASE" = floating ] && echo g1_dex1_floating || echo g1_dex1_base_fix)",
 "policy": "agent2footact", "planner_stack": "Agent2FootAct", "agent2footact_commit": "$A2F_COMMIT", "a2a_config": "$A2A_CFG",
 "base": "$BASE", "control_hz": $CONTROL_HZ, "pre_run": $([ "$BASE" = fixed ] && echo true || echo false),
 "planner": $(python3 -c "import json;p=json.load(open('$W/a2a_config.json'))['planner'];print(json.dumps({k:p.get(k) for k in ('type','model','endpoint','reasoning_effort')}))"),
 "cams": "$CAMS", "max_s": $MAX_S, "start_pose": "$SP", "start_pose_source": "$START_POSE", "spec": "$SPEC",
 "scene": "$SCENE", "contract": "$CONTRACT",
 "port_base": $PB, "host": "$(hostname)", "gpu": "${P110_GPU:-}"}
JSON
# A 轨（技能轨，12-09）：TRACK=A 时 Agent2Act 换成 tools/g1/a2a/g1_skill_serve.py（Agent2FootAct 的腿式底盘 + g2_agent 的技能，
# SKILL_ROBOT=g1_dex1），环境变量同 G2 的 tools/kosmo/p110_a2a_episode.sh；钩子写定位 / 真值文件（骨盆位姿、夹爪中心），
# 模型宣布完成 / 放弃或技能调用用完时写 POLICY_DONE_FILE，运行器再等 5 仿真秒判定。没有 SKILL_FAST / NAV_FAST（G1 运行器不跳过取图）
SERVE=("$CODE/tools/tracks/a2a_replan_fix.py" -m agent2footact.serve)
if [ "${TRACK:-}" = A ]; then
  SERVE=("$CODE/tools/tracks/a2a_usage_serve.py" "$CODE/tools/tracks/a2a_replan_fix.py" "$CODE/tools/g1/a2a/g1_skill_serve.py")
  export SKILL_ROBOT=g1_dex1 SKILL_URDF="$A2F/src/agent2footact/robots/g1_dex1/g1_dex1_fixed.urdf" \
    SKILL_EVAL_PLUGIN=skill_eval BMK_TARGET_FILE="$W/targets.json" SKILL_LOG="$W/skill_log.jsonl" SKILL_TASK="$TASK" \
    SKILL_HOOK_DIR="$W/hook" SKILL_MANIFEST="${MANIFEST_ABS:-}" SKILL_GT="${SKILL_GT:-}" SKILL_GT_NOISE="${SKILL_GT_NOISE:-}" \
    SKILL_MAX_CALLS=${SKILL_MAX_CALLS:-20} LLM_USAGE_LOG="$W/llm_usage.jsonl" NAV_LOG="$W/nav_log.jsonl" \
    NAV_PLACES=${NAV_PLACES:--} NAV_GOAL_POINT="${NAV_GOAL_POINT:-}"
  if [ "${POLICY_DONE:-1}" = 1 ]; then
    export POLICY_DONE_FILE="$W/policy_done" BMK_POLICY_DONE_FILE="$W/policy_done" BMK_POLICY_DONE_GRACE_S=${POLICY_DONE_GRACE:-5}
    rm -f "$W/policy_done"
  fi
  # 技能轨不用五候选排序（同 G2 的 *_skill.json）
  python3 -c "import json,sys;p=sys.argv[1];c=json.load(open(p));c['ranked_motion_candidates']=False;json.dump(c,open(p,'w'),indent=1)" "$W/a2a_config.json"
  echo "A ${SKILL_GT:--}${SKILL_GT_NOISE:+ noise=$SKILL_GT_NOISE}" > "$W/track"
  echo "- ${NAV_PLACES:--} ${NAV_GOAL_POINT:-} tmax_scale=${BMK_T_MAX_SCALE:-1}" > "$W/nav_scene"
fi
cd "$A2A_DIR"
PYTHONPATH="$A2F_PY:$CODE${PYTHONPATH:+:$PYTHONPATH}" A2A_DIR="$A2A_DIR" nohup /usr/bin/python3.12 "${SERVE[@]}" --config "$W/a2a_config.json" --port "$PB" \
  --log-file "$W/agent2act.jsonl" --trace-dir "$W/agent2act.trace" > "$W/server.log" 2>&1 &
A2A=$!
for _ in $(seq 120); do (exec 3<>/dev/tcp/127.0.0.1/"$PB") 2>/dev/null && break; sleep 1; done
(exec 3<>/dev/tcp/127.0.0.1/"$PB") 2>/dev/null || { echo "Agent2Act not listening on $PB" > "$W/preflight_failed"; tail -20 "$W/server.log" >> "$W/preflight_failed"; kill $A2A; exit 3; }
PYTHONPATH="$A2F_PY${PYTHONPATH:+:$PYTHONPATH}" A2A_SRC="$A2A_DIR/src" nohup /usr/bin/python3.12 -m agent2footact.bridge --port $((PB + 1)) --a2a "127.0.0.1:$PB" \
  --urdf "$A2F/src/agent2footact/robots/g1_dex1/g1_dex1_fixed.urdf" --control-hz "$CONTROL_HZ" "${FL[@]}" \
  --task-name "$TASK" --log "$W/bridge.jsonl" > "$W/bridge.log" 2>&1 &
BR=$!
for _ in $(seq 60); do (exec 3<>/dev/tcp/127.0.0.1/$((PB + 1))) 2>/dev/null && break; sleep 1; done
(exec 3<>/dev/tcp/127.0.0.1/$((PB + 1))) 2>/dev/null || { echo "bridge not listening" > "$W/preflight_failed"; tail -20 "$W/bridge.log" >> "$W/preflight_failed"; kill $A2A $BR; exit 3; }
LEFT=86400; [ "$DEADLINE" -gt 0 ] && LEFT=$(( DEADLINE - $(date +%s) ))
cd "$CODE"
VID=(); [ "${VIDEO:-1}" = 1 ] && VID=(--video "$W/video")
SPA=(); [ -n "$SP" ] && SPA=("--start-pose=$SP")
[ -n "$SCENE" ] && SPA+=(--scene "$SCENE")
[ -n "$CONTRACT" ] && export BMK_CONTRACT="$CONTRACT"
# 本机 Kit 缓存（12-14 起宿主机模式缺省打开，同 G2；BMK_LOCAL_KIT_CACHE=0 关）：tools/kosmo/local_kit_cache.sh；run_episode.py 读 BMK_KIT_ARGS
BMK_KIT_CACHE_TAG=g1 . "$CODE/tools/kosmo/local_kit_cache.sh"
BMK_OUT="$W/hook" BMK_SPEC="$CODE/$SPEC" BMK_BINDINGS="$(cat "$W/bindings.json")" \
  timeout "$LEFT" python3 "$CODE/tools/g1/run_episode.py" --task "$TASK" --level "$LEVEL" --policy "127.0.0.1:$((PB + 1))" \
  --base "$BASE" --control-hz "$CONTROL_HZ" --cams "$CAMS" --depth --max-s "$MAX_S" "${SPA[@]}" "${VID[@]}" > "$W/sim.log" 2>&1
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
