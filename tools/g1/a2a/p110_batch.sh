#!/usr/bin/env bash
# ON THE P110 HOST: Agent2FootAct (Agent2Act on the G1, BASE=fixed | floating), several episodes in parallel.
#   p110_batch.sh <run_id> <task> "<L0 L1 ...>" <reps> [max_parallel]
# Code must already be in /mnt/data/yelin/sim/runs/<run_id>/code (tools/g1/a2a/p110_launch.sh does that from the Mac).
# Each episode runs tools/g1/a2a/episode.sh in its own ctr container (same container setup as tools/p110/p110_gpu_run.sh)
# on GPUs P110_GPUS (default 0 2 3 6 7; 1/4/5 are other people's), SLOTS_PER_GPU (3) slots per GPU; ports
# 18800 + 20*GPU + 2*slot (Agent2Act) and +1 (bridge). The planner calls the Claude Messages bridge on this host
# 127.0.0.1:18996 (tools/claude_messages_bridge.py with this host's Claude Code token), started here if not running;
# with a Gemini config (planner type gemini, e.g. A2A_CFG=g1_dex1_gemini_argon.json) it calls the Vertex AI proxy
# tools/gemini_vertex_proxy.py on 127.0.0.1:18990 instead (gcloud application-default credentials of this host),
# started here if not running, calls logged to <run>/gemini_calls.jsonl.
# Outputs: /mnt/data/yelin/sim/out/<run_id>/g1a2a_<task>_<l>_r<k>/ (see episode.sh), batch.log, run_config.json.
# Rerun some episodes of an existing run: ONLY="l1_r2 l3_r2" (episodes not listed are skipped; an existing output
# dir of a listed episode is moved to <run>/quota_truncated/ first); run_config goes to run_config.rerun<epoch>.json.
set -uo pipefail
RUN_ID=$1; TASK=$2; LEVELS=$3; REPS=$4; PAR=${5:-${MAX_PARALLEL:-3}}
SIM=/mnt/data/yelin/sim
ROOTFS=/mnt/data/yelin/geniesim4/rootfs
CODE_HOST=$SIM/runs/$RUN_ID/code
OUTB=$SIM/out/$RUN_ID
GPUS=${P110_GPUS:-"0 2 3 6 7"}
SLOTS=${SLOTS_PER_GPU:-3}
MAX_USED_MB=${MAX_USED_MB:-70000}
EP_TIMEOUT=${EP_TIMEOUT:-14400}    # wall seconds per episode (90 s of sim at ~1 decision / 1.5 sim s / 60-190 s)
mkdir -p "$OUTB" "$SIM/cache/kit" "$SIM/cache/ov" "$SIM/cache/nv" "$SIM/locks"
chown 1234:1234 "$OUTB" "$SIM/cache/kit" "$SIM/cache/ov" "$SIM/cache/nv"
A2A_CFG=${A2A_CFG:-g1_dex1_gemini_argon.json}; BASE=${BASE:-fixed}
# judge spec of the task (episode.sh defaults to K01, whose \$mw binding fails on the other tasks)
case $TASK in open_microwave) DEF_SPEC=specs/tasks/K01.yaml;; move_orange_to_table) DEF_SPEC=specs/tasks/K02.yaml;;
  cart_drinks_to_cart) DEF_SPEC=specs/tasks/K03.yaml;; *) DEF_SPEC=specs/tasks/K01.yaml;; esac
SPEC=${SPEC:-$DEF_SPEC}
A2F_HOST=$CODE_HOST/third_party/Agent2FootAct
A2F_CFG=$A2F_HOST/src/agent2footact/robots/g1_dex1/$A2A_CFG
[ -f "$A2F_CFG" ] || { echo "[g1batch] Agent2FootAct config $A2A_CFG not found under $A2F_HOST"; exit 3; }
PTYPE=$(/usr/bin/python3.11 -c "import json;print(json.load(open('$A2F_CFG'))['planner']['type'])")
RC=$OUTB/run_config.json; [ -e "$RC" ] && RC=$OUTB/run_config.rerun$(date +%s).json
cat > "$RC" <<JSON
{"run_id": "$RUN_ID", "policy": "a2a", "planner_stack": "Agent2FootAct", "agent2footact_commit": "$(cat "$A2F_HOST/COMMIT" 2>/dev/null)",
 "robot": "$([ "$BASE" = floating ] && echo g1_dex1_floating || echo g1_dex1_base_fix)", "base": "$BASE",
 "pre_run": $([ "$BASE" = fixed ] && echo true || echo false), "task": "$TASK", "levels": "$LEVELS", "reps": $REPS,
 "a2a_config": "$A2A_CFG", "spec": "$SPEC", "planner": $(/usr/bin/python3.11 -c "import json;p=json.load(open('$A2F_CFG'))['planner'];print(json.dumps({k:p.get(k) for k in ('type','model','reasoning_effort')}))"),
 "start_pose": "${START_POSE:-$([ "$BASE" = floating ] && echo layout || echo oracle)}", "control_hz": "${CONTROL_HZ:-default}", "cams": "${CAMS:-head,left_wrist,right_wrist}",
 "max_s": ${MAX_S:-95}, "gpus": "$GPUS", "slots_per_gpu": $SLOTS, "max_parallel": $PAR, "episode_timeout_s": $EP_TIMEOUT,
 "manifest": "configs/kosmo_g1/a2a_manifest.json", "only": "${ONLY:-}", "code_version": "$(cat "$CODE_HOST/CODE_VERSION" 2>/dev/null)", "started": $(date +%s)}
JSON
echo "[g1batch] run $RUN_ID: $TASK levels [$LEVELS] x $REPS, $PAR in parallel, GPUs $GPUS, base $BASE, Agent2FootAct $(cat "$A2F_HOST/COMMIT" 2>/dev/null | cut -c1-7)"
if [ "$PTYPE" = gemini ]; then
  LLM_PORT=${LLM_PORT:-18990}
  if ! (exec 3<>/dev/tcp/127.0.0.1/$LLM_PORT) 2>/dev/null; then
    # in a subshell so the proxy is not one of this shell's jobs (n_running below counts jobs as episodes)
    ( nohup /usr/bin/python3.11 "$CODE_HOST/tools/gemini_vertex_proxy.py" --port $LLM_PORT --log "$OUTB/gemini_calls.jsonl" \
      > "$OUTB/gemini_proxy.log" 2>&1 < /dev/null & echo $! > "$OUTB/gemini_proxy.pid" )
    for _ in $(seq 60); do (exec 3<>/dev/tcp/127.0.0.1/$LLM_PORT) 2>/dev/null && break; sleep 1; done
  fi
  (exec 3<>/dev/tcp/127.0.0.1/$LLM_PORT) 2>/dev/null || { echo "[g1batch] Gemini proxy not up"; cat "$OUTB/gemini_proxy.log"; exit 3; }
else
  LLM_PORT=${LLM_PORT:-18996}
  if ! (exec 3<>/dev/tcp/127.0.0.1/$LLM_PORT) 2>/dev/null; then
    mkdir -p "$OUTB/bridge"
    ( nohup /usr/bin/python3.11 "$CODE_HOST/tools/claude_messages_bridge.py" --port $LLM_PORT --work "$OUTB/bridge" \
      --log "$OUTB/bridge_calls.jsonl" > "$OUTB/bridge.log" 2>&1 < /dev/null & echo $! > "$OUTB/bridge.pid" ); sleep 2
  fi
  (exec 3<>/dev/tcp/127.0.0.1/$LLM_PORT) 2>/dev/null || { echo "[g1batch] Messages bridge not up"; exit 3; }
fi
echo "[g1batch] planner $PTYPE via 127.0.0.1:$LLM_PORT"

run_one() {   # $1 level $2 rep
  local lv=$1 rep=$2 name
  name=g1a2a_${TASK}_$(echo "$lv" | tr 'L' 'l')_r$rep
  while true; do
    for g in $GPUS; do
      used=$(nvidia-smi -i "$g" --query-gpu=memory.used --format=csv,noheader,nounits | tr -d ' ')
      [ "${used:-99999}" -lt "$MAX_USED_MB" ] || continue
      for k in $(seq 0 $((SLOTS - 1))); do
        exec {fd}>"$SIM/locks/gpu${g}_g1a2a${k}.lock"
        if flock -n $fd; then
          local pb=$((18800 + 20 * g + 2 * k))
          echo "[g1batch] $name -> GPU $g slot $k ports $pb/$((pb + 1)) $(date +%T)"
          ENVS=()
          while IFS= read -r e; do ENVS+=(--env "$e"); done < <(/usr/bin/python3.11 -c \
            "import json;[print(e) for e in json.load(open('/mnt/data/yelin/geniesim4/config.json'))['config']['Env']]")
          ctr -n default run --rm --net-host --rlimit-nofile 65535:65535 --runc-binary /usr/bin/nvidia-container-runtime --rootfs \
            "${ENVS[@]}" --env NVIDIA_VISIBLE_DEVICES="$g" --env NVIDIA_DRIVER_CAPABILITIES=all --env P110_GPU="$g" \
            --env CODE=/code --env KOSMO=/geniesim_assets/background/kosmo_appliances --env OUT=/out \
            --env A2A_CFG="$A2A_CFG" --env BASE="$BASE" ${START_POSE:+--env START_POSE="$START_POSE"} ${CONTROL_HZ:+--env CONTROL_HZ="$CONTROL_HZ"} --env CAMS="${CAMS:-head,left_wrist,right_wrist}" \
            --env MAX_S="${MAX_S:-95}" --env SPEC="$SPEC" --env VIDEO="${VIDEO:-1}" --env LLM_PORT="$LLM_PORT" \
            --mount "type=bind,src=$SIM/genie_sim_assets,dst=/geniesim_assets,options=rbind:rw" \
            --mount "type=bind,src=$SIM/genie_sim,dst=/workspace,options=rbind:rw" \
            --mount "type=bind,src=$CODE_HOST,dst=/code,options=rbind:ro" \
            --mount "type=bind,src=$OUTB,dst=/out,options=rbind:rw" \
            --mount "type=bind,src=$SIM/cache/kit,dst=/isaac-sim/kit/cache,options=rbind:rw" \
            --mount "type=bind,src=$SIM/cache/ov,dst=/home/isaac-sim/.cache/ov,options=rbind:rw" \
            --mount "type=bind,src=$SIM/cache/nv,dst=/home/isaac-sim/.nv,options=rbind:rw" \
            --cwd /tmp "$ROOTFS" "g1a2a_${RUN_ID}_${name}" /usr/local/bin/geniesim-entrypoint bash -lc \
            "bash /code/tools/g1/a2a/episode.sh $TASK $lv /out/$name $pb $(( $(date +%s) + EP_TIMEOUT ))" \
            > "$OUTB/$name.ctr.log" 2>&1 < /dev/null
          echo "[g1batch] $name finished (rc $?) $(date +%T)"
          exec {fd}>&-
          return
        fi
        exec {fd}>&-
      done
    done
    sleep 20
  done
}

# episodes of this run in flight: this shell's own jobs, or the run's running containers if more (a second
# batch on the same run, e.g. with ONLY=..., then also counts the first batch's episodes)
n_running() {
  local j c
  j=$(jobs -rp | wc -l)
  c=$(ctr -n default task ls 2>/dev/null | grep -c "^g1a2a_${RUN_ID}_")
  echo $(( j > c ? j : c ))
}

# interleave: L0 r1, L1 r1, ..., L4 r1, L0 r2, ... so every layout has a result early
for ((r = 1; r <= REPS; r++)); do
  for lv in $LEVELS; do
    ep=$(echo "$lv" | tr 'L' 'l')_r$r
    if [ -n "${ONLY:-}" ]; then
      case " $ONLY " in *" $ep "*) ;; *) continue ;; esac
      d=$OUTB/g1a2a_${TASK}_$ep
      if [ -e "$d" ]; then mkdir -p "$OUTB/quota_truncated"; mv "$d" "$OUTB/quota_truncated/"; mv "$d.ctr.log" "$OUTB/quota_truncated/" 2>/dev/null; fi
    fi
    while [ "$(n_running)" -ge "$PAR" ]; do sleep 15; done
    run_one "$lv" "$r" < /dev/null &
    sleep 30
  done
done
wait
echo "[g1batch] all done $(date +%T)"
