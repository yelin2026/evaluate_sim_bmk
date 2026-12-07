#!/usr/bin/env bash
# ON mm-dev4 (host mode, no docker): G1 Agent2FootAct episodes in parallel, one Isaac per lane.
#   devbox_batch.sh <run_dir> "<task>:<level>:<name> ..."
# Code must already be in <run_dir>/code (tools/g1/a2a/devbox_launch.sh on the workstation puts it there).
# Each episode runs tools/g1/a2a/episode.sh under $SIM/bin/geniesim-host-env.sh with BMK_GPU=<gpu> (Isaac pinned via
# active_gpu; CUDA_VISIBLE_DEVICES breaks RTX in host mode) and PYTHONPATH += /workspace/output/pylibs_sonic (SONIC
# onnxruntime). Lanes = PORTS (Agent2Act on p, bridge on p+1; G1 A2A range 18979-18988); GPUs = GPUS or the cards
# using < 2 GB at start, round-robin over lanes. Starts are staggered (STAGGER_S, default 30 s: the devbox has a
# hidden pid limit of 7500 that concurrent Kit starts can hit).
# Gemini: tools/vertex_gemini_proxy.py --token-file /home/dev/.config/vertex/token (short-lived token pushed by the
# workstation; no long-lived credentials here) on 127.0.0.1:${LLM_PORT:-18992}, started here if not running.
# env: BASE (floating), A2A_CFG (g1_dex1_gemini_argon.json), MAX_S (default per task: K01 90, K02 180, K03 300),
#      SPEC (default per task), GPUS, PORTS, VIDEO (1), STAGGER_S
#      MANIFEST (path relative to the code dir): a generated G1 manifest (generative-sim-bmk, source
#      "generative-sim-bmk"): each "<task>:<level>:<name>" is looked up there (task + layout) and its scene_usd, spec,
#      bindings, contract and t_max_steps / control_hz replace the kosmo defaults (episode.sh SCENE / BINDINGS_FILE / CONTRACT);
#      precedence: explicit SPEC / MAX_S env > manifest > the per-task defaults below
# Outputs: <run_dir>/out/<name>/ (see episode.sh), <run_dir>/batch.log, <run_dir>/out/gemini_calls.jsonl
set -uo pipefail
RUN=$1; EPS=$2
SIM=/mnt/training/robot_learning/users/yelin/sim
CODE=$RUN/code; OUTB=$RUN/out
mkdir -p "$OUTB" "$RUN/locks"
BASE=${BASE:-floating}; A2A_CFG=${A2A_CFG:-g1_dex1_gemini_argon.json}; LLM_PORT=${LLM_PORT:-18992}
read -r -a PORTS <<< "${PORTS:-18979 18981 18983 18985 18987}"
read -r -a GPUS <<< "${GPUS:-$(nvidia-smi --query-gpu=index,memory.used --format=csv,noheader,nounits | awk -F', ' '$2 < 2000 {printf "%s ", $1}')}"
[ ${#GPUS[@]} -gt 0 ] || { echo "[dev4batch] no free GPU"; exit 3; }
busy() { (exec 3<>/dev/tcp/127.0.0.1/"$1") 2>/dev/null; }
echo "[dev4batch] run $RUN, base $BASE, cfg $A2A_CFG, lanes ${PORTS[*]}, GPUs ${GPUS[*]}, code $(cat "$CODE/CODE_VERSION" 2>/dev/null), Agent2FootAct $(cut -c1-7 "$CODE/third_party/Agent2FootAct/COMMIT" 2>/dev/null)"
if ! busy "$LLM_PORT"; then
  TOK=/home/dev/.config/vertex/token
  [ -s "$TOK" ] || { echo "[dev4batch] no Vertex token at $TOK"; exit 3; }
  ( nohup /usr/bin/python3.12 "$CODE/tools/vertex_gemini_proxy.py" --port "$LLM_PORT" --token-file "$TOK" \
      --project "$(cat /home/dev/.config/vertex/token.project)" --log "$OUTB/gemini_calls.jsonl" \
      > "$OUTB/gemini_proxy.log" 2>&1 < /dev/null & echo $! > "$OUTB/gemini_proxy.pid" )
  for _ in $(seq 30); do busy "$LLM_PORT" && break; sleep 1; done
fi
busy "$LLM_PORT" || { echo "[dev4batch] Gemini proxy not up on $LLM_PORT"; cat "$OUTB/gemini_proxy.log"; exit 3; }

run_one() {   # $1 task $2 level $3 name $4 lane
  local task=$1 lv=$2 name=$3 k=$4 spec maxs
  local pb=${PORTS[$k]} g=${GPUS[$((k % ${#GPUS[@]}))]}
  case $task in open_microwave) spec=K01; maxs=90;; move_orange_to_table) spec=K02; maxs=180;;
    cart_drinks_to_cart) spec=K03; maxs=300;; *) spec=K01; maxs=95;; esac
  local gen=() specp="${SPEC:-specs/tasks/$spec.yaml}"
  if [ -n "${MANIFEST:-}" ]; then
    local kv
    kv=$(/usr/bin/python3.12 - "$CODE/$MANIFEST" "$task" "$lv" "$OUTB/$name.bindings.json" <<'PY'
import json, sys
man, task, lv, bf = sys.argv[1:5]
e = next((x for x in json.load(open(man)) if x["task"] == task and x.get("layout") == lv), None)
if e is None:
    sys.exit(f"{task} {lv} not in {man}")
json.dump(e.get("bindings") or {}, open(bf, "w"))
hz = float(e.get("control_hz") or 25.0)
print(f"/geniesim_assets/{e['scene_usd']}\t{e['spec']}\t{e.get('contract', '')}\t{int(round(float(e['t_max_steps']) / hz))}")
PY
) || { echo "[dev4batch] $name: $kv"; return; }
    local sc sp ct mx
    IFS=$'\t' read -r sc sp ct mx <<< "$kv"
    specp=${SPEC:-$sp}; maxs=$mx
    gen=(SCENE="$sc" BINDINGS_FILE="$OUTB/$name.bindings.json")
    [ -n "$ct" ] && gen+=(CONTRACT="$CODE/$ct")
  fi
  echo "[dev4batch] $name ($task $lv) -> GPU $g ports $pb/$((pb + 1)) $(date +%T)"
  "$SIM/bin/geniesim-host-env.sh" env BMK_GPU="$g" CODE="$CODE" BASE="$BASE" A2A_CFG="$A2A_CFG" LLM_PORT="$LLM_PORT" \
    SPEC="$specp" MAX_S="${MAX_S:-$maxs}" VIDEO="${VIDEO:-1}" "${gen[@]}" \
    bash -c 'export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}/workspace/output/pylibs_sonic"
             export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$GENIESIM_ROOTFS/usr/lib/x86_64-linux-gnu/pulseaudio:$GENIESIM_ROOTFS/usr/lib/x86_64-linux-gnu/blas:$GENIESIM_ROOTFS/usr/lib/x86_64-linux-gnu/lapack"
             exec bash "$0" "$@"' \
    "$CODE/tools/g1/a2a/episode.sh" "$task" "$lv" "$OUTB/$name" "$pb" > "$OUTB/$name.log" 2>&1
  # (PYTHONPATH is appended inside the host env: geniesim-host-env.sh puts its sitecustomize dir there; the rootfs
  #  ffmpeg needs libraries from the pulseaudio / blas / lapack subdirs to encode the episode videos)
  echo "[dev4batch] $name finished (rc $?) $(date +%T): $(grep -E 'done:' "$OUTB/$name/sim.log" 2>/dev/null | tail -1 | cut -c1-200)"
}

i=0; n=${#PORTS[@]}
for ep in $EPS; do
  IFS=: read -r task lv name <<< "$ep"
  while true; do   # first lane whose lock is free
    for k in $(seq 0 $((n - 1))); do
      exec {fd}>"$RUN/locks/lane$k.lock"
      if flock -n $fd; then
        [ $i -gt 0 ] && sleep "${STAGGER_S:-30}"
        ( run_one "$task" "$lv" "$name" "$k"; flock -u $fd ) &
        exec {fd}>&-
        i=$((i + 1)); continue 3
      fi
      exec {fd}>&-
    done
    sleep 20
  done
done
wait
echo "[dev4batch] all done $(date +%T)"
