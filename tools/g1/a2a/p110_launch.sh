#!/usr/bin/env bash
# FROM THE MAC: Opus 5.5 + Agent2Act on the G1 (fixed base) on P110, several episodes in parallel.
#   bash tools/g1/a2a/p110_launch.sh [task] ["L0 L1 L2 L3 L4"] [reps] [max_parallel]
#   rerun: RUN_ID=g1a2a_... ONLY="l1_r2 l2_r2" bash tools/g1/a2a/p110_launch.sh ...  (same task/levels/reps)
# Copies the workstation repo (with CODE_VERSION), the kosmo task USDs and genie_sim's local changes to P110
# (as tools/kosmo/p110_a2a_launch.sh), then starts tools/g1/a2a/p110_batch.sh in the background on P110.
# Prints the run id; progress in P110 /mnt/data/yelin/sim/out/<run_id>/batch.log.
# Report afterwards: bash tools/g1/a2a/p110_report.sh <run_id> (Mac).
set -euo pipefail
TASK=${1:-open_microwave}; LEVELS=${2:-"L0 L1 L2 L3 L4"}; REPS=${3:-2}; PAR=${4:-${MAX_PARALLEL:-3}}
WS=${WS_HOST:-gpu}; P=${P110_HOST:-P110}
REPO=/home/yelin/codes/maxinsights_sim_self
KOSMO_WS=/home/yelin/codes/genie_sim_assets/background/kosmo_appliances
RUN_ID=${RUN_ID:-g1a2a_$(date +%Y%m%d_%H%M%S)}   # RUN_ID=<existing> ONLY="l1_r2 ..." reruns episodes into that run
CODE_VER=$(ssh "$WS" "cd $REPO && echo \$(git rev-parse --short HEAD)\$(git diff --quiet HEAD -- bmk tools configs contracts specs || echo +local)")
ssh "$WS" "tar --warning=no-file-changed -C $REPO --exclude=.git --exclude=out --exclude=.venv_agent --exclude=__pycache__ -cf - . || [ \$? -eq 1 ]" \
  | ssh "$P" "mkdir -p /mnt/data/yelin/sim/runs/$RUN_ID/code && tar -C /mnt/data/yelin/sim/runs/$RUN_ID/code -xf - && echo '$CODE_VER' > /mnt/data/yelin/sim/runs/$RUN_ID/code/CODE_VERSION"
ssh "$WS" "tar -C $KOSMO_WS -cf - tasks physics" | ssh "$P" "tar -C /mnt/data/yelin/sim/genie_sim_assets/background/kosmo_appliances -xf - && chown -R 1234:1234 /mnt/data/yelin/sim/genie_sim_assets/background/kosmo_appliances"
ssh "$WS" "cd /home/yelin/codes/genie_sim && git ls-files -m -o --exclude-standard -- source | grep -v __pycache__ | tar -cf - -T -" \
  | ssh "$P" "tar -C /mnt/data/yelin/sim/genie_sim -xf - && chown -R 1234:1234 /mnt/data/yelin/sim/genie_sim/source"
ssh "$P" "mkdir -p /mnt/data/yelin/sim/out/$RUN_ID && ONLY='${ONLY:-}' A2A_CFG=${A2A_CFG:-g1_dex1_opus55.json} START_POSE=${START_POSE:-oracle} MAX_S=${MAX_S:-95} nohup bash /mnt/data/yelin/sim/runs/$RUN_ID/code/tools/g1/a2a/p110_batch.sh $RUN_ID $TASK '$LEVELS' $REPS $PAR >> /mnt/data/yelin/sim/out/$RUN_ID/batch.log 2>&1 < /dev/null &"
echo "$RUN_ID"
