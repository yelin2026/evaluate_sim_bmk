#!/usr/bin/env bash
# FROM THE MAC: Agent2FootAct (Agent2Act on the G1; fixed base or BASE=floating) on P110, several episodes in parallel.
#   A2A_CFG = config template in Agent2FootAct robots/g1_dex1 (default g1_dex1_gemini_argon.json); the Agent2FootAct
#   commit pinned in tools/g1/a2a/AGENT2FOOTACT_COMMIT goes to <run>/code/third_party/Agent2FootAct.
#   bash tools/g1/a2a/p110_launch.sh [task] ["L0 L1 L2 L3 L4"] [reps] [max_parallel]
#   CODE_FROM=head: ship `git archive HEAD` instead of the working tree (default worktree, CODE_VERSION gets +local)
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
A2A_CFG=${A2A_CFG:-g1_dex1_gemini_argon.json}; BASE=${BASE:-fixed}
A2F_REPO=/home/yelin/codes/Agent2FootAct
A2F_COMMIT=$(ssh "$WS" "tr -d ' \n' < $REPO/tools/g1/a2a/AGENT2FOOTACT_COMMIT")
TAG=$(ssh "$WS" "git -C $A2F_REPO show $A2F_COMMIT:src/agent2footact/robots/g1_dex1/$A2A_CFG | python3 -c \"import json,sys;p=json.load(sys.stdin)['planner'];print({'claude-opus-5-5':''}.get(p['model'], p['model'].replace('gemini-4-','gem')+'_'))\"")
[ "$BASE" = floating ] && TAG="float_$TAG"
RUN_ID=${RUN_ID:-g1a2a_${TAG}$(date +%Y%m%d_%H%M%S)}   # g1a2a_<date> = Opus 5.5, g1a2a_gemargon_<date> = gemini-4-argon   # RUN_ID=<existing> ONLY="l1_r2 ..." reruns episodes into that run
if [ "${CODE_FROM:-worktree}" = head ]; then   # exactly the committed HEAD (other sessions' uncommitted edits stay out)
  CODE_VER=$(ssh "$WS" "cd $REPO && git rev-parse --short HEAD")
  ssh "$WS" "cd $REPO && git archive --format=tar HEAD" \
    | ssh "$P" "mkdir -p /mnt/data/yelin/sim/runs/$RUN_ID/code && tar -C /mnt/data/yelin/sim/runs/$RUN_ID/code -xf - && echo '$CODE_VER' > /mnt/data/yelin/sim/runs/$RUN_ID/code/CODE_VERSION"
  # git archive leaves submodules empty (tools/g1/sonic.py etc. are symlinks into unitree_g1_loco/): add each one
  # at the commit HEAD pins (genie_sim_maxinsights stays out: P110 has its own genie_sim; SHIP_SUBMODULES=a|b)
  for sm in $(ssh "$WS" "cd $REPO && git ls-tree -r HEAD" | awk -v re="^(${SHIP_SUBMODULES:-unitree_g1_loco})$" '$2=="commit" && $4 ~ re {print $3":"$4}'); do
    ssh "$WS" "git -C $REPO/${sm#*:} archive --prefix=${sm#*:}/ ${sm%%:*}" \
      | ssh "$P" "tar -C /mnt/data/yelin/sim/runs/$RUN_ID/code -xf -"
  done
else
  CODE_VER=$(ssh "$WS" "cd $REPO && echo \$(git rev-parse --short HEAD)\$(git diff --quiet HEAD -- bmk tools configs contracts specs || echo +local)")
  ssh "$WS" "tar --warning=no-file-changed -C $REPO --exclude=.git --exclude=out --exclude=.venv_agent --exclude=__pycache__ -cf - . || [ \$? -eq 1 ]" \
    | ssh "$P" "mkdir -p /mnt/data/yelin/sim/runs/$RUN_ID/code && tar -C /mnt/data/yelin/sim/runs/$RUN_ID/code -xf - && echo '$CODE_VER' > /mnt/data/yelin/sim/runs/$RUN_ID/code/CODE_VERSION"
fi
ssh "$WS" "git -C $A2F_REPO archive $A2F_COMMIT" \
  | ssh "$P" "D=/mnt/data/yelin/sim/runs/$RUN_ID/code/third_party/Agent2FootAct; rm -rf \$D; mkdir -p \$D && tar -C \$D -xf - && echo $A2F_COMMIT > \$D/COMMIT"
ssh "$WS" "tar -C $KOSMO_WS -cf - tasks physics" | ssh "$P" "tar -C /mnt/data/yelin/sim/genie_sim_assets/background/kosmo_appliances -xf - && chown -R 1234:1234 /mnt/data/yelin/sim/genie_sim_assets/background/kosmo_appliances"
ssh "$WS" "cd /home/yelin/codes/genie_sim && git ls-files -m -o --exclude-standard -- source | grep -v __pycache__ | tar -cf - -T -" \
  | ssh "$P" "tar -C /mnt/data/yelin/sim/genie_sim -xf - && chown -R 1234:1234 /mnt/data/yelin/sim/genie_sim/source"
ssh "$P" "mkdir -p /mnt/data/yelin/sim/out/$RUN_ID && ONLY='${ONLY:-}' A2A_CFG=$A2A_CFG BASE=$BASE ${CONTROL_HZ:+CONTROL_HZ=$CONTROL_HZ} ${START_POSE:+START_POSE=$START_POSE} ${SPEC:+SPEC=$SPEC} MAX_S=${MAX_S:-95} nohup bash /mnt/data/yelin/sim/runs/$RUN_ID/code/tools/g1/a2a/p110_batch.sh $RUN_ID $TASK '$LEVELS' $REPS $PAR >> /mnt/data/yelin/sim/out/$RUN_ID/batch.log 2>&1 < /dev/null &"
echo "$RUN_ID"
