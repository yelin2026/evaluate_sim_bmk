#!/usr/bin/env bash
# ON THE WORKSTATION: G1 Agent2FootAct episodes on the mm-dev4 devbox (4x RTX PRO 6000, host mode), in parallel.
#   bash tools/g1/a2a/devbox_launch.sh "<task>:<level>:<name> ..."
#   e.g. bash tools/g1/a2a/devbox_launch.sh "open_microwave:L0:k01_l0 open_microwave:L1:k01_l1"
# Ships the committed HEAD of this repo (git archive, plus the unitree_g1_loco submodule at the commit HEAD pins)
# and the Agent2FootAct commit pinned in tools/g1/a2a/AGENT2FOOTACT_COMMIT to
#   mm-dev4:$DEV_ROOT/<run_id>/code   (DEV_ROOT default /mnt/training/robot_learning/users/yelin/sim/g1a2a)
# then starts tools/g1/a2a/devbox_batch.sh there in the background (see it for GPUs, ports, Gemini, env).
# env passed through: BASE A2A_CFG MAX_S SPEC GPUS PORTS VIDEO STAGGER_S LLM_PORT; RUN_ID (default g1a2a_dev4_<date>)
# Prints the run id. Progress: ssh mm-dev4 tail -f $DEV_ROOT/<run_id>/batch.log; outputs in <run_id>/out/<name>/.
set -euo pipefail
EPS=$1
DEV=${DEV_HOST:-mm-dev4}
DEV_ROOT=${DEV_ROOT:-/mnt/training/robot_learning/users/yelin/sim/g1a2a}
REPO=$(cd "$(dirname "$0")/../../.." && pwd -P)
A2F_REPO=${A2F_REPO:-$HOME/codes/Agent2FootAct}
RUN_ID=${RUN_ID:-g1a2a_dev4_$(date +%Y%m%d_%H%M%S)}
D=$DEV_ROOT/$RUN_ID
A2F_COMMIT=$(tr -d ' \n' < "$REPO/tools/g1/a2a/AGENT2FOOTACT_COMMIT")
CODE_VER=$(git -C "$REPO" rev-parse --short HEAD)
ssh "$DEV" "mkdir -p $D/code"
git -C "$REPO" archive --format=tar HEAD | ssh "$DEV" "tar -C $D/code -xf - && echo $CODE_VER > $D/code/CODE_VERSION"
# git archive leaves submodules empty; tools/g1/sonic.py etc. are symlinks into unitree_g1_loco/
git -C "$REPO" ls-tree -r HEAD | awk -v re="^(${SHIP_SUBMODULES:-unitree_g1_loco})$" '$2=="commit" && $4 ~ re {print $3":"$4}' |
  while IFS=: read -r sha path; do
    git -C "$REPO/$path" archive --prefix="$path/" "$sha" | ssh "$DEV" "tar -C $D/code -xf -"
  done
git -C "$A2F_REPO" archive "$A2F_COMMIT" \
  | ssh "$DEV" "mkdir -p $D/code/third_party/Agent2FootAct && tar -C $D/code/third_party/Agent2FootAct -xf - && echo $A2F_COMMIT > $D/code/third_party/Agent2FootAct/COMMIT"
PASS=""
for v in BASE A2A_CFG MAX_S SPEC GPUS PORTS VIDEO STAGGER_S LLM_PORT; do
  [ -n "${!v:-}" ] && PASS+="$v=$(printf '%q' "${!v}") "
done
ssh "$DEV" "cd $D && $PASS nohup bash $D/code/tools/g1/a2a/devbox_batch.sh $D $(printf '%q' "$EPS") >> $D/batch.log 2>&1 < /dev/null &"
echo "$RUN_ID"
