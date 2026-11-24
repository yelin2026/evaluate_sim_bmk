#!/usr/bin/env bash
# FROM THE MAC: run a command for this repo on P110 (8x RTX PRO 6000) instead of the shared workstation GPU.
#   bash run_on_p110.sh [--fetch] '<command using $CODE $KOSMO $OUT>'
# 1. takes the CURRENT repo and kosmo task USDs from the GPU workstation (the source of truth; code is
#    edited and committed only there), copies them to P110 (via this Mac: workstation can't reach P110)
# 2. runs the command in the geniesim4 environment on a free P110 GPU (p110_gpu_run.sh)
# 3. --fetch: copies P110's /out of this run back to the workstation repo out/p110/<run_id>/
# Prints the run id; outputs stay on P110 in /mnt/data/yelin/sim/out/<run_id>.
set -euo pipefail
FETCH=0; [ "${1:-}" = "--fetch" ] && { FETCH=1; shift; }
WS=${WS_HOST:-gpu}; P=${P110_HOST:-P110}
REPO=/home/yelin/codes/maxinsights_sim_self
KOSMO_WS=/home/yelin/codes/genie_sim_assets/background/kosmo_appliances
RUN_ID=$(date +%Y%m%d_%H%M%S)_$RANDOM
# other sessions keep writing in the repo: tolerate "file changed as we read it" (tar exit 1)
ssh "$WS" "tar --warning=no-file-changed -C $REPO --exclude=.git --exclude=out --exclude=.venv_agent --exclude=__pycache__ -cf - . || [ \$? -eq 1 ]" \
  | ssh "$P" "mkdir -p /mnt/data/yelin/sim/runs/$RUN_ID/code && tar -C /mnt/data/yelin/sim/runs/$RUN_ID/code -xf -"
# task USDs / plans / layout data are regenerated on the workstation; mirror them (small)
ssh "$WS" "tar -C $KOSMO_WS -cf - tasks genie_g2" | ssh "$P" "tar -C /mnt/data/yelin/sim/genie_sim_assets/background/kosmo_appliances -xf - && chown -R 1234:1234 /mnt/data/yelin/sim/genie_sim_assets/background/kosmo_appliances"
# genie_sim: P110 has a clean checkout of the same commit; mirror the workstation's local changes
# (modified + untracked files under source/, e.g. the kosmo G2 task configs)
ssh "$WS" "cd /home/yelin/codes/genie_sim && git ls-files -m -o --exclude-standard -- source | grep -v __pycache__ | tar -cf - -T -" \
  | ssh "$P" "tar -C /mnt/data/yelin/sim/genie_sim -xf - && chown -R 1234:1234 /mnt/data/yelin/sim/genie_sim/source"
echo "[run_on_p110] run id $RUN_ID" >&2
set +e
ssh "$P" "bash /mnt/data/yelin/sim/runs/$RUN_ID/code/tools/p110/p110_gpu_run.sh $RUN_ID $(printf '%q' "$*")"
rc=$?
set -e
if [ $FETCH = 1 ]; then
  ssh "$P" "tar -C /mnt/data/yelin/sim/out/$RUN_ID -cf - ." | ssh "$WS" "mkdir -p $REPO/out/p110/$RUN_ID && tar -C $REPO/out/p110/$RUN_ID -xf -"
  echo "[run_on_p110] outputs copied to $WS:$REPO/out/p110/$RUN_ID" >&2
fi
echo "$RUN_ID"
exit $rc
