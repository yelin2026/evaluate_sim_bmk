#!/usr/bin/env bash
# FROM THE MAC (BMK7 test validation / baselines): judged G1 episodes on P110, one P110 job (= one GPU slot) per call,
# levels run one after another inside the job.
#   bash val_p110.sh oracle open_microwave|cart_drinks_to_cart <levels> [reps]
#        BMK-2 reference solution (kosmo/oracle_open_microwave.py; K03: kosmo/render_task3.py --mode dry) with the
#        K0x hook attached by tools/kosmo/oracle_judged.py. ORACLE_ARGS go to the oracle (e.g. "--target 40").
#   bash val_p110.sh runner <task> <levels> <hold|flail|done> [reps]
#        G1 runner (tools/g1/run_episode.py) + K0x hook, deliberately failing policy from tools/kosmo/fail_policies.py.
#        RUNNER_ARGS go to the runner (e.g. "--max-s 95 --start-pose=-4.204,-2.777,0").
# <levels>: comma list, e.g. L0,L1 or variants/L4_s0000,variants/L4_s0001 (BMK3 kosmo/splits.yaml).
# Needs run_on_p110.sh next to it (scp gpu:<repo>/tools/p110/run_on_p110.sh). Outputs on P110 /mnt/data/yelin/sim/out/<id>
# and (--fetch) workstation out/p110/<id>/: judged/<level>_r<k>/<stamp>/{result.json,states.jsonl,metrics.json}.
# Container python3 (has isaacsim + jsonschema), not /isaac-sim/python.sh (no jsonschema).
set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE=$1; TASK=$2; LEVELS=$3; shift 3
case $TASK in open_microwave) K=K01;; move_orange_to_table) K=K02;; cart_drinks_to_cart) K=K03;; *) echo "task?"; exit 1;; esac
case $MODE in
  oracle)
    REPS=${1:-1}
    if [ $TASK = open_microwave ]; then
      # base layouts have cached plans; variants are planned in the run (plan written to $OUT)
      # cached plans are made for the default 70 deg target: with ORACLE_ARGS (e.g. --target 40) always plan afresh
      PC=\$CODE/kosmo/oracle_plans/mw_\$L.json; [ -n "${ORACLE_ARGS:-}" ] && PC=/nonexistent
      RUN="P=$PC; [ -f \$P ] || P=\$OUT/plan_\$T.json; \
timeout 1800 python3 \$CODE/tools/kosmo/oracle_judged.py $TASK \$CODE/kosmo/oracle_open_microwave.py \$USD --plan \$P --out \$OUT/oracle_\$T.json ${ORACLE_ARGS:-}"
    else
      RUN="timeout 2400 python3 \$CODE/tools/kosmo/oracle_judged.py $TASK \$CODE/kosmo/render_task3.py \$USD \$OUT/r3_\$T --mode dry ${ORACLE_ARGS:-}"
    fi ;;
  runner)
    POL=$1; REPS=${2:-1}
    RUN="python3 \$CODE/tools/kosmo/fail_policies.py --mode $POL --port \$((18950 + P110_GPU)) > \$OUT/policy_\$T.log 2>&1 & PP=\$!; sleep 2; \
timeout 2400 python3 \$CODE/tools/g1/run_episode.py --task $TASK --level \$L --policy localhost:\$((18950 + P110_GPU)) ${RUNNER_ARGS:-}; kill \$PP 2>/dev/null" ;;
  *) echo "mode?"; exit 1 ;;
esac
CMD="cd \$CODE; export BMK_SPEC=\$CODE/specs/tasks/$K.yaml; echo '$MODE $TASK $LEVELS $* ORACLE_ARGS=${ORACLE_ARGS:-} RUNNER_ARGS=${RUNNER_ARGS:-}' > \$OUT/args.txt; \
for L in ${LEVELS//,/ }; do USD=\$KOSMO/tasks/$TASK/\$L.usda; \
  export BMK_BINDINGS=\$(python3 -m bmk.kosmo_layout bindings --only \$USD); \
  for r in \$(seq 1 $REPS); do T=\$(echo \$L | tr / _)_r\$r; export BMK_OUT=\$OUT/judged/\$T; \
    ($RUN) > \$OUT/run_\$T.log 2>&1; \
    for d in \$BMK_OUT/*/; do python3 -m bmk.kosmo_metrics \$d \$USD > \$d/metrics.json 2> \$d/metrics.err; done; \
    grep -h 'oracle_judged. script\|RESULT_DIR\|^Traceback\|Error:' \$OUT/run_\$T.log | grep -v Warning | tail -4 >> \$OUT/summary.txt; \
    if [ \$(stat -c %s \$OUT/run_\$T.log) -gt 3000000 ]; then tail -c 3000000 \$OUT/run_\$T.log > \$OUT/run_\$T.tail; rm \$OUT/run_\$T.log; fi; \
  done; done"
for try in 1 2 3; do
  bash "${RUN_ON_P110:-$HERE/run_on_p110.sh}" --fetch "$CMD" 2> >(tee /tmp/val_p110_$$.err >&2) && break
  grep -q "run id" /tmp/val_p110_$$.err && break
  echo "[val_p110] launch failed (try $try), retrying in 30 s" >&2; sleep 30
done
rm -f /tmp/val_p110_$$.err
