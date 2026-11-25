#!/usr/bin/env bash
# P110 variant of run_all.sh (no GPU-slot queue): runs the tests one after another inside the geniesim4 env.
#   bash run_on_p110.sh --fetch 'bash $CODE/kosmo/physics/p110_all.sh [tests...]'
# JSON results land in $OUT (fetched to the workstation repo out/p110/<run_id>/), log in $OUT/phys.log.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
export PHYS_OUT=${OUT:-/tmp/phys_out}
mkdir -p "$PHYS_OUT"
# each argument is one test: a short name (grasp:cola, cart, microwave:force) or "script.py args..."
[ $# -eq 0 ] && set -- grasp:cola grasp:grape grasp:orange grasp:thermos "grasp_test.py --obj cola --carry --tag carry" "grasp_test.py --obj grape --carry --tag carry" "grasp_test.py --obj orange --carry --tag carry" "grasp_test.py --obj thermos --carry --tag carry" cart microwave:force microwave:gripper
n=0
for t in "$@"; do
  n=$((n + 1))
  echo "=== $t $(date +%T)"
  case $t in
    grasp:*) a=(grasp_test.py --obj "${t#grasp:}") ;;
    cart) a=(cart_test.py) ;;
    microwave:*) a=(microwave_test.py --mode "${t#microwave:}") ;;
    *) a=($t) ;;
  esac
  lg="$PHYS_OUT/$(printf %02d $n)_$(echo "$t" | tr -c 'A-Za-z0-9_.-' _ | cut -c1-60).log"
  /isaac-sim/python.sh "$HERE/${a[0]}" "${a[@]:1}" > "$lg" 2>&1
  rc=$?
  grep -E "^\[phys\]|Traceback|Exception|Error\]|line [0-9]+" "$lg" | grep -v "PxRigidDynamic::set.*kinematic\|session sublayer" | tail -40
  echo "=== end $t rc=$rc $(date +%T)"
done
echo "=== ALL DONE"
