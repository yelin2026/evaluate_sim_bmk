#!/usr/bin/env bash
# Run kosmo/physics tests one after another on the GPU workstation (each waits for a shared GPU slot).
#   nohup kosmo/physics/run_all.sh [tests...] > /tmp/bmk1_all.log 2>&1 &
# Each argument is one test: grasp:<obj>, cart, microwave:<force|gripper>, or "script.py args...".
# No arguments = the full set. JSON results are copied to kosmo/physics/results/ by run.sh.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
[ $# -eq 0 ] && set -- grasp:cola grasp:grape grasp:orange grasp:thermos "grasp_test.py --obj cola --carry --tag carry" "grasp_test.py --obj grape --carry --tag carry" "grasp_test.py --obj orange --carry --tag carry" "grasp_test.py --obj thermos --carry --tag carry" cart microwave:force microwave:gripper "g2_gripper_test.py" "g2_gripper_test.py --delta 20" "grasp_test.py --obj orange_fruit" "grasp_test.py --obj orange_fruit --carry --tag carry" "place_test.py --level L0" "place_test.py --level L1" "place_test.py --level L2" "place_test.py --level L3" "place_test.py --level L4"
for t in "$@"; do
  echo "=== $t $(date +%T)"
  case $t in
    grasp:*) a=(grasp_test.py --obj "${t#grasp:}") ;;
    cart) a=(cart_test.py) ;;
    microwave:*) a=(microwave_test.py --mode "${t#microwave:}") ;;
    *) a=($t) ;;
  esac
  "$HERE/run.sh" "${a[@]}" 2>&1 | grep -E "^\[phys\]|Traceback|Exception|Error\]|line [0-9]+" \
    | grep -v "PxRigidDynamic::set.*kinematic\|session sublayer\|tighten mode"
  echo "=== end $t rc=${PIPESTATUS[0]} $(date +%T)"
done
echo "=== ALL DONE"
