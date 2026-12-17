#!/usr/bin/env bash
# One task of a bmkgen manifest_r1pro.json on the R1 Pro with Agent2Act, on a sim host (host mode, no container):
#   manifest_episode.sh <manifest_r1pro.json> <task> <out_dir> <port_base> [gpu]
# Same task file, card, bindings, video cameras and hand config as the plugin's tools/r1pro_episode.sh (the reference
# solution), with episode.sh as the policy side. The robot follows the manifest's end_effector.
# env: SIM, CODE, BMKGEN_CODE, MAP_FROM, MAP_TO, LLM_PORT, BMK_T_MAX_SCALE (default 1), MAX_S, A2A_CFG
set -uo pipefail
MAN=$1; TASK=$2; W=$3; PB=$4; GPU=${5:-0}
SIM=${SIM:?}; CODE=${CODE:?}; BMKGEN_CODE=${BMKGEN_CODE:?}; MAP_FROM=${MAP_FROM:?}; MAP_TO=${MAP_TO:-$SIM/genie_sim_assets}
mkdir -p "$W"
read -r SCENE SPEC CONTRACT PLAN TMAX STANCE < <(/usr/bin/python3.12 "$BMKGEN_CODE/tools/g1_episode_args.py" "$MAN" "$TASK" "$W/bindings.json" "$MAP_FROM" "$MAP_TO")
[ -n "${STANCE:-}" ] || { echo "manifest lookup failed for $TASK" > "$W/preflight_failed"; exit 3; }
eval "$(/usr/bin/python3.12 - "$MAN" "$TASK" <<'PY'
import json, shlex, sys
e = [x for x in json.load(open(sys.argv[1])) if x["task"] == sys.argv[2]][0]
ee = e.get("end_effector") or "wuji"
print("EE=" + shlex.quote(ee))
print("HAND=" + shlex.quote(e.get("hand_cfg") or "configs/r1pro_hand.json"))
print("VCAMS=" + shlex.quote(json.dumps(e["video_cams"]) if e.get("video_cams") else ""))
PY
)"
SCALE=${BMK_T_MAX_SCALE:-1}
MAX_S=${MAX_S:-$(/usr/bin/python3.12 -c "print(int(float('$TMAX') * float('$SCALE')))")}
if [ "$EE" = gripper ]; then
  export ROBOT=r1pro_gripper GRASP=gripper CAMS=${CAMS:-head,right_wrist} HAND_CFG=$CODE/$HAND INTERFACE=$CODE/configs/r1pro_gripper_interface.yaml
  case "$HAND" in *r1pro_gripper_both.json)      # both grippers: the left one is commanded too and its wrist camera is on
    export ROBOT=r1pro_gripper_both CAMS=head,left_wrist,right_wrist INTERFACE=$CODE/configs/r1pro_gripper_both_interface.yaml ;;
  esac
fi
exec "$SIM/bin/geniesim-host-env.sh" env CODE="$CODE" BMK_R1_VIDEO_CAMS="$VCAMS" BMK_GPU="$GPU" BMK_T_MAX_SCALE="$SCALE" \
  SPEC="$SPEC" CONTRACT="$CONTRACT" BINDINGS_FILE="$W/bindings.json" MAX_S="$MAX_S" \
  bash "$CODE/tools/r1pro/a2a/episode.sh" "$TASK" "$SCENE" "$W" "$PB"
