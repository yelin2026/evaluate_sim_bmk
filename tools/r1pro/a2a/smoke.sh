#!/usr/bin/env bash
# Smoke the R1 Pro被测方 without a model: scripted policy (fake_policy.py) + the real runner, judge and video.
# It proves the robot build, the hands, the cameras and the judge wiring; the model's own behaviour is not tested.
#   smoke.sh <project> <layout> <out_dir> <port> [script]      script: wave (default) | base | still
# env: CODE, ROBOT_USD (default the two-hand build), HAND_CFG, CAMS, BMK_GPU, MAX_S
set -uo pipefail
PROJ=$1; LAYOUT=$2; W=$3; PORT=$4; SCRIPT=${5:-wave}
CODE=${CODE:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)}
ASSETS=${ASSETS:-/geniesim_assets}
ROBOT_USD=${ROBOT_USD:-$ASSETS/robot/galaxea_r1pro/r1pro_wuji_dual.usda}
HAND_CFG=${HAND_CFG:-$CODE/configs/r1pro_dual_wuji.json}
CAMS=${CAMS:-head,right_wrist}
mkdir -p "$W"
eval "$(python3 - "$CODE/configs/bmkgen/$PROJ/manifest.json" "$LAYOUT" "$ASSETS" <<'PY'
import json, shlex, sys
rows = [e for e in json.load(open(sys.argv[1])) if e["layout"].upper() == sys.argv[2].upper()]
if not rows:
    sys.exit("echo 'no such layout'; exit 2")
e = rows[0]
print("\n".join(f"{k}={shlex.quote(str(v))}" for k, v in {
    "TASK": e["task"], "SCENE": f"{sys.argv[3]}/{e['scene_usd']}", "SPEC": e["spec"], "CONTRACT": e["contract"],
    "BINDINGS": json.dumps(e["bindings"], ensure_ascii=False), "CONTROL_HZ": e["control_hz"],
    "MAX_S": round(e["t_max_steps"] / e["control_hz"])}.items()))
PY
)" || exit 2
python3 "$CODE/tools/r1pro/a2a/fake_policy.py" --port "$PORT" --script "$SCRIPT" > "$W/policy.log" 2>&1 &
FP=$!
for _ in $(seq 30); do (exec 3<>/dev/tcp/127.0.0.1/"$PORT") 2>/dev/null && break; sleep 1; done
BMK_OUT="$W/hook" BMK_SPEC="$CODE/$SPEC" BMK_CONTRACT="$CODE/$CONTRACT" BMK_BINDINGS="$BINDINGS" \
  python3 "$CODE/tools/r1pro/run_episode.py" --task "$TASK" --scene "$SCENE" --policy "127.0.0.1:$PORT" \
  --robot-usd "$ROBOT_USD" --hand-cfg "$HAND_CFG" --cams "$CAMS" --depth --control-hz "$CONTROL_HZ" \
  --max-s "${MAX_S_OVERRIDE:-$MAX_S}" --video "$W/video" > "$W/sim.log" 2>&1
echo "sim rc $?" | tee "$W/sim_rc"
kill $FP 2>/dev/null
grep -E "\[fake\]" "$W/policy.log" | head -20
find "$W/hook" -name result.json | head -1 | xargs -r cat
