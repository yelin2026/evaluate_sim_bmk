#!/usr/bin/env bash
# Run one installed BMK layout on the R1 Pro with Agent2Act: reads the package manifest for the spec, contract,
# bindings, scene and time limit, then calls episode.sh.
#   run_bmk.sh <project> <layout> <out_dir> <port_base>
#   project = the manifest dir under configs/bmkgen/ (e.g. galax_grs1_r1pro__grs_table_to_counter)
#   env: everything episode.sh takes (A2A_CFG, GRASP, CAMS, VIDEO, BMK_GPU, ROBOT_USD, CODE)
set -uo pipefail
PROJ=$1; LAYOUT=$2; W=$3; PB=$4
CODE=${CODE:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)}
MAN=$CODE/configs/bmkgen/$PROJ/manifest.json
[ -f "$MAN" ] || { echo "no manifest $MAN (tools/bmk_package.py install first)"; exit 2; }
ASSETS=${ASSETS:-/geniesim_assets}
mkdir -p "$W"
eval "$(python3 - "$MAN" "$LAYOUT" "$ASSETS" <<'PY'
import json, shlex, sys
man, layout, assets = sys.argv[1], sys.argv[2].upper(), sys.argv[3]
rows = [e for e in json.load(open(man)) if e["layout"].upper() == layout]
if not rows:
    sys.exit(f"echo 'no layout {layout} in {man}'; exit 2")
e = rows[0]
out = {"TASK": e["task"], "SCENE": f"{assets}/{e['scene_usd']}", "SPEC": e["spec"], "CONTRACT": e["contract"],
       "BINDINGS": json.dumps(e["bindings"], ensure_ascii=False),
       "MAX_S": str(round(e["t_max_steps"] / e["control_hz"])), "CONTROL_HZ": str(e["control_hz"]),
       "INSTR": e.get("instruction", "")}
print("\n".join(f"{k}={shlex.quote(v)}" for k, v in out.items()))
PY
)" || exit 2
printf '%s' "$BINDINGS" > "$W/bindings.json"
echo "[run_bmk] $PROJ $LAYOUT: $TASK | $INSTR"
BINDINGS_FILE="$W/bindings.json" SPEC="$CODE/$SPEC" CONTRACT="$CODE/$CONTRACT" MAX_S="${MAX_S_OVERRIDE:-$MAX_S}" \
  CONTROL_HZ="${CONTROL_HZ_OVERRIDE:-$CONTROL_HZ}" CODE="$CODE" \
  bash "$CODE/tools/r1pro/a2a/episode.sh" "$TASK" "$SCENE" "$W" "$PB"
