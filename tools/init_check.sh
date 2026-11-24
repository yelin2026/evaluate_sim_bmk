#!/usr/bin/env bash
# 在工作站宿主机上运行：验证前置状态初始化（BMK_INIT=1）在仿真里是否真的做到了。
#   tools/init_check.sh door    # ART.HINGE.CLOSE：门预先打开到 90°，底座站到门前 0.5–0.7 m 并朝向门
#   tools/init_check.sh hold    # PLACE.IN：饮料瓶预先放进右手，底座站到收纳箱前 0.4–0.7 m
# 推理服务只保持两臂不动、按参数开合夹爪（tools/scripted_server.py）；看的是 result.json 的 init / valid，不看任务成败。
set -euo pipefail
. "$(dirname "$0")/_env.sh"; mss_sync   # code -> container mirror $MSS_CTR, see tools/_env.sh
CASE=${1:-door}
case $CASE in
  door)
    TASK=g2op_manip_open_door; SPEC=ART.HINGE.CLOSE
    BIND='{"appliance":"benchmark_door_000"}'
    SRV="--close-at 999 --open-at 999 --end-at 8 --closed 0.0 --open -0.785" ;;
  hold)
    TASK=g2op_manip_take_wrong_item_shelf; SPEC=PLACE.IN
    BIND='{"obj":"benchmark_beverage_bottle_0fe25dfa","container":"storage_bin","hand":"right"}'
    SRV="--close-at 0 --open-at 999 --end-at 8 --closed 0.0 --open -0.785" ;;
  *) echo "未知用例 $CASE"; exit 1 ;;
esac
kill_srv() { docker exec geniesim4 bash -c 'ps -eo pid,args | grep -E "scripted_(grasp_|pick_)?serve[r]\.py.*--port 18999( |$)" | awk "{print \$1}" | xargs -r kill' || true; }
kill_srv
docker exec -u isaac-sim -d geniesim4 bash -lc "python3 $MSS_CTR/tools/scripted_server.py --port 18999 $SRV > /tmp/init_check_srv.log 2>&1"
sleep 2
docker exec -u isaac-sim geniesim4 bash -lc "BMK_INIT=1 BMK_SEED=${BMK_SEED:-0} \
  BMK_SPEC=$MSS_CTR/specs/atoms/$SPEC.yaml BMK_BINDINGS='$BIND' \
  $MSS_CTR/tools/bmk_bench.sh $TASK --infer-host localhost:18999 -- \
  --benchmark.instance_ids=0 --benchmark.record=false --app.headless=true > /tmp/init_check_sim.log 2>&1" || true
kill_srv
D=$(ls -d "$(dirname "$0")"/../out/runs/2*"${TASK#g2op_manip_}" | tail -1)
python3 - "$D" "$CASE" <<'EOF'
import json, sys
d, case = sys.argv[1], sys.argv[2]
r = json.load(open(d + "/result.json"))
init = r.get("init") or {}
print(f"{case}: valid={r.get('valid')} init={init.get('status')}  ({d})")
for a in init.get("applied", []):
    print("  执行", a["op"], a["status"], a.get("reason", ""), {k: v for k, v in a.items() if k in ("base", "set", "pos")})
for s in init.get("steps", []):
    print("  核对", s["op"], s["ok"], s.get("reason", ""))
if r.get("errors"):
    print("  errors:", r["errors"][:5])
EOF
