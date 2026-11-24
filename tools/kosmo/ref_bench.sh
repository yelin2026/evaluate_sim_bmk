#!/usr/bin/env bash
# 在工作站宿主机上运行：kosmo 家电店两个任务的参考解回合（tools/kosmo/ref_server.py 读真值闭环），带判定钩子 + 录像。
#   tools/kosmo/ref_bench.sh microwave            # g2op_manip_kosmo_open_microwave，在线判 ART.HINGE.OPEN
#   tools/kosmo/ref_bench.sh thermos              # g2op_manip_kosmo_move_thermos，在线判 PLACE.ON（离线再按链式判 GRASP.OPEN → PLACE.ON）
#   REF_ARGS="--open-deg 60" tools/kosmo/ref_bench.sh microwave   # 参考解参数（失败用例：只开到 60°）
#   tools/kosmo/ref_bench.sh idle-microwave / idle-thermos         # 机器人不动（失败用例）
# 端口 $PORT（缺省 18995）、Genie Sim 输出 /workspace/output/bmk_kosmo、钩子输出 out/runs_kosmo/、录像 out/videos/<时间>_kosmo_<用例>/。
set -euo pipefail
. "$(dirname "$0")/../_env.sh"; mss_sync   # code -> container mirror $MSS_CTR, see tools/_env.sh
CASE=${1:?用法：tools/kosmo/ref_bench.sh microwave|thermos|idle-microwave|idle-thermos}
PORT=${PORT:-18995}
HERE=$(cd "$(dirname "$0")/../.." && pwd)
case $CASE in
  *microwave) TASK=g2op_manip_kosmo_open_microwave; REF=open_microwave
              SPEC=${SPEC:-$MSS_CTR/specs/atoms/ART.HINGE.OPEN.yaml}; BIND=${BIND:-'{"appliance":"Microwave"}'} ;;
  *thermos)   TASK=g2op_manip_kosmo_move_thermos; REF=move_thermos
              SPEC=${SPEC:-$MSS_CTR/specs/atoms/PLACE.ON.yaml}; BIND=${BIND:-'{"obj":"KettleFrontLeft","surface":"kosmo_island.wing_top"}'} ;;
  *) echo "未知用例 $CASE"; exit 1 ;;
esac
[[ $CASE == idle-* ]] && REF=idle
STAMP=$(date +%Y%m%d-%H%M%S)
OUTREL=out/runs_kosmo/${STAMP}_${CASE}
WORK=$MSS_CTR/out/kosmo_work/${STAMP}_${CASE}
mkdir -p "$HERE/out/kosmo_work/${STAMP}_${CASE}" && chmod 777 "$HERE/out/kosmo_work/${STAMP}_${CASE}"
PAT="kosmo/ref_serve[r]\\.py.*--port ${PORT}( |\$)"
kill_srv() { docker exec geniesim4 bash -c "ps -eo pid,args | grep -E '$PAT' | awk '{print \$1}' | xargs -r kill" || true; }
kill_srv
docker exec -u isaac-sim -d geniesim4 bash -lc "python3 $MSS_CTR/tools/kosmo/ref_server.py --task $REF --port $PORT \
  --targets-file $WORK/targets.json --log $WORK/ref_log.jsonl ${REF_ARGS:-} > $WORK/server.log 2>&1"
sleep 2
docker exec geniesim4 bash -c "ps -eo args | grep -qE '$PAT'" || { echo "参考解服务没起来："; cat "$HERE/out/kosmo_work/${STAMP}_${CASE}/server.log"; exit 3; }
VID=$MSS_CTR/out/videos/${STAMP}_kosmo_${CASE}
docker exec -u isaac-sim geniesim4 bash -lc "BMK_OUT=$MSS_CTR/$OUTREL BMK_SPEC='$SPEC' BMK_BINDINGS='$BIND' \
  BMK_TARGET_FILE=$WORK/targets.json BMK_STEPOUT_SCALE=${STEPOUT_SCALE:-} ${EXTRA_ENV:-} timeout ${SIM_TIMEOUT:-1500} $MSS_CTR/tools/bmk_bench.sh $TASK \
  --infer-host localhost:$PORT -- --benchmark.instance_ids=0 --benchmark.gripper_drive_max_force=${GRIPPER_FORCE:-4} \
  --benchmark.record=true --benchmark.record_video_dir=$VID --benchmark.output_dir=/workspace/output/bmk_kosmo \
  --benchmark.pause_physics_during_inference=true --app.headless=true > $WORK/sim.log 2>&1" || echo "仿真退出码 $?"
kill_srv
D=$(ls -d "$HERE"/$OUTREL/2* 2>/dev/null | tail -1 || true)
echo "== $CASE ($TASK)  钩子 ${D#$HERE/}  录像 ${VID#$MSS_CTR/}  记录 out/kosmo_work/${STAMP}_${CASE}"
[ -n "$D" ] && [ -f "$D/result.json" ] && python3 -c "
import json; r = json.load(open('$D/result.json')); print('判定：', json.dumps(r.get('result'), ensure_ascii=False)[:600]); print('钩子错误：', r.get('errors', [])[:3])"
grep -h '"waypoint_done"\|plan_done\|closed' "$HERE/out/kosmo_work/${STAMP}_${CASE}/ref_log.jsonl" 2>/dev/null | cut -c1-160 | tail -30
echo "-- Genie Sim 自带检查："
grep -hE "Action \[[A-Za-z]+\].*evt: [34]|SCORE|IKConvergence|Traceback" "$HERE/out/kosmo_work/${STAMP}_${CASE}/sim.log" | sed -E 's/^.*logger.py:[0-9]+\] //' | sort | uniq -c | head -10
