#!/usr/bin/env bash
# 工作站宿主机上跑一个移动版 G2 K03 回合（参考解 ref_cart_drinks.py + 判定钩子 + 录像），用于子测试迭代；正式验证走 P110。
#   tools/kosmo/g2m/local_run.sh <布局 0-4> [mode: full|push|bottle:k|probe] [标签]
#   REF_ARGS="--grip-open 0.0" GRIPPER_FORCE=4 SIM_TIMEOUT=1500 PORT=18998
# 输出 out/kosmo_g2m/<时间>_l<i>_<mode>/：hook/、ref_log.jsonl、sim.log、server.log、video/
set -euo pipefail
. "$(dirname "$0")/../../_env.sh"; mss_sync
I=${1:?布局}; MODE=${2:-full}; TAG=${3:-}
PORT=${PORT:-18998}
HERE=$(cd "$(dirname "$0")/../../.." && pwd)
TASK=g2m_manip_kosmo_cart_drinks_l$I
STAMP=$(date +%Y%m%d-%H%M%S)
REL=out/kosmo_g2m/${STAMP}_l${I}_${MODE//:/}${TAG:+_$TAG}
W=$MSS_CTR/$REL
mkdir -p "$MSS_MIRROR/$REL" && chmod 777 "$MSS_MIRROR/$REL"
BIND=$(python3 -c "import json;print(json.dumps(next(m for m in json.load(open('$HERE/configs/kosmo_g2m/cart_drinks.json')) if m['task']=='$TASK')['bindings']))")
PAT="g2m/ref_cart_drink[s]\\.py.*--port ${PORT}( |\$)"
kill_srv() { docker exec geniesim4 bash -c "ps -eo pid,args | grep -E '$PAT' | awk '{print \$1}' | xargs -r kill" || true; }
kill_srv
docker exec -u isaac-sim -d geniesim4 bash -lc "python3 $MSS_CTR/tools/kosmo/g2m/ref_cart_drinks.py --manifest-task $TASK --mode $MODE --port $PORT \
  --targets-file $W/targets.json --log $W/ref_log.jsonl ${REF_ARGS:-} > $W/server.log 2>&1"
sleep 3
docker exec -u isaac-sim geniesim4 bash -lc "BMK_OUT=$W/hook BMK_SPEC=$MSS_CTR/specs/tasks/K03.yaml BMK_BINDINGS='$BIND' BMK_CARD_END=1 \
  BMK_TARGET_FILE=$W/targets.json ${EXTRA_ENV:-} timeout ${SIM_TIMEOUT:-1500} $MSS_CTR/tools/bmk_bench.sh $TASK \
  --infer-host localhost:$PORT -- --benchmark.instance_ids=0 --benchmark.gripper_drive_max_force=${GRIPPER_FORCE:-4} \
  --benchmark.record=${RECORD:-true} --benchmark.record_video_dir=$W/video --benchmark.output_dir=$W/geniesim \
  --benchmark.pause_physics_during_inference=true --app.headless=true > $W/sim.log 2>&1" || echo "仿真退出码 $?"
kill_srv
echo "== $REL"
D=$(ls -d "$MSS_MIRROR/$REL"/hook/2* 2>/dev/null | tail -1 || true)
[ -n "$D" ] && [ -f "$D/result.json" ] && python3 -c "
import json; r = json.load(open('$D/result.json')); print('判定：', json.dumps(r.get('result'), ensure_ascii=False)[:900]); print('钩子错误：', r.get('errors', [])[:3])"
grep -h 'waypoint_done\|plan_done\|closed' "$MSS_MIRROR/$REL/ref_log.jsonl" 2>/dev/null | cut -c1-260 | tail -40
