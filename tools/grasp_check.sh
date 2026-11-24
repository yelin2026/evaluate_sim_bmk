#!/usr/bin/env bash
# 在工作站宿主机上运行：用闭环脚本抓取验证 GRASP.OPEN 判定（take_wrong_item_shelf，左臂抓饮料瓶）。
#   tools/grasp_check.sh ok          # 正常抓起  → 预期 success
#   tools/grasp_check.sh release     # 保持期内松手 → 预期 timeout + slipped（瞬时成功）
#   tools/grasp_check.sh noclose     # 不合爪     → 预期 timeout + grasp_miss / insufficient_lift
# 测试手段：底座平移 0.3 m（该任务底盘固定，瓶子在 0.99 m 外够不着）；钩子把物体 / 夹爪位置写到目标文件供脚本闭环。
set -euo pipefail
. "$(dirname "$0")/_env.sh"; mss_sync   # code -> container mirror $MSS_CTR, see tools/_env.sh
CASE=${1:-ok}
case $CASE in
  ok) EXTRA="" ;;
  release) EXTRA="--release-after 5" ;;
  noclose) EXTRA="--skip-close" ;;
  *) echo "未知用例 $CASE"; exit 1 ;;
esac
OBJ=benchmark_beverage_bottle_0fe25dfa
docker exec geniesim4 bash -c 'ps -eo pid,args | grep -E "scripted_(grasp_|pick_)?serve[r]\.py.*--port 18999( |$)" | awk "{print \$1}" | xargs -r kill' || true
docker exec -u isaac-sim -d geniesim4 bash -lc "python3 $MSS_CTR/tools/scripted_grasp_server.py --target $OBJ --arm left \
  --targets-file /tmp/bmk_targets.json --port 18999 --open -0.785 --closed 0.0 $EXTRA > /tmp/grasp_check.log 2>&1"
sleep 2
docker exec -u isaac-sim geniesim4 bash -lc "rm -f /tmp/bmk_targets.json; \
  BMK_CONTRACT=$MSS_CTR/contracts/placeholder_geniesim.yaml BMK_TEST_BASE_SHIFT=0.3 BMK_TARGET_FILE=/tmp/bmk_targets.json \
  BMK_SPEC=$MSS_CTR/specs/atoms/GRASP.OPEN.yaml BMK_BINDINGS='{\"obj\":\"$OBJ\",\"hand\":\"left\"}' \
  $MSS_CTR/tools/bmk_bench.sh g2op_manip_take_wrong_item_shelf --infer-host localhost:18999 -- \
  --benchmark.instance_ids=0 --benchmark.record=false --app.headless=true > /tmp/grasp_check_sim.log 2>&1" || true
docker exec geniesim4 bash -c 'ps -eo pid,args | grep -E "scripted_(grasp_|pick_)?serve[r]\.py.*--port 18999( |$)" | awk "{print \$1}" | xargs -r kill' || true
D=$(ls -d "$(dirname "$0")"/../out/runs/2*take_wrong_item_shelf | tail -1)
python3 -c "import json,sys; r=json.load(open('$D/result.json'))['result']; print('$CASE:', r['success'], r['end_reason'], r['failure_tags'], r['metrics'])"
