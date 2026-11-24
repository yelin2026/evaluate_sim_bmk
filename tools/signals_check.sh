#!/usr/bin/env bash
# 在工作站宿主机上运行：在 Genie Sim 里制造失败场景，验证 2026-11-23 补的失败标签（新信号 → 标签）。
#   tools/signals_check.sh door_block   # open_door：底座前移 1.0 m 站到门后的扫过区域里，门只开到 30° → blocked_by_robot
#                                       （G2 手臂 / 躯干没有碰撞体，机身碰门产生不了接触，所以靠“底盘在门扫过区域”判）
#   tools/signals_check.sh door_free    # 同上但底座不动 → 不贴 blocked_by_robot；顺带用门扫过区域核对 NAV.ALIGN blocks_door
#   tools/signals_check.sh lost         # 补货任务：橙汁 2–3 s 被挪到机器人身后 2 m 外 → PER.MONITOR lost_track、NAV.SEM wrong_target
#   tools/signals_check.sh spin_drop    # 补货任务：橙汁原地绕竖直轴转 60° 并提高 45 cm 落下 → container_spun、skewer_broken
#   tools/signals_check.sh limit        # take_wrong_item_shelf：瓶子预放右手，右腕 3–6 s 转 +4 rad 顶到限位 → joint_limit、acted_without_answer
#   tools/signals_check.sh hold         # 同上但手臂不动（对照）；顺带 DEX.HOLD 操作区占用 → occluded_partner
#   tools/signals_check.sh body_touch   # 补货任务：橙汁 2–3 s 挪到底盘正上方松手，砸在底盘上 → robot_contacts（机身接触链路；G2 只有底盘和夹爪有碰撞体）
#                                       （2026-11-23 实测 FAIL：橙汁穿过底盘和地面一直往下掉，机器人机身与场景物体没有碰撞，机身接触链路在 Genie Sim 里验证不了）
#   tools/signals_check.sh idle         # 补货任务什么都不做（对照）
# 用 18998 端口和 out/runs_signals 目录，不碰另一个窗口的 18999 服务和 out/runs。
set -euo pipefail
. "$(dirname "$0")/_env.sh"; mss_sync   # code -> container mirror $MSS_CTR, see tools/_env.sh
CASE=${1:-idle}
PORT=18998
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=$HERE/../out/runs_signals
mkdir -p "$OUT"
UP8="-0.3525,0.4056,0.3473,0.7685"     # 橙汁在篮里的初始姿态绕世界 z 再转 60°
TASK=g2op_manip_stock_and_straighten_shelf; ST=""; EXTRA_ENV=""; SRV="--end-at 15"
case $CASE in
  door_block) TASK=g2op_manip_open_door; ST="joint:benchmark_door_000:0:0:30:2:5"; EXTRA_ENV="BMK_TEST_BASE_SHIFT=${SHIFT:-1.0}"; SRV="--end-at 12" ;;
  door_free)  TASK=g2op_manip_open_door; ST="joint:benchmark_door_000:0:0:30:2:5"; SRV="--end-at 12" ;;
  lost)       ST="move:genie_beverage_bottle_008:2.6,-0.66,0.9:2:3" ;;
  spin_drop)  ST="move:genie_beverage_bottle_008:-0.067,-0.664,1.24:2:4:$UP8" ;;
  limit)      TASK=g2op_manip_take_wrong_item_shelf; EXTRA_ENV="BMK_INIT=1"; SRV="--end-at 12 --grip closed --ramp 13:+4.0:3:6" ;;
  hold)       TASK=g2op_manip_take_wrong_item_shelf; EXTRA_ENV="BMK_INIT=1"; SRV="--end-at 12 --grip closed" ;;
  body_touch) ST="move:genie_beverage_bottle_008:0.54,-0.66,0.75:2:3" ;;
  idle)       ;;
  *) echo "未知用例 $CASE"; exit 1 ;;
esac
# BMK_INIT 需要规格卡（预放瓶子进右手）：用 DEX.REORIENT 的 init
SPEC_ENV=""
if [ "$CASE" = limit ] || [ "$CASE" = hold ]; then
  SPEC_ENV="BMK_SPEC=$MSS_CTR/specs/atoms/DEX.REORIENT.yaml BMK_BINDINGS='{\"obj\":\"benchmark_beverage_bottle_0fe25dfa\",\"target\":\"front_out\"}'"
fi
STENV=""; [ -n "$ST" ] && STENV="BMK_SELFTEST='$ST'"

kill_srv() { docker exec geniesim4 bash -c "ps -eo pid,args | grep 'signals_server.py --port $PORT' | grep -v grep | awk '{print \$1}' | xargs -r kill" || true; }
kill_srv
docker exec -u isaac-sim geniesim4 bash -lc "cd $MSS_CTR && python3 tools/signals_check.py contract out/signals_test_contract.yaml"
docker exec -u isaac-sim -d geniesim4 bash -lc "python3 $MSS_CTR/tools/signals_server.py --port $PORT $SRV > /tmp/signals_srv_$CASE.log 2>&1"
sleep 2
VID=$MSS_CTR/out/videos/signals_$(date +%Y%m%d-%H%M%S)_$CASE   # 录像（合成评测视频用：tools/eval_video.py）
BEFORE=$(ls -d "$OUT"/2* 2>/dev/null | tail -1 || true)
docker exec -u isaac-sim geniesim4 bash -lc "BMK_OUT=$MSS_CTR/out/runs_signals BMK_CONTRACT=$MSS_CTR/out/signals_test_contract.yaml \
  $STENV $EXTRA_ENV $SPEC_ENV $MSS_CTR/tools/bmk_bench.sh $TASK --infer-host localhost:$PORT -- \
  --benchmark.instance_ids=0 --benchmark.record=true --benchmark.record_video_dir=$VID --benchmark.output_dir=/workspace/output/bmk_signals --app.headless=true > /tmp/signals_sim_$CASE.log 2>&1" || true
kill_srv
D=$(ls -d "$OUT"/2* | tail -1)
if [ "$D" = "$BEFORE" ] || [ ! -f "$D/result.json" ]; then
  echo "仿真没有跑完，看容器里 /tmp/signals_sim_$CASE.log"; exit 2
fi
docker exec -u isaac-sim geniesim4 bash -lc "cd $MSS_CTR && python3 -c \"import json; r=json.load(open('out/runs_signals/$(basename "$D")/result.json')); print('  钩子错误：', r['errors'][:3], ' 信号：', json.dumps(r.get('signals'), ensure_ascii=False))\" && \
  python3 tools/signals_check.py judge out/runs_signals/$(basename "$D") $CASE"
echo "-- 录像：$VID"
