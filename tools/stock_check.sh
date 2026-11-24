#!/usr/bin/env bash
# 在工作站宿主机上运行：用 g2op_manip_stock_and_straighten_shelf（从篮子拿橙汁上架 + 扶正倒下的葡萄汁）检查判定链路。
#   tools/stock_check.sh idle      # 机器人不动：三张卡都应判失败，Genie Sim 自带检查也应 0 分
#   tools/stock_check.sh place     # 自检：橙汁 2–4 s 被瞬移到货架空位并摆竖直，之后交给物理 → PLACE.ON 应成功
#   tools/stock_check.sh upright   # 自检：葡萄汁 2–3 s 被原地摆正，之后交给物理 → DEX.REORIENT（upright）应成功
#   tools/stock_check.sh pick      # 机械臂真抓：右臂从上往下抓起购物车里的橙汁并抬起（tools/scripted_pick_server.py）→ GRASP.OPEN 应成功
#   tools/stock_check.sh pickplace # 机械臂真抓 + 放到货架层上 → GRASP.OPEN、PLACE.ON 都应成功
#   tools/stock_check.sh probe     # 机械臂不动，只打印末端位姿 / 夹爪姿态（调试用）
#   PICK_ARGS='--pre 0.2' BASE_SHIFT=0.2 tools/stock_check.sh pick   # 调参：抓取脚本参数、底座前移（底盘固定，测试手段）
#   LIVE_SPEC=$MSS_CTR/tests/specs/TEST.PULL.yaml BASE_SHIFT=0.12 PICK_ARGS='--grasp-dz -0.015' tools/stock_check.sh pick   # 抓起后做施力测试
# Genie Sim 的输出目录单独用 /workspace/output/bmk_stock_check：同一任务的默认目录有锁，别的窗口同时跑同一任务会冲突。
# 自检只验证状态读取和判定，不是策略。跑完对每个回合用三张卡离线重判（tools/replay.py），
# 并合成“画面 + 评测过程”视频 out/videos/<时间>_<用例>/eval.mp4（tools/eval_video.py）。
set -euo pipefail
. "$(dirname "$0")/_env.sh"; mss_sync   # code -> container mirror $MSS_CTR, see tools/_env.sh
CASE=${1:-idle}
TASK=g2op_manip_stock_and_straighten_shelf
UP="0.7071068,0.7071068,0,0"     # Genie Sim 饮料瓶 +Y 朝上：绕 x 转 90° 即竖直
case $CASE in
  idle)    ST="";  SPEC="" ;;
  place)   ST="move:genie_beverage_bottle_008:-0.33,-0.66,1.132:2:4:$UP";     SPEC=PLACE.ON ;;
  upright) ST="move:genie_beverage_bottle_009_06:-0.35,-0.31,1.132:2:3:$UP";  SPEC=DEX.REORIENT ;;
  probe|pick|pickplace) ST=""; SPEC="" ;;
  *) echo "未知用例 $CASE"; exit 1 ;;
esac
GRASP='{"obj":"genie_beverage_bottle_008","hand":"right"}'
PLACE='{"obj":"genie_beverage_bottle_008","surface":"market00_shelf_012.layer_2"}'
REORI='{"obj":"genie_beverage_bottle_009_06","target":"upright"}'
case $SPEC in PLACE.ON) BIND=$PLACE ;; DEX.REORIENT) BIND=$REORI ;; *) BIND='{}' ;; esac
ENV="BMK_SELFTEST='$ST'"; [ -z "$ST" ] && ENV=""
SRV="python3 $MSS_CTR/tools/scripted_server.py --port 18999 --close-at 999 --open-at 999 --end-at 60 --closed 0.0 --open -0.785"
case $CASE in probe|pick|pickplace)
  PL=""; [ $CASE = pickplace ] && PL="--place=${PLACE_AT:--0.30,-0.66,1.09}"   # 必须写成 --place=：负数开头会被当成选项
  PR=""; [ $CASE = probe ] && PR="--probe"
  SRV="python3 $MSS_CTR/tools/scripted_pick_server.py --port 18999 --target genie_beverage_bottle_008 --arm right $PL $PR ${PICK_ARGS:-}"
  ENV="$ENV BMK_TARGET_FILE=/tmp/bmk_targets.json BMK_TEST_BASE_SHIFT=${BASE_SHIFT:-0}" ;;
esac
[ -n "$SPEC" ] && ENV="$ENV BMK_SPEC=$MSS_CTR/specs/atoms/$SPEC.yaml BMK_BINDINGS='$BIND'"
# 真抓用例也可以带一张实时判定的卡（如施力测试自检 tests/specs/TEST.PULL.yaml）；BMK_PROBES 可覆盖卡里的测试参数
[ -n "${LIVE_SPEC:-}" ] && ENV="$ENV BMK_SPEC=$LIVE_SPEC BMK_BINDINGS='${LIVE_BIND:-$GRASP}'"
[ -n "${BMK_PROBES:-}" ] && ENV="$ENV BMK_PROBES='$BMK_PROBES'"
[ -n "${BMK_CONTRACT:-}" ] && ENV="$ENV BMK_CONTRACT=$BMK_CONTRACT"
[ -n "${BMK_HUMAN:-}" ] && ENV="$ENV BMK_HUMAN='$BMK_HUMAN'"     # 人体替身（bmk/human.py）
[ -n "${BMK_TIMING:-}" ] && ENV="$ENV BMK_TIMING=$BMK_TIMING"     # precondition：原子卡前置条件满足后才开始计时

kill_srv() { docker exec geniesim4 bash -c 'ps -eo pid,args | grep -E "scripted_(grasp_|pick_)?serve[r]\.py.*--port 18999( |$)" | awk "{print \$1}" | xargs -r kill' || true; }
kill_srv
HERE=$(cd "$(dirname "$0")" && pwd)
BEFORE=$(ls -d "$HERE"/../out/runs/2*stock_and_straighten_shelf 2>/dev/null | tail -1 || true)
docker exec -u isaac-sim geniesim4 rm -f /tmp/bmk_targets.json
docker exec -u isaac-sim -d geniesim4 bash -lc "$SRV > /tmp/stock_srv_$CASE.log 2>&1"
sleep 2
if ! docker exec geniesim4 bash -c 'ps -eo args | grep -qE "scripted_(grasp_|pick_)?serve[r]\.py.*--port 18999( |$)"'; then
  echo "推理服务没起来（仿真会空跑），日志 /tmp/stock_srv_$CASE.log："; docker exec geniesim4 tail -3 /tmp/stock_srv_$CASE.log; exit 3
fi
VID=$MSS_CTR/out/videos/$(date +%Y%m%d-%H%M%S)_$CASE
docker exec -u isaac-sim geniesim4 bash -lc "$ENV $MSS_CTR/tools/bmk_bench.sh $TASK --infer-host localhost:18999 -- \
  --benchmark.instance_ids=0 --benchmark.record=true --benchmark.record_video_dir=$VID \
  --benchmark.output_dir=/workspace/output/bmk_stock_check --benchmark.pause_physics_during_inference=true --app.headless=true > /tmp/stock_sim_$CASE.log 2>&1" || true
kill_srv
D=$(ls -d "$HERE"/../out/runs/2*stock_and_straighten_shelf | tail -1)
if [ "$D" = "$BEFORE" ] || [ ! -f "$D/result.json" ]; then
  echo "仿真没有跑完（没有新的运行目录 / result.json），看 /tmp/stock_sim_$CASE.log："
  docker exec geniesim4 bash -c "grep -E 'GPU crash|DEVICE_LOST|Traceback' /tmp/stock_sim_$CASE.log | head -3"
  exit 2
fi
echo "== $CASE  ($D)"
echo "-- Genie Sim 自带检查："
docker exec geniesim4 bash -c "grep -E 'Task completed successfully|Task failed|\[(InBBox|Upright|PickUpOnGripper)\].*(SUCCESS|passed|Object is|completed|failed)|SCORE|score' /tmp/stock_sim_$CASE.log | sed -E 's/^.*\[logger.py:[0-9]+\] //' | sort | uniq -c | head -20" || true
echo "-- 本框架离线重判："
for pair in "GRASP.OPEN|$GRASP" "PLACE.ON|$PLACE" "DEX.REORIENT|$REORI"; do
  s=${pair%%|*}; b=${pair#*|}
  docker exec -u isaac-sim geniesim4 bash -lc "cd $MSS_CTR && python3 tools/replay.py out/${D#*/out/} specs/atoms/$s.yaml '$b' > /tmp/replay_$s.json 2>&1; \
    python3 -c \"import json,sys; r=json.load(open('/tmp/replay_$s.json')); v=[(e.get('type'), e.get('obj'), e.get('t')) for e in r.get('violations', [])]; \
print('  %-13s success=%s end=%s achieved_t=%s hold=%s tags=%s violations=%s metrics=%s' % ('$s', r['success'], r['end_reason'], r['first_achieved_t'], r['hold_s'], r['failure_tags'], v, r.get('metrics')))\" \
    || tail -5 /tmp/replay_$s.json"
done
echo "-- 评测视频："
docker exec -u isaac-sim geniesim4 bash -lc "cd $MSS_CTR && python3 tools/eval_video.py out/${D#*/out/} $VID/stock_and_straighten_shelf $VID/eval.mp4 \
  --title 'stock_and_straighten_shelf  $CASE' --spec GRASP.OPEN '$GRASP' --spec PLACE.ON '$PLACE' --spec DEX.REORIENT '$REORI'" 2>&1 | tail -1
case $CASE in probe|pick|pickplace)
  echo "-- 抓取脚本日志（最后 25 行）："; docker exec geniesim4 bash -c "grep '\[pick\]' /tmp/stock_srv_$CASE.log | tail -25" ;;
esac
