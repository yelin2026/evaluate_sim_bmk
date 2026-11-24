#!/usr/bin/env bash
# 在工作站宿主机上运行：在 Genie Sim 里真跑一个子任务，用子任务判定器（CompositeJudge）实时判定。
#   tools/subtask_check.sh st07_ok      # ST07 把一件商品放入容器：右臂从上往下抓起货架上的饮料瓶，放进旁边的收纳箱 → 应成功
#   tools/subtask_check.sh st07_wrong   # 同样抓起，但放回货架原位（没放进收纳箱）→ 应失败：首个失败步骤 place，标 lost:grasp
#   PICK_ARGS='--pre 0.2' tools/subtask_check.sh st07_ok   # 调抓取脚本参数
# 场景 g2op_manip_take_wrong_item_shelf：饮料瓶在货架层上，收纳箱（替身契约里的 basket）在它旁边、更低处。
# 底盘固定，底座前移 0.3 m（BMK_TEST_BASE_SHIFT）让瓶子进入右臂可达范围（测试手段）。
# 抓取用另一个窗口的 tools/scripted_pick_server.py（读真值位置，不是策略）。
# 端口 18998、Genie Sim 输出目录 /workspace/output/bmk_subtask、运行目录 out/runs_subtask、目标文件 /tmp/bmk_targets_sub.json，
# 都和别的检查脚本分开，可以同时跑。
# 2026-11-23 实测：瓶子在货架层上（约 0.65 m 外），右手末端在那里最高只到 z≈0.947，只能抬 6 cm 左右，所以 --lift 0.06；
# 从上往下抓这只瓶子稳态夹持力约 178 N（侧抓约 94 N）；“挤坏”已改成按合爪后的稳态受力取基准，直接用替身契约。
set -euo pipefail
. "$(dirname "$0")/_env.sh"; mss_sync   # code -> container mirror $MSS_CTR, see tools/_env.sh
CASE=${1:-st07_ok}
PORT=18998
TASK=g2op_manip_take_wrong_item_shelf
OBJ=benchmark_beverage_bottle_0fe25dfa
case $CASE in
  st07_ok)    PLACE="${PLACE_AT:--2.66,-0.93,0.70}" ;;        # 收纳箱中心上方，松手后落到箱底
  st07_wrong) PLACE="${PLACE_AT:--2.95,-0.80,0.89}" ;;        # 放回货架（原位旁边），没放进收纳箱
  *) echo "未知用例 $CASE"; exit 1 ;;
esac
SPEC=$MSS_CTR/specs/subtasks/ST07.yaml
BIND="{\"obj\":\"$OBJ\",\"container\":\"storage_bin\"}"
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=$HERE/../out/runs_subtask
mkdir -p "$OUT"
kill_srv() { docker exec geniesim4 bash -c "ps -eo pid,args | grep 'scripted_pick_server.py --port $PORT' | grep -v grep | awk '{print \$1}' | xargs -r kill" || true; }
kill_srv
docker exec -u isaac-sim geniesim4 rm -f /tmp/bmk_targets_sub.json
docker exec -u isaac-sim -d geniesim4 bash -lc "python3 $MSS_CTR/tools/scripted_pick_server.py --port $PORT --target $OBJ --arm right \
  --targets-file /tmp/bmk_targets_sub.json --place=$PLACE --lift 0.06 ${PICK_ARGS:-} > /tmp/subtask_srv_$CASE.log 2>&1"
sleep 2
if ! docker exec geniesim4 bash -c "ps -eo args | grep -q 'scripted_pick_server.py --port $PORT' "; then
  echo "推理服务没起来，日志 /tmp/subtask_srv_$CASE.log："; docker exec geniesim4 tail -3 /tmp/subtask_srv_$CASE.log; exit 3
fi
VID=$MSS_CTR/out/videos/subtask_$(date +%Y%m%d-%H%M%S)_$CASE   # 录像（合成评测视频用：tools/eval_video.py）
BEFORE=$(ls -d "$OUT"/2* 2>/dev/null | tail -1 || true)
docker exec -u isaac-sim geniesim4 bash -lc "BMK_OUT=$MSS_CTR/out/runs_subtask BMK_SPEC=$SPEC BMK_BINDINGS='$BIND' \
  BMK_TEST_BASE_SHIFT=0.3 BMK_TARGET_FILE=/tmp/bmk_targets_sub.json \
  $MSS_CTR/tools/bmk_bench.sh $TASK --infer-host localhost:$PORT -- --benchmark.instance_ids=0 --benchmark.record=true --benchmark.record_video_dir=$VID \
  --benchmark.output_dir=/workspace/output/bmk_subtask --benchmark.pause_physics_during_inference=true --app.headless=true > /tmp/subtask_sim_$CASE.log 2>&1" || true
kill_srv
D=$(ls -d "$OUT"/2* | tail -1)
if [ "$D" = "$BEFORE" ] || [ ! -f "$D/result.json" ]; then
  echo "仿真没有跑完，看容器里 /tmp/subtask_sim_$CASE.log"; exit 2
fi
echo "== $CASE  ($D)"
python3 - "$D" <<'PY'
import json, sys
r = json.load(open(sys.argv[1] + "/result.json"))
j = r["result"]
print(f"  帧数 {r['frames']}，仿真时长 {r['diag']['sim_time_last']:.1f} s，钩子错误 {r['errors'][:3]}")
print(f"  成功={j['success']}  结束原因={j['end_reason']}  进度分={j['progress']}  首个失败步骤={j['first_failed_step']}")
print(f"  失败标签={j['failure_tags']}  步骤失败标签={j['step_failure_tags']}")
print(f"  丢失={j['losses']}  恢复={j['recoveries']}  违规={[(v['type'], v.get('target'), v['t']) for v in j['violations']]}  求值错误={j['eval_errors']}")
for c in j["checkpoints"]:
    print(f"    检查点 {c['id']:8s} 必需={c['required']!s:5s} 达成于={c['achieved_t']}  末帧成立={c['ok_at_end']}  丢失={c['lost']}")
PY
if ! docker exec geniesim4 bash -c "grep -q 'Connection refused' /tmp/subtask_sim_$CASE.log" ; then :; else
  echo "  !! 仿真连推理服务时被拒绝：推理服务中途退出或被别的脚本杀掉，这一轮结果无效（不是判定问题）"
fi
echo "-- 抓取脚本阶段（最后 12 行）："
docker exec geniesim4 bash -c "grep '\[pick\]' /tmp/subtask_srv_$CASE.log | tail -12" || true
echo "-- 录像：$VID"
