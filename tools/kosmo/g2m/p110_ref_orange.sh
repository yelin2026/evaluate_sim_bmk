#!/usr/bin/env bash
# 在 P110 的 geniesim4 环境里跑（由 tools/p110/run_on_p110.sh 启动）：K02 橘子 G2 移动版参考解一个布局，带判定钩子，不录像。
#   bash run_on_p110.sh --fetch 'bash $CODE/tools/kosmo/g2m/p110_ref_orange.sh 0'
#   bash run_on_p110.sh --fetch 'GF=15 bash $CODE/tools/kosmo/g2m/p110_ref_orange.sh all'   # 5 个布局在同一个容器里并行
# （各开 run_on_p110.sh 时每次都重新同步 genie_sim 源码，正在启动的仿真读 robot_init_states.py 会碰上权限错误，2026-11-25 实测）
# 判定设置同 tools/kosmo/p110_a2a_episode.sh 的 POLICY=ref 分支（BMK_CARD_END、BMK_SIM_PACED_HZ 30），record=false；夹爪力 GF（缺省 4，同批跑）。
# 输出 $OUT/<任务>/：hook/result.json、ref_log.jsonl、server.log、sim.log、sim_rc
set -uo pipefail
I=${1:?布局 0-4 或 all}
if [ "$I" = all ]; then
  for k in 0 1 2 3 4; do bash "$0" "$k" & sleep 20; done
  wait
  exit 0
fi
export ROS_DOMAIN_ID=$((60 + 5 * ${P110_GPU:-0} + I))   # 同一容器里并行时各用各的 ROS 域
TASK=g2m_manip_kosmo_move_orange_l$I
export PATH=$HOME/.local/bin:$PATH
W=$OUT/$TASK
mkdir -p "$W"
PORT=$((19100 + 50 * ${P110_GPU:-0} + 10 * I))   # 1880x 被 P110 上别的进程占着，187xx 是 Agent2Act 批跑（18700 + 10 × GPU + 槽），用 191xx–194xx
python3 -c "import json;m=[x for x in json.load(open('$CODE/configs/kosmo_g2m/move_orange.json')) if x['task']=='$TASK'][0];json.dump(m['bindings'],open('$W/bind.json','w'),ensure_ascii=False)"
python3 "$CODE/tools/kosmo/g2m/ref_move_orange.py" --manifest-task "$TASK" --manifest "$CODE/configs/kosmo_g2m/move_orange.json" \
  --port "$PORT" --targets-file "$W/targets.json" --log "$W/ref_log.jsonl" ${REF_ARGS:-} > "$W/server.log" 2>&1 &
SRV=$!
for _ in $(seq 180); do (exec 3<>/dev/tcp/127.0.0.1/"$PORT") 2>/dev/null && break; sleep 1; done
cd /workspace
export GENIESIM_PY_CMD="$CODE/tools/bmk_python"
BMK_OUT="$W/hook" BMK_SPEC="$CODE/specs/tasks/K02.yaml" BMK_BINDINGS="$(cat "$W/bind.json")" BMK_TARGET_FILE="$W/targets.json" \
  BMK_SOFT_IK="$W/ik_events.jsonl" BMK_CARD_END=1 BMK_SIM_PACED_HZ=${BMK_SIM_PACED_HZ-30} \
  timeout "${SIM_TIMEOUT:-3600}" geniesim benchmark run "$TASK" --infer-host "localhost:$PORT" -- \
  --benchmark.instance_ids=0 --benchmark.gripper_drive_max_force=${GF:-4} --benchmark.record=false \
  --benchmark.output_dir="$W/geniesim" --benchmark.pause_physics_during_inference=true --app.headless=true > "$W/sim.log" 2>&1
echo $? > "$W/sim_rc"
kill $SRV 2>/dev/null
R=$(ls -d "$W"/hook/2* 2>/dev/null | tail -1)
[ -n "$R" ] && python3 -c "
import json; r = json.load(open('$R/result.json'))['result']
print('$TASK', {k: r.get(k) for k in ('success', 'end_reason', 'end_t', 'steps_used', 'failure_tags')})"
exit 0
