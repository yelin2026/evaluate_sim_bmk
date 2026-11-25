#!/usr/bin/env bash
# 在 P110 的 geniesim4 容器里跑（由 tools/kosmo/p110_a2a_batch.sh 用 ctr 启动）：Opus 5.5 + genie_sim 自带 Agent2Act 跑一个 G2 kosmo 回合。
#   p110_a2a_episode.sh <genie_sim 任务> <判定卡（相对 $CODE）> <绑定 JSON 文件> <Agent2Act 端口> <夹爪 maxForce> <截止时间 epoch> [StepOut 放大倍数] [Agent2Act 配置名] [恢复点 snapshots.jsonl@秒]
# 回合长度由判定卡决定（BMK_CARD_END：成功 / 致命违规 / t_max 到才结束，Genie Sim 各段 StepOut 不再提前截断）；
# 渲染按 kosmo 渲染优化报告的持续出帧档（BMK_RENDER_PROFILE=rt2，见 bmk/render_profiles.py）；
# 判定的控制频率和对齐频率一致（BMK_CONTROL_HZ，缺省等于 BMK_SIM_PACED_HZ）：移动版 G2 物理 120 Hz，钩子默认推成 60 Hz，
# 判定卡 t_max 90 s 会被当成 5400 步 = 实际 180 s（2026-11-25 开微波炉那轮）；
# 每个控制步正好走 1/30 仿真秒（BMK_SIM_PACED_HZ，见 bmk/adapters/geniesim_launch.py；设成 0 或空串关掉）；
# 截止前 10 分钟 BMK_WALL_DEADLINE 让 StepOut 判超时、回合正常结束（录像和判定记录才写得出来），timeout 只是兜底。
# 规划器请求发到宿主机 127.0.0.1:18996 的本机桥（tools/claude_messages_bridge.py，容器与宿主机共用网络）。
# 输出 $OUT/<任务>/：hook/（判定钩子：result.json、states.jsonl、frames.json…）、video/（三路录像）、
#   geniesim/（genie_sim 自带检查）、agent2act.jsonl + agent2act.trace/（Agent2Act 决策记录）、server.log、sim.log、sim_rc、ik_events.jsonl
set -uo pipefail
TASK=$1; SPEC=$2; BIND_FILE=$3; PORT=$4; GF=$5; DEADLINE=$6; SCALE=${7:-1}; A2A_CFG=${8:-g2_opus55.json}; RESTORE=${9:-}
export PATH=$HOME/.local/bin:$PATH
W=$OUT/$TASK
mkdir -p "$W"
date +%s > "$W/start_epoch"
[ -n "$RESTORE" ] && echo "$RESTORE" > "$W/restore_from"     # 额度用完中断后从存档续跑（看门狗 tools/kosmo/p110_a2a_watchdog.py）
if [ "${POLICY:-a2a}" = ref ]; then     # 可行性检查：读真值的参考解代替被测模型（tools/kosmo/ref_server.py）
  export BMK_TARGET_FILE="$W/targets.json"
  MF=$(echo "${MANIFEST:-configs/kosmo_g2/manifest.json}" | tr , '\n' | while read -r f; do grep -q "\"$TASK\"" "$CODE/$f" && echo "$CODE/$f"; done | head -1)
  nohup python3 "$CODE/${REF_SERVER:-tools/kosmo/ref_server.py}" --manifest-task "$TASK" --manifest "$MF" \
    --port "$PORT" --targets-file "$W/targets.json" --log "$W/ref_log.jsonl" ${REF_ARGS:-} > "$W/server.log" 2>&1 &
else
  cd /workspace/source/agent2act
  PYTHONPATH=src nohup /usr/bin/python3.12 scripts/serve_llm.py --config "$CODE/configs/agent2act/$A2A_CFG" --port "$PORT" \
    --log-file "$W/agent2act.jsonl" --trace-dir "$W/agent2act.trace" > "$W/server.log" 2>&1 &
fi
A2A=$!
for _ in $(seq 120); do (exec 3<>/dev/tcp/127.0.0.1/"$PORT") 2>/dev/null && break; sleep 1; done
if ! (exec 3<>/dev/tcp/127.0.0.1/"$PORT") 2>/dev/null; then
  echo "Agent2Act 没在 $PORT 上监听" > "$W/preflight_failed"; tail -20 "$W/server.log" >> "$W/preflight_failed"; kill $A2A 2>/dev/null; exit 3
fi
LEFT=$(( DEADLINE - $(date +%s) ))
[ $LEFT -gt 600 ] || { echo "离截止不到 10 分钟，不开跑" > "$W/preflight_failed"; kill $A2A; exit 4; }
cd /workspace
export GENIESIM_PY_CMD="$CODE/tools/bmk_python"
if [ -n "$RESTORE" ]; then export BMK_RESTORE="$RESTORE"; fi
BMK_OUT="$W/hook" BMK_SPEC="$CODE/$SPEC" BMK_BINDINGS="$(cat "$BIND_FILE")" BMK_SOFT_IK="$W/ik_events.jsonl" BMK_CARD_END=1 BMK_RENDER_PROFILE=${BMK_RENDER_PROFILE-rt2} BMK_SIM_PACED_HZ=${BMK_SIM_PACED_HZ-30} BMK_CONTROL_HZ=${BMK_CONTROL_HZ:-${BMK_SIM_PACED_HZ-30}} BMK_WALL_DEADLINE=$(( DEADLINE - 600 )) \
  timeout "$LEFT" geniesim benchmark run "$TASK" --infer-host "localhost:$PORT" -- \
  --benchmark.instance_ids=0 --benchmark.gripper_drive_max_force="$GF" \
  --benchmark.record=true --benchmark.record_video_dir="$W/video" --benchmark.output_dir="$W/geniesim" \
  --benchmark.pause_physics_during_inference=true --app.headless=true > "$W/sim.log" 2>&1
echo $? > "$W/sim_rc"
date +%s > "$W/end_epoch"
kill $A2A 2>/dev/null
exit 0
