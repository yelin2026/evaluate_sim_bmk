#!/usr/bin/env bash
# 容器里跑一个移动版 G2 kosmo 回合：Agent2Act + 导航技能（tools/nav/a2a_nav_serve.py）+ 判定钩子。
# 由 tools/nav/ws_a2a_episode.sh（工作站 docker）和 tools/nav/p110_a2a_nav.sh（P110 ctr）调用。
#   a2a_nav_episode.sh <任务> <判定卡（相对 $CODE）> <绑定 JSON 文件> <Agent2Act 配置文件> <端口> <输出目录> [墙钟截止 epoch]
# env：CODE（仓库）、GF（夹爪 maxForce，缺省 4）、SETTLE（BMK_SETTLE_TIMEOUT）、NAV_TUCK、NAV_PARAMS、NAV_MAP、NAV_PLACES、
#      EP_WALL（每回合墙钟上限秒，缺省 2700）、POLICY_DONE（1 缺省：宣布完成后不空转）、POLICY_DONE_GRACE、NAV_FAST（1 缺省：导航期间仿真不取图不等落稳；0 关）、
#      NAV_OFF=1（对照组：不加导航技能，原样 serve_llm.py）
# 输出：hook/、video/、geniesim/、agent2act.jsonl、agent2act.trace/、nav_log.jsonl、server.log、sim.log、sim_rc
set -uo pipefail
TASK=$1; SPEC=$2; BIND_FILE=$3; CFGF=$4; PORT=$5; W=$6; DEADLINE=${7:-$(( $(date +%s) + 3600 ))}
# 每回合墙钟上限 EP_WALL 秒（缺省 2700 = 45 分钟）：卡住的回合（模型反复同一个动作、导航一直无路）不拖满整批的截止时间
EPD=$(( $(date +%s) + ${EP_WALL:-2700} ))
[ "$EPD" -lt "$DEADLINE" ] && DEADLINE=$EPD
mkdir -p "$W"
date +%s > "$W/start_epoch"
cd /workspace/source/agent2act
pkill -f "(a2a_nav_serve|serve_llm).py.*--port $PORT( |\$)" 2>/dev/null
SERVE=$CODE/tools/nav/a2a_nav_serve.py
[ "${NAV_OFF:-0}" = 1 ] && SERVE=scripts/serve_llm.py
export NAV_MAP=${NAV_MAP:-$CODE/configs/nav/maps/kosmo_teahouse} NAV_PLACES=${NAV_PLACES:-$CODE/configs/nav/places/kosmo_teahouse.json}
export BMK_TARGET_FILE=$W/targets.json NAV_LOG=$W/nav_log.jsonl NAV_TUCK=${NAV_TUCK:-1}
# 导航加速（缺省开）：导航进行中仿真不取图、不等落稳（bmk/adapters/geniesim_nav_fast.py）
if [ "${NAV_FAST:-1}" = 1 ]; then export NAV_FAST_FILE=$W/nav_active BMK_NAV_FAST_FILE=$W/nav_active; rm -f "$W/nav_active"; fi
# 规划器宣布完成 / 放弃后再等 POLICY_DONE_GRACE 仿真秒（缺省 5）判定，没过就判失败结束（缺省开；POLICY_DONE=0 关，回到 1000 步保持空转）
if [ "${POLICY_DONE:-1}" = 1 ]; then
  export POLICY_DONE_FILE=$W/policy_done BMK_POLICY_DONE_FILE=$W/policy_done BMK_POLICY_DONE_GRACE_S=${POLICY_DONE_GRACE:-5}
  rm -f "$W/policy_done"
fi
# kosmo：水吧台和岛台之间的过道只比底盘宽 5 cm；Agent2Act 回合每段都要等底盘停稳、走一遍完整请求，小段拉长到 1.2 s 减少往返
export NAV_PARAMS=${NAV_PARAMS:-'{"allow_squeeze": true, "pace_s": 0.8}'}
PYTHONPATH=src nohup /usr/bin/python3.12 "$SERVE" --config "$CFGF" --port "$PORT" \
  --log-file "$W/agent2act.jsonl" --trace-dir "$W/agent2act.trace" > "$W/server.log" 2>&1 &
A=$!
for _ in $(seq 120); do (exec 3<>/dev/tcp/127.0.0.1/"$PORT") 2>/dev/null && break; sleep 1; done
if ! (exec 3<>/dev/tcp/127.0.0.1/"$PORT") 2>/dev/null; then
  echo "Agent2Act 没在 $PORT 上监听" > "$W/preflight_failed"; tail -30 "$W/server.log" >> "$W/preflight_failed"; kill $A; exit 3
fi
LEFT=$(( DEADLINE - $(date +%s) ))
cd /workspace
export PATH=$HOME/.local/bin:$PATH
export GENIESIM_PY_CMD="$CODE/tools/bmk_python"
[ -n "${SETTLE:-}" ] && export BMK_SETTLE_TIMEOUT=$SETTLE
BMK_OUT=$W/hook BMK_SPEC=$CODE/$SPEC BMK_BINDINGS="$(cat "$BIND_FILE")" BMK_TARGET_FILE=$W/targets.json BMK_CARD_END=1 \
BMK_SOFT_IK=$W/ik_events.jsonl BMK_SIM_PACED_HZ=30 BMK_CONTROL_HZ=30 BMK_WALL_DEADLINE=$(( DEADLINE - 300 )) \
  timeout "$LEFT" geniesim benchmark run "$TASK" --infer-host "localhost:$PORT" -- \
  --benchmark.instance_ids=0 --benchmark.gripper_drive_max_force="${GF:-4}" --benchmark.record=true \
  --benchmark.record_video_dir="$W/video" --benchmark.output_dir="$W/geniesim" \
  --benchmark.pause_physics_during_inference=true --app.headless=true > "$W/sim.log" 2>&1
echo $? > "$W/sim_rc"
date +%s > "$W/end_epoch"
kill $A 2>/dev/null
exit 0
