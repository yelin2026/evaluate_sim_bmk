#!/usr/bin/env bash
# 在工作站宿主机上运行：用 Opus 5.5 + 技能 Agent（tools/agent_server.py）跑一个 Genie Sim 任务的一个回合。
#   tools/agent_bench.sh g2op_manip_stock_and_straighten_shelf
#   DECIDER=scripted tools/agent_bench.sh <任务>      # 不调模型，测链路
#   MAX_DECISIONS=15 tools/agent_bench.sh <任务>
#   STEPOUT_SCALE=6 tools/agent_bench.sh <任务>      # 长程任务：Genie Sim 每段的 StepOut / TimeOut 上限乘 6（缺省不变，约 40–50 s 截断）
#   GRIPPER_FORCE=-1 tools/agent_bench.sh <任务>    # g2op_* 缺省已是 4（见下）；-1 恢复 Genie Sim 原值 15。夹爪驱动 maxForce（Genie Sim gripper_drive_max_force）。G2 OmniPicker 缺省 15 → 稳态夹持 106–130 N，
#                                                     # 4 → 27–30 N，与官方手册最大夹持力 30 N 一致（2026-11-24 标定，GS01 参考解 2/2 成功）
#   INSTANCE=3 tools/agent_bench.sh <任务>           # 第几个布局（Genie Sim instance_ids，缺省 0）
#   SETTLE_TIMEOUT=0.5 tools/agent_bench.sh <任务>   # 每次观测前等机器人落稳的上限（仿真秒）；G2 · 90d 任务缺省 2.0，Agent 干活时几乎从不落稳，
#                                                     # 每次请求白等 4–6 s 墙钟（2026-11-24 return_juice 实测 8 s/请求，40 分钟超时被杀）
#   BRIDGE=wam / BRIDGE=pi05 tools/agent_bench.sh <任务>   # 端到端策略（OpenWAM / π0.5）代替 Agent
#   BRIDGE=agent2act tools/agent_bench.sh <任务>   # Opus 5.5 + genie_sim 自带的 Agent2Act（configs/agent2act/g2_opus55.json，经本机桥用 Claude Code 登录令牌）
#   ORACLE=O1,O3 REFERENCE=specs/diagnosis/reference/<任务>.json tools/agent_bench.sh <任务>   # 诊断层真值替换（成批跑用 tools/oracle_bench.sh）
#   BASE_SHIFT=0.12 GRASP_DZ=-0.015 tools/agent_bench.sh g2op_manip_stock_and_straighten_shelf
#       底盘固定的任务里把底座前移（测试手段，否则从上往下抓的接近位姿在可达边缘，Genie Sim 的 IK 不收敛会直接终止回合）
# 端口 18998、Genie Sim 输出目录 /workspace/output/bmk_agent、钩子输出 out/runs_agent/、录像 out/videos/agent_<时间>_<任务>/、
# Agent 的画面与决策记录 out/agent_work/<时间>_<任务>/（agent_log.jsonl）。决策用实验账号令牌跑无界面 Claude Code。
# BMK_SOFT_IK：逆解不收敛时不终止回合，改为保持不动并记到 ik_events.jsonl，Agent 据此中止技能、换做法。
set -euo pipefail
. "$(dirname "$0")/_env.sh"; mss_sync   # code -> container mirror $MSS_CTR, see tools/_env.sh
TASK=${1:?用法：tools/agent_bench.sh <任务名>}
PORT=${PORT:-18998}                 # 另一个窗口用 18999 跑时设 PORT=18999、OUTNAME=bmk_agent_b
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/.." && pwd)
STAMP=${STAMP:-$(date +%Y%m%d-%H%M%S)}   # tools/bench_retry.sh 传进来，用来找本次回合的输出
# 夹爪指令按构型：G2 · 90d 平行夹爪 0 全开、-0.91 全合；OmniPicker（g2op / g1op）-0.785 全开、0 全合
case $TASK in
  g2crsb90d_*) GRIP="--open 0.0 --closed -0.91 --base-movable" ;;   # G2 · 90d：底盘可动
  *)           GRIP="--open -0.785 --closed 0.0" ;;
esac
# 夹爪驱动 maxForce（Genie Sim gripper_drive_max_force）：G2 OmniPicker 缺省用标定值 4（稳态夹持 27–30 N，与官方手册 30 N 一致，
# 2026-11-24 标定；Genie Sim 原值 15 → 106–130 N）。GRIPPER_FORCE=-1 恢复原值；G2 · 90d 的平行夹爪没有官方数据，不改
case $TASK in
  g2op_*) GRIPPER_FORCE=${GRIPPER_FORCE-4} ;;
esac
WORKREL=out/agent_work/${STAMP}_${TASK}
mkdir -p "$ROOT/$WORKREL"
# 开跑前探测被测模型服务：连不上就不启动仿真（否则 Genie Sim 会反复重连十几分钟才退出），写 preflight_failed 给 bmk/validity.py
preflight() {
  if ! out=$("$ROOT/.venv_agent/bin/python" - "$@" 2>&1 <<'PF'
import json, socket, sys
kind, target = sys.argv[1], sys.argv[2]
try:
    if kind == "ws":
        from websockets.sync.client import connect
        with connect(target, open_timeout=15, ping_interval=None) as ws:
            ws.send(json.dumps({"type": "ping"}))
            ws.recv(timeout=15)
    else:
        socket.create_connection(("127.0.0.1", int(target)), timeout=10).close()
except Exception as e:
    print(f"{target} 连不上：{type(e).__name__}: {e}")
    sys.exit(1)
PF
  ); then
    echo "被测模型服务探测失败：$out"
    echo "$out" > "$ROOT/$WORKREL/preflight_failed"
    exit 4
  fi
}
case "${BRIDGE:-}" in
  wam)  preflight ws "${WAM_URL:-ws://127.0.0.1:18848}" ;;
  pi05) preflight tcp "${PI_PORT:-18997}" ;;
esac
pkill -f "agent_server.py --port $PORT" 2>/dev/null || true
pkill -f "pi05_bridge.py --port $PORT" 2>/dev/null || true
pkill -f "wam_bridge.py --port $PORT" 2>/dev/null || true
if [ "${BRIDGE:-}" = pi05 ]; then
  # 端到端策略：Genie Sim ↔ openpi π0.5 推理服务（PI_PORT，缺省 18997）；MOCK=1 不连模型、只测仿真这一侧
  nohup "$ROOT/.venv_agent/bin/python" "$HERE/pi05_bridge.py" --port $PORT --work "$ROOT/$WORKREL" --pi-port "${PI_PORT:-18997}" \
    ${MOCK:+--mock} --max-requests "${MAX_REQUESTS:-600}" ${GRIP%%--base-movable*} > "$ROOT/$WORKREL/server.log" 2>&1 &
elif [ "${BRIDGE:-}" = wam ]; then
  # 端到端策略：Genie Sim ↔ OpenWAM 推理服务（WAM_URL，缺省 ws://127.0.0.1:18848，经 Mac 中转到云端 .110）
  nohup "$ROOT/.venv_agent/bin/python" "$HERE/wam_bridge.py" --port $PORT --work "$ROOT/$WORKREL" --wam "${WAM_URL:-ws://127.0.0.1:18848}" \
    ${MOCK:+--mock} --max-requests "${MAX_REQUESTS:-600}" ${GRIP%%--base-movable*} > "$ROOT/$WORKREL/server.log" 2>&1 &
elif [ "${BRIDGE:-}" = agent2act ]; then
  # Opus 5.5 + genie_sim 自带的 Agent2Act（在容器里跑，监听 $PORT）。规划器请求发到宿主机上的本机桥
  # tools/claude_messages_bridge.py（127.0.0.1:18996，配置里写死），桥经 claude -p 用 Claude Code 登录令牌调 Opus（工作站没有 API 密钥）
  A2A_CFG=${A2A_CONFIG:-$MSS_CTR/configs/agent2act/g2_opus55.json}
  nohup "$ROOT/.venv_agent/bin/python" "$HERE/claude_messages_bridge.py" --port 18996 --work "$ROOT/$WORKREL/bridge" \
    --log "$ROOT/$WORKREL/bridge_calls.jsonl" > "$ROOT/$WORKREL/bridge.log" 2>&1 &
  BRIDGE_PID=$!
  docker exec -u "$(id -u):$(id -g)" -w /workspace/source/agent2act geniesim4 bash -c \
    "PYTHONPATH=src nohup /usr/bin/python3.12 $MSS_CTR/tools/tracks/a2a_replan_fix.py scripts/serve_llm.py --config $A2A_CFG --port $PORT \
       --log-file $MSS_CTR/$WORKREL/agent2act.jsonl --trace-dir $MSS_CTR/$WORKREL/agent2act.trace \
       > $MSS_CTR/$WORKREL/server.log 2>&1 & echo \$! > /tmp/a2a_$PORT.pid"
  for _ in $(seq 60); do ss -ltn | grep -q ":$PORT " && break; sleep 1; done   # 等 Agent2Act 开始监听（导入 + 载 URDF 要几秒）
  ss -ltn | grep -q ":$PORT " || { echo "Agent2Act 没起来："; tail -20 "$ROOT/$WORKREL/server.log"; kill $BRIDGE_PID; exit 3; }
else
nohup "$ROOT/.venv_agent/bin/python" "$HERE/agent_server.py" --port $PORT --targets-file "$ROOT/$WORKREL/targets.json" \
  --work "$ROOT/$WORKREL" --decider "${DECIDER:-claude}" --max-decisions "${MAX_DECISIONS:-20}" $GRIP --grasp-dz "${GRASP_DZ:-0}" --obs "${OBS:-o1}" --script "${SCRIPT:-}" --instruction "${INSTRUCTION:-}" --oracle "${ORACLE:-}" --bindings "${BMK_BINDINGS:-}" --reference "${REFERENCE:-}" --ik-events "$ROOT/$WORKREL/ik_events.jsonl" \
  > "$ROOT/$WORKREL/server.log" 2>&1 &
fi
SRV=$!
sleep 2
if ! kill -0 $SRV 2>/dev/null; then echo "Agent 服务没起来："; tail -5 "$ROOT/$WORKREL/server.log"; exit 3; fi
VID=$MSS_CTR/out/videos/agent_${STAMP}_${TASK}
EXTRA=""
for v in BMK_SPEC BMK_BINDINGS BMK_TRUTH BMK_CONTRACT BMK_INIT BMK_REACH BMK_SNAPSHOT BMK_RESTORE BMK_CONTACTS BMK_BODY_CONTACTS BMK_STAIN_VISUAL BMK_PERTURB BMK_PROBES; do   # 判定用的规格卡 / 绑定 / 场景真值，可选
  [ -n "${!v:-}" ] && EXTRA="$EXTRA $v='${!v}'"
done
docker exec -u isaac-sim geniesim4 bash -lc "$EXTRA BMK_OUT=$MSS_CTR/out/runs_agent/${STAMP}_${TASK} \
  BMK_FIND_PRIMS='${FIND_PRIMS:-counter|checkout|shelf|bin|trash|crate|table|cart|rack|door|box|basket|scanner}' \
  BMK_TARGET_FILE=$MSS_CTR/$WORKREL/targets.json BMK_TEST_BASE_SHIFT=${BASE_SHIFT:-0} BMK_STEPOUT_SCALE=${STEPOUT_SCALE:-} BMK_SETTLE_TIMEOUT=${SETTLE_TIMEOUT:-} BMK_SOFT_IK=$MSS_CTR/$WORKREL/ik_events.jsonl timeout ${SIM_TIMEOUT:-2400} $MSS_CTR/tools/bmk_bench.sh $TASK \
  --infer-host localhost:$PORT -- --benchmark.instance_ids=${INSTANCE:-0} ${GRIPPER_FORCE:+--benchmark.gripper_drive_max_force=$GRIPPER_FORCE} --benchmark.record=true --benchmark.record_video_dir=$VID \
  --benchmark.output_dir=/workspace/output/${OUTNAME:-bmk_agent} --benchmark.pause_physics_during_inference=true --app.headless=true > /tmp/agent_sim_${PORT}_${TASK}.log 2>&1" && SIM_RC=0 || SIM_RC=$?
# 给 bmk/validity.py 判回合是否有效：仿真退出码（124 = 超时被杀）、回合结束时推理服务是否还活着
echo $SIM_RC > "$ROOT/$WORKREL/sim_rc"
kill -0 $SRV 2>/dev/null && echo 1 > "$ROOT/$WORKREL/server_alive" || echo 0 > "$ROOT/$WORKREL/server_alive"
docker cp geniesim4:/tmp/agent_sim_${PORT}_${TASK}.log "$ROOT/$WORKREL/sim.log" >/dev/null 2>&1 || true   # 仿真日志在容器里
kill $SRV 2>/dev/null || true
if [ "${BRIDGE:-}" = agent2act ]; then     # Agent2Act 在容器里，按它自己记下的 PID 停；桥按 PID 停
  docker exec geniesim4 bash -c "kill \$(cat /tmp/a2a_$PORT.pid) 2>/dev/null; rm -f /tmp/a2a_$PORT.pid" || true
  kill $BRIDGE_PID 2>/dev/null || true
fi
echo "== $TASK  ($STAMP)"
if [ "${BRIDGE:-}" = wam ]; then
python3 - "$ROOT/$WORKREL/wam_log.jsonl" <<'PY3'
import json, sys
try:
    L = [json.loads(l) for l in open(sys.argv[1])]
except FileNotFoundError:
    print("  没有 OpenWAM 转接记录（仿真没连上？）"); sys.exit()
inf = [l for l in L if l.get("event") == "infer"]
print(f"  Genie Sim 请求 {len(inf)} 次" + (f"，单次往返 {sum(l['wall_s'] for l in inf) / len(inf):.2f} s" if inf else ""))
if inf:
    print(f"  相机 {inf[0]['cams']}，未限幅时每步最大位置变化 {max(l['raw_step_max_m'] for l in inf):.3f} m")
for l in L:
    if l.get("event") not in ("infer",):
        print("  ", json.dumps(l, ensure_ascii=False)[:200])
PY3
elif [ "${BRIDGE:-}" = agent2act ]; then
python3 - "$ROOT/$WORKREL/bridge_calls.jsonl" <<'PY4'
import json, sys
try:
    L = [json.loads(l) for l in open(sys.argv[1])]
except FileNotFoundError:
    print("  没有桥的调用记录（Agent2Act 没调到模型？看 server.log）"); sys.exit()
ok = [l for l in L if not l.get("error") and not l.get("is_error")]
print(f"  模型调用 {len(L)} 次（成功 {len(ok)}），模型用时 {sum(l.get('secs') or 0 for l in L):.0f} s，"
      f"折合 ${sum(l.get('cost_usd') or 0 for l in L):.2f}，每次平均 {len(L) and sum(l.get('secs') or 0 for l in L) / len(L):.1f} s")
for l in L:
    if l.get("error") or l.get("is_error"):
        print("  出错：", json.dumps(l, ensure_ascii=False)[:200])
PY4
elif [ "${BRIDGE:-}" = pi05 ]; then
python3 - "$ROOT/$WORKREL/pi05_log.jsonl" <<'PY2'
import json, sys
try:
    L = [json.loads(l) for l in open(sys.argv[1])]
except FileNotFoundError:
    print("  没有 π0.5 转接记录（仿真没连上？）"); sys.exit()
inf = [l for l in L if l.get("event") == "infer"]
print(f"  推理请求 {len(inf)} 次" + (f"，单次往返 {sum(l['infer_s'] for l in inf) / len(inf):.2f} s" if inf else ""))
if inf:
    print(f"  相机 {inf[0]['cams']}，动作块 {inf[0]['act_shape']}，未限幅时每步最大关节变化 {max(l['raw_step_max'] for l in inf):.3f} rad")
for l in L:
    if l.get("event") not in ("infer",):
        print("  ", json.dumps(l, ensure_ascii=False)[:200])
PY2
else
python3 - "$ROOT/$WORKREL/agent_log.jsonl" <<'PY'
import json, sys
try:
    L = [json.loads(l) for l in open(sys.argv[1])]
except FileNotFoundError:
    print("  没有 Agent 记录（仿真没连上推理服务？）"); sys.exit()
dec = [l for l in L if l["event"] == "decision"]
secs = sum((d["meta"] or {}).get("secs") or 0 for d in dec)
cost = sum((d["meta"] or {}).get("cost_usd") or 0 for d in dec)
print(f"  决策 {len(dec)} 次，模型用时 {secs:.0f} s，折合 ${cost:.2f}")
cfg = next((l["privileged"] for l in L if l["event"] == "config"), None)
if cfg:
    print(f"  观测档位 {cfg['obs_level']}；模型看到的真值：{cfg['model_sees'] or '无'}；每档都给：{cfg.get('model_sees_always')}")
for l in L:
    if l["event"] == "decision":
        r = l.get("response") or {}
        print(f"  [{l['k']}] {r.get('skill')} {json.dumps(r.get('args'), ensure_ascii=False)}  — {r.get('why', (l.get('meta') or {}).get('error', ''))}"[:220])
    elif l["event"] == "skill_end":
        print(f"      → {l['report']}"[:200])
    elif l["event"] in ("done", "budget_exhausted", "connection_closed", "no_end_pose"):
        print(f"  {l['event']} {json.dumps(l.get('args') or l.get('error') or '', ensure_ascii=False)}"[:200])
PY
fi
echo "-- Genie Sim 自带检查："
docker exec geniesim4 bash -c "grep -hE 'Task completed successfully|Task failed|SCORE|score' /tmp/agent_sim_${PORT}_${TASK}.log | sed -E 's/^.*\[logger.py:[0-9]+\] //' | sort | uniq -c | head -8; grep -m3 -E 'Traceback|Error' /tmp/agent_sim_${PORT}_${TASK}.log | cut -c1-200" || true
echo "-- 录像：$VID    钩子：out/runs_agent/${STAMP}_${TASK}"
