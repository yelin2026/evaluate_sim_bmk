#!/usr/bin/env bash
# 在工作站宿主机上运行：给任意 Genie Sim 任务跑一个“机器人不动”的回合，录状态 + 录像，检查评测钩子读到的东西对不对。
#   tools/task_probe.sh g2crsb90d_sandbox_store_checkout_juice
#   BMK_SPEC=... BMK_BINDINGS=... BMK_SELFTEST=... tools/task_probe.sh <任务>   # 需要时可带上判定 / 自检
# 等推理时暂停物理（Genie Sim 默认不暂停）：PAUSE=false 可关掉。
# 推理服务：tools/scripted_server.py（两臂保持不动，夹爪张开；开合值按构型选）。端口 $PORT（缺省 18995），Genie Sim 输出目录 /workspace/output/bmk_kosmo，
# 录像 out/videos/<时间>_kosmo_probe_<任务>/。打印：读到的物体、夹爪关节与限位、底盘、回合长度、钩子错误、Genie Sim 报错。
set -euo pipefail
. "$(dirname "$0")/../_env.sh"; mss_sync   # code -> container mirror $MSS_CTR, see tools/_env.sh
TASK=${1:?用法：tools/kosmo/probe.sh <任务名>}
PORT=${PORT:-18995}   # kosmo 接入专用端口，避开 18999 / 18998
HERE=$(cd "$(dirname "$0")/.." && pwd)
PAT="scripted_(grasp_|pick_)?serve[r]\\.py.*--port ${PORT}( |\$)"
kill_srv() { docker exec geniesim4 bash -c "ps -eo pid,args | grep -E '$PAT' | awk '{print \$1}' | xargs -r kill" || true; }
kill_srv
STAMP=$(date +%Y%m%d-%H%M%S)
OUTREL=out/runs_kosmo/${STAMP}_${TASK}       # 每次单独的钩子输出目录，不会和别的窗口的回合混在一起
# 夹爪指令约定随构型不同：OmniPicker 指令 = 关节角取负（-0.785 全开，0 全合）；
# G2 · 90d 平行夹爪指令直接是关节值（0 全开，-0.91 全合，见 genie_sim app/controllers/cloth_pin.py）
case $TASK in
  g2crsb90d_*) GOPEN=0.0;    GCLOSE=-0.91 ;;
  *)           GOPEN=-0.785; GCLOSE=0.0 ;;
esac
docker exec -u isaac-sim -d geniesim4 bash -lc "python3 $MSS_CTR/tools/scripted_server.py --port ${PORT} --close-at 999 --open-at 999 --end-at 600 --closed $GCLOSE --open $GOPEN > /tmp/kosmo_probe_srv_${PORT}.log 2>&1"
sleep 2
if ! docker exec geniesim4 bash -c "ps -eo args | grep -qE '$PAT'"; then echo "推理服务没起来"; exit 3; fi
VID=$MSS_CTR/out/videos/${STAMP}_kosmo_probe_${TASK}
ENV="BMK_OUT=$MSS_CTR/$OUTREL"
for v in BMK_SPEC BMK_BINDINGS BMK_SELFTEST BMK_INIT BMK_CONTRACT BMK_PRIMS BMK_FIND_PRIMS BMK_TEST_BASE_SHIFT BMK_SELFTEST_CLEAR BMK_CONTACTS BMK_STEPOUT_SCALE; do
  [ -n "${!v:-}" ] && ENV="$ENV $v='${!v}'"
done
docker exec -u isaac-sim geniesim4 bash -lc "$ENV timeout 900 $MSS_CTR/tools/bmk_bench.sh $TASK --infer-host localhost:${PORT} -- \
  --benchmark.instance_ids=0 --benchmark.record=true --benchmark.record_video_dir=$VID \
  --benchmark.output_dir=/workspace/output/bmk_kosmo --benchmark.pause_physics_during_inference=${PAUSE:-true} \
  --app.headless=true > /tmp/kosmo_probe_sim_${PORT}.log 2>&1" || true
kill_srv
D=$(ls -d "$HERE"/../$OUTREL/2* 2>/dev/null | tail -1 || true)
echo "== $TASK"
if [ -z "$D" ] || [ ! -f "$D/result.json" ]; then
  echo "仿真没有跑完，/tmp/kosmo_probe_sim_${PORT}.log："
  docker exec geniesim4 bash -c "grep -E 'Traceback|Error:|Exception|GPU crash|Unhandled' /tmp/kosmo_probe_sim_${PORT}.log | grep -v Warning | head -8"
  exit 2
fi
echo "运行目录 $D；录像 $VID"
python3 - "$D" <<'EOF'
import json, sys
d = sys.argv[1]
r = json.load(open(d + "/result.json"))
m = json.load(open(d + "/meta.json"))
L = [json.loads(l) for l in open(d + "/states.jsonl")]
s0, s1 = L[0], L[-1]
print(f"帧数 {len(L)}，t {s0['t']}–{s1['t']} s，控制步 {s1.get('step')}（{(s1.get('step') or 0) / max(s1['t'], 1e-9):.1f} 步/仿真秒）；"
      f"墙钟 {r['diag']['wall_end'] - r['diag']['wall_start']:.0f} s；钩子错误 {r['errors'][:3]}")
print("夹爪关节：", m.get("gripper_joints"))
print("夹爪（首帧 / 末帧）：", {h: (g['closed'], g['contacts']) for h, g in s0['grippers'].items()},
      {h: (g['closed'], g['contacts']) for h, g in s1['grippers'].items()})
print("底盘：", s0["robot"]["base"], "→", s1["robot"]["base"], " 跌倒" if s1.get("robot_fallen") else "")
print(f"物体 {len(s1['objects'])} 个：")
for k in sorted(s1["objects"]):
    a, b = s0["objects"].get(k), s1["objects"][k]
    size = [round(h - l, 3) for l, h in zip(*b["aabb"])]
    mv = max(abs(x - y) for x, y in zip(a["pos"], b["pos"])) if a else float("nan")
    print(f"  {k:48s} pos={[round(v, 3) for v in b['pos']]} size={size} 位移={mv:.3f}  prim={m['objects'].get(k)}")
j = {k: round(v, 3) for k, v in s1.get("joints", {}).items() if not k.startswith("robot.")}
print("铰接关节：", j)
if r.get("signals"):
    print("signals：", json.dumps(r["signals"], ensure_ascii=False)[:300])
EOF
echo "-- Genie Sim 日志里的检查器 / 报错："
docker exec geniesim4 bash -c "grep -E 'Action \[|Unhandled|fatal|Traceback|SCORE' /tmp/kosmo_probe_sim_${PORT}.log | sed -E 's/^.*logger.py:[0-9]+\] //' | sort | uniq -c | sort -rn | head -12"
