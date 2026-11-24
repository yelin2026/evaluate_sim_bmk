#!/usr/bin/env bash
# 在工作站宿主机上运行：kosmo BMK 基线回合（G2 版 g2op_manip_kosmo_*，Genie Sim 原生跑法），带判定钩子。
#   tools/kosmo/baseline_bench.sh pi05 microwave [回合数]     # openpi π0.5（pi05_base 零样本，ALOHA 配置）经 tools/pi05_bridge.py
#   tools/kosmo/baseline_bench.sh mock microwave 1            # 桥不连模型、原地小幅摆动（只测链路，不占模型显存）
#   tools/kosmo/baseline_bench.sh pi05 thermos 3
#   INSTANCE=0 PORT=18993 MIN_FREE_MB=16000 tools/kosmo/baseline_bench.sh ...
# 空操作下界、参考解上界用 tools/kosmo/ref_bench.sh idle-* / microwave|thermos（那边已有）。
#
# 共享 GPU 的规矩：先用 tools/gpu_slot.sh 拿 Isaac 槽位，再等空闲显存 ≥ MIN_FREE_MB（缺省 16 GB：π0.5 约 7–9 GB + Isaac 约 4–7 GB），
# 才起 π0.5 服务；回合跑完立刻停服务，不常驻占显存。π0.5 用 XLA_PYTHON_CLIENT_PREALLOCATE=false 按需分配。
# 每回合调 tools/agent_bench.sh（BRIDGE=pi05），输出：钩子 out/runs_agent/<时间>_<任务>/，转接记录 out/agent_work/<时间>_<任务>/，
# 汇总追加到 out/kosmo_baselines/results.jsonl（一行一回合）。
set -uo pipefail
POLICY=${1:?用法：tools/kosmo/baseline_bench.sh pi05|mock microwave|thermos [回合数]}
CASE=${2:?}
NEP=${3:-1}
HERE=$(cd "$(dirname "$0")/../.." && pwd)
. "$HERE/tools/_env.sh"
export PORT=${PORT:-18993} OUTNAME=${OUTNAME:-bmk_kosmo_baseline} INSTANCE=${INSTANCE:-0}
case $CASE in
  microwave) TASK=g2op_manip_kosmo_open_microwave
             export BMK_SPEC=$MSS_CTR/specs/atoms/ART.HINGE.OPEN.yaml BMK_BINDINGS='{"appliance":"Microwave"}' ;;
  thermos)   TASK=g2op_manip_kosmo_move_thermos
             export BMK_SPEC=$MSS_CTR/specs/atoms/PLACE.ON.yaml BMK_BINDINGS='{"obj":"KettleFrontLeft","surface":"kosmo_island.wing_top"}'
             export GRIPPER_FORCE=${GRIPPER_FORCE:-15} ;;   # 保温壶把手：力 4 时会绕把手转动掉落（见 kosmo-geniesim 记录）
  *) echo "未知用例 $CASE"; exit 1 ;;
esac
case $POLICY in
  pi05) export BRIDGE=pi05 PI_PORT=${PI_PORT:-18997} ;;
  mock) export BRIDGE=pi05 MOCK=1 ;;
  *) echo "未知策略 $POLICY（pi05|mock）"; exit 1 ;;
esac
SUMMARY=$MSS_MIRROR/out/kosmo_baselines/results.jsonl
mkdir -p "$(dirname "$SUMMARY")"
OPENPI=${OPENPI:-/data/yelin/openpi_work}
MIN_FREE_MB=${MIN_FREE_MB:-16000}

pi_up() {
  ss -ltn | grep -q ":$PI_PORT " && { echo "[baseline] π0.5 已在 $PI_PORT"; return 0; }
  (cd "$OPENPI/openpi" && OPENPI_DATA_HOME=$OPENPI/cache XLA_PYTHON_CLIENT_PREALLOCATE=false XLA_PYTHON_CLIENT_ALLOCATOR=platform \
    UV_CACHE_DIR=$OPENPI/uv_cache nohup ../uvenv/bin/uv run scripts/serve_policy.py --port "$PI_PORT" policy:checkpoint \
    --policy.config=pi05_aloha_pen_uncap --policy.dir=$OPENPI/cache/openpi-assets/checkpoints/pi05_base \
    > "$OPENPI/logs/serve_pi05_kosmo.log" 2>&1 &)
  for _ in $(seq 90); do ss -ltn | grep -q ":$PI_PORT " && { STARTED_PI=1; echo "[baseline] π0.5 起来了"; return 0; }; sleep 4; done
  echo "[baseline] π0.5 没起来："; tail -5 "$OPENPI/logs/serve_pi05_kosmo.log"; return 1
}
pi_down() { [ "${STARTED_PI:-0}" = 1 ] && pgrep -f "serve_polic[y].py --port $PI_PORT" | xargs -r kill; true; }

run_all() {
  trap pi_down EXIT
  # 拿到槽位后再等显存
  while :; do
    free=$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits | head -1)
    [ "$free" -ge "$MIN_FREE_MB" ] && break
    echo "[baseline] 空闲显存 ${free} MB < ${MIN_FREE_MB} MB，等 30 s"; sleep 30
  done
  [ "$POLICY" = pi05 ] && { pi_up || exit 3; }
  for k in $(seq "$NEP"); do
    STAMP=$(date +%Y%m%d-%H%M%S)
    echo "[baseline] === $POLICY $CASE 回合 $k/$NEP  ($STAMP)"
    STAMP=$STAMP "$HERE/tools/agent_bench.sh" "$TASK"
    RUN=$(ls -d "$HERE/out/runs_agent/${STAMP}_${TASK}"/2* 2>/dev/null | tail -1)
    python3 - "$RUN" "$HERE/out/agent_work/${STAMP}_${TASK}" "$POLICY" "$CASE" "$TASK" "$INSTANCE" "$STAMP" >> "$SUMMARY" <<'PY'
import json, sys, pathlib
run, work, policy, case, task, inst, stamp = sys.argv[1:]
rec = {"stamp": stamp, "policy": policy, "case": case, "task": task, "instance": int(inst), "run": run}
try:
    r = json.load(open(pathlib.Path(run) / "result.json"))
    res = r.get("result") or {}
    rec.update(success=res.get("success"), end_reason=res.get("end_reason"), first_achieved_t=res.get("first_achieved_t"),
               metrics=res.get("metrics"), failure_tags=res.get("failure_tags"), violations=res.get("violations"),
               hook_errors=(r.get("errors") or [])[:3])
except Exception as e:
    rec["error"] = f"no result.json: {e}"
w = pathlib.Path(work)
for f in ("sim_rc", "server_alive"):
    p = w / f
    rec[f] = p.read_text().strip() if p.exists() else None
log = w / "pi05_log.jsonl"
if log.exists():
    L = [json.loads(l) for l in open(log)]
    inf = [l for l in L if l.get("event") == "infer"]
    rec["requests"] = len(inf)
    rec["infer_s"] = round(sum(l["infer_s"] for l in inf) / len(inf), 3) if inf else None
print(json.dumps(rec, ensure_ascii=False, default=str))
PY
    tail -1 "$SUMMARY" | cut -c1-400
  done
}
export -f run_all pi_up pi_down 2>/dev/null
export POLICY CASE NEP HERE TASK SUMMARY OPENPI MIN_FREE_MB
# 按槽位锁跑；run_all 退出时 trap 停它自己起的 π0.5
"$HERE/tools/gpu_slot.sh" bash -c run_all
