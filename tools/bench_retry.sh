#!/usr/bin/env bash
# 跑一个回合，回合无效（仿真崩溃、推理服务断连 / 出错、初始化没摆好，判据见 bmk/validity.py）就自动重跑，最多 RETRIES 次。
# 被测模型自己的失败算有效回合，不重跑。参数和环境变量原样交给 tools/agent_bench.sh：
#   tools/bench_retry.sh g2op_manip_stock_and_straighten_shelf
#   RETRIES=3 BRIDGE=wam STEPOUT_SCALE=6 tools/bench_retry.sh <任务>
#   RETRY_WAIT=60 …                                  # 两次尝试之间等多少秒（缺省 30）
# 每次尝试追加一行到 out/runs_agent/attempts.jsonl（任务、时间戳、第几次、有效与否、原因）；最终有效的那次是计分回合。
set -uo pipefail
TASK=${1:?用法：tools/bench_retry.sh <任务名>}
RETRIES=${RETRIES:-2}
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/.." && pwd)
mkdir -p "$ROOT/out/runs_agent"
for ((i = 0; i <= RETRIES; i++)); do
  export STAMP=$(date +%Y%m%d-%H%M%S)
  echo "== 第 $((i + 1)) 次（共最多 $((RETRIES + 1)) 次）：$TASK  $STAMP"
  "$HERE/agent_bench.sh" "$TASK"
  WORK="$ROOT/out/agent_work/${STAMP}_${TASK}"
  HOOK="$ROOT/out/runs_agent/${STAMP}_${TASK}"
  (cd "$ROOT" && python3 -m bmk.validity "$HOOK" "$WORK")
  rc=$?
  python3 - "$ROOT/out/runs_agent/attempts.jsonl" "$TASK" "$STAMP" "$i" "$WORK/validity.json" <<'PY'
import json, sys, time
out, task, stamp, i, vpath = sys.argv[1:]
try:
    v = json.load(open(vpath))
except (OSError, json.JSONDecodeError):
    v = {"valid": False, "kinds": ["unknown"], "reasons": [{"kind": "unknown", "reason": "没有 validity.json"}]}
with open(out, "a", encoding="utf-8") as f:
    f.write(json.dumps({"task": task, "stamp": stamp, "attempt": int(i) + 1, "valid": v["valid"], "kinds": v.get("kinds"),
                        "reasons": [r["reason"] + (f"（{r['count']} 次）" if r.get("count", 1) > 1 else "") for r in v.get("reasons", [])], "wall": time.time()}, ensure_ascii=False) + "\n")
PY
  if [ $rc -eq 0 ]; then
    echo "== 有效回合：$STAMP（第 $((i + 1)) 次）"
    exit 0
  fi
  [ $i -lt $RETRIES ] && echo "== 回合无效，${RETRY_WAIT:-30} 秒后重跑" && sleep "${RETRY_WAIT:-30}"   # 给服务 / 仿真恢复的时间
done
echo "== 连续 $((RETRIES + 1)) 次无效，放弃：$TASK（见 out/runs_agent/attempts.jsonl）"
exit 2
