#!/usr/bin/env bash
# 指令层：按回合文件（python -m bmk.referring 生成的 JSONL）逐条用 Agent 跑，结果清单追加到 <回合文件>.manifest.jsonl，
# 跑完用 bmk.instruction_metrics 出指标。在工作站宿主机上运行。
#   tools/instruction_bench.sh out/instr/locate.jsonl 0 3 5        # 跑第 0、3、5 条
#   TASK=g2op_manip_stock_and_straighten_shelf PORT=18999 OBS=o1 ...（缺省值见下）
# OBS 缺省 o1（给物体中心坐标）：e1 只给物体编号，模型从画面认出了商品也对不上编号，PER.LOCATE 的 object_id 答不了（2026-11-24 实测）
# 每条：INSTRUCTION=回合指令，BMK_SPEC=规格卡，BMK_BINDINGS=回合绑定，BMK_TRUTH=回合真值（distractors / spatial_confusers / ambiguous …）。
set -euo pipefail
. "$(dirname "$0")/_env.sh"; mss_sync   # code -> container mirror $MSS_CTR, see tools/_env.sh
EPS=${1:?用法：tools/instruction_bench.sh <回合文件.jsonl> <序号>...}
shift
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/.." && pwd)
TASK=${TASK:-g2op_manip_stock_and_straighten_shelf}
export PORT=${PORT:-18999} OUTNAME=${OUTNAME:-bmk_agent_b} OBS=${OBS:-o1} BASE_SHIFT=${BASE_SHIFT:-0.12} MAX_DECISIONS=${MAX_DECISIONS:-8}
MAN="${EPS%.jsonl}.manifest.jsonl"
for i in "$@"; do
  line=$(sed -n "$((i + 1))p" "$EPS")
  [ -n "$line" ] || { echo "第 $i 条不存在"; continue; }
  get() { python3 -c "import json,sys; d=json.loads(sys.argv[1]); v=d$2; print(v if isinstance(v,str) else json.dumps(v, ensure_ascii=False))" "$line"; }
  atom=$(get "$line" "['atom']")
  export STAMP=$(date +%Y%m%d-%H%M%S)
  export INSTRUCTION=$(get "$line" "['instruction']")
  export BMK_SPEC=$MSS_CTR/specs/atoms/$atom.yaml
  export BMK_BINDINGS=$(get "$line" "['bindings']")
  export BMK_TRUTH=$(get "$line" "['truth']")
  echo "== [$i] $(get "$line" "['variant']") p$(get "$line" "['paraphrase']")：$INSTRUCTION"
  "$HERE/agent_bench.sh" "$TASK" > "/tmp/instr_bench_${PORT}_$i.log" 2>&1 || echo "  agent_bench 退出码 $?（见 /tmp/instr_bench_${PORT}_$i.log）"
  RUN=$(dirname "$(find "$ROOT/out/runs_agent/${STAMP}_${TASK}" -name states.jsonl 2>/dev/null | head -1)")   # 钩子输出在下一层子目录
  if [ -f "$RUN/states.jsonl" ]; then
    python3 -c "import json,sys; print(json.dumps({'run_dir': sys.argv[1], 'episode': json.loads(sys.argv[2])}, ensure_ascii=False))" "$RUN" "$line" >> "$MAN"
    python3 -c "import json,sys; r=json.load(open(sys.argv[1]+'/result.json')); print('  答案', (r.get('answers') or {}).get('accepted'))" "$RUN" 2>/dev/null || true
  else
    echo "  没有录像：$RUN"
  fi
done
echo "清单：$MAN"
