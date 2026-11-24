#!/usr/bin/env bash
# 诊断层 D3：难度扫描。沿一条轴逐档跑，结果清单追加到 out/diag/<任务>.<轴>.sweep.jsonl，跑完用
#   python -m bmk.sweep out/diag/<任务>.<轴>.sweep.jsonl --harder up|down --svg 曲线.svg
# 读出成功率跌到 50% 的能力边界。在工作站宿主机上运行；被测系统、规格卡、绑定照 agent_bench.sh 的环境变量给。
#
#   # 难度参数轴：写进回合绑定的 difficulty，由钩子按规格卡 init 摆出来（BMK_INIT=1），其余难度参数取最易档
#   AXIS_KIND=difficulty BMK_SPEC=$MSS_CTR/specs/atoms/DEX.REORIENT.yaml BMK_BINDINGS='{"obj":"..."}' \
#     tools/sweep_bench.sh <任务> rotation_deg 5 45 90 135 180
#   # 环境变量轴：如底座前移量 BASE_SHIFT（越小目标越远），用参考脚本测控制器自己的可达边界
#   AXIS_KIND=env DECIDER=scripted SCRIPT='[...]' BMK_SPEC=... BMK_BINDINGS=... tools/sweep_bench.sh <任务> BASE_SHIFT 1 0.16 0.12 0.08 0.04 0
set -euo pipefail
. "$(dirname "$0")/_env.sh"; mss_sync   # code -> container mirror $MSS_CTR, see tools/_env.sh
TASK=${1:?用法：tools/sweep_bench.sh <任务> <轴> <每档回合数> <值>...}
AXIS=${2:?轴}
N=${3:?每档回合数}
shift 3
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/.." && pwd)
KIND=${AXIS_KIND:-difficulty}
export PORT=${PORT:-18999} OUTNAME=${OUTNAME:-bmk_agent_b}
MAN=${MANIFEST:-$ROOT/out/diag/${TASK}.${AXIS}.sweep.jsonl}
mkdir -p "$(dirname "$MAN")"
B0=${BMK_BINDINGS:-"{}"}
for v in "$@"; do
  for k in $(seq 1 "$N"); do
    if [ "$KIND" = env ]; then
      export "$AXIS=$v"
    else
      # 规格卡里其余难度参数取第 0 档（最易），只改这一条轴
      export BMK_INIT=1 BMK_BINDINGS=$(python3 - "$B0" "$AXIS" "$v" "${BMK_SPEC:-}" <<'EOF'
import json, os, re, sys
b, axis, v, spec = json.loads(sys.argv[1]), sys.argv[2], sys.argv[3], sys.argv[4].replace(os.environ["MSS_CTR"] + "/", "")
try:
    import yaml
    diff = (yaml.safe_load(open(spec)) or {}).get("difficulty") or {}
except Exception:
    diff = {}
d = {k: vals[0] for k, vals in diff.items()}
d.update(b.get("difficulty") or {})
d[axis] = float(v) if re.fullmatch(r"-?\d+(\.\d+)?", v) else v
print(json.dumps({**b, "difficulty": d}, ensure_ascii=False))
EOF
)
    fi
    export STAMP=$(date +%Y%m%d-%H%M%S)
    echo "== [$AXIS = $v #$k]"
    "$HERE/agent_bench.sh" "$TASK" > "/tmp/sweep_bench_${PORT}.log" 2>&1 || echo "  agent_bench 退出码 $?（见 /tmp/sweep_bench_${PORT}.log）"
    RUN=$(dirname "$(find "$ROOT/out/runs_agent/${STAMP}_${TASK}" -name states.jsonl 2>/dev/null | head -1)")
    if [ -f "$RUN/result.json" ]; then
      python3 -c "import json,sys; print(json.dumps({'run_dir': sys.argv[1], 'axis': sys.argv[2], 'value': float(sys.argv[3]), 'task': sys.argv[4]}, ensure_ascii=False))" \
        "$RUN" "$AXIS" "$v" "$TASK" >> "$MAN"
      python3 -c "import json,sys; d=json.load(open(sys.argv[1]+'/result.json')); r=d.get('result') or {}; print('  ', '成功' if r.get('success') else '失败', r.get('end_reason'), '有效' if d.get('valid', True) else '无效')" "$RUN" || true
    else
      echo "  没有录像：$RUN"
    fi
  done
done
echo "清单：$MAN"
