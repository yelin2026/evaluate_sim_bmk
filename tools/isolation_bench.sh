#!/usr/bin/env bash
# 子任务隔离模式：从起始快照库（python -m bmk.isolation build 生成）里的快照开跑，按这一步的原子操作卡判。
# 结果清单追加到 out/isolation/<任务>/runs.manifest.jsonl，跑完用
#   python -m bmk.isolation report out/isolation/<任务>/runs.manifest.jsonl --chain <链式模式的任务回合>...
# 出隔离成功率、恢复误差、专家验收、误差累积。在工作站宿主机上运行。
#
#   tools/isolation_bench.sh out/isolation/<任务>/library.json [步骤] [每份快照回合数]
#   DECIDER=scripted（缺省）：专家从快照继续，只执行参考解里这一步及以后的技能（验收：成功率 ≥ 95%）
#   DECIDER=claude：被测 Agent；指令按原子操作卡的第一条说法、用契约里的中文品名填
# 其余环境变量照 agent_bench.sh（PORT 缺省 18999、OUTNAME、OBS、MAX_DECISIONS）。执行器参数（GRASP_DZ、STEPOUT_SCALE）取参考解 env。
set -euo pipefail
. "$(dirname "$0")/_env.sh"; mss_sync   # code -> container mirror $MSS_CTR, see tools/_env.sh
LIB=${1:?用法：tools/isolation_bench.sh <library.json> [步骤] [每份快照回合数]}
ONLY=${2:-}
N=${3:-1}
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/.." && pwd)
LIB=$(cd "$(dirname "$LIB")" && pwd)/$(basename "$LIB")
MAN="$(dirname "$LIB")/runs.manifest.jsonl"
export PORT=${PORT:-18999} OUTNAME=${OUTNAME:-bmk_agent_b} DECIDER=${DECIDER:-scripted}
TASK=$(python3 -c "import json,sys; print(json.load(open(sys.argv[1]))['task'])" "$LIB")
REFJ="$ROOT/specs/diagnosis/reference/${TASK}.json"
[ -f "$REFJ" ] && export GRASP_DZ=$(python3 -c "import json,sys; print(json.load(open(sys.argv[1]))['env'].get('GRASP_DZ', 0))" "$REFJ") \
                        STEPOUT_SCALE=$(python3 -c "import json,sys; print(json.load(open(sys.argv[1]))['env'].get('STEPOUT_SCALE', ''))" "$REFJ")
NE=$(python3 -c "import json,sys; print(len(json.load(open(sys.argv[1]))['entries']))" "$LIB")
for k in $(seq 1 "$N"); do
  for i in $(seq 0 $((NE - 1))); do
    eval "$(python3 - "$LIB" "$i" "$ONLY" "$ROOT" <<'EOF'
import json, os, shlex, sys
CTR = os.environ["MSS_CTR"]
lib, i, only, root = json.load(open(sys.argv[1])), int(sys.argv[2]), sys.argv[3], sys.argv[4]
e = lib["entries"][i]
if only and e["step"] != only:
    print("SKIP=1"); sys.exit()
sys.path.insert(0, root)
inst = ""
try:   # 指令：原子操作卡第一条说法，参数换成中文品名（Agent 用；专家不看）
    from bmk.composite import atom_spec
    from bmk.contract import AssetContract
    c = AssetContract.load(root + "/contracts/placeholder_geniesim.yaml")
    name = lambda v: c.instances[v].name_zh if isinstance(v, str) and v in c.instances else str(v).split(".")[-1]
    inst = atom_spec(e["atom"])["instructions"][0].format(**{k: name(v) for k, v in e["bindings"].items()})
except Exception as ex:
    inst = ""
snap = e["snapshot"].replace(root + "/", CTR + "/")
if not snap.startswith("/"):          # 库是在容器里用相对路径建的（out/isolation/...）：仿真在容器里按 $MSS_CTR 解析
    snap = CTR + "/" + snap
print(f"SKIP=0 STEP={shlex.quote(e['step'])} VAR={e['variant']} ATOM={shlex.quote(e['atom'])}")
print(f"export BMK_RESTORE={shlex.quote(snap + '@' + str(e['t']))}")
print(f"export BMK_SPEC={shlex.quote(CTR + '/specs/atoms/' + e['atom'] + '.yaml')}")
print(f"export BMK_BINDINGS={shlex.quote(json.dumps(e['bindings'], ensure_ascii=False))}")
print(f"EXPERT={shlex.quote(json.dumps(e['expert_script'], ensure_ascii=False))}")
print(f"INST={shlex.quote(inst)}")
EOF
)"
    [ "$SKIP" = 1 ] && continue
    if [ "$DECIDER" = scripted ]; then export SCRIPT=$EXPERT INSTRUCTION=""; else export SCRIPT="" INSTRUCTION=${INSTRUCTION_OVERRIDE:-$INST}; fi
    export STAMP=$(date +%Y%m%d-%H%M%S)
    echo "== [$STEP v$VAR #$k] $ATOM  $DECIDER  ${INSTRUCTION:-}"
    "$HERE/agent_bench.sh" "$TASK" > "/tmp/isolation_bench_${PORT}.log" 2>&1 || echo "  agent_bench 退出码 $?（见 /tmp/isolation_bench_${PORT}.log）"
    RUN=$(dirname "$(find "$ROOT/out/runs_agent/${STAMP}_${TASK}" -name states.jsonl 2>/dev/null | head -1)")
    if [ -f "$RUN/result.json" ]; then
      python3 -c "import json,sys; print(json.dumps({'run_dir': sys.argv[1], 'step': sys.argv[2], 'variant': int(sys.argv[3]), 'decider': sys.argv[4], 'task': sys.argv[5]}, ensure_ascii=False))" \
        "$RUN" "$STEP" "$VAR" "$DECIDER" "$TASK" >> "$MAN"
      python3 -c "
import json,sys; d=json.load(open(sys.argv[1]+'/result.json')); r=d.get('result') or {}; a=((d.get('restore') or {}).get('at_release') or {})
print('  ', '成功' if r.get('success') else '失败', r.get('end_reason'), '恢复误差', a.get('obj_max_err_m'), 'm', '有效' if d.get('valid', True) else '无效')" "$RUN" || true
    else
      echo "  没有录像：$RUN"
    fi
  done
done
echo "清单：$MAN"
