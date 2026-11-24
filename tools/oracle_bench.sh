#!/usr/bin/env bash
# 诊断层 D2：真值替换成批跑。每组开关跑 N 回合，结果清单追加到 out/diag/<任务>.oracle.manifest.jsonl，跑完用
#   python -m bmk.oracles out/diag/<任务>.oracle.manifest.jsonl
# 出各组成功率、相对基线的提升和瓶颈判断。在工作站宿主机上运行。
#
#   tools/oracle_bench.sh specs/diagnosis/reference/g2op_manip_stock_and_straighten_shelf.json 5 base O1 O3 O4 O5 O2+O1
#
# 开关（组内用 + 连起来同时开）：
#   base 不开任何开关（对照组）
#   O1   真值目标：提示里直接给目标物体 id 和坐标（agent_server --oracle O1）
#   O2   真值站位：底座放到参考解的标准操作位（参考解 env.BASE_SHIFT；对照组用调用者的 BASE_SHIFT，缺省 0 = 任务原样）
#   O3   真值接触位姿：pick / place / upright 的抓法、放置点、手腕换成参考解的
#   O4   真值子目标序列：提示里给参考步骤
#   O5   特权控制器：不调模型，直接跑参考脚本（同时是可行性基线：它都做不到，说明场景或资产有问题，这批不计分）
# 其余环境变量照 agent_bench.sh：PORT（缺省 18999）、OUTNAME、OBS、MAX_DECISIONS、SETTLE_TIMEOUT；
# RESTORE=<失败回合目录>@<秒>：从失败前的存档开跑（设计文档的做法：只在失败案例上从快照重放，不重跑整条任务）。
set -euo pipefail
. "$(dirname "$0")/_env.sh"; mss_sync   # code -> container mirror $MSS_CTR, see tools/_env.sh
REFJ=${1:?用法：tools/oracle_bench.sh <参考解.json> <每组回合数> <开关组>...}
N=${2:?每组回合数}
shift 2
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/.." && pwd)
REFJ=$(cd "$(dirname "$REFJ")" && pwd)/$(basename "$REFJ")
ref() { python3 -c "import json,sys; d=json.load(open(sys.argv[1])); v=eval('d'+sys.argv[2]); print(v if isinstance(v,str) else json.dumps(v, ensure_ascii=False))" "$REFJ" "$1"; }
TASK=$(ref "['task']")
SPEC=$(ref "['spec']")
export BMK_SPEC=$MSS_CTR/$SPEC BMK_BINDINGS=$(ref "['bindings']") REFERENCE=$REFJ
export PORT=${PORT:-18999} OUTNAME=${OUTNAME:-bmk_agent_b} OBS=${OBS:-o1} MAX_DECISIONS=${MAX_DECISIONS:-20}
export GRASP_DZ=$(ref "['env'].get('GRASP_DZ', 0)") STEPOUT_SCALE=$(ref "['env'].get('STEPOUT_SCALE', '')")
[ -n "${RESTORE:-}" ] && export BMK_RESTORE=$RESTORE
BASE0=${BASE_SHIFT:-0}
REF_SHIFT=$(ref "['env'].get('BASE_SHIFT', 0)")
MAN=${MANIFEST:-$ROOT/out/diag/${TASK}.oracle.manifest.jsonl}
mkdir -p "$(dirname "$MAN")"
# 各组轮流跑（第 1 轮每组一回合，再第 2 轮 …），免得时间上的漂移（机器负载、平台版本）只落在某一组
for k in $(seq 1 "$N"); do
  for cfg in "$@"; do
    oracles=$(echo "$cfg" | tr '+' '\n' | grep -E '^O[1-5]$' | grep -v '^O2$' | grep -v '^O5$' | paste -sd, - || true)
    export ORACLE=$oracles BASE_SHIFT=$BASE0 DECIDER=claude SCRIPT=""
    case "+$cfg+" in *+O2+*) export BASE_SHIFT=$REF_SHIFT ;; esac
    case "+$cfg+" in *+O5+*) export DECIDER=scripted SCRIPT=$(ref "['script']") ORACLE="" BASE_SHIFT=$REF_SHIFT ;; esac
    export STAMP=$(date +%Y%m%d-%H%M%S)
    echo "== [$cfg #$k] ORACLE=${ORACLE:-无} BASE_SHIFT=$BASE_SHIFT DECIDER=$DECIDER"
    "$HERE/agent_bench.sh" "$TASK" > "/tmp/oracle_bench_${PORT}.log" 2>&1 || echo "  agent_bench 退出码 $?（见 /tmp/oracle_bench_${PORT}.log）"
    RUN=$(dirname "$(find "$ROOT/out/runs_agent/${STAMP}_${TASK}" -name states.jsonl 2>/dev/null | head -1)")
    if [ -f "$RUN/result.json" ]; then
      python3 -c "import json,sys; print(json.dumps({'run_dir': sys.argv[1], 'config': sys.argv[2], 'task': sys.argv[3], 'restore': sys.argv[4] or None}, ensure_ascii=False))" \
        "$RUN" "$cfg" "$TASK" "${RESTORE:-}" >> "$MAN"
      python3 -c "import json,sys; d=json.load(open(sys.argv[1]+'/result.json')); r=d.get('result') or {}; print('  ', '成功' if r.get('success') else '失败', r.get('end_reason'), '进度', r.get('progress'), '有效' if d.get('valid', True) else '无效')" "$RUN" || true
    else
      echo "  没有录像：$RUN"
    fi
  done
done
echo "清单：$MAN"
