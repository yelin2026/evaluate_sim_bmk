#!/usr/bin/env bash
# 启动段对照实验：同一组任务，每回合只给几分钟墙钟（跑到"仿真连上策略服务"之后就被截断），
# 量启动耗时随并发数和缓存位置怎么变。在跑仿真的机器上跑，参考解策略，不调模型。
#
#   tools/speed/startup_bench.sh <臂名> <并发数> [GPU 列表] [每回合分钟]
#   BMK_LOCAL_KIT_CACHE=1 tools/speed/startup_bench.sh local 4 2        # 本机 Kit 缓存对照臂
#   SLOTS=6 tools/speed/startup_bench.sh full24 24 "0 1 2 3"            # 每卡 6 槽，复现生产形态
#
# 参考解用 --task idle（站着不动）：generative-sim-bmk 生成的任务没有 kosmo 几何，参考解也只支持 idle；
# 启动段的耗时和策略无关，站着不动正好只量启动。
# 回合从 MANIFEST（逗号分隔，缺省取最近一次 run 的前 <并发数> 份）里按 FILTER（缺省 _l0$）选，
# 所以一个 BMK 只出一个回合、每个回合一个不同场景，贴近真实批次。
# 做完自动用 tools/speed/startup_profile.py 拆 pre / kit / scene 三节。
set -uo pipefail
ARM=${1:?臂名}; N=${2:?并发数}; GPUS_IN=${3:-2}; MINS=${4:-8}
HERE="$(cd "$(dirname "$0")" && pwd)"
. "$HERE/../kosmo/site.sh"
SIM=$SIM_ROOT
SRC_RUN=${SRC_RUN:-$(ls -td "$SIM"/runs/*/ 2>/dev/null | while read -r d; do
  [ -d "$d/code" ] && [ -f "$SIM/out/$(basename "$d")/run_config.json" ] && echo "$d" && break; done)}
[ -n "$SRC_RUN" ] || { echo "找不到可复制的 run（要有 code/ 和 run_config.json），用 SRC_RUN= 指定"; exit 2; }
SRC_ID=$(basename "${SRC_RUN%/}")

MANIFEST_IN=${MANIFEST:-$(python3 -c "
import json,sys
print(','.join(json.load(open(sys.argv[1]))['manifest'].split(',')[:int(sys.argv[2])]))" \
  "$SIM/out/$SRC_ID/run_config.json" "$N")}
FILTER=${FILTER:-_l0\$}

RUN_ID="spdstart_${ARM}_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$SIM/runs/$RUN_ID" "$SIM/out/$RUN_ID"
cp -a "$SRC_RUN/code" "$SIM/runs/$RUN_ID/code"
OUT="$SIM/out/$RUN_ID"

echo "[bench] 臂=$ARM 并发=$N GPU=$GPUS_IN 每回合 ${MINS} 分钟"
echo "[bench] 代码取自 $SRC_ID，清单 $(echo "$MANIFEST_IN" | tr ',' '\n' | wc -l) 份，过滤 $FILTER"
echo "[bench] run_id=$RUN_ID"

# 采样机器负载：每 5 s 一行，便于把启动变慢归到 CPU、CPFS 读还是显卡
( while :; do
    read -r l1 l5 l15 _ < /proc/loadavg
    rb=$(for p in $(pgrep -f "kit|isaac-sim" 2>/dev/null); do
           awk '/^read_bytes:/{print $2}' "/proc/$p/io" 2>/dev/null; done | awk '{s+=$1} END{print s+0}')
    gpu=$(nvidia-smi --query-gpu=index,utilization.gpu,memory.used --format=csv,noheader,nounits 2>/dev/null | tr '\n' ';')
    printf '{"wall": %s, "load1": %s, "load5": %s, "kit_read_bytes": %s, "gpu": "%s"}\n' \
      "$(date +%s)" "$l1" "$l5" "$rb" "$gpu" >> "$OUT/sysload.jsonl"
    sleep 5
  done ) & SAMPLER=$!
trap 'kill $SAMPLER 2>/dev/null' EXIT

DEADLINE=$(date -d "+$(( MINS + 25 )) minutes" "+%Y-%m-%d %H:%M")
( cd "$SIM/runs/$RUN_ID/code" && \
  TRACK=A POLICY=ref MANIFEST="$MANIFEST_IN" REF_ARGS="${REF_ARGS:---task idle}" \
  GPUS="$GPUS_IN" SLOTS_PER_GPU="${SLOTS:-$N}" MAX_PARALLEL="$N" \
  EP_WALL_MAX_MIN="$MINS" STARTUP_MAX_PER_HOST=${STARTUP_MAX_PER_HOST:-0} \
  bash tools/kosmo/p110_a2a_batch.sh "$RUN_ID" "$DEADLINE" "$FILTER" ) > "$OUT/bench.log" 2>&1

echo "[bench] 批次结束，拆启动段："
python3 "$HERE/startup_profile.py" "$OUT"
echo "[bench] 输出目录 $OUT"
