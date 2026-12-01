#!/usr/bin/env bash
# 在开发机（mm-dev4 / mm-dev4b，宿主机模式）上起能力冒烟 BMK：devbox_launch.sh A|B <GPU 列表> [轮次标签]
#   A = PER/LNG/NPH/TOOL/BIM/DFM，B = PHY/SAF/REP/STT/MEM/PLN；FILTER=<任务正则> 只跑一部分。三种 case（ref / idle / wrong）各起一批
#   先 python3 tools/smoke/build.py --install <genie_sim 根目录> 装场景
cd "$(dirname "$0")/../.."
half=$1; gpus=$2; tag=${3:-}
[ -n "${FILTER:-}" ] && half=X
case $half in
  X) F="$FILTER" ;;
  A) F="g2op_cs_(per|lng|nph|tool|bim)_|g2crsbwuji" ;;
  B) F="g2op_cs_(phy|saf|rep|stt|mem|pln)_" ;;
esac
DL="$(date -d '+3 hours' '+%Y-%m-%d %H:%M')"
for c in ref idle wrong; do
  BMK_SITE=mm-dev4 SITE_NAME=$(hostname -s) PIN_GPU=1 GPUS="$gpus" SLOTS_PER_GPU=3 RUN_PREFIX=smoke${tag}_${c}_$half POLICY=ref \
    REF_SERVER=tools/smoke/smoke_server.py MANIFEST=configs/smoke/manifest_$c.json MAX_PARALLEL=6 bash tools/bmk.sh run "$DL" "$F"
  sleep 10
done
