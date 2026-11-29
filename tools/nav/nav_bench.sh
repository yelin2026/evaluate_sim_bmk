#!/usr/bin/env bash
# 工作站上跑超市导航测评（geniesim4 容器、tools/gpu_slot.sh 排队）：同步代码到自己的镜像目录 → 逐个用例 run_case.py → 汇总。
#   tools/nav/nav_bench.sh [用例 id ...]        # 不给就跑 configs/nav/store_cases.json 里全部
#   RUN=<输出名> PORT=18987 POLICY=nav|idle GPU_SLOTS=2
# 输出 out/nav/<RUN>/<用例>/（见 tools/nav/run_case.py）和 out/nav/<RUN>/summary.json（tools/nav/summarize.py）。
# 代码镜像用自己的目录（MSS_MIRROR=genie_sim/output/mss_nav），不碰别的会话的 maxinsights_sim_self 镜像。
set -euo pipefail
HERE=$(cd "$(dirname "$0")/../.." && pwd)
export MSS_MIRROR=${MSS_MIRROR:-/home/yelin/codes/genie_sim/output/mss_nav} MSS_CTR=${MSS_CTR:-/workspace/output/mss_nav}
. "$HERE/tools/_env.sh"
# 自己的镜像目录：只同步代码，不动仓库的 out（_env.sh 的 mss_sync 会把仓库 out 软链接改到镜像，2026-11-28 因此弄断过别的窗口的 out）
mkdir -p "$MSS_MIRROR/out"
rsync -a --delete --exclude=/.git --exclude=/genie_sim_maxinsights --exclude=/out --exclude=__pycache__ --exclude=.venv_agent --exclude='._*' "$HERE/" "$MSS_MIRROR/"
RUN=${RUN:-store_$(date +%Y%m%d_%H%M%S)}
PORT=${PORT:-18987}
OUT=$MSS_CTR/out/nav/$RUN
mkdir -p "$MSS_MIRROR/out/nav/$RUN" && chmod 777 "$MSS_MIRROR/out/nav/$RUN"
docker exec -u isaac-sim geniesim4 bash -lc "python3 $MSS_CTR/tools/nav/build_nav_task.py" >/dev/null
IDS=("$@")
if [ ${#IDS[@]} -eq 0 ]; then
  mapfile -t IDS < <(python3 -c "import json;[print(c['id']) for c in json.load(open('$HERE/configs/nav/store_cases.json'))['cases']]")
fi
for id in "${IDS[@]}"; do
  echo "== $id"
  "$HERE/tools/gpu_slot.sh" docker exec -u isaac-sim geniesim4 bash -lc \
    "cd /tmp && python3 $MSS_CTR/tools/nav/run_case.py $id --out $OUT --port $PORT --policy ${POLICY:-nav} ${CASE_ARGS:-}" \
    | tail -1 | cut -c1-400 || echo "$id 出错"
done
docker exec -u isaac-sim geniesim4 bash -lc "python3 $MSS_CTR/tools/nav/summarize.py $OUT" || true
echo "== $MSS_MIRROR/out/nav/$RUN"
