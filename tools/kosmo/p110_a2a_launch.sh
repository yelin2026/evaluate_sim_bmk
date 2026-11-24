#!/usr/bin/env bash
# 在 Mac 上跑：把工作站的当前代码 / kosmo 任务 / genie_sim 本地改动同步到 P110（同 tools/p110/run_on_p110.sh），
# 然后在 P110 后台启动 tools/kosmo/p110_a2a_batch.sh（Opus 5.5 + Agent2Act 并行跑 G2 kosmo 回合）。
#   bash p110_a2a_launch.sh "<截止时间，如 2026-11-25 07:00>" [任务名过滤正则]
# 打印 run id；进度看 P110 上 /mnt/data/yelin/sim/out/<run_id>/batch.log
set -euo pipefail
DEADLINE=${1:?截止时间}; FILTER=${2:-.}
WS=${WS_HOST:-gpu}; P=${P110_HOST:-P110}
REPO=/home/yelin/codes/maxinsights_sim_self
KOSMO_WS=/home/yelin/codes/genie_sim_assets/background/kosmo_appliances
RUN_ID=a2a_$(date +%Y%m%d_%H%M%S)
ssh "$WS" "tar --warning=no-file-changed -C $REPO --exclude=.git --exclude=out --exclude=.venv_agent --exclude=__pycache__ -cf - . || [ \$? -eq 1 ]" \
  | ssh "$P" "mkdir -p /mnt/data/yelin/sim/runs/$RUN_ID/code && tar -C /mnt/data/yelin/sim/runs/$RUN_ID/code -xf -"
ssh "$WS" "tar -C $KOSMO_WS -cf - tasks genie_g2" | ssh "$P" "tar -C /mnt/data/yelin/sim/genie_sim_assets/background/kosmo_appliances -xf - && chown -R 1234:1234 /mnt/data/yelin/sim/genie_sim_assets/background/kosmo_appliances"
ssh "$WS" "cd /home/yelin/codes/genie_sim && git ls-files -m -o --exclude-standard -- source | grep -v __pycache__ | tar -cf - -T -" \
  | ssh "$P" "tar -C /mnt/data/yelin/sim/genie_sim -xf - && chown -R 1234:1234 /mnt/data/yelin/sim/genie_sim/source"
ssh "$P" "mkdir -p /mnt/data/yelin/sim/out/$RUN_ID && SLOTS_PER_GPU=${SLOTS_PER_GPU:-3} MAX_PARALLEL=${MAX_PARALLEL:-3} A2A_CONFIG=${A2A_CONFIG:-g2_opus55_low.json} nohup bash /mnt/data/yelin/sim/runs/$RUN_ID/code/tools/kosmo/p110_a2a_batch.sh $RUN_ID '$DEADLINE' '$FILTER' > /mnt/data/yelin/sim/out/$RUN_ID/batch.log 2>&1 < /dev/null &"
echo "$RUN_ID"
