#!/usr/bin/env bash
# 在 Mac 上跑：把工作站的当前代码 / kosmo 任务 / genie_sim 本地改动同步到 P110（同 tools/p110/run_on_p110.sh），
# 然后在 P110 后台启动 tools/kosmo/p110_a2a_batch.sh（Opus 5.5 + Agent2Act 并行跑 G2 kosmo 回合）。
#   POLICY=ref MAX_PARALLEL=15 bash p110_a2a_launch.sh "<截止>"     # 可行性检查：15 个布局全用读真值的参考解跑（不调模型、不起看门狗）
#   [QUOTA_RESET="2026-11-25 02:10"] bash p110_a2a_launch.sh "<截止时间，如 2026-11-25 07:00>" [任务名过滤正则]
# 打印 run id；进度看 P110 上 /mnt/data/yelin/sim/out/<run_id>/batch.log
set -euo pipefail
DEADLINE=${1:?截止时间}; FILTER=${2:-.}
WS=${WS_HOST:-gpu}; P=${P110_HOST:-P110}
REPO=/home/yelin/codes/maxinsights_sim_self
KOSMO_WS=/home/yelin/codes/genie_sim_assets/background/kosmo_appliances
RUN_ID=${POLICY:-a2a}_$(date +%Y%m%d_%H%M%S)
CODE_VER=$(ssh "$WS" "cd $REPO && echo \$(git rev-parse --short HEAD)\$(git diff --quiet HEAD -- bmk tools configs contracts specs || echo +本地改动)")
ssh "$WS" "tar --warning=no-file-changed -C $REPO --exclude=.git --exclude=out --exclude=.venv_agent --exclude=__pycache__ -cf - . || [ \$? -eq 1 ]" \
  | ssh "$P" "mkdir -p /mnt/data/yelin/sim/runs/$RUN_ID/code && tar -C /mnt/data/yelin/sim/runs/$RUN_ID/code -xf - && echo '$CODE_VER' > /mnt/data/yelin/sim/runs/$RUN_ID/code/CODE_VERSION"
ssh "$WS" "tar -C $KOSMO_WS -cf - tasks genie_g2 physics" | ssh "$P" "tar -C /mnt/data/yelin/sim/genie_sim_assets/background/kosmo_appliances -xf - && chown -R 1234:1234 /mnt/data/yelin/sim/genie_sim_assets/background/kosmo_appliances"
ssh "$WS" "cd /home/yelin/codes/genie_sim && git ls-files -m -o --exclude-standard -- source | grep -v __pycache__ | tar -cf - -T -" \
  | ssh "$P" "tar -C /mnt/data/yelin/sim/genie_sim -xf - && chown -R 1234:1234 /mnt/data/yelin/sim/genie_sim/source"
ssh "$P" "mkdir -p /mnt/data/yelin/sim/out/$RUN_ID && POLICY=${POLICY:-a2a} MANIFEST=${MANIFEST:-configs/kosmo_g2/manifest.json} REF_SERVER=${REF_SERVER:-tools/kosmo/ref_server.py} REF_ARGS='${REF_ARGS:-}' SLOTS_PER_GPU=${SLOTS_PER_GPU:-3} MAX_PARALLEL=${MAX_PARALLEL:-3} A2A_CONFIG=${A2A_CONFIG:-g2_opus55_v2.json} nohup bash /mnt/data/yelin/sim/runs/$RUN_ID/code/tools/kosmo/p110_a2a_batch.sh $RUN_ID '$DEADLINE' '$FILTER' > /mnt/data/yelin/sim/out/$RUN_ID/batch.log 2>&1 < /dev/null &"
# 看门狗：额度暂停 / 续跑，全部结束后自动汇总、剪视频、出两份报告（report/<run_id>/report/）
[ "${POLICY:-a2a}" = ref ] || ssh "$P" "cd /tmp && nohup /usr/bin/python3.11 /mnt/data/yelin/sim/runs/$RUN_ID/code/tools/kosmo/p110_a2a_watchdog.py $RUN_ID --deadline '$DEADLINE' ${QUOTA_RESET:+--reset '$QUOTA_RESET'} > /mnt/data/yelin/sim/out/watchdog_$RUN_ID.stdout 2>&1 < /dev/null &"
echo "$RUN_ID"
echo "报告：P110 /mnt/data/yelin/sim/report/$RUN_ID/report/{five_layer,pipeline}/index.html（跑完自动生成）"
