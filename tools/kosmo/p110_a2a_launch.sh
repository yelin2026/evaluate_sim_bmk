#!/usr/bin/env bash
# 在 Mac 上跑（远程发起）：把工作站的当前代码 / kosmo 任务 / genie_sim 本地改动同步到仿真机，然后在那里后台启动
# tools/kosmo/p110_a2a_batch.sh。仿真机由站点配置定：BMK_SITE=<名字>（configs/site/<名字>.env，缺省 p110），
# ssh 别名 SIM_HOST（缺省 P110_HOST / P110）。在仿真机本机上直接跑用 tools/bmk.sh run，不用这个脚本。
#   POLICY=ref MAX_PARALLEL=15 bash p110_a2a_launch.sh "<截止>"     # 可行性检查：15 个布局全用读真值的参考解跑（不调模型、不起看门狗）
#   [QUOTA_RESET="2026-11-25 02:10"] bash p110_a2a_launch.sh "<截止时间，如 2026-11-25 07:00>" [任务名过滤正则]
# 打印 run id；进度看仿真机上 $SIM_ROOT/out/<run_id>/batch.log
set -euo pipefail
DEADLINE=${1:?截止时间}; FILTER=${2:-.}
. "$(dirname "$0")/site.sh"
WS=${WS_HOST:-gpu}; P=${SIM_HOST:-${P110_HOST:-P110}}
UIDOPT=${CTR_UID:+chown -R $CTR_UID:$CTR_UID}
REPO=/home/yelin/codes/maxinsights_sim_self
KOSMO_WS=/home/yelin/codes/genie_sim_assets/background/kosmo_appliances
RUN_ID=${RUN_PREFIX:-${POLICY:-a2a}}_$(date +%Y%m%d_%H%M%S)
CODE_VER=$(ssh "$WS" "cd $REPO && echo \$(git rev-parse --short HEAD)\$(git diff --quiet HEAD -- bmk tools configs contracts specs || echo +本地改动)")
ssh "$WS" "tar --warning=no-file-changed -C $REPO --exclude=.git --exclude=./genie_sim_maxinsights --exclude=out --exclude=.venv_agent --exclude=__pycache__ -cf - . || [ \$? -eq 1 ]" \
  | ssh "$P" "mkdir -p $SIM_ROOT/runs/$RUN_ID/code && tar -C $SIM_ROOT/runs/$RUN_ID/code -xf - && echo '$CODE_VER' > $SIM_ROOT/runs/$RUN_ID/code/CODE_VERSION"
# CODE_ONLY=1：只同步评测代码，不动 P110 上共用的 kosmo 资产和 genie_sim（别的会话在用；诊断批默认这样）
[ "${CODE_ONLY:-0}" = 1 ] || ssh "$WS" "tar -C $KOSMO_WS -cf - tasks genie_g2 physics" | ssh "$P" "tar -C $ASSETS_DIR/background/kosmo_appliances -xf - ${UIDOPT:+&& $UIDOPT $ASSETS_DIR/background/kosmo_appliances}"
[ "${CODE_ONLY:-0}" = 1 ] || ssh "$WS" "cd /home/yelin/codes/genie_sim && git ls-files -m -o --exclude-standard -- source | grep -v __pycache__ | tar -cf - -T -" \
  | ssh "$P" "tar -C $GENIE_SIM_DIR -xf - ${UIDOPT:+&& $UIDOPT $GENIE_SIM_DIR/source}"
ssh "$P" "mkdir -p $SIM_ROOT/out/$RUN_ID && BMK_SITE=${BMK_SITE:-p110} GPUS='$GPUS' ORACLE='${ORACLE:-}' SWEEP_START_ALPHA='${SWEEP_START_ALPHA:-}' POLICY=${POLICY:-a2a} MANIFEST=${MANIFEST:-configs/kosmo_g2/manifest.json} REF_SERVER=${REF_SERVER:-tools/kosmo/ref_server.py} REF_ARGS='${REF_ARGS:-}' SLOTS_PER_GPU=$SLOTS_PER_GPU MAX_PARALLEL=${MAX_PARALLEL:-3} A2A_CONFIG=${A2A_CONFIG:-g2_opus55_v2.json} nohup bash $SIM_ROOT/runs/$RUN_ID/code/tools/kosmo/p110_a2a_batch.sh $RUN_ID '$DEADLINE' '$FILTER' > $SIM_ROOT/out/$RUN_ID/batch.log 2>&1 < /dev/null &"
# 看门狗：额度暂停 / 续跑，全部结束后自动汇总、剪视频、出两份报告（report/<run_id>/report/）
# 不起看门狗：参考解（POLICY=ref）、Gemini（没有额度暂停）、诊断批（ORACLE / SWEEP_START_ALPHA，从头跑、不续跑）
[ "${POLICY:-a2a}" = ref ] || [ -n "${ORACLE:-}${SWEEP_START_ALPHA:-}" ] || [[ "${A2A_CONFIG:-}" == *gemini* ]] || ssh "$P" "cd /tmp && SIM_ROOT=$SIM_ROOT ROOTFS=$ROOTFS HOST_PY=$HOST_PY nohup $HOST_PY $SIM_ROOT/runs/$RUN_ID/code/tools/kosmo/p110_a2a_watchdog.py $RUN_ID --deadline '$DEADLINE' ${QUOTA_RESET:+--reset '$QUOTA_RESET'} > $SIM_ROOT/out/watchdog_$RUN_ID.stdout 2>&1 < /dev/null &"
echo "$RUN_ID"
echo "报告：$P $SIM_ROOT/report/$RUN_ID/report/{five_layer,pipeline}/index.html（跑完自动生成）"
