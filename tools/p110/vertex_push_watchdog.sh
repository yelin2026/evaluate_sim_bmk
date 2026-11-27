#!/usr/bin/env bash
# cron 看门狗：推送进程（push_vertex_token_ws.sh）不在就拉起，开机后也由它拉起。
#   crontab: */10 * * * * bash ~/codes/maxinsights_sim_self/tools/p110/vertex_push_watchdog.sh
#            @reboot      sleep 60; bash ~/codes/maxinsights_sim_self/tools/p110/vertex_push_watchdog.sh
cd "$(dirname "$0")/../.." || exit 1
pgrep -f "tools/p110/push_vertex_token_ws.sh" >/dev/null && exit 0
mkdir -p ~/.cache
echo "[watchdog] $(date "+%F %T") 推送进程不在，重新启动" >> ~/.cache/vertex_push.log
setsid nohup bash tools/p110/push_vertex_token_ws.sh >> ~/.cache/vertex_push.log 2>&1 < /dev/null &
