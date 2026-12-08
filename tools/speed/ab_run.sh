#!/usr/bin/env bash
# 测速 A/B 小驱动（12-07）：不走 p110_a2a_batch.sh 的共享队列 / 槽锁 / host_running 计数，直接按批处理同样的方式
# 起 p110_a2a_episode.sh，用独立的 Agent2Act 端口和 ROS 域号，不占也不挤别的批次的名额。宿主机模式（开发机）专用。
#   BMK_SITE=mm-dev4 SITE_NAME=mm-dev4b MANIFEST=<清单,…> A2A_CONFIG=<配置> \
#   AB_GPUS="<卡…>"（回合轮流分） AB_PORT_BASE=19700 AB_DOMAIN_BASE=150 AB_EP_MIN=40 [其它 BMK_* 开关] \
#     bash tools/speed/ab_run.sh <run_id> <任务>…
# 输出 $SIM_ROOT/out/<run_id>/<任务>/（同批处理）；代码快照 $SIM_ROOT/runs/<run_id>/code
set -uo pipefail
REPO=$(cd "$(dirname "$0")/../.." && pwd)
source "$REPO/tools/kosmo/site.sh"
RID=$1; shift
SIM=$SIM_ROOT
CODE_HOST=$SIM/runs/$RID/code
OUTB=$SIM/out/$RID
mkdir -p "$CODE_HOST" "$OUTB"
tar -C "$REPO" --exclude=.git --exclude=./genie_sim_maxinsights --exclude=out --exclude='.venv*' --exclude=__pycache__ -cf - . | tar -C "$CODE_HOST" -xf -
env | grep -E '^(BMK_|SKILL_|NAV_|AB_|A2A_CONFIG|MANIFEST|TRACK|EP_)' | sort > "$OUTB/ab_env.txt"
i=0
for task in "$@"; do
  read -r spec gf sc < <("$HOST_PY" - "$CODE_HOST" "$MANIFEST" "$OUTB" "$task" <<'PY'
import json, os, sys
code, mans, outb, task = sys.argv[1:5]
m = next(m for f in mans.split(",") for m in json.load(open(os.path.join(code, f))) if m["task"] == task)
json.dump(m["bindings"], open(f"{outb}/{task}.bind.json", "w"), ensure_ascii=False)
if m.get("hook_env"):
    json.dump(m["hook_env"], open(f"{outb}/{task}.env.json", "w"), ensure_ascii=False)
print(m["spec"], m.get("gripper_force") or 4, m.get("stepout_scale") or 2)
PY
)
  port=$((${AB_PORT_BASE:-19700} + i)); dom=$((${AB_DOMAIN_BASE:-150} + i))
  read -r -a GL <<< "${AB_GPUS:?AB_GPUS}"; g=${GL[$(( i % ${#GL[@]} ))]}
  dl=$(( $(date +%s) + ${AB_EP_MIN:-40} * 60 + 600 ))
  echo "[ab] $task → GPU $g 端口 $port 域 $dom $(date +%T)"
  ( export CODE="$CODE_HOST" OUT="$OUTB" WORKSPACE="$GENIE_SIM_DIR" RUNS_DIR="$SIM/out" P110_GPU="$g" \
      POLICY=a2a MANIFEST="$MANIFEST" TRACK=A KOSMO="$ASSETS_DIR/background/kosmo_appliances" ROS_DOMAIN_ID=$dom
    export BMK_LD_EXTRA="${HOST_LD_EXTRA:-}" BMK_GPU="$g"
    cd /tmp && ${HOSTENV:+$HOSTENV} bash "$CODE_HOST/tools/kosmo/p110_a2a_episode.sh" "$task" "$spec" "$OUTB/$task.bind.json" "$port" "$gf" "$dl" "$sc" "$A2A_CONFIG"
  ) > "$OUTB/$task.ctr.log" 2>&1 < /dev/null &
  i=$((i + 1))
  sleep "${AB_STAGGER_S:-10}"
done
wait
echo "[ab] 全部结束 $(date +%T)"
