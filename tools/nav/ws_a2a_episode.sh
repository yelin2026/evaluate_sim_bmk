#!/usr/bin/env bash
# 工作站上跑一个移动版 G2 kosmo 回合：Agent2Act（a2a_nav_serve.py：加了导航技能 navigate_to）+ 判定钩子（真值文件给导航定位）。
#   tools/nav/ws_a2a_episode.sh <genie_sim 任务> <清单 JSON（相对仓库）> <Agent2Act 配置名> [输出名]
#   env：PORT（缺省 18986）、GF（夹爪 maxForce，缺省按清单 / 4）、MAX_WALL（墙钟上限秒，缺省 3600）、NAV_PARAMS、NAV_TUCK、
#        LLM_PORT（Gemini 代理端口，缺省 18990：tools/gemini_vertex_proxy.py，工作站 ADC；没起就起一个）、SETTLE（BMK_SETTLE_TIMEOUT）
# 例：tools/nav/ws_a2a_episode.sh g2m_manip_kosmo_move_orange_l1 configs/kosmo_g2m/move_orange.json g2crsb90d_nav_check.json
# 输出 out/nav_a2a/<输出名>/：hook/、video/、agent2act.jsonl、agent2act.trace/、nav_log.jsonl（导航技能事件）、server.log、sim.log
set -uo pipefail
HERE=$(cd "$(dirname "$0")/../.." && pwd -P)
export MSS_MIRROR=${MSS_MIRROR:-/home/yelin/codes/genie_sim/output/mss_nav2} MSS_CTR=${MSS_CTR:-/workspace/output/mss_nav2}
. "$HERE/tools/_env.sh"
# 自己的镜像目录：只同步代码，不动仓库的 out（_env.sh 的 mss_sync 会把仓库 out 软链接改到镜像，2026-11-28 因此弄断过别的窗口的 out）
mkdir -p "$MSS_MIRROR/out"
rsync -a --delete --exclude=/.git --exclude=/genie_sim_maxinsights --exclude=/out --exclude=__pycache__ --exclude=.venv_agent --exclude='._*' "$HERE/" "$MSS_MIRROR/"
TASK=$1; MAN=$2; CFG=$3; NAME=${4:-$(date +%Y%m%d_%H%M%S)_$TASK}
PORT=${PORT:-18986}
W=$MSS_CTR/out/nav_a2a/$NAME
mkdir -p "$MSS_MIRROR/out/nav_a2a/$NAME" && chmod 777 "$MSS_MIRROR/out/nav_a2a/$NAME"
read -r SPEC BIND < <(python3 -c "
import json,sys
m=[x for x in json.load(open('$HERE/$MAN')) if x['task']=='$TASK'][0]
print(m.get('spec','specs/tasks/K02.yaml'), json.dumps(m['bindings'],separators=(',',':')))")
PTYPE=$(python3 -c "import json;print(json.load(open('$HERE/configs/agent2act/$CFG'))['planner']['type'])")
if [ "$PTYPE" = gemini ]; then
  LLM_PORT=${LLM_PORT:-18990}
  if ! (exec 3<>/dev/tcp/127.0.0.1/$LLM_PORT) 2>/dev/null; then
    mkdir -p "$MSS_MIRROR/out/nav_a2a/llm_proxy"
    ( nohup python3 "$HERE/tools/gemini_vertex_proxy.py" --port "$LLM_PORT" --log "$MSS_MIRROR/out/nav_a2a/llm_proxy/gemini_calls.jsonl" \
      > "$MSS_MIRROR/out/nav_a2a/llm_proxy/proxy.log" 2>&1 < /dev/null & )
    for _ in $(seq 60); do (exec 3<>/dev/tcp/127.0.0.1/$LLM_PORT) 2>/dev/null && break; sleep 1; done
  fi
  (exec 3<>/dev/tcp/127.0.0.1/$LLM_PORT) 2>/dev/null || { echo "Gemini 代理 127.0.0.1:$LLM_PORT 没起来"; exit 3; }
fi
DEADLINE=$(( $(date +%s) + ${MAX_WALL:-3600} ))
echo "$BIND" > "$MSS_MIRROR/out/nav_a2a/$NAME/bind.json"
CFGF=$MSS_CTR/configs/agent2act/$CFG
if [ "$PTYPE" = gemini ]; then      # 工作站的 Gemini 代理端口和 P110 不同（配置里写的是 P110 的 19800）
  python3 -c "import json;d=json.load(open('$HERE/configs/agent2act/$CFG'));p=d['planner'];p['endpoint']=p['endpoint'].replace(':19800/',':${LLM_PORT:-18990}/');json.dump(d,open('$MSS_MIRROR/out/nav_a2a/$NAME/a2a_config.json','w'),indent=1)"
  CFGF=$W/a2a_config.json
fi
"$HERE/tools/gpu_slot.sh" docker exec -u isaac-sim -e CODE="$MSS_CTR" -e GF="${GF:-4}" -e SETTLE="${SETTLE:-}" -e NAV_OFF="${NAV_OFF:-0}" \
  -e NAV_TUCK="${NAV_TUCK:-1}" ${NAV_PARAMS:+-e NAV_PARAMS="$NAV_PARAMS"} geniesim4 \
  bash "$MSS_CTR/tools/nav/a2a_nav_episode.sh" "$TASK" "$SPEC" "$W/bind.json" "$CFGF" "$PORT" "$W" "$DEADLINE"
D=$MSS_MIRROR/out/nav_a2a/$NAME
echo "== $D"
python3 -c "
import json,glob
for f in sorted(glob.glob('$D/hook/2*/result.json'))[-1:]:
    r=json.load(open(f)); print('判定：', json.dumps(r.get('result'), ensure_ascii=False)[:600])
" 2>/dev/null
grep -h '"event": "job_' "$D/nav_log.jsonl" 2>/dev/null | cut -c1-300
