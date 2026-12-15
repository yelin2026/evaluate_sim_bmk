#!/usr/bin/env bash
# 链式批跑完后的诊断跟进（12-08 用户：隔离模式、真值替换、难度扫描以后默认就跑）。p110_a2a_batch.sh 在链式整批结束时
# 自动在后台调（DIAG_FOLLOWUP=0 关；缺省只对 A 轨的模型批次开）；也可以手动补跑一批已经跑完的链式：
#   BMK_SITE=<机器> bash tools/kosmo/diag_followup.sh launch <链式 run_id>
# 做的事：
#   1. diag_followup.py plan：从链式回合的存档定隔离起点、定参考站位，写跟进清单和隔离回合清单（<链式输出>/followup/）
#   2. 起跟进批次（都用 tools/bmk.sh run，被测方 / A2A 配置 / 轨道 / 每回合墙钟上限和链式相同，不再出各自的报告）：
#        iso         子任务隔离（ISOLATION=0 关）
#        gt_nav      D2：A 轨 navigate_to.goal 换参考站位（报告里的 O2）      ┐
#        gt_reach    D2：A 轨 reach 的点和接近方向换真值（报告里的 O3）       │ DIAG=0 全关；DIAG_GROUPS 改组
#        sweep:0 / sweep:0.5   D3：开局在参考站位和原始开局之间插值           ┘
#      每任务缺省 2 个布局（DIAG_LAYOUTS）× 1 回合；隔离每个检查点 2 回合（ISO_REPS）
#   3. 等所有跟进批次跑完（之前清单叫 followups.running.json），重出链式的报告：bmk.sh report 读 <链式输出>/followup/followups.json，
#      汇出 isolation.json（Subtask 页）和 diag_d2d3.json（Diagnosis 7.7 节）
# FOLLOWUP_HOURS（缺省 12）：跟进批次的截止时间 = 现在 + 这么多小时。
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
. "$HERE/site.sh"
cmd=${1:-}; RID=${2:-}
[ "$cmd" = launch ] && [ -n "$RID" ] || { sed -n 2,16p "$0"; exit 2; }
OUTB=$SIM_ROOT/out/$RID
F=$OUTB/followup
CFG=$OUTB/run_config.json
[ -f "$CFG" ] || { echo "[followup] 没有 $CFG"; exit 2; }
mkdir -p "$F"
log() { echo "[followup] $* $(date '+%m-%d %T')" | tee -a "$F/followup.log"; }
read -r MAN A2A TRACK_C EPW ROBOT_C < <("$HOST_PY" -c "import json,sys;c=json.load(open(sys.argv[1]));print(c['manifest'],c['a2a_config'],c.get('track') or '-',c.get('ep_wall_max_min') or '-',c.get('robot') or 'g2')" "$CFG")
[ "$TRACK_C" = - ] && TRACK_C=
[ "$EPW" = - ] && EPW=
NOISO=(); [ "${ISOLATION:-1}" = 0 ] && NOISO=(--no-isolation)
NODIAG=(); [ "${DIAG:-1}" = 0 ] && NODIAG=(--no-diag)
# 规划在镜像 python 里跑（要 yaml）；链式快照的代码目录里有装好的评测包判定卡
if ! site_py "$HERE/diag_followup.py" plan "$OUTB" --code "$REPO" --manifest "$MAN" --out "$F" \
     --groups "${DIAG_GROUPS:-gt_nav gt_reach sweep:0 sweep:0.5}" --layouts "${DIAG_LAYOUTS:-2}" --iso-reps "${ISO_REPS:-2}" \
     --sim-out "$SIM_ROOT/out" --runner "$RUNNER" --iso-perturb "${ISO_PERTURB:-1}" --robot "$ROBOT_C" --track "$TRACK_C" "${NOISO[@]}" "${NODIAG[@]}" >> "$F/followup.log" 2>&1; then
  log "规划失败（见 $F/followup.log）"; exit 1
fi
log "规划：$(tail -1 "$F/followup.log")"
# 扰动集 + 难例集（12-08 用户：评测时默认都测；tools/kosmo/robust_followup.py）。ROBUST=0 关扰动集、CORNER=0 关难例集；
# ROBUST_DIMS / CORNER_CASES 改组，ROBUST_LAYOUTS（缺省 2）/ CORNER_LAYOUTS（缺省 1）每任务布局数，每布局 1 回合
RDIMS=${ROBUST_DIMS:-instr distract pose light}; [ "${ROBUST:-1}" = 0 ] && RDIMS=-
RCASES=${CORNER_CASES:-similar occluded deep facing_away narrow}; [ "${CORNER:-1}" = 0 ] && RCASES=-
if [ "$RDIMS$RCASES" != -- ]; then
  IC=$SIM_ROOT/robust_cache/instr_variants.json
  case " $RDIMS " in *" instr "*)    # 指令改写离线生成（大模型），缓存起来；调不通时规划退回模板改写
    "$HOST_PY" "$HERE/robust_instr.py" ensure --code "$REPO" --manifest "$MAN" --cache "$IC" >> "$F/followup.log" 2>&1 \
      || log "指令改写没生成（看 followup.log），用模板改写" ;; esac
  if site_py "$HERE/robust_followup.py" plan "$OUTB" --code "$REPO" --manifest "$MAN" --out "$F/robust" \
       --dims "$([ "$RDIMS" = - ] && echo none || echo "$RDIMS")" --corners "$([ "$RCASES" = - ] && echo none || echo "$RCASES")" \
       --layouts "${ROBUST_LAYOUTS:-2}" --corner-layouts "${CORNER_LAYOUTS:-1}" --instr-cache "$IC" >> "$F/followup.log" 2>&1; then
    log "扰动 / 难例规划：$(tail -1 "$F/followup.log")"
  else
    log "扰动 / 难例规划失败（见 $F/followup.log）"
  fi
fi
# 语言变体分级（12-08 用户：Instruction 层“直接指名 → 有歧义应追问”默认要测；tools/kosmo/lang_followup.py）。
# LANG_LADDER=0 关（不用 LANG：那是系统语言环境变量）；LANG_LAYOUTS（缺省 1）每任务布局数，每变体 1 回合
if [ "${LANG_LADDER:-1}" != 0 ]; then
  # 指令改写要调大模型：site_py（镜像环境）里 HOME 换成了 $SIM/home，凭据要按宿主机的家目录传进去
  [ -z "${DIAG_LLM_KEY_FILE:-}" ] && [ -s "$HOME/.config/vertex/api_key" ] && export DIAG_LLM_KEY_FILE=$HOME/.config/vertex/api_key
  if site_py "$HERE/lang_followup.py" plan "$OUTB" --code "$REPO" --manifest "$MAN" --out "$F/lang" \
       --layouts "${LANG_LAYOUTS:-1}" --cache "$SIM_ROOT/lang_cache/instr_levels.json" >> "$F/followup.log" 2>&1; then
    log "语言变体规划：$(tail -1 "$F/followup.log")"
  else
    log "语言变体规划失败（见 $F/followup.log）"
  fi
fi
DL=${FOLLOWUP_DEADLINE:-$(date -d "+${FOLLOWUP_HOURS:-12} hours" '+%Y-%m-%d %H:%M')}
short=${RID:0:40}
ISO=(); DG=(); RB=(); LG=()
start() {   # <标签> <过滤> [环境变量...]：起一个跟进批次，打印 run id
  local tag=$1 flt=$2; shift 2
  env "$@" RUN_PREFIX="fu_${tag}_${short}" AUTO_REPORT=0 DIAG_FOLLOWUP=0 TRACK="$TRACK_C" POLICY=a2a A2A_CONFIG="$A2A" \
    MANIFEST=configs/followup/manifest.json RUN_ADD_DIR="$F/add" ${EPW:+EP_WALL_MAX_MIN=$EPW} \
    bash "$REPO/tools/bmk.sh" run "$DL" "$flt" | tail -1
}
if [ -s "$F/iso/episodes.txt" ]; then
  r=$(start iso . EPISODES_FILE="$F/iso/episodes.txt" EPISODES_SIDE_FILES=1)
  ISO+=("$r"); log "隔离批次 $r（$(wc -l < "$F/iso/episodes.txt") 个回合）"
fi
if [ -s "$F/robust/episodes.txt" ]; then
  r=$(start rob . EPISODES_FILE="$F/robust/episodes.txt" EPISODES_SIDE_FILES=1)
  RB+=("$r"); log "扰动 / 难例批次 $r（$(wc -l < "$F/robust/episodes.txt") 个回合）"
fi
if [ -s "$F/lang/episodes.txt" ]; then
  r=$(start lang . EPISODES_FILE="$F/lang/episodes.txt" EPISODES_SIDE_FILES=1)
  LG+=("$r"); log "语言变体批次 $r（$(wc -l < "$F/lang/episodes.txt") 个回合）"
fi
while IFS=$'\t' read -r g flt envs; do
  # 空栏用 '-' 占位（12-09：IFS 是制表符时连续的分隔符会合并，过滤为空的组把环境变量读成了过滤正则，起了空批次）
  [ -n "$flt" ] && [ "$flt" != - ] || continue
  [ "$envs" = - ] && envs=""
  # shellcheck disable=SC2086
  r=$(start "$(echo "$g" | tr ':.' '__')" "$flt" $envs)
  DG+=("$r"); log "D2/D3 组 $g 批次 $r"
done < <("$HOST_PY" -c "
import json,sys
for g,v in json.load(open(sys.argv[1]))['groups'].items():
    print(g, v['filter'] or '-', ' '.join(f'{k}={x}' for k,x in v['env'].items()) or '-', sep='\t')" "$F/plan.json")
# C 轨（离线推理题，12-08 起默认跑，CTRACK=0 关）：用本批链式回合的头部录像出题，用同一个规划模型和推理强度作答。
# 只调模型、不占 GPU，和跟进批次并行；结果目录记进 followups.json，bmk.sh report 汇成 ctrack.json（报告的 C 轨子页面）
CT_PID=""; CT_SKIP=""
# 开着却跑不了时，把原因记进 followups.json（12-14：报告只会写“开了 C 轨但没有产出结果”，看不出是不是 A 轨批次）
if [ "${CTRACK:-1}" != 0 ] && [ "$TRACK_C" != A ] && [ "$ROBOT_C" != g1 ]; then
  CT_SKIP="这批不是 A 轨（track=${TRACK_C:-未设}、robot=$ROBOT_C）：C 轨的题要从 A 轨链式回合的头部录像里出"
  log "C 轨：$CT_SKIP，不跑"
fi
if [ "${CTRACK:-1}" != 0 ] && [ -z "$CT_SKIP" ] && { [ "$TRACK_C" = A ] || [ "$ROBOT_C" = g1 ]; }; then
  # 规划器配置：G2 在 configs/agent2act/，G1 是 Agent2FootAct 模板（endpoint 由回合脚本按端口填，这里按类型认：gemini → 本机 Vertex 代理）
  CT_CFG=$REPO/configs/agent2act/$A2A
  [ "$ROBOT_C" = g1 ] && CT_CFG=$REPO/third_party/Agent2FootAct/src/agent2footact/robots/g1_dex1/$A2A
  read -r CT_API CT_EP CT_EFF < <(GP="${GEMINI_PROXY_PORT:-19800}" "$HOST_PY" -c "
import json,os,sys
p=json.load(open(sys.argv[1]))['planner']
ep=p.get('endpoint') or ''
if p.get('type')=='gemini' and ':generateContent' not in ep:
    ep='http://127.0.0.1:%s/v1beta/models/%s:generateContent' % (os.environ['GP'], p.get('model') or 'gemini-4-argon')
api='gemini' if ':generateContent' in ep or p.get('kind')=='gemini' else ('anthropic' if '/v1/messages' in ep else '-')
print(api, ep or '-', p.get('reasoning_effort') or '-')" "$CT_CFG")
  if [ "$CT_API" = - ]; then
    CT_SKIP="规划器接口认不出（C 轨只接 Gemini / Claude 桥），没调模型作答"
    log "C 轨：$CT_SKIP"
  else
    mkdir -p "$F/ctrack"
    (
      cd "$REPO" || exit 1
      site_py -m bmk.offline_qa.generate --runs "$OUTB" --out "$F/ctrack/bank" --version "$RID" > "$F/ctrack/generate.log" 2>&1 || exit 1
      # 一道题都没出成（录像里判定相关的物体都不在头部相机画面内）：不调模型，记原因，报告 C 轨页显示
      if [ "$("$HOST_PY" -c "import json,sys;print(json.load(open(sys.argv[1]))['n'])" "$F/ctrack/bank/meta.json" 2>/dev/null || echo 0)" = 0 ]; then
        why="本批回合的头部录像里，判定相关的物体都不在画面内（或被遮挡 / 在画面边缘），出题器没出成题"
        [ "$ROBOT_C" = g1 ] && why="$why；G1 头部 D435i 向下倾约 40°，垂直视场 ±22°，走动时画面里多半只有地面，台面 / 货架上的物体要走到跟前低头时才进画面"
        echo "$why" > "$F/ctrack/why.txt"; : > "$F/ctrack/run_dir.txt"; echo ok > "$F/ctrack/empty"; exit 0
      fi
      eff=(); [ "$CT_EFF" != - ] && eff=(--effort "$CT_EFF")
      site_py -m bmk.offline_qa.run --bank "$F/ctrack/bank" --api "$CT_API" --endpoint "$CT_EP" "${eff[@]}" \
        --workers "${CTRACK_WORKERS:-4}" --out "$F/ctrack/runs" > "$F/ctrack/run.log" 2>&1 || exit 1
      tail -1 "$F/ctrack/run.log" > "$F/ctrack/run_dir.txt"
    ) &
    CT_PID=$!
    log "C 轨：出题、作答在后台跑（$CT_API，推理强度 $CT_EFF，日志 $F/ctrack/）"
  fi
fi
CT_SKIP="$CT_SKIP" "$HOST_PY" - "$F" "$A2A" "${ISO[@]+"${ISO[@]}"}" -- "${DG[@]+"${DG[@]}"}" -- "${RB[@]+"${RB[@]}"}" -- "${LG[@]+"${LG[@]}"}" <<'PY'
import json, os, sys
f, a2a, rest = sys.argv[1], sys.argv[2], sys.argv[3:]
i = rest.index("--")
j = rest.index("--", i + 1)
k = rest.index("--", j + 1)
rp = f + "/robust/robust_plan.json"
lp = f + "/lang/lang_plan.json"
json.dump({"plan": f + "/plan.json", "manifest": f + "/add/configs/followup/manifest.json", "planner": a2a,
           "isolation": rest[:i], "diag": rest[i + 1:j], "robust": rest[j + 1:k], "lang": rest[k + 1:],
           "robust_plan": rp if os.path.exists(rp) else "", "lang_plan": lp if os.path.exists(lp) else "",
           # 各开关启动时的取值：报告里“没跑”时说清楚是关掉的还是做不了（a2a_report/followup_status.py）
           "switches": {k: os.environ.get(k, "1") for k in ("ISOLATION", "DIAG", "ROBUST", "CORNER", "CTRACK", "LANG_LADDER")},
           # C 轨开着却没跑成的原因（空 = 跑了）
           "ctrack_skip": os.environ.get("CT_SKIP") or ""},
          open(f + "/followups.running.json", "w"), ensure_ascii=False, indent=1)
PY
ALL=("${ISO[@]+"${ISO[@]}"}" "${DG[@]+"${DG[@]}"}" "${RB[@]+"${RB[@]}"}" "${LG[@]+"${LG[@]}"}")
[ ${#ALL[@]} = 0 ] && [ -z "$CT_PID" ] && { log "没有要跑的跟进批次"; exit 0; }
# 等所有跟进批次结束（batch.log 最后有“全部结束”；别的机器 join 时以队列里没有待跑 / 在跑的回合为准）
for r in "${ALL[@]}"; do
  while :; do
    q=$SIM_ROOT/out/$r/queue
    if grep -qs "\[batch\] 全部结束" "$SIM_ROOT/out/$r/batch.log" && ! compgen -G "$q/pending/*" >/dev/null && ! compgen -G "$q/running/*" >/dev/null; then break; fi
    sleep 120
  done
  log "跟进批次 $r 结束"
done
if [ -n "$CT_PID" ]; then
  if wait "$CT_PID" && { [ -s "$F/ctrack/run_dir.txt" ] || [ -f "$F/ctrack/empty" ]; }; then
    "$HOST_PY" - "$F" <<'PY'
import json, sys
f = sys.argv[1]
j = json.load(open(f + "/followups.running.json"))
j["ctrack"] = {"bank": f + "/ctrack/bank", "run": open(f + "/ctrack/run_dir.txt").read().strip()}
try:
    j["ctrack"]["why"] = open(f + "/ctrack/why.txt", encoding="utf-8").read().strip()
except OSError:
    pass
json.dump(j, open(f + "/followups.running.json", "w"), ensure_ascii=False, indent=1)
PY
    log "C 轨作答完成：$(cat "$F/ctrack/run_dir.txt")"
  else
    "$HOST_PY" - "$F" <<'PY'
import json, sys
f = sys.argv[1]
j = json.load(open(f + "/followups.running.json"))
j["ctrack_skip"] = "出题或作答出错，见 <链式输出>/followup/ctrack/generate.log、run.log"
json.dump(j, open(f + "/followups.running.json", "w"), ensure_ascii=False, indent=1)
PY
    log "C 轨没跑成（见 $F/ctrack/*.log），报告里 C 轨页写明原因"
  fi
fi
# 全部跑完才改名：bmk.sh report 只认 followups.json，跟进还在跑时出的报告不会混进半截结果
mv "$F/followups.running.json" "$F/followups.json"
if [ "${FOLLOWUP_REPORT:-1}" = 1 ]; then
  log "重出链式报告（带隔离 + D2/D3）"
  if MANIFEST="$MAN" bash "$REPO/tools/bmk.sh" report "$RID" "$RID" ${AUTO_REPORT_ARGS:-} > "$F/report.log" 2>&1; then
    log "报告已更新：$SIM_ROOT/report/$RID/report/five_layer/index.html"
  else
    log "重出报告失败，见 $F/report.log"
  fi
fi
