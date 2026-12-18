#!/usr/bin/env bash
# 在跑仿真的机器上跑（P110 / mm-dev4 / 按 configs/site/<机器>.env 配好的任何机器）：Agent2Act（或参考解）并行跑清单里的 G2 kosmo 回合。
# 机器相关的设置（数据目录、ctr 容器或宿主机模式、GPU、python）全在站点配置里，见 tools/kosmo/site.sh；不给 BMK_SITE 时按 P110。
#   p110_a2a_batch.sh <run_id> <截止时间，如 "2026-11-25 07:00"> [任务名过滤正则]
# 前提：代码已同步到 /mnt/data/yelin/sim/runs/<run_id>/code（tools/kosmo/p110_a2a_launch.sh 在 Mac 上做），
#       ~/.config/robodojo/claude-experiment.token 和 ~/.local/bin/claude 在本机（规划器经本机桥 18996 调 Opus 5.5）。
# 与 tools/p110/p110_gpu_run.sh 同一套容器设置，区别：每张卡 3 个槽（SLOTS_PER_GPU），一张 96 GB 的卡同时跑 3 个仿真；
# 只用 P110_GPUS（缺省 0 2 3 6 7，1/4/5 是别人的训练），卡上已用显存超过 MAX_USED_MB 就不再放。
# 端口按槽推：Agent2Act 18700 + 10*GPU + 槽。所有回合同一个截止时间（到点被 timeout 截断，判定照常出结果）。
# 回合队列（2026-11-30）：清单里的回合放进 $OUT/<run>/queue/pending/，调度从队列里取（改名到 running/，原子操作）。
# - 基础设施失败自动重排（起不来、仿真崩了没有判定结果；不含做错、到时限、到截止），最多 MAX_TRIES 次（缺省 3），
#   失败那次的目录挪到 <run>/_retries/<任务>.try<n>，重排记录在 queue/retries.jsonl；
# - 多台机器共用一个数据目录（mm-dev4 / mm-dev4b 的 CPFS）时可以同时跑同一批：第二台用 bmk.sh join <run_id>，
#   各自按本机 GPU 和并行数从同一个队列取回合，输出都在同一个 run 目录，报告照常 bmk.sh report。
#   QUEUE_PAR_TOTAL=<所有机器并行数之和> 时按它给每个回合分墙钟（缺省按本机并行数算，偏保守）。
set -uo pipefail
RUN_ID=$1; DEADLINE_STR=$2; FILTER=${3:-.}
. "$(dirname "$0")/site.sh"
# A 轨每回合墙钟上限缺省 30 分钟（12-04 用户定，原 40）：12-03/04 三轮 46 个成功回合中位 8.8 分钟、90% 在 23 分钟内；
# 降到 30 分钟丢 3 个成功回合，失败回合少跑约 300 分钟。EP_WALL_MAX_MIN 可改；不是 A 轨时不设上限（照旧按截止时间分）
EP_WALL_USER=${EP_WALL_MAX_MIN:-}   # 用户给的（G1 的缺省 60 分钟不被 A 轨的 30 分钟盖掉）
[ "${TRACK:-}" = A ] && EP_WALL_MAX_MIN=${EP_WALL_MAX_MIN:-30}
# A 轨（技能 + Gemini，不用 Claude Code 额度）本机缺省同时跑 24 个回合（12-05 用户定；= 4 卡 × 每卡 6 槽，线程补丁 +
# 渲染超时下限之后两台各 24 个实测零重排队）。其它轨道仍按 11-24 的 3 个（下面 PAR）。A_MAX_PARALLEL 改 A 轨缺省
[ "${TRACK:-}" = A ] && MAX_PARALLEL=${MAX_PARALLEL:-${A_MAX_PARALLEL:-24}}
SIM=$SIM_ROOT
CODE_HOST=$SIM/runs/$RUN_ID/code
OUTB=$SIM/out/$RUN_ID
A2A_CONFIG=${A2A_CONFIG:-g2_opus55_v2.json}   # Agent2Act 配置（configs/agent2act/ 下）；low = 规划器推理强度 low
# 本体（12-09 G1 并进统一流程）：ROBOT=g1 / g2；不给时看清单条目的 platform（g1_dex1 → g1）。G1 回合走 tools/g1/a2a/batch_episode.sh
# （Agent2FootAct 桥 + GEAR-SONIC + Dex1，tools/g1/run_episode.py），批跑调度、队列、重排、join、墙钟上限、跟进、报告和 G2 共用这一份
if [ -z "${ROBOT:-}" ]; then
  ROBOT=$("$HOST_PY" -c "
import json,os,sys
code,mans=sys.argv[1],sys.argv[2]
ms=[m for f in mans.split(',') if f for m in json.load(open(os.path.join(code,f)))]
print('g1' if ms and all(str(m.get('platform') or '').startswith('g1') or m['task'].startswith('g1a2a_') for m in ms) else 'g2')" "$CODE_HOST" "${MANIFEST:-configs/kosmo_g2/manifest.json}" 2>/dev/null || echo g2)
fi
export ROBOT
A2F_ROBOTS=$CODE_HOST/third_party/Agent2FootAct/src/agent2footact/robots/g1_dex1
if [ "$ROBOT" = g1 ]; then
  # G1 的 Agent2Act 配置是 Agent2FootAct 里的模板（robots/g1_dex1/*.json），不是 configs/agent2act/ 下的 G2 配置
  [ -f "$A2F_ROBOTS/$A2A_CONFIG" ] || A2A_CONFIG=${G1_A2A_CONFIG:-g1_dex1_gemini_argon.json}
  [ -f "$A2F_ROBOTS/$A2A_CONFIG" ] || { echo "[batch] G1：Agent2FootAct 不在 $CODE_HOST/third_party/Agent2FootAct（先 tools/g1/a2a/fetch_agent2footact.sh）或没有模板 $A2A_CONFIG"; exit 3; }
  # G1 每回合墙钟上限缺省 60 分钟（行走 + SONIC，仿真比 G2 慢）；同时跑的回合数受 Agent2FootAct 端口限制：
  # 只能用 18979–18988（5 对端口，18975–18978 是别的运控窗口的），所以本机最多 5 个
  EP_WALL_MAX_MIN=${EP_WALL_USER:-60}
  G1_PORTS=(${G1_PORTS:-18979 18981 18983 18985 18987})
  MAX_PARALLEL=${MAX_PARALLEL:-${#G1_PORTS[@]}}
  [ "$MAX_PARALLEL" -gt ${#G1_PORTS[@]} ] && MAX_PARALLEL=${#G1_PORTS[@]}
fi
SLOTS=$SLOTS_PER_GPU
# ROS 域号 1 + SLOTS×GPU + 槽（12-05 修：原来写死 1 + 3×GPU + 槽，每卡超过 3 槽时 GPU0 槽3 和 GPU1 槽0 撞同一个域）；
# 端口 18700 + 10×GPU + 槽，所以每卡最多 10 槽
[ "$SLOTS" -gt 10 ] && { echo "[batch] SLOTS_PER_GPU=$SLOTS 超过 10，端口会撞，改成 10"; SLOTS=10; }
DEADLINE=$(date -d "$DEADLINE_STR" +%s)
HOST=$(hostname -s)
# GPU 槽锁按机器分开：数据目录在共享盘上时，两台机器的“GPU 0 槽 0”是两张不同的卡，不能互相等
LOCKD=$SIM/locks/$HOST
Q=$OUTB/queue
mkdir -p "$OUTB" "$SIM/cache/kit" "$SIM/cache/ov" "$SIM/cache/nv" "$LOCKD"
site_chown "$OUTB" "$SIM/cache/kit" "$SIM/cache/ov" "$SIM/cache/nv"
# 第一台建队列（CREATOR=1）：生成回合清单、批跑配置；后来加入的机器只等队列就绪，然后一起取回合
CREATOR=0; mkdir "$Q.init" 2>/dev/null && CREATOR=1
echo "[batch] 站点 $SITE_NAME（$RUNNER，$HOST），run $RUN_ID，截止 $DEADLINE_STR（$DEADLINE），GPU $GPUS × $SLOTS 槽$([ $CREATOR = 1 ] || echo '，加入已有队列')"
mkdir -p "$OUTB/hosts"
cat > "$OUTB/hosts/$HOST.json" <<JSON
{"host": "$HOST", "site": "$SITE_NAME", "gpus": "$GPUS", "slots_per_gpu": $SLOTS, "max_parallel": "${MAX_PARALLEL:-}", "creator": $CREATOR, "started": $(date +%s)}
JSON
# 批跑配置写进 run 目录：汇总 / 报告从这里读被测配置，不靠人记
[ $CREATOR = 1 ] && cat > "$OUTB/run_config.json" <<JSON
{"run_id": "$RUN_ID", "robot": "$ROBOT", "policy": "${POLICY:-a2a}", "manifest": "${MANIFEST:-configs/kosmo_g2/manifest.json}", "deadline": "$DEADLINE_STR", "a2a_config": "$A2A_CONFIG", "gpus": "$GPUS", "slots_per_gpu": $SLOTS,
 "max_parallel": "${MAX_PARALLEL:-}", "site": "$SITE_NAME", "runner": "$RUNNER", "genie_sim_dir": "$GENIE_SIM_DIR",
 "genie_sim_commit": "$(git -c safe.directory="*" -C "$GENIE_SIM_DIR" rev-parse HEAD 2>/dev/null)", "genie_sim_pkg":"$(head -1 "$GENIE_SIM_DIR/GENIE_SIM_VERSION.txt" 2>/dev/null | tr -d '"')$(sed -n 2p "$GENIE_SIM_DIR/GENIE_SIM_VERSION.txt" 2>/dev/null | tr -d '"' | sed 's/^/ /')", "a2a_dir": "${A2A_DIR:-}", "oracle": "${ORACLE:-}", "track": "${TRACK:-}", "skill_gt": "${SKILL_GT:-}", "skill_gt_noise": "${SKILL_GT_NOISE:-}", "skill_curobo": "${SKILL_CUROBO:-0}", "g2_agent_commit": "$(cat "$CODE_HOST/G2_AGENT_VERSION" 2>/dev/null)", "eval_commit": "$(git -c safe.directory="*" -C "$CODE_HOST" rev-parse --short HEAD 2>/dev/null || cat "$CODE_HOST/CODE_VERSION" 2>/dev/null)", "debug": "${EVAL_DEBUG:-}", "ep_wall_max_min": "${EP_WALL_MAX_MIN:-}", "rpc_batch": "${BMK_RPC_BATCH-1}", "host_max_episodes": "${HOST_MAX_EPISODES:-12}", "startup_max_per_host": "${STARTUP_MAX_PER_HOST:-3}", "sweep_start_alpha": "${SWEEP_START_ALPHA:-}", "ref_server": "${REF_SERVER:-}", "started": $(date +%s)}
JSON

# 本机桥：一个，所有回合共用（线程化，每个请求单独起 claude -p）。POLICY=ref（参考解可行性检查）不用
# A2A 配置里规划器 endpoint 的端口：18996 = Claude Read 桥（缺省），18995 = Claude 内联桥，19800 = Vertex Gemini 代理（工作站，经隧道）
# 脚本规划器（planner.type=scripted，如 A 轨技能参考解 configs/agent2act/*_skill_ref_*.json）也不调模型：不起桥、不查代理
A2A_CFG_PATH=$CODE_HOST/configs/agent2act/$A2A_CONFIG
[ "$ROBOT" = g1 ] && A2A_CFG_PATH=$A2F_ROBOTS/$A2A_CONFIG
PTYPE=$("$HOST_PY" -c "import json,sys;print(json.load(open(sys.argv[1]))['planner'].get('type') or '')" "$A2A_CFG_PATH" 2>/dev/null)
NOLLM=0; { [ "${POLICY:-a2a}" = ref ] || [ "$PTYPE" = scripted ]; } && NOLLM=1
EP_PORT=$("$HOST_PY" -c "import json,re,sys;e=json.load(open(sys.argv[1]))['planner'].get('endpoint') or '';m=re.search(r':(\d+)/',e);print(m.group(1) if m else '')" "$CODE_HOST/configs/agent2act/$A2A_CONFIG" 2>/dev/null)
# Gemini 规划器（endpoint 是 …:generateContent）走 Vertex 代理，端口按配置（19800 缺省，19801 = 长超时 t600 配置）；
# 12-08：原来只认 19800，19801 被当成 Claude 桥、去找 Claude 令牌而起不来
IS_GEM=$("$HOST_PY" -c "import json,sys;p=json.load(open(sys.argv[1]))['planner'];print(1 if p.get('kind')=='gemini' or ':generateContent' in (p.get('endpoint') or '') else 0)" "$CODE_HOST/configs/agent2act/$A2A_CONFIG" 2>/dev/null)
# G1：endpoint 端口由回合脚本按 --llm-port 填（agent2footact.config），用站点的 Vertex 代理端口；configs/agent2act/ 下同名的旧 G1 配置
# 写的 18990（工作站时代）不算数
if [ "$ROBOT" = g1 ]; then
  EP_PORT=""; [ "$PTYPE" = gemini ] && { EP_PORT=$GEMINI_PROXY_PORT; export G1_LLM_PORT=$GEMINI_PROXY_PORT; }
else
  [ "${IS_GEM:-0}" = 1 ] && [ -n "$EP_PORT" ] && GEMINI_PROXY_PORT=$EP_PORT
fi
if [ "$NOLLM" != 1 ] && [ "$EP_PORT" = "$GEMINI_PROXY_PORT" ]; then
  (exec 3<>/dev/tcp/127.0.0.1/"$GEMINI_PROXY_PORT") 2>/dev/null || { echo "[batch] Gemini 代理 127.0.0.1:$GEMINI_PROXY_PORT 不通（先 bash tools/bmk.sh proxy）"; exit 3; }
elif [ "$NOLLM" != 1 ] && ! (exec 3<>/dev/tcp/127.0.0.1/18996) 2>/dev/null; then
  mkdir -p "$OUTB/bridge"
  nohup "$HOST_PY" "$CODE_HOST/tools/claude_messages_bridge.py" --port 18996 --work "$OUTB/bridge" \
    --log "$OUTB/bridge_calls.jsonl" > "$OUTB/bridge.log" 2>&1 &
  echo $! > "$OUTB/bridge.pid"
  sleep 2
fi
[ "$NOLLM" = 1 ] || [ "$EP_PORT" = "$GEMINI_PROXY_PORT" ] || (exec 3<>/dev/tcp/127.0.0.1/18996) 2>/dev/null || { echo "[batch] 本机桥没起来"; tail "$OUTB/bridge.log"; exit 3; }
# 内联版本机桥（图片直接放进消息，一轮完成，省额度）：A2A 配置的规划器 endpoint 指到 18995 时用。整机共用一个，
# 日志放 out/a2a_bridge_inline/bridge_calls.jsonl（看门狗、a2a_report_data 按 out/*/bridge_calls.jsonl 扫）
if [ "$NOLLM" != 1 ] && grep -q '127.0.0.1:18995' "$CODE_HOST/configs/agent2act/$A2A_CONFIG" 2>/dev/null; then
  BI=$SIM/out/a2a_bridge_inline
  if ! (exec 3<>/dev/tcp/127.0.0.1/18995) 2>/dev/null; then
    mkdir -p "$BI/bridge"
    nohup "$HOST_PY" "$CODE_HOST/tools/claude_messages_bridge.py" --port 18995 --images inline --work "$BI/bridge" \
      --log "$BI/bridge_calls.jsonl" >> "$BI/bridge.log" 2>&1 &
    echo $! > "$BI/bridge.pid"
    sleep 2
  fi
  (exec 3<>/dev/tcp/127.0.0.1/18995) 2>/dev/null || { echo "[batch] 内联本机桥没起来"; tail "$BI/bridge.log"; exit 3; }
fi

# 每个回合的绑定 JSON、判定卡、夹爪力。EPISODES_FILE 给了就直接用（看门狗续跑 / 加并行时用：
# 每行 "任务 判定卡 夹爪力 StepOut倍数 [恢复点]"，恢复点 = 容器里的 /runs/<旧 run>/<任务>/hook/<目录>/snapshots.jsonl@<秒>，绑定 JSON 已拷进 $OUTB）
# 只有建队列的那台机器生成（加入的机器用它的）
if [ $CREATOR = 1 ]; then
if [ -n "${EPISODES_FILE:-}" ]; then
  cp "$EPISODES_FILE" "$OUTB/episodes.txt"
  # EPISODES_SIDE_FILES=1：回合清单旁边每个回合的绑定 / 钩子环境 / 指令文件一起拷进来（诊断跟进的隔离批次，diag_followup.py 写的）
  if [ "${EPISODES_SIDE_FILES:-0}" = 1 ]; then
    for f in "$(dirname "$EPISODES_FILE")"/*.bind.json "$(dirname "$EPISODES_FILE")"/*.env.json "$(dirname "$EPISODES_FILE")"/*.instr.txt; do
      [ -f "$f" ] && cp "$f" "$OUTB/"
    done
  fi
else
"$HOST_PY" - "$CODE_HOST" "${MANIFEST:-configs/kosmo_g2/manifest.json}" "$OUTB" "$FILTER" "$GENIE_SIM_DIR" <<'PY'
import json, os, re, sys
code, mans, outb, flt, genie = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4], sys.argv[5]
# MANIFEST 可给多份（逗号分隔）；路径相对代码根目录，也可以是绝对路径。条目格式见 docs/USAGE.md「接 generative-sim-bmk 生成的 BMK」
man = [m for f in mans.split(",") for m in json.load(open(os.path.join(code, f)))]
rows = []
for m in man:
    if not re.search(flt, m["task"]):
        continue
    gcfg = os.path.join(genie, "source/geniesim_benchmark/src/geniesim_benchmark/config", m["task"] + ".yaml")
    g1 = str(m.get("platform") or "").startswith("g1")      # G1 回合不走 genie_sim（tools/g1/run_episode.py 直接开任务 USD）
    if m.get("source") == "generative-sim-bmk" and not g1 and not os.path.isfile(gcfg):     # 评测包没装到这台机器的 genie_sim
        print(f"[batch] 跳过 {m['task']}：{gcfg} 不存在，先 bash tools/bmk.sh install-bmk <评测包>", file=sys.stderr)
        continue
    json.dump(m["bindings"], open(f"{outb}/{m['task']}.bind.json", "w"), ensure_ascii=False)
    if m.get("hook_env"):     # 生成器给判定钩子的额外环境变量（毛巾 BMK_CLOTH 等），回合脚本照着 export（12-07）
        json.dump(m["hook_env"], open(f"{outb}/{m['task']}.env.json", "w"), ensure_ascii=False)
    kt = m.get("kosmo_task")      # 只有 kosmo 任务有；生成的 BMK 在条目里直接给 gripper_force / stepout_scale
    gf = m.get("gripper_force") or (15 if kt == "move_thermos_to_table" else 4)    # 保温壶：28 N 时捏把手会转动掉落（见 kosmo 报告）
    # genie_sim 每段检查器的 StepOut 加起来（保温壶 100 s、装饮料 210 s）短于 K02 / K03 的 t_max（180 / 300 s），
    # 任何一段超时 genie_sim 就结束回合；放大 2 倍，让时限由判定卡决定。开微波炉的 1800 步正好等于 K01 的 60 s
    sc = m.get("stepout_scale") or (1 if kt == "open_microwave" else 2)
    rows.append((m["layout"], kt or m.get("task_id") or m["task"], f"{m['task']} {m['spec']} {gf} {sc}"))
# 交错排：开微波炉 L0、移保温壶 L0、装饮料 L0、开微波炉 L1……——额度或时间不够时三个任务都有数据
order = {"open_microwave": 0, "move_thermos_to_table": 1, "move_orange_to_table": 1, "cart_drinks_to_cart": 2}
rows.sort(key=lambda r: (r[0], order.get(r[1], 9)))      # K02 v0.2 是 move_orange_to_table：不在表里会 KeyError
open(f"{outb}/episodes.txt", "w").write("\n".join(r[2] for r in rows) + "\n")
PY
fi
# 每回合要多少墙钟才能走满判定卡时限：t_max ÷ 每次决策执行的仿真时间（execute_steps ÷ 30 Hz）× 每次决策耗时（SEC_PER_DECISION，缺省 25 s）。
# 分到的墙钟不够时打印提醒（不改分配）；数字写进 need_wall.json 供报告用
"$HOST_PY" - "$CODE_HOST" "$A2A_CONFIG" "$OUTB" "${SEC_PER_DECISION:-25}" "${POLICY:-a2a}" <<'PY'
import json, os, re, sys
code, cfg, outb, spd, pol = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4]), sys.argv[5]
try:      # G1 的配置模板不在 configs/agent2act/（Agent2FootAct），没有 execute_steps：不估
    ex = json.load(open(f"{code}/configs/agent2act/{cfg}"))["execution"]["execute_steps"] if pol != "ref" else None
except (OSError, KeyError):
    ex = None
need = {}
for line in open(f"{outb}/episodes.txt"):
    if not line.strip():
        continue
    task, spec = line.split()[:2]
    tmax = float(re.search(r"^t_max:\s*([\d.]+)", open(os.path.join(code, spec)).read(), re.M).group(1))
    need[task] = round(tmax / (ex / 30.0) * spd) if ex else None
json.dump({"execute_steps": ex, "sec_per_decision": spd, "need_wall_s": need}, open(f"{outb}/need_wall.json", "w"), indent=1)
PY
site_chown "$OUTB"/*.bind.json
# 建队列：每个回合一个条目 <序号>_<任务>_t<第几次>，内容是 episodes.txt 的那一行；序号保留原来的交错顺序
mkdir -p "$Q"/{pending,running,done,failed,cancelled}
i=0
while IFS= read -r line; do
  [ -n "${line// }" ] || continue
  printf '%s\n' "$line" > "$Q/pending/$(printf %03d $i)_${line%% *}_t1"
  i=$((i + 1))
done < "$OUTB/episodes.txt"
echo $i > "$Q/total"
site_chown -R "$Q"
touch "$Q/ready"
else
  for _ in $(seq 120); do [ -f "$Q/ready" ] && break; sleep 2; done
  [ -f "$Q/ready" ] || { echo "[batch] 等了 4 分钟队列还没就绪（$Q/ready），退出"; exit 3; }
fi

# 重任务占多个槽（12-07）：布料（FEM，GPU 动力学）回合对同卡并发极敏感 —— n27 同卡 0 个别的仿真时每控制步 0.33 s，
# 2–3 个时 0.7–1.2 s，4–5 个时 2–4 s（最差 19.6 s）；改求解器参数（迭代 16→8、关自碰撞 / CCD）物理速率不变。
# 任务名匹配 HEAVY_TASK_RE 的回合要在同一张卡上同时拿到 HEAVY_SLOTS 个槽锁才起（端口 / ROS 域号用第一个），
# 同卡最多再放 SLOTS - HEAVY_SLOTS 个仿真。HEAVY_TASK_RE= 关掉
HEAVY_TASK_RE=${HEAVY_TASK_RE-dfm|cloth}
HEAVY_SLOTS=${HEAVY_SLOTS:-4}
[ "$HEAVY_SLOTS" -gt "$SLOTS" ] && HEAVY_SLOTS=$SLOTS

# 同一台机器同时“启动中”（起仿真 → 连上策略服务）的回合上限（12-09 测速）：单独启动约 100–130 s，n27 里同机已有 12–24 个
# 在跑时，同时启动 0–2 个的启动中位 229 s、2–5 个 311 s、5 个以上 433 s（启动时间算进每回合墙钟上限）。每个启动中的回合在
# host_starting/<机器> 下留一个记号（“进程号 仿真日志”），日志里出现 “Connecting to policy server”、进程不在或超过 15 分钟就不算。
# 跨 run 算（同 host_running）；STARTUP_MAX_PER_HOST=0 不限
STARTUP_MAX=${STARTUP_MAX_PER_HOST:-3}
HS="${OUTB%/out/*}/host_starting/$HOST"; mkdir -p "$HS"
host_starting() {
  local c=0 f pid log
  for f in "$HS"/*; do
    [ -f "$f" ] || continue
    read -r pid log < "$f" 2>/dev/null
    if ! kill -0 "$pid" 2>/dev/null || [ $(( $(date +%s) - $(stat -c %Y "$f" 2>/dev/null || echo 0) )) -gt 900 ] \
       || grep -q "Connecting to policy server" "$log" 2>/dev/null; then
      rm -f "$f"
    else
      c=$((c + 1))
    fi
  done
  echo $c
}

run_one() {   # $1 任务 $2 判定卡 $3 夹爪力 $4 StepOut 放大倍数 $5 本回合截止 epoch [$6 恢复点]
  local task=$1 spec=$2 gf=$3 sc=$4 dl=$5 rs=${6:-}
  local need=1
  [ -n "$HEAVY_TASK_RE" ] && echo "$task" | grep -qE "$HEAVY_TASK_RE" && need=$HEAVY_SLOTS
  while true; do
    for g in $GPUS; do
      used=$(nvidia-smi -i "$g" --query-gpu=memory.used --format=csv,noheader,nounits | tr -d ' ')
      [ "${used:-99999}" -lt "$MAX_USED_MB" ] || continue
      local extra=()      # 重任务多拿的槽锁（本回合结束才放）
      for k in $(seq 0 $((SLOTS - 1))); do
        # 这一槽的端口被本机别的服务占着（如报告浏览服务 18765 = GPU 6 槽 5）：跳过这一槽（12-09）
        case " ${RESERVED_PORTS:-18765} " in *" $((18700 + 10 * g + k)) "*) continue ;; esac
        exec {fd}>"$LOCKD/gpu${g}_slot${k}.lock"
        if flock -n $fd; then
          if [ "$need" -gt 1 ]; then
            local k2 fd2
            for k2 in $(seq $((k + 1)) $((SLOTS - 1))); do
              [ $(( ${#extra[@]} + 1 )) -ge "$need" ] && break
              exec {fd2}>"$LOCKD/gpu${g}_slot${k2}.lock"
              if flock -n $fd2; then extra+=($fd2); else exec {fd2}>&-; fi
            done
            if [ $(( ${#extra[@]} + 1 )) -lt "$need" ]; then      # 这张卡空槽不够：全放掉，换下一张卡
              for fd2 in "${extra[@]}"; do exec {fd2}>&-; done
              extra=()
              exec {fd}>&-
              break
            fi
            echo "[batch] $task 是重任务，占 GPU $g 的 $need 个槽"
          fi
          local port=$((18700 + 10 * g + k)) epsh=tools/kosmo/p110_a2a_episode.sh lfd=""
          if [ "$ROBOT" = g1 ]; then   # G1：Agent2FootAct 端口对（p, p+1）从 G1_PORTS 里取一对空的（锁按机器分）
            local li got=""
            for li in "${!G1_PORTS[@]}"; do
              exec {lfd}>"$LOCKD/g1port${G1_PORTS[$li]}.lock"
              if flock -n $lfd; then got=${G1_PORTS[$li]}; break; fi
              exec {lfd}>&-; lfd=""
            done
            if [ -z "$got" ]; then      # 端口对都占着：放掉 GPU 槽，过会儿再来
              exec {fd}>&-; for fd2 in "${extra[@]}"; do exec {fd2}>&-; done; extra=(); break
            fi
            port=$got; epsh=tools/g1/a2a/batch_episode.sh
          fi
          echo "[batch] $task → GPU $g 槽 $k 端口 $port $(date +%T)"
          echo "$BASHPID $OUTB/$task/sim.log" > "$HS/$RUN_ID.$task"
          if [ "$RUNNER" = host ]; then   # 宿主机模式：镜像环境由 HOSTENV 包一层，路径用真实路径
            ( export CODE="$CODE_HOST" OUT="$OUTB" WORKSPACE="$GENIE_SIM_DIR" RUNS_DIR="$SIM/out" P110_GPU="$g" \
                POLICY="${POLICY:-a2a}" MANIFEST="${MANIFEST:-configs/kosmo_g2/manifest.json}" REF_SERVER="${REF_SERVER:-tools/kosmo/ref_server.py}" \
                REF_ARGS="${REF_ARGS:-}" ORACLE="${ORACLE:-}" SWEEP_START_ALPHA="${SWEEP_START_ALPHA:-}" \
                KOSMO="$ASSETS_DIR/background/kosmo_appliances" ROS_DOMAIN_ID=$((1 + SLOTS * g + k))
              export BMK_LD_EXTRA="${HOST_LD_EXTRA:-}"   # 回合脚本在包装脚本之后补进 LD_LIBRARY_PATH
              [ "$PIN_GPU" = 1 ] && export BMK_GPU="$g"
              cd /tmp && ${HOSTENV:+$HOSTENV} bash "$CODE_HOST/$epsh" $task $spec "$OUTB/$task.bind.json" $port $gf $dl $sc $A2A_CONFIG $rs
            ) > "$OUTB/$task.ctr.log" 2>&1 < /dev/null
          else
          ENVS=()
          while IFS= read -r e; do ENVS+=(--env "$e"); done < <("$HOST_PY" -c \
            "import json,sys;[print(e) for e in json.load(open(sys.argv[1]))['config']['Env']]" "$ROOTFS_CONFIG")
          ctr -n default run --rm --net-host --rlimit-nofile 65535:65535 --runc-binary /usr/bin/nvidia-container-runtime --rootfs \
            "${ENVS[@]}" --env NVIDIA_VISIBLE_DEVICES="$g" --env NVIDIA_DRIVER_CAPABILITIES=all --env P110_GPU="$g" \
            --env CODE=/code --env POLICY="${POLICY:-a2a}" --env MANIFEST="${MANIFEST:-configs/kosmo_g2/manifest.json}" --env REF_SERVER="${REF_SERVER:-tools/kosmo/ref_server.py}" --env REF_ARGS="${REF_ARGS:-}" --env ORACLE="${ORACLE:-}" --env SWEEP_START_ALPHA="${SWEEP_START_ALPHA:-}" --env TRACK="${TRACK:-}" --env SKILL_GT="${SKILL_GT:-}" --env SKILL_GT_NOISE="${SKILL_GT_NOISE:-}" --env SKILL_CUROBO="${SKILL_CUROBO:-0}" --env KOSMO=/geniesim_assets/background/kosmo_appliances --env OUT=/out --env ROS_DOMAIN_ID=$((1 + SLOTS * g + k)) \
            --mount "type=bind,src=$ASSETS_DIR,dst=/geniesim_assets,options=rbind:rw" \
            --mount "type=bind,src=$GENIE_SIM_DIR,dst=/workspace,options=rbind:rw" \
            --mount "type=bind,src=$CODE_HOST,dst=/code,options=rbind:ro" \
            --mount "type=bind,src=$OUTB,dst=/out,options=rbind:rw" \
            --mount "type=bind,src=$SIM/out,dst=/runs,options=rbind:ro" \
            --mount "type=bind,src=$SIM/cache/kit,dst=/isaac-sim/kit/cache,options=rbind:rw" \
            --mount "type=bind,src=$SIM/cache/ov,dst=/home/isaac-sim/.cache/ov,options=rbind:rw" \
            --mount "type=bind,src=$SIM/cache/nv,dst=/home/isaac-sim/.nv,options=rbind:rw" \
            --cwd /tmp "$ROOTFS" "${POLICY:-a2a}_${RUN_ID}_${task}" /usr/local/bin/geniesim-entrypoint bash -lc \
            "bash /code/tools/kosmo/p110_a2a_episode.sh $task $spec /out/$task.bind.json $port $gf $dl $sc $A2A_CONFIG $rs" \
            > "$OUTB/$task.ctr.log" 2>&1 < /dev/null      # stdin 不给 ctr：否则它把 episodes.txt 余下的行读走，只起第一个回合
          fi
          echo "[batch] $task 结束（退出码 $?）$(date +%T)"
          rm -f "$HS/$RUN_ID.$task"
          [ -n "$lfd" ] && exec {lfd}>&-
          exec {fd}>&-
          for fd2 in "${extra[@]}"; do exec {fd2}>&-; done
          return
        fi
        exec {fd}>&-
      done
    done
    [ "$(date +%s)" -lt $((DEADLINE - 600)) ] || { echo "[batch] $task 没等到空槽就到截止时间"; return; }
    sleep 20
  done
}

# 最多 MAX_PARALLEL 个回合同时跑（2026-11-24 用户定 3：15 个并行一小时就把 Claude Code 额度用掉一半）。
# 每起一个回合，按“剩余时间 × 并行数 ÷ 还没起的回合数”给它分墙钟，回合到点正常结束（BMK_WALL_DEADLINE），轮到后面的回合
claim() {   # 从队列取一个回合：改名到 running/<条目>@<本机>（rename 原子，多台机器同时取只有一台成功），打印条目名
  local f n
  for f in "$Q"/pending/*; do
    [ -e "$f" ] || return 1
    n=${f##*/}
    if mv "$f" "$Q/running/$n@$HOST" 2>/dev/null; then echo "$n"; return 0; fi
  done
  return 1
}

settle() {   # 回合结束后归档：$1 条目名 $2 任务 $3 第几次 $4 条目内容。基础设施失败重排，其余（含做错、到时限）都算跑完
  local n=$1 task=$2 try=$3 line=$4 W=$OUTB/$2 why="" rc auth=0
  rc=$(cat "$W/sim_rc" 2>/dev/null || echo 无)
  if [ ! -d "$W" ]; then why="没起来（没等到空槽或回合目录没建出来）"
  elif [ -f "$W/preflight_failed" ]; then why="起不来：$(head -1 "$W/preflight_failed")"
  elif grep -qsE "LLM HTTP status (401|403)|http_status=(401|403)|\"http_status\": (401|403)" "$W"/skill_log.jsonl "$W"/server.log "$W"/agent2act.jsonl; then
    # 模型鉴权失败（12-04：Vertex 登录约 8 小时失效，之后整批回合都在 401 上白跑）：这一回合不算数，不计重试次数，
    # 批处理暂停取新回合，等 model_auth_probe.py 探到接口恢复再继续
    why="模型鉴权失败（HTTP 401/403，凭据过期？）"; auth=1
    echo "$(date +%s) $task" >> "$Q/auth_blocked"
  elif [ -f "$W/sim_hang" ]; then why="仿真启动卡死：$(head -c 200 "$W/sim_hang")"
  elif ! ls "$W"/hook/*/result.json >/dev/null 2>&1 && [ "$rc" != 124 ]; then why="仿真没出判定结果（sim_rc $rc，看 sim.log）"
  fi
  if [ -z "$why" ]; then mv "$Q/running/$n@$HOST" "$Q/done/$n@$HOST"; return; fi
  if { [ "$auth" = 1 ] || [ "$try" -lt "${MAX_TRIES:-3}" ]; } && [ "$(date +%s)" -lt $((DEADLINE - 1800)) ] && ! grep -qs "离截止不到" "$W/preflight_failed"; then
    mkdir -p "$OUTB/_retries"
    [ -d "$W" ] && mv "$W" "$OUTB/_retries/$task.try$try"
    [ -f "$OUTB/$task.ctr.log" ] && mv "$OUTB/$task.ctr.log" "$OUTB/_retries/$task.try$try.ctr.log"
    printf '%s\n' "$line" > "$Q/pending/${n%_t*}_t$((try + 1 - auth))"
    rm -f "$Q/running/$n@$HOST"
    printf '{"task": "%s", "try": %s, "host": "%s", "why": "%s", "at": %s}\n' "$task" "$try" "$HOST" "${why//\"/}" "$(date +%s)" >> "$Q/retries.jsonl"
    echo "[batch] $task 第 $try 次$why，重新排队 $(date +%T)"
  else
    mv "$Q/running/$n@$HOST" "$Q/failed/$n@$HOST"
    echo "[batch] $task 第 $try 次$why，不再重试 $(date +%T)"
  fi
}

# 本机最多 MAX_PARALLEL 个回合同时跑（2026-11-24 用户定 3：15 个并行一小时就把 Claude Code 额度用掉一半；A 轨缺省 24，见开头）。
# 每起一个回合，按“剩余时间 × 并行数 ÷ 还没起的回合数”给它分墙钟，回合到点正常结束（BMK_WALL_DEADLINE），轮到后面的回合。
# 多台机器一起跑时并行数按 QUEUE_PAR_TOTAL（所有机器之和）算，没给就按本机的。
PAR=${MAX_PARALLEL:-3}
PT=${QUEUE_PAR_TOTAL:-$PAR}
n=$(cat "$Q/total")
# 整台机器同时跑的回合上限（跨 run 算；12-02 mm-dev4 同时 18 个回合，仿真被拖慢）：每个在跑的回合在 host_running/<机器> 下
# 留一个记号（内容是它的进程号），进程不在了的记号当作残留清掉
HOSTMAX=${HOST_MAX_EPISODES:-12}
HR="${OUTB%/out/*}/host_running/$HOST"; mkdir -p "$HR"
host_running() {
  local c=0 f
  for f in "$HR"/*; do
    [ -f "$f" ] || continue
    if kill -0 "$(cat "$f" 2>/dev/null)" 2>/dev/null; then c=$((c + 1)); else rm -f "$f"; fi
  done
  echo $c
}
while true; do
  while [ "$(jobs -rp | wc -l)" -ge "$PAR" ] || [ "$(host_running)" -ge "$HOSTMAX" ]; do sleep 15; done
  if [ "$STARTUP_MAX" -gt 0 ] && [ "$(host_starting)" -ge "$STARTUP_MAX" ]; then
    echo "[batch] 本机已有 $STARTUP_MAX 个回合在启动，等它们连上策略再起新的 $(date +%T)"
    while [ "$(host_starting)" -ge "$STARTUP_MAX" ]; do sleep 5; done
  fi
  [ "$(date +%s)" -lt $((DEADLINE - 600)) ] || { echo "[batch] 离截止不到 10 分钟，不再取新回合"; break; }
  if [ -f "$Q/auth_blocked" ]; then          # 有回合因模型鉴权失败：先探测接口，恢复了再取新回合
    if probe=$("$HOST_PY" "$CODE_HOST/tools/kosmo/model_auth_probe.py" "$A2A_CFG_PATH" 2>&1); then
      rm -f "$Q/auth_blocked"; echo "[batch] 模型接口恢复（$probe），继续取回合 $(date +%T)"
    else
      [ "${AUTH_WARNED:-0}" = 1 ] || { echo "[batch] 模型鉴权失败，暂停取新回合，每 5 分钟探测一次（$probe）；重新登录 / 更新令牌后自动继续 $(date +%T)"; AUTH_WARNED=1; }
      sleep 300; continue
    fi
    AUTH_WARNED=0
  fi
  if ! item=$(claim); then
    # 没有待跑的：本机或别的机器还有在跑的（可能失败重排回来），等一会儿再看；都跑完了才结束
    if [ "$(jobs -rp | wc -l)" -gt 0 ] || compgen -G "$Q/running/*" >/dev/null; then sleep 30; continue; fi
    break
  fi
  line=$(cat "$Q/running/$item@$HOST")
  read -r task spec gf sc rs <<< "$line"
  try=${item##*_t}
  left=$(ls "$Q/pending" | wc -l)
  now=$(date +%s)
  budget=$(( (DEADLINE - 600 - now) * PT / (left + 1) ))
  dl=$(( now + budget + 600 ))
  [ $dl -le $DEADLINE ] || dl=$DEADLINE
  # 每回合墙钟上限（EP_WALL_MAX_MIN 分钟；A 轨缺省 30）：失败的回合不再拖满时限，一个 BMK 的总时长由最慢的回合决定
  if [ -n "${EP_WALL_MAX_MIN:-}" ]; then cap=$(( now + EP_WALL_MAX_MIN * 60 + 600 )); [ $dl -le $cap ] || dl=$cap; fi
  budget=$(( dl - 600 - now ))
  echo "[batch] 第 $((10#${item%%_*} + 1))/$n 个（第 $try 次，$HOST）：$task，给 $((budget / 60)) 分钟（到 $(date -d @$((dl - 600)) +%T) 正常结束）"
  need=$("$HOST_PY" - "$OUTB/need_wall.json" "$task" <<'PY'
import json, sys
print(json.load(open(sys.argv[1]))["need_wall_s"].get(sys.argv[2]) or 0)
PY
)
  [ "${need:-0}" -gt 0 ] && [ "$budget" -lt "$need" ] && echo "[batch] 提醒：$task 走满判定卡时限约要 $((need / 60)) 分钟墙钟，只分到 $((budget / 60)) 分钟，成绩会被时间截断"
  ( echo $BASHPID > "$HR/$RUN_ID.$item"; run_one "$task" "$spec" "$gf" "$sc" "$dl" "${rs:-}"; settle "$item" "$task" "$try" "$line"
    rm -f "$HR/$RUN_ID.$item" ) < /dev/null &
  sleep "${LAUNCH_STAGGER_S:-10}"     # 错开启动（12-04：30 → 10 s：两台开发机都没碰到进程数上限，30 s 时 21 个槽要 20 分钟才填满）；LAUNCH_STAGGER_S 可调
done
wait
echo "[batch] 全部结束 $(date +%T)（$HOST：完成 $(ls "$Q/done" | wc -l)，放弃 $(ls "$Q/failed" | wc -l)，重排 $(cat "$Q/retries.jsonl" 2>/dev/null | wc -l) 次）"

# 诊断跟进（12-08 用户：子任务隔离、D2 真值替换、D3 难度扫描以后测评默认就跑）：A 轨模型批次整批结束后，后台起
# tools/kosmo/diag_followup.sh —— 从本批链式回合的存档 / 站位规划隔离和 D2 / D3 回合、起跟进批次、跑完重出本批报告。
# 下面照常先出一份只有链式结果的报告。DIAG_FOLLOWUP=0 关；=1 不是 A 轨也起。跟进批次自己不再起跟进（DIAG_FOLLOWUP=0）
FU=${DIAG_FOLLOWUP:-auto}
if [ "$FU" = auto ]; then
  FU=0
  # 模型规划器批次就起（12-09：原来只看 TRACK=A；G1 是 motion 模式 + 桥，没有 A 轨，也要起）：A 轨或 G1，规划器不是脚本
  { [ "${TRACK:-}" = A ] || [ "$ROBOT" = g1 ]; } && [ "${POLICY:-a2a}" = a2a ] && [ "$NOLLM" != 1 ] && [ -z "${EPISODES_FILE:-}${ORACLE:-}${SKILL_GT:-}${SWEEP_START_ALPHA:-}" ] && FU=1
fi
if [ "$FU" = 1 ] && ! compgen -G "$Q/running/*" >/dev/null && mkdir "$OUTB/.followup_lock" 2>/dev/null; then
  echo "[batch] 起诊断跟进（隔离 + D2 / D3）$(date +%T)，日志 $OUTB/followup/followup.log"
  mkdir -p "$OUTB/followup"
  nohup bash "$CODE_HOST/tools/kosmo/diag_followup.sh" launch "$RUN_ID" > "$OUTB/followup/launch.log" 2>&1 < /dev/null &
fi

# 跑完自动出这一批的报告（12-04：五层测评报告 + 仿真链路报告，generative-sim-bmk 评测包另有成功率汇总）。
# 只在整批都结束时出：队列里没有在跑的回合（多台机器 join 同一批时，最后结束的那台出，目录锁保证只出一次）。
# AUTO_REPORT=0 关掉；AUTO_REPORT_ARGS 透传给 bmk.sh report（如 --no-video 不剪视频）。之后可用 bmk.sh report 重出
if [ "${AUTO_REPORT:-1}" = 1 ]; then
  sleep 5
  if compgen -G "$Q/running/*" >/dev/null; then
    echo "[batch] 别的机器还有回合在跑，报告由最后结束的那台出"
  elif mkdir "$OUTB/.report_lock" 2>/dev/null; then
    echo "[batch] 出报告 $(date +%T)（日志 $OUTB/report.log）"
    if MANIFEST="${MANIFEST:-configs/kosmo_g2/manifest.json}" bash "$CODE_HOST/tools/bmk.sh" report "$RUN_ID" "$RUN_ID" ${AUTO_REPORT_ARGS:-} \
         > "$OUTB/report.log" 2>&1; then
      R="$SIM_ROOT/report/$RUN_ID"
      echo "[batch] 报告已出 $(date +%T)：五层测评报告 $R/report/five_layer/index.html（单文件 $R/report/five_layer_standalone.html），仿真链路报告 $R/report/pipeline/index.html"
      echo "$R" > "$OUTB/REPORT_DIR"
    else
      echo "[batch] 出报告失败（退出码 $?），看 $OUTB/report.log；修好后可手动重出：bash tools/bmk.sh report $RUN_ID $RUN_ID"
    fi
  fi
fi
