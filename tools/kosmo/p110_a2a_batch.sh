#!/usr/bin/env bash
# 在跑仿真的机器上跑（P110 / mm-dev4 / 按 configs/site/<机器>.env 配好的任何机器）：Agent2Act（或参考解）并行跑清单里的 G2 kosmo 回合。
# 机器相关的设置（数据目录、ctr 容器或宿主机模式、GPU、python）全在站点配置里，见 tools/kosmo/site.sh；不给 BMK_SITE 时按 P110。
#   p110_a2a_batch.sh <run_id> <截止时间，如 "2026-11-25 07:00"> [任务名过滤正则]
# 前提：代码已同步到 /mnt/data/yelin/sim/runs/<run_id>/code（tools/kosmo/p110_a2a_launch.sh 在 Mac 上做），
#       ~/.config/robodojo/claude-experiment.token 和 ~/.local/bin/claude 在本机（规划器经本机桥 18996 调 Opus 5.5）。
# 与 tools/p110/p110_gpu_run.sh 同一套容器设置，区别：每张卡 3 个槽（SLOTS_PER_GPU），一张 96 GB 的卡同时跑 3 个仿真；
# 只用 P110_GPUS（缺省 0 2 3 6 7，1/4/5 是别人的训练），卡上已用显存超过 MAX_USED_MB 就不再放。
# 端口按槽推：Agent2Act 18700 + 10*GPU + 槽。所有回合同一个截止时间（到点被 timeout 截断，判定照常出结果）。
set -uo pipefail
RUN_ID=$1; DEADLINE_STR=$2; FILTER=${3:-.}
. "$(dirname "$0")/site.sh"
SIM=$SIM_ROOT
CODE_HOST=$SIM/runs/$RUN_ID/code
OUTB=$SIM/out/$RUN_ID
A2A_CONFIG=${A2A_CONFIG:-g2_opus55_v2.json}   # Agent2Act 配置（configs/agent2act/ 下）；low = 规划器推理强度 low
SLOTS=$SLOTS_PER_GPU
DEADLINE=$(date -d "$DEADLINE_STR" +%s)
mkdir -p "$OUTB" "$SIM/cache/kit" "$SIM/cache/ov" "$SIM/cache/nv" "$SIM/locks"
site_chown "$OUTB" "$SIM/cache/kit" "$SIM/cache/ov" "$SIM/cache/nv"
echo "[batch] 站点 $SITE_NAME（$RUNNER），run $RUN_ID，截止 $DEADLINE_STR（$DEADLINE），GPU $GPUS × $SLOTS 槽"
# 批跑配置写进 run 目录：汇总 / 报告从这里读被测配置，不靠人记
cat > "$OUTB/run_config.json" <<JSON
{"run_id": "$RUN_ID", "policy": "${POLICY:-a2a}", "manifest": "${MANIFEST:-configs/kosmo_g2/manifest.json}", "deadline": "$DEADLINE_STR", "a2a_config": "$A2A_CONFIG", "gpus": "$GPUS", "slots_per_gpu": $SLOTS,
 "max_parallel": "${MAX_PARALLEL:-}", "site": "$SITE_NAME", "runner": "$RUNNER", "genie_sim_dir": "$GENIE_SIM_DIR",
 "genie_sim_commit": "$(git -c safe.directory="*" -C "$GENIE_SIM_DIR" rev-parse HEAD 2>/dev/null)", "genie_sim_pkg":"$(head -1 "$GENIE_SIM_DIR/GENIE_SIM_VERSION.txt" 2>/dev/null | tr -d '"')$(sed -n 2p "$GENIE_SIM_DIR/GENIE_SIM_VERSION.txt" 2>/dev/null | tr -d '"' | sed 's/^/ /')", "oracle": "${ORACLE:-}", "sweep_start_alpha": "${SWEEP_START_ALPHA:-}", "ref_server": "${REF_SERVER:-}", "started": $(date +%s)}
JSON

# 本机桥：一个，所有回合共用（线程化，每个请求单独起 claude -p）。POLICY=ref（参考解可行性检查）不用
# A2A 配置里规划器 endpoint 的端口：18996 = Claude Read 桥（缺省），18995 = Claude 内联桥，19800 = Vertex Gemini 代理（工作站，经隧道）
EP_PORT=$("$HOST_PY" -c "import json,re,sys;e=json.load(open(sys.argv[1]))['planner'].get('endpoint') or '';m=re.search(r':(\d+)/',e);print(m.group(1) if m else '')" "$CODE_HOST/configs/agent2act/$A2A_CONFIG" 2>/dev/null)
if [ "${POLICY:-a2a}" != ref ] && [ "$EP_PORT" = "$GEMINI_PROXY_PORT" ]; then
  (exec 3<>/dev/tcp/127.0.0.1/"$GEMINI_PROXY_PORT") 2>/dev/null || { echo "[batch] Gemini 代理 127.0.0.1:$GEMINI_PROXY_PORT 不通（先 bash tools/bmk.sh proxy）"; exit 3; }
elif [ "${POLICY:-a2a}" != ref ] && ! (exec 3<>/dev/tcp/127.0.0.1/18996) 2>/dev/null; then
  mkdir -p "$OUTB/bridge"
  nohup "$HOST_PY" "$CODE_HOST/tools/claude_messages_bridge.py" --port 18996 --work "$OUTB/bridge" \
    --log "$OUTB/bridge_calls.jsonl" > "$OUTB/bridge.log" 2>&1 &
  echo $! > "$OUTB/bridge.pid"
  sleep 2
fi
[ "${POLICY:-a2a}" = ref ] || [ "$EP_PORT" = "$GEMINI_PROXY_PORT" ] || (exec 3<>/dev/tcp/127.0.0.1/18996) 2>/dev/null || { echo "[batch] 本机桥没起来"; tail "$OUTB/bridge.log"; exit 3; }
# 内联版本机桥（图片直接放进消息，一轮完成，省额度）：A2A 配置的规划器 endpoint 指到 18995 时用。整机共用一个，
# 日志放 out/a2a_bridge_inline/bridge_calls.jsonl（看门狗、a2a_report_data 按 out/*/bridge_calls.jsonl 扫）
if [ "${POLICY:-a2a}" != ref ] && grep -q '127.0.0.1:18995' "$CODE_HOST/configs/agent2act/$A2A_CONFIG" 2>/dev/null; then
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
if [ -n "${EPISODES_FILE:-}" ]; then
  cp "$EPISODES_FILE" "$OUTB/episodes.txt"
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
    if m.get("source") == "generative-sim-bmk" and not os.path.isfile(gcfg):     # 评测包没装到这台机器的 genie_sim
        print(f"[batch] 跳过 {m['task']}：{gcfg} 不存在，先 bash tools/bmk.sh install-bmk <评测包>", file=sys.stderr)
        continue
    json.dump(m["bindings"], open(f"{outb}/{m['task']}.bind.json", "w"), ensure_ascii=False)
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
ex = json.load(open(f"{code}/configs/agent2act/{cfg}"))["execution"]["execute_steps"] if pol != "ref" else None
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

run_one() {   # $1 任务 $2 判定卡 $3 夹爪力 $4 StepOut 放大倍数 $5 本回合截止 epoch [$6 恢复点]
  local task=$1 spec=$2 gf=$3 sc=$4 dl=$5 rs=${6:-}
  while true; do
    for g in $GPUS; do
      used=$(nvidia-smi -i "$g" --query-gpu=memory.used --format=csv,noheader,nounits | tr -d ' ')
      [ "${used:-99999}" -lt "$MAX_USED_MB" ] || continue
      for k in $(seq 0 $((SLOTS - 1))); do
        exec {fd}>"$SIM/locks/gpu${g}_slot${k}.lock"
        if flock -n $fd; then
          local port=$((18700 + 10 * g + k))
          echo "[batch] $task → GPU $g 槽 $k 端口 $port $(date +%T)"
          if [ "$RUNNER" = host ]; then   # 宿主机模式：镜像环境由 HOSTENV 包一层，路径用真实路径
            ( export CODE="$CODE_HOST" OUT="$OUTB" WORKSPACE="$GENIE_SIM_DIR" RUNS_DIR="$SIM/out" P110_GPU="$g" \
                POLICY="${POLICY:-a2a}" MANIFEST="${MANIFEST:-configs/kosmo_g2/manifest.json}" REF_SERVER="${REF_SERVER:-tools/kosmo/ref_server.py}" \
                REF_ARGS="${REF_ARGS:-}" ORACLE="${ORACLE:-}" SWEEP_START_ALPHA="${SWEEP_START_ALPHA:-}" \
                KOSMO="$ASSETS_DIR/background/kosmo_appliances" ROS_DOMAIN_ID=$((1 + 3 * g + k))
              export BMK_LD_EXTRA="${HOST_LD_EXTRA:-}"   # 回合脚本在包装脚本之后补进 LD_LIBRARY_PATH
              [ "$PIN_GPU" = 1 ] && export BMK_GPU="$g"
              cd /tmp && ${HOSTENV:+$HOSTENV} bash "$CODE_HOST/tools/kosmo/p110_a2a_episode.sh" $task $spec "$OUTB/$task.bind.json" $port $gf $dl $sc $A2A_CONFIG $rs
            ) > "$OUTB/$task.ctr.log" 2>&1 < /dev/null
          else
          ENVS=()
          while IFS= read -r e; do ENVS+=(--env "$e"); done < <("$HOST_PY" -c \
            "import json,sys;[print(e) for e in json.load(open(sys.argv[1]))['config']['Env']]" "$ROOTFS_CONFIG")
          ctr -n default run --rm --net-host --rlimit-nofile 65535:65535 --runc-binary /usr/bin/nvidia-container-runtime --rootfs \
            "${ENVS[@]}" --env NVIDIA_VISIBLE_DEVICES="$g" --env NVIDIA_DRIVER_CAPABILITIES=all --env P110_GPU="$g" \
            --env CODE=/code --env POLICY="${POLICY:-a2a}" --env MANIFEST="${MANIFEST:-configs/kosmo_g2/manifest.json}" --env REF_SERVER="${REF_SERVER:-tools/kosmo/ref_server.py}" --env REF_ARGS="${REF_ARGS:-}" --env ORACLE="${ORACLE:-}" --env SWEEP_START_ALPHA="${SWEEP_START_ALPHA:-}" --env KOSMO=/geniesim_assets/background/kosmo_appliances --env OUT=/out --env ROS_DOMAIN_ID=$((1 + 3 * g + k)) \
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
          exec {fd}>&-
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
PAR=${MAX_PARALLEL:-3}
mapfile -t EPS < "$OUTB/episodes.txt"
n=${#EPS[@]}
for ((i = 0; i < n; i++)); do
  read -r task spec gf sc rs <<< "${EPS[$i]}"
  [ -n "$task" ] || continue
  while [ "$(jobs -rp | wc -l)" -ge "$PAR" ]; do sleep 15; done
  now=$(date +%s)
  budget=$(( (DEADLINE - 600 - now) * PAR / (n - i) ))
  dl=$(( now + budget + 600 ))
  [ $dl -le $DEADLINE ] || dl=$DEADLINE
  echo "[batch] 第 $((i + 1))/$n 个：$task，给 $((budget / 60)) 分钟（到 $(date -d @$((dl - 600)) +%T) 正常结束）"
  need=$("$HOST_PY" - "$OUTB/need_wall.json" "$task" <<'PY'
import json, sys
print(json.load(open(sys.argv[1]))["need_wall_s"].get(sys.argv[2]) or 0)
PY
)
  [ "$need" -gt 0 ] && [ "$budget" -lt "$need" ] && echo "[batch] 提醒：$task 走满判定卡时限约要 $((need / 60)) 分钟墙钟，只分到 $((budget / 60)) 分钟，成绩会被时间截断"
  run_one "$task" "$spec" "$gf" "$sc" "$dl" "${rs:-}" < /dev/null &
  sleep 30     # 错开启动
done
wait
echo "[batch] 全部结束 $(date +%T)"
