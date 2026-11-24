#!/usr/bin/env bash
# 在 P110 宿主机上跑：Opus 5.5 + Agent2Act 并行跑 configs/kosmo_g2/manifest.json 里的 15 个 G2 kosmo 回合。
#   p110_a2a_batch.sh <run_id> <截止时间，如 "2026-11-25 07:00"> [任务名过滤正则]
# 前提：代码已同步到 /mnt/data/yelin/sim/runs/<run_id>/code（tools/kosmo/p110_a2a_launch.sh 在 Mac 上做），
#       ~/.config/robodojo/claude-experiment.token 和 ~/.local/bin/claude 在本机（规划器经本机桥 18996 调 Opus 5.5）。
# 与 tools/p110/p110_gpu_run.sh 同一套容器设置，区别：每张卡 3 个槽（SLOTS_PER_GPU），一张 96 GB 的卡同时跑 3 个仿真；
# 只用 P110_GPUS（缺省 0 2 3 6 7，1/4/5 是别人的训练），卡上已用显存超过 MAX_USED_MB 就不再放。
# 端口按槽推：Agent2Act 18700 + 10*GPU + 槽。所有回合同一个截止时间（到点被 timeout 截断，判定照常出结果）。
set -uo pipefail
RUN_ID=$1; DEADLINE_STR=$2; FILTER=${3:-.}
SIM=/mnt/data/yelin/sim
ROOTFS=/mnt/data/yelin/geniesim4/rootfs
CODE_HOST=$SIM/runs/$RUN_ID/code
OUTB=$SIM/out/$RUN_ID
GPUS=${P110_GPUS:-"0 2 3 6 7"}
SLOTS=${SLOTS_PER_GPU:-3}
MAX_USED_MB=${MAX_USED_MB:-70000}
DEADLINE=$(date -d "$DEADLINE_STR" +%s)
mkdir -p "$OUTB" "$SIM/cache/kit" "$SIM/cache/ov" "$SIM/cache/nv" "$SIM/locks"
chown 1234:1234 "$OUTB" "$SIM/cache/kit" "$SIM/cache/ov" "$SIM/cache/nv"
echo "[batch] run $RUN_ID，截止 $DEADLINE_STR（$DEADLINE），GPU $GPUS × $SLOTS 槽"

# 本机桥：一个，所有回合共用（线程化，每个请求单独起 claude -p）
if ! (exec 3<>/dev/tcp/127.0.0.1/18996) 2>/dev/null; then
  mkdir -p "$OUTB/bridge"
  nohup /usr/bin/python3.11 "$CODE_HOST/tools/claude_messages_bridge.py" --port 18996 --work "$OUTB/bridge" \
    --log "$OUTB/bridge_calls.jsonl" > "$OUTB/bridge.log" 2>&1 &
  echo $! > "$OUTB/bridge.pid"
  sleep 2
fi
(exec 3<>/dev/tcp/127.0.0.1/18996) 2>/dev/null || { echo "[batch] 本机桥没起来"; tail "$OUTB/bridge.log"; exit 3; }

# 每个回合的绑定 JSON、判定卡、夹爪力
/usr/bin/python3.11 - "$CODE_HOST/configs/kosmo_g2/manifest.json" "$OUTB" "$FILTER" <<'PY'
import json, re, sys
man, outb, flt = json.load(open(sys.argv[1])), sys.argv[2], sys.argv[3]
rows = []
for m in man:
    if not re.search(flt, m["task"]):
        continue
    json.dump(m["bindings"], open(f"{outb}/{m['task']}.bind.json", "w"), ensure_ascii=False)
    gf = 15 if m["kosmo_task"] == "move_thermos_to_table" else 4    # 保温壶：28 N 时捏把手会转动掉落（见 kosmo 报告）
    # genie_sim 每段检查器的 StepOut 加起来（保温壶 100 s、装饮料 210 s）短于 K02 / K03 的 t_max（180 / 300 s），
    # 任何一段超时 genie_sim 就结束回合；放大 2 倍，让时限由判定卡决定。开微波炉的 1800 步正好等于 K01 的 60 s
    sc = 1 if m["kosmo_task"] == "open_microwave" else 2
    rows.append(f"{m['task']} {m['spec']} {gf} {sc}")
open(f"{outb}/episodes.txt", "w").write("\n".join(rows) + "\n")
PY
chown 1234:1234 "$OUTB"/*.bind.json

run_one() {   # $1 任务 $2 判定卡 $3 夹爪力 $4 StepOut 放大倍数
  local task=$1 spec=$2 gf=$3 sc=$4
  while true; do
    for g in $GPUS; do
      used=$(nvidia-smi -i "$g" --query-gpu=memory.used --format=csv,noheader,nounits | tr -d ' ')
      [ "${used:-99999}" -lt "$MAX_USED_MB" ] || continue
      for k in $(seq 0 $((SLOTS - 1))); do
        exec {fd}>"$SIM/locks/gpu${g}_slot${k}.lock"
        if flock -n $fd; then
          local port=$((18700 + 10 * g + k))
          echo "[batch] $task → GPU $g 槽 $k 端口 $port $(date +%T)"
          ENVS=()
          while IFS= read -r e; do ENVS+=(--env "$e"); done < <(/usr/bin/python3.11 -c \
            "import json;[print(e) for e in json.load(open('/mnt/data/yelin/geniesim4/config.json'))['config']['Env']]")
          ctr -n default run --rm --net-host --rlimit-nofile 65535:65535 --runc-binary /usr/bin/nvidia-container-runtime --rootfs \
            "${ENVS[@]}" --env NVIDIA_VISIBLE_DEVICES="$g" --env NVIDIA_DRIVER_CAPABILITIES=all --env P110_GPU="$g" \
            --env CODE=/code --env KOSMO=/geniesim_assets/background/kosmo_appliances --env OUT=/out --env ROS_DOMAIN_ID=$((1 + 3 * g + k)) \
            --mount "type=bind,src=$SIM/genie_sim_assets,dst=/geniesim_assets,options=rbind:rw" \
            --mount "type=bind,src=$SIM/genie_sim,dst=/workspace,options=rbind:rw" \
            --mount "type=bind,src=$CODE_HOST,dst=/code,options=rbind:ro" \
            --mount "type=bind,src=$OUTB,dst=/out,options=rbind:rw" \
            --mount "type=bind,src=$SIM/cache/kit,dst=/isaac-sim/kit/cache,options=rbind:rw" \
            --mount "type=bind,src=$SIM/cache/ov,dst=/home/isaac-sim/.cache/ov,options=rbind:rw" \
            --mount "type=bind,src=$SIM/cache/nv,dst=/home/isaac-sim/.nv,options=rbind:rw" \
            --cwd /tmp "$ROOTFS" "a2a_${RUN_ID}_${task}" /usr/local/bin/geniesim-entrypoint bash -lc \
            "bash /code/tools/kosmo/p110_a2a_episode.sh $task $spec /out/$task.bind.json $port $gf $DEADLINE $sc" \
            > "$OUTB/$task.ctr.log" 2>&1 < /dev/null      # stdin 不给 ctr：否则它把 episodes.txt 余下的行读走，只起第一个回合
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

while read -r task spec gf sc <&3; do
  [ -n "$task" ] || continue
  run_one "$task" "$spec" "$gf" "$sc" < /dev/null &
  sleep 45     # 错开启动：着色器缓存、assets 加载不要 15 个同时抢
done 3< "$OUTB/episodes.txt"
wait
echo "[batch] 全部结束 $(date +%T)"
