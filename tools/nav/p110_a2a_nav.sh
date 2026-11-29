#!/usr/bin/env bash
# 在 Mac / 工作站上跑：P110 上并行跑 Agent2Act + 导航技能的移动版 G2 kosmo 回合（每回合一个 ctr 容器、一张卡）。
#   bash tools/nav/p110_a2a_nav.sh <Agent2Act 配置名> <清单 JSON> <任务正则> [墙钟上限秒，缺省 5400]
#   env：RUN（缺省 a2anav_<时间>）、GPUS（缺省 "0 2 3 6 7"）、SLOTS（每卡同时几个回合，缺省 1）、NAV_OFF=1（对照：不加导航技能）、
#        GF、SETTLE、NAV_TUCK、NAV_PARAMS、EP_WALL（每回合墙钟上限秒，缺省 2700）、NAV_FAST（缺省 1）、POLICY_DONE（缺省 1：宣布完成后再等 POLICY_DONE_GRACE=5 仿真秒判定，没过判失败结束）、
#        BMK_CHASSIS_TUNE（底盘伺服限速按段长走，缺省开 {"max_speed":0.6,"max_accel":0.6,"pace":1.5}；off 关掉）、
#        BMK_SETTLE_CHASSIS_TOL（按需等停稳，缺省不开）、BMK_ATOMIC_OBS（观测同一物理步取，设了等停稳阈值时自动开），
#        见 bmk/adapters/geniesim_chassis_tune.py
# 例：bash tools/nav/p110_a2a_nav.sh g2crsb90d_nav_check.json configs/kosmo_g2m/move_orange.json 'move_orange_l1$'
#     bash tools/nav/p110_a2a_nav.sh g2crsb90d_gemini4argon.json configs/kosmo_g2m/move_orange.json 'move_orange_l[0-4]$'
# 做的事：工作站仓库 → P110 runs/<RUN>/code；工作站 genie_sim 的 source/agent2act 本地改动（底盘控制补丁）→ P110 genie_sim；
# Gemini 规划器走 P110 的 127.0.0.1:19800（vertex_gemini_proxy.py，工作站每 45 分钟推令牌）。
# 输出 P110 /mnt/data/yelin/sim/out/<RUN>/<任务>/（见 a2a_nav_episode.sh）。
set -euo pipefail
CFG=${1:?Agent2Act 配置名}; MAN=${2:?清单}; FILTER=${3:?任务正则}; WALL=${4:-5400}
WS=${WS_HOST:-yelin@100.124.45.126}; P=${P110_HOST:-P110}
PW=${P110_FROM_WS:-root@47.85.126.110}   # 工作站直连 P110（工作站自己的钥匙）：大块数据不经 Mac 中转（经 Mac 时常超时）
RUN=${RUN:-a2anav_$(date +%Y%m%d_%H%M%S)}
GPUS=${GPUS:-"0 2 3 6 7"}
TUNE=${BMK_CHASSIS_TUNE:-'{"max_speed": 0.6, "max_accel": 0.6, "pace": 1.5}'}   # base_move 段长按 0.5 m/s 算，伺服原来会冲到 ~1 m/s
[ "$TUNE" = off ] && TUNE=
SIM=/mnt/data/yelin/sim
REPO=/home/yelin/codes/maxinsights_sim_self
ssh "$WS" "tar --warning=no-file-changed -C $REPO --exclude=.git --exclude=out --exclude=.venv_agent --exclude=__pycache__ -cf - . \
  | ssh -o ConnectTimeout=10 $PW 'mkdir -p $SIM/runs/$RUN/code && tar -C $SIM/runs/$RUN/code -xf - && mkdir -p $SIM/out/$RUN && chown 1234:1234 $SIM/out/$RUN'"
ssh "$WS" "cd /home/yelin/codes/genie_sim && git ls-files -m -o --exclude-standard -- source/agent2act | grep -v __pycache__ | tar -cf - -T - \
  | ssh -o ConnectTimeout=10 $PW 'tar -C $SIM/genie_sim -xf - && chown -R 1234:1234 $SIM/genie_sim/source/agent2act'"
ssh "$P" "/usr/bin/python3.11 - $SIM/runs/$RUN/code '$MAN' '$FILTER' $SIM/out/$RUN" <<'PY'
import json, re, sys
code, man, flt, out = sys.argv[1:]
rows = []
for m in json.load(open(f"{code}/{man}")):
    if re.search(flt, m["task"]):
        json.dump(m["bindings"], open(f"{out}/{m['task']}.bind.json", "w"), ensure_ascii=False)
        rows.append(f"{m['task']} {m.get('spec', 'specs/tasks/K02.yaml')}")
open(f"{out}/episodes.txt", "w").write("\n".join(rows) + "\n")
print("\n".join(rows))
PY
DEADLINE=$(( $(date +%s) + WALL ))
cat <<EOS | ssh "$P" "cat > $SIM/out/$RUN/batch.sh"
#!/usr/bin/env bash
set -uo pipefail
SIM=$SIM; RUN=$RUN; ROOTFS=/mnt/data/yelin/geniesim4/rootfs
ENVS=()
while IFS= read -r e; do ENVS+=(--env "\$e"); done < <(/usr/bin/python3.11 -c "import json;[print(e) for e in json.load(open('/mnt/data/yelin/geniesim4/config.json'))['config']['Env']]")
run_one() {   # \$1 任务 \$2 判定卡
  while true; do
    for k in \$(seq 0 $(( ${SLOTS:-1} - 1 ))); do for g in $GPUS; do
      exec {fd}>"\$SIM/locks/nav_gpu\${g}\$( [ \$k -gt 0 ] && echo _\$k ).lock"
      if flock -n \$fd; then
        local port=\$((18600 + 10 * g + 5 + 2 * k))
        echo "[a2anav] \$1 → GPU \$g 端口 \$port \$(date +%T)"
        chown 1234:1234 \$SIM/out/\$RUN/\$1.bind.json
        ctr -n default run --rm --net-host --rlimit-nofile 65535:65535 --runc-binary /usr/bin/nvidia-container-runtime --rootfs \\
          "\${ENVS[@]}" --env NVIDIA_VISIBLE_DEVICES=\$g --env NVIDIA_DRIVER_CAPABILITIES=all \\
          --env ROS_DOMAIN_ID=\$((60 + g + 10 * k)) --env CODE=/code --env GF=${GF:-4} --env SETTLE=${SETTLE:-} --env NAV_OFF=${NAV_OFF:-0} --env NAV_TUCK=${NAV_TUCK:-1} --env NAV_PARAMS='${NAV_PARAMS:-}' --env EP_WALL=${EP_WALL:-2700} --env NAV_FAST=${NAV_FAST:-1} --env POLICY_DONE=${POLICY_DONE:-1} --env POLICY_DONE_GRACE=${POLICY_DONE_GRACE:-5} \\
          --env BMK_CHASSIS_TUNE='$TUNE' --env BMK_SETTLE_CHASSIS_TOL='${BMK_SETTLE_CHASSIS_TOL:-}' --env BMK_ATOMIC_OBS='${BMK_ATOMIC_OBS:-}' \\
          --mount "type=bind,src=\$SIM/genie_sim_assets,dst=/geniesim_assets,options=rbind:rw" \\
          --mount "type=bind,src=\$SIM/genie_sim,dst=/workspace,options=rbind:rw" \\
          --mount "type=bind,src=\$SIM/runs/\$RUN/code,dst=/code,options=rbind:ro" \\
          --mount "type=bind,src=\$SIM/out/\$RUN,dst=/out,options=rbind:rw" \\
          --mount "type=bind,src=\$SIM/cache/kit,dst=/isaac-sim/kit/cache,options=rbind:rw" \\
          --mount "type=bind,src=\$SIM/cache/ov,dst=/home/isaac-sim/.cache/ov,options=rbind:rw" \\
          --mount "type=bind,src=\$SIM/cache/nv,dst=/home/isaac-sim/.nv,options=rbind:rw" \\
          --cwd /tmp "\$ROOTFS" a2anav_\${RUN}_\$1 /usr/local/bin/geniesim-entrypoint bash -lc \\
          "bash /code/tools/nav/a2a_nav_episode.sh \$1 \$2 /out/\$1.bind.json /code/configs/agent2act/$CFG \$port /out/\$1 $DEADLINE" \\
          > \$SIM/out/\$RUN/\$1.ctr.log 2>&1 < /dev/null
        echo "[a2anav] \$1 结束 \$(date +%T)"
        exec {fd}>&-
        return
      fi
      exec {fd}>&-
    done; done
    sleep 10
  done
}
while read -r task spec; do
  [ -n "\$task" ] || continue
  run_one \$task \$spec &
  sleep 20
done < \$SIM/out/\$RUN/episodes.txt
wait
echo "[a2anav] 全部结束 \$(date +%T)"
EOS
ssh "$P" "chmod +x $SIM/out/$RUN/batch.sh && cd $SIM/out/$RUN && { setsid nohup ./batch.sh > batch.log 2>&1 < /dev/null & } ; echo started $RUN"
