#!/usr/bin/env bash
# 在 Mac / 工作站上跑：超市导航测评在 P110 上并行跑（每个用例一个 ctr 容器、一张卡），结果拉回工作站。
#   bash tools/nav/p110_nav_batch.sh [用例 id ...]          # 不给就跑 configs/nav/store_cases.json 全部
#   env：BMK_CHASSIS_TUNE / BMK_SETTLE_CHASSIS_TOL / BMK_ATOMIC_OBS（传进容器：底盘运控外挂优化）、SLOTS（每卡同时几个用例，缺省 1）、CASES（用例文件，缺省 configs/nav/store_cases.json；kosmo 对照用 configs/nav/kosmo_cases.json）、RUN（缺省 nav_<时间>）、GPUS（缺省 "2 3 6 7"；P110 的 1/4/5 是别人的，不用）、PAR（同时几个，缺省 4）、
#        WS_HOST（缺省 yelin@100.124.45.126）、P110_HOST（缺省 P110）、CASE_ARGS（传给 run_case.py）
# 代码：工作站 maxinsights_sim_self 工作区 → P110 /mnt/data/yelin/sim/runs/<RUN>/code（只读挂进容器 /code）。
# genie_sim 任务 g2m_nav_store：容器里跑 tools/nav/build_nav_task.py 写进 P110 的 genie_sim 工作副本（只动自己那一段）。
# 输出 P110 /mnt/data/yelin/sim/out/<RUN>/<用例>/（同 run_case.py），汇总 summary.json，拷回工作站 out/nav/<RUN>/（不含视频）。
set -euo pipefail
WS=${WS_HOST:-yelin@100.124.45.126}; P=${P110_HOST:-P110}
PW=${P110_FROM_WS:-root@47.85.126.110}   # 工作站直连 P110（工作站自己的钥匙）：大块数据不经 Mac 中转（经 Mac 时常超时）
RUN=${RUN:-nav_$(date +%Y%m%d_%H%M%S)}
GPUS=${GPUS:-"2 3 6 7"}; PAR=${PAR:-4}
SIM=/mnt/data/yelin/sim
REPO=/home/yelin/codes/maxinsights_sim_self
ssh "$WS" "tar --warning=no-file-changed -C $REPO --exclude=.git --exclude=out --exclude=.venv_agent --exclude=__pycache__ -cf - . \
  | ssh -o ConnectTimeout=10 $PW 'mkdir -p $SIM/runs/$RUN/code && tar -C $SIM/runs/$RUN/code -xf - && mkdir -p $SIM/out/$RUN && chown 1234:1234 $SIM/out/$RUN'"
IDS=("$@")
if [ ${#IDS[@]} -eq 0 ]; then
  IDS=($(ssh "$P" "/usr/bin/python3.11 -c \"import json;[print(c['id']) for c in json.load(open('$SIM/runs/$RUN/code/${CASES:-configs/nav/store_cases.json}'))['cases']]\""))   # Mac 的 bash 3 没有 mapfile
fi
cat <<EOS | ssh "$P" "cat > $SIM/out/$RUN/batch.sh"
#!/usr/bin/env bash
set -uo pipefail
SIM=$SIM; RUN=$RUN; ROOTFS=/mnt/data/yelin/geniesim4/rootfs
ENVS=()
while IFS= read -r e; do ENVS+=(--env "\$e"); done < <(/usr/bin/python3.11 -c "import json;[print(e) for e in json.load(open('/mnt/data/yelin/geniesim4/config.json'))['config']['Env']]")
ctr_run() {   # \$1 GPU \$2 容器名 \$3 命令 [\$4 槽号]
  ctr -n default run --rm --net-host --rlimit-nofile 65535:65535 --runc-binary /usr/bin/nvidia-container-runtime --rootfs \\
    "\${ENVS[@]}" --env NVIDIA_VISIBLE_DEVICES=\$1 --env NVIDIA_DRIVER_CAPABILITIES=all --env ROS_DOMAIN_ID=\$((40 + \$1 + 10 * \${4:-0})) \\
    --env BMK_CHASSIS_TUNE='${BMK_CHASSIS_TUNE:-}' --env BMK_SETTLE_CHASSIS_TOL='${BMK_SETTLE_CHASSIS_TOL:-}' --env BMK_ATOMIC_OBS='${BMK_ATOMIC_OBS:-}' \\
    --mount "type=bind,src=\$SIM/genie_sim_assets,dst=/geniesim_assets,options=rbind:rw" \\
    --mount "type=bind,src=\$SIM/genie_sim,dst=/workspace,options=rbind:rw" \\
    --mount "type=bind,src=\$SIM/runs/\$RUN/code,dst=/code,options=rbind:ro" \\
    --mount "type=bind,src=\$SIM/out/\$RUN,dst=/out,options=rbind:rw" \\
    --mount "type=bind,src=\$SIM/cache/kit,dst=/isaac-sim/kit/cache,options=rbind:rw" \\
    --mount "type=bind,src=\$SIM/cache/ov,dst=/home/isaac-sim/.cache/ov,options=rbind:rw" \\
    --mount "type=bind,src=\$SIM/cache/nv,dst=/home/isaac-sim/.nv,options=rbind:rw" \\
    --cwd /tmp "\$ROOTFS" "\$2" /usr/local/bin/geniesim-entrypoint bash -lc "\$3" < /dev/null
}
G0=\$(echo $GPUS | awk '{print \$1}')
ctr_run \$G0 nav_\${RUN}_build "python3 /code/tools/nav/build_nav_task.py" > \$SIM/out/\$RUN/build_task.log 2>&1
run_case() {  # \$1 用例：等一个空槽（每张卡 SLOTS 个槽，每个槽一把锁）
  while true; do
    for k in \$(seq 0 $(( ${SLOTS:-1} - 1 ))); do for g in $GPUS; do
      exec {fd}>"\$SIM/locks/nav_gpu\${g}\$( [ \$k -gt 0 ] && echo _\$k ).lock"
      if flock -n \$fd; then
        local port=\$((18600 + 10 * g + 2 * k))
        echo "[nav] \$1 → GPU \$g 槽 \$k 端口 \$port \$(date +%T)"
        ctr_run \$g nav_\${RUN}_\$1 "python3 /code/tools/nav/run_case.py \$1 --cases /code/${CASES:-configs/nav/store_cases.json} --out /out --port \$port ${CASE_ARGS:-}" \$k > \$SIM/out/\$RUN/\$1.ctr.log 2>&1
        echo "[nav] \$1 结束 \$(date +%T)"
        exec {fd}>&-
        return
      fi
      exec {fd}>&-
    done; done
    sleep 10
  done
}
for id in ${IDS[*]}; do
  while [ \$(jobs -rp | wc -l) -ge $PAR ]; do sleep 5; done
  run_case \$id &
  sleep 15
done
wait
ctr_run \$G0 nav_\${RUN}_sum "python3 /code/tools/nav/summarize.py /out" > \$SIM/out/\$RUN/summary.txt 2>&1
echo "[nav] 全部结束 \$(date +%T)"
EOS
ssh "$P" "chmod +x $SIM/out/$RUN/batch.sh && cd $SIM/out/$RUN && nohup ./batch.sh > batch.log 2>&1 < /dev/null & echo started $RUN"
echo "P110 $SIM/out/$RUN/batch.log；跑完后拉回：ssh $P 'tar -C $SIM/out -cf - --exclude=video --exclude=geniesim $RUN' | ssh $WS 'mkdir -p ~/codes/genie_sim/output/mss_nav/out/nav && tar -C ~/codes/genie_sim/output/mss_nav/out/nav -xf -'"
