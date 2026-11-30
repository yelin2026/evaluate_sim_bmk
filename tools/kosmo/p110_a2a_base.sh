#!/usr/bin/env bash
# 在 Mac 上跑：Agent2Act（加了底盘控制，patches/agent2act_base_control.patch）在 P110 上跑 1 个 genie_sim 自带的移动底盘 G2 回合。
#   bash tools/kosmo/p110_a2a_base.sh <genie_sim 任务，如 g2crsb90d_sandbox_store_return_juice> <Agent2Act 配置名> [墙钟上限秒，缺省 3600]
#   墙钟上限到了之前 5 分钟，评测钩子让回合正常收尾（BMK_WALL_DEADLINE）。
#   配置：g2crsb90d_base_check.json（脚本化规划器，不调模型：后退 1 m、左转 90°、右转 90°、前进 1 m，每次之后等一下）
#         g2crsb90d_opus55.json（Opus 5.5，经 P110 上的本机桥 18996；桥没起就先起一个）
# 做的事：工作站 genie_sim 里 source/agent2act 的本地改动 → P110 的 genie_sim；本仓库 → P110 runs/<run>/code；
#   占一个 GPU 槽（与 p110_a2a_batch.sh 同一套锁，缺省 GPU 7 槽 2），容器里起 Agent2Act + geniesim benchmark run。
# 输出：P110 /mnt/data/yelin/sim/out/<run>/<任务>/：sim.log、server.log、agent2act.jsonl、agent2act.trace/、video/、geniesim/、chassis_track.txt（到位误差）、hook/（状态记录）
set -euo pipefail
TASK=${1:?任务}; CFG=${2:?Agent2Act 配置名}; WALL=${3:-3600}
WS=${WS_HOST:-gpu}; P=${P110_HOST:-P110}; G=${GPU:-7}; K=${SLOT:-2}
REPO=/home/yelin/codes/maxinsights_sim_self
SIM=/mnt/data/yelin/sim
ROOTFS=/mnt/data/yelin/geniesim4/rootfs
RUN_ID=a2abase_$(date +%Y%m%d_%H%M%S)
PORT=$((18700 + 10 * G + K))
ssh "$WS" "tar --warning=no-file-changed -C $REPO --exclude=.git --exclude=out --exclude=.venv_agent --exclude=__pycache__ -cf - . || [ \$? -eq 1 ]" \
  | ssh "$P" "mkdir -p $SIM/runs/$RUN_ID/code && tar -C $SIM/runs/$RUN_ID/code -xf -"
ssh "$WS" "cd /home/yelin/codes/genie_sim && git ls-files -m -o --exclude-standard -- source/agent2act | grep -v __pycache__ | tar -cf - -T -" \
  | ssh "$P" "tar -C $SIM/genie_sim -xf - && chown -R 1234:1234 $SIM/genie_sim/source/agent2act"
ssh "$P" "mkdir -p $SIM/out/$RUN_ID && chown 1234:1234 $SIM/out/$RUN_ID"
if [[ "$CFG" != *base_check* ]]; then   # 规划器经本机桥调 Opus
  ssh "$P" "(exec 3<>/dev/tcp/127.0.0.1/18996) 2>/dev/null || { mkdir -p $SIM/out/$RUN_ID/bridge; nohup /usr/bin/python3.11 $SIM/runs/$RUN_ID/code/tools/claude_messages_bridge.py --port 18996 --work $SIM/out/$RUN_ID/bridge --log $SIM/out/$RUN_ID/bridge_calls.jsonl > $SIM/out/$RUN_ID/bridge.log 2>&1 < /dev/null & sleep 2; }"
fi
cat <<EOS | ssh "$P" "cat > $SIM/out/$RUN_ID/run.sh"
#!/usr/bin/env bash
set -uo pipefail
mkdir -p "$SIM/locks/\$(hostname -s)"   # 与 p110_a2a_batch.sh 同一套锁（2026-11-30 起按机器名分目录）
exec {fd}>"$SIM/locks/\$(hostname -s)/gpu${G}_slot${K}.lock"
flock \$fd
ENVS=()
while IFS= read -r e; do ENVS+=(--env "\$e"); done < <(/usr/bin/python3.11 -c "import json;[print(e) for e in json.load(open('/mnt/data/yelin/geniesim4/config.json'))['config']['Env']]")
ctr -n default run --rm --net-host --rlimit-nofile 65535:65535 --runc-binary /usr/bin/nvidia-container-runtime --rootfs \
  "\${ENVS[@]}" --env NVIDIA_VISIBLE_DEVICES=$G --env NVIDIA_DRIVER_CAPABILITIES=all --env ROS_DOMAIN_ID=$((1 + 3 * G + K)) \
  --mount "type=bind,src=$SIM/genie_sim_assets,dst=/geniesim_assets,options=rbind:rw" \
  --mount "type=bind,src=$SIM/genie_sim,dst=/workspace,options=rbind:rw" \
  --mount "type=bind,src=$SIM/runs/$RUN_ID/code,dst=/code,options=rbind:ro" \
  --mount "type=bind,src=$SIM/out/$RUN_ID,dst=/out,options=rbind:rw" \
  --mount "type=bind,src=$SIM/cache/kit,dst=/isaac-sim/kit/cache,options=rbind:rw" \
  --mount "type=bind,src=$SIM/cache/ov,dst=/home/isaac-sim/.cache/ov,options=rbind:rw" \
  --mount "type=bind,src=$SIM/cache/nv,dst=/home/isaac-sim/.nv,options=rbind:rw" \
  --cwd /tmp "$ROOTFS" "$RUN_ID" /usr/local/bin/geniesim-entrypoint bash -lc '
W=/out/$TASK; mkdir -p \$W; date +%s > \$W/start_epoch
cd /workspace/source/agent2act
PYTHONPATH=src nohup /usr/bin/python3.12 scripts/serve_llm.py --config /code/configs/agent2act/$CFG --port $PORT \
  --log-file \$W/agent2act.jsonl --trace-dir \$W/agent2act.trace > \$W/server.log 2>&1 &
for _ in \$(seq 120); do (exec 3<>/dev/tcp/127.0.0.1/$PORT) 2>/dev/null && break; sleep 1; done
cd /workspace
# 本仓库的评测钩子：不给 BMK_SPEC 时只录状态（hook/…/states.jsonl 里有底盘世界位姿）、不判定；
# 墙钟到 BMK_WALL_DEADLINE（开跑后 WALL-300 秒）让 StepOut 判超时、回合正常收尾（genie_sim 自带任务的 StepOut 常是 4e10）
export GENIESIM_PY_CMD=/code/tools/bmk_python BMK_OUT=\$W/hook BMK_WALL_DEADLINE=\$(( \$(date +%s) + $WALL - 300 ))
timeout $WALL geniesim benchmark run $TASK --infer-host localhost:$PORT -- \
  --benchmark.record=true --benchmark.record_video_dir=\$W/video --benchmark.output_dir=\$W/geniesim \
  --benchmark.pause_physics_during_inference=true --app.headless=true > \$W/sim.log 2>&1
echo \$? > \$W/sim_rc; date +%s > \$W/end_epoch
grep -a "chassis-track\\|did not settle" \$W/sim.log > \$W/chassis_track.txt
pkill -f "serve_llm.py --config /code/configs/agent2act/$CFG --port $PORT" || true'
EOS
ssh "$P" "nohup bash $SIM/out/$RUN_ID/run.sh > $SIM/out/$RUN_ID/ctr.log 2>&1 < /dev/null &"
echo "$RUN_ID"
echo "输出：P110 $SIM/out/$RUN_ID/$TASK/"
