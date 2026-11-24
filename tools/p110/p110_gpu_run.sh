#!/usr/bin/env bash
# ON P110: run one command in the geniesim4 environment (Isaac Sim 6.2) on one free GPU.
#   p110_gpu_run.sh <run_id> '<command>'
# - rootfs: /mnt/data/yelin/geniesim4/rootfs (unpacked from Docker Hub yonhdee/genie_sim:geniesim4 by
#   pull_image_rootfs.py; docker is not installed here and containerd's store is on the small system disk)
# - picks a GPU from P110_GPUS (default 0 2 3 6 7: 1/4/5 run other people's training) that is idle
#   with >= 30 GB free (shared with other jobs), max 2 of our runs per GPU; waits if none qualifies
# - mounts: assets -> /geniesim_assets, genie_sim checkout -> /workspace (as on the workstation),
#   this run's repo copy -> /code, outputs -> /out (= .../sim/out/<run_id>)
# - the command goes through the image's geniesim-entrypoint (ROS Jazzy env, geniesim packages
#   installed as isaac-sim, runs as isaac-sim uid 1234), exactly like the workstation container;
#   our P110 dirs (genie_sim, genie_sim_assets, out, cache) are owned by 1234 for that
# - inside the command: $P110_GPU / $P110_SLOT = GPU id and our slot on it (containers share the host
#   network: derive per-run ports from both, e.g. 18900+10*GPU+SLOT, ROS_DOMAIN_ID=20+10*GPU+SLOT; the
#   overnight Agent2Act batch uses 18700+10*GPU+K and its own ROS domains);
#   $CODE=/code, $KOSMO=/geniesim_assets/background/kosmo_appliances, $OUT=/out
set -uo pipefail
RUN_ID=$1; shift
SIM=/mnt/data/yelin/sim
ROOTFS=/mnt/data/yelin/geniesim4/rootfs
GPUS=${P110_GPUS:-"0 2 3 6 7"}
mkdir -p "$SIM/out/$RUN_ID" "$SIM/cache/kit" "$SIM/cache/ov" "$SIM/cache/nv" "$SIM/locks"
# the image's entrypoint runs the command as isaac-sim (uid 1234), like the workstation container
chown 1234:1234 "$SIM/out/$RUN_ID" "$SIM/cache/kit" "$SIM/cache/ov" "$SIM/cache/nv"
# GPUs are 96 GB and shared with other runs (e.g. the overnight Agent2Act batch, which takes about
# 45 GB/GPU with its own gpu{G}_slot{K} locks): a GPU qualifies when >= MIN_FREE_MB is free, and we
# put at most SLOTS of our runs on one GPU (locks gpu{G}_mine{K})
MIN_FREE_MB=${P110_MIN_FREE_MB:-30000}
SLOTS=${P110_SLOTS_PER_GPU:-2}
while true; do
  for g in $GPUS; do
   for k in $(seq 1 "$SLOTS"); do
    free=$(nvidia-smi -i "$g" --query-gpu=memory.free --format=csv,noheader,nounits | tr -d ' ')
    [ "${free:-0}" -ge "$MIN_FREE_MB" ] || continue
    exec 9>"$SIM/locks/gpu${g}_mine${k}.lock"
    if flock -n 9; then
      echo "[p110] run $RUN_ID on GPU $g slot $k (free ${free} MB)" >&2
      ENVS=()
      while IFS= read -r e; do ENVS+=(--env "$e"); done < <(/mnt/data/conda/bin/python3.10 -c \
        "import json;[print(e) for e in json.load(open('/mnt/data/yelin/geniesim4/config.json'))['config']['Env']]")
      # GPU via nvidia-container-runtime as the runc binary (legacy/auto mode reads NVIDIA_VISIBLE_DEVICES);
      # `ctr --gpus` needs CDI specs in /etc/cdi, which this host doesn't have and we don't install
      ctr -n default run --rm --net-host --rlimit-nofile 65535:65535 --runc-binary /usr/bin/nvidia-container-runtime --rootfs \
        "${ENVS[@]}" --env NVIDIA_VISIBLE_DEVICES="$g" --env NVIDIA_DRIVER_CAPABILITIES=all --env P110_GPU="$g" --env P110_SLOT="$k" --env CODE=/code --env KOSMO=/geniesim_assets/background/kosmo_appliances --env OUT=/out \
        --mount "type=bind,src=$SIM/genie_sim_assets,dst=/geniesim_assets,options=rbind:rw" \
        --mount "type=bind,src=$SIM/genie_sim,dst=/workspace,options=rbind:rw" \
        --mount "type=bind,src=$SIM/runs/$RUN_ID/code,dst=/code,options=rbind:ro" \
        --mount "type=bind,src=$SIM/out/$RUN_ID,dst=/out,options=rbind:rw" \
        --mount "type=bind,src=$SIM/cache/kit,dst=/isaac-sim/kit/cache,options=rbind:rw" \
        --mount "type=bind,src=$SIM/cache/ov,dst=/home/isaac-sim/.cache/ov,options=rbind:rw" \
        --mount "type=bind,src=$SIM/cache/nv,dst=/home/isaac-sim/.nv,options=rbind:rw" \
        --cwd /tmp "$ROOTFS" "sim_${RUN_ID}" /usr/local/bin/geniesim-entrypoint bash -lc "$*"
      rc=$?
      exit $rc
    fi
    exec 9>&-
   done
  done
  sleep 20
done
