#!/usr/bin/env bash
# usage: ab_round.sh <tag> "<gpus>" <A env…> -- <B env…>   (run on a devbox; arms launched interleaved)
set -uo pipefail
S=/mnt/training/robot_learning/users/yelin/sim; C=$S/codes/mss_speed; D=$S/bmk/speed_src; L=$S/bmk/speed_logs
TAG=$1; GPUS=$2; shift 2
AENV=(); while [ $# -gt 0 ] && [ "$1" != -- ]; do AENV+=("$1"); shift; done; shift
BENV=("$@")
mkdir -p $L
E=$(ls -d $D/*/ | tr '\n' ',')
for p in 19861 19862; do
  (exec 3<>/dev/tcp/127.0.0.1/$p) 2>/dev/null && { curl -s -X POST http://127.0.0.1:$p/reset >/dev/null; continue; }
  nohup python3 $C/tools/speed/llm_replay_proxy.py --port $p --episodes "$E" --log $L/replay_$p.jsonl > $L/replay_$p.log 2>&1 &
done
sleep 8
MAN=configs/bmkgen/nine_fine_g2m__fine_stack/manifest.json,configs/bmkgen/nine_slot_g2m__plc_shelf_slot/manifest.json,configs/bmkgen/nine_art_drw_g2m/manifest.json,configs/bmkgen/nine_frc2_g2m__frc_drive_screw/manifest.json
TASKS="bmkgen_nine_fine_g2m_fine_stack_l3 bmkgen_nine_slot_g2m_plc_shelf_slot_l4 bmkgen_nine_art_drw_g2m_open_articulated__nightstand__j_link_0_l4 bmkgen_nine_frc2_g2m_frc_drive_screw_l3"
TS=$(date +%m%d_%H%M%S)
cd $C
env BMK_SITE=mm-dev4 SITE_NAME=$(hostname -s) MANIFEST=$MAN AB_GPUS="$GPUS" AB_EP_MIN=${AB_EP_MIN:-40} AB_STAGGER_S=20 \
  A2A_CONFIG=speedab_replay_19861.json AB_PORT_BASE=19700 AB_DOMAIN_BASE=150 "${AENV[@]}" \
  bash tools/speed/ab_run.sh speedab_${TAG}_A_$TS $TASKS > $L/${TAG}_A.log 2>&1 &
sleep 10
env BMK_SITE=mm-dev4 SITE_NAME=$(hostname -s) MANIFEST=$MAN AB_GPUS="$GPUS" AB_EP_MIN=${AB_EP_MIN:-40} AB_STAGGER_S=20 \
  A2A_CONFIG=speedab_replay_19862.json AB_PORT_BASE=19710 AB_DOMAIN_BASE=160 "${BENV[@]}" \
  bash tools/speed/ab_run.sh speedab_${TAG}_B_$TS $TASKS > $L/${TAG}_B.log 2>&1 &
echo "speedab_${TAG}_A_$TS speedab_${TAG}_B_$TS"
wait
