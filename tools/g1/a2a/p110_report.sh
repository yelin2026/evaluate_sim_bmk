#!/usr/bin/env bash
# FROM THE MAC: five-layer report + pipeline report for a G1 Agent2Act run on P110 (tools/g1/a2a/p110_launch.sh).
#   bash tools/g1/a2a/p110_report.sh <run_id> [more run ids ...]
# On P110: tools/kosmo/a2a_report_data.py (in a rootfs container, python3.12) with MANIFEST=configs/kosmo_g1/a2a_manifest.json,
# A2A_ROBOT=g1 -> /mnt/data/yelin/sim/report/<run_id>/; clips (tools/g1/a2a/g1_clips.py: one clip per layout from the
# third-person mp4) and make_reports.sh -> report/{five_layer,pipeline}/index.html. Then the report directory (html + clips,
# not the full videos) is copied to the workstation repo out/g1_a2a/report/<run_id>/.
set -euo pipefail
RUN=$1; RUNS=("$@")
P=${P110_HOST:-P110}; WS=${WS_HOST:-gpu}
SIM=/mnt/data/yelin/sim
CODE=$SIM/runs/$RUN/code
REP=$SIM/report/$RUN
RR=""; for r in "${RUNS[@]}"; do RR="$RR /runs/$r"; done
# model of the run (run_config.json planner / a2a_config) -> report text (meta_static.py: A2A_MODEL, A2A_CFG)
read -r A2A_CFG A2A_MODEL < <(ssh "$P" "/usr/bin/python3.11 -c \"import json;r=json.load(open('$SIM/out/$RUN/run_config.json'));c=r.get('a2a_config','g1_dex1_opus55.json');p=r.get('planner') or json.load(open('$CODE/configs/agent2act/'+c))['planner'];print(c, p['model'])\"")
echo "run $RUN: $A2A_CFG, model $A2A_MODEL"
ssh "$P" "set -e; mkdir -p $REP/clips; chown -R 1234:1234 $REP
ctr -n default run --rm --rootfs --env MANIFEST=configs/kosmo_g1/a2a_manifest.json --env A2A_ROBOT=g1 --env A2A_MODEL=$A2A_MODEL --env A2A_CFG=$A2A_CFG \
  --mount type=bind,src=$CODE,dst=/code,options=rbind:ro --mount type=bind,src=$SIM/out,dst=/runs,options=rbind:ro \
  --mount type=bind,src=$SIM/report,dst=/report,options=rbind:rw /mnt/data/yelin/geniesim4/rootfs g1rep_\$(date +%s) \
  /usr/bin/python3.12 /code/tools/kosmo/a2a_report_data.py /report/$RUN $RR < /dev/null | tail -c 1500
ctr -n default run --rm --rootfs \
  --mount type=bind,src=$CODE,dst=/code,options=rbind:ro --mount type=bind,src=$SIM/out,dst=/runs,options=rbind:ro \
  --mount type=bind,src=$SIM/report,dst=/report,options=rbind:rw /mnt/data/yelin/geniesim4/rootfs g1clip_\$(date +%s) \
  /usr/bin/python3.12 /code/tools/g1/a2a/g1_clips.py /report/$RUN < /dev/null | tail -20
A2A_ROBOT=g1 A2A_MODEL=$A2A_MODEL A2A_CFG=$A2A_CFG PATH=/usr/bin:\$PATH bash $CODE/tools/kosmo/a2a_report/make_reports.sh $REP $REP/report"
ssh "$P" "tar -C $REP -cf - report" | ssh "$WS" "mkdir -p /home/yelin/codes/maxinsights_sim_self/out/g1_a2a/report/$RUN && tar -C /home/yelin/codes/maxinsights_sim_self/out/g1_a2a/report/$RUN -xf -"
echo "report: $WS:/home/yelin/codes/maxinsights_sim_self/out/g1_a2a/report/$RUN/report/{five_layer,pipeline}/index.html"
