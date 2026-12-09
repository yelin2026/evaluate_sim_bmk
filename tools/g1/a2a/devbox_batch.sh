#!/usr/bin/env bash
# 已并进统一流程（12-09）：G1 和 G2 一样用 tools/bmk.sh run / join / report（批跑调度在 tools/kosmo/p110_a2a_batch.sh，
# G1 回合在 tools/g1/a2a/batch_episode.sh）。这个脚本只剩薄封装，把老用法换成 bmk.sh run：
#   devbox_batch.sh <不用了的 run 目录> "<任务>:<布局>:<名字> ..."      env: MANIFEST、A2A_CFG、GPUS、DEADLINE、BMK_SITE
# 新用法（推荐）：BMK_SITE=mm-dev4 MANIFEST=<G1 清单> bash tools/bmk.sh run "<截止>" "<任务过滤正则>"，见 tools/g1/a2a/README.md
set -uo pipefail
EPS=${2:?"<任务>:<布局>:<名字> ..."}
CODE=$(cd "$(dirname "$0")/../../.." && pwd)
MAN=${MANIFEST:-configs/kosmo_g1/a2a_manifest.json}
F=$(python3 - "$CODE" "$MAN" "$EPS" <<'PY'
import json, os, re, sys
code, mans, eps = sys.argv[1:4]
man = [m for f in mans.split(",") for m in json.load(open(os.path.join(code, f)))]
want = [e.split(":")[:2] for e in eps.split()]
hit = [m["task"] for m in man for t, lv in want
       if (m["task"] == t or m.get("kosmo_task") == t or m.get("task_id") == t) and (m.get("layout") or "").upper() == lv.upper()]
print("^(" + "|".join(re.escape(t) for t in hit) + ")$" if hit else "^$")
PY
)
echo "[g1] devbox_batch.sh 已并进统一流程：ROBOT=g1 MANIFEST=$MAN bash tools/bmk.sh run <截止> '$F'"
ROBOT=g1 MANIFEST=$MAN A2A_CONFIG=${A2A_CFG:-g1_dex1_gemini_argon.json} BMK_SITE=${BMK_SITE:-mm-dev4} \
  exec bash "$CODE/tools/bmk.sh" run "${DEADLINE:-$(date -d '+12 hours' '+%Y-%m-%d %H:%M')}" "$F"
