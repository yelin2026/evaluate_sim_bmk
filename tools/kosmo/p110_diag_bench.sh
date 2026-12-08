#!/usr/bin/env bash
# 12-08 起 A 轨模型批次跑完会自动接着跑诊断跟进（隔离 + D2 + D3，tools/kosmo/diag_followup.sh），一般不用再手动跑这个脚本；
# 这里留作手动补跑 / motion 模式（O1–O5）用。
# 诊断层 D2（真值替换）/ D3（难度扫描）在 kosmo 移动版 G2 上成批跑：每组起一批（tools/kosmo/p110_a2a_launch.sh），
# 组名写进 run_config.json（oracle / sweep_start_alpha）。跑完在 P110 上 bash tools/kosmo/diag_d2d3_build.sh <报告数据目录> <批次目录>...
# 出 diag_d2d3.json，再 make_reports.sh，五层报告 7.7 节就是实测。
#   在 Mac 上：WS_HOST=<工作站> bash p110_diag_bench.sh "<截止>" "<任务过滤正则>" <组>...
#   在仿真机本机上：BMK_SITE=<机器> bash tools/bmk.sh diag "<截止>" "<过滤>" <组>...（各组同时起，按 GPU 槽排队）
# 组：
#   base           对照：不开开关（Agent2Act + A2A_CONFIG 的规划模型）
#   O1 / O3 / O4   真值目标 / 接触位姿（提示版）/ 子目标序列：tools/kosmo/a2a_oracle_serve.py 把提示接到指令后
#   O2             真值站位：开局底座直接放到参考操作位（specs/diagnosis/reference/kosmo_g2m.json 的 stance）
#   O1+O2 等       组合：用 + 连接
#   O5             特权控制器：读真值的参考解（tools/kosmo/g2m/ref_*.py），不调模型；同时是可行性基线
#   sweep:<alpha>  D3 开局距离：开局在站位（0）和原始开局（1）之间插值；sweep_ref:<alpha> 用参考解跑同一轴
# 例：bash p110_diag_bench.sh "2026-11-29 09:00" "open_microwave_l[01]" base O2 O5 sweep_ref:0 sweep_ref:0.5 sweep_ref:1
set -euo pipefail
DEADLINE=${1:?截止}; FILTER=${2:?任务过滤}; shift 2
HERE="$(cd "$(dirname "$0")" && pwd)"
export MANIFEST=${MANIFEST:-configs/kosmo_g2m/open_microwave.json,configs/kosmo_g2m/move_orange.json,configs/kosmo_g2m/cart_drinks.json}
export A2A_CONFIG=${A2A_CONFIG:-g2crsb90d_gemini4argon.json}
LAUNCH=${LAUNCH:-$HERE/p110_a2a_launch.sh}
for g in "$@"; do
  unset ORACLE SWEEP_START_ALPHA POLICY REF_SERVER
  case "$g" in
    base) ;;
    O5) export POLICY=ref REF_SERVER=auto ;;
    sweep:*) export SWEEP_START_ALPHA=${g#sweep:} ;;
    sweep_ref:*) export SWEEP_START_ALPHA=${g#sweep_ref:} POLICY=ref REF_SERVER=auto ;;
    O[1-4]*) export ORACLE=${g//+/,} ;;
    *) echo "未知组 $g" >&2; exit 2 ;;
  esac
  tag=$(echo "$g" | tr ':+.' '_pp')
  CODE_ONLY=${CODE_ONLY:-1} RUN_PREFIX=diag_${tag} MAX_PARALLEL=${MAX_PARALLEL:-4} bash $LAUNCH "$DEADLINE" "$FILTER" | head -1     # LAUNCH 可带子命令（bmk.sh diag 用 "tools/bmk.sh run"），不加引号
  sleep 2
done
