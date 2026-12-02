#!/usr/bin/env bash
# 三轨测评的一键启动（docs/three_track_eval.md）。在跑仿真的机器上（mm-dev4 / mm-dev4b，BMK_SITE 配好）运行：
#   bash tools/tracks/run_track.sh A <模型> [重复次数=3] [任务正则] [截止小时=4]   A 技能轨（主榜）：3 任务 × 5 布局 × 3 次
#   bash tools/tracks/run_track.sh B <模型> [重复次数=2] [任务正则] [截止小时=8]   B 原子控制轨：原子任务 × 2 布局 × 2 次，开局在操作位
#   bash tools/tracks/run_track.sh C <模型> [题库=out/tracks/qa_bank_v1]           C 离线推理题（不跑仿真，见 bmk/offline_qa/）
#   bash tools/tracks/run_track.sh ref [K01|K02]                                     A 轨技能参考解（参数给真值，验证技能本身）
#   bash tools/tracks/run_track.sh sens [K01|K02] <噪声> [布局，如 034]               准入检查 2 敏感性：参考解 + 真值参数加噪声
#        <噪声> 如 reach.point=0.03（抓取点 / 把手点往随机方向偏 3 cm）、pull_arc.direction=flip（开门方向反过来）
# 准入检查（docs/three_track_eval.md 1.5）：1 上限 = ref（5 个布局全成功）；2 敏感性 = sens 0.01 / 0.03 / 0.05 / flip（成功率随噪声
#   明显下降，偏 5 cm 必须失败）；3 区分度 = A <模型> 3 'open_microwave_l[0-4]$'，两三个模型（成功率不全 0、不全 100、模型间有差距）
# <模型>：gemini（Gemini 4 Argon，经本机 19800 Vertex 代理）| opus（Opus 5.5，经本机桥）| 直接写 configs/agent2act/ 下的配置名
# 环境变量：A_MANIFEST（A 轨换清单）、EP_WALL_MAX_MIN（A 轨每回合墙钟上限，缺省 40 分钟）、HOST_MAX_EPISODES（每台机器同时回合数，缺省 12）、SKILL_GT（A 轨诊断层 D2 真值替换，如 open_articulated.direction）、MAX_PARALLEL（缺省 5）、GPUS、PIN_GPU（缺省 1）
# 每次重复是单独一个 run（run id 前缀 track<轨>_<模型>_r<k>），按 GPU 槽排队；汇总：
#   python3 tools/tracks/track_summary.py $SIM_ROOT/out/<run id>... --md summary.md [--atomic configs/tracks/btrack_g2m.json]
set -euo pipefail
cd "$(dirname "$0")/../.."
TRACK=${1:?A / B / C / ref / sens}; MODEL=${2:-gemini}
model_cfg() {   # <模型> <A|B>
  local m=$1 t=$2 base
  case $m in
    gemini) base=g2crsb90d_gemini4argon ;;
    opus) base=g2crsb90d_opus55 ;;
    *.json) echo "$m"; return ;;
    *) echo "未知模型 $m" >&2; exit 2 ;;
  esac
  if [ "$t" = A ]; then echo "${base}_skill.json"; else echo "${base}.json"; fi
}
G2M_A=${A_MANIFEST:-configs/kosmo_g2m/open_microwave.json,configs/kosmo_g2m/move_orange.json}   # A_MANIFEST：别的清单（如 bmkgen 评测包装好后的 configs/bmkgen/<项目>/manifest.json，逗号分隔）
export PIN_GPU=${PIN_GPU:-1} GPUS=${GPUS:-"0 1 2 3"} MAX_PARALLEL=${MAX_PARALLEL:-5}
case $TRACK in
  A)
    REPS=${3:-3}; FILTER=${4:-'(open_microwave|move_orange)_l[0-4]$'}; H=${5:-4}   # 用 A_MANIFEST 时任务正则一般给 .
    # 提速（12-02）：每回合墙钟上限 40 分钟（到点判定、正常结束，按失败计），整台机器同时最多 HOST_MAX_EPISODES（12）个回合
    export EP_WALL_MAX_MIN=${EP_WALL_MAX_MIN:-40} HOST_MAX_EPISODES=${HOST_MAX_EPISODES:-12}
    CFG=$(model_cfg "$MODEL" A)
    for k in $(seq 1 "$REPS"); do
      TRACK=A POLICY=a2a A2A_CONFIG=$CFG MANIFEST=$G2M_A RUN_PREFIX=trackA_${MODEL%.json}_r$k${SKILL_GT:+_gt} \
        bash tools/bmk.sh run "$(date -d "+$H hours" '+%Y-%m-%d %H:%M')" "$FILTER"
      sleep 20
    done ;;
  B)
    REPS=${3:-2}; FILTER=${4:-.}; H=${5:-8}
    CFG=$(model_cfg "$MODEL" B)
    python3 tools/tracks/make_btrack.py >/dev/null
    for k in $(seq 1 "$REPS"); do
      TRACK=B SWEEP_START_ALPHA=0 POLICY=a2a A2A_CONFIG=$CFG MANIFEST=configs/tracks/btrack_g2m.json \
        RUN_PREFIX=trackB_${MODEL%.json}_r$k bash tools/bmk.sh run "$(date -d "+$H hours" '+%Y-%m-%d %H:%M')" "$FILTER"
      sleep 20
    done ;;
  C)
    BANK=${3:-out/tracks/qa_bank_v1}
    python3 -m bmk.offline_qa.run --bank "$BANK" --model "$MODEL" --out "out/tracks/qa_runs" ;;
  ref)
    case ${2:-K01} in
      K01) TRACK=A POLICY=a2a A2A_CONFIG=g2crsb90d_skill_ref_k01.json MANIFEST=configs/kosmo_g2m/open_microwave.json \
             RUN_PREFIX=skillref_k01 bash tools/bmk.sh run "$(date -d '+3 hours' '+%Y-%m-%d %H:%M')" 'open_microwave_l[0-4]$' ;;
      K02) TRACK=A POLICY=a2a A2A_CONFIG=g2crsb90d_skill_ref_k02.json MANIFEST=configs/kosmo_g2m/move_orange.json \
             RUN_PREFIX=skillref_k02 bash tools/bmk.sh run "$(date -d '+3 hours' '+%Y-%m-%d %H:%M')" 'move_orange_l[0-4]$' ;;
    esac ;;
  sens)
    K=${2:?K01 / K02}; NOISE=${3:?噪声，如 reach.point=0.03}; LAYOUTS=${4:-0-4}   # 只跑参考解通过的布局，如 "034"
    case $K in
      K01) CFGF=g2crsb90d_skill_ref_k01.json; MAN=configs/kosmo_g2m/open_microwave.json; FILT="open_microwave_l[$LAYOUTS]\$" ;;
      K02) CFGF=g2crsb90d_skill_ref_k02.json; MAN=configs/kosmo_g2m/move_orange.json; FILT="move_orange_l[$LAYOUTS]\$" ;;
      *) echo "sens 只支持 K01 / K02"; exit 2 ;;
    esac
    TAG=$(echo "$NOISE" | tr -c 'A-Za-z0-9' '_' | sed 's/_*$//')
    TRACK=A SKILL_GT_NOISE=$NOISE POLICY=a2a A2A_CONFIG=$CFGF MANIFEST=$MAN RUN_PREFIX=sens_${K}_$TAG \
      bash tools/bmk.sh run "$(date -d '+3 hours' '+%Y-%m-%d %H:%M')" "$FILT" ;;
  *) echo "轨：A / B / C / ref / sens"; exit 2 ;;
esac
