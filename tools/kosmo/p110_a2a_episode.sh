#!/usr/bin/env bash
# 在 P110 的 geniesim4 容器里跑（由 tools/kosmo/p110_a2a_batch.sh 用 ctr 启动）：Opus 5.5 + genie_sim 自带 Agent2Act 跑一个 G2 kosmo 回合。
#   p110_a2a_episode.sh <genie_sim 任务> <判定卡（相对 $CODE）> <绑定 JSON 文件> <Agent2Act 端口> <夹爪 maxForce> <截止时间 epoch> [StepOut 放大倍数] [Agent2Act 配置名] [恢复点 snapshots.jsonl@秒]
# 回合长度由判定卡决定（BMK_CARD_END：成功 / 致命违规 / t_max 到才结束，Genie Sim 各段 StepOut 不再提前截断）；
# 渲染按 kosmo 渲染优化报告的持续出帧档（BMK_RENDER_PROFILE=rt2，见 bmk/render_profiles.py）；
# 判定的控制频率和对齐频率一致（BMK_CONTROL_HZ，缺省等于 BMK_SIM_PACED_HZ）：移动版 G2 物理 120 Hz，钩子默认推成 60 Hz，
# 判定卡 t_max 90 s 会被当成 5400 步 = 实际 180 s（2026-11-25 开微波炉那轮）；
# 每个控制步正好走 1/30 仿真秒（BMK_SIM_PACED_HZ，见 bmk/adapters/geniesim_launch.py；设成 0 或空串关掉）；
# 截止前 10 分钟 BMK_WALL_DEADLINE 让 StepOut 判超时、回合正常结束（录像和判定记录才写得出来），timeout 只是兜底。
# 规划器请求发到宿主机 127.0.0.1:18996 的本机桥（tools/claude_messages_bridge.py，容器与宿主机共用网络）。
# 输出 $OUT/<任务>/：hook/（判定钩子：result.json、states.jsonl、frames.json…）、video/（三路录像）、
#   geniesim/（genie_sim 自带检查）、agent2act.jsonl + agent2act.trace/（Agent2Act 决策记录）、server.log、sim.log、sim_rc、ik_events.jsonl
set -uo pipefail
TASK=$1; SPEC=$2; BIND_FILE=$3; PORT=$4; GF=$5; DEADLINE=$6; SCALE=${7:-1}; A2A_CFG=${8:-g2_opus55.json}; RESTORE=${9:-}
export PATH=$HOME/.local/bin:$PATH
# 宿主机模式：包装脚本设好 LD_LIBRARY_PATH 之后再补镜像里靠绝对路径找的库目录（站点 HOST_LD_EXTRA；不补 ffmpeg 起不来，录像全空）
[ -n "${BMK_LD_EXTRA:-}" ] && export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$BMK_LD_EXTRA"
# 回合目录名可以带后缀 <genie_sim 任务>__ISO_<检查点>_r<k>（子任务隔离模式，tools/kosmo/diag_followup.py）：同一个任务的
# 几个隔离回合各有各的目录；仿真、清单查找都用后缀前的 genie_sim 任务名
EPTAG=$TASK; TASK=${TASK%%__ISO_*}; TASK=${TASK%%__ROB_*}; TASK=${TASK%%__LANG_*}   # __ROB_<维度>_r<k>：扰动集 / 难例集回合（tools/kosmo/robust_followup.py）
W=$OUT/$EPTAG
mkdir -p "$W"
date +%s > "$W/start_epoch"
[ -n "$RESTORE" ] && echo "$RESTORE" > "$W/restore_from"     # 额度用完中断后从存档续跑（看门狗 tools/kosmo/p110_a2a_watchdog.py）
# 开局位姿要在起参考解之前算好：参考解按 BMK_OBJ_SHIFT 改它记的购物车原位
# O2 真值站位 / D3 开局距离扫描：回合开始时把底座放到站位，或放到原始开局与站位之间（SWEEP_START_ALPHA，1 = 原始开局）；
# 参考配置有 carry 的（K03 购物车）物体同步平移（BMK_OBJ_SHIFT）
START=$(ORACLE="${ORACLE:-}" ALPHA="${SWEEP_START_ALPHA:-}" python3 - "$CODE" "$TASK" "${MANIFEST:-}" <<'PY'
import json, math, os, sys
code, task, mans = sys.argv[1], sys.argv[2], sys.argv[3]
man = {m["task"]: m for f in mans.split(",") if f for m in json.load(open(os.path.join(code, f)))}
m = man.get(task)
ref = json.load(open(f"{code}/specs/diagnosis/reference/kosmo_g2m.json"))
o2, a = "O2" in os.environ["ORACLE"].split(","), os.environ["ALPHA"]
def get(path):
    v = m
    for k in (path or "").split("."):
        v = v.get(k) if isinstance(v, dict) else None
    return v
cfg = ref.get((m or {}).get("kosmo_task") or "", {})
# 站位：kosmo 任务按 kosmo_g2m.json；其它任务（generative-sim-bmk）用清单条目自带的 "stance"（[x, y, yaw_deg]，
# 链式跑完的诊断跟进批次由 tools/kosmo/diag_followup.py 写进跟进清单：bindings.geo.goal_stance 或链式成功回合的实测站位）
if m and (o2 or a) and (cfg or isinstance(m.get("stance"), list)):
    st = get(cfg.get("stance")) if cfg else m["stance"]
    if st:
        r = m["robot"]
        al = 0.0 if o2 else float(a)
        sy = get(cfg["stance_yaw"]) if cfg.get("stance_yaw") else st[2]
        yaw0, yaw1 = math.radians(sy), math.radians(r[2])
        dyaw = math.atan2(math.sin(yaw1 - yaw0), math.cos(yaw1 - yaw0))
        print(f"{st[0] + al * (r[0] - st[0]):.4f},{st[1] + al * (r[1] - st[1]):.4f},{math.degrees(yaw0 + al * dyaw):.2f}")
        c = cfg.get("carry")        # 跟着挪的物体（K03 购物车）：目标 = to + al·(from − to)，平移 = 目标 − 原位
        if c:
            f0, f1 = get(c["from"]), get(c["to"])
            print(f"{c['obj']}:{(1 - al) * (f1[0] - f0[0]):.4f},{(1 - al) * (f1[1] - f0[1]):.4f}")
PY
)
SHIFT=$(echo "$START" | sed -n 2p); START=$(echo "$START" | sed -n 1p)
if [ -n "$START" ]; then export BMK_ROBOT_START="$START"; echo "$START" > "$W/robot_start"; fi
if [ -n "$SHIFT" ]; then export BMK_OBJ_SHIFT="$SHIFT"; echo "$SHIFT" > "$W/obj_shift"; fi
[ -n "${ORACLE:-}" ] && echo "$ORACLE" > "$W/oracle"
cpath() { case "$1" in /*) echo "$1" ;; *) echo "$CODE/$1" ;; esac; }   # manifest 里的路径：相对代码根目录，或绝对路径
mabs() { local f o=; for f in ${1//,/ }; do o="$o${o:+,}$(cpath "$f")"; done; echo "$o"; }   # 逗号分隔的清单 → 绝对路径
# 资产契约：条目给了 contract（generative-sim-bmk 生成的任务都给）就用它，判定器靠它找到物体；没给用缺省（kosmo 任务）
CONTRACT=$(python3 - "$CODE" "$TASK" "${MANIFEST:-}" <<'PY'
import json, os, sys
code, task, mans = sys.argv[1:4]
m = next((m for f in mans.split(",") if f for m in json.load(open(os.path.join(code, f))) if m["task"] == task), {})
print(os.path.join(code, m["contract"]) if m.get("contract") else "")
PY
)
# 条目自带的钩子环境变量（能力冒烟 BMK：BMK_SELFTEST 自检瞬移、BMK_PERTURB 扰动、BMK_INIT 开局状态等，见 tools/smoke/defs.py）
ENTRY_ENV=$(python3 - "$CODE" "$TASK" "${MANIFEST:-}" <<'PY'
import json, os, shlex, sys
code, task, mans = sys.argv[1:4]
m = next((m for f in mans.split(",") if f for m in json.load(open(os.path.join(code, f))) if m["task"] == task), {})
for k, v in (m.get("env") or {}).items():
    print(f"export {k}={shlex.quote(v if isinstance(v, str) else json.dumps(v, ensure_ascii=False))}")
PY
)
if [ -n "$ENTRY_ENV" ]; then eval "$ENTRY_ENV"; echo "$ENTRY_ENV" > "$W/entry_env"; fi
[ -n "${SWEEP_START_ALPHA:-}" ] && echo "$SWEEP_START_ALPHA" > "$W/sweep_start_alpha"
if [ "${POLICY:-a2a}" = ref ]; then     # 可行性检查：读真值的参考解代替被测模型（tools/kosmo/ref_server.py）
  export BMK_TARGET_FILE="$W/targets.json"
  MF=$(echo "${MANIFEST:-configs/kosmo_g2/manifest.json}" | tr , '\n' | while read -r f; do p=$(cpath "$f"); grep -q "\"$TASK\"" "$p" && echo "$p"; done | head -1)
  RS=${REF_SERVER:-tools/kosmo/ref_server.py}
  if [ "$RS" = auto ]; then    # D2 的 O5：按任务从 specs/diagnosis/reference/kosmo_g2m.json 取参考解（三个任务混在一批时用）
    RS=$(python3 -c "import json,sys;m=[x for x in json.load(open(sys.argv[2])) if x['task']==sys.argv[3]][0];print(json.load(open(sys.argv[1])).get(m.get('kosmo_task') or '', {}).get('ref_server', ''))" \
         "$CODE/specs/diagnosis/reference/kosmo_g2m.json" "$MF" "$TASK")
    [ -n "$RS" ] || { echo "$TASK 没有参考解（只有 kosmo 任务有；generative-sim-bmk 的参考解在它自己的 accept / s8 里跑，结果在评测包的 manifest 里）" > "$W/preflight_failed"; exit 5; }
  fi
  nohup python3 "$CODE/$RS" --manifest-task "$TASK" --manifest "$MF" \
    --port "$PORT" --targets-file "$W/targets.json" --log "$W/ref_log.jsonl" ${REF_ARGS:-} > "$W/server.log" 2>&1 &
else
  # A2A_DIR：换一份 Agent2Act 源码（验证还没装进 genie_sim 的分支时用）；缺省用 genie_sim 自带的
  cd "${A2A_DIR:-${WORKSPACE:-/workspace}/source/agent2act}"
  SERVE=scripts/serve_llm.py
  # 结构化作答（计数 / 追问 clarify / 拒绝 refuse / 完成声明 task_done / 记忆类的键，见 bmk/answers.py）：
  # 钩子和 Agent2Act 用同一个答案文件。钩子回合开始时在它旁边写 answer_schema.json，Agent2Act 读它告诉模型能交哪些键，
  # 模型在决策 JSON 里加 "answers" 字段提交（Agent2Act 的 application/answers.py）
  export BMK_ANSWER_FILE="$W/answers.jsonl" AGENT2ACT_ANSWER_FILE="$W/answers.jsonl"
  # 诊断层 D2：O1 / O2 / O3 / O4 把真值提示接到指令后（O2 另外开局就把底座放到站位，见下）（tools/kosmo/a2a_oracle_serve.py）；O1 要钩子写真值文件
  if echo ",${ORACLE:-}," | grep -qE ",(O1|O2|O3|O4),"; then
    SERVE="$CODE/tools/kosmo/a2a_oracle_serve.py"
    export ORACLE_TASK="$TASK" ORACLE_MANIFEST="$(mabs "${MANIFEST:-}")" ORACLE_LOG="$W/oracle_hints.jsonl"
    echo ",$ORACLE," | grep -q ",O1," && export BMK_TARGET_FILE="$W/targets.json"
  fi
  # 三轨测评（docs/three_track_eval.md）。TRACK=A 技能轨（主榜）：Agent2Act + 技能（tools/skills/a2a_skill_serve.py，
  # 技能库 skills/library.py；导航 navigate_to 同 tools/nav/a2a_nav_serve.py）。模型只能调技能，不能直接给末端位姿。
  # SKILL_GT=<技能.参数,…> 是 A 轨的诊断层 D2（skills/oracle.py）。TRACK=B（原子控制轨）就是现有 motion 模式，开局在操作位
  # （SWEEP_START_ALPHA=0，由 tools/tracks/run_track.sh B 设），这里不用分支
  if [ "${TRACK:-}" = A ]; then
    [ "$SERVE" = scripts/serve_llm.py ] || { echo "TRACK=A 不能和 ORACLE=$ORACLE 同时用（A 轨的真值替换用 SKILL_GT）" > "$W/preflight_failed"; exit 6; }
    SERVE="$CODE/tools/skills/a2a_skill_serve.py"
    # 技能代码在子模块 g2_agent（tools/skills 等是指过去的链接）；真值替换 / 真值检查由评测插件 skill_eval 提供
    export SKILL_EVAL_PLUGIN=skill_eval EVAL_PP="$CODE"
    export BMK_TARGET_FILE="$W/targets.json" SKILL_LOG="$W/skill_log.jsonl" SKILL_TASK="$TASK" SKILL_HOOK_DIR="$W/hook" \
      SKILL_MANIFEST="$(mabs "${MANIFEST:-}")" SKILL_GT="${SKILL_GT:-}" SKILL_MAX_CALLS=${SKILL_MAX_CALLS:-20} SKILL_GT_NOISE="${SKILL_GT_NOISE:-}"
    # 导航地图 / 地名表按场景选（bmkgen 超市 BMK = genie sandbox store；其余 = kosmo 茶水间）
    # 12-03：原来只按任务名认（*mk_store*），bmkgen 别的超市项目（mk_a2_* 等）全落到茶水间地图，起点在障碍里 → no_path。
    # 改按清单里这个任务的 scene_usd 实际引用的背景判断（超市及其加工作台 / 门槛的变体都在 background/sandbox/store/ 下；
    # 加的工作台是 /World/Objects 下的物体，导航按真值动态障碍避开）
    NAV_SCENE=kosmo_teahouse
    case "$TASK" in
      *mk_store*|*sandbox_store*) NAV_SCENE=sandbox_store ;;
      bmkgen_*)
        # 清单里这个任务的一行：scene_usd、指令里有没有“goal point”、目标站位（bindings.geo.goal_stance）
        _ML=$(python3 "$CODE/tools/kosmo/bmkgen_task_info.py" "${MANIFEST:-}" "$TASK" "$CODE")
        _SU=${_ML%% *}; _GP=${_ML##* }
        for _A in "${ASSETS_DIR:-}" /geniesim_assets; do
          [ -n "$_A" ] && [ -n "$_SU" ] && [ -f "$_A/$_SU" ] || continue
          if grep -qs "background/sandbox/store/" "$_A/$_SU"; then
            NAV_SCENE=sandbox_store
            # 加了工作台的变体（return_juice_tbl，门槛 _thr 叠在它上面）：地名表多 work_table、站位避开工作台
            grep -qsE "background/sandbox/store/return_juice_(tbl|thr)/" "$_A/$_SU" && export NAV_PLACES=${NAV_PLACES:-$CODE/configs/nav/places/sandbox_store_tbl.json}
          fi
          break
        done
        # 指令说“走到地图上给出的目标点”：把这个点交给导航技能（navigation.goal_point，navigate_to "goal_point"）
        [ -n "$_GP" ] && [ "$_GP" != - ] && export NAV_GOAL_POINT=$_GP
        # bmkgen 卡的 t_max 按脚本参考解定，A 轨技能太紧（bmk/tmax.py）：缺省放宽 3 倍；BMK_T_MAX_SCALE=1 恢复原卡
        export BMK_T_MAX_SCALE=${BMK_T_MAX_SCALE:-3} ;;
    esac
    echo "$NAV_SCENE ${NAV_PLACES:-} ${NAV_GOAL_POINT:-} tmax_scale=${BMK_T_MAX_SCALE:-1}" > "$W/nav_scene"
    export NAV_MAP=${NAV_MAP:-$CODE/configs/nav/maps/$NAV_SCENE} NAV_PLACES=${NAV_PLACES:-$CODE/configs/nav/places/$NAV_SCENE.json} \
      NAV_LOG="$W/nav_log.jsonl" NAV_TUCK=${NAV_TUCK:-1} NAV_PARAMS=${NAV_PARAMS:-'{"allow_squeeze": true, "pace_s": 0.8}'}
    # 导航 / 技能期间仿真不取图、不等落稳（bmk/adapters/geniesim_nav_fast.py）；规划器宣布完成 / 放弃后再等 5 仿真秒判定（同 a2a_nav_episode.sh）
    if [ "${NAV_FAST:-1}" = 1 ]; then export NAV_FAST_FILE="$W/nav_active" BMK_NAV_FAST_FILE="$W/nav_active"; rm -f "$W/nav_active"; fi
    # 技能序列执行期间仿真不取图（照常等稳；技能服务端 SKILL_FAST_FILE 在序列开始时建、结束时删并补一块刷新观测）。
    # cuRobo 开着时（SKILL_CUROBO=1）每次 reach 规划要读这一帧头部深度，不开
    if [ "${SKILL_FAST:-1}" = 1 ] && [ "${SKILL_CUROBO:-0}" != 1 ]; then
      export SKILL_FAST_FILE="$W/skill_active" BMK_IMAGE_SKIP_FILE="$W/skill_active"; rm -f "$W/skill_active"
    fi
    if [ "${POLICY_DONE:-1}" = 1 ]; then
      export POLICY_DONE_FILE="$W/policy_done" BMK_POLICY_DONE_FILE="$W/policy_done" BMK_POLICY_DONE_GRACE_S=${POLICY_DONE_GRACE:-5}
      rm -f "$W/policy_done"
    fi
    REF_TAG=
    case "$A2A_CFG" in *_skill_ref_*) export SKILL_ALLOW_GT_ARGS=1; REF_TAG=ref ;; esac    # 参考解脚本：参数 {"gt": true} 取真值
    # 轨道标签：A <真值替换> [ref] [noise=…]（tools/tracks/track_summary.py 按它分组；准入检查的上限 / 敏感性）
    # cuRobo 避障进入段（skills/curobo_planner.py，障碍只来自头部深度）：SKILL_CUROBO=1 打开。torch 和 warp 各 dlopen 一份 libcuda
    # （镜像 rootfs 一份、/usr/lib 一份）→ warp CUDA error 304，预载系统那份；技能服务用本回合的卡
    CU_TAG=
    if [ "${SKILL_CUROBO:-0}" = 1 ]; then
      export SKILL_CUROBO=1; CU_TAG=curobo
      # SKILL_CUROBO_DUMP=1：每次 reach 的 cuRobo 输入存到回合目录 curobo_dump/（离线回放 tools/skills/curobo_replay.py）
      if [ "${SKILL_CUROBO_DUMP:-0}" = 1 ]; then export SKILL_CUROBO_DUMP="$W/curobo_dump"; else unset SKILL_CUROBO_DUMP; fi
      [ -e /usr/lib/x86_64-linux-gnu/libcuda.so.1 ] && SERVE_PRELOAD=/usr/lib/x86_64-linux-gnu/libcuda.so.1
      [ -n "${P110_GPU:-}" ] && SERVE_CVD="$P110_GPU"
      # cuRobo / warp / torch 每个技能服务会开很多线程，同机 10 个回合时撞上线程数上限：
      # "libgomp: Thread creation failed: Resource temporarily unavailable"，技能服务直接退出（12-04 sens_K01 L2/L3）
      export OMP_NUM_THREADS=${SKILL_OMP_THREADS:-4} MKL_NUM_THREADS=${SKILL_OMP_THREADS:-4}
    fi
    echo "A ${SKILL_GT:--}${REF_TAG:+ $REF_TAG}${CU_TAG:+ $CU_TAG}${SKILL_GT_NOISE:+ noise=$SKILL_GT_NOISE}" > "$W/track"
  fi
  # 宿主机模式（RUNS_DIR 有值）的包装脚本靠 PYTHONPATH 带进镜像的 site 目录（sitecustomize）：在前面加 src，不能整个覆盖
  # （覆盖了 Agent2Act 找不到 pydantic）。容器模式照旧只给 src（不带入 ROS 的 PYTHONPATH，行为和以前一样）
  PP=src; [ -n "${RUNS_DIR:-}" ] && PP="src${PYTHONPATH:+:$PYTHONPATH}"
  [ -n "${EVAL_PP:-}" ] && PP="$PP:$EVAL_PP"
  # 每次模型调用的步数 / 输入输出 token / 用时（tools/tracks/llm_usage.py）：所有 Agent2Act 启动脚本都经 a2a_usage_serve.py 包一层
  export LLM_USAGE_LOG="$W/llm_usage.jsonl"
  # 子任务隔离模式：这一回合只考一个检查点，指令换成该检查点的子目标说法（diag_followup.py 写在绑定文件旁边，
  # tools/kosmo/a2a_instr_serve.py 在 Agent2Act 解析观测时替换）
  if [ -f "${BIND_FILE%.bind.json}.instr.txt" ]; then
    export A2A_INSTRUCTION_OVERRIDE="$(cat "${BIND_FILE%.bind.json}.instr.txt")"; cp "${BIND_FILE%.bind.json}.instr.txt" "$W/instruction_override.txt"
  fi
  PYTHONPATH="$PP" nohup env ${SERVE_PRELOAD:+LD_PRELOAD=$SERVE_PRELOAD} ${SERVE_CVD:+CUDA_VISIBLE_DEVICES=$SERVE_CVD} /usr/bin/python3.12 ${A2A_INSTRUCTION_OVERRIDE:+"$CODE/tools/kosmo/a2a_instr_serve.py"} "$CODE/tools/tracks/a2a_usage_serve.py" "$SERVE" --config "$CODE/configs/agent2act/$A2A_CFG" --port "$PORT" \
    --log-file "$W/agent2act.jsonl" --trace-dir "$W/agent2act.trace" > "$W/server.log" 2>&1 &
fi
A2A=$!
for _ in $(seq 120); do (exec 3<>/dev/tcp/127.0.0.1/"$PORT") 2>/dev/null && break; sleep 1; done
if ! (exec 3<>/dev/tcp/127.0.0.1/"$PORT") 2>/dev/null; then
  echo "Agent2Act 没在 $PORT 上监听" > "$W/preflight_failed"; tail -20 "$W/server.log" >> "$W/preflight_failed"; kill $A2A 2>/dev/null; exit 3
fi
LEFT=$(( DEADLINE - $(date +%s) ))
[ $LEFT -gt 600 ] || { echo "离截止不到 10 分钟，不开跑" > "$W/preflight_failed"; kill $A2A; exit 4; }
cd "${WORKSPACE:-/workspace}"
export GENIESIM_PY_CMD="$CODE/tools/bmk_python"
if [ -n "$RESTORE" ]; then export BMK_RESTORE="$RESTORE"; fi
# 清单条目的 hook_env（批脚本写成 <任务>.env.json，和绑定文件放一起）：如毛巾 BMK 的 BMK_CLOTH（布料判定信号 + 运行时补丁）
ENV_FILE="${BIND_FILE%.bind.json}.env.json"
if [ -f "$ENV_FILE" ]; then
  while IFS= read -r -d "" kv; do export "$kv"; echo "[episode] hook_env ${kv%%=*}"; done < <(python3 -c \
    'import json,sys;[sys.stdout.write(k+"="+(v if isinstance(v,str) else json.dumps(v))+"\0") for k,v in json.load(open(sys.argv[1])).items()]' "$ENV_FILE")
fi
[ -n "$CONTRACT" ] && export BMK_CONTRACT="$CONTRACT"
export BMK_OUT="$W/hook" BMK_SPEC="$(cpath "$SPEC")" BMK_BINDINGS="$(cat "$BIND_FILE")" BMK_SOFT_IK="$W/ik_events.jsonl" BMK_CARD_END=1 \
  BMK_RENDER_PROFILE=${BMK_RENDER_PROFILE-rt2} BMK_SIM_PACED_HZ=${BMK_SIM_PACED_HZ-30} BMK_CONTROL_HZ=${BMK_CONTROL_HZ:-${BMK_SIM_PACED_HZ-30}} \
  BMK_WALL_DEADLINE=$(( DEADLINE - 600 ))
# 省墙钟（2026-11-30，11-26 那轮：两次决策之间的仿真平均 47 s，占墙钟 22%）：
# - 按需渲染（BMK_ON_DEMAND_RENDER=1，缺省开）：原来物理每拍都用 rt2 渲染三路相机，控制步约 0.35 s 墙钟；
#   改成只在要观测时渲染（Genie Sim 自带 --app.on_demand_render），录像每 BMK_VIDEO_RENDER_EVERY 个控制步渲染一次（缺省 3 = 10 Hz）
# - 观测前等落稳上限 BMK_SETTLE_TIMEOUT（缺省 1.0 仿真秒，Genie Sim 原来 2.0）：11-26 那轮约 70% 的决策等满 2 s 也没落稳
#   （顶着门 / 底盘微动，判据是底盘 2 mm、0.1°），每次白耗 5–10 s 墙钟。设成空串恢复原来的 2.0
# 设 BMK_ON_DEMAND_RENDER=0 / BMK_SETTLE_TIMEOUT= 回到原行为
export BMK_SETTLE_TIMEOUT=${BMK_SETTLE_TIMEOUT-1.0}
# 宿主机模式：共享 CPFS 贴图转换缓存并发偶发卡死（见 bmk/adapters/geniesim_launch._kit_args），缺省绕开 OVTex；BMK_KIT_ARGS= 恢复原行为
[ -n "${RUNS_DIR:-}" ] && export BMK_KIT_ARGS=${BMK_KIT_ARGS-"--/UJITSO/textures=false"}
# 本机 Kit 缓存（12-07 测速）：宿主机模式下 Kit 的两份启动缓存都在 CPFS 上、三台开发机所有回合共用 ——
#   驱动着色器缓存（/isaac-sim/kit/cache/nv_shadercache，上限 4000 MB，三台机器的条目互相挤掉，日志“95 percent of the
#   driver's shadercache size limit”，n27 那轮 mm-dev8 渲染初始化 + 首帧平均约 110 s，mm-dev4 低并发时约 6 s）；
#   UJITSO 派生数据缓存（DerivedDataCache，含 PhysX 碰撞网格 cook 结果）。
# BMK_LOCAL_KIT_CACHE=<本机目录> 把两者放到本机盘（缺省不开 = 原来的 CPFS 共享缓存；=1 用 /tmp/bmk_kitcache_<uid>）。
# 每台机器每个场景第一次起会冷编一遍（12-07 实测冷启动 228 s / 热 120 s）。mm-dev4b 单独起时 CPFS 缓存本来就热，本机缓存
# 没有差别（120 s 对 119 s）；只对 mm-dev8 那种三台机器互相挤缓存的情况有用，还没在 mm-dev8 上验证，所以不缺省打开
LKC=${BMK_LOCAL_KIT_CACHE:-}
[ "$LKC" = 1 ] && LKC=${TMPDIR:-/tmp}/bmk_kitcache_$(id -u)
[ "$LKC" = 0 ] && LKC=
if [ -n "$LKC" ]; then
  mkdir -p "$LKC/DerivedDataCache" "$LKC/nv_shadercache"
  # Kit 自己设驱动缓存路径（__GL_SHADER_DISK_CACHE_PATH 会被它覆盖），要用 /rtx/shaderDb/driverShaderCachePath 指过去
  export BMK_KIT_ARGS="${BMK_KIT_ARGS:-} --/UJITSO/datastore/localCachePath=$LKC/DerivedDataCache --/rtx/shaderDb/driverShaderCachePath=$LKC/nv_shadercache --/renderer/shadercache/driverDiskCache/sizeInMB=${BMK_SHADER_CACHE_MB:-20000} --/persistent/renderer/shadercache/driverDiskCache/sizeInMB=${BMK_SHADER_CACHE_MB:-20000}"
  echo "$LKC" > "$W/local_kit_cache"
fi
# Kit 模块索引缓存（12-09 测速，bmk/adapters/geniesim_launch._import_cache）：存本机 /tmp，启动少走一遍 CPFS 上的扩展目录
# （单独启动 refresh_cache 18 s → 0.3 s）。BMK_IMPORT_CACHE=0 关；=<文件> 指定位置
BIC=${BMK_IMPORT_CACHE:-1}
[ "$BIC" = 1 ] && BIC=${TMPDIR:-/tmp}/bmk_fast_importer_$(id -u).pickle
[ "$BIC" = 0 ] && BIC=
export BMK_IMPORT_CACHE="$BIC"
# 性能剖析：BMK_SAMPLE_PROFILE=1 时仿真主线程调用栈采样写到回合目录 sample_profile.json（bmk/adapters/sample_profiler.py）
[ "${BMK_SAMPLE_PROFILE:-}" = 1 ] && export BMK_SAMPLE_PROFILE="$W/sample_profile.json"
# 控制按设计的 30 Hz 仿真时间走（12-07 用户定）：Genie Sim 每个物理 tick 只执行一个物理线程调用，每控制步“写关节 → 设底盘目标
# → 读观测”各等一个 tick，实际每步 0.055–0.068 仿真秒（约 15–18 Hz）。BMK_RPC_BATCH=1 把它们合到同一个 tick
# （bmk/adapters/geniesim_launch._rpc_batch），每步回到约 1/30 s，回合墙钟约 -18%。机器人在仿真里动得更快，任务难度变了：
# 真模型对比（mm-dev8，30+30 回合）成功 4 → 5/30、平均进度 0.52 → 0.41、出现 1 次摔倒，和 12-07 之前的成绩不可直接比较。
# BMK_RPC_BATCH=0 恢复原来的行为（和旧成绩对比时用）
export BMK_RPC_BATCH=${BMK_RPC_BATCH-1}
RENDER_ARGS=()
if [ "${BMK_ON_DEMAND_RENDER:-1}" = 1 ]; then
  RENDER_ARGS=(--app.on_demand_render=true)
  export BMK_VIDEO_RENDER_EVERY=${BMK_VIDEO_RENDER_EVERY-3}
  # 不渲染的步 Isaac 只 simulate 不 fetch，PhysX 后台算时关节目标写入 / 状态读取被忽略；同步 fetch（geniesim_launch._sync_physics_step）
  export BMK_SYNC_PHYSICS_STEP=${BMK_SYNC_PHYSICS_STEP-1}
fi
# timeout 只发 SIGTERM：仿真卡在启动（如贴图加载无限重试）时不理 SIGTERM，回合永远不结束、一直占显存（12-02 两个回合挂了一天多）。
# -k 60：SIGTERM 后 60 s 还没退就 SIGKILL（rc 137 = 没判定结果，批处理按基础设施失败重排）
SIM_CMD=(timeout -k 60 "$LEFT" geniesim benchmark run "$TASK" --infer-host "localhost:$PORT" --
  --benchmark.instance_ids=0 --benchmark.gripper_drive_max_force="$GF"
  --benchmark.record=true --benchmark.record_video_dir="$W/video" --benchmark.output_dir="$W/geniesim"
  --benchmark.pause_physics_during_inference=true --app.headless=true ${RENDER_ARGS[@]+"${RENDER_ARGS[@]}"})
# 宿主机模式限线程（12-05）：开发机 256 核，Isaac 里几个库按核数开线程池（Replicator EXR 写图 256、图像解码插件 127、
# OpenCV 126、网络插件 64，全空闲），每个仿真约 660 个线程，一台机器的线程上限下只能同时跑约 16 个回合。
# 预加载 tools/nprocs_shim.c，让仿真进程树只看到 BMK_NPROCS 个核（缺省 16）；BMK_NPROCS=0 关。编不出来（没 gcc）就照旧跑
SIM_ENV=()
if [ -n "${RUNS_DIR:-}" ] && [ "${BMK_NPROCS:-16}" != 0 ]; then
  SHIM="${TMPDIR:-/tmp}/bmk_nprocs_shim_$(id -u).so"
  if [ ! -s "$SHIM" ] || [ "$CODE/tools/nprocs_shim.c" -nt "$SHIM" ]; then
    gcc -shared -fPIC -O2 -o "$SHIM.$$" "$CODE/tools/nprocs_shim.c" -ldl 2>/dev/null && mv -f "$SHIM.$$" "$SHIM"
  fi
  [ -s "$SHIM" ] && SIM_ENV=(env "LD_PRELOAD=$SHIM${LD_PRELOAD:+:$LD_PRELOAD}" "BMK_NPROCS=${BMK_NPROCS:-16}"
                             "OPENCV_FOR_THREADS_NUM=${OPENCV_FOR_THREADS_NUM:-4}")
fi
SIM_CMD=(${SIM_ENV[@]+"${SIM_ENV[@]}"} "${SIM_CMD[@]}")
if [ -n "${RUNS_DIR:-}" ]; then
  # 宿主机模式（站点 RUNNER=host，p110_a2a_batch.sh 设 RUNS_DIR）：没有容器替我们收尾，仿真放进单独的进程组，结束后整组清掉，
  # 不留 Isaac / ROS 子进程占显存和端口
  setsid "${SIM_CMD[@]}" > "$W/sim.log" 2>&1 &
  SP=$!
  # 启动卡死看门：Isaac 贴图加载失败会按 1.1 s × 2^n 无限重试（偶发，换个文件、和并发启动有关），第 8 次重试时已等约 5 分钟、
  # 之后不会自己好 → 杀掉整组，写 sim_hang，批处理按“没判定结果”重排（MAX_TRIES）。只在还没出第一个判定前看
  ( while kill -0 $SP 2>/dev/null; do
      if grep -qE "Failed to load OVTex.*try: (8|9|[1-9][0-9]+)," "$W/sim.log" 2>/dev/null && ! ls "$W"/hook/*/result.json >/dev/null 2>&1; then
        echo "texture_load_hang $(grep -o "Failed to load OVTex for file:[^ ]*" "$W/sim.log" | tail -1)" > "$W/sim_hang"
        kill -- -$SP 2>/dev/null; sleep 10; kill -9 -- -$SP 2>/dev/null; break
      fi
      sleep 20
    done ) &
  HANG_WATCH=$!
  wait $SP; RC=$?
  kill $HANG_WATCH 2>/dev/null
  kill -- -$SP 2>/dev/null; sleep 3; kill -9 -- -$SP 2>/dev/null
  echo $RC > "$W/sim_rc"
else
  "${SIM_CMD[@]}" > "$W/sim.log" 2>&1
  echo $? > "$W/sim_rc"
fi
date +%s > "$W/end_epoch"
kill $A2A 2>/dev/null
exit 0
