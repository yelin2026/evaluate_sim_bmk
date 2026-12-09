#!/usr/bin/env bash
# G1 回合（12-09：G1 并进统一流程）：tools/kosmo/p110_a2a_batch.sh 在 ROBOT=g1 时用它代替 p110_a2a_episode.sh，参数相同：
#   batch_episode.sh <回合名> <判定卡> <绑定文件> <端口> <夹爪力> <截止 epoch> <StepOut 倍数> <Agent2Act 配置> [恢复点]
# 回合名可带后缀 __ISO_<检查点>_r<k>（子任务隔离）/ __ROB_<维度>_r<k>（扰动集 / 难例集）/ __LNG_<变体>_r<k>（语言变体，instr-default 分支），
# 清单查找用后缀前的任务名。从清单条目取场景 USD、契约、时限（t_max_steps ÷ control_hz × BMK_T_MAX_SCALE）、开局；
# D3（SWEEP_START_ALPHA）按条目 stance 插值开局；指令替换（<任务>.instr.txt）经 BMK_INSTRUCTION 交给 run_episode.py；
# 条目 / 跟进的钩子环境变量（<任务>.env.json，如扰动集的 BMK_ROBUST）照样 export。然后调原来的 tools/g1/a2a/episode.sh
# （Agent2FootAct serve + 桥 + tools/g1/run_episode.py，GEAR-SONIC 行走，Dex1）。
# G1 做不了的：存档恢复（run_episode.py 的 BMK_SNAPSHOT=0，存档 / 恢复走 Genie Sim 的机器人接口），所以带恢复点的回合直接判起不来。
set -uo pipefail
TASK=$1; SPEC=$2; BIND_FILE=$3; PORT=$4; GF=$5; DEADLINE=$6; SC=$7; A2A_CONFIG=$8; RESTORE=${9:-}
CODE=${CODE:?}; OUT=${OUT:?}
EPTAG=$TASK; TASK=${TASK%%__ISO_*}; TASK=${TASK%%__ROB_*}; TASK=${TASK%%__LNG_*}
W=$OUT/$EPTAG
mkdir -p "$W"
if [ -n "$RESTORE" ]; then
  echo "$RESTORE" > "$W/restore_from"
  echo "G1 不支持从存档恢复（run_episode.py 不做存档 / 恢复：那套走 Genie Sim 的机器人接口）" > "$W/preflight_failed"
  exit 6
fi
# 清单条目 → 场景、契约、时限、开局（D3 插值）
ENTRY=$(ALPHA="${SWEEP_START_ALPHA:-}" python3 - "$CODE" "$TASK" "${MANIFEST:-}" <<'PY'
import json, math, os, shlex, sys
code, task, mans = sys.argv[1:4]
m = next((m for f in mans.split(",") if f for m in json.load(open(f if os.path.isabs(f) else os.path.join(code, f)))
          if m["task"] == task), None)
if m is None:
    sys.exit(f"{task} 不在清单 {mans}")
cp = lambda p: p if not p or os.path.isabs(p) else os.path.join(code, p)   # noqa: E731
hz = float(m.get("control_hz") or 25.0)
scale = float(os.environ.get("BMK_T_MAX_SCALE") or 1)
out = {"G1_SCENE": os.path.join(os.environ.get("G1_ASSETS", "/geniesim_assets"), m["scene_usd"]) if m.get("scene_usd") else "",
       "G1_CONTRACT": cp(m.get("contract") or ""), "G1_MAX_S": str(int(round(float(m.get("t_max_steps") or 0) / hz * scale)) or 95),
       "G1_BASE": m.get("base") or "floating", "G1_HZ": str(int(hz)), "G1_KTASK": task, "G1_LEVEL": m.get("layout") or task.rsplit("_", 1)[-1].upper()}
if m.get("kosmo_task"):      # 茶水间 K01–K03 的 G1 清单（configs/kosmo_g1/）：开 kosmo 任务文件，固定底座 + BMK2 参考解站位（同旧流程）
    out.update(G1_KTASK=m["kosmo_task"], G1_LEVEL=m.get("layout") or "L0", G1_BASE=m.get("base") or "fixed",
               G1_HZ=str(int(m.get("control_hz") or 30)), G1_START_SRC="oracle",
               G1_MAX_S=str(int(round({"K01": 90, "K02": 180, "K03": 300}.get(os.path.basename(m["spec"]).split(".")[0], 95) * scale))))
a = os.environ.get("ALPHA")
st = m.get("stance") if isinstance(m.get("stance"), list) else None
if st is None and isinstance(m.get("stances"), dict) and m["stances"]:
    st = next(iter(m["stances"].values()))
if a and st and isinstance(m.get("robot"), list):
    r, al = m["robot"], float(a)
    y0, y1 = math.radians(st[2]), math.radians(r[2])
    dy = math.atan2(math.sin(y1 - y0), math.cos(y1 - y0))
    out["G1_START"] = f"{st[0] + al * (r[0] - st[0]):.4f},{st[1] + al * (r[1] - st[1]):.4f},{math.degrees(y0 + al * dy):.2f}"
for k, v in (m.get("env") or {}).items():
    out[k] = v if isinstance(v, str) else json.dumps(v, ensure_ascii=False)
print("\n".join(f"export {k}={shlex.quote(v)}" for k, v in out.items()))
PY
) || { echo "清单查不到：$ENTRY" > "$W/preflight_failed"; exit 3; }
eval "$ENTRY"
[ -n "${SWEEP_START_ALPHA:-}" ] && echo "$SWEEP_START_ALPHA" > "$W/sweep_start_alpha"
[ -n "${G1_START:-}" ] && echo "$G1_START" > "$W/robot_start"
# 跟进 / 条目的钩子环境变量（扰动集 BMK_ROBUST 等）
ENV_FILE="${BIND_FILE%.bind.json}.env.json"
if [ -f "$ENV_FILE" ]; then
  while IFS= read -r -d "" kv; do export "$kv"; echo "[g1-episode] hook_env ${kv%%=*}"; done < <(python3 -c \
    'import json,sys;[sys.stdout.write(k+"="+(v if isinstance(v,str) else json.dumps(v))+"\0") for k,v in json.load(open(sys.argv[1])).items()]' "$ENV_FILE")
fi
# 指令替换（扰动集的指令改写、语言变体）：run_episode.py 读 BMK_INSTRUCTION 代替任务 USD 里的指令
if [ -f "${BIND_FILE%.bind.json}.instr.txt" ]; then
  export BMK_INSTRUCTION="$(cat "${BIND_FILE%.bind.json}.instr.txt")"; cp "${BIND_FILE%.bind.json}.instr.txt" "$W/instruction_override.txt"
fi
# 宿主机模式：SONIC 的 onnxruntime、镜像 ffmpeg 要的库（同 tools/g1/a2a/devbox_batch.sh）
export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}/workspace/output/pylibs_sonic"
[ -n "${BMK_LD_EXTRA:-}" ] && export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$BMK_LD_EXTRA"
export BMK_WALL_DEADLINE=$(( DEADLINE - 600 ))
LEFT=$(( DEADLINE - $(date +%s) ))
[ $LEFT -gt 600 ] || { mkdir -p "$W"; echo "离截止不到 10 分钟，不开跑" > "$W/preflight_failed"; exit 4; }
CODE="$CODE" BASE="$G1_BASE" A2A_CFG="$A2A_CONFIG" LLM_PORT="${G1_LLM_PORT:-${GEMINI_PROXY_PORT:-19800}}" SPEC="$SPEC" \
  MAX_S="$G1_MAX_S" CONTROL_HZ="$G1_HZ" SCENE="$G1_SCENE" BINDINGS_FILE="$BIND_FILE" CONTRACT="$G1_CONTRACT" \
  START_POSE="${G1_START:-${BMK_ROBOT_START:-${G1_START_SRC:-layout}}}" VIDEO="${VIDEO:-1}" \
  bash "$CODE/tools/g1/a2a/episode.sh" "$G1_KTASK" "$G1_LEVEL" "$W" "$PORT" "$(( DEADLINE - 600 ))"
RC=$?
# 统一流程的录像查找按 video/<录制>/head.*（G2）：G1 的 episode.sh 写 video/<相机>.mp4，补一个 video/g1/ 目录的链接
if [ -f "$W/video/head.mp4" ] && [ ! -e "$W/video/g1" ]; then
  mkdir -p "$W/video/g1"; for f in "$W"/video/*.mp4; do ln -sf "../$(basename "$f")" "$W/video/g1/$(basename "$f")"; done
  [ -f "$W/video/frames.json" ] && ln -sf ../frames.json "$W/video/g1/frames.json"
fi
exit $RC
