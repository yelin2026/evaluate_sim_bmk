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
# A 轨的 bmkgen 卡 t_max 按脚本参考解定，技能太紧：缺省放宽 3 倍（同 G2 的 p110_a2a_episode.sh；BMK_T_MAX_SCALE=1 恢复原卡）
[ "${TRACK:-}" = A ] && case "$TASK" in bmkgen_*) export BMK_T_MAX_SCALE=${BMK_T_MAX_SCALE:-3} ;; esac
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
def _seg_d(p, a, b):
    ax, ay, bx, by = a[0], a[1], b[0], b[1]
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def _clearance(p, polys):
    """到家具投影（bindings.geo.furniture 的多边形）的距离；在多边形里面为负。"""
    best = 1e9
    for poly in polys:
        if len(poly) < 3:
            continue
        inside = False
        for i in range(len(poly)):
            (x1, y1), (x2, y2) = poly[i][:2], poly[i - 1][:2]
            if (y1 > p[1]) != (y2 > p[1]) and p[0] < (x2 - x1) * (p[1] - y1) / (y2 - y1) + x1:
                inside = not inside
        d = min(_seg_d(p, poly[i], poly[i - 1]) for i in range(len(poly)))
        best = min(best, -d if inside else d)
    return best


if a and st and isinstance(m.get("robot"), list):
    # D3 开局插值（原始开局 alpha=1 ↔ 参考站位 alpha=0）。G1 浮动底座直线插值可能落进台面 / 货架（12-09 验证：NAV-2 中点在收银台里，
    # 开局 0.56 s 就撞台跌倒）：离家具投影不到 G1_CLEARANCE_M（缺省 0.35 m，约半身宽）时，沿同一直线找离目标 alpha 最近的空地；
    # 整条线都没有空地就不开跑，写明原因
    r, al = m["robot"], float(a)
    polys = (((m.get("bindings") or {}).get("geo") or {}).get("furniture")) or []
    need = float(os.environ.get("G1_CLEARANCE_M") or 0.35)
    pos = lambda x: (st[0] + x * (r[0] - st[0]), st[1] + x * (r[1] - st[1]))   # noqa: E731
    cands = sorted((abs(k / 100 - al), k / 100) for k in range(101))
    use = next((x for _, x in cands if not polys or _clearance(pos(x), polys) >= need), None)
    if use is None:
        out["G1_PREFLIGHT"] = f"D3 开局插值：原始开局到参考站位的连线上找不到离家具 ≥ {need} m 的空地"
    else:
        y0, y1 = math.radians(st[2]), math.radians(r[2])
        dy = math.atan2(math.sin(y1 - y0), math.cos(y1 - y0))
        px, py = pos(use)
        out["G1_START"] = f"{px:.4f},{py:.4f},{math.degrees(y0 + use * dy):.2f}"
        out["G1_ALPHA_USED"] = f"{use:.2f}"
for k, v in (m.get("env") or {}).items():
    out[k] = v if isinstance(v, str) else json.dumps(v, ensure_ascii=False)
print("\n".join(f"export {k}={shlex.quote(v)}" for k, v in out.items()))
PY
) || { echo "清单查不到：$ENTRY" > "$W/preflight_failed"; exit 3; }
eval "$ENTRY"
[ -n "${SWEEP_START_ALPHA:-}" ] && echo "$SWEEP_START_ALPHA${G1_ALPHA_USED:+ 实际 $G1_ALPHA_USED（避开家具）}" > "$W/sweep_start_alpha"
[ -n "${G1_PREFLIGHT:-}" ] && { echo "$G1_PREFLIGHT" > "$W/preflight_failed"; exit 6; }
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
# A 轨（TRACK=A）：清单绝对路径给技能的真值插件（D2 / 参考解），指令说“走到地图上给出的目标点”时把这个点交给 navigate_to
# （同 G2 的 p110_a2a_episode.sh，tools/kosmo/bmkgen_task_info.py）
if [ "${TRACK:-}" = A ]; then
  MANIFEST_ABS=""; for f in ${MANIFEST//,/ }; do case "$f" in /*) ;; *) f="$CODE/$f" ;; esac; MANIFEST_ABS="$MANIFEST_ABS${MANIFEST_ABS:+,}$f"; done
  export MANIFEST_ABS
  _ML=$(python3 "$CODE/tools/kosmo/bmkgen_task_info.py" "${MANIFEST:-}" "$TASK" "$CODE" 2>/dev/null); _GP=${_ML##* }
  [ -n "$_GP" ] && [ "$_GP" != - ] && export NAV_GOAL_POINT=$_GP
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
  bash "$CODE/tools/g1/a2a/episode.sh" "$G1_KTASK" "$G1_LEVEL" "$W" "$PORT" "$(( DEADLINE - 120 ))"
# （运行器在 BMK_WALL_DEADLINE = 截止 − 10 分钟正常收尾；外层 timeout 放到截止 − 2 分钟兜底，留出写判定结果和转录像的时间）
RC=$?
# 统一流程的录像查找按 video/<录制>/head.*（G2）：G1 的 episode.sh 写 video/<相机>.mp4，补一个 video/g1/ 目录的链接
if [ -f "$W/video/head.mp4" ] && [ ! -e "$W/video/g1" ]; then
  mkdir -p "$W/video/g1"; for f in "$W"/video/*.mp4; do ln -sf "../$(basename "$f")" "$W/video/g1/$(basename "$f")"; done
  [ -f "$W/video/frames.json" ] && ln -sf ../frames.json "$W/video/g1/frames.json"
fi
exit $RC
