#!/usr/bin/env bash
# 仿真 BMK 测评的统一入口：在跑仿真的机器上、在本仓库的检出目录里用。机器相关设置在 configs/site/<机器>.env，
# 用 BMK_SITE=<机器> 选（缺省 p110）。完整步骤见 docs/INSTALL.md。
#
#   BMK_SITE=<机器> bash tools/bmk.sh install                  建数据目录、拷字体，然后 doctor
#   BMK_SITE=<机器> bash tools/bmk.sh doctor                   逐项检查环境（GPU、仿真环境、genie_sim、资产、报告依赖、Gemini）
#   BMK_SITE=<机器> bash tools/bmk.sh proxy                    起 Gemini → Vertex AI 本机代理（按站点的 GEMINI_AUTH）
#   BMK_SITE=<机器> bash tools/bmk.sh smoke                    验收：参考解跑一个回合（K01 L0，约 10 分钟），看判不判成功
#   BMK_SITE=<机器> bash tools/bmk.sh run "<截止>" "<任务过滤正则>"   起一批（环境变量：POLICY A2A_CONFIG MANIFEST MAX_PARALLEL
#                                                              ORACLE SWEEP_START_ALPHA REF_SERVER RUN_PREFIX），打印 run id
#   BMK_SITE=<机器> bash tools/bmk.sh join <run_id>             本机加入另一台机器起的那一批（共享数据目录，如 mm-dev4 + mm-dev4b），
#                                                              从同一个回合队列取活；跑崩的回合自动重排（MAX_TRIES，缺省 3 次）
#                                                              A 轨模型批次跑完后缺省自动接着跑诊断跟进（子任务隔离 + D2 真值替换 + D3 难度扫描，
#                                                              tools/kosmo/diag_followup.sh；DIAG_FOLLOWUP=0 关，ISOLATION=0 / DIAG=0 各关一半），
#                                                              跟进跑完自动重出报告
#   BMK_SITE=<机器> bash tools/bmk.sh diag "<截止>" "<过滤>" <组>...  诊断层 D2 / D3（组：base O1..O4 及组合 O2 O5 sweep:<a> sweep_ref:<a>）
#   BMK_SITE=<机器> bash tools/bmk.sh status [run_id...]       各批进度（回合数、跑完数、成功数）
#   BMK_SITE=<机器> bash tools/bmk.sh report <数据目录名> <run_id>... [--diag <run_id>...] [--no-video]
#                                                              汇总 + 视频 + 两份报告 → $SIM_ROOT/report/<数据目录名>/report/
#                                                              （MANIFEST 是 generative-sim-bmk 评测包时：成功率汇总 summary.md / summary.json）
#   BMK_SITE=<机器> bash tools/bmk.sh install-bmk <评测包.tar.gz 或目录>
#                                                              装 generative-sim-bmk 生成的 BMK（manifest + 判定卡 + genie 任务 + 场景 USD），
#                                                              之后 MANIFEST=configs/bmkgen/<项目>/manifest.json bash tools/bmk.sh run …
#   BMK=<项目名> bash tools/bmk.sh run "<截止>"             评测 generative-sim-bmk 建好的 BMK，不用自己装包、不用写 MANIFEST：
#                                                              到默认目录 BMK_PACKAGES（默认 <资产根目录>/bmk_packages，建 BMK 时
#                                                              export 自动放进去）找 <项目名>/eval_package，没装过就先装；
#                                                              BMK=latest = 最新的一个；BMK=<评测包目录或 .tar.gz 路径> = 用户指定的包。
#                                                              report 也认 BMK（不给 MANIFEST 时）
#   bash tools/bmk.sh list-bmk                                 默认目录里有哪些 BMK（项目名、时间、任务 / layout 数、参考解成功率）
#   bash tools/bmk.sh which-bmk <项目名|latest|评测包路径>      会用哪个评测包、MANIFEST、装没装（不安装）
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"
. "$HERE/kosmo/site.sh"
export SITE_CODE="$REPO"
BMK_PACKAGES=${BMK_PACKAGES:-$ASSETS_DIR/bmk_packages}   # generative-sim-bmk 的评测包默认目录（它的 export 放进来）
G2M_MANIFEST=configs/kosmo_g2m/open_microwave.json,configs/kosmo_g2m/move_orange.json,configs/kosmo_g2m/cart_drinks.json
cmd=${1:-help}; shift || true

ok() { printf '  \033[32m✓\033[0m %s\n' "$*"; }
bad() { printf '  \033[31m✗\033[0m %s\n' "$*"; FAILS=$((FAILS + 1)); }
warn() { printf '  \033[33m!\033[0m %s\n' "$*"; }

find_font() {   # 中文字体（评测视频的判定面板用）
  for f in "$SIM_ROOT/fonts/NotoSansCJK-Regular.ttc" /usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc \
           /usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc "$ROOTFS/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"; do
    [ -f "$f" ] && { echo "$f"; return; }
  done
}

do_doctor() {
  FAILS=0
  echo "站点 $SITE_NAME（RUNNER=$RUNNER），代码 $REPO"
  # 数据目录
  if [ -d "$SIM_ROOT" ] && [ -w "$SIM_ROOT" ]; then ok "数据目录 $SIM_ROOT 可写（剩余 $(df -h "$SIM_ROOT" | awk 'NR==2{print $4}')）"
  else bad "数据目录 $SIM_ROOT 不存在或不可写（先 bash tools/bmk.sh install）"; fi
  for d in out runs report locks; do [ -d "$SIM_ROOT/$d" ] || bad "缺 $SIM_ROOT/$d（bash tools/bmk.sh install）"; done
  # 宿主机 python
  if "$HOST_PY" -c 'import sys; assert sys.version_info >= (3, 8)' 2>/dev/null; then ok "宿主机 python $("$HOST_PY" -V 2>&1)"
  else bad "HOST_PY=$HOST_PY 不可用或低于 3.8"; fi
  # GPU
  if command -v nvidia-smi >/dev/null; then
    for g in $GPUS; do
      m=$(nvidia-smi -i "$g" --query-gpu=name,memory.used,memory.total --format=csv,noheader 2>/dev/null)
      [ -n "$m" ] && ok "GPU $g：$m" || bad "GPU $g 不存在"
    done
  else bad "没有 nvidia-smi"; fi
  # 仿真环境
  if [ "$RUNNER" = ctr ]; then
    command -v ctr >/dev/null && ok "containerd：$(ctr version 2>/dev/null | awk '/Version/{print $2; exit}')" || bad "没有 ctr（containerd）"
    [ -x "$ROOTFS/usr/bin/python3.12" ] && ok "镜像 rootfs $ROOTFS" || bad "镜像 rootfs 不对：$ROOTFS/usr/bin/python3.12 不存在"
    [ -f "$ROOTFS_CONFIG" ] && ok "镜像配置 $ROOTFS_CONFIG" || bad "缺镜像配置 ROOTFS_CONFIG=$ROOTFS_CONFIG"
    [ -x /usr/bin/nvidia-container-runtime ] && ok "nvidia-container-runtime" || bad "没有 /usr/bin/nvidia-container-runtime"
  else
    [ -x "${HOSTENV%% *}" ] && ok "宿主机模式包装 $HOSTENV" || bad "HOSTENV=$HOSTENV 不可执行"
    if ${HOSTENV:+$HOSTENV} bash -lc 'command -v geniesim >/dev/null' 2>/dev/null; then ok "镜像环境里有 geniesim 命令"
    else bad "镜像环境里找不到 geniesim 命令（HOSTENV 没配好）"; fi
    if BMK_LD_EXTRA="${HOST_LD_EXTRA:-}" ${HOSTENV:+$HOSTENV} bash -c '[ -n "$BMK_LD_EXTRA" ] && export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$BMK_LD_EXTRA"; ffmpeg -hide_banner -loglevel error -f lavfi -i testsrc=size=64x64:rate=5 -t 1 -c:v libvpx-vp9 -f null -' >/dev/null 2>&1; then
      ok "镜像环境里的 ffmpeg 能编 VP9（录像要用）"
    else bad "镜像环境里的 ffmpeg 起不来或不能编 VP9：录像会全空（缺库就把库目录加进站点配置 HOST_LD_EXTRA）"; fi
    if (cd "$GENIE_SIM_DIR/source/agent2act" 2>/dev/null && ${HOSTENV:+$HOSTENV} bash -c 'PYTHONPATH="src${PYTHONPATH:+:$PYTHONPATH}" /usr/bin/python3.12 -c "import agent2act.cli"') >/dev/null 2>&1; then
      ok "镜像环境里 Agent2Act 能导入"
    else bad "镜像环境里导入 agent2act.cli 失败（缺包？cd $GENIE_SIM_DIR/source/agent2act 后用 HOSTENV 跑 python3.12 -c 'import agent2act.cli' 看报错）"; fi
    # 镜像里 genie_sim 各包是可编辑安装、路径写死 /workspace/source/*/src：宿主机模式实际 import 的是 /workspace 指向的那份
    if [ "$(readlink -f /workspace 2>/dev/null)" = "$(readlink -f "$GENIE_SIM_DIR")" ]; then ok "/workspace → $GENIE_SIM_DIR（实际 import 的就是这份 genie_sim）"
    else bad "/workspace 指向 $(readlink -f /workspace 2>/dev/null || echo 无)，不是站点的 GENIE_SIM_DIR：镜像按 /workspace 导入 genie_sim，会用错版本（sudo ln -sfn $GENIE_SIM_DIR /workspace）"; fi
    [ -e /geniesim_assets ] && ok "/geniesim_assets 链接在" \
      || bad "/geniesim_assets 不在：genie_sim 的任务文件按这个路径找资产（sudo ln -sfn $ASSETS_DIR /geniesim_assets）"
  fi
  # G1 运控：子模块 unitree_g1_loco/，tools/g1 里的 sonic.py 等是指向它的符号链接
  local lw lh; lw=$(git -C "$REPO" ls-tree HEAD unitree_g1_loco 2>/dev/null | awk '$2=="commit"{print $3}')
  lh=$(git -c safe.directory="*" -C "$REPO/unitree_g1_loco" rev-parse HEAD 2>/dev/null)
  if [ ! -f "$REPO/tools/g1/sonic.py" ]; then bad "G1 运控代码不在：tools/g1/sonic.py 指向子模块 unitree_g1_loco/（git submodule update --init unitree_g1_loco）"
  elif [ -n "$lw" ] && [ "$lh" != "$lw" ]; then warn "G1 运控子模块在 ${lh:0:8}，不是本仓库锁定的 ${lw:0:8}（git submodule update unitree_g1_loco）"
  else ok "G1 运控子模块 unitree_g1_loco ${lh:0:8}"; fi
  # genie_sim、资产
  [ -f "$GENIE_SIM_DIR/source/agent2act/scripts/serve_llm.py" ] && ok "genie_sim $GENIE_SIM_DIR（Agent2Act $(cd "$GENIE_SIM_DIR/source/agent2act" 2>/dev/null && git -c safe.directory="*" describe --tags --always 2>/dev/null || echo '版本未知')）" \
    || bad "genie_sim 不对：$GENIE_SIM_DIR/source/agent2act/scripts/serve_llm.py 不存在"
  local want; want=$(git -C "$REPO" ls-tree HEAD genie_sim_maxinsights 2>/dev/null | awk '$2=="commit"{print $3}')
  local have; have=$(git -c safe.directory="*" -C "$GENIE_SIM_DIR" rev-parse HEAD 2>/dev/null)
  if [ -n "$have" ] && [ -f "$GENIE_SIM_DIR/MAXINSIGHTS.md" ]; then
    # genie_sim_maxinsights 仓库：按本仓库子模块 genie_sim_maxinsights/ 锁定的提交核对
    local dirty; dirty=$(git -c safe.directory="*" -C "$GENIE_SIM_DIR" status --porcelain --untracked-files=no 2>/dev/null | wc -l)
    if [ "$have" = "$want" ]; then ok "genie_sim 修改版仓库，提交 ${have:0:8} = 子模块锁定的提交"
    elif git -c safe.directory="*" -C "$GENIE_SIM_DIR" merge-base --is-ancestor "$want" "$have" 2>/dev/null; then warn "genie_sim 提交 ${have:0:8} 比子模块锁定的 ${want:0:8} 新：没按这个组合验收过"
    else bad "genie_sim 提交 ${have:0:8} 不是子模块锁定的 ${want:0:8}（仓库里 git submodule update --init genie_sim_maxinsights；GENIE_SIM_DIR 指别处时 cd $GENIE_SIM_DIR && git fetch && git checkout ${want:0:8}）"; fi
    [ "$dirty" = 0 ] || warn "genie_sim 有 $dirty 个已跟踪文件被改过但没提交（git -C $GENIE_SIM_DIR status）：结果可能和别人的对不上"
  elif [ -f "$GENIE_SIM_DIR/.bmk_overlay_manifest" ]; then
    local r; r=$(bash "$REPO/tools/genie_sim_overlay.sh" check "$GENIE_SIM_DIR/.bmk_overlay_manifest" "$GENIE_SIM_DIR" 2>&1)
    [ $? = 0 ] && ok "$r" || bad "$r"
  else
    warn "$GENIE_SIM_DIR 不是 MaxInsights 修改版 genie_sim（不是 genie_sim_maxinsights 仓库，也没有发布包清单）：测评必须用修改版，见 docs/INSTALL.md"
  fi
  if [ "$RUNNER" = ctr ] && [ -n "${CTR_UID:-}" ]; then
    local d; for d in "${KIT_DIRS[@]}"; do
      [ "$(stat -c %u "$GENIE_SIM_DIR/$d" 2>/dev/null)" = "$CTR_UID" ] \
        || bad "$GENIE_SIM_DIR/$d 不属于容器用户 $CTR_UID：仿真启动时会 Permission denied（bash tools/bmk.sh install 会建好并改属主）"
    done
  fi
  local K="$ASSETS_DIR/background/kosmo_appliances"
  if [ -d "$K/tasks" ]; then
    local miss
    miss=$("$HOST_PY" - "$REPO" "$K" "$G2M_MANIFEST" <<'PY'
import json, os, sys
repo, k, mans = sys.argv[1:4]
need = sorted({m["kosmo_task"] for f in mans.split(",") for m in json.load(open(os.path.join(repo, f)))})
print(" ".join(t for t in need if not os.path.isdir(os.path.join(k, "tasks", t))))
PY
)
    [ -z "$miss" ] && ok "kosmo 资产 $K（三个 G2 任务的场景都在）" || bad "kosmo 资产缺任务：$miss"
    if [ -f "$K/.bmk_overlay_manifest" ]; then
      local r2; r2=$(bash "$REPO/tools/genie_sim_overlay.sh" check "$K/.bmk_overlay_manifest" "$K" 2>&1)
      [ $? = 0 ] && ok "$r2" || bad "$r2"
    else
      warn "没装 kosmo 资产包（各机器场景可能不一致）：bash tools/genie_sim_overlay.sh apply <资产包> $K"
    fi
  else bad "缺 kosmo 资产 $K/tasks"; fi
  # 报告依赖（镜像 python）
  if site_py -c 'import jsonschema, yaml, numpy, cv2, PIL' >/dev/null 2>&1; then ok "镜像 python3.12 有报告依赖（jsonschema yaml numpy cv2 PIL）"
  else bad "镜像 python3.12 缺报告依赖或起不来（site_py -c 'import jsonschema, yaml, numpy, cv2, PIL'）"; fi
  local f; f=$(find_font)
  [ -n "$f" ] && ok "中文字体 $f" || warn "没找到 NotoSansCJK-Regular.ttc：评测视频面板的中文会是方块（放到 $SIM_ROOT/fonts/）"
  # Gemini
  if (exec 3<>/dev/tcp/127.0.0.1/"$GEMINI_PROXY_PORT") 2>/dev/null; then ok "Gemini 代理在 127.0.0.1:$GEMINI_PROXY_PORT"
  else
    warn "Gemini 代理没起（bash tools/bmk.sh proxy；只跑参考解可以不要）"
    if [ "$GEMINI_AUTH" = adc ]; then :
    fi
  fi
  if [ "$GEMINI_AUTH" = token-file ]; then   # 令牌 1 小时有效，推送每 45 分钟一次：超过 60 分钟没更新就是推送停了
    if [ -s "$GEMINI_TOKEN_FILE" ]; then
      local age=$(( ($(date +%s) - $(stat -c %Y "$GEMINI_TOKEN_FILE")) / 60 ))
      [ $age -lt 60 ] && ok "Vertex 访问令牌文件 $GEMINI_TOKEN_FILE（$age 分钟前更新）" \
        || bad "Vertex 令牌 $age 分钟没更新（已过期）：看工作站上 tools/vertex_token_push.sh 还在不在跑"
    else bad "缺令牌文件 $GEMINI_TOKEN_FILE（工作站：tools/vertex_token_push.sh <本机>:$GEMINI_TOKEN_FILE）"; fi
  fi
  if [ "$GEMINI_AUTH" = adc ]; then   # 真换一次访问令牌（不打印令牌）：账号有定期重新登录的策略时 refresh_token 会失效（invalid_rapt）
    local r3; r3=$("$HOST_PY" - "$GEMINI_ADC" <<'PY'
import json, sys, urllib.parse, urllib.request, urllib.error
try:
    d = json.load(open(sys.argv[1]))
    body = urllib.parse.urlencode({"client_id": d["client_id"], "client_secret": d["client_secret"],
                                   "refresh_token": d["refresh_token"], "grant_type": "refresh_token"}).encode()
    urllib.request.urlopen("https://oauth2.googleapis.com/token", data=body, timeout=30).read()
    print("ok " + (d.get("quota_project_id") or "?"))
except FileNotFoundError:
    print("missing")
except urllib.error.HTTPError as e:
    print("http " + str(e.code) + " " + e.read().decode()[:200].replace("\n", " "))
except Exception as e:
    print("err " + type(e).__name__)
PY
)
    case "$r3" in
      ok*) ok "Vertex 凭证能换到访问令牌（项目 ${r3#ok }）" ;;
      missing) bad "缺 ADC：gcloud auth application-default login（$GEMINI_ADC）" ;;
      *invalid_rapt*|*invalid_grant*) bad "ADC 登录已失效（${r3:0:60}…）：在本机重新 gcloud auth application-default login，或改用 GEMINI_AUTH=token-file 由工作站推令牌" ;;
      *) bad "换令牌失败：${r3:0:120}" ;;
    esac
  fi
  echo
  [ $FAILS = 0 ] && echo "环境检查通过。下一步：bash tools/bmk.sh smoke" || echo "$FAILS 项没通过，按上面的提示处理后再跑 doctor。"
  return $FAILS
}

# 仿真在容器里以 CTR_UID 运行，启动时会在 genie_sim 里建 .kit/ 和 Documents/（Kit 运行目录）；git clone 出来的目录属于 root，
# 要先建好这两个目录交给容器用户，否则 Permission denied
KIT_DIRS=(.kit Documents)
kit_dir() { local d; for d in "${KIT_DIRS[@]}"; do mkdir -p "$GENIE_SIM_DIR/$d" 2>/dev/null && site_chown -R "$GENIE_SIM_DIR/$d"; done; }

do_install() {
  echo "建数据目录 $SIM_ROOT"
  mkdir -p "$SIM_ROOT"/{out,runs,report,locks,fonts,cache/kit,cache/ov,cache/nv} || { echo "建不了 $SIM_ROOT"; exit 1; }
  site_chown "$SIM_ROOT"/cache/kit "$SIM_ROOT"/cache/ov "$SIM_ROOT"/cache/nv "$SIM_ROOT/out"
  kit_dir
  local f; f=$(find_font)
  if [ -n "$f" ] && [ ! -f "$SIM_ROOT/fonts/NotoSansCJK-Regular.ttc" ]; then cp "$f" "$SIM_ROOT/fonts/" && echo "字体：$f → $SIM_ROOT/fonts/"; fi
  chmod +x "$REPO/tools/bmk_python" 2>/dev/null
  do_doctor
}

do_proxy() {
  if (exec 3<>/dev/tcp/127.0.0.1/"$GEMINI_PROXY_PORT") 2>/dev/null; then echo "Gemini 代理已在 127.0.0.1:$GEMINI_PROXY_PORT"; return 0; fi
  mkdir -p "$SIM_ROOT/out/a2a_gemini_proxy"
  local auth=(--adc "$GEMINI_ADC")
  [ "$GEMINI_AUTH" = token-file ] && auth=(--token-file "$GEMINI_TOKEN_FILE")
  nohup "$HOST_PY" "$REPO/tools/vertex_gemini_proxy.py" --port "$GEMINI_PROXY_PORT" "${auth[@]}" \
    --log "$SIM_ROOT/out/a2a_gemini_proxy/bridge_calls.jsonl" >> "$SIM_ROOT/out/a2a_gemini_proxy/proxy.log" 2>&1 < /dev/null &
  for _ in $(seq 20); do (exec 3<>/dev/tcp/127.0.0.1/"$GEMINI_PROXY_PORT") 2>/dev/null && { echo "Gemini 代理已起：127.0.0.1:$GEMINI_PROXY_PORT（日志 $SIM_ROOT/out/a2a_gemini_proxy/）"; return 0; }; sleep 1; done
  echo "Gemini 代理没起来：$(tail -5 "$SIM_ROOT/out/a2a_gemini_proxy/proxy.log")"; return 1
}

use_bmk() {   # BMK 给了、MANIFEST 没给：找评测包（tools/bmk_resolve.py），没装过就装，设 MANIFEST
  [ -n "${BMK:-}" ] && [ -z "${MANIFEST:-}" ] || return 0
  local line pkg man need
  line=$("$HOST_PY" "$REPO/tools/bmk_resolve.py" resolve "$BMK" --packages "$BMK_PACKAGES" --state "$SIM_ROOT/bmkgen_installed") || return 1
  read -r pkg man need <<< "$line"
  if [ "$need" = 1 ]; then
    echo "安装评测包 $pkg" >&2
    do_install_bmk "$pkg" >&2 || return 1
    "$HOST_PY" "$REPO/tools/bmk_resolve.py" mark "$pkg" --state "$SIM_ROOT/bmkgen_installed" || return 1
  fi
  export MANIFEST=$man
  echo "BMK=$BMK -> MANIFEST=$MANIFEST（评测包 $pkg）" >&2
}

do_run() {   # <截止> <过滤>
  local deadline=${1:?截止时间，如 "2026-11-30 06:00"} filter=${2:-.}
  use_bmk || return 1
  local rid=${RUN_PREFIX:-${POLICY:-a2a}}_$(date +%Y%m%d_%H%M%S)_$RANDOM
  local ver; ver=$(cd "$REPO" && git rev-parse --short HEAD 2>/dev/null)$(cd "$REPO" && git diff --quiet HEAD -- bmk tools configs contracts specs 2>/dev/null || echo +本地改动)
  # 从批次代码快照里再起批（诊断跟进批次）：快照不是 git 仓库，版本沿用快照里记的
  if ! git -C "$REPO" rev-parse HEAD >/dev/null 2>&1 && [ -f "$REPO/CODE_VERSION" ]; then ver=$(cat "$REPO/CODE_VERSION"); fi
  mkdir -p "$SIM_ROOT/runs/$rid/code" "$SIM_ROOT/out/$rid"
  # 代码快照：这批跑完前改代码不影响它
  tar -C "$REPO" --exclude=.git --exclude=./genie_sim_maxinsights --exclude=out --exclude='.venv*' --exclude=__pycache__ -cf - . | tar -C "$SIM_ROOT/runs/$rid/code" -xf -
  echo "$ver" > "$SIM_ROOT/runs/$rid/code/CODE_VERSION"
  # agent 代码在子模块 g2_agent：技能一改成绩就不能直接比，单独记提交号（run_config.json 的 g2_agent_commit）
  (cd "$REPO/g2_agent" 2>/dev/null && echo "$(git rev-parse --short HEAD)$(git diff --quiet HEAD 2>/dev/null || echo +本地改动)") \
    > "$SIM_ROOT/runs/$rid/code/G2_AGENT_VERSION" 2>/dev/null || true
  [ -s "$SIM_ROOT/runs/$rid/code/G2_AGENT_VERSION" ] || { [ -f "$REPO/G2_AGENT_VERSION" ] && cp "$REPO/G2_AGENT_VERSION" "$SIM_ROOT/runs/$rid/code/"; }
  # RUN_ADD_DIR：额外拷进这一批代码快照的文件（目录结构照搬），如诊断跟进的跟进清单、隔离用判定卡（tools/kosmo/diag_followup.py）
  [ -n "${RUN_ADD_DIR:-}" ] && [ -d "$RUN_ADD_DIR" ] && cp -r "$RUN_ADD_DIR/." "$SIM_ROOT/runs/$rid/code/"
  site_chown -R "$SIM_ROOT/runs/$rid/code"
  kit_dir
  POLICY=${POLICY:-a2a} MANIFEST=${MANIFEST:-$G2M_MANIFEST} A2A_CONFIG=${A2A_CONFIG:-g2crsb90d_gemini4argon.json} \
    MAX_PARALLEL=${MAX_PARALLEL:-} REF_SERVER=${REF_SERVER:-tools/kosmo/ref_server.py} \
    nohup bash "$SIM_ROOT/runs/$rid/code/tools/kosmo/p110_a2a_batch.sh" "$rid" "$deadline" "$filter" \
    > "$SIM_ROOT/out/$rid/batch.log" 2>&1 < /dev/null &
  echo "$rid"
}

do_join() {   # <run_id>：本机加入一批已经在别的机器上起了的回合（数据目录要共享，如 mm-dev4 / mm-dev4b 的 CPFS）
  local rid=${1:?run_id（另一台机器上 bmk.sh run 打印的）}
  local cfg="$SIM_ROOT/out/$rid/run_config.json"
  [ -f "$cfg" ] && [ -d "$SIM_ROOT/runs/$rid/code" ] || { echo "没找到 $rid（$cfg 或 $SIM_ROOT/runs/$rid/code 不在）：两台机器的 SIM_ROOT 要是同一个共享目录"; return 1; }
  local deadline policy man a2a ref track epw
  read -r deadline policy man a2a ref track epw < <("$HOST_PY" -c "import json,sys;c=json.load(open(sys.argv[1]));print(c['deadline'].replace(' ','T'),c['policy'],c['manifest'],c['a2a_config'],c.get('ref_server') or 'tools/kosmo/ref_server.py',c.get('track') or '-',c.get('ep_wall_max_min') or '-')" "$cfg")
  # 轨道和每回合墙钟上限跟起批的那台一致（12-04：原来要在加入的机器上手动再传 TRACK / EP_WALL_MAX_MIN，漏传就按 motion 模式跑）
  [ "$track" != - ] && export TRACK=${TRACK:-$track}
  [ "$epw" != - ] && export EP_WALL_MAX_MIN=${EP_WALL_MAX_MIN:-$epw}
  # Gemini 批：本机也要有代理（每台机器的规划器请求都发到自己的 127.0.0.1）
  [ "$policy" = ref ] || ! grep -q ":$GEMINI_PROXY_PORT/" "$SIM_ROOT/runs/$rid/code/configs/agent2act/$a2a" || do_proxy || return 1
  kit_dir
  POLICY=$policy MANIFEST=$man A2A_CONFIG=$a2a REF_SERVER=$ref MAX_PARALLEL=${MAX_PARALLEL:-} \
    nohup bash "$SIM_ROOT/runs/$rid/code/tools/kosmo/p110_a2a_batch.sh" "$rid" "${deadline/T/ }" . \
    > "$SIM_ROOT/out/$rid/batch_$(hostname -s).log" 2>&1 < /dev/null &
  echo "$(hostname -s) 已加入 $rid（日志 $SIM_ROOT/out/$rid/batch_$(hostname -s).log）"
}

do_status() {
  local runs=("$@")
  # 没给 run：最近 10 个批次（有 batch.log 的目录；RUN_PREFIX 自定的前缀也算）
  [ ${#runs[@]} = 0 ] && mapfile -t runs < <(cd "$SIM_ROOT/out" 2>/dev/null && ls -t | while read -r x; do [ -f "$x/batch.log" ] && echo "$x"; done | head -10)
  for r in "${runs[@]}"; do
    local d="$SIM_ROOT/out/$r" n=0 e=0 s=0
    # 回合目录认 start_epoch（运行器一起回合就写），不按名字前缀：评测包的回合目录是 bmkgen_*，
    # 12-14 之前只数 g2*_manip_*，评测包批次一律显示“回合 0 跑完 0 成功 0”
    n=$(ls "$d"/*/start_epoch 2>/dev/null | wc -l)
    e=$(ls "$d"/*/end_epoch 2>/dev/null | wc -l)
    s=$(grep -l '"success": true' "$d"/*/hook/*/result.json 2>/dev/null | wc -l)
    printf '%-44s 回合 %2d  跑完 %2d  成功 %2d  %s\n' "$r" "$n" "$e" "$s" "$(tail -1 "$d/batch.log" 2>/dev/null | cut -c1-60)"
  done
}

do_smoke() {   # 参考解跑 K01 L0：环境装好后的验收
  local rid
  rid=$(RUN_PREFIX=smoke POLICY=ref REF_SERVER=auto MAX_PARALLEL=1 do_run "$(date -d '+2 hours' '+%Y-%m-%d %H:%M')" 'open_microwave_l0$')
  echo "验收批 $rid 已起（参考解开微波炉 L0，约 10 分钟；日志 $SIM_ROOT/out/$rid/batch.log）。等它跑完 ……"
  local t0; t0=$(date +%s)
  while [ ! -f "$SIM_ROOT/out/$rid/g2m_manip_kosmo_open_microwave_l0/end_epoch" ]; do
    [ $(( $(date +%s) - t0 )) -lt 3600 ] || { echo "1 小时没跑完，看 $SIM_ROOT/out/$rid/"; return 1; }
    sleep 20
  done
  local res; res=$(ls "$SIM_ROOT/out/$rid"/g2m_manip_kosmo_open_microwave_l0/hook/*/result.json 2>/dev/null | head -1)
  local vid; vid=$(ls "$SIM_ROOT/out/$rid"/g2m_manip_kosmo_open_microwave_l0/video/*/head.webm 2>/dev/null | head -1)
  if [ -n "$res" ] && grep -q '"success": true' "$res" && [ -s "$vid" ]; then echo "验收通过：参考解判成功（$res），录像在（$vid）"
  elif [ -n "$res" ] && grep -q '"success": true' "$res"; then echo "验收没通过：判成功了但没有录像（看 sim.log 里 local_recorder / ffmpeg 的报错）"; return 1
  else echo "验收没通过：看 $SIM_ROOT/out/$rid/g2m_manip_kosmo_open_microwave_l0/（sim.log、server.log、hook/）"; return 1; fi
}

do_diag() {   # <截止> <过滤> <组>...
  LAUNCH="$HERE/bmk.sh run" CODE_ONLY=1 bash "$HERE/kosmo/p110_diag_bench.sh" "$@"
}

do_report() {   # <数据目录名> <run_id>... [--diag <run_id>...] [--no-video]
  local name=${1:?数据目录名}; shift
  local args=() diag=() mode=run nv=()
  for x in "$@"; do
    case "$x" in
      --diag) mode=diag ;;
      --no-video) nv=(--no-video) ;;
      *) [ $mode = run ] && args+=("$SIM_ROOT/out/$x") || diag+=("$SIM_ROOT/out/$x") ;;
    esac
  done
  local D="$SIM_ROOT/report/$name"; mkdir -p "$D"
  # 诊断跟进（链式跑完自动起的隔离 / D2 / D3 批次，<链式输出>/followup/followups.json）：一起汇进报告
  local iso=() fplan="" fx rob=() rplan= ctrack=${CTRACK_RUN:-} lang=() lplan=   # CTRACK_RUN=<题库>|<作答目录>：手动给老批次接 C 轨
  for fx in "${args[@]}"; do
    [ -f "$fx/followup/followups.json" ] || continue
    local _l; while read -r _l; do
      case "$_l" in
        iso:*) iso+=("$SIM_ROOT/out/${_l#iso:}") ;;
        diag:*) diag+=("$SIM_ROOT/out/${_l#diag:}") ;;
        plan:*) fplan=${_l#plan:} ;;
        man:*) export DIAG_MANIFEST=${_l#man:}; export MANIFEST=${MANIFEST:-${_l#man:}} ;;   # 手动重出没给 MANIFEST：用链式批次的清单
        planner:*) export DIAG_PLANNER=${_l#planner:} ;;
        rob:*) rob+=("$SIM_ROOT/out/${_l#rob:}") ;;
        rplan:*) rplan=${_l#rplan:} ;;
        ctrack:*) ctrack=${_l#ctrack:} ;;
        lang:*) lang+=("$SIM_ROOT/out/${_l#lang:}") ;;
        lplan:*) lplan=${_l#lplan:} ;;
      esac
    done < <("$HOST_PY" -c "import json,sys;f=json.load(open(sys.argv[1]));print('plan:'+f['plan']);print('man:'+f['manifest']);print('planner:'+f['planner']);[print('iso:'+r) for r in f['isolation']];[print('diag:'+r) for r in f['diag']];[print('rob:'+r) for r in f.get('robust') or []];f.get('robust_plan') and print('rplan:'+f['robust_plan']);c=f.get('ctrack') or {};c and print('ctrack:'+c['bank']+'|'+c['run']+'|'+c.get('why',''));[print('lang:'+r) for r in f.get('lang') or []];f.get('lang_plan') and print('lplan:'+f['lang_plan'])" "$fx/followup/followups.json")
    echo "诊断跟进：$fx 的 ${#iso[@]} 个隔离批次、$(( ${#diag[@]} )) 个 D2/D3 批次一起汇进报告"
    cp "$fx/followup/followups.json" "$D/followups.json"   # 报告里“没跑”时按开关说明原因（a2a_report/followup_status.py）
  done
  use_bmk || return 1
  if [ -z "${MANIFEST:-}" ] && [ ${#args[@]} -gt 0 ] && [ -f "${args[0]}/run_config.json" ]; then
    # 没给 MANIFEST / BMK：用批次自己记的清单（12-14：评测包批次退回 kosmo 默认清单，回合全被丢掉，报告 0 个回合）
    MANIFEST=$("$HOST_PY" -c "import json,sys; print(json.load(open(sys.argv[1])).get('manifest') or '')" "${args[0]}/run_config.json")
    [ -n "$MANIFEST" ] && { export MANIFEST; echo "MANIFEST 取批次记的：$MANIFEST" >&2; }
  fi
  if "$HOST_PY" "$REPO/tools/bmk_package.py" is-generated "${MANIFEST:-$G2M_MANIFEST}" --code "$REPO"; then
    # generative-sim-bmk 评测包：按在线判定（hook/*/result.json）的成功率汇总照旧出（summary.md / summary.json）；
    # 12-04 起五层报告也出（数据层按每个任务自己的判定卡和契约重判，见 a2a_report_data.py）
    "$HOST_PY" "$REPO/tools/bmk_package.py" summary "${args[@]}" --manifest "$MANIFEST" --code "$REPO" --out "$D"
  fi
  # C 轨：题库 + 作答 → <数据目录>/ctrack.json（报告的 C 轨子页面、一屏摘要、诊断结论用）
  if [ -n "$ctrack" ]; then
    local ct_bank=${ctrack%%|*} ct_rest=${ctrack#*|}
    local ct_why=""; [ "${ct_rest#*|}" != "$ct_rest" ] && ct_why=${ct_rest#*|}   # 手动 CTRACK_RUN 只给两段时没有原因
    CTRACK_WHY="$ct_why" "$HOST_PY" "$REPO/tools/kosmo/ctrack_summary.py" "$ct_bank" "${ct_rest%%|*}" "$D" || echo "C 轨汇总失败（报告照出）"
  fi
  MANIFEST=${MANIFEST:-$G2M_MANIFEST} BMK_FONT=$(find_font) site_py "$REPO/tools/kosmo/bmk_report.py" "$D" "${args[@]}" \
    ${diag[@]:+--diag "${diag[@]}"} ${iso[@]:+--isolation "${iso[@]}"} ${fplan:+--followup-plan "$fplan"} \
    ${rplan:+--robust-plan "$rplan"} ${rob[@]:+--robust "${rob[@]}"} ${lplan:+--lang-plan "$lplan"} ${lang[@]:+--lang "${lang[@]}"} "${nv[@]}" || { echo "报告没出成（看上面的输出）"; return 1; }
  echo "五层测评报告：$D/report/five_layer/index.html；单文件版 $D/report/five_layer_standalone.html"
  # 同组自动对比（12-18）：同一批 Task、同机器人、同测评轨、同仿真和技能版本的其他被测方，自动写 peers.json 并重出组里各份报告，
  # 排名两边都更新。AUTO_PEERS=0 关掉；调试批次在数据目录放 NO_PEERS 或用 EVAL_DEBUG=1 跑，不进组
  if [ "${AUTO_PEERS:-1}" != 0 ]; then
    site_py "$REPO/tools/kosmo/a2a_report/auto_peers.py" "$D" --root "$SIM_ROOT/report" --refresh || echo "同组对比没更新完（报告本身已出，看上面的输出）"
  fi
}

do_install_bmk() {   # <generative-sim-bmk 评测包 .tar.gz 或解开的目录>
  local pkg=${1:?评测包：generative-sim-bmk 的 bmkgen.cli export 产出的 .tar.gz}
  "$HOST_PY" "$REPO/tools/bmk_package.py" install "$pkg" --repo "$REPO" --genie-sim "$GENIE_SIM_DIR" --assets "$ASSETS_DIR" \
    --record "$SIM_ROOT/bmkgen_installed.txt" || return 1
  local d; while read -r d; do site_chown -R "$d"; done < "$SIM_ROOT/bmkgen_installed.txt"   # ctr：容器用户要能读写
  # 创建这批 BMK 时的报告（generative-sim-bmk 导出目录里和评测包同级的 bmk_report/，或包所在目录的上一级）：拷到
  # $SIM_ROOT/bmkgen_create_reports/<导出批次>/，五层报告版本表“评测集”链过去（build_meta.py 按项目名匹配）
  local pd; pd=$(cd "$(dirname "$pkg")" && pwd)
  for cr in "$pd/bmk_report" "$(dirname "$pd")/bmk_report"; do
    if [ -f "$cr/index.html" ] && [ -f "$cr/bmk_report.json" ]; then
      local dst="$SIM_ROOT/bmkgen_create_reports/$(basename "$(dirname "$cr")")"
      mkdir -p "$dst" && rsync -a "$cr" "$dst/" && echo "BMK 创建报告：$dst/bmk_report/index.html"
      break
    fi
  done
}

case "$cmd" in
  install) do_install ;;
  install-bmk) do_install_bmk "$@" ;;
  list-bmk) "$HOST_PY" "$REPO/tools/bmk_resolve.py" list --packages "$BMK_PACKAGES" ;;
  which-bmk) "$HOST_PY" "$REPO/tools/bmk_resolve.py" resolve "${1:-${BMK:?BMK=<项目名|latest|评测包路径> 或参数}}" --packages "$BMK_PACKAGES" --state "$SIM_ROOT/bmkgen_installed" \
               | while read -r pkg man need; do echo "评测包   $pkg"; echo "MANIFEST $man"; echo "已安装   $([ "$need" = 0 ] && echo 是 || echo 否，run 时自动装)"; done ;;
  doctor) do_doctor ;;
  proxy) do_proxy ;;
  run) do_run "$@" ;;
  join) do_join "$@" ;;
  status) do_status "$@" ;;
  smoke) do_smoke ;;
  diag) do_diag "$@" ;;
  report) do_report "$@" ;;
  *) sed -n '2,17p' "$0" ;;
esac
