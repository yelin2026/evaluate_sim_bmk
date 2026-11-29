# 站点配置加载（被各脚本 source）：BMK_SITE_ENV=<文件> 或 BMK_SITE=<名字>（configs/site/<名字>.env）；都没给时用 p110.env，
# 所以老的调用方式行为不变。之后可用：SIM_ROOT GENIE_SIM_DIR ASSETS_DIR RUNNER ROOTFS ROOTFS_CONFIG CTR_UID HOSTENV GPUS
# SLOTS_PER_GPU MAX_USED_MB PIN_GPU HOST_PY GEMINI_*，以及函数 site_py / site_chown（见下）。
_SITE_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
if [ -n "${BMK_SITE_ENV:-}" ]; then
  . "$BMK_SITE_ENV"
else
  . "$_SITE_REPO/configs/site/${BMK_SITE:-p110}.env"
fi
export SITE_NAME SIM_ROOT GENIE_SIM_DIR ASSETS_DIR RUNNER ROOTFS ROOTFS_CONFIG CTR_UID HOSTENV GPUS SLOTS_PER_GPU MAX_USED_MB \
  PIN_GPU HOST_PY HOST_LD_EXTRA GEMINI_PROXY_PORT GEMINI_AUTH GEMINI_ADC GEMINI_TOKEN_FILE
[ -n "${BMK_SITE:-}" ] && export BMK_SITE
[ -n "${BMK_SITE_ENV:-}" ] && export BMK_SITE_ENV

# 输出目录交给容器用户（ctr 模式）；host 模式什么都不做
site_chown() {   # site_chown [-R] <路径>...
  [ "$RUNNER" = ctr ] && [ -n "${CTR_UID:-}" ] || return 0
  local opt=()
  [ "${1:-}" = -R ] && { opt=(-R); shift; }
  chown "${opt[@]}" "$CTR_UID:$CTR_UID" "$@" 2>/dev/null || true
}

# 在镜像的 python3.12 环境里跑一条命令（汇总、剪视频、出 D2/D3 数据要 jsonschema / yaml / cv2 等，宿主机未必有）。
# ctr 模式把 SIM_ROOT 和代码目录按原路径挂进容器，所以参数里的路径不用换算。用法：site_py <脚本> <参数…>
site_py() {
  local code="${SITE_CODE:-$_SITE_REPO}"
  if [ "$RUNNER" = host ]; then
    BMK_LD_EXTRA="${HOST_LD_EXTRA:-}" ${HOSTENV:+$HOSTENV} bash -c \
      '[ -n "$BMK_LD_EXTRA" ] && export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$BMK_LD_EXTRA"; exec /usr/bin/python3.12 "$@"' _ "$@"
    return
  fi
  local envs=() e
  while IFS= read -r e; do envs+=(--env "$e"); done < <("$HOST_PY" -c \
    "import json,sys;[print(e) for e in json.load(open(sys.argv[1]))['config']['Env']]" "$ROOTFS_CONFIG")
  for e in MANIFEST BMK_FONT BMK_SITE PY; do [ -n "${!e:-}" ] && envs+=(--env "$e=${!e}"); done   # 调用方给的少数设置带进容器
  ctr -n default run --rm --net-host --rootfs "${envs[@]}" --env PYTHONDONTWRITEBYTECODE=1 \
    --mount "type=bind,src=$SIM_ROOT,dst=$SIM_ROOT,options=rbind:rw" \
    --mount "type=bind,src=$code,dst=$code,options=rbind:rw" \
    --cwd "$code" "$ROOTFS" "sitepy_$$_$RANDOM" /usr/bin/python3.12 "$@" < /dev/null
}
