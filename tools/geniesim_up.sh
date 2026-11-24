#!/usr/bin/env bash
# 启动 Genie Sim 容器（官方 `geniesim docker up`）。
# 本仓库不需要额外挂载：代码由 tools/_env.sh 的 mss_sync 同步到 genie_sim/output/maxinsights_sim_self，
# 容器里就是 /workspace/output/maxinsights_sim_self（genie_sim 检出目录本来就挂在 /workspace）。
# 为了不影响仍在用旧仓库的人，容器照旧把旧仓库 maxinsight_sim 挂到 /maxinsight_sim（LEGACY_MOUNT 可改，设空则不挂）。
#
# 官方 start.sh 只挂 Genie Sim 检出目录和资产目录，没有“额外挂载”选项；容器建好后也无法再加挂载。
# 这里不改 Genie Sim 的任何文件，而是在 PATH 最前面放一个临时的 docker 包装：
# 只在 `docker run` 时追加一个 -v，其余 docker 命令原样转发。
#
# 用法（在工作站宿主机上）：
#   tools/geniesim_up.sh            # 无界面启动（默认）
#   tools/geniesim_up.sh --gui      # 带 X11
# 环境变量（有默认值）：
#   GENIESIM_ROOT        Genie Sim 检出目录      默认 /home/yelin/codes/genie_sim
#   GENIESIM_ASSETS_SRC  资产目录                默认 /home/yelin/codes/genie_sim_assets
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
LEGACY_MOUNT="${LEGACY_MOUNT-/home/yelin/codes/maxinsight_sim}"
. "$HERE/tools/_env.sh"
GENIESIM_ROOT="${GENIESIM_ROOT:-/home/yelin/codes/genie_sim}"
export GENIESIM_ASSETS_SRC="${GENIESIM_ASSETS_SRC:-/home/yelin/codes/genie_sim_assets}"
GENIESIM_CLI="${GENIESIM_CLI:-$GENIESIM_ROOT/.cli-venv/bin/geniesim}"

MODE=(--headless)
[ "${1:-}" = "--gui" ] && MODE=()

REAL_DOCKER="$(command -v docker)"
SHIM_DIR="$(mktemp -d)"
trap 'rm -rf "$SHIM_DIR"' EXIT
cat > "$SHIM_DIR/docker" <<EOF
#!/usr/bin/env bash
if [ "\${1:-}" = "run" ] && [ -n "$LEGACY_MOUNT" ]; then
    shift
    exec "$REAL_DOCKER" run -v "$LEGACY_MOUNT:/maxinsight_sim:rw" "\$@"
fi
exec "$REAL_DOCKER" "\$@"
EOF
chmod +x "$SHIM_DIR/docker"

# 官方镜像名：预构建镜像需要打成 CLI 认的标签
if ! "$REAL_DOCKER" image inspect registry.agibot.com/genie-sim/geniesim4:latest >/dev/null 2>&1; then
    "$REAL_DOCKER" tag yonhdee/genie_sim:geniesim4 registry.agibot.com/genie-sim/geniesim4:latest
fi

cd "$GENIESIM_ROOT"
PATH="$SHIM_DIR:$PATH" "$GENIESIM_CLI" docker up "${MODE[@]}"

echo
mss_sync
echo "评测代码检查（容器里 $MSS_CTR）："
"$REAL_DOCKER" exec geniesim4 ls "$MSS_CTR"
