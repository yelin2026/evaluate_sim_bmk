#!/usr/bin/env bash
# 在 geniesim4 容器里（isaac-sim 用户）带评测钩子跑 Genie Sim benchmark。
# 用法：
#   BMK_SPEC=/maxinsight_sim/specs/atoms/ART.HINGE.OPEN.yaml \
#   BMK_BINDINGS='{"appliance":"benchmark_door_000"}' \
#   tools/bmk_bench.sh g2op_manip_open_door -- --benchmark.preview=true --benchmark.instance_ids=0 --app.headless=true
# 不设 BMK_SPEC 时只录制状态。输出在 $BMK_OUT（默认 /maxinsight_sim/out/runs/<时间>_<任务>/）。
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd -P)"
export PATH="$HOME/.local/bin:$PATH"
export GENIESIM_PY_CMD="$HERE/bmk_python"
cd /workspace
exec geniesim benchmark run "$@"
