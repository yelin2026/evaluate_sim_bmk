# Shared path config for the host-side scripts (source it: `. "$(dirname "$0")/_env.sh"`).
#
# The geniesim4 container cannot see this repo: it only mounts genie_sim (/workspace), genie_sim_assets
# and the old maxinsight_sim, and mounts cannot be added after creation. So the code is mirrored into
# genie_sim/output, which the container sees as /workspace/output:
#   host       $MSS_MIRROR = /home/yelin/codes/genie_sim/output/maxinsights_sim_self
#   container  $MSS_CTR    = /workspace/output/maxinsights_sim_self
# Run outputs are written to $MSS_MIRROR/out; the repo's out is a symlink to it (created by mss_sync).
# Outputs therefore show up under <repo>/out on the host as before.
#
#   MSS_CTR / MSS_MIRROR   override the two paths (must point at the same directory)
#   MSS_NO_SYNC=1          skip the sync (e.g. a second run while you keep the mirror frozen)

MSS_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
MSS_CTR=${MSS_CTR:-/workspace/output/maxinsights_sim_self}
MSS_MIRROR=${MSS_MIRROR:-/home/yelin/codes/genie_sim/output/maxinsights_sim_self}
export MSS_REPO MSS_CTR MSS_MIRROR

# Copy the code (not .git / out / caches) into the mirror, deleting files that no longer exist in the repo.
# out/ in the mirror is never touched. Idempotent and quick (rsync only sends changes).
mss_sync() {
  [ "${MSS_NO_SYNC:-0}" = 1 ] && return 0
  mkdir -p "$MSS_MIRROR/out"
  rsync -a --delete --exclude=/.git --exclude=/genie_sim_maxinsights --exclude=/out --exclude=__pycache__ --exclude=.pytest_cache \
        --exclude='._*' "$MSS_REPO/" "$MSS_MIRROR/"
  # repo/out -> mirror/out (only when out is missing or already a link; a real directory is left alone)
  if [ ! -e "$MSS_REPO/out" ] || [ -L "$MSS_REPO/out" ]; then
    ln -sfn "$MSS_MIRROR/out" "$MSS_REPO/out"
  elif [ "$(readlink -f "$MSS_REPO/out")" != "$(readlink -f "$MSS_MIRROR/out")" ]; then
    echo "[mss] note: $MSS_REPO/out is a real directory; run outputs are in $MSS_MIRROR/out" >&2
  fi
}
