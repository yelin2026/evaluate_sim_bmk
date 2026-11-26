#!/usr/bin/env bash
# Put the Agent2FootAct commit pinned in tools/g1/a2a/AGENT2FOOTACT_COMMIT into <code dir>/third_party/Agent2FootAct
# (git archive of that commit, plus a COMMIT file). episode.sh runs the G1 Agent2Act stack from there.
#   tools/g1/a2a/fetch_agent2footact.sh [code dir, default this repo]      env: A2F_REPO (default ~/codes/Agent2FootAct)
set -euo pipefail
HERE=$(cd "$(dirname "$0")/../../.." && pwd -P)
DEST=${1:-$HERE}/third_party/Agent2FootAct
REPO=${A2F_REPO:-/home/yelin/codes/Agent2FootAct}
COMMIT=$(tr -d ' \n' < "$HERE/tools/g1/a2a/AGENT2FOOTACT_COMMIT")
git -C "$REPO" cat-file -e "$COMMIT^{commit}"
rm -rf "$DEST"; mkdir -p "$DEST"
git -C "$REPO" archive "$COMMIT" | tar -x -C "$DEST"
echo "$COMMIT" > "$DEST/COMMIT"
echo "Agent2FootAct $COMMIT -> $DEST"
