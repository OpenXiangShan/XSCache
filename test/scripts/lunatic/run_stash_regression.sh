#!/usr/bin/env bash
set -euo pipefail
XSCACHE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
BUILD_DIR="${BUILD_DIR:-$XSCACHE_ROOT/build/cohestra_v3_l2multichi}"
if [[ ! -f "$BUILD_DIR/CMakeCache.txt" ]]; then
  echo "Build TestTop_L2MultiCHI first; see test/README.md." >&2
  exit 1
fi
if [[ "${SKIP_BUILD:-0}" != 1 ]]; then
  CCACHE_DIR="${CCACHE_DIR:-$BUILD_DIR/ccache}" \
    cmake --build "$BUILD_DIR" --parallel "${BUILD_JOBS:-4}"
fi
exec python3 "$XSCACHE_ROOT/test/scripts/lunatic/stash_regression.py" --build-dir "$BUILD_DIR" "$@"
