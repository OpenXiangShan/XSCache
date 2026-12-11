#!/usr/bin/env bash
# Run DMA -> Lunatic HN-F <-> Oceanus L2 Stash snoop integration.
set -euo pipefail

XSCACHE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
BUILD_DIR="${BUILD_DIR:-$XSCACHE_ROOT/build/cohestra_v3_l2multichi}"
CONFIG="${CONFIG:-$XSCACHE_ROOT/test/configs/config.xscache_lunatic_stash.ini}"
CYCLES="${CYCLES:-20000}"
MODE="${1:-all}"

case "$MODE" in
  compdata|separated|all) ;;
  *) echo "usage: $0 [compdata|separated|all]" >&2; exit 1 ;;
esac

if [[ ! -x "$BUILD_DIR/cohestra_v3" ]]; then
  echo "Missing $BUILD_DIR/cohestra_v3; build TestTop_L2MultiCHI first (see test/README.md)." >&2
  exit 1
fi

CONFIG="$(realpath "$CONFIG")"
BUILD_DIR="$(realpath "$BUILD_DIR")"

if [[ "${SKIP_BUILD:-0}" != 1 ]]; then
  CCACHE_DIR="${CCACHE_DIR:-$BUILD_DIR/ccache}" \
    cmake --build "$BUILD_DIR" --parallel "${BUILD_JOBS:-4}"
fi

run_mode() {
  local name="$1" separated="$2"
  local derived="$BUILD_DIR/config.stash_dma_$name.ini"
  local logfile="$BUILD_DIR/stash_dma_$name.log"
  # Derive rather than edit the user's checked-in configuration.
  python3 - "$CONFIG" "$derived" "$separated" <<'PY'
import configparser
import sys

config = configparser.ConfigParser()
config.read(sys.argv[1])
if config.getboolean('lunatic', 'stash.dma.enable', fallback=False) is not True:
    raise SystemExit('This runner requires [lunatic] stash.dma.enable=1')
config['lunatic']['read.separated'] = sys.argv[3]
with open(sys.argv[2], 'w') as output:
    config.write(output)
PY
  echo "Running Stash DMA $name; log: $logfile"
  (cd "$BUILD_DIR" && ./cohestra_v3 -c "$derived" -n "$CYCLES") 2>&1 | tee "$logfile"
  if ! rg -q 'Stash DMA verdict: PASS' "$logfile"; then
    echo "Missing Stash DMA PASS verdict: $logfile" >&2
    return 2
  fi
}

if [[ "$MODE" == compdata || "$MODE" == all ]]; then run_mode compdata 0; fi
if [[ "$MODE" == separated || "$MODE" == all ]]; then run_mode separated 1; fi
