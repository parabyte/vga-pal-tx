#!/usr/bin/env bash
# stop_tx.sh -- stop the PAL transmitter and blank the DAC.
set -euo pipefail
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

[ $# = 0 ] || { echo "usage: $0" >&2; exit 2; }
killall -INT bigusbdac_pal_tx 2>/dev/null || true
for _ in $(seq 30); do
    pgrep -f "$ROOT_DIR/bin/bigusbdac_pal_tx" >/dev/null || break
    sleep 0.2
done
"$ROOT_DIR/bin/bigusbdac_ctl" --stop
