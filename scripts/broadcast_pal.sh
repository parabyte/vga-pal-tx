#!/usr/bin/env bash
# broadcast_pal.sh [--check] [CONFIG] -- the PAL transmitter.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
die() { echo "${0##*/}: $*" >&2; exit 1; }

CHECK=0
if [ "${1:-}" = "--check" ]; then
    CHECK=1
    shift
fi
[ $# -le 1 ] || die "usage: $0 [--check] [CONFIG]"
CONF="${1:-$ROOT_DIR/tv/pal.conf}"
[ -r "$CONF" ] || [ $# = 1 ] ||
    die "can't read config '$CONF' (copy tv/pal.conf.example there)"
[ -r "$CONF" ] || die "can't read config '$CONF'"

# --check: the frequency plan only.
if [ "$CHECK" = 1 ]; then
    exec "$ROOT_DIR/bin/bigusbdac_pal_tx" -C "$CONF" -k
fi
exec "$ROOT_DIR/bin/bigusbdac_pal_tx" -C "$CONF"
