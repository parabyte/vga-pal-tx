#!/usr/bin/env bash
# broadcast_pal_link.sh -- the studio for a VGA DAC transmitter on HOST.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
die() { echo "${0##*/}: $*" >&2; exit 1; }

[ $# -ge 1 ] || die "usage: $0 HOST[:PORT] [bigusbdac_pal_tx options]"
DEST="$1"
shift
case "$DEST" in
    *:*) ;;
    *) DEST="$DEST:9100" ;;
esac
[ -r "$ROOT_DIR/tv/pal.conf" ] ||
    die "can't read tv/pal.conf (copy tv/pal.conf.example there)"
exec "$ROOT_DIR/bin/bigusbdac_pal_tx" -C "$ROOT_DIR/tv/pal.conf" \
    -l "tcp:$DEST" "$@"
