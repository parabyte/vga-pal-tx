#!/usr/bin/env bash
# broadcast_sstv.sh -- send a picture as SSTV, set up by tv/sstv.conf.
#
# usage: broadcast_sstv.sh PICTURE [KEY=VALUE ...]
#   e.g. broadcast_sstv.sh photo.jpg
#        broadcast_sstv.sh photo.jpg FREQ_MHZ=7.171 MODE=Robot36
#        SSTV_CONF=other.conf broadcast_sstv.sh photo.jpg
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
die() { echo "${0##*/}: $*" >&2; exit 1; }

CONF="${SSTV_CONF:-$ROOT_DIR/tv/sstv.conf}"
[ $# -ge 1 ] || die "usage: $0 PICTURE [KEY=VALUE ...]"
PICTURE="$1"
shift
[ -r "$CONF" ] || die "can't read $CONF"
# shellcheck source=/dev/null
. "$CONF"
for kv in "$@"; do
    case "${kv%%=*}" in
        TX_HOST | FREQ_MHZ | MODULATION | FM_DEV_HZ | GAIN | QUIET_MS | \
            MODE | CALLSIGN | VOX) declare "$kv" ;;
        *) die "not a setting: $kv" ;;
    esac
done

[ -x "$ROOT_DIR/bin/sstv_encode" ] && [ -x "$ROOT_DIR/bin/sstv_tx" ] ||
    die "no SSTV tools: run make sstv"
ENC=(-m "$MODE")
[ -z "$CALLSIGN" ] || ENC+=(-i "$CALLSIGN")
[ "$VOX" != 1 ] || ENC+=(-v)
TX=(-l "tcp:$TX_HOST" -f "$FREQ_MHZ" -d "$FM_DEV_HZ" -g "$GAIN"
    -q "$QUIET_MS")
[ -z "$MODULATION" ] || TX+=(-m "$MODULATION")
"$ROOT_DIR/bin/sstv_encode" "${ENC[@]}" "$PICTURE" - |
    "$ROOT_DIR/bin/sstv_tx" "${TX[@]}" -
