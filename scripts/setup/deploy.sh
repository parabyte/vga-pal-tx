#!/usr/bin/env bash
# deploy.sh -- copy static transmitters to DIR on HOST.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
die() { echo "${0##*/}: $*" >&2; exit 1; }
[ $# -ge 1 ] && [ $# -le 2 ] || die "usage: $0 [USER@]HOST [DIR]"
HOST="$1"
DIR="${2:-pal}"

make -C "$ROOT_DIR" intel-static radeon-static nvidia-static
# --unlink-first: a running transmitter keeps its old file.
(cd "$ROOT_DIR" && find bin/static -type f) |
    tar -C "$ROOT_DIR" -cf - --transform 's|^bin/static|bin|' -T - |
    ssh "$HOST" "mkdir -p '$DIR' && tar -C '$DIR' --unlink-first -xf -"
ssh "$HOST" "cd '$DIR' && ls -l bin" | sed 's/^/  /' >&2
