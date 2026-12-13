#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="${1:-$ROOT/bin/cavity-packer}"
if [[ "$OUT" != /* ]]; then
    OUT="$PWD/$OUT"
fi
STATIC="${STATIC:-1}"
JOBS="${JOBS:-$(nproc 2>/dev/null || echo 1)}"

echo "building $OUT"
make -C "$ROOT" -j"$JOBS" STATIC="$STATIC" BIN="$OUT" cavity-packer
echo "built $OUT"
