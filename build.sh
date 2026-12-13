#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CXX="${CXX:-g++}"
OUT="${1:-$ROOT/bin/cavity-packer}"
mkdir -p "$ROOT/bin" "$ROOT/.build-tmp"
TMPDIR="${TMPDIR:-$ROOT/.build-tmp}"

# Keep the production binary close to the historical build.ps1 invocation:
# C++20, optimized, no assertions, pthread, and static libstdc++/libgcc.
# Set STATIC=0 if the host toolchain does not provide static libraries.
FLAGS=(-std=c++20 -O3 -DNDEBUG -pthread -UPACKER_ENABLE_GPU_VALIDATION)
if [[ "${STATIC:-1}" == "1" ]]; then
    FLAGS+=(-static)
fi
echo "building $OUT"
TMPDIR="$TMPDIR" "$CXX" "${FLAGS[@]}" "$ROOT/src/main.cpp" -o "$OUT"
echo "built $OUT"
