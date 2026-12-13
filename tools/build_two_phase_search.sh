#!/usr/bin/env bash
# Build the two search phases as separate binaries:
#   Phase A: archived Dec-07 complete-first graph solver (from git branch
#            refactor/single-step-layout-graph)
#   Phase B: current hard-first / improvement-capable binary
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

COMPLETE_REF="${COMPLETE_REF:-refactor/single-step-layout-graph}"
COMPLETE_SRC="$ROOT/.build-tmp/complete-first-src"
COMPLETE_BIN="${COMPLETE_BIN:-$ROOT/bin/cavity-packer-complete-first}"
IMPROVE_BIN="${IMPROVE_BIN:-$ROOT/bin/cavity-packer-two-phase-improve}"
CXX="${CXX:-g++}"
STATIC="${STATIC:-1}"

rm -rf "$COMPLETE_SRC"
mkdir -p "$COMPLETE_SRC"
git archive "$COMPLETE_REF" | tar -x -C "$COMPLETE_SRC"
python3 "$ROOT/tools/enable_complete_first_random_seed.py" \
    "$COMPLETE_SRC/src/face_layout_graph_v2.hpp"

FLAGS=(-std=c++20 -O3 -DNDEBUG -pthread -UPACKER_ENABLE_GPU_VALIDATION)
if [[ "$STATIC" == "1" ]]; then
    FLAGS+=(-static)
fi

echo "building complete-first phase from $COMPLETE_REF"
TMPDIR="$ROOT/.build-tmp" "$CXX" "${FLAGS[@]}" \
    "$COMPLETE_SRC/src/main.cpp" -o "$COMPLETE_BIN"

echo "building improvement phase from current worktree"
"$ROOT/build.sh" "$IMPROVE_BIN"

echo "complete-first binary: $COMPLETE_BIN"
echo "improvement binary:    $IMPROVE_BIN"
