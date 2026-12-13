#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BIN="${1:-$ROOT/bin/cavity-packer}"
cd "$ROOT"
mkdir -p .build-tmp
python3 tests/layout-graph-index.py
python3 tests/height-interval.py
python3 tests/curve-geometry.py
python3 tests/curve-cli.py "$BIN"
python3 tests/preprocess-test.py "$BIN"
python3 tests/seti-reference-test.py "$BIN"
python3 tests/face-layout-graph-v2.py "$BIN"
python3 tests/face-layout-graph.py "$BIN"
python3 tests/layout-seed.py "$BIN"
python3 tests/generic-mixed.py "$BIN"
python3 tests/face-parallel.py "$BIN"
