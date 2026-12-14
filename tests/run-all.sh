#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BIN="${1:-$ROOT/bin/cavity-packer}"
cd "$ROOT"
if find src -name '*.inc' -print -quit | grep -q .; then
  echo "UNSUPPORTED: .inc source fragments are not allowed; use .hpp/.cpp" >&2
  exit 1
fi
mkdir -p .build-tmp
python3 tests/layout-graph-index.py
python3 tests/height-interval.py
python3 tests/curve-geometry.py
python3 tests/cli-options.py "$BIN"
python3 tests/seti-reference-test.py "$BIN"
python3 tests/scad-output.py "$BIN"
python3 tests/tangram-lid-wall.py "$BIN"
python3 tests/face-contact-bands.py "$BIN"
