# box-packer

Dependency-free C++20 packing solver for board-game box layouts.

- Build: `STATIC=0 ./build.sh`
- Main smoke test: `./bin/cavity-packer --selftest`
- Regression suite: `bash tests/run-all.sh ./bin/cavity-packer`
- Input format: see `docs/` and `examples/`
- Historical experiment reports, prompts and obsolete binaries are archived under
  the git-ignored `archive/` directory.

The solver works on axis-aligned boxes, extruded polygons and, after the curve
geometry refactor, line/arc bounded profiles.
