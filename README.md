# box-packer

Dependency-free C++20 packing solver for board-game box layouts.

## Build

Run commands from the repository root.

### Linux

```bash
make -j"$(nproc)"
```

This builds `bin/cavity-packer`. A fully static link is available with:

```bash
make STATIC=1 cavity-packer
```

`STATIC=0 ./build.sh` is an alternative wrapper.

### Windows

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\build.ps1
```

This builds `bin\cavity-packer.exe`.

## Usage

### Linux

```bash
./bin/cavity-packer --input examples/small_demo.json --output runs/demo \
  --threads 4 --time 60
```

### Windows

```powershell
.\bin\cavity-packer.exe --input examples\small_demo.json --output runs\demo `
  --threads 4 --time 60
```

The solver has two internal search backends and selects one from the input
features. Ordinary inputs use the bounded beam search. Layered/contact inputs
are selected automatically when an enabled layered search feature is present
(for example `allow_layers`, `first_solution_only=true`, `min_contact_faces`, or
`geometric_packing=true`), or when any part sets `floor_only: true`. Fitted
geometry alone does not select the layered engine. There is no public engine
switch.

By default both backends continue automatically after the first complete
layout. The layered engine defaults to first-solution DFS followed by
incumbent-height improvement; an input policy that explicitly disables
improvement can stop after the first solution. Configured expansion, memory, or
resource limits can also stop a run.

The canonical input protocol is `cavity-packer-packing-input/v1`. Inputs
without a `schema` field are also accepted and normalized by `parse_problem()`.
Search parameters may be supplied in the `search` object, while public CLI
options override the most common runtime settings.

After the first complete layout is found, its lid height becomes the dynamic
incumbent threshold. The same run continues automatically: nodes whose current
lid height is greater than or equal to the incumbent are marked obsolete and
are not expanded further. Complete layouts are retained only when they strictly
improve that threshold.

Search stops when the time budget is exhausted, a solution with lid height
<= 0 is found, no expandable nodes remain, a configured expansion/memory/
resource limit is reached, or the selected policy is first-solution-only.
Every accepted improvement is retained; there is no solution-count limit.

Use `--help` with the platform binary for the public options.

## Tests

```bash
make test
make test-cpp
```

`make test` runs the Python integration suite. `make test-cpp` builds and runs
the focused C++ kernel regression tests.

Run `python3 tools/benchmark.py` (Windows `python tools/benchmark.py`) to
measure Tangram, SETI and Dune sequentially. The defaults are one thread
and ten seconds per case. Use `--seconds` and `--threads` to change the
budget. Compare reports on the same machine and with the same settings.
The [v1.0.0 Windows baseline](docs/benchmark-v1.0.0-windows.json) records
one run with the defaults.

## Geometry model

The authoritative 2D boundary is a closed profile of line segments and
circular arcs. Each input polygon is converted to a `curve_geom::Profile`;
the derived `outer`/`holes` point ring is only a bounded-error acceleration
cache. Exact collision, support-area, point-in-region and translation-interval
decisions use the line/arc kernel. See `docs/GEOMETRY_MODEL.md`.

## Input and output

- Protocol: `docs/STANDARD_INPUT_PROTOCOL.md`
- JSON Schema: `schemas/packing-input.schema.json`
- Full SETI reference: `examples/seti-reference/packing_input.json`
- SETI source/simplification manifest: `examples/seti-reference/part_manifest.json`

Output files depend on the selected engine and runtime options:

- Standard beam search: `result.json`, `local_states.json`, `summary.txt`,
  `checkpoint.json` (unless `--no-checkpoint`), and `preview.scad` /
  `result.scad` when SCAD output is enabled.
- Layered face-tiling: `result.json`, `checkpoint.bin` (unless
  `--no-checkpoint`), and `preview.scad` / `result.scad` when SCAD output is
  enabled.

`result.scad` opens directly in OpenSCAD and selects the lowest complete
layout. The one-based selector can be changed to inspect other layouts.
On successful runs with SCAD disabled, the solver removes old generated
`preview.scad` and `result.scad` files from the output directory. Successful
runs also clear the solver's previous `error.json`.

Both result formats include a `summary` object with `engine`, `status`,
`solution_count`, `max_placed`, `best_solution_id` (one-based), `height_mm`
(local box coordinates), `lid_lift_mm` (zero when closed), `elapsed_sec`,
`first_solution_sec` and `peak_memory_mib`. Heights and the ID are null
without a solution. Unknown timings and memory values are null. Memory
is the process peak resident set through summary generation.

With `layout_graph_*` options, `checkpoint.bin` stores a versioned JSON
seed (`face-layout-graph-seed/v1`). The solver saves the floating layout of
the best solution or the deepest available layout. `--resume` checks the
input hash and geometry, revalidates complete layouts under gravity and
rebuilds the graph from the seed and the empty box. Queue positions and
visited nodes are rebuilt, so some work may repeat. Timed graph snapshots
are taken at the next node registration or improvement after the interval.


## Repository layout

```text
src/main.cpp    process entry point only
src/app/        CLI orchestration, engine selection and dispatch
src/core/       JSON and shared geometry primitives
src/input/      input model, contact model and CLI options
src/solver/     standard beam search and shared solver logic
src/face_tiling*.cpp  layered/contact engine runner and support code
src/face/       layered/contact engine implementation
tests/          integration and kernel regression tests
tools/          preprocessing and diagnostic utilities
schemas/        canonical input JSON schema
docs/           architecture, development and input documentation
```

## License

Copyright (c) 2026 Cui-Shuyuan. Licensed under the [MIT License](LICENSE).
