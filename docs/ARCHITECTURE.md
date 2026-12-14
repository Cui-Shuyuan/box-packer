# Architecture

## Purpose

`box-packer` is a dependency-free C++20 packing search engine. It uses finite
candidate generation and heuristic beam search. A found layout is geometrically
validated, but absence of a layout is not a global infeasibility proof.

## Module layout

```text
src/
  main.cpp             process entry point only
  app/cli_runner.*     CLI orchestration, engine selection and dispatch
  core/                JSON, geometry types, curve profiles and predicates
  input/               input model, orientations, contacts and CLI options
  solver/              finite-candidate beam-search pipeline
  face_tiling.cpp      layered/contact engine runner (FaceTilingRunner)
  face_tiling*.cpp     layered/contact engine support code
  face/                layered/contact engine implementation
    face_layout_graph.hpp       layout-graph declarations + LayoutGraphSearchState
    layout_graph_search*.cpp    split method implementations for the layout graph
    internal/*.hpp              internal engine headers included in face_tiling scope
tests/
  integration and focused C++ kernel tests
tools/
  preprocessing and diagnostic utilities
docs/
  architecture, development, geometry and input protocol
schemas/
  canonical solver-ready input schema
```

### Layered engine implementation headers

The files under `src/face/internal/` ending in `.hpp` are normal headers with
`#pragma once`, included inside the `face_tiling` namespace context:

- `tile_core.hpp`, `tile_forms.hpp`, `clearance.hpp`, `cavity_memo.hpp`,
  `placement_state.hpp`, `layout_keys.hpp`, `difficulty.hpp`, and
  `face_model.hpp` declare the layered/contact engine's internal types and
  helpers.
- `layout_graph_*.hpp` declare the layout-graph helper types, task queue,
  frontier, and node model in `layout_graph_detail`.
- The former `face_tiling::run()` body fragments are now private methods of
  the `FaceTilingRunner` class in `src/face_tiling.cpp`
  (`setup`, `search`, `build_result`, `append_graph_result`, `finalize`).

There are no `.inc` source fragments in the repository. New code must use
normal `.hpp`/`.cpp` files with `#pragma once` and explicit ownership rather
than textual include fragments.

## Layering rules

1. `core/` must not know about packing parts, candidates or search modes.
2. `core/json` is the only JSON parser/serializer and atomic-file writer.
3. `curve_geometry.hpp` is the authoritative 2D boundary model. Tessellated
   point rings are derived caches and must not become collision truth.
4. The search pipeline may depend on shared model types, but must not depend
   on the application entry point or CLI runner.

## Runtime flow

1. `main()` forwards to `run_cli()`.
2. `run_cli()` parses the public CLI and validates the input document.
3. The input document is parsed with `core/json`.
4. `run_cli()` maps layered/contact input features to the layered engine and
   all other inputs to the standard beam engine.
5. `parse_problem()` converts input parts into `Problem`, `PartType`, `Version`
   and `OrientedShape` objects.
6. The selected engine runs. Inside the layered/contact engine, any
   `layout_graph_*` option selects the single-step layout-graph backend; the
   legacy layered DFS/BFS path remains the default when no graph option is
   present.
7. Search writes checkpoints, `result.json` and, depending on the engine,
   `summary.txt`, `local_states.json` and OpenSCAD output.

## Search behavior

- Ordinary inputs use the standard finite-candidate beam search with beam
  width, candidate caps and an estimated memory budget.
- Layered/contact inputs are selected by enabled search features or by a
  part-level `floor_only: true`. Fitted contour geometry alone does not select
  the engine. Once selected, the default scheduler is first-solution DFS
  followed by incumbent improvement; `first_solution_only=false` selects the
  layer-BFS scheduler.
- The layered improvement phase is on by default. It keeps only strictly lower
  total-height layouts and stops at timeout, zero lid height, frontier
  exhaustion, configured resource/memory limits, or when the input explicitly
  selects a first-solution-only policy.
- Engine selection is input-driven; the public CLI does not expose an engine
  switch.
- The standard beam engine accepts the first complete layout immediately and
  then records only strictly lower lid-height improvements. The layered engine
  likewise stops at zero lid or when its configured frontier is exhausted.
- There is no solution-count limit.
- Search parameters come from the canonical input's `search` object. The
  current code defaults are the reference configuration. Public CLI overrides
  cover input/output, resume/checkpoint, thread/time, beam/candidate count,
  memory limit, seed, layered checkpoint interval and layered profiling output.
  There is no solution-count option.
- Results state explicitly whether search coverage was complete. Heuristic
  truncation, time limits and memory stops are never described as
  infeasibility proofs.

## Compatibility

- Output and checkpoint schemas must remain stable unless a migration path is
  implemented.
- Checkpoints validate input hashes. Geometry or contact semantics changes
  require a new checkpoint schema or an explicit rejection path.
- Thread count must not change the search objective or coverage semantics.
  Concrete placement coordinates and witness ordering may still depend on
  thread scheduling because equivalent witnesses can race in the shared visited
  registry.
- Layered/contact search options are part of the accepted input contract. Which
  backend runs is determined by enabled search features and part-level
  `floor_only`; there is no public engine switch.
