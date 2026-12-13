# box-packer

Dependency-free C++20 packing solver for board-game box layouts.

## Build

```bash
STATIC=0 ./build.sh
```

The output binary is `bin/cavity-packer`.

## Smoke tests

```bash
./bin/cavity-packer --selftest
bash tests/run-all.sh ./bin/cavity-packer
```

## Geometry model

The authoritative 2D boundary is a closed profile of line segments and
circular arcs. Each input polygon is converted to a `curve_geom::Profile`;
the derived `outer`/`holes` point ring is only a bounded-error acceleration
cache. Exact collision, support-area, point-in-region and translation-interval
decisions use the line/arc kernel. See `docs/GEOMETRY_MODEL.md`.

## Standard input and reference data

- Protocol: `docs/STANDARD_INPUT_PROTOCOL.md`
- JSON Schema: `schemas/packing-input.schema.json`
- Full SETI reference: `examples/seti-reference/packing_input.json`
- SETI source/simplification manifest: `examples/seti-reference/part_manifest.json`

## Preprocessing

Raw mesh boxes and dense polyline outlines can be normalized without running
search:

```bash
./bin/cavity-packer --preprocess --input raw.json --output runs/preprocess \
  --preprocess-reference examples/small_demo.json --preprocess-tolerance 0.08
```

See `docs/PREPROCESSING.md`.

## Input / output

- Input examples are under `examples/`.
- CLI help: `./bin/cavity-packer --help`
- The solver writes `result.json`, `checkpoint.*`, `summary.txt` and
  `preview.scad` into the output directory.

## Repository hygiene

Historical experiment reports, session prompts, obsolete binaries and archived
source snapshots are stored under the git-ignored `archive/` directory. Build
artifacts and run outputs are also ignored. Only source, tests, tools and
current documentation belong in version control.
