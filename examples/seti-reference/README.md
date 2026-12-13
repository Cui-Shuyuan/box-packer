# SETI standard packing input reference

This is the canonical reference conversion of the SETI design data into the
`cavity-packer-packing-input/v1` protocol.

Files:

- `packing_input.json` — 38 packing units with current solver-ready geometry;
- `part_manifest.json` — compact source/simplification manifest for the same units.

## What counts as a part here

Only units that directly occupy the game box:

- closed storage containers;
- boards, rulebooks and flat components;
- the loose sun component;
- the adjustable data-box unit.

Cards, tokens and miniatures already assigned to containers are not listed as
separate parts. Their container is the packing unit.

## Source policy

The manifest uses:

- `scad + profile/outline` for boards;
- `scad + box` for simple envelope parts such as player boards;
- `scad + closed` for player-supply boxes;
- `mesh + closed_envelope` for container STL sources;
- `primitive` where the dimensions already live directly in the packing input;
- `auto/cylinder` for the sun’s conservative cylindrical envelope.

All board and container source paths are relative to `source_root`. The
checked-in reference uses `path/to/SETI` as a portable placeholder; point it at
a local SETI checkout when source-file existence checks are required.

## Rebuild

```bash
python3 tools/build_seti_reference.py
```

The builder reads the current SETI packing input and does not modify the SETI
source tree.

## Validate

```bash
python3 tests/seti-reference-test.py
```

The test validates protocol shape, manifest coverage, source existence and a
current solver-ready geometry checks.
