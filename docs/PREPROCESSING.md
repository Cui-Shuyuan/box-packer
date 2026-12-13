# Preprocessing: raw mesh/polyline to packing primitives

The packer now has a standalone preprocessing mode:

```bash
./bin/cavity-packer \
  --preprocess \
  --input raw-input.json \
  --output runs/preprocess-demo \
  --preprocess-reference examples/current-input.json \
  --preprocess-tolerance 0.08
```

It writes:

- `preprocessed_input.json` — solver-compatible JSON with primitive geometry;
- `preprocess_report.json` — per-part conversion and comparison details.

## Mesh input

Raw mesh parts are accepted as:

```json
{
  "id": "box-a",
  "geometry": {
    "type": "mesh",
    "vertices": [[x,y,z], ...],
    "triangles": [[i,j,k], ...]
  }
}
```

The preprocessor computes an enclosing box. Small surface details such as
triangulation, shallow engraving, chamfers and small holes are intentionally not
represented as solver faces. The output is one `box` primitive, i.e. a semantic
six-face solid. The report records:

- input triangle count;
- bbox dimensions;
- mesh-volume / bbox-volume ratio;
- whether the AABB fallback is accepted as a box.

If the volume ratio is below `--preprocess-box-fill-ratio`, the conversion is
reported as `bbox_fallback`/not verified as a six-face box.

## Polygon input

Polyline rings are fitted to a sequence of line and circular-arc features within
`--preprocess-tolerance`. The output stays a `polygon_extrusion`, but gains a
`contour_features` object with schema `packing-contour-fit/v1`.

The report records:

- source vertex count;
- line/arc feature counts;
- primitive reduction ratio;
- maximum line/arc fit error;
- maximum source-point-to-fitted-profile deviation;
- bbox and area differences against an optional current-input reference.

Sharp polygon corners are split before arc fitting, so triangles/rectangles do
not become spurious circles. Dense curved contours become arc features instead.

## Difference against current input

Use `--preprocess-reference current-input.json` to compare the generated profile
against the current JSON. Matching parts are compared by:

- box dimensions;
- fitted-polygon bbox difference;
- fitted-polygon area difference;
- line/arc feature counts.

This preprocessing mode does not run the packer search.
