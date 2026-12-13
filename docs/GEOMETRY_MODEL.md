# Geometry model: authoritative line/arc profiles

## Representation

`curve_geom::Profile` is the authoritative 2D geometry:

- outer ring and zero or more hole rings;
- each ring is a closed sequence of `Line` or `Arc` edges;
- arcs carry center, radius, start angle and signed sweep.

The `Poly::outer` and `Poly::holes` point arrays are **derived data**. They are
generated from the curve profile at `curve_mesh_tolerance_mm` (currently
0.05 mm) for bounding boxes, legacy caches and preview/accelerations. They are
not the final collision or support geometry.

## Curve-aware operations

`src/curve_geometry.hpp` provides:

- exact profile area by the line/arc Green's-theorem integral;
- exact arc-aware bounding boxes;
- point-in-profile and boundary classification;
- line/line, line/arc and arc/arc intersection;
- conservative overlap and containment predicates;
- support/intersection area using analytic line/arc vertical slabs;
- translation-configuration-space collision intervals and supported intervals.

`Model::fits()` uses these predicates for final collision, bounds and support
checks. `collision_free_ranges()` uses curve translation intervals instead of
the old polygon sweep. Curve arc/circle contacts feed the existing typed
line/arc/circle candidate equations.

## Derived point-cache policy

The point cache may be used only where an algorithm is a broad phase or a
conservative acceleration step. If an optional backend still fundamentally
requires monotone polygon sections, it must reject arc profiles instead of
silently mixing representations. Current examples of such optional backends:

- GPU candidate validation;
- exact no-fit cavity pruning;
- box AABB lookahead pruning;
- polynomial collision profiles (disabled automatically for arc profiles).

Cavity inner-rectangle covers are generated from curve horizontal intervals,
not from chord polygons.

## Persistence

Face-tiling JSON tile encoding includes a `curve_profile` object
(`curve-profile/v1`) with the exact line/arc edges. Legacy checkpoints without
this field are upgraded conservatively to a line-only curve profile. Binary
FACECP checkpoints reconstruct candidate geometry from the source form and
preserved profile pose, so arcs are retained.

## Tests

- `tests/curve-geometry.py`: standalone area, bbox, point-in, collision,
  support-area and translation-interval tests.
- `tests/curve-cli.py`: end-to-end arc packing, curve metadata and
  checkpoint/resume regression.
- `tools/curve_geometry_ab.py`: A/B runner for the archived polyline baseline
  versus the curve kernel.
