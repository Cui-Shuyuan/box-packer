# Geometry model: authoritative line/arc profiles

## Representation

`curve_geom::Profile` is the authoritative 2D geometry:

- outer ring and zero or more hole rings;
- each ring is a closed sequence of `Line` or `Arc` edges;
- arcs carry center, radius, start angle and signed sweep.

The `Poly::outer` and `Poly::holes` point arrays are **derived data**. They are
generated from the curve profile at `curve_mesh_tolerance_mm` (currently
0.05 mm) for bounding boxes, acceleration caches and previews. They are not
the final collision or support geometry.

## Curve-aware operations

`src/curve_geometry.hpp` provides:

- exact profile area by the line/arc Green's-theorem integral;
- exact arc-aware bounding boxes;
- point-in-profile and boundary classification;
- line/line, line/arc and arc/arc intersection;
- conservative overlap and containment predicates;
- support/intersection area using analytic line/arc vertical slabs;
- translation-configuration-space collision intervals and supported intervals.

The standard search uses these predicates for final collision and bounds
checks. Candidate generation uses the same authoritative profile for contact
witnesses; derived point rings are never used as collision truth.

## Derived point-cache policy

The point cache may be used only where an algorithm is a broad phase or a
conservative acceleration step. Exact final collision, bounds and contact
decisions use the line/arc profile. Arc profiles are never silently converted
to a line-only representation for final validation.

## Tests

- `tests/curve-geometry.py` and `tests/curve-geometry.cpp`: standalone area,
  bbox, point-in, collision, support-area, translation-interval and metric
  intersection-tolerance tests.
- `tests/contact-tolerance.cpp`: fast and reference contact paths agree on
  metric contact tolerances.
