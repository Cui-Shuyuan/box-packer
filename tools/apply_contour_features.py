#!/usr/bin/env python3
"""Attach extracted contour features to a packer input JSON.

The extractor (extract_contour_features.py) is an offline analysis step.  This
tool copies its line/arc/circle annotations into each polygon_extrusion's
optional `contour_features` object.  The solver still uses the original
outer/holes arrays for every collision, bounds, and support decision.

Example:
  python3 tools/apply_contour_features.py \
    --input runs/takeover-ab-20261202/anchors_all/input.json \
    --features runs/contour-feature-sweep/v3_features_tol_0.10.json \
    --output runs/takeover-ab-20261202/anchors_all/input_features.json
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--features", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument(
        "--require-all-polygons",
        action="store_true",
        help="fail if a polygon_extrusion has no matching feature part",
    )
    args = parser.parse_args()

    source = json.loads(args.input.read_text(encoding="utf8"))
    extracted = json.loads(args.features.read_text(encoding="utf8"))
    if source.get("parts") is None:
        raise SystemExit("input has no parts array")
    if extracted.get("schema") != "seti-contour-features/v1":
        raise SystemExit(
            f"unsupported features schema {extracted.get('schema')!r}; "
            "expected seti-contour-features/v1"
        )

    params = extracted.get("parameters", {})
    tolerance = float(params.get("tolerance_mm", 0.0))
    by_id: dict[str, list[dict[str, Any]]] = {}
    for feature_part in extracted.get("parts", []):
        part_id = str(feature_part.get("id", ""))
        rings = feature_part.get("rings", [])
        if not part_id or not isinstance(rings, list):
            raise SystemExit(f"malformed extracted feature part {part_id!r}")
        by_id[part_id] = rings

    attached = 0
    total_features = 0
    missing: list[str] = []
    for part in source.get("parts", []):
        geom = part.get("geometry")
        if not isinstance(geom, dict) or geom.get("type") != "polygon_extrusion":
            continue
        part_id = str(part.get("id", ""))
        rings = by_id.get(part_id)
        if rings is None:
            missing.append(part_id)
            continue
        geom["contour_features"] = {
            "schema": extracted["schema"],
            "source_input": extracted.get("source_input", ""),
            "tolerance_mm": tolerance,
            "rings": rings,
        }
        attached += 1
        total_features += sum(len(r.get("features", [])) for r in rings)

    if args.require_all_polygons and missing:
        raise SystemExit("missing extracted features for polygon parts: " + ", ".join(missing))

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(source, ensure_ascii=False, indent=2) + "\n", encoding="utf8")
    print(
        json.dumps(
            {
                "output": str(args.output),
                "polygon_parts_with_features": attached,
                "features_attached": total_features,
                "missing_polygon_parts": missing,
                "tolerance_mm": tolerance,
            },
            ensure_ascii=False,
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
