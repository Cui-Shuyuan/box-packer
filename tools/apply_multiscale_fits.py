#!/usr/bin/env python3
"""Attach multiscale fitted line/arc/circle candidates to a packer input JSON.

The exact geometry.outer/holes arrays are never changed.  Fitted primitives are
stored under geometry.contour_features, grouped by their source ring.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--fits-dir", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--tolerance-mm", type=float, default=0.0)
    parser.add_argument("--enable-search", action="store_true")
    args = parser.parse_args()

    source = json.loads(args.input.read_text(encoding="utf8"))
    attached_parts = 0
    attached_features = 0
    attached_centers = 0

    for part in source.get("parts", []):
        geom = part.get("geometry")
        if not isinstance(geom, dict) or geom.get("type") != "polygon_extrusion":
            continue
        part_id = str(part.get("id", ""))
        fit_path = args.fits_dir / f"{part_id}.json"
        if not fit_path.exists():
            raise SystemExit(f"missing fit file for polygon part {part_id}: {fit_path}")
        fit = json.loads(fit_path.read_text(encoding="utf8"))
        if fit.get("part") != part_id:
            raise SystemExit(f"fit file part mismatch for {part_id}: {fit.get('part')}")

        rings: dict[str, list[dict[str, Any]]] = {}
        for primitive in fit.get("primitives", []):
            ring = str(primitive.get("ring", "outer"))
            item = {k: v for k, v in primitive.items()
                    if k not in ("effective_tolerance_mm",)}
            item["candidate_anchor"] = True
            item.setdefault("max_error_mm", 0.0)
            rings.setdefault(ring, []).append(item)
            if item.get("type") in ("arc", "circle"):
                attached_centers += 1

        ordered_rings = []
        if "outer" in rings:
            ordered_rings.append({"ring": "outer", "features": rings.pop("outer")})
        for ring_name in sorted(rings, key=lambda name: (
                0, int(name[4:])) if name.startswith("hole") else (1, name)):
            ordered_rings.append({"ring": ring_name, "features": rings[ring_name]})
        if not ordered_rings:
            raise SystemExit(f"fit file for {part_id} has no outer primitives")

        geom["contour_features"] = {
            "schema": "seti-contour-features/v1",
            "source": "multiscale-contour-fit/v1",
            "tolerance_mm": args.tolerance_mm,
            "fidelity": fit.get("parameters", {}).get("fidelity"),
            "rings": ordered_rings,
        }
        attached_parts += 1
        attached_features += sum(len(r["features"]) for r in ordered_rings)

    if args.enable_search:
        search = source.setdefault("search", {})
        search["use_contour_features"] = True
        # The fitter already selected major primitives.  Do not re-apply the
        # old 5mm/2mm filters inside Model::feature_anchor_faces().
        search["contour_anchor_min_length_mm"] = 0.0
        search["contour_arc_candidate_min_length_mm"] = 0.0
        search["contour_arc_candidate_min_radius_mm"] = 0.0
        search["contour_arc_tangent_samples"] = 8
        search["contour_circle_tangent_samples"] = 8
        search["contour_circle_contacts"] = True

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(source, ensure_ascii=False, indent=2) + "\n", encoding="utf8")
    print(json.dumps({
        "output": str(args.output),
        "polygon_parts_with_fits": attached_parts,
        "features_attached": attached_features,
        "arc_circle_centers_attached": attached_centers,
        "search_enabled": args.enable_search,
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
