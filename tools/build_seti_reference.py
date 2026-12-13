#!/usr/bin/env python3
"""Build the canonical SETI packing-input reference and SCAD/source manifest."""
from __future__ import annotations
import argparse, json, os
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_SETI = Path("/mnt/d/3dprint/SETI")
DEFAULT_INPUT = DEFAULT_SETI / "design-v2/thin-sleeve-trial/fit-check/paper-single-stack-players-wider/input.json"
DEFAULT_OUT = ROOT / "examples" / "seti-reference"

BOARD_SOURCES = {
    "dual-layer-player-boards": ("player-boards/player-boards.scad", "single", "box", 4.5),
    "technology-board": ("technology-board/technology-board.scad", "profile", "outline", 4.25),
    "solar-system-folded-board": ("solar-system-board/solar-system-folded.scad", "profile", "outline", 4.25),
    "planet-board": ("planet-board/planet-board.scad", "profile", "outline", 4.25),
    "solar-system-jupiter-saturn": ("jupiter-saturn/jupiter-saturn-board.scad", "profile", "outline", 2.125),
    "outer-ring-quarter": ("outer-ring/outer-ring-quarter.scad", "profile", "outline", 2.125),
    "solar-system-mars": ("mars-belt/mars-belt-board.scad", "profile", "outline", 2.125),
    "alien-boards": ("alien-boards/alien-board.scad", "profile", "outline", 2.125),
    "starting-player-marker": ("starting-player/starting-player-marker.scad", "default", "outline", 2.125),
    "solar-system-inner": ("inner-system/inner-system-board.scad", "profile", "outline", 2.125),
    "gold-scoring-tiles": ("gold-scoring/gold-scoring-tile.scad", "profile", "outline", 2.125),
    "sun": ("sun/sun.scad", "default", "outer_envelope", 25.0),
}

CONTAINER_SOURCES = {
    "player-supply-boxes": {
        "type": "scad",
        "file": "design-v2/player-supply/player-supply-box.scad",
        "view": "closed",
        "extract": "closed_envelope",
    },
}

DETAIL_IGNORE = {
    "engraving_depth_below_mm": 0.5,
    "hole_diameter_below_mm": 2.0,
    "hole_area_below_mm2": 12.0,
    "groove_width_below_mm": 1.0,
    "chamfer_below_mm": 0.8,
    "additive_detail_policy": "keep_in_envelope",
}


def rel_source(part: dict, seti: Path, current_dir: Path) -> dict | None:
    raw = part.get("source_model")
    if not raw:
        return None
    text = str(raw).replace("\\", "/")
    if text.startswith("D:/3dprint/SETI/"):
        rel = text[len("D:/3dprint/SETI/"):]
    elif text.startswith("SETI/"):
        rel = text[len("SETI/"):]
    elif text.startswith("models/"):
        rel = str((current_dir / text).relative_to(seti)).replace("\\", "/")
    else:
        # Already relative to SETI, or an absolute path outside it.
        candidate = Path(text)
        if candidate.is_absolute():
            try:
                rel = str(candidate.relative_to(seti)).replace("\\", "/")
            except ValueError:
                return {"type": "external_path", "file": text}
        else:
            rel = text
    ext = Path(rel).suffix.lower()
    return {
        "type": "mesh" if ext == ".stl" else "scad",
        "file": rel,
        "extract": "closed_envelope",
    }


def source_for_part(part: dict, seti: Path, current_dir: Path) -> tuple[dict | None, dict]:
    pid = part["id"]
    geometry = part.get("geometry") or {}
    simplify = {
        "mode": "box" if geometry.get("type") == "box" else "outline",
        "tolerance_mm": 0.08 if geometry.get("type") != "box" else 0.0,
        "feature_filter": DETAIL_IGNORE,
    }
    if pid in BOARD_SOURCES:
        file, view, extract, height = BOARD_SOURCES[pid]
        src = {
            "type": "scad",
            "file": file,
            "view": view,
            "extract": extract,
            "height_mm": height,
        }
        if extract == "box":
            src["module"] = "PlayerBoardEnvelope"
            simplify = {"mode": "box", "box_fill_ratio": 0.9, "feature_filter": DETAIL_IGNORE}
        elif pid == "sun":
            simplify = {
                "mode": "auto",
                "preferred_envelope": "cylinder",
                "tolerance_mm": 0.2,
                "feature_filter": DETAIL_IGNORE,
            }
        return src, simplify
    if pid in CONTAINER_SOURCES:
        return dict(CONTAINER_SOURCES[pid]), {"mode": "box", "box_fill_ratio": 0.9,
                                               "feature_filter": DETAIL_IGNORE}
    src = rel_source(part, seti, current_dir)
    if src:
        return src, simplify
    return None, {"mode": "primitive", "feature_filter": DETAIL_IGNORE}


def role_for(part: dict) -> str:
    pid = part["id"]
    phase = part.get("phase")
    if phase == "adjustable_box":
        return "adjustable_container"
    if phase == "fixed_box":
        return "container"
    if pid == "sun":
        return "loose_component"
    if pid in {"rulebook", "expansion-rulebook", "species-rulebooks", "player-aids",
               "starting-player-marker", "gold-scoring-tiles"}:
        return "flat_component"
    return "board"


def geometry_dimensions(geometry: dict | None) -> dict | None:
    if not geometry:
        return None
    gtype = geometry.get("type")
    if gtype == "box":
        size = geometry.get("size_mm")
        return {"bbox_mm": size, "height_mm": size[2] if size else None}
    if gtype == "polygon_extrusion" and geometry.get("outer"):
        points = geometry["outer"]
        xs = [p[0] for p in points]
        ys = [p[1] for p in points]
        return {
            "bbox_mm": [max(xs) - min(xs), max(ys) - min(ys), geometry.get("height_mm")],
            "height_mm": geometry.get("height_mm"),
            "outer_vertex_count": len(points),
            "hole_count": len(geometry.get("holes") or []),
        }
    return None


def geometry_summary(part: dict) -> dict:
    g = part.get("geometry") or {}
    out = {"type": g.get("type")}
    if g.get("type") == "box":
        out["size_mm"] = g.get("size_mm")
        out["dimensions_mm"] = geometry_dimensions(g)
    elif g.get("type") == "polygon_extrusion":
        out["height_mm"] = g.get("height_mm")
        out["outer_vertex_count"] = len(g.get("outer") or [])
        out["hole_count"] = len(g.get("holes") or [])
        out["dimensions_mm"] = geometry_dimensions(g)
    if part.get("versions"):
        out["versions"] = [
            {"id": v.get("id"), "geometry_type": (v.get("geometry") or {}).get("type"),
             "size_mm": (v.get("geometry") or {}).get("size_mm"),
             "source": v.get("source"), "simplify": v.get("simplify"),
             "dimensions_mm": geometry_dimensions(v.get("geometry")),
             "declared_inner_size_mm": v.get("declared_inner_size_mm"),
             "declared_capacity_ml": v.get("declared_capacity_ml")}
            for v in part["versions"]
        ]
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seti-root", type=Path, default=DEFAULT_SETI)
    ap.add_argument("--input", type=Path, default=DEFAULT_INPUT)
    ap.add_argument("--output-dir", type=Path, default=DEFAULT_OUT)
    args = ap.parse_args()
    seti = args.seti_root.resolve()
    source = args.input.resolve()
    outdir = args.output_dir.resolve()
    raw = json.loads(source.read_text(encoding="utf-8"))
    current_dir = source.parent

    units = []
    manifest_parts = []
    missing_sources = []
    for original in raw["parts"]:
        part = json.loads(json.dumps(original, ensure_ascii=False))
        source_spec, simplify = source_for_part(part, seti, current_dir)
        if part.get("phase") == "adjustable_box":
            # Adjustable boxes are represented by their chosen versions.
            for version in part.get("versions", []):
                version_geometry = version.get("geometry") or {}
                version_source = version_geometry.get("source")
                if version_source:
                    vsrc = rel_source({"source_model": version_source}, seti, current_dir)
                    version["source"] = vsrc or {"type": "primitive"}
                    version["simplify"] = {"mode": "box", "box_fill_ratio": 0.9,
                                           "feature_filter": DETAIL_IGNORE}
        unit = {
            "id": part["id"],
            "name": part.get("name", part["id"]),
            "role": role_for(part),
            "quantity": part.get("quantity"),
            "phase": part.get("phase"),
            "group": part.get("group", ""),
        }
        if source_spec:
            unit["source"] = source_spec
        unit["simplify"] = simplify
        # Keep the current solver-ready geometry as the preprocessed baseline.
        if part.get("geometry") is not None:
            unit["geometry"] = part["geometry"]
        if part.get("versions") is not None:
            unit["versions"] = part.get("versions")
        # Preserve solver semantics and audit metadata.
        for key in ("angles_deg", "allow_flip", "floor_only", "down_faces",
                    "orientation_mode", "adjustable", "inventory_classes",
                    "representation", "representation_note", "declared_contents",
                    "declared_contents_per_box", "source_model",
                    "container_representation", "original_layout_ids",
                    "original_layout_id", "assembly_note"):
            if key in part:
                unit[key] = part[key]
        units.append(unit)

        if source_spec and source_spec.get("file") and source_spec.get("type") in {"scad", "mesh"}:
            if not (seti / source_spec["file"]).is_file():
                missing_sources.append({"id": part["id"], "file": source_spec["file"]})
        manifest_parts.append({
            "id": part["id"],
            "role": unit["role"],
            "quantity": unit["quantity"],
            "phase": unit["phase"],
            "source": source_spec or {"type": "primitive"},
            "simplify": simplify,
            "geometry": geometry_summary(part),
        })

    standard = {
        "schema": "cavity-packer-packing-input/v1",
        "game": "SETI",
        "units": "mm",
        "input_version": "seti-standard-input-20261213",
        "source_root": str(seti),
        "source": raw.get("source", {}),
        "inventory_summary": raw.get("inventory_summary", {}),
        "inventory_coverage": raw.get("inventory_coverage", {}),
        "quantity_warnings": raw.get("quantity_warnings", []),
        "limitations": raw.get("limitations", []),
        "box": raw["box"],
        "search": raw.get("search", {}),
        "manifest": "part_manifest.json",
        "parts": units,
        "local_repack_assumptions": raw.get("local_repack_assumptions"),
        "clip_split": raw.get("clip_split"),
    }
    manifest = {
        "schema": "cavity-packer-part-manifest/v1",
        "game": "SETI",
        "units": "mm",
        "source_root": str(seti),
        "description": "One entry per packing unit: containers, boards, loose components and fixed flat components.",
        "source_input": str(source),
        "parts": manifest_parts,
        "missing_sources": missing_sources,
    }
    outdir.mkdir(parents=True, exist_ok=True)
    (outdir / "packing_input.json").write_text(
        json.dumps(standard, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (outdir / "part_manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({
        "parts": len(units),
        "manifest_parts": len(manifest_parts),
        "missing_sources": missing_sources,
        "output": str(outdir),
    }, ensure_ascii=False, indent=2))
    return 1 if missing_sources else 0


if __name__ == "__main__":
    raise SystemExit(main())
