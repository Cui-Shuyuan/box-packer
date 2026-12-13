#!/usr/bin/env python3
"""Build a grouped SETI input from the current thin-sleeve/manual packing model.

Groups are limited to the physical stacks confirmed by:
  design-v2/thin-sleeve-trial/fit-check/paper-single-stack-players-wider/assembly-exploded.scad

The top paper assembly (Layer7 folded solar board + Layer8 rules/aids) is a
fixed, non-backtrackable assembly.  The search volume is therefore capped at
its bottom z (66.95 mm); the fixed assembly itself is described in metadata and
is added back for preview/verification outside the search.
"""
from __future__ import annotations
import argparse, copy, json, os, sys

DEFAULT_INPUT = os.environ.get(
    "SETI_INPUT",
    "SETI/design-v2/thin-sleeve-trial/fit-check/paper-single-stack-players-wider/input.json",
)

# Search flags required by the face-tiling geometric mode.  These mirror the
# settings that have been used for the 358x248x70 SETI experiments.
SEARCH = {
    "threads": 8,
    "allow_layers": True,
    "min_contact_faces": 3,
    "contact_tol_mm": 2.0,
    "min_down_face_area_mm2": 100.0,
    "min_support_overlap_ratio": 0.1,
    "rank_wide_side_contacts": True,
    "max_anchor_faces_per_part": 6,
    "first_solution_only": True,
    "fitted_contact_bands": True,
    "rectangular_cavity_filter": True,
    "geometric_packing": True,
    "batch_by_part": True,
    "nominal_three_contacts": True,
    "time_budget_sec": 60.0,
    "beam_width": 24,
    "max_candidates_per_state": 24,
    "probe_candidates": 6,
    "probe_shortlist": 4,
    "memory_budget_mb": 2048,
}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--input", default=DEFAULT_INPUT)
    ap.add_argument("--output", required=True)
    args = ap.parse_args()

    src = json.load(open(args.input))
    parts = src["parts"]
    by_id = {p["id"]: p for p in parts}

    fixed_members = [
        "solar-system-folded-board",
        "rulebook",
        "expansion-rulebook",
        "species-rulebooks",
        "player-aids",
    ]
    # Stack groups confirmed by the manual assembly.
    stack_groups = [
        {
            "id": "group-player-boards",
            "source": "dual-layer-player-boards",
            "count": 4,
            "height_mm": 18.0,
            "note": "Layer5: four player boards aligned and stacked",
        },
        {
            "id": "group-alien-boards",
            "source": "alien-boards",
            "count": 8,
            "height_mm": 17.0,
            "note": "Layer5: eight alien boards aligned and stacked",
        },
        {
            "id": "group-outer-ring-quarters",
            "source": "outer-ring-quarter",
            "count": 4,
            "height_mm": 8.5,
            "note": "Layer3: four outer-ring quarters aligned and stacked",
        },
    ]

    missing = [x for x in fixed_members + [g["source"] for g in stack_groups]
               if x not in by_id]
    if missing:
        raise SystemExit("missing expected part ids: " + ", ".join(missing))

    # Validate source quantities against the groups we are about to create.
    for g in stack_groups:
        srcp = by_id[g["source"]]
        if int(srcp.get("quantity", 0)) != g["count"]:
            raise SystemExit(f"{g['source']} quantity {srcp.get('quantity')} != {g['count']}")

    fixed_quantities = {}
    for pid in fixed_members:
        fixed_quantities[pid] = int(by_id[pid].get("quantity", 0))

    remove_ids = set(fixed_members) | {g["source"] for g in stack_groups}
    new_parts = [p for p in parts if p["id"] not in remove_ids]

    for g in stack_groups:
        p = copy.deepcopy(by_id[g["source"]])
        p["id"] = g["id"]
        p["quantity"] = 1
        p["name"] = g["id"]
        p["geometry"] = copy.deepcopy(p["geometry"])
        p["geometry"]["height_mm"] = float(g["height_mm"])
        p["group_source_id"] = g["source"]
        p["group_member_quantity"] = g["count"]
        p["group_stack_height_mm"] = float(g["height_mm"])
        p["group_internal_layout"] = "same_xy_same_yaw"
        p["group_note"] = g["note"]
        # These metadata keys are informational only; the solver ignores them.
        p.pop("scad_modules", None)
        new_parts.append(p)

    # face_tiling requires exactly one fixed geometry per type.  The manual
    # model has one adjustable data box; freeze the actual version used by the
    # manual packed scheme (combined-data-100ml).
    flattened = []
    for p in new_parts:
        if p.get("versions"):
            versions = p["versions"]
            if not versions:
                raise SystemExit(f"part {p['id']} has no versions")
            chosen = versions[0]
            # Prefer the version used by the manual assembly if the input
            # declares one.
            for v in versions:
                if v.get("id") == "combined-data-100ml":
                    chosen = v
                    break
            g = copy.deepcopy(chosen.get("geometry"))
            if not g:
                raise SystemExit(f"part {p['id']} selected version has no geometry")
            q = copy.deepcopy(p)
            q["geometry"] = g
            q.pop("versions", None)
            q.pop("adjustable", None)
            q["fixed_version_id"] = chosen.get("id", "selected-version")
            if q.get("phase") == "adjustable_box":
                q["phase"] = "fixed_box"
            flattened.append(q)
        else:
            flattened.append(p)
    new_parts = flattened

    # Top fixed assembly occupies z=66.95..75.2 and is NOT a search variable.
    # The search volume below it is 66.95 mm high.
    effective_z = 66.95
    box = copy.deepcopy(src["box"])
    box["inner_size_mm"] = [float(src["box"]["inner_size_mm"][0]),
                            float(src["box"]["inner_size_mm"][1]),
                            effective_z]
    box["max_lid_mm"] = 0.0

    out = copy.deepcopy(src)
    out["box"] = box
    out["search"] = dict(SEARCH)
    out["parts"] = new_parts
    out["grouping"] = {
        "schema": "seti-packing-groups/v1",
        "source_input": args.input,
        "source_manual_assembly": "design-v2/thin-sleeve-trial/fit-check/paper-single-stack-players-wider/assembly-exploded.scad",
        "physical_box_inner_mm": [358.0, 248.0, 70.0],
        "search_volume_z_mm": effective_z,
        "fixed_assembly": {
            "id": "top-paper-fixed-assembly",
            "fixed_pose": True,
            "logical_layer": "Layer7 folded board + Layer8 paper",
            "members": [{"type_id": k, "quantity": v} for k, v in fixed_quantities.items()],
            "world_xy_envelope_mm": [1.35, 3.65, 356.35, 247.25],
            "world_z_bottom_mm": 66.95,
            "world_z_top_mm": 75.2,
            "note": "Fixed in the manual scheme; add to preview/verification outside the search variable set.",
        },
        "movable_stack_groups": stack_groups,
    }

    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    json.dump(out, open(args.output, "w"), indent=2)

    original_units = sum(int(p.get("quantity", 0)) for p in parts)
    grouped_units = sum(int(p.get("quantity", 0)) for p in new_parts)
    fixed_units = sum(fixed_quantities.values())
    print(f"wrote {args.output}")
    print(f"types: {len(parts)} -> {len(new_parts)}")
    print(f"physical parts: {original_units}; packing units: {grouped_units} movable + 1 fixed top assembly = {grouped_units + 1}")
    print(f"fixed top assembly contains {fixed_units} physical items; movable groups replace 16 physical items with 3 units")
    print("fixed assembly:", fixed_quantities)
    for g in stack_groups:
        print(f"group {g['id']}: {g['count']} -> 1, height {g['height_mm']} mm")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
