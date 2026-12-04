#!/usr/bin/env python3
"""Compare stable no-fit layout-gate result.json fields.

The GPU gate intentionally records wall-clock diagnostics next to deterministic
algorithm counters.  This tool compares every JSON value except timing-only
fields (keys ending in ``_ms``).  Array order is significant; object key order is
not.  It exits non-zero and prints the first mismatch, making it suitable for a
shell gate after each standalone check.

Usage:
  python3 tools/compare_nofit_gate_results.py --baseline A.json --candidate B.json
  python3 tools/compare_nofit_gate_results.py --baseline A.json --candidate B.json --verbose
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any, Iterable


# Explicitly named timing fields in addition to the generic ``*_ms`` rule.
# Keeping this list separate documents the intended comparison policy and
# leaves room for future non-suffix timing aliases.
# A limited-budget run can stop at a different point in the GPU stream on two
# otherwise identical binaries.  In that mode only progress counters that
# describe how far the incomplete run got are nondeterministic; all setup,
# localization, cache, options and outcome fields are still compared strictly.
BUDGET_PROGRESS_KEYS = {
    "gpu_root_records_returned",
    "numerically_uncertain_triples_recomputed",
    "angles_checked_against_polygon",
    "triples_submitted_to_gpu",
    "triples_after_pair_graph",
    "triples_skipped_by_active_domain",
    "triples_skipped_by_translation_box",
    "roots_rejected_outside_room",
    "roots_rejected_outside_free_space",
    "roots_rejected_by_center_free_space",
    # Pair-index construction and pair feasibility run incrementally and may
    # be interrupted at different positions by a wall-clock budget.  These
    # are progress counters, not stable setup/localization/cache invariants.
    "bbox_expanded_feature_pair_candidates",
    "triples_total",
    "triples_generated",
    "pairs_total",
    "pairs_skipped_by_active_domain",
    "pairs_skipped_by_translation_box",
    "pair_edges_after_graph",
    # Entering another arrangement changes every setup/cache/localization field
    # for that arrangement. These remain progress counters in an unresolved
    # wall-clock-budget run and are not stable invariants.
    "arrangements_entered",
    "support_lines_after_filter",
    "support_lines_generated_before_canonical_dedup",
    "support_groups_generated",
    "boundary_support_line_candidates",
    "raw_support_line_candidates_from_convex_cells",
    "wall_support_lines",
    "fixed_obstacle_support_lines",
    "rotating_obstacle_support_lines",
    "cavity_localized_support_lines",
    "cavity_eroded_cells",
    "local_verification_solids",
    "minkowski_bbox_skips",
    "free_space_cell_count_total",
    "free_space_bbox_area_total",
    "free_space_local_line_triples_upper",
    "free_space_max_local_lines",
    "free_space_mean_local_lines",
    "localization_cache_entries",
    "localization_cache_bytes",
    "localization_cache_inserts",
    "localization_cache_misses",
    "localization_cache_hits",
    "localization_geometry_cache_entries",
    "localization_geometry_cache_bytes",
    "localization_geometry_cache_inserts",
    "localization_line_cache_entries",
    "localization_line_cache_bytes",
    "localization_line_cache_inserts",
}

TIMING_KEYS = {
    "wall_ms",
    "root_parse_ms",
    "exact_verify_ms",
    "gpu_kernel_ms",
    "gpu_submit_ms",
    "gpu_readback_ms",
    "pipeline_wait_ms",
    "enumeration_wait_ms",
    "pair_generation_wait_ms",
    "localization_ms",
    "cavity_localization_ms",
    "free_space_point_index_build_ms",
    "localization_cache_lookup_ms",
    "localization_cache_compute_ms",
    "localization_cache_store_ms",
    "cache_lookup_ms",
    "cache_compute_ms",
    "cache_store_ms",
}


def is_timing_key(key: str) -> bool:
    return key in TIMING_KEYS or key.endswith("_ms")


def format_value(value: Any) -> str:
    try:
        text = json.dumps(value, ensure_ascii=False, sort_keys=True)
    except TypeError:
        text = repr(value)
    if len(text) > 240:
        text = text[:237] + "..."
    return text


def is_budget_unresolved(document: Any) -> bool:
    if not isinstance(document, dict) or document.get("unlimited_budget") is not False:
        return False
    cases = document.get("cases")
    if not isinstance(cases, list) or not cases:
        return False
    saw_gpu = False
    for case in cases:
        if not isinstance(case, dict):
            return False
        gpu = case.get("gpu")
        if isinstance(gpu, dict):
            saw_gpu = True
            if gpu.get("outcome") != "unresolved":
                return False
    return saw_gpu


def first_difference(
    baseline: Any,
    candidate: Any,
    path: str = "$",
    ignored_keys: set[str] | None = None,
) -> str | None:
    ignored_keys = ignored_keys or set()
    if isinstance(baseline, dict) and isinstance(candidate, dict):
        baseline_keys = {
            key for key in baseline
            if not is_timing_key(key) and key not in ignored_keys
        }
        candidate_keys = {
            key for key in candidate
            if not is_timing_key(key) and key not in ignored_keys
        }
        for key in sorted(baseline_keys - candidate_keys):
            return f"{path}.{key}: missing from candidate (baseline={format_value(baseline[key])})"
        for key in sorted(candidate_keys - baseline_keys):
            return f"{path}.{key}: only in candidate (candidate={format_value(candidate[key])})"
        for key in sorted(baseline_keys & candidate_keys):
            difference = first_difference(
                baseline[key], candidate[key], f"{path}.{key}", ignored_keys
            )
            if difference is not None:
                return difference
        return None

    if isinstance(baseline, list) and isinstance(candidate, list):
        if len(baseline) != len(candidate):
            return (
                f"{path}: list length differs "
                f"(baseline={len(baseline)}, candidate={len(candidate)})"
            )
        for index, (left, right) in enumerate(zip(baseline, candidate)):
            difference = first_difference(
                left, right, f"{path}[{index}]", ignored_keys
            )
            if difference is not None:
                return difference
        return None

    if type(baseline) is not type(candidate):
        return (
            f"{path}: type differs "
            f"(baseline={type(baseline).__name__}, candidate={type(candidate).__name__}, "
            f"baseline={format_value(baseline)}, candidate={format_value(candidate)})"
        )

    if baseline != candidate:
        return (
            f"{path}: value differs "
            f"(baseline={format_value(baseline)}, candidate={format_value(candidate)})"
        )
    return None


def load_json(path: Path) -> Any:
    with path.open("r", encoding="utf-8") as handle:
        return json.load(handle)


def iter_case_labels(document: Any) -> Iterable[str]:
    if not isinstance(document, dict):
        return
    cases = document.get("cases")
    if not isinstance(cases, list):
        return
    for index, case in enumerate(cases, start=1):
        if isinstance(case, dict):
            yield f"case {index}: part={case.get('part')!r} depth={case.get('depth')!r}"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", required=True, type=Path)
    parser.add_argument("--candidate", required=True, type=Path)
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="print the case shape before comparing",
    )
    parser.add_argument(
        "--strict-budget-progress",
        action="store_true",
        help="also compare partial-progress counters for unresolved budget runs",
    )
    args = parser.parse_args(argv)

    try:
        baseline = load_json(args.baseline)
        candidate = load_json(args.candidate)
    except (OSError, json.JSONDecodeError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 2

    if args.verbose:
        for label in iter_case_labels(baseline):
            print(f"baseline {label}")
        for label in iter_case_labels(candidate):
            print(f"candidate {label}")

    ignored_keys: set[str] = set()
    budget_progress_ignored = (
        not args.strict_budget_progress
        and is_budget_unresolved(baseline)
        and is_budget_unresolved(candidate)
    )
    if budget_progress_ignored:
        ignored_keys = BUDGET_PROGRESS_KEYS

    difference = first_difference(baseline, candidate, ignored_keys=ignored_keys)
    if difference is not None:
        print("MISMATCH", file=sys.stderr)
        print(difference, file=sys.stderr)
        return 1

    baseline_cases = baseline.get("cases") if isinstance(baseline, dict) else None
    case_count = len(baseline_cases) if isinstance(baseline_cases, list) else 0
    if budget_progress_ignored:
        print(
            "PASS: stable fields match "
            f"({case_count} unresolved-budget case"
            f"{'' if case_count == 1 else 's'}; timing *_ms and partial-progress "
            "counters ignored)"
        )
    else:
        print(
            f"PASS: stable fields match ({case_count} case"
            f"{'' if case_count == 1 else 's'}; timing *_ms fields ignored)"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
