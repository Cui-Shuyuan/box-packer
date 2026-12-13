#!/usr/bin/env python3
"""Acceptance tests for the unified face-layout-poses/v1 search seed."""
import json
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SCRATCH = ROOT / ".build-tmp"


def solve(binary, problem, name, seed=None, seconds=3, improve=False):
    output = SCRATCH / "layout-seed" / name
    if output.exists():
        import shutil
        shutil.rmtree(output)
    output.mkdir(parents=True)
    source = output / "input.json"
    source.write_text(json.dumps(problem), encoding="utf-8")
    command = [
        str(binary), "--input", str(source), "--output", str(output),
        "--face-tiling", "--contact-groups", "--no-checkpoint",
        "--threads", "1", "--time", str(seconds), "--no-scad",
    ]
    if improve:
        command.append("--improve-after-solution")
    if seed is not None:
        seed_path = output / "seed.json"
        if isinstance(seed, Path):
            seed_path = seed
        else:
            seed_path.write_text(json.dumps(seed), encoding="utf-8")
        command += ["--layout-seed", str(seed_path)]
    completed = subprocess.run(command, capture_output=True, text=True, timeout=40)
    result_path = output / "result.json"
    result = json.loads(result_path.read_text(encoding="utf-8")) if result_path.exists() else None
    return completed, result


def pose_key(placement):
    return (
        placement.get("type_id"),
        tuple(round(v, 6) for v in placement.get("position_mm", [])),
        placement.get("form_index"),
        round(placement.get("rotation_deg", 0.0), 6),
        round(placement.get("z_mm", 0.0), 6),
    )


def solution_keys(result):
    return [[pose_key(part) for part in layout] for layout in result["solutions"]]


def one_box_problem():
    return {
        "box": {"inner_size_mm": [30, 30, 30], "max_lid_mm": 10},
        "search": {
            "allow_layers": True,
            "min_contact_faces": 3,
            "first_solution_only": True,
            "max_anchor_faces_per_part": 6,
            "geometric_packing": True,
            "nominal_three_contacts": True,
            "batch_by_part": True,
            "fitted_contact_bands": True,
            "contact_tol_mm": 2,
            "rectangular_cavity_filter": True,
        },
        "parts": [{
            "id": "only", "phase": "fixed_box", "quantity": 1,
            "geometry": {"type": "box", "size_mm": [10, 10, 10]},
        }],
    }


def two_box_problem():
    problem = one_box_problem()
    problem["parts"] = [
        {"id": "a", "phase": "fixed_box", "quantity": 1,
         "geometry": {"type": "box", "size_mm": [10, 10, 10]}},
        {"id": "b", "phase": "fixed_box", "quantity": 1,
         "geometry": {"type": "box", "size_mm": [8, 8, 8]}},
    ]
    return problem


def expect_invalid(binary, problem, name, seed, needle):
    completed, _ = solve(binary, problem, name, seed=seed, seconds=1)
    assert completed.returncode != 0, (name, completed.stdout, completed.stderr)
    assert needle in completed.stderr, (name, completed.stderr)
    return completed.stderr.strip().splitlines()[-1]


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("binary", nargs="?", type=Path,
                        default=ROOT / "bin" / "cavity-packer")
    binary = parser.parse_args().binary.resolve()
    SCRATCH.mkdir(exist_ok=True)

    problem = one_box_problem()
    empty = {"schema": "face-layout-poses/v1", "placements": []}
    default_done, default_result = solve(binary, problem, "default-empty", seconds=3)
    explicit_done, explicit_result = solve(binary, problem, "explicit-empty", seed=empty, seconds=3)
    assert default_done.returncode == 0, default_done.stderr
    assert explicit_done.returncode == 0, explicit_done.stderr
    assert default_result["layout_graph_search"]["start"] == "empty_box"
    assert explicit_result["layout_graph_search"]["start"] == "explicit_empty_layout"
    assert solution_keys(default_result) == solution_keys(explicit_result)

    # A complete seed is vertically dropped and becomes the first incumbent;
    # the search must not reject it merely because it started floating.
    floating_complete = {
        "schema": "face-layout-poses/v1",
        "placements": [{"type_id": "only", "form_index": 0,
                        "rotation_deg": 0, "position_mm": [0, 0, 5]}],
    }
    done, result = solve(binary, problem, "complete-seed", seed=floating_complete)
    assert done.returncode == 0, done.stderr
    graph = result["layout_graph_search"]
    assert graph["start"] == "layout_seed" and graph["start_parts"] == 1, graph
    assert result["solutions"], result
    assert abs(result["solutions"][0][0]["z_mm"]) <= 1e-6, result["solutions"]
    assert result["solution_heights_mm"] == [10], result["solution_heights_mm"]

    # The complete seed path also supports the explicit post-solution mode.
    done, improved = solve(binary, problem, "complete-seed-improve",
                           seed=floating_complete, seconds=2, improve=True)
    assert done.returncode == 0, done.stderr
    assert improved["solutions"], improved
    assert improved["status"] == "zero_lid_reached", improved["status"]
    assert improved["layout_graph_search"]["expanded_tasks"] == 0, improved["layout_graph_search"]
    assert improved["layout_graph_search"]["lid_improvements"], improved

    # Two equally tall stacks require changing at least two poses before the
    # complete layout can improve. All four pieces must be present at the start.
    stacks = one_box_problem()
    stacks["box"] = {"inner_size_mm": [24, 24, 6], "max_lid_mm": 6}
    # This scenario tests seed-to-seed local improvement.  Under the default
    # hard-prune policy a complete incumbent is immediately obsolete; disable
    # it here so the legacy repair path is exercised explicitly.
    stacks["search"]["layout_graph_hard_height_prune"] = False
    stacks["parts"][0]["quantity"] = 4
    stacks["parts"][0]["geometry"]["size_mm"] = [6, 6, 6]
    stack_seed = {"schema": "face-layout-poses/v1", "placements": [
        {"type_id": "only", "form_index": 0, "rotation_deg": 0, "position_mm": [x, 0, z]}
        for x in (0, 6) for z in (0, 6)
    ]}
    done, compacted = solve(binary, stacks, "complete-seed-two-stacks",
                            seed=stack_seed, seconds=4, improve=True)
    assert done.returncode == 0, done.stderr
    graph = compacted["layout_graph_search"]
    assert graph["start_parts"] == 4 and graph["single_step_remove_edges"] > 0, graph
    assert compacted["status"] == "zero_lid_reached", compacted["status"]
    assert [row["lid_lift_mm"] for row in graph["lid_improvements"]] == [6, 0], graph["lid_improvements"]

    # A hand-authored partial seed may be dangling and still accepts new parts.
    partial = {
        "schema": "face-layout-poses/v1",
        "placements": [{"type_id": "a", "form_index": 0,
                        "rotation_deg": 0, "position_mm": [0, 0, 5]}],
    }
    done, result = solve(binary, two_box_problem(), "partial-seed", seed=partial, seconds=4)
    assert done.returncode == 0, done.stderr
    graph = result["layout_graph_search"]
    assert graph["start"] == "layout_seed" and graph["start_parts"] == 1, graph
    assert result["max_placed"] == 2, result
    assert result["solutions"], result
    assert graph["single_step_add_edges"] > 0, graph

    # Failure modes must name the specific invalid placement.
    invalid_cases = [
        ("inventory", {"schema": "face-layout-poses/v1", "placements": [
            {"type_id": "only", "form_index": 0, "rotation_deg": 0, "position_mm": [0, 0, 0]},
            {"type_id": "only", "form_index": 0, "rotation_deg": 0, "position_mm": [20, 0, 0]},
        ]}, "exceeds inventory quantity"),
        ("bounds", {"schema": "face-layout-poses/v1", "placements": [
            {"type_id": "only", "form_index": 0, "rotation_deg": 0, "position_mm": [100, 0, 0]},
        ]}, "failed exact bounds/collision/orientation validation"),
        ("height", {"schema": "face-layout-poses/v1", "placements": [
            {"type_id": "only", "form_index": 0, "rotation_deg": 0,
             "position_mm": [0, 0, 0], "height_mm": 11},
        ]}, "height_mm does not match"),
        ("unknown", {"schema": "face-layout-poses/v1", "placements": [
            {"type_id": "not-in-input", "form_index": 0, "rotation_deg": 0,
             "position_mm": [0, 0, 0]},
        ]}, "unknown part"),
        ("schema", {"schema": "wrong/v1", "placements": []}, "face-layout-poses/v1"),
    ]
    messages = {name: expect_invalid(binary, problem, "invalid-" + name, seed, needle)
                for name, seed, needle in invalid_cases}
    collision_seed = {
        "schema": "face-layout-poses/v1",
        "placements": [
            {"type_id": "a", "form_index": 0, "rotation_deg": 0, "position_mm": [0, 0, 0]},
            {"type_id": "b", "form_index": 0, "rotation_deg": 0, "position_mm": [0, 0, 0]},
        ],
    }
    messages["collision"] = expect_invalid(
        binary, two_box_problem(), "invalid-collision", collision_seed,
        "failed exact bounds/collision/orientation validation")
    print(json.dumps({
        "default_start": default_result["layout_graph_search"]["start"],
        "explicit_empty_start": explicit_result["layout_graph_search"]["start"],
        "complete_seed_dropped_height_mm": result["solution_heights_mm"][0],
        "partial_seed_start_parts": graph["start_parts"],
        "invalid_failures": messages,
    }, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
