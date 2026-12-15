#!/usr/bin/env python3
"""Regression checks for retired CLI entry points and aliases."""
import argparse
import json
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RETIRED = [
    "--use-contour-features",
    "--three-face",
    "--preprocess",
    "--selftest",
    "--gpu-validation",
    "--gpu-golden-test",
    "--probe-seed",
    "--backtrack-seed",
    "--hardest-first",
    "--convert-checkpoint",
    "--local-rect-cover",
    "--cavity-constraints",
    "--largest-remaining-cavity-prune",
    "--largest-remaining-cavity-shape-prune",
    "--largest-remaining-cavity-exact-prune",
    "--box-aabb-lookahead-prune",
    "--candidate-reuse-probe",
    "--contour-anchor-min-length",
    "--contour-arc-min-length",
    "--contour-arc-min-radius",
    "--no-contour-circle-contacts",
    "--defer-type",
    "--ignore-type",
    "--sample-step",
    "--contact-tol",
    "--collision-eps",
    "--point-distinct-eps",
    "--max-solutions",
    # Research-only launch switches retired from the public CLI.  Engine
    # selection is driven by the canonical input's search features instead.
    "--face-tiling",
    "--contact-events",
    "--contact-groups",
    "--improve-after-solution",
    "--layout-seed",
    "--seed-layout",
    "--initial-layout",
    "--start-layout",
    "--verify-layout",
    "--reuse-adjusted-checkpoint",
]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("binary", nargs="?", type=Path,
                        default=ROOT / "bin" / "cavity-packer")
    binary = parser.parse_args().binary.resolve()
    help_text = subprocess.run([str(binary), "--help"], check=True,
                               capture_output=True, text=True, timeout=10).stdout
    for visible in ("--checkpoint-every-sec", "--debug-profile"):
        assert visible in help_text, (visible, help_text)
    for flag in RETIRED:
        assert flag not in help_text, (flag, help_text)
        completed = subprocess.run([str(binary), flag], capture_output=True,
                                   text=True, timeout=10)
        assert completed.returncode == 2, (flag, completed.returncode, completed.stderr)
        assert "unknown argument" in completed.stderr, (flag, completed.stderr)
    numeric_seed = subprocess.run(
        [str(binary), "--seed", "not-a-number"], capture_output=True,
        text=True, timeout=10)
    assert numeric_seed.returncode == 2, numeric_seed
    assert "bad numeric value for --seed" in numeric_seed.stderr, numeric_seed.stderr
    for flag, value in (("--threads", "2x"), ("--time", "nan"), ("--time", "1s")):
        bad = subprocess.run([str(binary), flag, value], capture_output=True, text=True, timeout=10)
        assert bad.returncode == 2 and "bad numeric value" in bad.stderr, bad

    scratch = ROOT / ".build-tmp"
    scratch.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=scratch) as tmp:
        tmp = Path(tmp)

        def invoke(name, payload, extra=()):
            source = tmp / (name + ".json")
            output = tmp / (name + "-output")
            source.write_text(json.dumps(payload), encoding="utf-8")
            return subprocess.run(
                [str(binary), "--input", str(source), "--output", str(output), *extra],
                capture_output=True, text=True, timeout=10), output

        def assert_rejected(name, payload, expected, exit_code, prefix):
            completed, output = invoke(name, payload)
            assert completed.returncode == exit_code, (name, completed.returncode, completed.stderr)
            assert expected in completed.stderr, (name, completed.stderr)
            error = json.loads((output / "error.json").read_text(encoding="utf-8"))
            assert error["exit_code"] == exit_code, (name, error)
            assert error["message"].startswith(prefix), (name, error)

        def assert_invalid(name, payload, expected):
            assert_rejected(name, payload, expected, 2, "INVALID:")

        part = {
            "id": "p",
            "role": "board",
            "quantity": 1,
            "phase": "public_board",
            "simplify": {"mode": "box"},
            "geometry": {"type": "box", "size_mm": [10, 10, 10]},
        }
        box = {"inner_size_mm": [100, 100, 40]}
        canonical = {
            "schema": "cavity-packer-packing-input/v1",
            "game": "validation-test",
            "units": "mm",
            "box": box,
            "parts": [part],
        }

        completed, output = invoke("negative-lid", {
            **canonical,
            "box": {"inner_size_mm": [100, 100, 40], "max_lid_mm": -1},
        })
        assert completed.returncode == 2, (completed.returncode, completed.stderr)
        assert "INVALID: max_lid_mm must be finite and nonnegative" in completed.stderr, completed.stderr
        error = json.loads((output / "error.json").read_text(encoding="utf-8"))
        assert error["exit_code"] == 2, error
        assert error["message"].startswith("INVALID: max_lid_mm"), error

        assert_invalid("empty-parts", {**canonical, "parts": []},
                       "INVALID: parts must contain at least one part")
        assert_invalid("wrong-schema", {**canonical, "schema": "some-other-packing-input/v1"},
                       "INVALID: unsupported input schema")
        assert_invalid("wrong-units", {**canonical, "units": "inch"},
                       "INVALID: units must be 'mm'")
        missing_role = json.loads(json.dumps(canonical))
        del missing_role["parts"][0]["role"]
        assert_invalid("canonical-missing-role", missing_role,
                       "INVALID: part 'p' has invalid or missing role")

        missing_simplify = json.loads(json.dumps(canonical))
        del missing_simplify["parts"][0]["simplify"]
        assert_invalid("canonical-missing-simplify", missing_simplify,
                       "INVALID: part 'p' must have a simplify object")

        fractional_quantity = json.loads(json.dumps(canonical))
        fractional_quantity["parts"][0]["quantity"] = 1.5
        assert_invalid("canonical-fractional-quantity", fractional_quantity,
                       "INVALID: part 'p' quantity must be a positive integer")

        removed_solution_cap = json.loads(json.dumps(canonical))
        removed_solution_cap["search"] = {"max_solutions": 5}
        assert_rejected("removed-solution-cap", removed_solution_cap,
                        "UNSUPPORTED: search option 'max_solutions'", 3, "UNSUPPORTED:")

        malformed_search = [
            ("search-threads-type", {"threads": "many"}, "INVALID: search.threads"),
            ("search-beam-width-type", {"beam_width": "wide"}, "INVALID: search.beam_width"),
            ("search-beam-width-range", {"beam_width": 0}, "INVALID: search.beam_width"),
            ("search-seed-negative", {"seed": -3}, "INVALID: search.seed"),
            ("search-produce-scad-type", {"produce_scad": "yes"}, "INVALID: search.produce_scad"),
            ("search-retry-scale-range", {"retry_scale": 1.0}, "INVALID: search.retry_scale"),
            ("search-angles-type", {"angles_deg": "90,180"}, "INVALID: search.angles_deg"),
            ("search-priority-types-type", {"priority_types": "p"}, "INVALID: search.priority_types"),
            ("search-min-contact-faces-type", {"min_contact_faces": "bad"}, "INVALID: search.min_contact_faces"),
            ("search-floor-only-misplaced", {"floor_only": True}, "INVALID: search.floor_only"),
        ]
        for name, search, expected in malformed_search:
            bad_search = json.loads(json.dumps(canonical))
            bad_search["search"] = search
            assert_invalid(name, bad_search, expected)

        bad_part_fields = [
            ("part-allow-flip-type", {"allow_flip": "yes"}, "INVALID: part 'p' allow_flip"),
            ("part-angles-type", {"angles_deg": "90,180"}, "INVALID: part 'p' angles_deg"),
            ("part-floor-only-type", {"floor_only": "yes"}, "INVALID: part 'p' floor_only"),
            ("part-down-faces-value", {"down_faces": "top"}, "INVALID: part 'p' down_faces"),
        ]
        for name, fields, expected in bad_part_fields:
            bad_part = json.loads(json.dumps(canonical))
            bad_part["parts"][0].update(fields)
            assert_invalid(name, bad_part, expected)

        completed, output = invoke("canonical-valid", canonical,
                                   ("--no-checkpoint", "--no-scad", "--time", "1"))
        assert completed.returncode == 0, (completed.returncode, completed.stderr)
        assert (output / "result.json").is_file(), output

        legacy = {
            "box": box,
            "search": {"threads": 1, "time_budget_sec": 1},
            "parts": [{
                "id": "legacy-p",
                "quantity": 1,
                "phase": "public_board",
                "geometry": {"type": "box", "size_mm": [10, 10, 10]},
            }],
        }
        completed, output = invoke("legacy-valid", legacy,
                                   ("--no-checkpoint", "--no-scad", "--time", "1"))
        assert completed.returncode == 0, (completed.returncode, completed.stderr)
        assert (output / "result.json").is_file(), output

        # A disabled layered boolean must not select the layered engine, while
        # an enabled feature or a layout_graph_* option must not silently fall
        # back to standard beam search.
        disabled_boolean = json.loads(json.dumps(canonical))
        disabled_boolean["search"] = {"geometric_packing": False, "threads": 1, "time_budget_sec": 1}
        completed, output = invoke("layered-boolean-disabled", disabled_boolean,
                                   ("--no-checkpoint", "--no-scad", "--time", "1"))
        assert completed.returncode == 0, (completed.returncode, completed.stderr)
        result = json.loads((output / "result.json").read_text(encoding="utf-8"))
        assert result["schema"] == "cavity-packer-result/v1", result.get("schema")

        layered_feature = json.loads(json.dumps(canonical))
        layered_feature["search"] = {"allow_layers": True, "threads": 1, "time_budget_sec": 1}
        completed, output = invoke("layered-feature", layered_feature,
                                   ("--no-checkpoint", "--no-scad", "--time", "1"))
        assert completed.returncode == 0, (completed.returncode, completed.stderr)
        result = json.loads((output / "result.json").read_text(encoding="utf-8"))
        assert result["schema"] == "face-tiling/v1", result.get("schema")

        graph_input = json.loads(json.dumps(canonical))
        graph_input["search"] = {
            "allow_layers": True,
            "min_contact_faces": 3,
            "first_solution_only": True,
            "geometric_packing": True,
            "nominal_three_contacts": True,
            "batch_by_part": True,
            "layout_graph_height_repair": True,
            "time_budget_sec": 1,
        }
        completed, output = invoke("layout-graph-feature", graph_input,
                                   ("--no-checkpoint", "--no-scad", "--threads", "1", "--time", "1"))
        assert completed.returncode == 0, (completed.returncode, completed.stderr)
        result = json.loads((output / "result.json").read_text(encoding="utf-8"))
        assert result["schema"] == "face-tiling/v1", result.get("schema")
        assert "layout_graph_search" in result, sorted(result)
        assert "contact_groups" in result, sorted(result)
        assert not (output / "checkpoint.bin").exists()

        graph_args = ("--threads", "1", "--time", "2", "--checkpoint-every-sec", "0.001")
        completed, output = invoke("graph-default", graph_input, graph_args)
        assert completed.returncode == 0, completed.stderr
        checkpoint = output / "checkpoint.bin"
        assert checkpoint.is_file()
        original = json.loads((output / "result.json").read_text(encoding="utf-8"))
        assert original["summary"]["engine"] == "layout_graph"
        assert original["summary"]["solution_count"] == 1
        assert original["summary"]["lid_lift_mm"] == 0
        assert (output / "result.scad").read_text().startswith("Show = 1;")
        resume = (*graph_args, "--resume", str(checkpoint))
        completed, output = invoke("graph-resumed", graph_input, resume)
        assert completed.returncode == 0, completed.stderr
        restored = json.loads((output / "result.json").read_text(encoding="utf-8"))
        assert restored["search_start"]["parts"] == 1
        assert restored["solution_heights_mm"] == original["solution_heights_mm"]
        assert restored["summary"]["first_solution_sec"] == original["summary"]["first_solution_sec"]
        changed = {**graph_input, "box": {"inner_size_mm": [90, 90, 40]}}
        completed, _ = invoke("graph-mismatch", changed, resume)
        assert completed.returncode == 4 and "hash mismatch" in completed.stderr, completed

        partial = json.loads(json.dumps(graph_input))
        partial["parts"][0]["quantity"] = 12
        partial["search"]["layout_graph_max_nodes"] = 5
        completed, output = invoke("graph-partial", partial, graph_args)
        assert completed.returncode == 0, completed.stderr
        summary = json.loads((output / "result.json").read_text(encoding="utf-8"))["summary"]
        assert 0 < summary["max_placed"] < 12 and summary["solution_count"] == 0, summary
        assert summary["height_mm"] is None and summary["first_solution_sec"] is None
        completed, output = invoke("graph-partial-resume", partial,
                                   (*graph_args, "--resume", str(output / "checkpoint.bin")))
        assert completed.returncode == 0, completed.stderr
        resumed = json.loads((output / "result.json").read_text(encoding="utf-8"))
        assert resumed["search_start"]["parts"] == summary["max_placed"]
        assert resumed["max_placed"] >= summary["max_placed"]

        graph_without_required = json.loads(json.dumps(canonical))
        graph_without_required["search"] = {"layout_graph_height_repair": True}
        completed, output = invoke("layout-graph-missing-requirements", graph_without_required)
        assert completed.returncode == 2, (completed.returncode, completed.stderr)
        assert "INVALID: layout_graph_* search options require" in completed.stderr, completed.stderr

    print("retired startup options rejected; --seed is numeric-only; strict search/canonical/legacy input validation and engine selection passed")


if __name__ == "__main__":
    main()
