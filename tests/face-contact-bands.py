"""Tests for tolerance-based face contacts and fixed-part fallback."""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("binary", type=Path)
    binary = parser.parse_args().binary.resolve()
    problem = {
        "box": {"inner_size_mm": [40, 30, 10], "max_lid_mm": 0},
        "search": {
            "allow_layers": True,
            "allow_flip": False,
            "min_contact_faces": 3,
            "first_solution_only": True,
            "max_anchor_faces_per_part": 6,
            "contact_tol_mm": 2,
        },
        "parts": [{
            "id": "nearly-rectangular-board",
            "phase": "public_board",
            "quantity": 1,
            "geometry": {
                "type": "polygon_extrusion",
                "height_mm": 2,
                "outer": [[0, 0], [22, 0], [21.95, 15], [.3, 14.9]],
            },
        }],
    }
    with tempfile.TemporaryDirectory(dir=Path(".build-tmp")) as workspace:
        root = Path(workspace)
        def run():
            source = root / "input.json"
            source.write_text(json.dumps(problem), encoding="utf-8")
            subprocess.run([
                str(binary), "--face-tiling", "--threads", "1", "--time", "5",
                "--input", str(source), "--output", str(root), "--no-checkpoint",
            ], check=True, capture_output=True, timeout=20)
            return json.loads((root / "result.json").read_text(encoding="utf-8"))

        for fitted, choices in [(False, 0), (True, 1)]:
            problem["search"]["fitted_contact_bands"] = fitted
            result = run()
            assert result["distinct_layouts"] == choices, result
            if choices:
                assert result["height_mm"] == 2 and result["lid_lift_mm"] == 0, result
        print("PASS: contact bands recover a skewed outline without changing its thickness")

        problem["search"].update(geometric_packing=True, nominal_three_contacts=True, first_solution_only=False)
        anchored = run()
        assert anchored["nominal_three_contacts"] and anchored["distinct_layouts"] > 0
        problem["search"]["contact_tol_mm"] = 1
        wider = run()

        def anchored_poses(report):
            return {tuple(sorted(tuple(point) for point in pose["outer_mm"]))
                    for layout in report["solutions"] for pose in layout}

        assert anchored_poses(anchored) == anchored_poses(wider), (anchored, wider)
        print("PASS: changing tolerance does not shift or multiply the anchored skew-board poses")
        del problem["search"]["nominal_three_contacts"]
        del problem["search"]["geometric_packing"]
        problem["search"]["first_solution_only"] = True

        problem["box"]["inner_size_mm"] = [60, 50, 10]
        problem["parts"][0]["id"] = "slanted-board"
        problem["parts"][0]["geometry"]["outer"] = [[7, 0], [27, 0], [0, 7]]
        problem["parts"].append({
            "id": "fixed-support",
            "phase": "fixed_box",
            "quantity": 1,
            "geometry": {
                "type": "polygon_extrusion",
                "height_mm": 2,
                "outer": [[0, 0], [30, 0], [0, 30]],
            },
        })
        problem["search"].update(fitted_contact_bands=False, contact_tol_mm=0)
        assert run()["distinct_layouts"] == 0
        problem["search"]["fixed_support_fallback"] = True
        result = run()
        assert [tile["type_id"] for tile in result["solutions"][0]] == ["fixed-support", "slanted-board"], result
        print("PASS: a fixed part supplies the missing face and the next piece is a board")


if __name__ == "__main__":
    main()
