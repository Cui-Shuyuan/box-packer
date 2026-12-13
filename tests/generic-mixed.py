#!/usr/bin/env python3
"""Run the same contact-group graph on a non-SETI mixed packing instance."""
import json
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("binary", nargs="?", type=Path,
                        default=ROOT / "bin" / "cavity-packer")
    binary = parser.parse_args().binary.resolve()
    source = ROOT / "examples" / "refactor-generic-mixed" / "input.json"
    problem = json.loads(source.read_text(encoding="utf-8"))
    output = ROOT / ".build-tmp" / "generic-mixed-test"
    output.mkdir(parents=True, exist_ok=True)
    result_path = output / "result.json"
    if result_path.exists():
        result_path.unlink()
    command = [
        str(binary), "--input", str(source), "--output", str(output),
        "--face-tiling", "--contact-groups", "--no-checkpoint",
        "--threads", "1", "--time", "20", "--no-scad",
    ]
    completed = subprocess.run(command, check=True, capture_output=True, text=True,
                               timeout=40)
    assert completed.stderr == "", completed.stderr
    result = json.loads(result_path.read_text(encoding="utf-8"))
    expected = {part["id"] for part in problem["parts"]}
    assert result["solutions"], result
    for layout in result["solutions"]:
        actual = [part["type_id"] for part in layout]
        assert len(actual) == sum(part["quantity"] for part in problem["parts"])
        assert set(actual) == expected, actual
    graph = result["layout_graph_search"]
    assert graph["start"] == "empty_box"
    assert graph["mode"] == "single_step_floating_layout_graph"
    assert graph["single_step_add_edges"] > 0
    print(json.dumps({
        "status": result["status"],
        "box_mm": problem["box"]["inner_size_mm"],
        "lid_mm": problem["box"]["max_lid_mm"],
        "parts": sorted(expected),
        "height_mm": result["solution_heights_mm"],
        "edges": graph["edges"],
    }, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
