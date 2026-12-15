#!/usr/bin/env python3
"""Lid allowance must count as usable box-wall contact height."""
import argparse
import json
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("binary", nargs="?", type=Path,
                        default=ROOT / "bin" / "cavity-packer")
    binary = parser.parse_args().binary.resolve()
    source = ROOT / "examples" / "tangram_four_boxes.json"
    problem = json.loads(source.read_text(encoding="utf-8"))
    with tempfile.TemporaryDirectory(dir=ROOT / ".build-tmp") as tmp:
        out = Path(tmp) / "out"
        completed = subprocess.run([
            str(binary), "--input", str(source), "--output", str(out),
            "--threads", "4", "--time", "10", "--no-checkpoint", "--no-scad",
        ], check=True, capture_output=True, text=True, timeout=30)
        result = json.loads((out / "result.json").read_text(encoding="utf-8"))
        expected = sum(int(p["quantity"]) for p in problem["parts"])
        assert result["solutions"], result
        assert len(result["solutions"][0]) == expected, (len(result["solutions"][0]), expected)
        assert result["height_mm"] == 13.0, result.get("height_mm")
        assert result["lid_lift_mm"] == 7.0, result.get("lid_lift_mm")
        summary = result["summary"]
        assert summary["engine"] == "face_tiling" and summary["max_placed"] == expected
        assert summary["height_mm"] == 13 and summary["lid_lift_mm"] == 7
        assert 0 <= summary["first_solution_sec"] <= summary["elapsed_sec"]
        print(json.dumps({
            "status": result["status"],
            "parts": expected,
            "height_mm": result["height_mm"],
            "lid_lift_mm": result["lid_lift_mm"],
            "solutions": len(result["solutions"]),
        }, indent=2))


if __name__ == "__main__":
    main()
