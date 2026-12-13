#!/usr/bin/env python3
"""Independently recheck every complete layout in a result through the CLI."""
import argparse
import json
import subprocess
import tempfile
from collections import Counter
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--result", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--expect-count", action="append", default=[],
                        metavar="TYPE_ID=COUNT",
                        help="optional expected total per type; may be repeated")
    args = parser.parse_args()

    problem = json.loads(args.input.read_text(encoding="utf-8"))
    result = json.loads(args.result.read_text(encoding="utf-8"))
    expected = {part["id"]: int(part.get("quantity", 1)) for part in problem["parts"]}
    total = sum(expected.values())
    expected_counts = {}
    for row in args.expect_count:
        key, value = row.split("=", 1)
        expected_counts[key] = int(value)

    args.output.mkdir(parents=True, exist_ok=True)
    verified = []
    for index, layout in enumerate(result.get("solutions", [])):
        counts = Counter(part["type_id"] for part in layout)
        assert len(layout) == total, (index, len(layout), total)
        assert dict(counts) == expected, (index, dict(counts), expected)
        for type_id, count in expected_counts.items():
            assert counts[type_id] == count, (index, type_id, counts[type_id], count)
        seed_path = args.output / f"layout-{index}.json"
        seed_path.write_text(json.dumps({
            "schema": "face-layout-poses/v1",
            "placements": layout,
        }, indent=2), encoding="utf-8")
        verify_dir = args.output / f"verify-{index}"
        verify_dir.mkdir(parents=True, exist_ok=True)
        command = [
            str(args.binary), "--input", str(args.input), "--output", str(verify_dir),
            "--face-tiling", "--verify-layout", str(seed_path),
        ]
        completed = subprocess.run(command, capture_output=True, text=True, timeout=120)
        assert completed.returncode == 0, (index, completed.stdout, completed.stderr)
        report = json.loads((verify_dir / "result.json").read_text(encoding="utf-8"))
        assert report["parts"] == total, report
        verified.append({
            "index": index,
            "parts": report["parts"],
            "height_mm": report["height_mm"],
            "lid_lift_mm": report["lid_lift_mm"],
            "counts": dict(sorted(counts.items())),
            "cli": completed.stdout.strip(),
        })
    summary = {
        "schema": "layout-verification/v1",
        "solutions_verified": len(verified),
        "placements_expected": total,
        "expected_counts": expected_counts,
        "results": verified,
    }
    (args.output / "verification-summary.json").write_text(
        json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
