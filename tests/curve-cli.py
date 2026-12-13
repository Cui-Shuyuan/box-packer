#!/usr/bin/env python3
"""End-to-end curve-geometry regression: solve arcs and resume from a checkpoint."""
import argparse
import json
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FIXTURE = ROOT / "tests" / "fixtures" / "curve-arc-pack.json"


def run(args):
    return subprocess.run(args, check=True, capture_output=True, text=True, timeout=40)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("binary", nargs="?", type=Path,
                        default=ROOT / "bin" / "cavity-packer")
    binary = parser.parse_args().binary.resolve()
    with tempfile.TemporaryDirectory(dir=ROOT / ".build-tmp") as tmp:
        tmp = Path(tmp)
        contact = tmp / "contact-groups"
        run([str(binary), "--input", str(FIXTURE), "--output", str(contact),
             "--face-tiling", "--contact-groups", "--no-checkpoint",
             "--threads", "1", "--time", "3", "--no-scad"])
        result = json.loads((contact / "result.json").read_text(encoding="utf-8"))
        assert result["solutions"], result.get("status")
        curve = result["curve_geometry"]
        assert curve["arc_edges"] > 0, curve
        assert curve["derived_point_cache_authoritative"] is False, curve
        assert curve["authoritative_representation"] == "line_and_circular_arc_profile/v1"

        first = tmp / "checkpoint-first"
        run([str(binary), "--input", str(FIXTURE), "--output", str(first),
             "--face-tiling", "--threads", "1", "--time", "1", "--no-scad"])
        checkpoint = first / "checkpoint.bin"
        assert checkpoint.is_file() and checkpoint.stat().st_size > 0
        first_result = json.loads((first / "result.json").read_text(encoding="utf-8"))
        assert first_result["curve_geometry"]["arc_edges"] > 0
        second = tmp / "checkpoint-resume"
        run([str(binary), "--input", str(FIXTURE), "--output", str(second),
             "--face-tiling", "--threads", "1", "--time", "1",
             "--resume", str(checkpoint), "--no-scad"])
        second_result = json.loads((second / "result.json").read_text(encoding="utf-8"))
        assert second_result["curve_geometry"]["arc_edges"] > 0
        assert len(second_result["solutions"]) == len(first_result["solutions"])
        print(json.dumps({
            "arc_edges": curve["arc_edges"],
            "line_edges": curve["line_edges"],
            "profile_forms": curve["profile_forms"],
            "contact_group_solutions": len(result["solutions"]),
            "checkpoint_solutions": len(first_result["solutions"]),
            "resumed_solutions": len(second_result["solutions"]),
        }, indent=2))


if __name__ == "__main__":
    main()
