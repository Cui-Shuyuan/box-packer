#!/usr/bin/env python3
"""Run the three reference cases sequentially and print a JSON report."""
import argparse
import json
import platform
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CASES = ("tangram_four_boxes.json", "seti-reference/packing_input.json", "dune_imperium_final.json")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    binary = "cavity-packer.exe" if platform.system() == "Windows" else "cavity-packer"
    parser.add_argument("binary", nargs="?", type=Path, default=ROOT / "bin" / binary)
    parser.add_argument("--seconds", type=int, default=10)
    parser.add_argument("--threads", type=int, default=1)
    args = parser.parse_args()
    if args.seconds < 1 or args.threads < 1:
        parser.error("seconds and threads must be positive")
    results = []
    for name in CASES:
        source = ROOT / "examples" / name
        problem = json.loads(source.read_text(encoding="utf-8"))
        with tempfile.TemporaryDirectory() as directory:
            command = [str(args.binary.resolve()), "--input", str(source), "--output", directory,
                       "--threads", str(args.threads), "--time", str(args.seconds),
                       "--no-scad", "--no-checkpoint"]
            subprocess.run(command, check=True, stdout=subprocess.DEVNULL, timeout=args.seconds + 60)
            report = json.loads((Path(directory) / "result.json").read_text(encoding="utf-8"))
            results.append({"input": name, "parts": sum(p["quantity"] for p in problem["parts"]),
                            **report["summary"]})
    print(json.dumps({"platform": platform.system(), "architecture": platform.machine(),
                      "seconds_per_case": args.seconds, "threads": args.threads,
                      "cases": results}, indent=2))


if __name__ == "__main__":
    main()
