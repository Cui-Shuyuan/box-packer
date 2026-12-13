#!/usr/bin/env python3
"""A/B runner for the polyline baseline vs the authoritative curve-line kernel."""
import argparse
import json
import subprocess
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

CASES = [
    {
        "name": "small_demo_default",
        "input": ROOT / "examples" / "small_demo.json",
        "args": ["--time", "5", "--threads", "1", "--no-scad"],
        "timeout": 30,
    },
    {
        "name": "generic_mixed_contact_groups",
        "input": ROOT / "examples" / "refactor-generic-mixed" / "input.json",
        "args": ["--face-tiling", "--contact-groups", "--no-checkpoint",
                 "--time", "10", "--threads", "1", "--no-scad"],
        "timeout": 40,
    },
    {
        "name": "tangram_square_exhaustive",
        "input": ROOT / "examples" / "tangram_square.json",
        "args": ["--face-tiling", "--time", "10", "--threads", "1", "--no-scad"],
        "timeout": 40,
    },
    {
        "name": "arc_contact_groups",
        "input": ROOT / "tests" / "fixtures" / "curve-arc-pack.json",
        "args": ["--face-tiling", "--contact-groups", "--no-checkpoint",
                 "--time", "3", "--threads", "1", "--no-scad"],
        "timeout": 30,
    },
]


def run(binary, case, output):
    output.mkdir(parents=True, exist_ok=True)
    command = [str(binary), "--input", str(case["input"]), "--output", str(output),
               *case["args"]]
    started = time.perf_counter()
    completed = subprocess.run(command, capture_output=True, text=True,
                               timeout=case["timeout"])
    wall = time.perf_counter() - started
    result_path = output / "result.json"
    result = json.loads(result_path.read_text(encoding="utf-8")) if result_path.is_file() else {}
    heights = result.get("solution_heights_mm") or []
    if not heights:
        heights = [s.get("total_height_mm") for s in (result.get("solutions") or [])
                   if s.get("total_height_mm") is not None]
    stats = result.get("statistics") or {}
    graph = result.get("layout_graph_search") or {}
    return {
        "exit_code": completed.returncode,
        "wall_sec": wall,
        "status": result.get("status") or result.get("search_status"),
        "solutions": len(result.get("solutions") or []),
        "min_height_mm": min(heights) if heights else result.get("height_mm"),
        "elapsed_sec": result.get("elapsed_sec") or stats.get("runtime_sec"),
        "face_equation_checks": result.get("face_equation_checks"),
        "expanded_states": result.get("expanded_states"),
        "unique_states": result.get("unique_states") or stats.get("unique_states"),
        "curve_geometry": result.get("curve_geometry"),
        "stderr": completed.stderr.strip()[-500:],
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--baseline", required=True, type=Path)
    parser.add_argument("--candidate", required=True, type=Path)
    parser.add_argument("--report", type=Path)
    args = parser.parse_args()
    rows = []
    with tempfile.TemporaryDirectory(dir=ROOT / ".build-tmp") as tmp:
        tmp = Path(tmp)
        for case in CASES:
            row = {"case": case["name"], "input": str(case["input"].relative_to(ROOT))}
            row["baseline"] = run(args.baseline.resolve(), case, tmp / case["name"] / "baseline")
            row["candidate"] = run(args.candidate.resolve(), case, tmp / case["name"] / "candidate")
            rows.append(row)
    lines = [
        "| case | baseline status | baseline solutions | baseline best height | baseline time | baseline equations | candidate status | candidate solutions | candidate best height | candidate time | candidate equations | curve arcs |",
        "|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|",
    ]
    for row in rows:
        b, c = row["baseline"], row["candidate"]
        curve = c.get("curve_geometry") or {}
        lines.append(
            f"| {row['case']} | {b['status']} | {b['solutions']} | {b['min_height_mm']} | "
            f"{b['wall_sec']:.4f}s | {b['face_equation_checks']} | {c['status']} | "
            f"{c['solutions']} | {c['min_height_mm']} | {c['wall_sec']:.4f}s | "
            f"{c['face_equation_checks']} | {curve.get('arc_edges', 0)} |")
    report = "# Curve geometry A/B\n\n" + "\n".join(lines) + "\n\n```json\n" + \
             json.dumps(rows, ensure_ascii=False, indent=2) + "\n```\n"
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(report, encoding="utf-8")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
