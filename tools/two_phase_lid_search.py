#!/usr/bin/env python3
"""Two-phase lid search.

Phase A (complete-first):
  Use the archived Dec-07 single-step layout graph scheduler to search from an
  empty box.  This phase intentionally keeps the old broad add/blocker/move
  behavior and stops as soon as a complete layout is verified.

Phase B (improve):
  Feed the complete Phase-A layout into the established directed LNS driver,
  which performs hard-first directed destroy/rebuild and verifies every final
  layout with the current binary.

The phase boundary is explicit: hard-first/incumbent-threshold policies are
only used after a complete layout exists.
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent


def read_json(path: Path) -> Any:
    with path.open("r", encoding="utf-8-sig") as handle:
        return json.load(handle)


def write_json(path: Path, data: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    tmp.replace(path)


def save_layout(path: Path, placements: list[dict[str, Any]]) -> None:
    write_json(path, {"schema": "face-layout-poses/v1", "placements": placements})


def run(command: list[str], stdout_path: Path, stderr_path: Path,
        timeout_sec: float | None = None) -> dict[str, Any]:
    stdout_path.parent.mkdir(parents=True, exist_ok=True)
    stderr_path.parent.mkdir(parents=True, exist_ok=True)
    with stdout_path.open("w", encoding="utf-8") as out, \
         stderr_path.open("w", encoding="utf-8") as err:
        try:
            completed = subprocess.run(command, stdout=out, stderr=err,
                                       timeout=timeout_sec, check=False)
            returncode = completed.returncode
        except subprocess.TimeoutExpired:
            returncode = 124
    return {"returncode": returncode, "command": command}


def inventory_quantity(input_doc: dict[str, Any]) -> int:
    return sum(int(part.get("quantity", 1)) for part in input_doc.get("parts", []))


def box_height(input_doc: dict[str, Any]) -> float:
    return float(input_doc.get("box", {}).get("inner_size_mm", [0, 0, 0])[2])


def find_complete_solution(result: dict[str, Any], input_doc: dict[str, Any],
                           max_lid_mm: float) -> tuple[list[dict[str, Any]] | None, float | None]:
    quantity = inventory_quantity(input_doc)
    heights = result.get("solution_heights_mm", [])
    base_h = box_height(input_doc)
    candidates: list[tuple[float, list[dict[str, Any]]]] = []
    for index, placements in enumerate(result.get("solutions", [])):
        if not isinstance(placements, list) or len(placements) != quantity:
            continue
        lid = None
        if isinstance(heights, list) and index < len(heights):
            lid = float(heights[index]) - base_h
        elif result.get("lid_lift_mm") is not None:
            lid = float(result.get("lid_lift_mm"))
        if lid is None:
            # Conservative fallback: use encoded placement z + height.
            lid = max((float(p.get("z_mm", p.get("position_mm", [0, 0, 0])[2]))
                       + float(p.get("height_mm", 0.0))) for p in placements) - base_h
        if lid <= max_lid_mm + 1e-7:
            candidates.append((lid, placements))
    if not candidates:
        return None, None
    candidates.sort(key=lambda item: item[0])
    lid, placements = candidates[0]
    return placements, lid


def verify_layout(binary: Path, input_path: Path, layout_path: Path,
                  output_dir: Path, threads: int) -> dict[str, Any]:
    output_dir.mkdir(parents=True, exist_ok=True)
    command = [str(binary), "--input", str(input_path), "--output", str(output_dir),
               "--face-tiling", "--verify-layout", str(layout_path),
               "--threads", str(threads), "--no-scad", "--no-checkpoint"]
    run_info = run(command, output_dir / "stdout.log", output_dir / "stderr.log", 180.0)
    result_path = output_dir / "result.json"
    if not result_path.exists():
        return {"ok": False, "error": "verify result missing", **run_info}
    result = read_json(result_path)
    return {"ok": result.get("status") == "verified_reference",
            "status": result.get("status"),
            "parts": len(result.get("placements", [])),
            "height_mm": result.get("height_mm"),
            "lid_lift_mm": result.get("lid_lift_mm"), **run_info}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--complete-binary", type=Path,
                        default=ROOT / "bin/cavity-packer-complete-first")
    parser.add_argument("--improve-binary", type=Path,
                        default=ROOT / "bin/cavity-packer-two-phase-improve")
    parser.add_argument("--max-lid-mm", type=float, default=10.0)
    parser.add_argument("--complete-seconds", type=float, default=600.0)
    parser.add_argument("--improve-seconds", type=float, default=600.0)
    parser.add_argument("--threads-complete", type=int, default=1)
    parser.add_argument("--threads-improve", type=int, default=12)
    parser.add_argument("--improve-local-episode-sec", type=float, default=15.0)
    parser.add_argument("--improve-global-episode-sec", type=float, default=240.0)
    parser.add_argument("--improve-base-remove", type=int, default=6)
    parser.add_argument("--improve-growth", type=float, default=1.3)
    parser.add_argument("--improve-max-continuations", type=int, default=3)
    parser.add_argument("--improve-type-branch-limit", type=int, default=1)
    parser.add_argument("--improve-rng-seed", type=int, default=20261214)
    parser.add_argument("--seed", type=int, default=0,
                        help="nonzero candidate-order seed shared by both phases; "
                             "0 keeps the deterministic legacy behavior")
    parser.add_argument("--skip-improve", action="store_true")
    args = parser.parse_args()

    input_path = args.input.resolve()
    output = args.output.resolve()
    complete_binary = args.complete_binary.resolve()
    improve_binary = args.improve_binary.resolve()
    if not input_path.exists():
        raise SystemExit(f"input not found: {input_path}")
    if not complete_binary.exists():
        raise SystemExit(f"complete-first binary not found: {complete_binary}\n"
                         "run tools/build_two_phase_search.sh first")
    if not improve_binary.exists():
        raise SystemExit(f"improvement binary not found: {improve_binary}\n"
                         "run tools/build_two_phase_search.sh first")

    if output.exists():
        shutil.rmtree(output)
    output.mkdir(parents=True, exist_ok=True)

    input_doc = read_json(input_path)
    target_quantity = inventory_quantity(input_doc)
    phase_a_input_doc = json.loads(json.dumps(input_doc))
    phase_a_input_doc.setdefault("box", {})["max_lid_mm"] = args.max_lid_mm
    if args.seed:
        phase_a_input_doc.setdefault("search", {})[
            "candidate_order_seed"] = int(args.seed)
    phase_a_input = output / "phase-a" / "input.json"
    write_json(phase_a_input, phase_a_input_doc)

    # Phase A: archived complete-first graph search from the empty box.
    phase_a_dir = output / "phase-a"
    phase_a_search = phase_a_dir / "search"
    command = [
        str(complete_binary), "--input", str(phase_a_input),
        "--output", str(phase_a_search),
        "--face-tiling", "--contact-groups", "--no-checkpoint",
        "--threads", str(args.threads_complete),
        "--time", str(args.complete_seconds), "--no-scad",
    ]
    print("[phase A] complete-first empty-box search:", " ".join(command), flush=True)
    phase_a_run = run(command, phase_a_dir / "solver.stdout",
                      phase_a_dir / "solver.stderr",
                      args.complete_seconds + 120.0)
    result_path = phase_a_search / "result.json"
    if not result_path.exists():
        summary = {"schema": "two-phase-lid-search/v1", "ok": False,
                   "error": "phase A produced no result.json",
                   "phase_a": phase_a_run}
        write_json(output / "summary.json", summary)
        print(json.dumps(summary, ensure_ascii=False, indent=2))
        return 1

    phase_a_result = read_json(result_path)
    placements, lid = find_complete_solution(
        phase_a_result, phase_a_input_doc, args.max_lid_mm)
    if placements is None:
        summary = {
            "schema": "two-phase-lid-search/v1",
            "ok": False,
            "error": "phase A found no complete layout within max lid",
            "phase_a": {
                "status": phase_a_result.get("status"),
                "max_placed": phase_a_result.get("max_placed"),
                "solutions": len(phase_a_result.get("solutions", [])),
                "lid_lift_mm": phase_a_result.get("lid_lift_mm"),
                "expanded_states": phase_a_result.get("expanded_states"),
                "queue_dropped_tasks": phase_a_result.get("layout_graph_search", {}).get("queue_dropped_tasks"),
            },
        }
        write_json(output / "summary.json", summary)
        print(json.dumps(summary, ensure_ascii=False, indent=2))
        return 1

    complete_seed = phase_a_dir / "complete-layout.json"
    save_layout(complete_seed, placements)
    phase_a_verify = verify_layout(improve_binary, phase_a_input, complete_seed,
                                   phase_a_dir / "verify-complete",
                                   args.threads_improve)
    if not phase_a_verify.get("ok"):
        summary = {"schema": "two-phase-lid-search/v1", "ok": False,
                   "error": "phase A complete layout failed current-binary verification",
                   "phase_a_verify": phase_a_verify}
        write_json(output / "summary.json", summary)
        print(json.dumps(summary, ensure_ascii=False, indent=2))
        return 1

    final_layout = complete_seed
    final_lid = float(phase_a_verify.get("lid_lift_mm", lid))
    final_verify = phase_a_verify
    phase_b_summary: dict[str, Any] | None = None

    if not args.skip_improve and args.improve_seconds > 0:
        phase_b_dir = output / "phase-b"
        driver = ROOT / "tools" / "directed_lns_search.py"
        improve_command = [
            sys.executable, str(driver),
            "--binary", str(improve_binary),
            "--input", str(phase_a_input),
            "--seed", str(complete_seed),
            "--output", str(phase_b_dir),
            "--total-time", str(args.improve_seconds),
            "--local-episode-sec", str(args.improve_local_episode_sec),
            "--global-episode-sec", str(args.improve_global_episode_sec),
            "--threads", str(args.threads_improve),
            "--base-remove", str(args.improve_base_remove),
            "--growth", str(args.improve_growth),
            "--max-continuations", str(args.improve_max_continuations),
            "--type-branch-limit", str(args.improve_type_branch_limit),
            "--rng-seed", str(args.seed if args.seed else args.improve_rng_seed),
        ]
        print("[phase B] hard-first directed improvement:", " ".join(improve_command), flush=True)
        phase_b_run = run(improve_command, output / "phase-b-driver.stdout",
                          output / "phase-b-driver.stderr",
                          args.improve_seconds + 240.0)
        phase_b_summary_path = phase_b_dir / "summary.json"
        if phase_b_summary_path.exists():
            phase_b_summary = read_json(phase_b_summary_path)
            best_path = phase_b_dir / "best-layout.json"
            if best_path.exists():
                best_doc = read_json(best_path)
                best_placements = best_doc.get("placements", [])
                if len(best_placements) == target_quantity:
                    candidate_verify = verify_layout(
                        improve_binary, phase_a_input, best_path,
                        phase_b_dir / "verify-final-current",
                        args.threads_improve)
                    if candidate_verify.get("ok"):
                        candidate_lid = float(candidate_verify.get("lid_lift_mm", 1e9))
                        if candidate_lid < final_lid - 1e-7:
                            final_layout = best_path
                            final_lid = candidate_lid
                            final_verify = candidate_verify
        else:
            phase_b_summary = {"driver_run": phase_b_run,
                               "error": "phase B summary missing"}

    summary = {
        "schema": "two-phase-lid-search/v1",
        "ok": final_verify.get("ok", False),
        "input": str(input_path),
        "target_max_lid_mm": args.max_lid_mm,
        "candidate_order_seed": args.seed,
        "inventory_parts": target_quantity,
        "phase_a": {
            "binary": str(complete_binary),
            "seconds": args.complete_seconds,
            "threads": args.threads_complete,
            "status": phase_a_result.get("status"),
            "max_placed": phase_a_result.get("max_placed"),
            "solutions": len(phase_a_result.get("solutions", [])),
            "first_complete_lid_mm": lid,
            "verify": phase_a_verify,
            "layout": str(complete_seed),
        },
        "phase_b": phase_b_summary,
        "final": {
            "layout": str(final_layout),
            "lid_lift_mm": final_lid,
            "within_target": final_lid <= args.max_lid_mm + 1e-7,
            "verify": final_verify,
        },
        "phase_boundary": {
            "complete_first_used_hard_first": False,
            "improve_used_hard_first": not args.skip_improve,
        },
    }
    write_json(output / "summary.json", summary)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if summary["ok"] and summary["final"]["within_target"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
