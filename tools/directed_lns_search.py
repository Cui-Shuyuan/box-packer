#!/usr/bin/env python3
"""Direction-switching LNS driver for the face-tiling layout graph.

The driver treats a search wall as a signal to move in a different structural
direction.  Each episode starts a fresh solver process from a partial seed:

  direction -> choose related parts -> remove them -> fresh bounded rebuild

Directions are deliberately simple, input-driven structural perturbations:
  top      remove the current top-height band and nearby high parts
  support  remove the top anchor and parts near it in XY / below it
  region   remove parts around a random spatial region
  layer    remove parts around a random Z layer
  type     remove all copies of a type, then fill with related/random parts
  random   uniformly sample parts
  empty    remove the full inventory and run a true empty-box restart

On every failed episode the removal radius grows, the direction advances, and
the solver's type priority order is reshuffled.  A successful episode updates
the incumbent and resets the failure streak.
"""
from __future__ import annotations

import argparse
import copy
import json
import math
import os
import random
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

DIRECTIONS = ["top", "support", "region", "layer", "type", "random"]


def read_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8-sig") as handle:
        return json.load(handle)


def write_json(path: Path, data: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    tmp.replace(path)


def part_heights(input_doc: dict[str, Any]) -> dict[str, float]:
    heights: dict[str, float] = {}
    for part in input_doc.get("parts", []):
        pid = str(part.get("id", ""))
        geometry = part.get("geometry", {})
        if geometry.get("type") in ("box", "cuboid"):
            dims = geometry.get("size_mm", [])
            heights[pid] = float(max(dims)) if dims else 1.0
        else:
            heights[pid] = float(geometry.get("height_mm", 1.0))
    return heights


def placement_top(p: dict[str, Any], heights: dict[str, float]) -> float:
    pos = p.get("position_mm", [0.0, 0.0, 0.0])
    return float(pos[2]) + float(p.get("height_mm", heights.get(p.get("type_id", ""), 1.0)))


def placement_xy(p: dict[str, Any]) -> tuple[float, float]:
    pos = p.get("position_mm", [0.0, 0.0, 0.0])
    return float(pos[0]), float(pos[1])


def placement_z(p: dict[str, Any]) -> float:
    return float(p.get("position_mm", [0.0, 0.0, 0.0])[2])


def take_top_cluster(placements: list[dict[str, Any]], k: int,
                     heights: dict[str, float], rng: random.Random) -> list[int]:
    n = len(placements)
    if k >= n:
        return list(range(n))
    tops = [placement_top(p, heights) for p in placements]
    top_max = max(tops) if tops else 0.0
    band = max(2.0, 0.05 * max(1.0, top_max))
    order = sorted(range(n), key=lambda i: tops[i], reverse=True)
    selected: list[int] = []
    for i in order:
        if len(selected) >= k:
            break
        if tops[i] >= top_max - band:
            selected.append(i)
    remaining = [i for i in order if i not in selected]
    if len(selected) > k:
        selected = selected[:k]
    if len(selected) < k:
        rng.shuffle(remaining)
        selected.extend(remaining[: k - len(selected)])
    return selected


def select_remove_indices(placements: list[dict[str, Any]], direction: str, k: int,
                          input_doc: dict[str, Any], heights: dict[str, float],
                          rng: random.Random) -> list[int]:
    n = len(placements)
    k = min(max(0, k), n)
    if k <= 0:
        return []
    if direction == "empty" or k >= n:
        return list(range(n))
    if direction == "random":
        return rng.sample(range(n), k)
    if direction == "top":
        return take_top_cluster(placements, k, heights, rng)

    tops = [placement_top(p, heights) for p in placements]
    top_max = max(tops) if tops else 0.0
    selected: list[int] = []
    if direction == "support":
        anchor = max(range(n), key=lambda i: tops[i])
        ax, ay = placement_xy(placements[anchor])
        az = placement_z(placements[anchor])
        box = input_doc.get("box", {}).get("inner_size_mm", [100.0, 100.0, 100.0])
        diagonal = max(1.0, math.hypot(float(box[0]), float(box[1])))
        scores: list[tuple[float, int]] = []
        for i, p in enumerate(placements):
            if i == anchor:
                scores.append((float("inf"), i))
                continue
            x, y = placement_xy(p)
            xy_dist = math.hypot(x - ax, y - ay)
            proximity = 1.0 / (1.0 + xy_dist / diagonal)
            vertical = 1.0 / (1.0 + abs(placement_z(p) - az) / max(1.0, float(box[2])))
            scores.append((0.55 * tops[i] / max(1e-9, top_max) + 0.30 * proximity + 0.15 * vertical,
                           i))
        selected = [i for _, i in sorted(scores, reverse=True)[:k]]
    elif direction == "region":
        box = input_doc.get("box", {}).get("inner_size_mm", [100.0, 100.0, 100.0])
        width, depth = float(box[0]), float(box[1])
        anchors = [(0.25 * width, 0.25 * depth), (0.75 * width, 0.25 * depth),
                   (0.25 * width, 0.75 * depth), (0.75 * width, 0.75 * depth),
                   (0.5 * width, 0.5 * depth)]
        ax, ay = rng.choice(anchors)
        diagonal = max(1.0, math.hypot(width, depth))
        candidates = []
        for i, p in enumerate(placements):
            x, y = placement_xy(p)
            distance = math.hypot(x - ax, y - ay)
            candidates.append((distance + rng.random() * diagonal * 0.05, i))
        candidates.sort()
        selected = [i for _, i in candidates[:k]]
    elif direction == "layer":
        zs = [placement_z(p) for p in placements]
        if not zs:
            return []
        lo, hi = min(zs), max(zs)
        target = rng.uniform(lo, hi)
        candidates = [(abs(placement_z(p) - target) + rng.random() * max(0.5, (hi - lo) * 0.05), i)
                      for i, p in enumerate(placements)]
        candidates.sort()
        selected = [i for _, i in candidates[:k]]
    elif direction == "type":
        counts: dict[str, int] = {}
        for p in placements:
            pid = str(p.get("type_id", ""))
            counts[pid] = counts.get(pid, 0) + 1
        candidates = sorted(counts.items(), key=lambda item: (-item[1], item[0]))
        if candidates:
            choose_from = [pid for pid, _ in candidates[: min(3, len(candidates))]]
            pid = rng.choice(choose_from)
            selected = [i for i, p in enumerate(placements) if str(p.get("type_id", "")) == pid]
        rest = [i for i in range(n) if i not in selected]
        rng.shuffle(rest)
        selected = selected[:k] + rest[: max(0, k - len(selected))]
    else:
        selected = rng.sample(range(n), k)
    # De-duplicate while preserving order and fill if a specialized selector
    # returned fewer than k.
    seen: set[int] = set()
    out: list[int] = []
    for i in selected:
        if i not in seen:
            seen.add(i)
            out.append(i)
    rest = [i for i in range(n) if i not in seen]
    rng.shuffle(rest)
    out.extend(rest[: max(0, k - len(out))])
    return out[:k]


def partial_layout(placements: list[dict[str, Any]], remove_indices: list[int]) -> list[dict[str, Any]]:
    removed = set(remove_indices)
    return [copy.deepcopy(p) for i, p in enumerate(placements) if i not in removed]


def make_priority_types(input_doc: dict[str, Any], rng: random.Random) -> list[str]:
    ids = [str(p.get("id")) for p in input_doc.get("parts", [])]
    rng.shuffle(ids)
    return ids


def make_episode_input(input_doc: dict[str, Any], episode_dir: Path, budget: float,
                       priority_types: list[str] | None,
                       type_branch_limit: int) -> Path:
    doc = copy.deepcopy(input_doc)
    search = doc.setdefault("search", {})
    search["time_budget_sec"] = float(budget)
    # By default keep the input's hard-first priority list and let the C++
    # difficulty score order all remaining types.  Random priority order is
    # opt-in because it can fill the box with easy parts while large boards are
    # still outside.
    if priority_types is not None:
        search["priority_types"] = priority_types
    search["first_solution_only"] = True
    search["layout_graph_wall_escape"] = False
    search["layout_graph_neighbor_continuation"] = False
    search["layout_graph_repair_lateral_limit"] = 2
    search["layout_graph_type_branch_limit"] = max(1, int(type_branch_limit))
    search["layout_graph_remove_small_first"] = True
    search["layout_graph_memory_guard_mb"] = 4096
    search["layout_graph_candidate_seed"] = int(episode_dir.name.lstrip("0") or "1") * 104729 + 17
    path = episode_dir / "input.json"
    write_json(path, doc)
    return path


def layout_lid(placements: list[dict[str, Any]], input_doc: dict[str, Any],
               heights: dict[str, float]) -> float:
    if not placements:
        return float("inf")
    top = max(placement_top(p, heights) for p in placements)
    box_h = float(input_doc.get("box", {}).get("inner_size_mm", [0.0, 0.0, 0.0])[2])
    return top - box_h


def save_layout(path: Path, placements: list[dict[str, Any]]) -> None:
    write_json(path, {"schema": "face-layout-poses/v1",
                      "placements": copy.deepcopy(placements)})


def run_process(command: list[str], timeout_sec: float,
                stdout_path: Path, stderr_path: Path) -> dict[str, Any]:
    stdout_path.parent.mkdir(parents=True, exist_ok=True)
    stderr_path.parent.mkdir(parents=True, exist_ok=True)
    started = time.monotonic()
    peak_rss_kb = 0
    timed_out = False
    with stdout_path.open("w", encoding="utf-8") as out, stderr_path.open("w", encoding="utf-8") as err:
        proc = subprocess.Popen(command, stdout=out, stderr=err)
        while proc.poll() is None:
            elapsed = time.monotonic() - started
            if elapsed > timeout_sec:
                timed_out = True
                proc.kill()
                break
            try:
                status = Path(f"/proc/{proc.pid}/status").read_text(encoding="utf-8")
                for line in status.splitlines():
                    if line.startswith("VmRSS:"):
                        peak_rss_kb = max(peak_rss_kb, int(line.split()[1]))
                        break
            except (FileNotFoundError, ProcessLookupError):
                pass
            time.sleep(0.5)
        try:
            returncode = proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            timed_out = True
            proc.kill()
            returncode = proc.wait()
    return {
        "returncode": int(returncode),
        "timed_out": timed_out,
        "wall_sec": time.monotonic() - started,
        "peak_rss_kb": peak_rss_kb,
    }


def parse_solution(input_doc: dict[str, Any], result_path: Path,
                   heights: dict[str, float]) -> dict[str, Any]:
    if not result_path.exists():
        return {"status": "missing_result", "max_placed": 0, "solutions": 0, "lid": None}
    try:
        result = read_json(result_path)
    except Exception as error:  # malformed/partial result
        return {"status": f"bad_result:{error}", "max_placed": 0, "solutions": 0, "lid": None}
    quantity = sum(int(p.get("quantity", 1)) for p in input_doc.get("parts", []))
    candidates: list[tuple[float, list[dict[str, Any]]]] = []
    for solution in result.get("solutions", []):
        if not isinstance(solution, list) or len(solution) != quantity:
            continue
        lid = layout_lid(solution, input_doc, heights)
        candidates.append((lid, solution))
    candidates.sort(key=lambda item: item[0])
    deepest = result.get("deepest_partial")
    if not isinstance(deepest, list):
        deepest = []
    return {
        "status": result.get("status", "unknown"),
        "max_placed": int(result.get("max_placed", 0) or 0),
        "solutions": len(candidates),
        "lid": candidates[0][0] if candidates else None,
        "placements": candidates[0][1] if candidates else None,
        "deepest_partial": deepest,
    }


def verify_layout(binary: Path, input_doc: dict[str, Any], input_path: Path,
                  layout_path: Path, output_dir: Path, threads: int) -> dict[str, Any]:
    output_dir.mkdir(parents=True, exist_ok=True)
    command = [
        str(binary), "--input", str(input_path), "--output", str(output_dir),
        "--face-tiling", "--verify-layout", str(layout_path),
        "--threads", str(threads), "--no-scad", "--no-checkpoint",
    ]
    run = run_process(command, 120.0, output_dir / "stdout.log", output_dir / "stderr.log")
    result_path = output_dir / "result.json"
    if result_path.exists():
        try:
            result = read_json(result_path)
            return {"ok": result.get("status") == "verified_reference", **result, **run}
        except Exception as error:
            return {"ok": False, "error": str(error), **run}
    return {"ok": False, "error": "verify result missing", **run}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--seed", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--total-time", type=float, default=600.0)
    parser.add_argument("--local-episode-sec", type=float, default=25.0)
    parser.add_argument("--global-episode-sec", type=float, default=120.0)
    parser.add_argument("--threads", type=int, default=12)
    parser.add_argument("--base-remove", type=int, default=3)
    parser.add_argument("--growth", type=float, default=1.70)
    parser.add_argument("--reserve-sec", type=float, default=20.0)
    parser.add_argument("--max-continuations", type=int, default=2,
                        help="same-direction restart-from-deepest-partial attempts")
    parser.add_argument("--type-branch-limit", type=int, default=1,
                        help="remaining types scheduled per node; 1 keeps hard-first ordering strict")
    parser.add_argument("--random-priority-types", action="store_true",
                        help="opt-in complete type-order shuffle (disables hard-first ordering)")
    parser.add_argument("--rng-seed", type=int, default=20261209)
    parser.add_argument("--initial-seed-is-best", action="store_true", default=True)
    args = parser.parse_args()

    input_path = args.input.resolve()
    binary = args.binary.resolve()
    seed_path = args.seed.resolve()
    output = args.output.resolve()
    if output.exists():
        shutil.rmtree(output)
    output.mkdir(parents=True, exist_ok=True)

    input_doc = read_json(input_path)
    seed_doc = read_json(seed_path)
    if seed_doc.get("schema") != "face-layout-poses/v1":
        raise SystemExit("seed must use face-layout-poses/v1")
    placements = seed_doc.get("placements", [])
    if not isinstance(placements, list) or not placements:
        raise SystemExit("seed must contain placements")
    quantity = sum(int(p.get("quantity", 1)) for p in input_doc.get("parts", []))
    if len(placements) != quantity:
        raise SystemExit(f"seed has {len(placements)} parts, inventory has {quantity}")
    heights = part_heights(input_doc)
    initial_lid = layout_lid(placements, input_doc, heights)

    best_path = output / "best-layout.json"
    save_layout(best_path, placements)
    initial_verify_dir = output / "verify-initial"
    initial_verify = verify_layout(binary, input_doc, input_path, best_path,
                                   initial_verify_dir, args.threads)
    if initial_verify.get("ok"):
        initial_lid = float(initial_verify.get("lid_lift_mm", initial_lid))

    start = time.monotonic()
    episode_index = 0
    failure_streak = 0
    direction_index = 0
    best_lid = initial_lid
    active_seed_placements: list[dict[str, Any]] | None = None
    active_direction: str | None = None
    active_k = 0
    continuation_attempts = 0
    episodes: list[dict[str, Any]] = []
    overall_peak_rss_kb = 0
    directions = list(DIRECTIONS)
    print(f"directed_lns start best_lid={best_lid:.6f} parts={len(placements)}", flush=True)

    while True:
        elapsed = time.monotonic() - start
        remaining = args.total_time - elapsed - args.reserve_sec
        if remaining < 6.0:
            break
        if active_seed_placements is not None:
            direction = active_direction or "top"
            k = active_k
            partial = [copy.deepcopy(p) for p in active_seed_placements]
            removed_type_ids: list[str] = []
            continuation = True
        else:
            direction = "empty" if failure_streak > 0 and (
                args.base_remove * (args.growth ** failure_streak) >= len(placements)
            ) else directions[direction_index % len(directions)]
            requested_k = int(round(args.base_remove * (args.growth ** failure_streak)))
            k = min(len(placements), max(1, requested_k))
            continuation = False
            rng = random.Random(args.rng_seed ^ (episode_index * 0x9E3779B97F4A7C15))
            remove_indices = select_remove_indices(placements, direction, k,
                                                   input_doc, heights, rng)
            removed_type_ids = sorted({str(placements[i].get("type_id", ""))
                                       for i in remove_indices})
            partial = partial_layout(placements, remove_indices)
        default_budget = args.global_episode_sec if direction == "empty" or k >= len(placements) else args.local_episode_sec
        budget = min(default_budget, remaining)
        if budget < 5.0:
            break

        episode_index += 1
        ep_dir = output / "episodes" / f"{episode_index:03d}"
        ep_dir.mkdir(parents=True, exist_ok=True)
        rng = random.Random(args.rng_seed ^ (episode_index * 0x9E3779B97F4A7C15))
        priority_types = (make_priority_types(input_doc, rng)
                          if args.random_priority_types else None)
        ep_input = make_episode_input(input_doc, ep_dir, budget, priority_types,
                                      args.type_branch_limit)
        ep_seed = ep_dir / "seed.json"
        if partial:
            save_layout(ep_seed, partial)
        else:
            ep_seed = None
        solver_out = ep_dir / "search"
        command = [
            str(binary), "--input", str(ep_input), "--output", str(solver_out),
            "--face-tiling", "--contact-groups",
            "--improve-after-solution", "--no-checkpoint", "--no-scad",
            "--threads", str(args.threads), "--time", str(budget),
        ]
        if ep_seed is not None:
            command.extend(["--layout-seed", str(ep_seed)])
        print(f"[episode {episode_index:03d}] direction={direction} k={k} "
              f"remaining={len(partial)}/{quantity} budget={budget:.1f}s "
              f"continuation={continuation} attempt={continuation_attempts}", flush=True)
        run = run_process(command, budget + 60.0,
                          ep_dir / "solver.stdout", ep_dir / "solver.stderr")
        overall_peak_rss_kb = max(overall_peak_rss_kb, run["peak_rss_kb"])
        parsed = parse_solution(input_doc, solver_out / "result.json", heights)
        improved = False
        next_active_seed: list[dict[str, Any]] | None = None
        if parsed["lid"] is not None and parsed["lid"] < best_lid - 1e-6:
            best_lid = float(parsed["lid"])
            placements = parsed["placements"]
            save_layout(best_path, placements)
            improved = True
            failure_streak = 0
            continuation_attempts = 0
            print(f"[episode {episode_index:03d}] IMPROVED lid={best_lid:.6f}", flush=True)
        elif parsed["lid"] is not None:
            print(f"[episode {episode_index:03d}] complete but not better "
                  f"lid={parsed['lid']:.6f}", flush=True)
            failure_streak += 1
            direction_index += 1
            continuation_attempts = 0
        else:
            print(f"[episode {episode_index:03d}] no complete layout "
                  f"status={parsed['status']} max_placed={parsed['max_placed']} "
                  f"deepest_partial={len(parsed.get('deepest_partial', []))}", flush=True)
            deepest = parsed.get("deepest_partial", [])
            # A time limit is not evidence that the direction is exhausted.
            # If the episode advanced a partial layout, continue that same
            # direction from the deepest partial before switching.
            if deepest and len(deepest) >= len(partial) and (
                    len(deepest) > len(partial) or
                    continuation_attempts < max(0, args.max_continuations)):
                next_active_seed = [copy.deepcopy(p) for p in deepest]
                continuation_attempts += 1
                print(f"[episode {episode_index:03d}] continue same direction "
                      f"from {len(deepest)} parts", flush=True)
            else:
                failure_streak += 1
                direction_index += 1
                continuation_attempts = 0

        active_seed_placements = next_active_seed
        if active_seed_placements is None:
            active_direction = None
            active_k = 0
        else:
            active_direction = direction
            active_k = k

        row = {
            "episode": episode_index,
            "direction": direction,
            "remove_k": k,
            "seed_parts": len(partial),
            "budget_sec": budget,
            "priority_types": (priority_types if priority_types is not None else
                               input_doc.get("search", {}).get("priority_types", [])),
            "solver_status": parsed["status"],
            "solver_max_placed": parsed["max_placed"],
            "solver_solutions": parsed["solutions"],
            "episode_lid": parsed["lid"],
            "improved": improved,
            "best_lid": best_lid,
            "failure_streak_after": failure_streak,
            "wall_sec": run["wall_sec"],
            "peak_rss_kb": run["peak_rss_kb"],
            "returncode": run["returncode"],
            "timed_out": run["timed_out"],
            "episode_dir": str(ep_dir),
            "remove_types": removed_type_ids,
            "continuation": continuation,
            "continuation_attempts_after": continuation_attempts,
            "deepest_partial": len(parsed.get("deepest_partial", [])),
            "next_seed_parts": len(active_seed_placements) if active_seed_placements is not None else 0,
        }
        episodes.append(row)
        with (output / "episodes.jsonl").open("a", encoding="utf-8") as handle:
            handle.write(json.dumps(row, ensure_ascii=False) + "\n")

    final_verify_dir = output / "verify-best"
    final_verify = verify_layout(binary, input_doc, input_path, best_path,
                                 final_verify_dir, args.threads)
    summary = {
        "schema": "directed-lns-summary/v1",
        "input": str(input_path),
        "seed": str(seed_path),
        "binary": str(binary),
        "total_time_sec": args.total_time,
        "episodes": episode_index,
        "initial_lid": initial_lid,
        "best_lid": best_lid,
        "improved_over_seed": best_lid < initial_lid - 1e-6,
        "best_layout": str(best_path),
        "overall_peak_rss_kb": overall_peak_rss_kb,
        "episode_rows": episodes,
        "initial_verify": initial_verify,
        "final_verify": final_verify,
    }
    write_json(output / "summary.json", summary)
    print(json.dumps({
        "episodes": episode_index,
        "initial_lid": initial_lid,
        "best_lid": best_lid,
        "improved": summary["improved_over_seed"],
        "overall_peak_rss_kb": overall_peak_rss_kb,
        "final_verify_ok": final_verify.get("ok"),
        "summary": str(output / "summary.json"),
    }, ensure_ascii=False, indent=2))
    return 0 if final_verify.get("ok") else 1


if __name__ == "__main__":
    raise SystemExit(main())
