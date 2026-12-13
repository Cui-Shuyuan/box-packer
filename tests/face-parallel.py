"""Smoke tests for parallel first-solution search and exact state deduplication."""
import argparse
import json
from pathlib import Path
import struct
import subprocess
import tempfile


def fixture(edge, height, quantity):
    return {
        "box": {"inner_size_mm": [edge, edge, height], "max_lid_mm": 0},
        "search": {
            "allow_layers": True,
            "min_contact_faces": 3,
            "first_solution_only": True,
            "max_anchor_faces_per_part": 6,
        },
        "parts": [{
            "id": "identical-cube",
            "phase": "fixed_box",
            "quantity": quantity,
            "geometry": {"type": "box", "size_mm": [10, 10, 10]},
        }],
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("binary", nargs="?", type=Path, default=Path("bin/cavity-packer.exe"))
    executable = parser.parse_args().binary.resolve()
    scratch = Path(".build-tmp")
    scratch.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=scratch) as workspace:
        root = Path(workspace)

        def run(name, problem, threads, time=10, resume=None, extra=()):
            target = root / name
            target.mkdir()
            source = target / "input.json"
            source.write_text(json.dumps(problem), encoding="utf-8")
            command = [
                str(executable), "--face-tiling", "--threads", str(threads), "--time", str(time),
                "--input", str(source), "--output", str(target),
            ]
            if resume is not None:
                command += ["--resume", str(resume)]
            command.extend(extra)
            subprocess.run(command, check=True, capture_output=True, timeout=30)
            return json.loads((target / "result.json").read_text(encoding="utf-8"))

        corner = run("single-corner", fixture(25, 10, 1), 8)
        assert corner["layout_symmetry_dedup"] and corner["unique_states"] == 2 and corner["duplicates"] == 3, corner

        lookahead = run("single-corner-lookahead", fixture(25, 10, 1), 8,
                        extra=("--box-aabb-lookahead-prune",))
        assert lookahead["box_aabb_lookahead_prune"]["enabled"], lookahead
        assert lookahead["max_placed"] == corner["max_placed"], lookahead
        assert lookahead["solutions"] == corner["solutions"], (lookahead, corner)

        exact_fast = run("single-corner-box-fast-exact-prune", fixture(25, 10, 1), 8,
                         extra=("--largest-remaining-cavity-exact-prune",))
        exact_stats = exact_fast["largest_remaining_cavity_prune"]
        assert exact_stats["box_fast_checks"] > 0, exact_fast
        assert exact_stats["cavity_exact_checks"] == 0, exact_fast
        assert exact_fast["solutions"] == corner["solutions"], (exact_fast, corner)

        nominal_corner = fixture(32, 13, 1)
        nominal_corner["search"].update(
            geometric_packing=True, nominal_three_contacts=True, batch_by_part=True,
            fitted_contact_bands=True, contact_tol_mm=2, rectangular_cavity_filter=True,
        )
        nominal = run("nominal-single-corner", nominal_corner, 8)
        assert nominal["nominal_three_contacts"] and nominal["layout_symmetry_dedup"]
        assert nominal["unique_states"] == 2 and nominal["duplicates"] == 3, nominal
        assert nominal["distinct_layouts"] == 1, nominal

        priority = fixture(40, 24, 1)
        priority["search"].update(nominal_corner["search"])
        priority["parts"] = [
            {"id": "narrow-tall", "phase": "fixed_box", "quantity": 1,
             "geometry": {"type": "box", "size_mm": [6, 36, 18]}},
            {"id": "compact-short", "phase": "fixed_box", "quantity": 1,
             "geometry": {"type": "box", "size_mm": [12, 18, 8]}},
        ]
        group_mode = ("--contact-groups", "--no-checkpoint")
        ranked = run("groups-difficulty-priority", priority, 1, extra=group_mode)
        assert ranked["phase_order"] == "strict_difficulty_order", ranked
        compact, narrow = ranked["part_difficulty_order"]
        assert compact["area_ratio"] == narrow["area_ratio"]
        assert compact["score"] > narrow["score"]
        assert {part["type_id"] for part in ranked["solutions"][0]} == {
            "compact-short", "narrow-tall",
        }, ranked
        deferred = run("groups-difficulty-deferred", priority, 1,
                       extra=(*group_mode, "--defer-type", "compact-short"))
        assert deferred["part_difficulty_order"][-1]["type_id"] == "compact-short", deferred
        assert {part["type_id"] for part in deferred["solutions"][0]} == {
            "narrow-tall", "compact-short",
        }, deferred
        priority["search"]["priority_types"] = ["narrow-tall"]
        preferred = run("groups-difficulty-preferred", priority, 1, extra=group_mode)
        assert preferred["part_difficulty_order"][0]["type_id"] == "narrow-tall", preferred
        assert preferred["part_difficulty_order"][0]["type_id"] == "narrow-tall", preferred
        del priority["search"]["priority_types"]
        priority["parts"][0]["geometry"]["size_mm"] = [12, 18, 18]
        volume = run("groups-difficulty-volume", priority, 1, extra=group_mode)
        tall, short = volume["part_difficulty_order"]
        assert tall["area_ratio"] == short["area_ratio"]
        assert tall["volume_ratio"] > short["volume_ratio"] and tall["score"] > short["score"]
        assert volume["part_difficulty_order"][0]["type_id"] == "narrow-tall", volume

        priority["parts"].insert(0, {
            "id": "blocked-middle", "phase": "fixed_box", "quantity": 1,
            "geometry": {"type": "box", "size_mm": [50, 50, 50]},
        })
        priority["search"]["priority_types"] = ["narrow-tall", "blocked-middle"]
        for threads in (1, 4):
            blocked = run(f"groups-difficulty-blocked-{threads}", priority, threads, extra=group_mode)
            assert blocked["max_placed"] == 1, blocked
            assert blocked["part_batches"]["blocked-middle"] > 0, blocked
            assert blocked["part_batches"].get("compact-short", 0) == 0, blocked
            assert blocked["deepest_partial"][0]["type_id"] == "narrow-tall", blocked

        nominal_layered = fixture(22, 20, 2)
        nominal_layered["search"].update(nominal_corner["search"])
        nominal_layered["search"]["improve_after_solution"] = True
        reference = run("nominal-layered", nominal_layered, 1)
        measured = run("nominal-layered-profiled", nominal_layered, 1, extra=("--debug-profile",))
        for key in ("solutions", "unique_states", "expanded_states", "face_equation_checks", "cavity_screen"):
            assert measured[key] == reference[key], key
        phases = measured["debug_profile"]["phases"]
        for phase in ("cavity_moving_cover", "cavity_fixed_cover", "cavity_obstacle_subtraction",
                      "cavity_layer_decisions", "cavity_prefix_cache", "cavity_cell_membership"):
            assert phases[phase]["scope_entries"] > 0, phase
        local_cover = run("nominal-layered-local", nominal_layered, 1, extra=("--local-rect-cover",))
        assert local_cover["moving_cover_method"] == "precomputed_local_rectangles"
        for key in ("solutions", "unique_states", "expanded_states"):
            assert local_cover[key] == reference[key], key

        impossible = fixture(25, 20, 13)
        serial = run("serial-exhausted", impossible, 1)
        parallel = run("parallel-exhausted", impossible, 8)
        assert serial["representative_search_exhausted"] and parallel["representative_search_exhausted"]
        assert parallel["unique_states"] == serial["unique_states"], (parallel, serial)
        assert parallel["expanded_states"] == parallel["unique_states"], parallel
        assert parallel["peak_active_workers"] > 1, parallel
        assert sum(s["expanded"] for s in parallel["worker_stats"]) == parallel["expanded_states"]

        partial = run("parallel-interrupted", impossible, 8, time=.002)
        assert partial["status"] == "time_limit_reached", partial
        resumed = run("parallel-resumed", impossible, 8, resume=root / "parallel-interrupted/checkpoint.bin")
        assert resumed["representative_search_exhausted"] and resumed["unique_states"] == serial["unique_states"]
        assert resumed["max_placed"] == serial["max_placed"]

        saved = (root / "parallel-interrupted/checkpoint.bin").read_bytes()
        assert saved[:8] == b"FACECP18"
        hash_size = struct.unpack_from("<I", saved, 8)[0]
        old = root / "legacy.json"
        old.write_text(json.dumps({
            "schema": "face-tiling-checkpoint/v17",
            "input_hash": saved[12:12 + hash_size].decode(),
            "pending": [[]], "next": [], "deepest_partial": [], "discovered": [[]],
            "expanded": 0, "duplicates": 0, "matches": 0, "max_placed": 0, "elapsed_sec": 0,
        }), encoding="utf-8")
        command = [
            str(executable), "--face-tiling", "--convert-checkpoint",
            "--input", str(root / "parallel-interrupted/input.json"),
            "--resume", str(old), "--output", str(root / "converted"),
        ]
        migrated = subprocess.run(command, check=True, capture_output=True, text=True, timeout=20)
        binary = root / "converted/checkpoint.bin"
        again = subprocess.run(
            command[:-3] + [str(binary), "--output", str(root / "roundtrip")],
            check=True, capture_output=True, text=True, timeout=20,
        )
        migrated_digest = next(line for line in migrated.stdout.splitlines() if line.startswith("checkpoint_digest"))
        roundtrip_digest = next(line for line in again.stdout.splitlines() if line.startswith("checkpoint_digest"))
        assert migrated_digest == roundtrip_digest
        continued = run("legacy-resumed", impossible, 8, resume=binary)
        assert continued["representative_search_exhausted"] and continued["unique_states"] == serial["unique_states"]

        impossible["search"]["lazy_candidate_batch"] = 1
        lazy = run("lazy-serial", impossible, 1)
        assert lazy["representative_search_exhausted"] and lazy["unique_states"] == serial["unique_states"]
        assert lazy["worker_stats"][0]["batches"] > lazy["expanded_states"]
        assert lazy["worker_stats"][0]["backtracks"] > 0
        impossible["search"]["lazy_reuse_workspace"] = False
        uncached = run("lazy-without-cache", impossible, 1)
        assert uncached["unique_states"] == lazy["unique_states"]
        assert uncached["face_equation_checks"] == lazy["face_equation_checks"]
        assert lazy["duplicates"] < uncached["duplicates"]
        del impossible["search"]["lazy_reuse_workspace"]
        # Very short wall budgets can occasionally land between candidate
        # batches. Retry with slightly larger budgets until a checkpoint with
        # an in-progress cursor is captured; the search remains time-limited.
        paused = None
        lazy_checkpoint = None
        saved_cursors = b""
        for attempt, pause_seconds in enumerate((.002, .01, .02, .05, .1)):
            name = f"lazy-interrupted-{attempt}"
            paused = run(name, impossible, 8, time=pause_seconds)
            assert paused["status"] == "time_limit_reached", paused
            candidate_checkpoint = root / name / "checkpoint.bin"
            with candidate_checkpoint.open("rb") as f:
                assert f.read(8) == b"FACECP19"
                size = struct.unpack("<I", f.read(4))[0]
                f.seek(size + 40, 1)
                frames = struct.unpack("<Q", f.read(8))[0]
                assert frames > 0
                f.seek(-49 * frames, 2)
                saved_cursors = f.read()
            if any(flag & 2 for flag in saved_cursors[::49]):
                lazy_checkpoint = candidate_checkpoint
                break
        assert lazy_checkpoint is not None, "no in-progress candidate cursor saved"
        lazy_resumed = run("lazy-resumed", impossible, 8, resume=lazy_checkpoint)
        assert lazy_resumed["representative_search_exhausted"]
        assert lazy_resumed["unique_states"] == lazy["unique_states"]
        assert lazy_resumed["max_placed"] == lazy["max_placed"]
        assert lazy_resumed["expanded_states"] == lazy["expanded_states"]

        # Kill an active search after it has replaced its first autosave.
        # There is no exit-time result or checkpoint write after this kill.
        live = root / "lazy-live"
        live.mkdir()
        source = live / "input.json"
        source.write_text(json.dumps(impossible), encoding="utf-8")
        command = [
            str(executable), "--face-tiling", "--threads", "8", "--time", "5",
            "--checkpoint-every-sec", ".001", "--input", str(source), "--output", str(live),
        ]
        autosaves = 0
        with subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True) as process:
            try:
                for line in process.stdout:
                    if line.startswith("checkpoint_autosaved "):
                        autosaves += 1
                        if autosaves == 2:
                            break
                assert autosaves == 2 and process.poll() is None
            finally:
                if process.poll() is None:
                    process.kill()
                _, errors = process.communicate(timeout=10)
        assert not errors, errors
        assert not (live / "result.json").exists()
        recovered = run("lazy-autosave-resumed", impossible, 8, resume=live / "checkpoint.bin")
        for key in ("representative_search_exhausted", "unique_states", "max_placed", "expanded_states"):
            assert recovered[key] == lazy[key], (key, recovered[key], lazy[key])

        priority = fixture(20, 10, 1)
        priority["parts"][0]["phase"] = "public_board"
        priority["parts"].append(dict(priority["parts"][0], id="preferred-fixed", phase="fixed_box"))
        priority["search"].update(lazy_candidate_batch=1, lazy_priority_types=["preferred-fixed"])
        first = run("lazy-priority", priority, 1)
        assert [t["type_id"] for t in first["solutions"][0]] == ["preferred-fixed", "identical-cube"]
        assert first["worker_stats"][0]["batches"] == 2

        continuous = fixture(25, 20, 2)
        continuous["search"].update(geometric_packing=True,batch_by_part=True,improve_after_solution=True)
        improved = run("geometric-improvement", continuous, 2)
        assert improved["representative_search_exhausted"] and improved["distinct_layouts"] >= 1
        assert improved["height_mm"] == 10

        rotation = fixture(18, 10, 3)
        rotation["parts"].append({
            "id": "smaller-box", "phase": "fixed_box", "quantity": 1,
            "geometry": {"type": "box", "size_mm": [8, 8, 10]},
        })
        rotation["search"].update(geometric_packing=True, batch_by_part=True, improve_after_solution=True,
                                  priority_types=["smaller-box"])
        rotated = run("rotating-exhausted", rotation, 1)
        assert rotated["representative_search_exhausted"] and not rotated["distinct_layouts"]
        assert rotated["phase_order"] == "rotating_types"
        assert set(rotated["part_batches"]) == {"identical-cube", "smaller-box"}
        assert rotated["worker_stats"][0]["same_depth_switches"] > 0
        assert rotated["worker_stats"][0]["backtracks"] > 0
        assert rotated["expanded_states"] == rotated["unique_states"]
        profiled = run("rotating-profiled", rotation, 1, extra=("--debug-profile",))
        for key in ("representative_search_exhausted", "unique_states", "expanded_states"):
            assert profiled[key] == rotated[key], (key, profiled[key], rotated[key])
        profile = profiled["debug_profile"]
        assert profile["worker_seconds_excluding_wait"] > 0
        measured = sum(phase["worker_seconds"] for phase in profile["phases"].values())
        assert abs(measured - profile["worker_seconds_total"]) < 1e-7
        assert profile["phases"]["equation_solving"]["scope_entries"] > 0

        # A zero-work v20 snapshot has the same cursor bytes as v19.
        run("rotating-unstarted", rotation, 1, time=1e-10)
        v20 = (root / "rotating-unstarted/checkpoint.bin").read_bytes()
        assert v20[:8] == b"FACECP20"
        v19 = root / "rotating-legacy.bin"
        v19.write_bytes(b"FACECP19" + v20[8:])
        migrated = run("rotating-migrated", rotation, 4, resume=v19)
        paused_rotation = run("rotating-paused", rotation, 1, time=.001)
        checkpoint = root / "rotating-paused/checkpoint.bin"
        resumed_rotation = run("rotating-resumed", rotation, 4, resume=checkpoint)
        for result in (migrated, resumed_rotation):
            for key in ("representative_search_exhausted", "unique_states", "expanded_states"):
                assert result[key] == rotated[key], (key, result[key], rotated[key])

        paper_last = run("deferred-exhausted", rotation, 1, resume=v19, extra=("--defer-type", "smaller-box"))
        assert paper_last["deferred_types"] == ["smaller-box"]
        assert paper_last["non_deferred_total"] == 3
        assert paper_last["max_non_deferred_placed"] > 0
        for key in ("representative_search_exhausted", "unique_states", "expanded_states"):
            assert paper_last[key] == rotated[key], (key, paper_last[key], rotated[key])

        thin = fixture(25, 12, 1)
        thin["parts"].append({
            "id":"paper", "phase":"fixed_box", "quantity":1,
            "geometry":{"type":"box", "size_mm":[10,10,.01]},
        })
        thin["search"].update(geometric_packing=True, batch_by_part=True, priority_types=["paper"])
        paper_finished = run("deferred-finished", thin, 1, extra=("--defer-type", "paper"))
        assert [p["type_id"] for p in paper_finished["solutions"][0]] == ["identical-cube", "paper"]
        # A 1 mm gap above the floor is valid when support is a preference.
        reference = root / "reference.json"
        ref = {"schema": "face-layout-poses/v1", "placements": [
            {"type_id": "identical-cube", "form_index": 0, "rotation_deg": 0, "position_mm": [0, 0, 1]},
            {"type_id": "identical-cube", "form_index": 0, "rotation_deg": 0, "position_mm": [10, 0, 1]},
        ]}
        reference.write_text(json.dumps(ref), encoding="utf-8")
        verify = [
            str(executable), "--face-tiling", "--input", str(root / "geometric-improvement/input.json"),
            "--output", str(root / "reference-output"), "--verify-layout", str(reference),
        ]
        subprocess.run(verify, check=True, capture_output=True, timeout=20)
        ref["placements"][1]["position_mm"][0] = 9.5
        reference.write_text(json.dumps(ref), encoding="utf-8")
        invalid = subprocess.run(verify, capture_output=True, text=True, timeout=20)
        assert invalid.returncode != 0 and "reference item 2" in invalid.stderr

        # Resume from a certified 20 mm stack with an unexpanded root. The
        # existing complete layout must not end the search for a lower one.
        continuous["search"]["batch_by_part"] = False
        run("improvement-hash", continuous, 1)
        compiled = (root / "improvement-hash/checkpoint.bin").read_bytes()
        hash_size = struct.unpack_from("<I", compiled, 8)[0]
        cube = {"type_id": "identical-cube", "height_mm": 10,
                "outer_mm": [[0, 0], [10, 0], [10, 10], [0, 10]]}
        existing = root / "improvement-input.json"
        existing.write_text(json.dumps({
            "schema": "face-tiling-checkpoint/v17",
            "input_hash": compiled[12:12 + hash_size].decode(),
            "pending": [[]], "next": [[dict(cube, z_mm=0), dict(cube, z_mm=10)]],
            "deepest_partial": [], "discovered": [[]],
            "expanded": 0, "duplicates": 0, "matches": 0, "max_placed": 2, "elapsed_sec": 0,
        }), encoding="utf-8")
        better = run("improvement-resumed", continuous, 1, resume=existing)
        assert set(better["solution_heights_mm"]) == {10, 20}
        assert better["height_mm"] == 10

        print(
            "Four corners merged; one interchangeable type used",
            parallel["peak_active_workers"], "workers;",
            parallel["unique_states"], "unique states with both thread counts;",
            "interrupted and migrated checkpoints resumed to the same result.",
        )
        print("One-candidate search backtracks, saves a live cursor, restores the same states, and follows part priority.")
        print("Timed checkpoints replaced successfully and resumed after a forced termination.")
        print("Geometric search rotates types, backtracks naturally, counts both kinds of switches, and resumes v19/v20.")


if __name__ == "__main__":
    main()
