#!/usr/bin/env python3
"""Acceptance tests for the single-step floating layout graph (v2)."""
import copy
import json
import math
import os
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FIXTURES = Path(__file__).resolve().parent / "fixtures" / "layout-graph"


def run(binary, problem, name, seconds, extra=(), seed_layout=None):
    with tempfile.TemporaryDirectory(dir=ROOT / ".build-tmp") as workspace:
        workspace = Path(workspace)
        output = workspace / name
        output.mkdir()
        source = output / "input.json"
        if isinstance(problem, Path):
            source = problem
        else:
            source.write_text(json.dumps(problem), encoding="utf-8")
        command = [
            str(binary), "--input", str(source), "--output", str(output),
            "--face-tiling", "--contact-groups", "--no-checkpoint",
            "--threads", "1", "--time", str(seconds), "--no-scad",
            *extra,
        ]
        if seed_layout is not None:
            seed_path = workspace / "seed.json"
            seed_path.write_text(json.dumps(seed_layout), encoding="utf-8")
            command += ["--layout-seed", str(seed_path)]
        env=os.environ.copy()
        env["PACKER_CONTACT_GRAPH_VALIDATE"]="1"
        env["PACKER_CLEARANCE_VALIDATE_PRUNE"]="1"
        env["PACKER_COLD_STATE_VALIDATE"]="1"
        env["PACKER_COMPACT_PENDING_CANDIDATE_VALIDATE"]="1"
        completed = subprocess.run(command, check=True, capture_output=True,
                                   text=True, timeout=30, env=env)
        assert completed.stderr == "", completed.stderr
        return json.loads((output / "result.json").read_text(encoding="utf-8"))


def pose_key(p):
    return (p["type_id"], tuple(round(v, 6) for v in p["position_mm"]),
            round(p["rotation_deg"], 6), round(p["height_mm"], 6))


def bbox(p):
    xs = [q[0] for q in p["outer_mm"]]
    ys = [q[1] for q in p["outer_mm"]]
    return min(xs), min(ys), max(xs), max(ys)


def has_floating_pose(layout):
    for i, tile in enumerate(layout):
        if tile["z_mm"] <= 1e-7:
            continue
        ax0, ay0, ax1, ay1 = bbox(tile)
        supported = False
        for j, other in enumerate(layout):
            if i == j or abs(other["z_mm"] + other["height_mm"] - tile["z_mm"]) > 1e-6:
                continue
            bx0, by0, bx1, by1 = bbox(other)
            if min(ax1, bx1) - max(ax0, bx0) > 1e-6 and \
               min(ay1, by1) - max(ay0, by0) > 1e-6:
                supported = True
                break
        if not supported:
            return True
    return False


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("binary", nargs="?", type=Path,
                        default=ROOT / "bin" / "cavity-packer")
    binary = parser.parse_args().binary.resolve()
    (ROOT / ".build-tmp").mkdir(exist_ok=True)

    # Completing one arrangement must leave time to find a lower lid lift.
    # Plenty of poses have the same height and must not add another solution.
    budget_problem = json.loads((FIXTURES / "early-move.json").read_text(encoding="utf-8"))
    budget_problem["box"] = {"inner_size_mm": [25, 25, 4], "max_lid_mm": 10}
    budget_problem["parts"] = [{
        "id": "small", "phase": "fixed_box", "quantity": 2,
        "geometry": {"type": "box", "size_mm": [8, 8, 6]},
    }]
    budget_problem["search"]["priority_types"] = ["small"]
    # This case specifically exercises the legacy non-hard height-repair
    # policy; hard incumbent pruning is tested separately below.
    budget_problem["search"]["layout_graph_hard_height_prune"] = False
    budget = run(binary, budget_problem, "v2-lid-budget", 1,
                 ("--improve-after-solution",))
    improvements = budget["layout_graph_search"]["lid_improvements"]
    assert [r["lid_lift_mm"] for r in improvements] == [4, 2], improvements
    assert budget["status"] in ("time_limit_reached", "contact_groups_exhausted"), budget["status"]
    assert budget["solution_heights_mm"] == [8, 6], budget["solution_heights_mm"]
    assert len(budget["solutions"]) == len(improvements)
    repair = budget["layout_graph_search"]["height_repair"]
    assert repair["enabled"], repair
    assert repair["limit_updates"] == 2, repair
    assert repair["nodes_started"] > 0 and repair["down_children"] > 0, repair

    budget_problem["box"]["inner_size_mm"][2] = 6
    closed = run(binary, budget_problem, "v2-zero-lid", 0, ("--improve-after-solution",))
    graph = closed["layout_graph_search"]
    assert closed["stop_reason"] == "zero_lid_reached", closed["stop_reason"]
    assert [r["lid_lift_mm"] for r in graph["lid_improvements"]] == [2, 0], graph["lid_improvements"]
    assert graph["zero_lid_reached"] and not graph["exhausted"] and not graph["timed_out"], graph
    assert closed["lid_lift_mm"] == 0

    budget_problem["box"] = {"inner_size_mm": [8, 8, 5], "max_lid_mm": 1}
    budget_problem["parts"][0]["quantity"] = 1
    exhausted = run(binary, budget_problem, "v2-exhausted", 0, ("--improve-after-solution",))
    graph = exhausted["layout_graph_search"]
    assert exhausted["stop_reason"] == "contact_groups_exhausted", exhausted["stop_reason"]
    assert graph["exhausted"] and not graph["timed_out"] and not graph["zero_lid_reached"], graph
    assert graph["pending_tasks_at_exit"] == graph["queue_dropped_tasks"] == 0, graph
    assert exhausted["lid_lift_mm"] == 1

    # Per-depth beam control: K starts at 1, the finite frontier defers a node,
    # and the widening pass doubles K to 2 before exhaustion.
    beam_problem = json.loads((FIXTURES / "early-move.json").read_text(encoding="utf-8"))
    beam_problem["box"] = {"inner_size_mm": [8, 8, 5], "max_lid_mm": 1}
    # Preserve the beam-widening scenario; hard pruning can make the finite
    # frontier vanish before the second K pass.
    beam_problem["search"]["layout_graph_hard_height_prune"] = False
    beam_problem["parts"] = [
        {"id": "small", "phase": "fixed_box", "quantity": 1,
         "geometry": {"type": "box", "size_mm": [8, 8, 6]}},
        {"id": "other", "phase": "fixed_box", "quantity": 1,
         "geometry": {"type": "box", "size_mm": [8, 8, 6]}},
    ]
    beam_problem["search"]["priority_types"] = ["small"]
    beam_problem["search"]["layout_graph_type_branch_limit"] = 2
    beam_problem["search"]["layout_graph_beam_width"] = 1
    beam_problem["search"]["layout_graph_beam_max_width"] = 8
    widened = run(binary, beam_problem, "v2-beam-widen", 0,
                  ("--improve-after-solution",))
    beam = widened["layout_graph_search"]["beam_search"]
    assert beam["enabled"] and beam["start_width"] == 1, beam
    assert beam["final_width"] == 2 and beam["passes"] >= 1, beam
    assert beam["promoted_nodes"] >= 1 and beam["frontier_exhausted"], beam
    assert not beam["width_cap_hit"] and widened["status"] == "contact_groups_exhausted", beam

    # Hitting the configured width cap with deferred nodes is incomplete, not
    # a proof of exhaustion.
    beam_problem["search"]["layout_graph_beam_max_width"] = 1
    capped = run(binary, beam_problem, "v2-beam-cap", 0,
                 ("--improve-after-solution",))
    capped_beam = capped["layout_graph_search"]["beam_search"]
    assert capped_beam["width_cap_hit"], capped_beam
    assert not capped_beam["frontier_exhausted"], capped_beam
    assert capped["status"] == "frontier_incomplete", capped["status"]

    # Strict add-only layer barrier: select top-K after each layer is
    # quiescent, widen K, reuse already expanded nodes, then terminate as an
    # exact policy frontier when no unexpanded node remains.
    beam_problem["search"]["layout_graph_beam_mode"] = "layer_barrier"
    beam_problem["search"]["layout_graph_beam_width"] = 1
    beam_problem["search"]["layout_graph_beam_max_width"] = 8
    strict = run(binary, beam_problem, "v2-strict-layer-beam", 0,
                 ("--improve-after-solution",))
    strict_beam = strict["layout_graph_search"]["beam_search"]
    assert strict_beam["strict_layer_barrier"], strict_beam
    assert strict_beam["strict_new_nodes_expanded"] > 0, strict_beam
    assert strict_beam["frontier_exhausted"], strict_beam
    assert strict_beam["post_beam_repair_ran"], strict_beam
    assert strict_beam["post_beam_repair_seeded_tasks"] > 0, strict_beam
    assert strict["status"] == "contact_groups_exhausted", strict["status"]

    beam_problem["search"]["layout_graph_beam_max_width"] = 1
    strict_capped = run(binary, beam_problem, "v2-strict-layer-beam-cap", 0,
                        ("--improve-after-solution",))
    strict_capped_beam = strict_capped["layout_graph_search"]["beam_search"]
    assert strict_capped_beam["width_cap_hit"], strict_capped_beam
    assert not strict_capped_beam["frontier_exhausted"], strict_capped_beam
    assert strict_capped["status"] == "frontier_incomplete", strict_capped["status"]

    budget_problem["search"]["layout_graph_memory_guard_mb"] = 1
    guarded = run(binary, budget_problem, "v2-memory-guard", 0, ("--improve-after-solution",))
    guarded_graph = guarded["layout_graph_search"]
    assert guarded_graph["memory_guard_hit"], guarded_graph
    assert guarded["stop_reason"] == "resource_limit_reached", guarded["stop_reason"]
    del budget_problem["search"]["layout_graph_memory_guard_mb"]

    # Structural Full/Drop-one test, including all requested example edges,
    # shuffled registration and contact-transcription invariance.
    subprocess.run(["python3", str(ROOT / "tests" / "layout-graph-index.py")],
                   check=True)
    subprocess.run(["python3", str(ROOT / "tests" / "height-interval.py")],
                   check=True)

    # Stagnation-triggered macro perturbation: once a complete incumbent is
    # stalled, release a related group of parts and queue focused reinsertion.
    wall_problem = {
        "input_version": "wall-escape-test-v1",
        "box": {"inner_size_mm": [20, 10, 3], "max_lid_mm": 10},
        "search": {
            "allow_layers": True,
            "min_contact_faces": 3,
            "first_solution_only": True,
            "max_anchor_faces_per_part": 6,
            "geometric_packing": True,
            "nominal_three_contacts": True,
            "batch_by_part": True,
            "fitted_contact_bands": True,
            "contact_tol_mm": 2,
            "rectangular_cavity_filter": True,
            "layout_graph_wall_escape": True,
            "layout_graph_wall_stagnation_expansions": 1,
            "layout_graph_wall_escape_cooldown_sec": 0,
            "layout_graph_wall_remove_count": 2,
            "layout_graph_wall_max_trials": 2,
            "layout_graph_repair_lateral_limit": 1,
            "layout_graph_candidate_seed": 12345,
            "layout_graph_hard_height_prune": False,
        },
        "parts": [{
            "id": "a", "phase": "fixed_box", "quantity": 2,
            "geometry": {"type": "box", "size_mm": [5, 5, 5]},
        }],
    }
    wall_seed = {
        "schema": "face-layout-poses/v1",
        "placements": [
            {"type_id": "a", "form_index": 0, "rotation_deg": 0,
             "position_mm": [0, 0, 0]},
            {"type_id": "a", "form_index": 0, "rotation_deg": 0,
             "position_mm": [5, 0, 0]},
        ],
    }
    wall = run(binary, wall_problem, "v2-wall-escape", 1,
               ("--improve-after-solution",), seed_layout=wall_seed)
    assert wall["layout_graph_search"]["candidate_order_randomized"] is True, wall["layout_graph_search"]
    wall_info = wall["layout_graph_search"]["wall_escape"]
    assert wall_info["enabled"], wall_info
    assert wall_info["wall_events"] > 0, wall_info
    assert wall_info["escape_trials"] > 0, wall_info
    assert wall_info["removed_parts"] >= 2, wall_info
    assert wall_info["focused_add_tasks"] > 0, wall_info
    assert wall_info["repair_lateral_limit"] == 1, wall_info
    # Hard incumbent pruning is a separate policy: the just-found layout is
    # persisted, its top becomes the live threshold, and same-height/above
    # children are no longer generated.
    hard_problem = copy.deepcopy(wall_problem)
    hard_problem["search"]["layout_graph_wall_escape"] = False
    hard_problem["search"]["layout_graph_hard_height_prune"] = True
    hard_result = run(binary, hard_problem, "v2-hard-height-prune", 1,
                      ("--improve-after-solution",), seed_layout=wall_seed)
    hard = hard_result["layout_graph_search"]["hard_height_prune"]
    assert hard["enabled"] is True, hard
    assert hard["incumbent_files_written"] > 0, hard
    assert hard_result["lid_lift_mm"] == 2, hard_result["lid_lift_mm"]

    # v2 supports floating intermediate nodes, single-step remove/add chains,
    # and records index lookups without scanning the whole graph.
    early_problem = json.loads((FIXTURES / "early-move.json").read_text(encoding="utf-8"))
    early_problem["search"]["layout_graph_hard_height_prune"] = False
    early = run(binary, early_problem, "v2-early", 8)
    graph = early["layout_graph_search"]
    assert graph["schema"] == "face-layout-graph-search/v2", graph["schema"]
    assert set(graph["edges"]) == {"add_one_part", "remove_one_part",
                                  "change_one_part_pose"}
    assert graph["node_ownership"] == "single_shared_layout_graph", graph
    assert graph["producer_state"] == "one_shared_producer_per_node_operation", graph
    assert graph["candidate_staging"] == "bounded_immediate_graph_insertion", graph
    assert graph["support_required_during_search"] is False
    assert graph["auto_drop_during_search"] is False
    assert graph["gravity_drop_after_complete"] is True
    assert graph["floating_node_examples"], graph
    assert any(has_floating_pose(event["layout"])
               for event in graph["floating_node_examples"]), graph["floating_node_examples"]
    assert graph["remove_preservation_examples"], graph
    assert graph["single_step_add_edges"] > 0
    assert graph["single_step_remove_edges"] > 0
    assert graph["single_step_move_edges"] > 0
    assert graph["executed_move_edges"] > 0, graph
    assert graph["move_examples"], graph
    for move_event in graph["move_examples"]:
        assert move_event["before_parts"] == move_event["after_parts"], move_event
        assert move_event["changed_pose_part_count"] == 1, move_event
        assert move_event["preserved_unrelated_parts"] == move_event["before_parts"] - 1, move_event
        before=[pose_key(p) for p in move_event["before_layout"]]
        after=[pose_key(p) for p in move_event["after_layout"]]
        assert len(before)==len(after)
        preserved=sum(1 for pose in before if pose in after)
        assert preserved==len(before)-1, (preserved, move_event)
    # Actual end-to-end chain: the moved node is followed by an add that grows
    # the layout, not merely a non-zero move counter.
    move_chain=graph["move_then_add_chain"]
    assert move_chain, graph
    move_then_add=False
    for left,right in zip(move_chain,move_chain[1:]):
        assert right["parent_id"]==left["node_id"], (left,right)
        if left["operation"]=="move" and right["operation"]=="add" and            right["parts"]==left["parts"]+1:
            move_then_add=True
    assert move_then_add, move_chain
    assert graph["neighbor_scans"] > 0
    assert graph["neighbor_pages_read"] > 0
    # Drop-one matches are link-only by default.  A match may create a direct
    # graph edge, but it must not schedule a new AddNext frontier.
    assert graph["neighbor_continuation_mode"] == "link_only", graph
    assert graph["neighbor_continuation_enabled"] is False, graph
    assert graph["neighbor_matches"] > 0, graph
    assert graph["neighbor_new_links"] >= 0, graph
    assert graph["neighbor_target_tasks"] == 0, graph
    assert graph["neighbor_continuation_started"] == 0, graph
    assert graph["neighbor_continuation_children"] == 0, graph

    # The historical add-continuation heuristic remains opt-in for A/B tests.
    continuation_problem = json.loads(
        (FIXTURES / "early-move.json").read_text(encoding="utf-8"))
    continuation_problem.setdefault("search", {})[
        "layout_graph_neighbor_continuation"] = True
    continued = run(binary, continuation_problem, "v2-neighbor-continuation", 2)
    continued_graph = continued["layout_graph_search"]
    assert continued_graph["neighbor_continuation_mode"] == \
        "link_and_add_continuation", continued_graph
    assert continued_graph["neighbor_continuation_enabled"] is True, continued_graph
    assert continued_graph["neighbor_target_tasks"] > 0, continued_graph
    assert continued_graph["neighbor_continuation_started"] > 0, continued_graph
    timing=graph["candidate_timing_breakdown"]
    assert timing["catalog_builds"]>0 and timing["planar_solves"]>0
    assert timing["z_interval_queries"]>0 and timing["candidate_validation_checks"]>0
    assert graph["index_full_hits"] > 0
    assert graph["index_drop_hits"] > 0
    assert graph["index_bucket_nodes_visited"] > 0
    assert graph["index_neighbor_queries"] > 0
    assert graph["candidate_generation_sec"] > 0
    assert graph["queue_peak"] > 0
    chain = graph["example_node_chain"]
    assert chain
    assert all(event["operation"] in ("root", "add", "remove", "move") for event in chain)
    assert graph["remove_preservation_examples"], graph
    assert any(event["operation"] == "add" for event in chain)
    for previous, current in zip(chain, chain[1:]):
        assert current["parent_id"] == previous["node_id"], (previous, current)
        assert abs(current["parts"] - previous["parts"]) <= 1, (previous, current)
    # The direct remove audit exposes the preserved upper-part layout too.
    remove_audits = [event for event in graph["rearrangement_events"]
                     if event["kind"] == "remove" and "before_layout" in event]
    assert remove_audits, graph["rearrangement_events"][:4]

    # Root regression: the planet board still yields exactly eight first-part
    # candidates and zero contact equations in the root face-first probe.
    real = run(binary, ROOT / "runs" / "bottom-assembly-face-first" / "input.json",
               "v2-root", 2)
    real_graph = real["layout_graph_search"]
    assert real.get("root_face_first_poses") == 8, real.get("root_face_first_poses")
    assert real_graph["root_first_candidates"] == 8, real_graph["root_first_candidates"]
    assert real_graph["root_first_contact_equations"] == 0, \
        real_graph["root_first_contact_equations"]
    # Persistent contact graph acceptance: exact graph identity must survive
    # add/remove/move paths, every effective edge endpoint must still exist in
    # the node layout, refs/hash must be self-consistent, and no stale per-Tile
    # edge vector may remain.
    provenance_problem = json.loads(
        (FIXTURES / "early-move.json").read_text(encoding="utf-8"))
    provenance_problem.setdefault("search", {})[
        "layout_graph_contact_provenance"] = True
    provenance = run(binary, provenance_problem,
                     "v2-contact-graph-provenance", 3)
    provenance_graph = provenance["layout_graph_search"]["graph_diagnostics"]
    assert provenance_graph["contact_provenance_enabled"], provenance_graph
    assert provenance_graph["contact_graph_exact_nodes"] > 0, provenance_graph
    assert provenance_graph["contact_graph_invariant_checks"] ==         provenance_graph["contact_graph_exact_nodes"], provenance_graph
    assert provenance_graph["contact_graph_invariant_failures"] == 0,         provenance_graph
    assert provenance_graph["legacy_tile_contact_edge_refs"] == 0,         provenance_graph
    assert provenance_graph["contact_graph_exact_nodes"] +         provenance_graph["contact_graph_lazy_fallback_nodes"] ==         provenance_graph["nodes"], provenance_graph
    assert provenance_graph["contact_graph_lazy_fallback_nodes"] == 0,         provenance_graph
    assert provenance_graph["contact_graph_exact_structural_attempts"] > 0,         provenance_graph
    assert provenance_graph["contact_graph_removed_edge_refs"] > 0,         provenance_graph
    assert provenance_graph["unique_contact_edge_ids"] > 0, provenance_graph

    # Phase B clearance/free-interval indexing and conservative pruning.
    clearance_problem = copy.deepcopy(provenance_problem)
    clearance_problem["search"]["layout_graph_clearance_prune"] = True
    clearance_problem["search"]["layout_graph_clearance_target_prune"] = True
    clearance = run(binary, clearance_problem,
                    "v2-clearance-prune", 3)
    clearance_graph = clearance["layout_graph_search"]["graph_diagnostics"]
    assert clearance_graph["clearance_prune_enabled"], clearance_graph
    assert clearance_graph["clearance_index_builds"] > 0, clearance_graph
    assert clearance_graph["clearance_interface_records"] > 0, clearance_graph
    assert clearance_graph["clearance_open_interface_records"] > 0,         clearance_graph
    assert clearance_graph["clearance_zero_gap_interface_records"] > 0,         clearance_graph
    assert clearance_graph["clearance_candidate_checks"] > 0, clearance_graph
    assert clearance_graph["clearance_target_checks"] > 0, clearance_graph
    assert clearance_graph["clearance_target_aabb_lookahead_checks"] > 0,         clearance_graph
    assert clearance_graph["clearance_target_prune_soundness_failures"] == 0,         clearance_graph
    assert clearance_graph[
        "clearance_target_aabb_lookahead_soundness_failures"] == 0,         clearance_graph
    assert clearance_graph["contact_graph_invariant_failures"] == 0,         clearance_graph
    assert clearance_graph["legacy_tile_contact_edge_refs"] == 0,         clearance_graph
    assert clearance_graph["contact_graph_exact_nodes"] +         clearance_graph["contact_graph_lazy_fallback_nodes"] ==         clearance_graph["nodes"], clearance_graph
    cold_problem = copy.deepcopy(clearance_problem)
    cold_problem["search"]["layout_graph_cold_state"] = True
    cold_problem["search"]["layout_graph_cold_state_start_nodes"] = 1000
    cold_problem["search"]["layout_graph_cold_state_interval_nodes"] = 200
    cold = run(binary, cold_problem, "v2-cold-state", 3)
    cold_graph = cold["layout_graph_search"]["graph_diagnostics"]
    assert cold_graph["cold_state_enabled"], cold_graph
    assert cold_graph["cold_state_sweeps"] > 0, cold_graph
    assert cold_graph["cold_state_released_nodes"] > 0, cold_graph
    assert cold_graph["cold_state_validation_checks"] > 0, cold_graph
    assert cold_graph["cold_state_validation_failures"] == 0, cold_graph
    assert cold_graph["contact_graph_invariant_failures"] == 0, cold_graph
    assert cold_graph["legacy_tile_contact_edge_refs"] == 0, cold_graph
    assert cold_graph["contact_graph_exact_nodes"] + \
        cold_graph["contact_graph_lazy_fallback_nodes"] == \
        cold_graph["nodes"], cold_graph

    # Strict cold-off/cold-on equivalence at a fixed node cap.  This is the
    # acceptance gate for cold/thaw semantics: reaching the same node budget is
    # not enough; the complete deterministic search trace counters must match.
    # Timings and RSS are intentionally excluded from the signature.
    equivalence_problem = copy.deepcopy(early_problem)
    equivalence_problem["search"].update({
        "layout_graph_candidate_seed": 20261212,
        "layout_graph_max_nodes": 5000,
        "layout_graph_cold_state_start_nodes": 100,
        "layout_graph_cold_state_interval_nodes": 50,
        "layout_graph_node_event_limit": 4096,
    })

    def fixed_cap_trace_signature(result):
        search = result["layout_graph_search"]
        diagnostics = search["graph_diagnostics"]
        return {
            "nodes": diagnostics["nodes"],
            "layout_tiles": diagnostics["layout_tiles"],
            "node_event_count": diagnostics["node_event_count"],
            "expanded_tasks": search["expanded_tasks"],
            "max_placed": search["max_placed"],
            "generated_children": search["generated_children"],
            "add_edges": search["add_edges"],
            "blocker_scans": search["blocker_scans"],
            "single_step_move_edges": search["single_step_move_edges"],
            "single_step_remove_edges": search["single_step_remove_edges"],
            "executed_move_edges": search["executed_move_edges"],
            "index_full_lookups": search["index_full_lookups"],
            "index_full_hits": search["index_full_hits"],
            "index_drop_lookups": search["index_drop_lookups"],
            "index_drop_hits": search["index_drop_hits"],
            "index_explicit_edges": search["index_explicit_edges"],
            "neighbor_scans": search["neighbor_scans"],
            "neighbor_pages_read": search["neighbor_pages_read"],
            "neighbor_matches": search["neighbor_matches"],
            "neighbor_new_links": search["neighbor_new_links"],
            "root_first_candidates": search["root_first_candidates"],
            "root_first_contact_equations":
                search["root_first_contact_equations"],
            "validated_rearrangements": search["validated_rearrangements"],
            "accepted_rearrangement_layouts":
                search["accepted_rearrangement_layouts"],
            "pending_tasks_at_exit": search["pending_tasks_at_exit"],
            "truncated_tasks": search["truncated_tasks"],
            "type_candidate_child_counts":
                search["type_candidate_child_counts"],
            "type_candidate_generation_attempts":
                search["type_candidate_generation_attempts"],
        }

    equivalence_problem["search"]["layout_graph_cold_state"] = False
    cold_off = run(binary, equivalence_problem, "v2-cold-equivalence-off", 20)
    equivalence_problem["search"]["layout_graph_cold_state"] = True
    cold_on = run(binary, equivalence_problem, "v2-cold-equivalence-on", 20)
    cold_off_search = cold_off["layout_graph_search"]
    cold_on_search = cold_on["layout_graph_search"]
    cold_on_diagnostics = cold_on_search["graph_diagnostics"]
    assert cold_off_search["graph_diagnostics"]["nodes"] == 5000,         cold_off_search["graph_diagnostics"]
    assert cold_on_diagnostics["nodes"] == 5000, cold_on_diagnostics
    assert cold_on_diagnostics["cold_state_released_nodes"] > 0, \
        cold_on_diagnostics
    assert cold_on_diagnostics["cold_state_thawed_nodes"] > 0, \
        cold_on_diagnostics
    assert cold_on_diagnostics["cold_state_estimated_bytes_released"] > 0, \
        cold_on_diagnostics
    assert cold_on_diagnostics["cold_state_validation_failures"] == 0, \
        cold_on_diagnostics
    assert cold_on_diagnostics["cold_state_operation_state_preserved"] is True
    assert cold_on_diagnostics["cold_state_geometry_identity"] == "exact_key"
    assert cold_on_diagnostics["cold_state_release_geometry_guard"] == \
        "exact_profile_polygon"
    assert cold_on_diagnostics["cold_state_cold_tile_bytes"] < \
        cold_on_diagnostics["cold_state_compact_tile_bytes"], \
        cold_on_diagnostics
    cold_off_signature = fixed_cap_trace_signature(cold_off)
    cold_on_signature = fixed_cap_trace_signature(cold_on)
    assert cold_off_signature == cold_on_signature, {
        "cold_off": cold_off_signature,
        "cold_on": cold_on_signature,
    }

    # The 20k-cap pass guards against accidental small-scale agreement.  This
    # input exhausts before the cap, so the comparison covers the complete
    # deterministic frontier rather than a truncation point.
    equivalence_problem["search"]["layout_graph_max_nodes"] = 20000
    equivalence_problem["search"]["layout_graph_cold_state"] = False
    cold_off_20k = run(binary, equivalence_problem,
                       "v2-cold-equivalence-20k-off", 30)
    equivalence_problem["search"]["layout_graph_cold_state"] = True
    cold_on_20k = run(binary, equivalence_problem,
                      "v2-cold-equivalence-20k-on", 30)
    cold_off_20k_search = cold_off_20k["layout_graph_search"]
    cold_on_20k_search = cold_on_20k["layout_graph_search"]
    cold_on_20k_diagnostics = cold_on_20k_search["graph_diagnostics"]
    assert not cold_off_20k_search["timed_out"], \
        cold_off_20k_search.get("failure_reason")
    assert not cold_on_20k_search["timed_out"], \
        cold_on_20k_search.get("failure_reason")
    assert cold_off_20k_search["exhausted"] or \
        cold_off_20k_search["graph_node_limit_hit"], \
        cold_off_20k_search.get("failure_reason")
    assert cold_on_20k_search["exhausted"] or \
        cold_on_20k_search["graph_node_limit_hit"], \
        cold_on_20k_search.get("failure_reason")
    assert cold_on_20k_diagnostics["cold_state_released_nodes"] > 0, \
        cold_on_20k_diagnostics
    assert cold_on_20k_diagnostics["cold_state_validation_failures"] == 0, \
        cold_on_20k_diagnostics
    assert fixed_cap_trace_signature(cold_off_20k) == \
        fixed_cap_trace_signature(cold_on_20k), {
            "cold_off": fixed_cap_trace_signature(cold_off_20k),
            "cold_on": fixed_cap_trace_signature(cold_on_20k),
        }

    # Option B prototype: suspended candidate tails may be compacted and
    # rematerialized.  Immediate candidates are untouched, and the complete
    # deterministic trace must remain identical.
    equivalence_problem["search"]["layout_graph_max_nodes"] = 2000
    equivalence_problem["search"]["layout_graph_cold_state"] = False
    equivalence_problem["search"]["layout_graph_compact_pending_candidates"] = False
    compact_off = run(binary, equivalence_problem,
                      "v2-compact-pending-off", 30)
    equivalence_problem["search"]["layout_graph_compact_pending_candidates"] = True
    compact_on = run(binary, equivalence_problem,
                     "v2-compact-pending-on", 30)
    compact_off_search = compact_off["layout_graph_search"]
    compact_on_search = compact_on["layout_graph_search"]
    compact_on_diagnostics = compact_on_search["graph_diagnostics"]
    assert compact_on_diagnostics["compact_pending_candidates_enabled"] is True
    assert compact_on_diagnostics["compact_pending_batches_compacted"] > 0, \
        compact_on_diagnostics
    assert compact_on_diagnostics["compact_pending_items_compacted"] > 0, \
        compact_on_diagnostics
    assert compact_on_diagnostics["compact_pending_items_materialized"] > 0, \
        compact_on_diagnostics
    assert compact_on_diagnostics["compact_pending_candidate_bytes"] < \
        compact_on_diagnostics["compact_pending_tile_bytes"], \
        compact_on_diagnostics
    assert fixed_cap_trace_signature(compact_off) == \
        fixed_cap_trace_signature(compact_on), {
            "compact_off": fixed_cap_trace_signature(compact_off),
            "compact_on": fixed_cap_trace_signature(compact_on),
        }

    print(json.dumps({
        "v2_edges": graph["edges"],
        "floating_nodes": len(graph["floating_node_examples"]),
        "remove_audits": len(graph["remove_preservation_examples"]),
        "index_full_hits": graph["index_full_hits"],
        "index_drop_hits": graph["index_drop_hits"],
        "neighbor_queries": graph["index_neighbor_queries"],
        "executed_moves": graph["executed_move_edges"],
        "neighbor_continuation_mode": graph["neighbor_continuation_mode"],
        "neighbor_matches": graph["neighbor_matches"],
        "neighbor_new_links": graph["neighbor_new_links"],
        "neighbor_continuation_started": graph["neighbor_continuation_started"],
        "neighbor_continuation_children": graph["neighbor_continuation_children"],
        "move_then_add_chain": [(event["operation"], event["parts"])
                                for event in move_chain],
        "candidate_timing": timing,
        "chain": [(event["operation"], event["parts"]) for event in chain],
        "root_first_candidates": real_graph["root_first_candidates"],
        "root_first_equations": real_graph["root_first_contact_equations"],
        "contact_graph_exact_nodes": provenance_graph["contact_graph_exact_nodes"],
        "contact_graph_exact_edges": provenance_graph["contact_graph_edge_refs"],
        "contact_graph_removed_edges": provenance_graph["contact_graph_removed_edge_refs"],
        "contact_graph_invariant_failures": provenance_graph["contact_graph_invariant_failures"],
        "clearance_candidate_checks": clearance_graph["clearance_candidate_checks"],
        "clearance_candidate_prunes": clearance_graph["clearance_candidate_prunes"],
        "clearance_target_checks": clearance_graph["clearance_target_checks"],
        "clearance_target_prunes": clearance_graph["clearance_target_prunes"],
        "clearance_target_aabb_lookahead_prunes":
            clearance_graph["clearance_target_aabb_lookahead_prunes"],
        "clearance_target_prune_soundness_failures":
            clearance_graph["clearance_target_prune_soundness_failures"],
        "cold_state_released_nodes": cold_graph["cold_state_released_nodes"],
        "cold_state_estimated_bytes_released":
            cold_graph["cold_state_estimated_bytes_released"],
        "cold_state_validation_failures":
            cold_graph["cold_state_validation_failures"],
        "cold_equivalence_nodes": cold_on_diagnostics["nodes"],
        "cold_equivalence_trace_equal": True,
        "cold_equivalence_released_nodes":
            cold_on_diagnostics["cold_state_released_nodes"],
        "cold_equivalence_thawed_nodes":
            cold_on_diagnostics["cold_state_thawed_nodes"],
        "cold_equivalence_estimated_bytes_released":
            cold_on_diagnostics["cold_state_estimated_bytes_released"],
        "cold_equivalence_20k_nodes":
            cold_on_20k_diagnostics["nodes"],
        "cold_equivalence_20k_trace_equal": True,
        "cold_equivalence_20k_released_nodes":
            cold_on_20k_diagnostics["cold_state_released_nodes"],
        "cold_equivalence_20k_thawed_nodes":
            cold_on_20k_diagnostics["cold_state_thawed_nodes"],
        "compact_pending_trace_equal": True,
        "compact_pending_batches":
            compact_on_diagnostics["compact_pending_batches_compacted"],
        "compact_pending_items":
            compact_on_diagnostics["compact_pending_items_compacted"],
        "compact_pending_rematerialized":
            compact_on_diagnostics["compact_pending_items_materialized"],
        "compact_pending_candidate_bytes":
            compact_on_diagnostics["compact_pending_candidate_bytes"],
        "compact_pending_tile_bytes":
            compact_on_diagnostics["compact_pending_tile_bytes"],
    }, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
