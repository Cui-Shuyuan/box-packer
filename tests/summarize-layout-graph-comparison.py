#!/usr/bin/env python3
"""Summarize a legacy add-only vs layout-graph contact-group comparison."""
import argparse
import collections
import json
from pathlib import Path


def load(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def remaining(result, input_problem):
    counts = result.get("best_partial_remaining")
    if counts is not None:
        return {k: v for k, v in counts.items() if v > 0}
    # Legacy result files do not carry the remaining dictionary.
    quantities = {part["id"]: part.get("quantity", 1) for part in input_problem["parts"]}
    for part in result.get("deepest_partial", []):
        quantities[part["type_id"]] -= 1
    return {k: v for k, v in quantities.items() if v > 0}


def type_counts(layout):
    return collections.Counter(p["type_id"] for p in layout)


def choose_audit(events):
    preferred = [
        e for e in events
        if e.get("new_layout") and e.get("target_added_count", 0) > 0
        and e.get("changed_pose_part_count", 0) > 0 and "before_layout" in e
    ]
    if preferred:
        return preferred[0]
    for event in events:
        if "before_layout" in event and event.get("changed_pose_part_count", 0) > 0:
            return event
    return None


def summarize(path, input_problem):
    result = load(path)
    row = {
        "path": str(path),
        "status": result.get("status"),
        "max_placed": result.get("max_placed"),
        "solutions": len(result.get("solutions", [])),
        "deepest_parts": len(result.get("deepest_partial", [])),
        "remaining": remaining(result, input_problem),
        "elapsed_sec": result.get("elapsed_sec"),
        "expanded_states": result.get("expanded_states"),
        "duplicates": result.get("duplicates"),
        "face_equation_checks_auxiliary": result.get("face_equation_checks"),
    }
    graph = result.get("layout_graph_search")
    if graph:
        progress = {int(row["parts"]): row["first_seen_sec"]
                    for row in graph.get("progress_by_part_count", [])}
        row.update({
            "search_schema": graph.get("schema"),
            "search_start": graph.get("start"),
            "search_start_parts": graph.get("start_parts"),
            "first_advance_sec": graph.get("first_advance_sec"),
            "first_36_sec": progress.get(36, graph.get("first_36_sec")),
            "first_38_sec": progress.get(38, graph.get("first_38_sec")),
            "first_39_sec": progress.get(39),
            "first_all_supply_boxes_sec": graph.get("first_all_supply_boxes_sec"),
            "validated_rearrangements": graph.get("validated_rearrangements"),
            "accepted_rearrangement_layouts": graph.get("accepted_rearrangement_layouts"),
            "single_release_add_edges": graph.get("single_release_add_edges"),
            "joint_release_add_edges": graph.get("joint_release_add_edges"),
            "single_step_add_edges": graph.get("single_step_add_edges"),
            "single_step_remove_edges": graph.get("single_step_remove_edges"),
            "single_step_move_edges": graph.get("single_step_move_edges"),
            "executed_move_edges": graph.get("executed_move_edges"),
            "move_tasks_scheduled": graph.get("move_tasks_scheduled"),
            "neighbor_scans": graph.get("neighbor_scans"),
            "neighbor_pages_read": graph.get("neighbor_pages_read"),
            "neighbor_target_tasks": graph.get("neighbor_target_tasks"),
            "neighbor_continuation_started": graph.get("neighbor_continuation_started"),
            "neighbor_continuation_children": graph.get("neighbor_continuation_children"),
            "graph_node_limit_hit": graph.get("graph_node_limit_hit"),
            "duplicate_edges": graph.get("duplicate_edges"),
            "unfinished_candidate_generations": graph.get("unfinished_candidate_generations"),
            "unfinished_rearrangements": graph.get("unfinished_rearrangements"),
            "target_cavity_probe_calls": graph.get("target_cavity_probe_calls"),
            "target_cavity_probe_hits": graph.get("target_cavity_probe_hits"),
            "support_closure_additions": graph.get("support_closure_additions"),
            "index_full_hits": graph.get("index_full_hits"),
            "index_drop_hits": graph.get("index_drop_hits"),
            "index_bucket_nodes_visited": graph.get("index_bucket_nodes_visited"),
            "index_neighbor_queries": graph.get("index_neighbor_queries"),
            "candidate_generation_sec": graph.get("candidate_generation_sec"),
            "queue_peak": graph.get("queue_peak"),
            "pending_tasks_at_exit": graph.get("pending_tasks_at_exit"),
            "queue_dropped_tasks": graph.get("queue_dropped_tasks"),
            "truncated_tasks": graph.get("truncated_tasks"),
            "root_first_candidates": graph.get("root_first_candidates"),
            "root_first_contact_equations": graph.get("root_first_contact_equations"),
            "floating_node_examples": len(graph.get("floating_node_examples", [])),
            "remove_preservation_examples": len(graph.get("remove_preservation_examples", [])),
            "candidate_timing_breakdown": graph.get("candidate_timing_breakdown"),
        })
        if graph.get("move_then_add_chain"):
            row["move_then_add_chain"] = [
                {"operation": event.get("operation"),
                 "parts": event.get("parts"),
                 "target_type_id": event.get("target_type_id")}
                for event in graph["move_then_add_chain"]
            ]
        row["example_node_chain"] = [
            {"operation": event.get("operation"), "parts": event.get("parts")}
            for event in graph.get("example_node_chain", [])
        ]
        event = choose_audit(graph.get("rearrangement_events", []))
        if event:
            row["audit_instance"] = {
                "kind": event.get("kind"),
                "before_parts": event.get("before_parts"),
                "after_parts": event.get("after_parts"),
                "preserved_unrelated_parts": event.get("preserved_unrelated_parts"),
                "target_added_count": event.get("target_added_count"),
                "target_type_id": event.get("target_type_id"),
                "changed_pose_part_count": event.get("changed_pose_part_count"),
                "changed_parts": [
                    {
                        "before_type": item.get("before", {}).get("type_id"),
                        "after_type": item.get("after", {}).get("type_id"),
                        "before_position_mm": item.get("before", {}).get("position_mm"),
                        "after_position_mm": item.get("after", {}).get("position_mm"),
                    }
                    for item in event.get("changed_pose_parts", [])
                ],
                "support_closure_added": event.get("support_closure_added"),
                "requested_release_parts": event.get("requested_release_parts"),
                "release_closure_parts": event.get("release_closure_parts"),
                "release_sequence_types": event.get("release_sequence_types"),
                "elapsed_sec": event.get("elapsed_sec"),
            }
            counts = type_counts(event.get("after_layout", []))
            row["audit_instance"]["after_supply_boxes"] = counts.get("player-supply-boxes", 0)
    return row


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("old_result", type=Path)
    parser.add_argument("new_result", type=Path)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    problem = load(args.input)
    old = summarize(args.old_result, problem)
    new = summarize(args.new_result, problem)
    output = {
        "schema": "face-layout-graph-comparison-summary/v1",
        "old": old,
        "new": new,
        "delta": {
            "max_placed": (new["max_placed"] or 0) - (old["max_placed"] or 0),
            "first_advance_sec_new": new.get("first_advance_sec"),
            "validated_rearrangements_new": new.get("validated_rearrangements"),
        },
    }
    if args.json:
        print(json.dumps(output, ensure_ascii=False, indent=2))
    else:
        print(json.dumps(output, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
