#!/usr/bin/env python3
"""Deterministic layout-graph regressions for --face-tiling --contact-groups."""
import collections
import json
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FIXTURES = Path(__file__).resolve().parent / "fixtures" / "layout-graph"


def pose_key(placement):
    return (
        placement["type_id"],
        tuple(round(v, 6) for v in placement["position_mm"]),
        round(placement["rotation_deg"], 6),
        round(placement["height_mm"], 6),
    )


def run(binary, fixture, name, time_budget="2"):
    with tempfile.TemporaryDirectory(dir=ROOT / ".build-tmp") as workspace:
        workspace = Path(workspace)
        output = workspace / name
        output.mkdir()
        command = [
            str(binary), "--input", str(FIXTURES / fixture), "--output", str(output),
            "--face-tiling", "--contact-groups", "--no-checkpoint",
            "--threads", "1", "--time", time_budget,
        ]
        completed = subprocess.run(command, check=True, capture_output=True, text=True,
                                   timeout=30)
        assert completed.stderr == "", completed.stderr
        return json.loads((output / "result.json").read_text(encoding="utf-8"))


def changed_ids(event):
    return [row["before"]["type_id"] for row in event.get("changed_pose_parts", [])]


def audit_matches(event):
    """Independently count exact-pose-preserved parts in one audit instance."""
    before = [pose_key(p) for p in event["before_layout"]]
    after = [pose_key(p) for p in event["after_layout"]]
    after_count = collections.Counter(after)
    preserved = 0
    for pose in before:
        if after_count[pose]:
            after_count[pose] -= 1
            preserved += 1
    return preserved


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("binary", nargs="?", type=Path,
                        default=ROOT / "bin" / "cavity-packer")
    binary = parser.parse_args().binary.resolve()
    (ROOT / ".build-tmp").mkdir(exist_ok=True)
    result = run(binary, "early-move.json", "current-graph-smoke", "3")
    graph = result["layout_graph_search"]
    assert graph["schema"] == "face-layout-graph-search/v2", graph["schema"]
    assert set(graph["edges"]) == {"add_one_part", "remove_one_part",
                                  "change_one_part_pose"}, graph["edges"]
    assert graph["start"] == "empty_box", graph
    assert graph["single_step_add_edges"] > 0, graph
    assert graph["executed_move_edges"] > 0, graph
    assert graph["neighbor_scans"] > 0, graph
    print(json.dumps({
        "schema": graph["schema"],
        "start": graph["start"],
        "edges": graph["edges"],
        "parts": graph["max_placed"],
    }, indent=2))


if __name__ == "__main__":
    main()
