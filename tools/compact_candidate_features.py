#!/usr/bin/env python3
"""Compact contour features into a small set of candidate-generation anchors.

This is a post-processing step over the full-resolution feature extraction.
Exact collision geometry remains the original geometry.outer/holes.

Rules:
  * lines shorter than --min-line-length-mm are discarded from candidate use;
  * lines are grouped by normal direction (--normal-bucket-deg) and only the
    longest --max-lines-per-normal-bucket are kept per ring and direction;
  * arcs are kept only if they are large enough to be meaningful circles:
      radius >= --min-arc-radius-mm
      arc length >= --min-arc-length-mm
      sweep >= --min-arc-sweep-deg
    (defaults retain meaningful 5mm/20-degree arc segments rather than all
    fine-grained fit fragments)
  * polylines are not global candidate anchors;
  * full circles are kept.
"""
from __future__ import annotations

import argparse
import collections
import json
import math
from pathlib import Path
from typing import Any


def feature_center_key(feature: dict[str, Any]) -> tuple[float, float] | None:
    if feature.get("type") not in ("arc", "circle"):
        return None
    c = feature.get("center")
    if not isinstance(c, list) or len(c) != 2:
        return None
    return (round(float(c[0]), 5), round(float(c[1]), 5))


def arc_length(feature: dict[str, Any]) -> float:
    return float(feature["radius_mm"]) * abs(math.radians(float(feature["sweep_deg"])))


def line_angle(feature: dict[str, Any]) -> float:
    d = feature.get("direction")
    if isinstance(d, list) and len(d) == 2:
        dx, dy = float(d[0]), float(d[1])
    else:
        p0, p1 = feature["p0"], feature["p1"]
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    return math.degrees(math.atan2(dy, dx)) % 180.0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--features", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--summary", type=Path)
    parser.add_argument("--min-line-length-mm", type=float, default=5.0)
    parser.add_argument("--normal-bucket-deg", type=float, default=10.0)
    parser.add_argument("--max-lines-per-normal-bucket", type=int, default=2)
    parser.add_argument("--min-arc-radius-mm", type=float, default=1.0)
    parser.add_argument("--min-arc-length-mm", type=float, default=5.0)
    parser.add_argument("--min-arc-sweep-deg", type=float, default=20.0)
    args = parser.parse_args()

    if args.min_line_length_mm < 0:
        raise SystemExit("--min-line-length-mm must be nonnegative")
    if args.normal_bucket_deg <= 0 or args.normal_bucket_deg > 180:
        raise SystemExit("--normal-bucket-deg must be in (0,180]")
    if args.max_lines_per_normal_bucket < 1:
        raise SystemExit("--max-lines-per-normal-bucket must be >=1")
    if args.min_arc_radius_mm < 0 or args.min_arc_length_mm < 0 or args.min_arc_sweep_deg < 0:
        raise SystemExit("arc thresholds must be nonnegative")

    source = json.loads(args.features.read_text(encoding="utf8"))
    if source.get("schema") != "seti-contour-features/v1":
        raise SystemExit("unsupported feature schema")

    output: dict[str, Any] = {
        "schema": source.get("schema"),
        "source_input": source.get("source_input", ""),
        "parameters": {
            **source.get("parameters", {}),
            "candidate_compaction": {
                "min_line_length_mm": args.min_line_length_mm,
                "normal_bucket_deg": args.normal_bucket_deg,
                "max_lines_per_normal_bucket": args.max_lines_per_normal_bucket,
                "min_arc_radius_mm": args.min_arc_radius_mm,
                "min_arc_length_mm": args.min_arc_length_mm,
                "min_arc_sweep_deg": args.min_arc_sweep_deg,
            },
        },
        "parts": [],
        "summary": {},
    }

    part_summaries = []
    total_input_features = 0
    total_output_features = 0
    total_input_lines = total_output_lines = 0
    total_input_arcs = total_output_arcs = 0
    total_input_circles = total_output_circles = 0
    total_input_centers: set[tuple[float, float]] = set()
    total_output_centers: set[tuple[float, float]] = set()

    for part in source.get("parts", []):
        part_id = str(part.get("id", ""))
        out_rings = []
        input_features = 0
        output_features = 0
        input_lines = output_lines = 0
        input_arcs = output_arcs = 0
        input_circles = output_circles = 0
        input_centers: set[tuple[float, float]] = set()
        output_centers: set[tuple[float, float]] = set()

        for ring in part.get("rings", []):
            ring_name = str(ring.get("ring", ""))
            input_feats = list(ring.get("features", []))
            input_features += len(input_feats)

            # Input candidate-circle metric: current candidate_anchor=true
            # arcs/circles, using unique centres.
            for feat in input_feats:
                if feat.get("type") == "line":
                    input_lines += 1
                elif feat.get("type") == "arc":
                    input_arcs += 1
                    if feat.get("candidate_anchor", True):
                        key = feature_center_key(feat)
                        if key is not None:
                            input_centers.add(key)
                elif feat.get("type") == "circle":
                    input_circles += 1
                    key = feature_center_key(feat)
                    if key is not None:
                        input_centers.add(key)

            kept: list[dict[str, Any]] = []

            # Compact lines by normal-direction bucket.
            line_buckets: dict[int, list[tuple[float, int, dict[str, Any]]]] = collections.defaultdict(list)
            for index, feat in enumerate(input_feats):
                if feat.get("type") != "line":
                    continue
                length = float(feat.get("length_mm", 0.0))
                if length < args.min_line_length_mm:
                    continue
                bucket = int(line_angle(feat) // args.normal_bucket_deg)
                line_buckets[bucket].append((length, index, feat))
            selected_lines: set[int] = set()
            for bucket_lines in line_buckets.values():
                bucket_lines.sort(key=lambda item: (-item[0], item[1]))
                for _, index, _ in bucket_lines[:args.max_lines_per_normal_bucket]:
                    selected_lines.add(index)
            for index in sorted(selected_lines):
                feat = dict(input_feats[index])
                feat["candidate_anchor"] = True
                kept.append(feat)
                output_lines += 1

            # Keep only major arcs.
            for feat in input_feats:
                if feat.get("type") != "arc":
                    continue
                radius = float(feat.get("radius_mm", 0.0))
                length = arc_length(feat)
                sweep = abs(float(feat.get("sweep_deg", 0.0)))
                if (radius >= args.min_arc_radius_mm and
                        length >= args.min_arc_length_mm and
                        sweep >= args.min_arc_sweep_deg):
                    out = dict(feat)
                    out["candidate_anchor"] = True
                    kept.append(out)
                    output_arcs += 1
                    key = feature_center_key(out)
                    if key is not None:
                        output_centers.add(key)

            # Full circles always remain candidate circle features.
            for feat in input_feats:
                if feat.get("type") != "circle":
                    continue
                out = dict(feat)
                out["candidate_anchor"] = True
                kept.append(out)
                output_circles += 1
                key = feature_center_key(out)
                if key is not None:
                    output_centers.add(key)

            output_features += len(kept)
            out_rings.append({
                "ring": ring_name,
                "raw_vertices": ring.get("raw_vertices", 0),
                "features": kept,
                "metrics": {
                    "candidate_features": len(kept),
                    "candidate_lines": sum(1 for x in kept if x.get("type") == "line"),
                    "candidate_arcs": sum(1 for x in kept if x.get("type") == "arc"),
                    "candidate_circles": sum(1 for x in kept if x.get("type") == "circle"),
                    "non_candidate_input_features": len(input_feats) - len(kept),
                },
            })

        summary = {
            "input_features": input_features,
            "candidate_features": output_features,
            "input_lines": input_lines,
            "candidate_lines": output_lines,
            "input_arcs": input_arcs,
            "candidate_arcs": output_arcs,
            "input_circles": input_circles,
            "candidate_circles": output_circles,
            "input_candidate_circle_centers": len(input_centers),
            "candidate_circle_centers": len(output_centers),
        }
        part_summaries.append({"id": part_id, **summary})
        output["parts"].append({"id": part_id, "rings": out_rings, "candidate_summary": summary})

        total_input_features += input_features
        total_output_features += output_features
        total_input_lines += input_lines
        total_output_lines += output_lines
        total_input_arcs += input_arcs
        total_output_arcs += output_arcs
        total_input_circles += input_circles
        total_output_circles += output_circles
        total_input_centers |= input_centers
        total_output_centers |= output_centers

    output["summary"] = {
        "input_features": total_input_features,
        "candidate_features": total_output_features,
        "input_lines": total_input_lines,
        "candidate_lines": total_output_lines,
        "input_arcs": total_input_arcs,
        "candidate_arcs": total_output_arcs,
        "input_circles": total_input_circles,
        "candidate_circles": total_output_circles,
        "input_candidate_circle_centers": len(total_input_centers),
        "candidate_circle_centers": len(total_output_centers),
        "rules": output["parameters"]["candidate_compaction"],
    }
    output["part_summaries"] = part_summaries

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(output, ensure_ascii=False, indent=2) + "\n", encoding="utf8")
    summary_path = args.summary or args.output.with_name(args.output.stem + "_summary.json")
    summary_path.write_text(json.dumps(output["summary"], ensure_ascii=False, indent=2) + "\n", encoding="utf8")
    print(json.dumps(output["summary"], ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
