#!/usr/bin/env python3
"""Enforce a per-part line/arc/circle primitive budget.

All output collision outlines are tessellated from the fitted primitives only.
When a part exceeds the budget, the ring(s) with the most primitives are
simplified into line-only closed rings.  No source-polygon vertices are copied.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

Point = tuple[float, float]


def dist(a: Point, b: Point) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def feature_count(f: dict[str, Any]) -> int:
    if f["type"] == "polyline":
        return max(1, len(f["polyline"]) - 1)
    return 1


def ring_count(features: list[dict[str, Any]]) -> int:
    return sum(feature_count(f) for f in features)


def feature_points(f: dict[str, Any]) -> list[Point]:
    t = f["type"]
    if t == "line":
        return [tuple(map(float, f["p0"])), tuple(map(float, f["p1"]))]
    if t == "polyline":
        return [tuple(map(float, p)) for p in f["polyline"]]
    if t == "circle":
        center = tuple(map(float, f["center"]))
        r = float(f["radius_mm"])
        steps = max(36, int(math.ceil(360.0 / 2.0)))
        return [(center[0] + r * math.cos(2.0 * math.pi * i / steps),
                 center[1] + r * math.sin(2.0 * math.pi * i / steps))
                for i in range(steps)]
    if t == "arc":
        center = tuple(map(float, f["center"]))
        r = float(f["radius_mm"])
        sweep = float(f["sweep_deg"])
        start = float(f["start_angle_deg"])
        chord = 0.05
        step_deg = math.degrees(2.0 * math.acos(max(-1.0, min(
            1.0, 1.0 - chord / max(r, 1e-9)))))
        step_deg = max(0.5, min(5.0, step_deg))
        steps = max(2, int(math.ceil(abs(sweep) / step_deg)))
        return [(center[0] + r * math.cos(math.radians(start + sweep * i / steps)),
                 center[1] + r * math.sin(math.radians(start + sweep * i / steps)))
                for i in range(steps + 1)]
    raise ValueError(t)


def orient_ring(features: list[dict[str, Any]]) -> list[tuple[dict[str, Any], bool]]:
    """Choose a traversal direction for each primitive, preserving ring order."""
    if len(features) <= 1:
        return [(features[0], False)] if features else []

    def samples_with_reverse(f: dict[str, Any], reverse: bool) -> list[Point]:
        pts = feature_points(f)
        return list(reversed(pts)) if reverse else pts

    def greedy(first_reverse: bool):
        result: list[tuple[dict[str, Any], bool]] = []
        prev: Point | None = None
        gap_sum = 0.0
        for i, f in enumerate(features):
            reversible = f["type"] in ("line", "polyline", "arc")
            choices = (False, True) if reversible else (False,)
            if i == 0:
                reverse = first_reverse if first_reverse in choices else choices[0]
            else:
                reverse = min(choices, key=lambda rv: dist(prev, samples_with_reverse(f, rv)[0]))
            pts = samples_with_reverse(f, reverse)
            if prev is not None:
                gap_sum += dist(prev, pts[0])
            result.append((f, reverse))
            prev = pts[-1]
        first_pts = samples_with_reverse(features[0], result[0][1])
        closure = dist(prev, first_pts[0])
        return gap_sum + closure, result

    candidates = [greedy(False)]
    if features[0]["type"] in ("line", "polyline", "arc"):
        candidates.append(greedy(True))
    return min(candidates, key=lambda item: item[0])[1]


def oriented_ring_points(oriented: list[tuple[dict[str, Any], bool]],
                         add_bridges: bool = True) -> list[Point]:
    pts: list[Point] = []
    prev: Point | None = None
    for f, reverse in oriented:
        samples = feature_points(f)
        if reverse:
            samples.reverse()
        if add_bridges and prev is not None and dist(prev, samples[0]) > 1e-7:
            # The fit may leave tiny endpoint gaps.  The bridge is part of the
            # fitted collision outline, not an extra candidate primitive.
            pts.append(samples[0])
        for p in samples:
            if not pts or dist(p, pts[-1]) > 1e-8:
                pts.append(p)
        prev=pts[-1]
    if len(pts) > 1 and dist(pts[0], pts[-1]) <= 1e-7:
        pts.pop()
    return pts


def visvalingam_closed(points: list[Point], target: int) -> list[Point]:
    if len(points) <= target:
        return points[:]
    pts = points[:]
    target = max(3, target)
    while len(pts) > target:
        n = len(pts)
        best_i = 0
        best_area = float("inf")
        for i in range(n):
            a, b, c = pts[(i - 1) % n], pts[i], pts[(i + 1) % n]
            area = abs((b[0] - a[0]) * (c[1] - a[1]) -
                       (c[0] - a[0]) * (b[1] - a[1])) * 0.5
            if area < best_area:
                best_area = area
                best_i = i
        pts.pop(best_i)
    return pts


def line_feature(a: Point, b: Point, label: str) -> dict[str, Any]:
    return {
        "type": "line",
        "p0": [a[0], a[1]],
        "p1": [b[0], b[1]],
        "length_mm": dist(a, b),
        "max_error_mm": 0.0,
        "mean_error_mm": 0.0,
        "candidate_anchor": True,
        "ring": label,
    }


def polygon_from_ring(features: list[dict[str, Any]], label: str) -> list[list[float]]:
    if len(features) == 1 and features[0]["type"] == "circle":
        pts = feature_points(features[0])
    else:
        oriented = orient_ring(features)
        pts = oriented_ring_points(oriented, add_bridges=True)
    if len(pts) < 3:
        raise SystemExit(f"{label}: fitted ring is degenerate")
    return [[p[0], p[1]] for p in pts]


def reduce_ring_to_lines(features: list[dict[str, Any]], target_segments: int,
                         label: str) -> list[dict[str, Any]]:
    if len(features) == 1 and features[0]["type"] == "circle" and target_segments >= 1:
        return features
    oriented = orient_ring(features)
    pts = oriented_ring_points(oriented, add_bridges=True)
    simplified = visvalingam_closed(pts, target_segments)
    out: list[dict[str, Any]] = []
    for i, a in enumerate(simplified):
        b = simplified[(i + 1) % len(simplified)]
        out.append(line_feature(a, b, label))
    return out


def enforce_part(part: dict[str, Any], max_primitives: int) -> tuple[int, int]:
    geometry = part.get("geometry", {})
    cf = geometry.get("contour_features")
    if not cf:
        return 0, 4  # box / implicit four walls

    rings = cf.get("rings", [])
    target_counts = [ring_count(r.get("features", [])) for r in rings]
    total = sum(target_counts)
    while total > max_primitives:
        candidates = [i for i, n in enumerate(target_counts) if n > 3]
        if not candidates:
            break
        i = max(candidates, key=lambda k: target_counts[k])
        target_counts[i] -= 1
        total -= 1
    if total > max_primitives:
        raise SystemExit(f"{part['id']}: cannot fit {total} primitives into {max_primitives}")

    for i, ring in enumerate(rings):
        original = ring.get("features", [])
        current = ring_count(original)
        if current > target_counts[i]:
            ring["features"] = reduce_ring_to_lines(original, target_counts[i], ring.get("ring", f"ring{i}"))

    final_total = sum(ring_count(r.get("features", [])) for r in rings)
    if final_total > max_primitives:
        raise SystemExit(f"{part['id']}: fitted primitive count {final_total} exceeds {max_primitives}")

    outer = None
    holes: list[list[list[float]]] = []
    for ring in rings:
        poly = polygon_from_ring(ring.get("features", []), ring.get("ring", "ring"))
        if ring.get("ring") == "outer":
            outer = poly
        else:
            holes.append(poly)
    if outer is None:
        raise SystemExit(f"{part['id']}: no outer ring")
    geometry["outer"] = outer
    geometry["holes"] = holes
    geometry.pop("polygon", None)
    geometry["collision_geometry_source"] = "fitted_line_arc_circle_tessellation"
    geometry["primitive_count"] = final_total
    return final_total, final_total


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--input", required=True, type=Path)
    ap.add_argument("--output", required=True, type=Path)
    ap.add_argument("--max-primitives", type=int, default=15)
    args = ap.parse_args()
    doc = json.loads(args.input.read_text())
    total = 0
    for part in doc.get("parts", []):
        n, used = enforce_part(part, args.max_primitives)
        total += used
        print(f"{part.get('id')}: primitives={n}")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(doc, indent=1))
    print(f"wrote {args.output} total_primitives={total}")


if __name__ == "__main__":
    main()
