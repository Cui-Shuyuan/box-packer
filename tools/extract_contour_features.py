#!/usr/bin/env python3
"""Extract line/arc features from polygon_extrusion contours.

This is an offline analysis tool.  It never changes the exact collision polygon:
the original outer/hole rings remain the source of truth.  The extracted
features are intended for candidate-generation anchors (walls, boxes, arcs).

Algorithm:
  * clean duplicate vertices;
  * find a corner to cut a closed ring into an open sequence;
  * recursively split each sequence into the smallest number of line/arc
    primitives that stay within --tolerance of all source vertices;
  * if a closed ring fits a full circle, emit one Circle feature;
  * record the maximum source-point distance for every feature.
"""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable


# ---------------------------------------------------------------------------
# small vector helpers
# ---------------------------------------------------------------------------
def sub(a: Iterable[float], b: Iterable[float]) -> tuple[float, float]:
    return (a[0] - b[0], a[1] - b[1])


def add(a: Iterable[float], b: Iterable[float]) -> tuple[float, float]:
    return (a[0] + b[0], a[1] + b[1])


def mul(a: Iterable[float], s: float) -> tuple[float, float]:
    return (a[0] * s, a[1] * s)


def dot(a: Iterable[float], b: Iterable[float]) -> float:
    return a[0] * b[0] + a[1] * b[1]


def cross(a: Iterable[float], b: Iterable[float]) -> float:
    return a[0] * b[1] - a[1] * b[0]


def norm(a: Iterable[float]) -> float:
    return math.hypot(a[0], a[1])


def dist(a: Iterable[float], b: Iterable[float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def unit(a: Iterable[float]) -> tuple[float, float]:
    n = norm(a)
    if n <= 1e-15:
        return (0.0, 0.0)
    return (a[0] / n, a[1] / n)


def clean_ring(points: list[list[float]]) -> list[tuple[float, float]]:
    out: list[tuple[float, float]] = []
    for p in points:
        q = (float(p[0]), float(p[1]))
        if not out or dist(out[-1], q) > 1e-8:
            out.append(q)
    if len(out) > 1 and dist(out[0], out[-1]) <= 1e-8:
        out.pop()
    return out


def signed_area(points: list[tuple[float, float]]) -> float:
    return 0.5 * sum(
        points[i][0] * points[(i + 1) % len(points)][1]
        - points[(i + 1) % len(points)][0] * points[i][1]
        for i in range(len(points))
    )


def densify_open(points: list[tuple[float, float]], samples_per_edge: int = 3) -> list[tuple[float, float]]:
    """Add interior samples on every polyline edge.

    Fitting only against source vertices can be fooled by degenerate cases such
    as a rectangle whose four corners all lie on one circle.  Edge samples are
    required to make line/arc features approximate the actual contour, not just
    its vertices.
    """
    if len(points) < 2:
        return list(points)
    out: list[tuple[float, float]] = []
    for i in range(len(points) - 1):
        a, b = points[i], points[i + 1]
        out.append(a)
        for k in range(1, samples_per_edge + 1):
            t = k / (samples_per_edge + 1.0)
            out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
    out.append(points[-1])
    return out


def densify_ring(points: list[tuple[float, float]], samples_per_edge: int = 3) -> list[tuple[float, float]]:
    if len(points) < 2:
        return list(points)
    out: list[tuple[float, float]] = []
    n = len(points)
    for i in range(n):
        a, b = points[i], points[(i + 1) % n]
        out.append(a)
        for k in range(1, samples_per_edge + 1):
            t = k / (samples_per_edge + 1.0)
            out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
    return out


# ---------------------------------------------------------------------------
# line fitting
# ---------------------------------------------------------------------------
@dataclass
class LineFit:
    p0: tuple[float, float]
    p1: tuple[float, float]
    max_error: float
    mean_error: float
    direction: tuple[float, float]

    @property
    def length(self) -> float:
        return dist(self.p0, self.p1)


def fit_line(points: list[tuple[float, float]],
             samples: list[tuple[float, float]] | None = None) -> LineFit | None:
    if len(points) < 2:
        return None
    if samples is None:
        samples = points
    n = len(samples)
    mx = sum(p[0] for p in samples) / n
    my = sum(p[1] for p in samples) / n
    sxx = sum((p[0] - mx) ** 2 for p in samples)
    syy = sum((p[1] - my) ** 2 for p in samples)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in samples)
    # principal eigenvector of the 2x2 covariance
    theta = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    d = (math.cos(theta), math.sin(theta))
    normal = (-d[1], d[0])
    # Project relative to the fitted centroid.  Using absolute dot(p,d)
    # here shifts p0/p1 along the line by dot(centroid,d), which can put a
    # finite face segment far outside the polygon even though the infinite
    # line and its normal offset are correct.
    projections = [dot((p[0] - mx, p[1] - my), d) for p in points]
    lo, hi = min(projections), max(projections)
    p0 = (mx + d[0] * lo, my + d[1] * lo)
    p1 = (mx + d[0] * hi, my + d[1] * hi)
    # Preserve the source path orientation.  PCA gives an arbitrary sign for
    # the principal direction, but feature chains must remain start->end
    # connected along the original contour.
    path_dir = sub(points[-1], points[0])
    if dot(d, path_dir) < 0:
        p0, p1 = p1, p0
        d = (-d[0], -d[1])
    errors = [abs(dot(sub(p, p0), normal)) for p in samples]
    return LineFit(p0, p1, max(errors, default=0.0), sum(errors) / len(samples), d)


# ---------------------------------------------------------------------------
# circle fitting (Kasa algebraic least squares)
# ---------------------------------------------------------------------------
@dataclass
class CircleFit:
    center: tuple[float, float]
    radius: float
    max_error: float
    mean_error: float


def solve3(a: list[list[float]], b: list[float]) -> tuple[float, float, float] | None:
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for col in range(3):
        pivot = max(range(col, 3), key=lambda r: abs(m[r][col]))
        if abs(m[pivot][col]) < 1e-18:
            return None
        if pivot != col:
            m[col], m[pivot] = m[pivot], m[col]
        v = m[col][col]
        for j in range(col, 4):
            m[col][j] /= v
        for r in range(3):
            if r == col:
                continue
            f = m[r][col]
            if abs(f) <= 1e-18:
                continue
            for j in range(col, 4):
                m[r][j] -= f * m[col][j]
    return (m[0][3], m[1][3], m[2][3])


def fit_circle(points: list[tuple[float, float]],
               samples: list[tuple[float, float]] | None = None) -> CircleFit | None:
    if len(points) < 3:
        return None
    if samples is None:
        samples = points
    n = len(samples)
    mx = sum(p[0] for p in samples) / n
    my = sum(p[1] for p in samples) / n
    xs = [p[0] - mx for p in samples]
    ys = [p[1] - my for p in samples]
    sx2 = sum(x * x for x in xs)
    sy2 = sum(y * y for y in ys)
    sxy = sum(x * y for x, y in zip(xs, ys))
    sx3 = sum(x * x * x for x in xs)
    sy3 = sum(y * y * y for y in ys)
    sxy2 = sum(x * y * y for x, y in zip(xs, ys))
    sx2y = sum(x * x * y for x, y in zip(xs, ys))
    sx = sum(xs)
    sy = sum(ys)
    a = [[sx2, sxy, sx], [sxy, sy2, sy], [sx, sy, float(n)]]
    rhs = [-(sx3 + sxy2), -(sx2y + sy3), -(sx2 + sy2)]
    sol = solve3(a, rhs)
    if sol is None:
        return None
    d, e, f = sol
    cx = mx - d / 2.0
    cy = my - e / 2.0
    r2 = d * d / 4.0 + e * e / 4.0 - f
    if not math.isfinite(r2) or r2 <= 0:
        return None
    r = math.sqrt(r2)
    errors = [abs(dist(p, (cx, cy)) - r) for p in samples]
    return CircleFit((cx, cy), r, max(errors, default=0.0), sum(errors) / len(samples))


# ---------------------------------------------------------------------------
# recusive line/arc segmentation
# ---------------------------------------------------------------------------
@dataclass
class Feature:
    kind: str  # line | arc | circle | polyline
    points: list[tuple[float, float]]
    line: LineFit | None = None
    circle: CircleFit | None = None
    start_angle: float = 0.0
    end_angle: float = 0.0
    sweep_angle: float = 0.0
    ccw: bool = True
    max_error: float = 0.0

    def to_json(self, idx: int) -> dict[str, Any]:
        base: dict[str, Any] = {
            "index": idx,
            "type": self.kind,
            "source_points": len(self.points),
            "max_error_mm": self.max_error,
        }
        if self.kind == "line" and self.line is not None:
            d = unit((self.line.p1[0] - self.line.p0[0], self.line.p1[1] - self.line.p0[1]))
            base.update({
                "p0": list(self.line.p0),
                "p1": list(self.line.p1),
                "length_mm": self.line.length,
                "direction": list(d),
                "normal": [-d[1], d[0]],
                "mean_error_mm": self.line.mean_error,
            })
        elif self.kind in ("arc", "circle") and self.circle is not None:
            base.update({
                "center": list(self.circle.center),
                "radius_mm": self.circle.radius,
                "start_angle_deg": math.degrees(self.start_angle),
                "end_angle_deg": math.degrees(self.end_angle),
                "sweep_deg": math.degrees(self.sweep_angle),
                "ccw": self.ccw,
                "mean_error_mm": self.circle.mean_error,
            })
            if self.kind == "arc":
                base["start"] = [self.circle.center[0] + self.circle.radius * math.cos(self.start_angle),
                                 self.circle.center[1] + self.circle.radius * math.sin(self.start_angle)]
                base["end"] = [self.circle.center[0] + self.circle.radius * math.cos(self.end_angle),
                               self.circle.center[1] + self.circle.radius * math.sin(self.end_angle)]
        else:
            base["polyline"] = [list(p) for p in self.points]
        return base


def feature_length(feature: Feature) -> float:
    if feature.kind == "line" and feature.line is not None:
        return feature.line.length
    if feature.kind in ("arc", "circle") and feature.circle is not None:
        return feature.circle.radius * abs(feature.sweep_angle)
    if feature.kind == "polyline":
        return sum(dist(feature.points[i - 1], feature.points[i])
                   for i in range(1, len(feature.points)))
    return 0.0


def is_candidate_arc_anchor(feature: Feature,
                            min_length_mm: float,
                            min_radius_mm: float) -> bool:
    """Tiny fillets/chamfers stay exact geometry but are not candidate anchors.

    Straight contours were already emitted as line features.  This gate only
    affects whether a genuinely curved but tiny detail is offered to the
    solver as a global line/arc anchor.
    """
    if feature.kind != "arc":
        return True
    if feature.circle is None:
        return False
    return (feature.circle.radius >= min_radius_mm and
            feature_length(feature) >= min_length_mm)


def unwrap_angles(angles: list[float], ccw: bool) -> tuple[float, float, float]:
    if not angles:
        return 0.0, 0.0, 0.0
    # choose the direction that makes the total sweep smaller in absolute value
    def sweep(sign: float) -> tuple[float, float, float]:
        start = angles[0]
        prev = start
        accum = 0.0
        for a in angles[1:]:
            if sign > 0:
                delta = (a - prev) % (2.0 * math.pi)
            else:
                delta = -((prev - a) % (2.0 * math.pi))
            accum += delta
            prev = a
        return start, start + accum, accum
    s_ccw = sweep(1.0)
    s_cw = sweep(-1.0)
    if ccw:
        return s_ccw
    return s_cw


def make_arc(points: list[tuple[float, float]], circle: CircleFit,
             ccw: bool, closed_circle: bool = False) -> Feature:
    angles = [math.atan2(p[1] - circle.center[1], p[0] - circle.center[0]) for p in points]
    start, end, sweep = unwrap_angles(angles, ccw)
    if closed_circle:
        return Feature("circle", points, circle=circle,
                       start_angle=0.0, end_angle=2.0 * math.pi,
                       sweep_angle=2.0 * math.pi, ccw=True,
                       max_error=circle.max_error)
    return Feature("arc", points, circle=circle, start_angle=start, end_angle=end,
                   sweep_angle=sweep, ccw=ccw, max_error=circle.max_error)


def path_direction(points: list[tuple[float, float]]) -> bool:
    area = signed_area(points)
    return area >= 0.0


def recursive_segment(points: list[tuple[float, float]], tolerance: float,
                      min_arc_sweep_deg: float, min_arc_radius: float,
                      max_arc_radius: float, depth: int = 0) -> list[Feature]:
    """Fit an open point sequence with lines/arcs, splitting when needed."""
    if len(points) <= 2:
        line = fit_line(points)
        if line is None:
            return [Feature("polyline", points, max_error=0.0)]
        return [Feature("line", points, line=line, max_error=line.max_error)]
    if depth > 80:
        return [Feature("polyline", points, max_error=0.0)]

    samples = densify_open(points)
    line = fit_line(points, samples)
    circle = fit_circle(points, samples)
    line_ok = line is not None and line.max_error <= tolerance and line.length > 1e-8
    circle_ok = False
    circle_reason = ""
    if circle is not None and circle.radius >= min_arc_radius and circle.radius <= max_arc_radius:
        angles = [math.atan2(p[1] - circle.center[1], p[0] - circle.center[0]) for p in points]
        _, _, sweep = unwrap_angles(angles, path_direction(points))
        if abs(math.degrees(sweep)) >= min_arc_sweep_deg and circle.max_error <= tolerance:
            circle_ok = True
            circle_reason = "arc"
    # Prefer the simpler line model when it is within tolerance.  A tiny
    # curvature should not explode into hundreds of micro-arcs.
    if line_ok:
        return [Feature("line", points, line=line, max_error=line.max_error)]
    if circle_ok:
        return [make_arc(points, circle, path_direction(points))]

    # Split at the point with the largest residual from the best available
    # simple model, then recurse.
    if line is not None:
        normal = (-line.direction[1], line.direction[0])
        residuals = [abs(dot(sub(p, line.p0), normal)) for p in points]
    else:
        residuals = [0.0] * len(points)
    if circle is not None:
        cr = [abs(dist(p, circle.center) - circle.radius) for p in points]
        residuals = [max(a, b) for a, b in zip(residuals, cr)]
    # avoid choosing endpoints
    lo, hi = 1, len(points) - 2
    if hi < lo:
        return [Feature("polyline", points, max_error=0.0)]
    split = max(range(lo, hi + 1), key=lambda i: residuals[i])
    # If all residuals are tiny but the model was rejected only by sweep/radius
    # constraints, split near the middle rather than creating a degenerate loop.
    if residuals[split] <= tolerance * 1e-6:
        split = (lo + hi) // 2
    left = recursive_segment(points[:split + 1], tolerance, min_arc_sweep_deg,
                             min_arc_radius, max_arc_radius, depth + 1)
    right = recursive_segment(points[split:], tolerance, min_arc_sweep_deg,
                              min_arc_radius, max_arc_radius, depth + 1)
    return left + right


def best_corner_index(points: list[tuple[float, float]]) -> int:
    n = len(points)
    if n < 3:
        return 0
    best_i, best_angle = 0, -1.0
    for i in range(n):
        a = points[(i - 1) % n]
        b = points[i]
        c = points[(i + 1) % n]
        u = sub(b, a)
        v = sub(c, b)
        if norm(u) < 1e-12 or norm(v) < 1e-12:
            continue
        ang = abs(math.atan2(cross(u, v), dot(u, v)))
        if ang > best_angle:
            best_angle = ang
            best_i = i
    return best_i


def fit_ring(points: list[tuple[float, float]], tolerance: float,
             min_arc_sweep_deg: float, min_arc_radius: float,
             max_arc_radius: float) -> tuple[list[Feature], dict[str, Any]]:
    raw_edges = len(points)
    if raw_edges < 3:
        return [], {"raw_vertices": raw_edges, "raw_edges": raw_edges,
                    "feature_count": 0, "line_count": 0, "arc_count": 0,
                    "circle_count": 0, "polyline_count": 0, "max_error_mm": 0.0}

    # Full closed circle?  Validate against edge samples too, otherwise a
    # rectangle whose four corners lie on one circle would be misclassified.
    ring_samples = densify_ring(points)
    circle = fit_circle(points, ring_samples)
    if circle is not None and circle.radius >= min_arc_radius and circle.radius <= max_arc_radius \
            and circle.max_error <= tolerance:
        feature = Feature("circle", points, circle=circle,
                          start_angle=0.0, end_angle=2.0 * math.pi,
                          sweep_angle=2.0 * math.pi, ccw=True,
                          max_error=circle.max_error)
        return [feature], {"raw_vertices": raw_edges, "raw_edges": raw_edges,
                           "feature_count": 1, "line_count": 0, "arc_count": 0,
                           "circle_count": 1, "polyline_count": 0,
                           "max_error_mm": circle.max_error}

    # Cut at the strongest corner, then fit the resulting open path.  The path
    # is closed by repeating the first point at the end; the final feature is
    # joined to the first at the cut vertex.
    cut = best_corner_index(points)
    rotated = points[cut:] + points[:cut]
    rotated.append(rotated[0])
    features = recursive_segment(rotated, tolerance, min_arc_sweep_deg,
                                 min_arc_radius, max_arc_radius)

    # A segment exactly at the cut may be represented as an arc spanning the
    # whole path; that is acceptable only if it really covers the ring.  For
    # normal rings this is not triggered because the whole-ring circle test ran
    # above.
    count = {"line": 0, "arc": 0, "circle": 0, "polyline": 0}
    max_err = 0.0
    for f in features:
        count[f.kind] = count.get(f.kind, 0) + 1
        max_err = max(max_err, f.max_error)
    metrics = {
        "raw_vertices": raw_edges,
        "raw_edges": raw_edges,
        "feature_count": len(features),
        "line_count": count["line"],
        "arc_count": count["arc"],
        "circle_count": count["circle"],
        "polyline_count": count["polyline"],
        "max_error_mm": max_err,
        "compression_ratio": (raw_edges / len(features)) if features else 0.0,
    }
    return features, metrics


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--input", required=True, type=Path)
    ap.add_argument("--output", required=True, type=Path)
    ap.add_argument("--tolerance", type=float, default=0.10,
                    help="maximum source-point distance allowed for each feature (mm)")
    ap.add_argument("--corner-angle", type=float, default=20.0,
                    help="used only for choosing the initial ring cut")
    ap.add_argument("--min-arc-sweep-deg", type=float, default=2.0)
    ap.add_argument("--min-arc-radius", type=float, default=0.05)
    ap.add_argument("--max-arc-radius", type=float, default=100000.0)
    ap.add_argument("--parts", default="", help="comma-separated part ids; empty = all polygon_extrusion parts")
    ap.add_argument("--candidate-arc-min-length-mm", type=float, default=5.0,
                    help="mark shorter arcs as exact-collision-only, not candidate anchors")
    ap.add_argument("--candidate-arc-min-radius-mm", type=float, default=1.0,
                    help="mark smaller-radius arcs as exact-collision-only, not candidate anchors")
    args = ap.parse_args()
    if not (args.tolerance > 0 and math.isfinite(args.tolerance)):
        raise SystemExit("--tolerance must be positive and finite")
    if not (args.min_arc_sweep_deg > 0 and args.max_arc_radius > args.min_arc_radius):
        raise SystemExit("invalid arc thresholds")
    if not (args.candidate_arc_min_length_mm >= 0 and math.isfinite(args.candidate_arc_min_length_mm)):
        raise SystemExit("--candidate-arc-min-length-mm must be finite and nonnegative")
    if not (args.candidate_arc_min_radius_mm >= 0 and math.isfinite(args.candidate_arc_min_radius_mm)):
        raise SystemExit("--candidate-arc-min-radius-mm must be finite and nonnegative")
    data = json.loads(args.input.read_text(encoding="utf8"))
    wanted = set(x.strip() for x in args.parts.split(",") if x.strip())
    out: dict[str, Any] = {
        "schema": "seti-contour-features/v1",
        "source_input": str(args.input),
        "parameters": {
            "tolerance_mm": args.tolerance,
            "min_arc_sweep_deg": args.min_arc_sweep_deg,
            "min_arc_radius_mm": args.min_arc_radius,
            "max_arc_radius_mm": args.max_arc_radius,
            "corner_angle_deg": args.corner_angle,
            "candidate_arc_min_length_mm": args.candidate_arc_min_length_mm,
            "candidate_arc_min_radius_mm": args.candidate_arc_min_radius_mm,
        },
        "parts": [],
        "summary": {},
    }
    total_raw_edges = 0
    total_features = 0
    total_arcs = 0
    total_lines = 0
    total_circles = 0
    total_polylines = 0
    total_arc_candidate_anchors = 0
    total_arc_exact_only = 0
    total_max_error = 0.0
    for part in data.get("parts", []):
        geom = part.get("geometry", {})
        if geom.get("type") != "polygon_extrusion":
            continue
        pid = part.get("id", "")
        if wanted and pid not in wanted:
            continue
        rows = []
        for ring_index, key in enumerate(["outer", *(["holes"] if geom.get("holes") else [])]):
            if key == "holes":
                rings = geom.get("holes", [])
            else:
                rings = [geom.get("outer", [])]
            for hole_index, raw_ring in enumerate(rings):
                pts = clean_ring(raw_ring)
                features, metrics = fit_ring(pts, args.tolerance,
                                             args.min_arc_sweep_deg,
                                             args.min_arc_radius,
                                             args.max_arc_radius)
                total_raw_edges += metrics.get("raw_edges", 0)
                total_features += metrics.get("feature_count", 0)
                total_arcs += metrics.get("arc_count", 0)
                total_lines += metrics.get("line_count", 0)
                total_circles += metrics.get("circle_count", 0)
                total_polylines += metrics.get("polyline_count", 0)
                total_max_error = max(total_max_error, metrics.get("max_error_mm", 0.0))
                feature_jsons = []
                for i, feature in enumerate(features):
                    item = feature.to_json(i)
                    item["candidate_anchor"] = is_candidate_arc_anchor(
                        feature,
                        args.candidate_arc_min_length_mm,
                        args.candidate_arc_min_radius_mm,
                    )
                    if feature.kind == "arc":
                        if item["candidate_anchor"]:
                            total_arc_candidate_anchors += 1
                        else:
                            total_arc_exact_only += 1
                    feature_jsons.append(item)
                rows.append({
                    "ring": "outer" if key == "outer" else f"hole{hole_index}",
                    "raw_vertices": len(raw_ring),
                    "features": feature_jsons,
                    "metrics": metrics,
                })
        out["parts"].append({"id": pid, "rings": rows})
    out["summary"] = {
        "raw_edges": total_raw_edges,
        "features": total_features,
        "lines": total_lines,
        "arcs": total_arcs,
        "circles": total_circles,
        "polylines": total_polylines,
        "arc_candidate_anchors": total_arc_candidate_anchors,
        "arc_exact_only": total_arc_exact_only,
        "compression_ratio": (total_raw_edges / total_features) if total_features else 0.0,
        "max_error_mm": total_max_error,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(out, ensure_ascii=False, indent=2) + "\n", encoding="utf8")
    print(json.dumps(out["summary"], indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
