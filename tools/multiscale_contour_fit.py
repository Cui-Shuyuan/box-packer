#!/usr/bin/env python3
"""Multi-scale cyclic contour fitting into lines and circular arcs.

The exact input polygon is never modified.  This tool produces a candidate
abstraction for pose generation only.

Algorithm:
  * rotate a cyclic ring to a dominant corner and split it at a far point;
  * RDP-simplify both halves at --tolerance-mm;
  * run dynamic programming over the simplified vertices, where each interval
    can be represented by a 2D line or a circular arc if its residual is within
    tolerance;
  * arcs may have centres outside the board;
  * emit a compact line/arc feature list plus an SVG preview.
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


def cross(a: Point, b: Point) -> float:
    return a[0] * b[1] - a[1] * b[0]


def sub(a: Point, b: Point) -> Point:
    return (a[0] - b[0], a[1] - b[1])


def clean_ring(raw: list[list[float]]) -> list[Point]:
    pts: list[Point] = []
    for q in raw:
        p = (float(q[0]), float(q[1]))
        if not pts or dist(p, pts[-1]) > 1e-9:
            pts.append(p)
    if len(pts) > 1 and dist(pts[0], pts[-1]) <= 1e-9:
        pts.pop()
    return pts


def turn_angle(prev: Point, here: Point, nxt: Point) -> float:
    u = sub(here, prev)
    v = sub(nxt, here)
    lu, lv = math.hypot(*u), math.hypot(*v)
    if lu <= 1e-12 or lv <= 1e-12:
        return 0.0
    return abs(math.degrees(math.atan2(cross(u, v), u[0] * v[0] + u[1] * v[1])))


def rotate_to_corner(points: list[Point]) -> list[Point]:
    n = len(points)
    if n < 3:
        return points
    best_i, best = 0, -1.0
    for i in range(n):
        a = turn_angle(points[i - 1], points[i], points[(i + 1) % n])
        if a > best:
            best, best_i = a, i
    return points[best_i:] + points[:best_i]


def rdp_indices(points: list[Point], tolerance: float) -> list[int]:
    n = len(points)
    if n <= 2:
        return list(range(n))
    keep = [False] * n
    keep[0] = keep[-1] = True
    stack = [(0, n - 1)]
    while stack:
        i, j = stack.pop()
        if j <= i + 1:
            continue
        a, b = points[i], points[j]
        dx, dy = b[0] - a[0], b[1] - a[1]
        denom = math.hypot(dx, dy)
        best_d, best_k = -1.0, -1
        for k in range(i + 1, j):
            p = points[k]
            if denom <= 1e-12:
                d = dist(p, a)
            else:
                d = abs(dx * (a[1] - p[1]) - (a[0] - p[0]) * dy) / denom
            if d > best_d:
                best_d, best_k = d, k
        if best_d > tolerance:
            keep[best_k] = True
            stack.append((i, best_k))
            stack.append((best_k, j))
    return [i for i, value in enumerate(keep) if value]


def simplify_cyclic(points: list[Point], tolerance: float) -> tuple[list[Point], list[int]]:
    """Return simplified points and original indices in rotated cyclic order."""
    if tolerance <= 0:
        out = points + [points[0]]
        return out, list(range(len(points) + 1))
    rotated = rotate_to_corner(points)
    n = len(rotated)
    far = max(range(n), key=lambda i: dist(rotated[0], rotated[i]))
    first = rotated[: far + 1]
    second = rotated[far:] + [rotated[0]]
    idx1 = rdp_indices(first, tolerance)
    idx2 = rdp_indices(second, tolerance)
    points_out: list[Point] = []
    orig_out: list[int] = []
    for k, i in enumerate(idx1):
        points_out.append(first[i])
        orig_out.append(i)
    # second[0] duplicates far
    for k, i in enumerate(idx2):
        if k == 0:
            continue
        points_out.append(second[i])
        orig_out.append((far + i) % n if i < n - far else n)
    return points_out, orig_out


def fit_line(points: list[Point]) -> dict[str, Any] | None:
    n = len(points)
    if n < 2:
        return None
    mx = sum(p[0] for p in points) / n
    my = sum(p[1] for p in points) / n
    sxx = sum((p[0] - mx) ** 2 for p in points)
    syy = sum((p[1] - my) ** 2 for p in points)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in points)
    if sxx + syy <= 1e-18:
        return None
    theta = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    d = (math.cos(theta), math.sin(theta))
    normal = (-d[1], d[0])
    proj = [ (p[0] - mx) * d[0] + (p[1] - my) * d[1] for p in points ]
    lo, hi = min(proj), max(proj)
    p0 = (mx + d[0] * lo, my + d[1] * lo)
    p1 = (mx + d[0] * hi, my + d[1] * hi)
    errors = [abs((p[0] - p0[0]) * normal[0] + (p[1] - p0[1]) * normal[1]) for p in points]
    length = dist(p0, p1)
    if length <= 1e-9:
        return None
    return {
        "type": "line", "p0": p0, "p1": p1, "length_mm": length,
        "direction": d, "normal": normal,
        "max_error_mm": max(errors, default=0.0),
        "mean_error_mm": sum(errors) / max(1, len(errors)),
    }


def fit_circle(points: list[Point]) -> dict[str, Any] | None:
    n = len(points)
    if n < 5:
        return None
    mx = sum(p[0] for p in points) / n
    my = sum(p[1] for p in points) / n
    xs = [p[0] - mx for p in points]
    ys = [p[1] - my for p in points]
    sx2 = sum(x * x for x in xs)
    sy2 = sum(y * y for y in ys)
    sxy = sum(x * y for x, y in zip(xs, ys))
    sx = sum(xs)
    sy = sum(ys)
    sx3 = sum(x * x * x for x in xs)
    sy3 = sum(y * y * y for y in ys)
    sxy2 = sum(x * y * y for x, y in zip(xs, ys))
    sx2y = sum(x * x * y for x, y in zip(xs, ys))
    a = [[sx2, sxy, sx], [sxy, sy2, sy], [sx, sy, float(n)]]
    rhs = [-(sx3 + sxy2), -(sx2y + sy3), -(sx2 + sy2)]
    # solve 3x3
    m = [row[:] + [rhs[i]] for i, row in enumerate(a)]
    for col in range(3):
        pivot = max(range(col, 3), key=lambda r: abs(m[r][col]))
        if abs(m[pivot][col]) < 1e-20:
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
            if abs(f) <= 1e-20:
                continue
            for j in range(col, 4):
                m[r][j] -= f * m[col][j]
    d, e, f = m[0][3], m[1][3], m[2][3]
    cx = mx - d / 2.0
    cy = my - e / 2.0
    r2 = d * d / 4.0 + e * e / 4.0 - f
    if not math.isfinite(r2) or r2 <= 1e-12:
        return None
    r = math.sqrt(r2)
    radial = [math.hypot(p[0] - cx, p[1] - cy) for p in points]
    errors = [abs(rr - r) for rr in radial]
    angles = [math.atan2(p[1] - cy, p[0] - cx) for p in points]
    sweep = 0.0
    for i in range(1, len(angles)):
        delta = angles[i] - angles[i - 1]
        while delta > math.pi:
            delta -= 2 * math.pi
        while delta < -math.pi:
            delta += 2 * math.pi
        sweep += delta
    if not math.isfinite(r) or r <= 1e-9 or abs(math.degrees(sweep)) <= 1e-6:
        return None
    return {
        "type": "arc", "center": (cx, cy), "radius_mm": r,
        "start_angle_deg": math.degrees(math.atan2(points[0][1] - cy, points[0][0] - cx)),
        "end_angle_deg": math.degrees(math.atan2(points[-1][1] - cy, points[-1][0] - cx)),
        "sweep_deg": math.degrees(sweep),
        "ccw": sweep >= 0,
        "arc_length_mm": r * abs(sweep),
        "max_error_mm": max(errors, default=0.0),
        "mean_error_mm": sum(errors) / max(1, len(errors)),
    }


def point_line_dev(points: list[Point], fit: dict[str, Any]) -> float:
    n = fit["normal"]
    p0 = fit["p0"]
    return max((abs((p[0] - p0[0]) * n[0] + (p[1] - p0[1]) * n[1]) for p in points), default=0.0)


def densify_path(points: list[Point], samples_per_edge: int = 2) -> list[Point]:
    """Sample interior points of each polyline edge.

    Circle fitting only against vertices can misfit a rectangle: all four
    corners lie on one circle even though the edge interiors do not.
    """
    if len(points) < 2:
        return list(points)
    out: list[Point] = [points[0]]
    for a, b in zip(points, points[1:]):
        for k in range(1, samples_per_edge + 1):
            t = k / float(samples_per_edge + 1)
            out.append((a[0] + (b[0] - a[0]) * t,
                        a[1] + (b[1] - a[1]) * t))
        out.append(b)
    return out


def fit_segment(points: list[Point], tolerance: float, min_arc_sweep: float,
                min_arc_radius: float, max_arc_radius: float) -> list[dict[str, Any]]:
    dense = densify_path(points, 2)
    line = fit_line(dense)
    circle = fit_circle(dense)
    candidates: list[dict[str, Any]] = []
    if line and line["max_error_mm"] <= tolerance and line["length_mm"] > 1e-6:
        candidates.append(line)
    if circle and circle["max_error_mm"] <= tolerance:
        sweep = abs(circle["sweep_deg"])
        if (sweep >= min_arc_sweep and
                min_arc_radius <= circle["radius_mm"] <= max_arc_radius and
                circle["arc_length_mm"] > 1e-6):
            candidates.append(circle)
    return candidates


def choose_segment(points: list[Point], tolerance: float, min_arc_sweep: float,
                   min_arc_radius: float, max_arc_radius: float) -> dict[str, Any] | None:
    candidates = fit_segment(points, tolerance, min_arc_sweep, min_arc_radius, max_arc_radius)
    if not candidates:
        return None
    line = next((c for c in candidates if c["type"] == "line"), None)
    arc = next((c for c in candidates if c["type"] == "arc"), None)
    if line is not None:
        # A straight interval should stay a line even though a huge-radius arc
        # can also fit it numerically.
        if arc is None or line["max_error_mm"] <= tolerance * 0.35:
            return line
    if arc is not None:
        if line is None:
            return arc
        # Prefer an arc only when it explains the curvature substantially
        # better than the best straight chord.
        if arc["max_error_mm"] + 1e-12 < line["max_error_mm"] * 0.65:
            return arc
    if line is not None:
        return line
    return arc


def fit_ring_once(points: list[Point], tolerance: float, min_arc_sweep: float,
                  min_arc_radius: float, max_arc_radius: float) -> list[dict[str, Any]]:
    simplified, orig_indices = simplify_cyclic(points, tolerance)
    # Original closed sequence for substring extraction.
    rotated = rotate_to_corner(points)
    n = len(rotated)
    closed = rotated + [rotated[0]]
    m = len(simplified)
    if m < 2:
        return []
    # Map simplified vertices to indices in closed.
    # simplify_cyclic's orig_indices are in rotated order; convert far-half
    # wrap indices to closed indices.
    mapped: list[int] = []
    for idx in orig_indices:
        mapped.append(idx)
    # DP over intervals.
    INF = (1e100, 0, 0, -1, None)
    dp: list[tuple[float, int, float, int, dict[str, Any] | None]] = [INF] * m
    first_choice = choose_segment([closed[mapped[0]]], tolerance, min_arc_sweep,
                                  min_arc_radius, max_arc_radius)
    # A single point is not a primitive; DP starts only after at least one interval.
    dp[0] = (0.0, 0, 0.0, -1, None)
    for j in range(1, m):
        for i in range(0, j):
            if dp[i][0] >= 1e90:
                continue
            a, b = mapped[i], mapped[j]
            if b < a:
                continue
            subpoints = closed[a:b + 1]
            if len(subpoints) < 2:
                continue
            seg = choose_segment(subpoints, tolerance, min_arc_sweep,
                                 min_arc_radius, max_arc_radius)
            if seg is None:
                continue
            err = seg["max_error_mm"] / max(tolerance, 1e-12)
            cost = dp[i][0] + 1.0 + 0.30 * err
            candidate = (cost, dp[i][1] + 1, dp[i][2] + seg["max_error_mm"], i, seg)
            if candidate[:3] < dp[j][:3]:
                dp[j] = candidate
    if dp[-1][3] < 0:
        return []
    # Backtrack.
    primitives: list[dict[str, Any]] = []
    j = m - 1
    while j > 0:
        _, _, _, i, seg = dp[j]
        if seg is None or i < 0:
            break
        primitives.append(seg)
        j = i
    primitives.reverse()
    return primitives


def fit_ring(points: list[Point], tolerance: float, min_arc_sweep: float,
             min_arc_radius: float, max_arc_radius: float) -> list[dict[str, Any]]:
    """Fit a ring, retrying with a tighter tolerance if DP has no valid path.

    A coarse global tolerance can occasionally remove all valid segmentation
    vertices around one very sharp feature.  The effective tolerance is then
    reduced for that ring only; the exact input polygon is unaffected.
    """
    current = tolerance
    for _ in range(5):
        primitives = fit_ring_once(points, current, min_arc_sweep,
                                   min_arc_radius, max_arc_radius)
        if primitives:
            for primitive in primitives:
                primitive["effective_tolerance_mm"] = current
            return primitives
        if current <= 0.05:
            break
        current *= 0.75
    return []


# Fidelity is a global percentage, independent of part size.  The physical
# tolerance scale is fixed:
#   100% -> 0 mm (exact raw contour)
#    50% -> 5 mm maximum candidate-contour deviation
#     0% -> convex-hull outline (special low-detail mode)
MAX_FIDELITY_TOLERANCE_MM = 10.0


def fidelity_to_tolerance_mm(fidelity: float) -> float:
    if not (0.0 <= fidelity <= 100.0) or not math.isfinite(fidelity):
        raise ValueError("fidelity must be in [0,100]")
    return (100.0 - fidelity) / 100.0 * MAX_FIDELITY_TOLERANCE_MM


def convex_hull(points: list[Point]) -> list[Point]:
    pts = sorted(set(points))
    if len(pts) <= 2:
        return pts
    def cross3(o: Point, a: Point, b: Point) -> float:
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower: list[Point] = []
    for p in pts:
        while len(lower) >= 2 and cross3(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper: list[Point] = []
    for p in reversed(pts):
        while len(upper) >= 2 and cross3(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def detect_full_circle(points: list[Point], max_error_mm: float = 0.05) -> dict[str, Any] | None:
    if len(points) < 8:
        return None
    dense = densify_path(points + [points[0]], 1)
    circle = fit_circle(dense)
    if circle is None or circle["max_error_mm"] > max_error_mm:
        return None
    sweep = abs(circle["sweep_deg"])
    if sweep < 350.0:
        return None
    out = dict(circle)
    out["type"] = "circle"
    out["start_angle_deg"] = 0.0
    out["end_angle_deg"] = 360.0
    out["sweep_deg"] = 360.0
    out["arc_length_mm"] = 2.0 * math.pi * out["radius_mm"]
    return out


def raw_edge_lines(points: list[Point], ring_name: str) -> list[dict[str, Any]]:
    out: list[dict[str, Any]] = []
    n = len(points)
    for i in range(n):
        a, b = points[i], points[(i + 1) % n]
        length = dist(a, b)
        if length <= 1e-9:
            continue
        d = ((b[0] - a[0]) / length, (b[1] - a[1]) / length)
        out.append({
            "type": "line", "ring": ring_name, "p0": a, "p1": b,
            "length_mm": length, "direction": d, "normal": (-d[1], d[0]),
            "max_error_mm": 0.0, "mean_error_mm": 0.0,
            "candidate_anchor": True,
        })
    return out


def hull_lines(points: list[Point],
               simplify_tolerance_mm: float = 8.0) -> list[dict[str, Any]]:
    hull = convex_hull(points)
    if len(hull) < 3:
        return []
    simplified, _ = simplify_cyclic(hull, simplify_tolerance_mm)
    if len(simplified) > 1 and dist(simplified[0], simplified[-1]) <= 1e-9:
        simplified = simplified[:-1]
    out: list[dict[str, Any]] = []
    for i, a in enumerate(simplified):
        b = simplified[(i + 1) % len(simplified)]
        length = dist(a, b)
        if length <= 1e-9:
            continue
        d = ((b[0] - a[0]) / length, (b[1] - a[1]) / length)
        out.append({
            "type": "line", "ring": "outer", "p0": a, "p1": b,
            "length_mm": length, "direction": d, "normal": (-d[1], d[0]),
            "max_error_mm": 0.0, "mean_error_mm": 0.0,
            "candidate_anchor": True,
        })
    return out


def arc_points(fit: dict[str, Any], samples: int = 40) -> list[Point]:
    cx, cy = fit["center"]
    r = fit["radius_mm"]
    a0 = math.radians(fit["start_angle_deg"])
    sweep = math.radians(fit["sweep_deg"])
    return [(cx + r * math.cos(a0 + sweep * i / samples),
             cy + r * math.sin(a0 + sweep * i / samples)) for i in range(samples + 1)]


def write_svg(path: Path, raw: list[Point], primitives: list[dict[str, Any]], width: int = 1000) -> None:
    xs = [p[0] for p in raw]
    ys = [p[1] for p in raw]
    minx, maxx, miny, maxy = min(xs), max(xs), min(ys), max(ys)
    margin = 20.0
    sx = width / max(1.0, maxx - minx + 2 * margin)
    height = int((maxy - miny + 2 * margin) * sx)
    def tx(p: Point) -> tuple[float, float]:
        return ((p[0] - minx + margin) * sx, height - (p[1] - miny + margin) * sx)
    lines = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
             '<rect width="100%" height="100%" fill="white"/>']
    poly = " ".join(f"{tx(p)[0]:.3f},{tx(p)[1]:.3f}" for p in raw + [raw[0]])
    lines.append(f'<polyline points="{poly}" fill="none" stroke="#dddddd" stroke-width="2"/>')
    for idx, prim in enumerate(primitives, 1):
        if prim["type"] == "line":
            a, b = tx(prim["p0"]), tx(prim["p1"])
            lines.append(f'<line x1="{a[0]:.3f}" y1="{a[1]:.3f}" x2="{b[0]:.3f}" y2="{b[1]:.3f}" stroke="#e53935" stroke-width="3"/>')
            mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
            lines.append(f'<text x="{mx:.2f}" y="{my:.2f}" font-size="13" fill="#b71c1c">L{idx}</text>')
        else:
            pts = arc_points(prim)
            poly = " ".join(f"{tx(p)[0]:.3f},{tx(p)[1]:.3f}" for p in pts)
            lines.append(f'<polyline points="{poly}" fill="none" stroke="#1e88e5" stroke-width="3"/>')
            c = tx(prim["center"])
            lines.append(f'<circle cx="{c[0]:.3f}" cy="{c[1]:.3f}" r="3" fill="#1e88e5"/>')
            mid = pts[len(pts) // 2]
            m = tx(mid)
            lines.append(f'<text x="{m[0]:.2f}" y="{m[1]:.2f}" font-size="13" fill="#0d47a1">A{idx}</text>')
    lines.append('</svg>')
    path.write_text("\n".join(lines), encoding="utf8")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--part", default="planet-board")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--fidelity", type=float,
                        help="0..100: 0=convex hull/no detail, 100=exact raw edges")
    parser.add_argument("--tolerance-mm", type=float,
                        help="advanced absolute override; do not combine with --fidelity")
    parser.add_argument("--tolerance-ratio", type=float,
                        help="deprecated debug override relative to bbox diagonal")
    parser.add_argument("--min-arc-sweep-deg", type=float, default=15.0)
    parser.add_argument("--min-arc-radius-mm", type=float, default=1.0)
    parser.add_argument("--max-arc-radius-mm", type=float, default=300.0)
    parser.add_argument("--svg", type=Path)
    args = parser.parse_args()

    if args.fidelity is None and args.tolerance_mm is None and args.tolerance_ratio is None:
        raise SystemExit("provide --fidelity (0..100)")
    if args.fidelity is not None and args.tolerance_mm is not None:
        raise SystemExit("use either --fidelity or --tolerance-mm, not both")
    if args.fidelity is not None and not (0.0 <= args.fidelity <= 100.0):
        raise SystemExit("--fidelity must be inside [0,100]")
    if args.tolerance_mm is not None and args.tolerance_mm < 0:
        raise SystemExit("--tolerance-mm must be nonnegative")
    if args.tolerance_ratio is not None and args.tolerance_ratio < 0:
        raise SystemExit("--tolerance-ratio must be nonnegative")

    data = json.loads(args.input.read_text(encoding="utf8"))
    part = next((p for p in data.get("parts", []) if p.get("id") == args.part), None)
    if part is None:
        raise SystemExit(f"part {args.part!r} not found")
    geom = part.get("geometry", {})
    if geom.get("type") != "polygon_extrusion":
        raise SystemExit("only polygon_extrusion parts are supported")

    outer = clean_ring(geom.get("outer", []))
    holes = [clean_ring(h) for h in geom.get("holes", []) if len(clean_ring(h)) >= 3]
    xs = [p[0] for p in outer]
    ys = [p[1] for p in outer]
    diagonal = math.hypot(max(xs) - min(xs), max(ys) - min(ys))

    if args.fidelity is not None:
        fidelity = args.fidelity
        if fidelity <= 0.0:
            mode = "convex_hull"
            tolerance_mm = 0.0
        elif fidelity >= 100.0:
            mode = "exact_raw"
            tolerance_mm = 0.0
        else:
            mode = "fitted"
            tolerance_mm = fidelity_to_tolerance_mm(fidelity)
    elif args.tolerance_mm is not None:
        fidelity = None
        mode = "absolute_tolerance"
        tolerance_mm = args.tolerance_mm
    else:
        fidelity = None
        mode = "deprecated_bbox_ratio"
        tolerance_mm = diagonal * args.tolerance_ratio

    def fit_one_ring(name: str, pts: list[Point]) -> list[dict[str, Any]]:
        full_circle = detect_full_circle(pts)
        if full_circle is not None:
            full_circle["ring"] = name
            full_circle["candidate_anchor"] = True
            return [full_circle]
        if mode == "convex_hull":
            return hull_lines(pts) if name == "outer" else []
        if mode == "exact_raw":
            return raw_edge_lines(pts, name)
        fitted = fit_ring(pts, tolerance_mm, args.min_arc_sweep_deg,
                          args.min_arc_radius_mm, args.max_arc_radius_mm)
        for primitive in fitted:
            primitive["ring"] = name
            primitive["candidate_anchor"] = True
        return fitted

    primitives: list[dict[str, Any]] = []
    primitives.extend(fit_one_ring("outer", outer))
    for index, hole in enumerate(holes):
        primitives.extend(fit_one_ring(f"hole{index}", hole))

    counts = {"line": 0, "arc": 0, "circle": 0}
    for p in primitives:
        counts[p["type"]] = counts.get(p["type"], 0) + 1
    center_count = counts.get("arc", 0) + counts.get("circle", 0)
    result = {
        "schema": "multiscale-contour-fit/v1",
        "part": args.part,
        "parameters": {
            "fidelity": fidelity,
            "mode": mode,
            "tolerance_mm": tolerance_mm,
            "hull_simplify_tolerance_mm": MAX_FIDELITY_TOLERANCE_MM,
            "fidelity_tolerance_scale_mm": MAX_FIDELITY_TOLERANCE_MM,
            "bbox_diagonal_mm": diagonal,
            "min_arc_sweep_deg": args.min_arc_sweep_deg,
            "min_arc_radius_mm": args.min_arc_radius_mm,
            "max_arc_radius_mm": args.max_arc_radius_mm,
        },
        "counts": counts,
        "candidate_circle_centers": center_count,
        "primitive_count": len(primitives),
        "primitives": primitives,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf8")
    if args.svg:
        write_svg(args.svg, outer, primitives)
    print(json.dumps({"part": args.part, "fidelity": fidelity, "mode": mode,
                      "tolerance_mm": tolerance_mm,
                      "primitive_count": len(primitives),
                      "counts": counts,
                      "candidate_circle_centers": center_count}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
