// Authoritative 2D boundary geometry for the packer.
//
// A profile ring is a closed sequence of line segments and circular arcs.
// Tessellated point rings may still be generated for acceleration or legacy
// preview code, but they are derived data and are never the authoritative
// collision/support representation.
#pragma once

#include "core/geometry_types.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace curve_geom {

using namespace std;

static constexpr double cg_pi = 3.141592653589793238462643383279502884;
static constexpr double cg_eps = 1e-9;
static constexpr double cg_angle_slack = 1e-8;

inline double cg_norm_angle(double a) {
    a = fmod(a, 2.0 * cg_pi);
    if (a < 0.0)
        a += 2.0 * cg_pi;
    return a;
}
inline double cg_signed_angle_delta(double from, double to) {
    double d = fmod(to - from + cg_pi, 2.0 * cg_pi);
    if (d < 0.0)
        d += 2.0 * cg_pi;
    return d - cg_pi;
}
inline bool cg_angle_on_arc(double angle, double start, double sweep, double slack = cg_angle_slack) {
    const double span = fabs(sweep);
    if (span >= 2.0 * cg_pi - 1e-7)
        return true;
    if (span <= 1e-12)
        return false;
    if (sweep >= 0.0)
        return cg_norm_angle(angle - start) <= span + slack;
    return cg_norm_angle(start - angle) <= span + slack;
}

struct Box2 {
    Vec2 lo{1e300, 1e300};
    Vec2 hi{-1e300, -1e300};
    bool valid() const {
        return lo.x <= hi.x && lo.y <= hi.y;
    }
    void add(Vec2 p) {
        lo.x = min(lo.x, p.x);
        lo.y = min(lo.y, p.y);
        hi.x = max(hi.x, p.x);
        hi.y = max(hi.y, p.y);
    }
    void add(const Box2& b) {
        if (!b.valid())
            return;
        add(b.lo);
        add(b.hi);
    }
    bool overlaps(const Box2& b, double tol = 0.0) const {
        return valid() && b.valid() && lo.x <= b.hi.x + tol && b.lo.x <= hi.x + tol && lo.y <= b.hi.y + tol &&
               b.lo.y <= hi.y + tol;
    }
};

struct Edge {
    enum class Kind : uint8_t { Line = 0, Arc = 1 };
    Kind kind = Kind::Line;
    Vec2 a{}, b{}; // endpoints; a==b for a full circle
    Vec2 center{};
    double radius = 0.0;
    double start_angle = 0.0;
    double sweep = 0.0; // signed radians

    static Edge line(Vec2 p0, Vec2 p1) {
        Edge e;
        e.kind = Kind::Line;
        e.a = p0;
        e.b = p1;
        return e;
    }
    static Edge arc(Vec2 c, double r, double start, double sweep_rad) {
        Edge e;
        e.kind = Kind::Arc;
        e.center = c;
        e.radius = r;
        e.start_angle = start;
        e.sweep = sweep_rad;
        e.a = c + Vec2{cos(start), sin(start)} * r;
        e.b = c + Vec2{cos(start + sweep_rad), sin(start + sweep_rad)} * r;
        return e;
    }
    bool is_line() const {
        return kind == Kind::Line;
    }
    bool is_arc() const {
        return kind == Kind::Arc;
    }
    bool full_circle() const {
        return is_arc() && fabs(sweep) >= 2.0 * cg_pi - 1e-9;
    }

    Vec2 point(double t) const {
        if (is_line())
            return a + (b - a) * t;
        const double angle = start_angle + sweep * t;
        return center + Vec2{cos(angle), sin(angle)} * radius;
    }
    Vec2 tangent(double t) const {
        if (is_line())
            return b - a;
        const double angle = start_angle + sweep * t;
        return Vec2{-sin(angle), cos(angle)} * (radius * sweep);
    }
    double length() const {
        return is_line() ? len2(b - a) : radius * fabs(sweep);
    }
    Box2 bounds() const {
        Box2 box;
        box.add(a);
        box.add(b);
        if (is_arc()) {
            for (double angle : {0.0, 0.5 * cg_pi, cg_pi, 1.5 * cg_pi})
                if (cg_angle_on_arc(angle, start_angle, sweep))
                    box.add(center + Vec2{cos(angle), sin(angle)} * radius);
        }
        return box;
    }
    // Contribution to 0.5 * closed integral of (x dy - y dx).
    double signed_area_term() const {
        if (is_line())
            return 0.5 * (a.x * b.y - b.x * a.y);
        const double t1 = start_angle + sweep;
        const double ex = sin(t1) - sin(start_angle);
        const double ey = cos(t1) - cos(start_angle);
        return 0.5 * (radius * center.x * ex - radius * center.y * ey + radius * radius * sweep);
    }
    double distance_to(Vec2 p) const {
        if (is_line()) {
            const Vec2 ab = b - a;
            const double l2 = dot2(ab, ab);
            if (l2 <= 1e-24)
                return dist2(p, a);
            const double t = clamp(dot2(p - a, ab) / l2, 0.0, 1.0);
            return dist2(p, a + ab * t);
        }
        const Vec2 d = p - center;
        const double angle = atan2(d.y, d.x);
        if (fabs(len2(d) - radius) <= cg_eps && cg_angle_on_arc(angle, start_angle, sweep))
            return 0.0;
        return min(dist2(p, a), dist2(p, b));
    }
};

struct Ring {
    vector<Edge> edges;
    bool empty() const {
        return edges.empty();
    }
    bool closed(double tol = 1e-6) const {
        if (edges.size() < 1)
            return false;
        for (size_t i = 0; i < edges.size(); ++i)
            if (dist2(edges[i].b, edges[(i + 1) % edges.size()].a) > tol)
                return false;
        return true;
    }
    Box2 bounds() const {
        Box2 box;
        for (const auto& e : edges)
            box.add(e.bounds());
        return box;
    }
    double signed_area() const {
        double a = 0.0;
        for (const auto& e : edges)
            a += e.signed_area_term();
        return a;
    }
    double abs_area() const {
        return fabs(signed_area());
    }
    vector<Vec2> tessellate(double tolerance) const;
};

struct Profile {
    Ring outer;
    vector<Ring> holes;
    double fit_tolerance_mm = 0.0;
    double max_error_mm = 0.0;
    bool source_has_arcs = false;
    bool empty() const {
        return outer.empty();
    }

    Box2 bounds() const {
        Box2 box = outer.bounds();
        for (const auto& h : holes)
            box.add(h.bounds());
        return box;
    }
    double area() const {
        double a = fabs(outer.signed_area());
        for (const auto& h : holes)
            a -= fabs(h.signed_area());
        return max(0.0, a);
    }
    bool has_arcs() const {
        if (outer.empty())
            return false;
        for (const auto& e : outer.edges)
            if (e.is_arc())
                return true;
        for (const auto& h : holes)
            for (const auto& e : h.edges)
                if (e.is_arc())
                    return true;
        return false;
    }
};

inline size_t arc_tessellation_segments(const Edge& e, double tolerance) {
    if (e.is_line())
        return 1;
    const double span = fabs(e.sweep);
    if (span <= 1e-12)
        return 1;
    if (e.full_circle()) {
        // Keep a hard cap; the curve remains authoritative even if this derived
        // point ring is intentionally coarse.
        const double tol = max(1e-5, tolerance);
        const double max_angle = 2.0 * acos(max(-1.0, min(1.0, 1.0 - tol / max(e.radius, tol))));
        return max<size_t>(8, min<size_t>(512, (size_t)ceil(span / max(max_angle, 1e-4))));
    }
    const double tol = max(1e-5, tolerance);
    const double max_angle = 2.0 * acos(max(-1.0, min(1.0, 1.0 - tol / max(e.radius, tol))));
    return max<size_t>(1, min<size_t>(512, (size_t)ceil(span / max(max_angle, 1e-4))));
}

inline vector<Vec2> Ring::tessellate(double tolerance) const {
    vector<Vec2> points;
    if (edges.empty())
        return points;
    for (const auto& e : edges) {
        if (e.is_line()) {
            points.push_back(e.a);
            continue;
        }
        const size_t n = arc_tessellation_segments(e, tolerance);
        // Emit the start point and interior samples. The next edge supplies the
        // shared endpoint, avoiding duplicate vertices in the derived ring.
        for (size_t i = 0; i < n; ++i)
            points.push_back(e.point((double)i / (double)n));
    }
    // Remove duplicates while preserving order.
    vector<Vec2> clean;
    for (Vec2 p : points) {
        if (clean.empty() || dist2(clean.back(), p) > 1e-9)
            clean.push_back(p);
    }
    if (clean.size() > 1 && dist2(clean.front(), clean.back()) <= 1e-9)
        clean.pop_back();
    return clean;
}

inline Ring ring_from_points(const vector<Vec2>& points) {
    Ring ring;
    if (points.size() < 2)
        return ring;
    for (size_t i = 0; i < points.size(); ++i)
        ring.edges.push_back(Edge::line(points[i], points[(i + 1) % points.size()]));
    return ring;
}

inline Edge reverse_edge(const Edge& e) {
    if (e.is_line())
        return Edge::line(e.b, e.a);
    return Edge::arc(e.center, e.radius, e.start_angle + e.sweep, -e.sweep);
}

inline void reverse_ring(Ring& ring) {
    reverse(ring.edges.begin(), ring.edges.end());
    for (auto& e : ring.edges)
        e = reverse_edge(e);
}

inline void normalize_profile_winding(Profile& p) {
    if (p.outer.signed_area() < 0.0)
        reverse_ring(p.outer);
    for (auto& h : p.holes)
        if (h.signed_area() > 0.0)
            reverse_ring(h);
}

inline Profile profile_from_point_rings(const vector<Vec2>& outer, const vector<vector<Vec2>>& holes) {
    Profile p;
    p.outer = ring_from_points(outer);
    for (const auto& h : holes)
        p.holes.push_back(ring_from_points(h));
    return p;
}

inline void add_scale(Vec2& p, double s) {
    p = p * s;
}

inline Edge transform_edge(const Edge& e, const Vec2& x_axis, const Vec2& y_axis, Vec2 origin, double scale,
                           bool flip) {
    auto tf = [&](Vec2 p) {
        return origin + x_axis * p.x + y_axis * p.y;
    };
    if (e.is_line())
        return Edge::line(tf(e.a), tf(e.b));
    const Vec2 c = tf(e.center);
    if (flip) {
        const Vec2 a2 = tf(e.a);
        double start2 = atan2(a2.y - c.y, a2.x - c.x);
        return Edge::arc(c, e.radius * fabs(scale), start2, -e.sweep);
    }
    const Vec2 a2 = tf(e.a);
    double start2 = atan2(a2.y - c.y, a2.x - c.x);
    return Edge::arc(c, e.radius * fabs(scale), start2, e.sweep);
}

inline Profile transform_profile(const Profile& in, const Vec2& x_axis, const Vec2& y_axis, Vec2 origin) {
    const double det = cross2(x_axis, y_axis);
    const double scale = sqrt(fabs(det));
    const bool flip = det < 0.0;
    Profile out;
    out.fit_tolerance_mm = in.fit_tolerance_mm;
    out.max_error_mm = in.max_error_mm;
    out.source_has_arcs = in.source_has_arcs;
    for (const auto& e : in.outer.edges)
        out.outer.edges.push_back(transform_edge(e, x_axis, y_axis, origin, scale, flip));
    for (const auto& h : in.holes) {
        Ring hr;
        for (const auto& e : h.edges)
            hr.edges.push_back(transform_edge(e, x_axis, y_axis, origin, scale, flip));
        out.holes.push_back(move(hr));
    }
    return out;
}

inline Profile translate_profile(const Profile& in, Vec2 shift) {
    return transform_profile(in, {1, 0}, {0, 1}, shift);
}

inline Profile mirror_x_profile(const Profile& in) {
    return transform_profile(in, {-1, 0}, {0, 1}, {0, 0});
}

// ---------------------------------------------------------------------------
// Exact point and intersection predicates
// ---------------------------------------------------------------------------
// Distance from a point to a finite line segment.  Tolerance arguments in this
// geometry kernel are millimetres, never segment-parameter fractions.
inline Vec2 closest_point_on_segment(Vec2 p, Vec2 a, Vec2 b) {
    const Vec2 ab = b - a;
    const double length2 = dot2(ab, ab);
    if (length2 <= 1e-24)
        return a;
    const double t = clamp(dot2(p - a, ab) / length2, 0.0, 1.0);
    return a + ab * t;
}

inline double point_segment_distance(Vec2 p, Vec2 a, Vec2 b) {
    return dist2(p, closest_point_on_segment(p, a, b));
}

inline bool point_near_segment(Vec2 p, Vec2 a, Vec2 b, double tol) {
    return point_segment_distance(p, a, b) <= tol;
}

inline bool line_intersection(Vec2 a, Vec2 b, Vec2 c, Vec2 d, Vec2* out, double tol = 1e-9) {
    const Vec2 r = b - a, s = d - c;
    const double rl = len2(r), sl = len2(s);
    if (rl <= cg_eps && sl <= cg_eps) {
        if (dist2(a, c) > tol)
            return false;
        if (out)
            *out = (a + c) * 0.5;
        return true;
    }
    if (rl <= cg_eps) {
        if (!point_near_segment(a, c, d, tol))
            return false;
        if (out)
            *out = a;
        return true;
    }
    if (sl <= cg_eps) {
        if (!point_near_segment(c, a, b, tol))
            return false;
        if (out)
            *out = c;
        return true;
    }
    const double den = cross2(r, s);
    // Nearly parallel segments have no single crossing point.  Treat them as
    // touching only when an endpoint of one is within the metric tolerance of
    // the other segment (covers collinear overlap and near-collinear contact).
    if (fabs(den) <= cg_eps * max(1.0, rl * sl)) {
        for (Vec2 p : {a, b})
            if (point_near_segment(p, c, d, tol)) {
                if (out)
                    *out = p;
                return true;
            }
        for (Vec2 p : {c, d})
            if (point_near_segment(p, a, b, tol)) {
                if (out)
                    *out = p;
                return true;
            }
        return false;
    }
    const Vec2 ac = c - a;
    const double t = cross2(ac, s) / den;
    const double u = cross2(ac, r) / den;
    const Vec2 p = a + r * t;
    // The infinite-line intersection is only a segment contact if it lies
    // within the requested millimetre tolerance of both finite segments.
    if (!point_near_segment(p, a, b, tol) || !point_near_segment(p, c, d, tol))
        return false;
    (void)u;
    if (out)
        *out = p;
    return true;
}

inline vector<Vec2> line_arc_intersections(Vec2 a, Vec2 b, const Edge& arc, double tol = 1e-8) {
    vector<Vec2> out;
    const Vec2 d = b - a;
    const Vec2 f = a - arc.center;
    const double A = dot2(d, d);
    const double B = 2.0 * dot2(f, d);
    const double C = dot2(f, f) - arc.radius * arc.radius;
    if (A <= 1e-24)
        return out;
    auto add_point = [&](Vec2 p) {
        if (!point_near_segment(p, a, b, tol))
            return;
        const double angle = atan2(p.y - arc.center.y, p.x - arc.center.x);
        if (!cg_angle_on_arc(angle, arc.start_angle, arc.sweep, 1e-7))
            return;
        if (dist2(p, arc.center) > arc.radius + tol)
            return;
        for (Vec2 q : out)
            if (dist2(p, q) <= max(tol, cg_eps))
                return;
        out.push_back(p);
    };
    double disc = B * B - 4.0 * A * C;
    if (disc < 0.0) {
        // Near-tangent line: report the closest point when it is within the
        // metric tolerance of both the segment and the circle.
        const double t = -B / (2.0 * A);
        const Vec2 closest = a + d * t;
        if (dist2(closest, arc.center) <= arc.radius + tol)
            add_point(closest);
        return out;
    }
    const double sq = sqrt(disc);
    for (double t : {(-B - sq) / (2.0 * A), (-B + sq) / (2.0 * A)})
        add_point(a + d * t);
    return out;
}

inline vector<Vec2> arc_arc_intersections(const Edge& A, const Edge& B, double tol = 1e-8) {
    vector<Vec2> out;
    const Vec2 d = B.center - A.center;
    const double dist = len2(d);
    if (dist <= tol && fabs(A.radius - B.radius) <= tol) {
        // Coincident circles: report shared endpoints only. Proper overlap is
        // handled by the interior-point/containment checks.
        for (Vec2 p : {A.a, A.b, B.a, B.b}) {
            const double aa = atan2(p.y - A.center.y, p.x - A.center.x);
            const double ab = atan2(p.y - B.center.y, p.x - B.center.x);
            if (cg_angle_on_arc(aa, A.start_angle, A.sweep, 1e-7) &&
                cg_angle_on_arc(ab, B.start_angle, B.sweep, 1e-7)) {
                bool dup = false;
                for (Vec2 q : out)
                    if (dist2(p, q) <= tol) {
                        dup = true;
                        break;
                    }
                if (!dup)
                    out.push_back(p);
            }
        }
        return out;
    }
    if (dist <= tol || dist > A.radius + B.radius + tol || dist < fabs(A.radius - B.radius) - tol)
        return out;
    const double a = (A.radius * A.radius - B.radius * B.radius + dist * dist) / (2.0 * dist);
    const double h2 = A.radius * A.radius - a * a;
    if (h2 < -tol)
        return out;
    const double h = sqrt(max(0.0, h2));
    const Vec2 u = d / dist;
    const Vec2 mid = A.center + u * a;
    const Vec2 perp = perp_left(u) * h;
    for (Vec2 p : {mid + perp, mid - perp}) {
        const double aa = atan2(p.y - A.center.y, p.x - A.center.x);
        const double ab = atan2(p.y - B.center.y, p.x - B.center.x);
        if (!cg_angle_on_arc(aa, A.start_angle, A.sweep, 1e-7))
            continue;
        if (!cg_angle_on_arc(ab, B.start_angle, B.sweep, 1e-7))
            continue;
        bool dup = false;
        for (Vec2 q : out)
            if (dist2(p, q) <= tol) {
                dup = true;
                break;
            }
        if (!dup)
            out.push_back(p);
    }
    return out;
}

inline vector<Vec2> edge_intersections(const Edge& A, const Edge& B, double tol = 1e-8) {
    if (A.is_line() && B.is_line()) {
        Vec2 p;
        if (line_intersection(A.a, A.b, B.a, B.b, &p, tol))
            return {p};
        return {};
    }
    if (A.is_line() && B.is_arc())
        return line_arc_intersections(A.a, A.b, B, tol);
    if (A.is_arc() && B.is_line())
        return line_arc_intersections(B.a, B.b, A, tol);
    return arc_arc_intersections(A, B, tol);
}

inline vector<Vec2> profile_boundary_intersections(const Profile& A, const Profile& B, double tol = 1e-8) {
    vector<Vec2> out;
    auto process = [&](const Edge& a, const Edge& b) {
        for (Vec2 p : edge_intersections(a, b, tol)) {
            bool dup = false;
            for (Vec2 q : out)
                if (dist2(p, q) <= tol) {
                    dup = true;
                    break;
                }
            if (!dup)
                out.push_back(p);
        }
    };
    for (const auto& a : A.outer.edges) {
        for (const auto& b : B.outer.edges)
            process(a, b);
        for (const auto& h : B.holes)
            for (const auto& b : h.edges)
                process(a, b);
    }
    for (const auto& h : A.holes)
        for (const auto& a : h.edges) {
            for (const auto& b : B.outer.edges)
                process(a, b);
            for (const auto& hb : B.holes)
                for (const auto& b : hb.edges)
                    process(a, b);
        }
    return out;
}

inline bool edge_on_boundary(const Edge& e, Vec2 p, double tol) {
    return e.distance_to(p) <= tol;
}

inline bool point_on_any_boundary(const Profile& p, Vec2 q, double tol = 1e-7) {
    for (const auto& e : p.outer.edges)
        if (edge_on_boundary(e, q, tol))
            return true;
    for (const auto& h : p.holes)
        for (const auto& e : h.edges)
            if (edge_on_boundary(e, q, tol))
                return true;
    return false;
}

inline bool ray_intersects_arc_to_right(const Edge& e, double y, double x, double tol) {
    if (!e.is_arc())
        return false;
    const double s = (y - e.center.y) / max(e.radius, 1e-15);
    if (s < -1.0 - tol || s > 1.0 + tol)
        return false;
    if (fabs(s) >= 1.0 - 1e-10)
        return false; // tangent: no crossing
    const double base = asin(clamp(s, -1.0, 1.0));
    const double angles[2] = {base, cg_pi - base};
    for (double angle : angles) {
        const double aa = cg_norm_angle(angle);
        if (!cg_angle_on_arc(aa, e.start_angle, e.sweep, 1e-7))
            continue;
        const double xi = e.center.x + e.radius * cos(aa);
        if (xi > x + tol)
            return true;
    }
    return false;
}

inline bool ring_contains_generic(const Ring& ring, Vec2 p, double yline, double tol) {
    int crossings = 0;
    for (const auto& e : ring.edges) {
        if (e.is_line()) {
            const Vec2 a = e.a, b = e.b;
            if ((a.y > yline) != (b.y > yline)) {
                const double xint = a.x + (yline - a.y) * (b.x - a.x) / (b.y - a.y);
                if (xint > p.x + tol)
                    ++crossings;
            }
        } else {
            if (ray_intersects_arc_to_right(e, yline, p.x, tol))
                ++crossings;
        }
    }
    return (crossings & 1) != 0;
}

inline bool ring_has_vertex_on_ray(const Ring& ring, double y, double tol) {
    for (const auto& e : ring.edges)
        if (fabs(e.a.y - y) <= tol || fabs(e.b.y - y) <= tol)
            return true;
    return false;
}

// -1 outside, 0 on boundary, +1 strictly inside the ring.
inline int point_in_ring(const Ring& ring, Vec2 p, double tol = 1e-8) {
    for (const auto& e : ring.edges)
        if (e.distance_to(p) <= tol)
            return 0;
    double yline = p.y;
    // Avoid ray degeneracies at vertices and tangencies. The point is known not
    // to lie on the boundary at this stage, so a tiny vertical perturbation is
    // geometrically harmless.
    for (int attempt = 0; attempt < 4; ++attempt) {
        bool degeneracy = ring_has_vertex_on_ray(ring, yline, tol * 4.0);
        if (!degeneracy)
            break;
        yline = p.y + (attempt + 1) * (tol * 16.0 + 1e-10);
    }
    return ring_contains_generic(ring, p, yline, tol) ? 1 : -1;
}

// -1 outside, 0 on boundary, +1 strictly inside material (outer minus holes).
inline int point_in_profile(const Profile& p, Vec2 q, double tol = 1e-8) {
    const int outer = point_in_ring(p.outer, q, tol);
    if (outer < 0)
        return -1;
    if (outer == 0)
        return 0;
    for (const auto& h : p.holes) {
        const int in_hole = point_in_ring(h, q, tol);
        if (in_hole == 0)
            return 0;
        if (in_hole > 0)
            return -1;
    }
    return 1;
}

// Intersections of a vertical line with every boundary edge of a ring.
struct YCrossing {
    double y = 0.0;
    const Edge* edge = nullptr;
};

inline vector<YCrossing> ring_y_crossings(const Ring& ring, double x, double tol) {
    vector<YCrossing> ys;
    for (const auto& e : ring.edges) {
        if (e.is_line()) {
            const Vec2 a = e.a, b = e.b;
            if ((a.x > x) == (b.x > x))
                continue;
            const double y = a.y + (x - a.x) * (b.y - a.y) / (b.x - a.x);
            ys.push_back({y, &e});
        } else {
            const double s = (x - e.center.x) / max(e.radius, 1e-15);
            if (s < -1.0 - tol || s > 1.0 + tol)
                continue;
            const double base = acos(clamp(s, -1.0, 1.0));
            for (double angle : {base, -base}) {
                const double aa = cg_norm_angle(angle);
                if (!cg_angle_on_arc(aa, e.start_angle, e.sweep, 1e-7))
                    continue;
                const double y = e.center.y + e.radius * sin(aa);
                ys.push_back({y, &e});
            }
        }
    }
    sort(ys.begin(), ys.end(), [](const YCrossing& a, const YCrossing& b) { return a.y < b.y; });
    vector<YCrossing> unique;
    for (const auto& c : ys)
        if (unique.empty() || fabs(c.y - unique.back().y) > tol)
            unique.push_back(c);
    return unique;
}

struct VerticalInterval {
    double lo = 0.0, hi = 0.0;
    const Edge* lower = nullptr;
    const Edge* upper = nullptr;
};

// Intersections of a horizontal line with the material region along X.
inline vector<double> ring_x_crossings_at_y(const Ring& ring, double y, double tol) {
    vector<double> xs;
    for (const auto& e : ring.edges) {
        if (e.is_line()) {
            const Vec2 a = e.a, b = e.b;
            if ((a.y > y) == (b.y > y))
                continue;
            xs.push_back(a.x + (y - a.y) * (b.x - a.x) / (b.y - a.y));
        } else {
            const double s = (y - e.center.y) / max(e.radius, 1e-15);
            if (s < -1.0 - tol || s > 1.0 + tol)
                continue;
            const double base = asin(clamp(s, -1.0, 1.0));
            for (double angle : {base, cg_pi - base}) {
                const double aa = cg_norm_angle(angle);
                if (!cg_angle_on_arc(aa, e.start_angle, e.sweep, 1e-7))
                    continue;
                xs.push_back(e.center.x + e.radius * cos(aa));
            }
        }
    }
    sort(xs.begin(), xs.end());
    vector<double> unique;
    for (double x : xs)
        if (unique.empty() || fabs(x - unique.back()) > tol)
            unique.push_back(x);
    return unique;
}

inline vector<pair<double, double>> profile_horizontal_intervals(const Profile& p, double y,
                                                                 double tol = 1e-8) {
    vector<pair<double, double>> result;
    auto outer_x = ring_x_crossings_at_y(p.outer, y, tol);
    for (size_t i = 1; i < outer_x.size(); i += 2)
        if (outer_x[i] > outer_x[i - 1] + tol)
            result.emplace_back(outer_x[i - 1], outer_x[i]);
    for (const auto& h : p.holes) {
        auto hx = ring_x_crossings_at_y(h, y, tol);
        vector<pair<double, double>> holes;
        for (size_t i = 1; i < hx.size(); i += 2)
            if (hx[i] > hx[i - 1] + tol)
                holes.emplace_back(hx[i - 1], hx[i]);
        vector<pair<double, double>> next;
        for (const auto& r : result) {
            double cursor = r.first;
            for (const auto& hh : holes) {
                if (hh.second <= cursor + tol || hh.first >= r.second - tol)
                    continue;
                if (hh.first > cursor + tol)
                    next.emplace_back(cursor, min(hh.first, r.second));
                cursor = max(cursor, hh.second);
            }
            if (cursor < r.second - tol)
                next.emplace_back(cursor, r.second);
        }
        result = move(next);
    }
    return result;
}

inline vector<VerticalInterval> profile_vertical_intervals(const Profile& p, double x, double tol = 1e-8) {
    vector<VerticalInterval> result;
    auto outer_y = ring_y_crossings(p.outer, x, tol);
    for (size_t i = 1; i < outer_y.size(); i += 2)
        if (outer_y[i].y > outer_y[i - 1].y + tol)
            result.push_back({outer_y[i - 1].y, outer_y[i].y, outer_y[i - 1].edge, outer_y[i].edge});
    for (const auto& h : p.holes) {
        auto hy = ring_y_crossings(h, x, tol);
        vector<VerticalInterval> holes;
        for (size_t i = 1; i < hy.size(); i += 2)
            if (hy[i].y > hy[i - 1].y + tol)
                holes.push_back({hy[i - 1].y, hy[i].y, hy[i - 1].edge, hy[i].edge});
        vector<VerticalInterval> next;
        for (const auto& r : result) {
            double cursor = r.lo;
            for (const auto& hh : holes) {
                if (hh.hi <= cursor + tol || hh.lo >= r.hi - tol)
                    continue;
                if (hh.lo > cursor + tol)
                    next.push_back({cursor, min(hh.lo, r.hi), r.lower, r.upper});
                cursor = max(cursor, hh.hi);
            }
            if (cursor < r.hi - tol)
                next.push_back({cursor, r.hi, r.lower, r.upper});
        }
        result = move(next);
    }
    return result;
}

inline optional<Vec2> profile_interior_point(const Profile& p, double tol = 1e-8) {
    const Box2 b = p.bounds();
    if (!b.valid())
        return nullopt;
    for (double frac : {0.5, 0.37, 0.63, 0.25, 0.75, 0.12, 0.88}) {
        const double x = b.lo.x + (b.hi.x - b.lo.x) * frac;
        auto pieces = profile_vertical_intervals(p, x, tol);
        if (pieces.empty())
            continue;
        size_t best = 0;
        for (size_t i = 1; i < pieces.size(); ++i)
            if (pieces[i].hi - pieces[i].lo > pieces[best].hi - pieces[best].lo)
                best = i;
        if (pieces[best].hi - pieces[best].lo > tol * 4.0) {
            Vec2 q{x, (pieces[best].lo + pieces[best].hi) * 0.5};
            if (point_in_profile(p, q, tol) > 0)
                return q;
        }
    }
    return nullopt;
}

inline bool proper_line_line_cross(const Edge& A, const Edge& B, double tol) {
    const Vec2 r = A.b - A.a, s = B.b - B.a;
    const double den = cross2(r, s);
    if (fabs(den) <= tol)
        return false;
    const Vec2 ac = B.a - A.a;
    const double t = cross2(ac, s) / den;
    const double u = cross2(ac, r) / den;
    return t > tol && t < 1.0 - tol && u > tol && u < 1.0 - tol;
}

inline bool proper_crossing(const Edge& A, const Edge& B, double tol = 1e-8) {
    if (A.is_line() && B.is_line())
        return proper_line_line_cross(A, B, tol);
    auto pts = edge_intersections(A, B, tol);
    for (Vec2 p : pts) {
        if (A.is_arc() && B.is_arc()) {
            const double ta = atan2(p.y - A.center.y, p.x - A.center.x);
            const double tb = atan2(p.y - B.center.y, p.x - B.center.x);
            const double da = max(1e-7, min(1e-4, fabs(A.sweep) * 1e-4));
            const double db = max(1e-7, min(1e-4, fabs(B.sweep) * 1e-4));
            const Vec2 a1 = A.center + Vec2{cos(ta - da), sin(ta - da)} * A.radius;
            const Vec2 a2 = A.center + Vec2{cos(ta + da), sin(ta + da)} * A.radius;
            const double f1 = dot2(a1 - B.center, a1 - B.center) - B.radius * B.radius;
            const double f2 = dot2(a2 - B.center, a2 - B.center) - B.radius * B.radius;
            if (f1 * f2 < 0.0)
                return true;
            (void)tb;
            (void)db;
        } else if (A.is_line() && B.is_arc()) {
            const Vec2 n = perp_left(A.b - A.a);
            const double da = max(1e-7, min(1e-4, fabs(B.sweep) * 1e-4));
            const double ta = atan2(p.y - B.center.y, p.x - B.center.x);
            const Vec2 q1 = B.center + Vec2{cos(ta - da), sin(ta - da)} * B.radius;
            const Vec2 q2 = B.center + Vec2{cos(ta + da), sin(ta + da)} * B.radius;
            const double f1 = dot2(n, q1 - A.a);
            const double f2 = dot2(n, q2 - A.a);
            if (f1 * f2 < 0.0)
                return true;
        } else if (A.is_arc() && B.is_line()) {
            return proper_crossing(B, A, tol);
        }
        (void)p;
    }
    return false;
}

inline bool profiles_overlap(const Profile& A, const Profile& B, double tol = 1e-8) {
    if (!A.bounds().overlaps(B.bounds(), tol))
        return false;
    for (const auto& a : A.outer.edges) {
        for (const auto& b : B.outer.edges)
            if (proper_crossing(a, b, tol))
                return true;
        for (const auto& h : B.holes)
            for (const auto& b : h.edges)
                if (proper_crossing(a, b, tol))
                    return true;
    }
    for (const auto& h : A.holes)
        for (const auto& a : h.edges) {
            for (const auto& b : B.outer.edges)
                if (proper_crossing(a, b, tol))
                    return true;
            for (const auto& hb : B.holes)
                for (const auto& b : hb.edges)
                    if (proper_crossing(a, b, tol))
                        return true;
        }
    if (auto q = profile_interior_point(A, tol))
        if (point_in_profile(B, *q, tol) > 0)
            return true;
    if (auto q = profile_interior_point(B, tol))
        if (point_in_profile(A, *q, tol) > 0)
            return true;
    // Handle partial overlaps whose boundary intersections are only at
    // vertices or where both interior witnesses happen to lie on the other
    // profile's boundary. A positive vertical interval overlap at any interior
    // x proves positive-area intersection.
    const Box2 ab = A.bounds(), bb = B.bounds();
    const double xlo = max(ab.lo.x, bb.lo.x), xhi = min(ab.hi.x, bb.hi.x);
    if (xhi > xlo + tol) {
        vector<double> xs{0.5 * (xlo + xhi), xlo + 0.25 * (xhi - xlo), xlo + 0.75 * (xhi - xlo)};
        for (Vec2 p : profile_boundary_intersections(A, B, tol))
            if (p.x > xlo + tol && p.x < xhi - tol)
                xs.push_back(p.x);
        for (double x : xs) {
            auto ia = profile_vertical_intervals(A, x, tol);
            auto ib = profile_vertical_intervals(B, x, tol);
            for (const auto& u : ia)
                for (const auto& v : ib)
                    if (min(u.hi, v.hi) > max(u.lo, v.lo) + tol)
                        return true;
        }
    }
    return false;
}

inline double overlap_length_at(const Profile& A, const Profile& B, double x, double tol = 1e-8) {
    auto a = profile_vertical_intervals(A, x, tol);
    auto b = profile_vertical_intervals(B, x, tol);
    double length = 0.0;
    for (const auto& x : a)
        for (const auto& z : b) {
            const double lo = max(x.lo, z.lo);
            const double hi = min(x.hi, z.hi);
            if (hi > lo)
                length += hi - lo;
        }
    return length;
}

inline double edge_y_at(const Edge& e, double x, double sample_y) {
    if (e.is_line()) {
        if (fabs(e.b.x - e.a.x) <= 1e-15)
            return 0.5 * (e.a.y + e.b.y);
        return e.a.y + (x - e.a.x) * (e.b.y - e.a.y) / (e.b.x - e.a.x);
    }
    const double u = x - e.center.x;
    const double r2 = max(0.0, e.radius * e.radius - u * u);
    const double sign = sample_y >= e.center.y ? 1.0 : -1.0;
    return e.center.y + sign * sqrt(r2);
}

inline double edge_y_integral(const Edge& e, double x1, double x2, double sample_y) {
    if (e.is_line()) {
        if (fabs(e.b.x - e.a.x) <= 1e-15)
            return 0.5 * (e.a.y + e.b.y) * (x2 - x1);
        const double slope = (e.b.y - e.a.y) / (e.b.x - e.a.x);
        const double y1 = e.a.y + slope * (x1 - e.a.x);
        return 0.5 * (y1 + y1 + slope * (x2 - x1)) * (x2 - x1);
    }
    const double sign = sample_y >= e.center.y ? 1.0 : -1.0;
    auto primitive = [&](double x) {
        const double u = clamp(x - e.center.x, -e.radius, e.radius);
        const double root = sqrt(max(0.0, e.radius * e.radius - u * u));
        const double circle_part =
            0.5 * (u * root + e.radius * e.radius * asin(clamp(u / e.radius, -1.0, 1.0)));
        return e.center.y * u + sign * circle_part;
    };
    return primitive(x2) - primitive(x1);
}

inline void add_profile_x_criticals(const Profile& p, vector<double>& xs) {
    auto add_ring = [&](const Ring& ring) {
        for (const auto& e : ring.edges) {
            xs.push_back(e.a.x);
            xs.push_back(e.b.x);
            if (e.is_arc()) {
                for (double angle : {0.0, cg_pi}) {
                    if (!cg_angle_on_arc(angle, e.start_angle, e.sweep))
                        continue;
                    xs.push_back(e.center.x + e.radius * cos(angle));
                }
            }
        }
    };
    add_ring(p.outer);
    for (const auto& h : p.holes)
        add_ring(h);
}

inline double shared_area(const Profile& A, const Profile& B, double tol = 1e-8) {
    const Box2 ba = A.bounds(), bb = B.bounds();
    if (!ba.overlaps(bb, tol))
        return 0.0;
    vector<double> xs{max(ba.lo.x, bb.lo.x), min(ba.hi.x, bb.hi.x)};
    add_profile_x_criticals(A, xs);
    add_profile_x_criticals(B, xs);
    for (Vec2 p : profile_boundary_intersections(A, B, tol))
        xs.push_back(p.x);
    sort(xs.begin(), xs.end());
    vector<double> ux;
    for (double x : xs)
        if (x >= xs.front() - tol && x <= xs.back() + tol && (ux.empty() || fabs(x - ux.back()) > 1e-8))
            ux.push_back(x);
    double area = 0.0;
    for (size_t i = 1; i < ux.size(); ++i) {
        const double lo = ux[i - 1], hi = ux[i];
        if (hi - lo <= 1e-10)
            continue;
        const double mid = 0.5 * (lo + hi);
        auto a = profile_vertical_intervals(A, mid, tol);
        auto b = profile_vertical_intervals(B, mid, tol);
        for (const auto& ia : a)
            for (const auto& ib : b) {
                const double low = max(ia.lo, ib.lo);
                const double high = min(ia.hi, ib.hi);
                if (high <= low + tol)
                    continue;
                const Edge* top = ia.upper;
                double top_sample = ia.hi;
                if (!top || ib.hi < ia.hi) {
                    top = ib.upper;
                    top_sample = ib.hi;
                }
                const Edge* bottom = ia.lower;
                double bottom_sample = ia.lo;
                if (!bottom || ib.lo > ia.lo) {
                    bottom = ib.lower;
                    bottom_sample = ib.lo;
                }
                if (!top || !bottom)
                    continue;
                area += edge_y_integral(*top, lo, hi, top_sample) -
                        edge_y_integral(*bottom, lo, hi, bottom_sample);
            }
    }
    return max(0.0, area);
}

inline double shared_area_translated(const Profile& A, const Profile& B, Vec2 shift, double tol = 1e-8) {
    return shared_area(translate_profile(A, shift), B, tol);
}

// ---------------------------------------------------------------------------
// Translation-configuration-space events and intervals
// ---------------------------------------------------------------------------
struct Interval {
    double lo = 0.0, hi = 0.0;
};

inline vector<Interval> merge_intervals(vector<Interval> in, double tol = 1e-8) {
    sort(in.begin(), in.end(),
         [](const Interval& a, const Interval& b) { return a.lo < b.lo || (a.lo == b.lo && a.hi < b.hi); });
    vector<Interval> out;
    for (const auto& r : in) {
        if (r.hi <= r.lo + tol)
            continue;
        if (out.empty() || r.lo > out.back().hi + tol)
            out.push_back(r);
        else
            out.back().hi = max(out.back().hi, r.hi);
    }
    return out;
}

inline void add_quadratic_roots(double A, double B, double C, double lo, double hi, vector<double>& out,
                                double tol = 1e-9) {
    if (fabs(A) <= tol) {
        if (fabs(B) > tol) {
            const double t = -C / B;
            if (t >= lo - tol && t <= hi + tol)
                out.push_back(clamp(t, lo, hi));
        }
        return;
    }
    double disc = B * B - 4.0 * A * C;
    if (disc < -tol)
        return;
    disc = max(0.0, disc);
    const double s = sqrt(disc);
    for (double t : {(-B - s) / (2.0 * A), (-B + s) / (2.0 * A)})
        if (t >= lo - tol && t <= hi + tol)
            out.push_back(clamp(t, lo, hi));
}

inline vector<double> translation_events(const Profile& moving, const Profile& fixed, Vec2 dir, Vec2 offset,
                                         double lo, double hi) {
    vector<double> events{lo, hi};
    const double d2 = dot2(dir, dir);
    if (d2 <= 1e-20)
        return events;
    auto moving_vertices = [&](auto fn) {
        for (const auto& e : moving.outer.edges) {
            fn(e.a);
            fn(e.b);
        }
        for (const auto& h : moving.holes)
            for (const auto& e : h.edges) {
                fn(e.a);
                fn(e.b);
            }
    };
    auto fixed_vertices = [&](auto fn) {
        for (const auto& e : fixed.outer.edges) {
            fn(e.a);
            fn(e.b);
        }
        for (const auto& h : fixed.holes)
            for (const auto& e : h.edges) {
                fn(e.a);
                fn(e.b);
            }
    };

    auto point_vs_line = [&](Vec2 point, const Edge& line) {
        const Vec2 n = perp_left(line.b - line.a);
        const double den = dot2(n, dir);
        if (fabs(den) <= 1e-12)
            return;
        const double t = -(dot2(n, point + offset - line.a)) / den;
        if (t >= lo - 1e-9 && t <= hi + 1e-9)
            events.push_back(clamp(t, lo, hi));
    };
    auto point_vs_arc = [&](Vec2 point, const Edge& arc) {
        // |point + offset + t*dir - center|^2 = r^2
        const Vec2 f = point + offset - arc.center;
        add_quadratic_roots(d2, 2.0 * dot2(f, dir), dot2(f, f) - arc.radius * arc.radius, lo, hi, events);
    };
    auto point_vs_edge = [&](Vec2 point, const Edge& edge) {
        if (edge.is_line())
            point_vs_line(point, edge);
        else
            point_vs_arc(point, edge);
    };

    auto for_edges = [&](const Profile& profile, auto fn) {
        for (const auto& e : profile.outer.edges)
            fn(e);
        for (const auto& h : profile.holes)
            for (const auto& e : h.edges)
                fn(e);
    };

    // Moving vertices against fixed boundaries.
    moving_vertices([&](Vec2 p) { for_edges(fixed, [&](const Edge& e) { point_vs_edge(p, e); }); });
    // Fixed vertices against moving boundaries.
    fixed_vertices([&](Vec2 p) {
        for_edges(moving, [&](const Edge& e) {
            // point p relative to moving edge: p - offset - t*dir
            if (e.is_line()) {
                const Vec2 n = perp_left(e.b - e.a);
                const double den = -dot2(n, dir);
                if (fabs(den) <= 1e-12)
                    return;
                const double t = -dot2(n, p - offset - e.a) / den;
                if (t >= lo - 1e-9 && t <= hi + 1e-9)
                    events.push_back(clamp(t, lo, hi));
            } else {
                const Vec2 f = p - offset - e.center;
                add_quadratic_roots(d2, -2.0 * dot2(f, dir), dot2(f, f) - e.radius * e.radius, lo, hi,
                                    events);
            }
        });
    });

    // Tangency events between smooth curve pairs.
    for_edges(moving, [&](const Edge& a) {
        for_edges(fixed, [&](const Edge& b) {
            if (a.is_line() && b.is_arc()) {
                const Vec2 n = perp_left(a.b - a.a);
                const double den = dot2(n, dir);
                if (fabs(den) <= 1e-12)
                    return;
                for (double sign : {1.0, -1.0}) {
                    const double rhs = sign * b.radius - dot2(n, b.center - a.a - offset);
                    const double t = rhs / den;
                    if (t >= lo - 1e-9 && t <= hi + 1e-9)
                        events.push_back(clamp(t, lo, hi));
                }
            } else if (a.is_arc() && b.is_line()) {
                const Vec2 n = perp_left(b.b - b.a);
                const double den = dot2(n, dir);
                if (fabs(den) <= 1e-12)
                    return;
                for (double sign : {1.0, -1.0}) {
                    const double rhs = sign * a.radius - dot2(n, b.a - a.center - offset);
                    const double t = rhs / den;
                    if (t >= lo - 1e-9 && t <= hi + 1e-9)
                        events.push_back(clamp(t, lo, hi));
                }
            } else if (a.is_arc() && b.is_arc()) {
                const Vec2 f = a.center + offset - b.center;
                const double c = dot2(f, f);
                for (double rr : {a.radius + b.radius, fabs(a.radius - b.radius)}) {
                    add_quadratic_roots(d2, 2.0 * dot2(f, dir), c - rr * rr, lo, hi, events);
                }
            }
        });
    });
    sort(events.begin(), events.end());
    vector<double> out;
    for (double t : events)
        if (out.empty() || fabs(t - out.back()) > 1e-7)
            out.push_back(t);
    if (out.empty() || out.front() > lo)
        out.insert(out.begin(), lo);
    if (out.back() < hi)
        out.push_back(hi);
    return out;
}

inline vector<Interval> collision_intervals_along(const Profile& moving, const Profile& fixed, Vec2 dir,
                                                  Vec2 offset, double lo, double hi) {
    if (hi <= lo)
        return {};
    auto events = translation_events(moving, fixed, dir, offset, lo, hi);
    vector<Interval> blocked;
    for (size_t i = 1; i < events.size(); ++i) {
        const double a = events[i - 1], b = events[i];
        if (b - a <= 1e-8)
            continue;
        const double mid = 0.5 * (a + b);
        const Profile moved = translate_profile(moving, offset + dir * mid);
        if (profiles_overlap(moved, fixed, 1e-7))
            blocked.push_back({a, b});
    }
    return merge_intervals(move(blocked), 1e-8);
}

inline vector<Interval> supported_intervals_along(const Profile& moving, const Profile& fixed, Vec2 dir,
                                                  Vec2 offset, double lo, double hi, double minimum_area) {
    if (hi <= lo)
        return {};
    auto events = translation_events(moving, fixed, dir, offset, lo, hi);
    vector<Interval> supported;
    const int samples_per_slab = 12;
    for (size_t i = 1; i < events.size(); ++i) {
        const double a = events[i - 1], b = events[i];
        if (b - a <= 1e-8)
            continue;
        vector<double> ts;
        for (int k = 0; k <= samples_per_slab; ++k)
            ts.push_back(a + (b - a) * (double)k / samples_per_slab);
        auto area_at = [&](double t) {
            const Profile moved = translate_profile(moving, offset + dir * t);
            return shared_area(moved, fixed, 1e-7);
        };
        vector<double> vals;
        for (double t : ts)
            vals.push_back(area_at(t));
        auto find_crossing = [&](double x0, double x1, double f0) {
            // f0 is below threshold; return first t where area reaches it.
            for (int it = 0; it < 36; ++it) {
                const double m = 0.5 * (x0 + x1);
                const double fm = area_at(m);
                if (fm >= minimum_area)
                    x1 = m;
                else
                    x0 = m;
                (void)f0;
            }
            return x1;
        };
        auto find_fall = [&](double x0, double x1) {
            for (int it = 0; it < 36; ++it) {
                const double m = 0.5 * (x0 + x1);
                const double fm = area_at(m);
                if (fm >= minimum_area)
                    x0 = m;
                else
                    x1 = m;
            }
            return x0;
        };
        bool active = vals.front() >= minimum_area;
        double active_start = active ? a : 0.0;
        for (int k = 1; k <= samples_per_slab; ++k) {
            const bool now = vals[k] >= minimum_area;
            if (!active && now) {
                const double t = find_crossing(ts[k - 1], ts[k], vals[k - 1]);
                active = true;
                active_start = t;
            } else if (active && !now) {
                const double t = find_fall(ts[k - 1], ts[k]);
                supported.push_back({active_start, t});
                active = false;
            }
        }
        if (active)
            supported.push_back({active_start, b});
    }
    return merge_intervals(move(supported), 1e-8);
}

} // namespace curve_geom
