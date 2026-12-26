// Shared polygon model and curve-backed footprint transforms.
#pragma once

#include "core/geometry_types.hpp"
#include "curve_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

// Tolerance used when tessellating an authoritative curve profile into the
// derived point-ring cache. Exact collision/support logic still uses the curve.
inline double g_curve_mesh_tolerance_mm = 0.05;

struct Poly {
    std::vector<Vec2> outer;
    std::vector<std::vector<Vec2>> holes;
    // Authoritative line/arc boundary.  outer/holes are a derived, error-bounded
    // point cache used by broad-phase and legacy acceleration code only.
    std::shared_ptr<const curve_geom::Profile> curve{};
    // Lazily built line-only profile for legacy Poly literals that predate the
    // curve field. Stored on the object to avoid temporaries aliasing each
    // other in expressions with multiple effective_curve() arguments.
    mutable std::shared_ptr<const curve_geom::Profile> fallback_curve{};
    bool empty() const {
        return outer.size() < 3;
    }
};

inline curve_geom::Profile line_profile_from_poly(const Poly& p) {
    return curve_geom::profile_from_point_rings(p.outer, p.holes);
}

inline const curve_geom::Profile& effective_curve(const Poly& p) {
    if (p.curve)
        return *p.curve;
    if (!p.fallback_curve)
        p.fallback_curve = std::make_shared<const curve_geom::Profile>(line_profile_from_poly(p));
    return *p.fallback_curve;
}

inline void canonicalize_derived_ring(std::vector<Vec2>& ring, bool want_ccw) {
    if (ring.size() < 3)
        return;
    double area2 = 0.0;
    for (std::size_t i = 0; i < ring.size(); ++i) {
        const auto& a = ring[i];
        const auto& b = ring[(i + 1) % ring.size()];
        area2 += a.x * b.y - b.x * a.y;
    }
    if ((area2 > 0.0) != want_ccw)
        std::reverse(ring.begin(), ring.end());
    std::size_t best = 0;
    for (std::size_t i = 1; i < ring.size(); ++i)
        if (ring[i].x < ring[best].x - 1e-10 ||
            (std::fabs(ring[i].x - ring[best].x) <= 1e-10 && ring[i].y < ring[best].y))
            best = i;
    std::rotate(ring.begin(), ring.begin() + best, ring.end());
}

inline Poly make_poly_from_curve(const curve_geom::Profile& profile, double tolerance = -1.0) {
    if (tolerance < 0.0)
        tolerance = g_curve_mesh_tolerance_mm;
    Poly p;
    p.curve = std::make_shared<const curve_geom::Profile>(profile);
    p.outer = profile.outer.tessellate(tolerance);
    canonicalize_derived_ring(p.outer, true);
    for (const auto& hole : profile.holes) {
        auto ring = hole.tessellate(tolerance);
        canonicalize_derived_ring(ring, false);
        p.holes.push_back(std::move(ring));
    }
    std::sort(p.holes.begin(), p.holes.end(), [](const std::vector<Vec2>& a, const std::vector<Vec2>& b) {
        if (a.empty() || b.empty())
            return a.size() > b.size();
        if (std::fabs(a[0].x - b[0].x) > 1e-10)
            return a[0].x < b[0].x;
        return a[0].y < b[0].y;
    });
    return p;
}

inline Poly transform_poly(const Poly& in, Vec2 x_axis, Vec2 y_axis, Vec2 origin) {
    if (in.curve)
        return make_poly_from_curve(curve_geom::transform_profile(*in.curve, x_axis, y_axis, origin),
                                    g_curve_mesh_tolerance_mm);
    Poly out;
    auto turn = [&](Vec2 q) {
        return origin + x_axis * q.x + y_axis * q.y;
    };
    out.outer.reserve(in.outer.size());
    for (Vec2 q : in.outer)
        out.outer.push_back(turn(q));
    for (const auto& h : in.holes) {
        std::vector<Vec2> hh;
        hh.reserve(h.size());
        for (Vec2 q : h)
            hh.push_back(turn(q));
        out.holes.push_back(std::move(hh));
    }
    return out;
}

inline Poly translate_poly(const Poly& in, Vec2 shift) {
    return transform_poly(in, {1, 0}, {0, 1}, shift);
}

inline Poly rotate_poly(const Poly& in, double c, double s) {
    return transform_poly(in, {c, s}, {-s, c}, {0, 0});
}

inline Poly rotate_poly_about(const Poly& in, Vec2 center, double c, double s) {
    const Vec2 origin{center.x - c * center.x + s * center.y, center.y - s * center.x - c * center.y};
    return transform_poly(in, {c, s}, {-s, c}, origin);
}

inline double signed_area(const std::vector<Vec2>& points) {
    double area = 0.0;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto& next = points[(i + 1) % points.size()];
        area += points[i].x * next.y - next.x * points[i].y;
    }
    return area * 0.5;
}

inline double poly_area_abs(const Poly& poly) {
    if (poly.curve)
        return poly.curve->area();
    double area = std::fabs(signed_area(poly.outer));
    for (const auto& hole : poly.holes)
        area -= std::fabs(signed_area(hole));
    return area;
}
