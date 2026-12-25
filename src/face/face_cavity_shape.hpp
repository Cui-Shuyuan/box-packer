#pragma once

// Included inside namespace face_tiling, after the cavity geometry.
namespace cavity_shape {
struct Dimensions {
    double area = 0;
    double hull_area = 0;
    double minimum_width = 0;
    double diameter_squared = 0;
};

static vector<Vec2> convex_hull(vector<Vec2> points) {
    sort(points.begin(), points.end(), [](Vec2 a, Vec2 b) { return tie(a.x, a.y) < tie(b.x, b.y); });
    points.erase(
        unique(points.begin(), points.end(), [](Vec2 a, Vec2 b) { return a.x == b.x && a.y == b.y; }),
        points.end());
    if (points.size() < 3)
        return points;
    vector<Vec2> hull;
    auto append = [&](Vec2 point, size_t base) {
        while (hull.size() >= base + 2 &&
               cross2(hull.back() - hull[hull.size() - 2], point - hull.back()) <= 0)
            hull.pop_back();
        hull.push_back(point);
    };
    for (Vec2 point : points)
        append(point, 0);
    const size_t base = hull.size() - 1;
    for (size_t i = points.size() - 1; i > 0; --i)
        append(points[i - 1], base);
    hull.pop_back();
    return hull;
}

static inline Dimensions dimensions(const Poly& poly) {
    Dimensions result;
    result.area = poly_area_abs(poly);
    const auto hull = convex_hull(poly.outer);
    if (hull.size() < 3)
        return result;
    result.hull_area = abs(signed_area(hull));
    result.minimum_width = numeric_limits<double>::infinity();
    // The convex hull's minimum caliper width occurs normal to one of its
    // edges. The longest chord has two hull vertices as its endpoints.
    for (size_t i = 0; i < hull.size(); ++i) {
        const Vec2 edge = hull[(i + 1) % hull.size()] - hull[i];
        double support = 0;
        for (Vec2 point : hull) {
            const Vec2 offset = point - hull[i];
            support = max(support, cross2(edge, offset));
            result.diameter_squared = max(result.diameter_squared, dot2(offset, offset));
        }
        result.minimum_width = min(result.minimum_width, support / len2(edge));
    }
    return result;
}

static inline bool can_fit_section(const Dimensions& part, const cavity_filter::Window& bounds,
                                   long double free_area) {
    constexpr double guard = cavity_filter::margin;
    const double x = bounds.hi.x - bounds.lo.x + 2 * guard;
    const double y = bounds.hi.y - bounds.lo.y + 2 * guard;
    return part.minimum_width <= min(x, y) && part.diameter_squared <= x * x + y * y &&
           part.hull_area <= x * y && part.area <= free_area + (x + y) * 2 * guard;
}
}
