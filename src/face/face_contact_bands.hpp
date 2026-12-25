#pragma once

// Included inside namespace face_tiling.
namespace contact_bands {

// Approximate contiguous outline segments for locating faces. Track the
// maximum residual so the approximation consumes part of the contact budget.
static inline vector<SideFace> fitted_faces(const Poly& shape, double tolerance) {
    // With an authoritative curve profile, never fit new chords across the
    // derived point ring. Straight curve edges are exact; circular arcs are
    // handled by typed arc/circle contacts rather than tangent SideFaces.
    if (shape.curve)
        return build_side_faces(shape);
    if (shape.outer.size() <= 8 || tolerance <= geometric_epsilon)
        return build_side_faces(shape);
    vector<SideFace> faces;
    auto add_ring = [&](const vector<Vec2>& ring) {
        const size_t n = ring.size();
        if (n < 3)
            return;
        auto less = [](Vec2 a, Vec2 b) {
            return tie(a.x, a.y) < tie(b.x, b.y);
        };
        auto [lo, hi] = minmax_element(ring.begin(), ring.end(), less);
        const size_t first = lo - ring.begin(), opposite = hi - ring.begin();
        if (first == opposite)
            return;
        auto at = [&](size_t i) {
            return ring[i % n];
        };
        vector<pair<size_t, size_t>> work{{first, opposite < first ? opposite + n : opposite},
                                          {opposite, first < opposite ? first + n : first}};
        while (!work.empty()) {
            auto [left, right] = work.back();
            work.pop_back();
            const Vec2 a = at(left), b = at(right), delta = b - a;
            const double length = len2(delta);
            if (length <= geometric_epsilon)
                continue;
            const Vec2 tangent = delta / length, normal = perp_right(tangent);
            size_t split = left;
            double error = 0;
            for (size_t i = left + 1; i < right; ++i) {
                const Vec2 relative = at(i) - a;
                const double progress = dot2(relative, tangent);
                const double distance = len2(relative - tangent * clamp(progress, 0.0, length));
                if (distance > error) {
                    error = distance;
                    split = i;
                }
            }
            if (error > tolerance) {
                work.emplace_back(split, right);
                work.emplace_back(left, split);
            } else {
                faces.push_back({normal, a, b, dot2(normal, a), error});
            }
        }
    };
    add_ring(shape.outer);
    for (const auto& ring : shape.holes)
        add_ring(ring);
    return faces;
}

static inline bool directions_match(const SideFace& moving, const SideFace& target) {
    // The endpoint gaps provide the final angular constraint.
    return dot2(moving.normal, target.normal) < 0 && abs(cross2(moving.normal, target.normal)) <= .12;
}

static inline optional<pair<double, double>> offset_band(const SideFace& moving, const SideFace& target,
                                                         double tolerance) {
    const double a = dot2(target.normal, moving.a) - target.offset;
    const double b = dot2(target.normal, moving.b) - target.offset;
    const double lower = -min(a, b);
    const double upper = tolerance - moving.fit_error - target.fit_error - max(a, b);
    if (upper + geometric_epsilon < lower)
        return nullopt;
    return pair{lower, max(lower, upper)};
}

static inline optional<Vec2> nominal_origin(const SideFace& moving_a, const SideFace& target_a,
                                            const SideFace& moving_b, const SideFace& target_b) {
    const Vec2 a = target_a.normal, b = target_b.normal;
    const double determinant = cross2(a, b);
    if (abs(determinant) < 1e-6)
        return nullopt;
    // Touch the nominal plane at the nearest endpoint, leaving both
    // endpoints on its permitted side. Tolerance is a validation step.
    const double x = target_a.offset - min(dot2(a, moving_a.a), dot2(a, moving_a.b));
    const double y = target_b.offset - min(dot2(b, moving_b.a), dot2(b, moving_b.b));
    return Vec2{(x * b.y - a.y * y) / determinant, (a.x * y - x * b.x) / determinant};
}

static inline vector<Vec2> translation_domain(pair<double, double> a, pair<double, double> b, Vec2 u, Vec2 v,
                                              Vec2 lo, Vec2 hi) {
    const double determinant = cross2(u, v);
    auto solve = [&](double x, double y) {
        return Vec2{(x * v.y - u.y * y) / determinant, (u.x * y - x * v.x) / determinant};
    };
    vector<Vec2> domain{solve(a.first, b.first), solve(a.second, b.first), solve(a.second, b.second),
                        solve(a.first, b.second)};
    auto cut = [&](Vec2 normal, double bound) {
        if (domain.empty())
            return;
        vector<Vec2> clipped;
        Vec2 previous = domain.back();
        double prior = dot2(previous, normal) - bound;
        for (const Vec2 point : domain) {
            const double current = dot2(point, normal) - bound;
            if ((current >= 0) != (prior >= 0))
                clipped.push_back(previous + (point - previous) * (prior / (prior - current)));
            if (current >= 0)
                clipped.push_back(point);
            previous = point;
            prior = current;
        }
        domain = move(clipped);
    };
    cut({1, 0}, lo.x);
    cut({-1, 0}, -hi.x);
    cut({0, 1}, lo.y);
    cut({0, -1}, -hi.y);
    stable_sort(domain.begin(), domain.end(),
                [&](Vec2 lhs, Vec2 rhs) { return dot2(lhs, u + v) < dot2(rhs, u + v); });
    return domain;
}

} // namespace contact_bands
