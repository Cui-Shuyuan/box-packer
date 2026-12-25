#pragma once

// difficulty.hpp - included inside the face_tiling namespace context.
// Static type-difficulty scoring.
inline constexpr const char* part_difficulty_metric =
    "0.7 * area_ratio * (minimum_width / diameter) + 0.3 * volume_ratio";

struct StaticTypeInfo {
    double score = 0, area_ratio = 0, concavity = 0, slenderness = 0, height_ratio = 0, volume_ratio = 0;
};

inline vector<StaticTypeInfo> score_part_difficulty(const Problem& pb, double floor_area) {
    auto convex_hull = [](vector<Vec2> points) {
        sort(points.begin(), points.end(), [](Vec2 a, Vec2 b) {
            if (a.x != b.x)
                return a.x < b.x;
            return a.y < b.y;
        });
        vector<Vec2> unique_points;
        for (Vec2 p : points)
            if (unique_points.empty() || dist2(unique_points.back(), p) > 1e-9)
                unique_points.push_back(p);
        if (unique_points.size() <= 1)
            return unique_points;
        vector<Vec2> lower;
        for (Vec2 p : unique_points) {
            while (lower.size() >= 2 &&
                   cross2(lower.back() - lower[lower.size() - 2], p - lower.back()) <= 1e-12)
                lower.pop_back();
            lower.push_back(p);
        }
        vector<Vec2> upper;
        for (auto it = unique_points.rbegin(); it != unique_points.rend(); ++it) {
            Vec2 p = *it;
            while (upper.size() >= 2 &&
                   cross2(upper.back() - upper[upper.size() - 2], p - upper.back()) <= 1e-12)
                upper.pop_back();
            upper.push_back(p);
        }
        lower.pop_back();
        upper.pop_back();
        lower.insert(lower.end(), upper.begin(), upper.end());
        return lower;
    };
    vector<StaticTypeInfo> static_info;
    for (size_t t = 0; t < pb.parts.size(); ++t) {
        const auto& shape = pb.parts[t].versions.front().shape;
        const Poly& base = shape.base_poly;
        const double area = poly_area_abs(base);
        vector<Vec2> hull = convex_hull(base.outer);
        const double hull_area = hull.size() >= 3 ? fabs(signed_area(hull)) : area;
        const double concavity = hull_area > 1e-9 ? max(0.0, 1.0 - area / hull_area) : 0.0;
        double min_width = numeric_limits<double>::infinity();
        for (size_t i = 0; i < hull.size(); ++i) {
            Vec2 a = hull[i], b = hull[(i + 1) % hull.size()];
            Vec2 edge = b - a;
            double elen = len2(edge);
            if (elen <= 1e-9)
                continue;
            Vec2 normal = perp_left(edge) / elen;
            double lo = numeric_limits<double>::infinity(), hi = -lo;
            for (Vec2 q : hull) {
                double v = dot2(normal, q);
                lo = min(lo, v);
                hi = max(hi, v);
            }
            min_width = min(min_width, hi - lo);
        }
        double diameter = 0;
        for (size_t i = 0; i < hull.size(); ++i)
            for (size_t j = i + 1; j < hull.size(); ++j)
                diameter = max(diameter, dist2(hull[i], hull[j]));
        const double slenderness = diameter > 1e-9 ? max(0.0, 1.0 - min_width / diameter) : 0.0;
        const double area_ratio = area / (max(1e-12, floor_area));
        const double height_ratio = shape.height / max(1e-12, pb.zmax);
        StaticTypeInfo info;
        info.area_ratio = area_ratio;
        info.concavity = concavity;
        info.slenderness = slenderness;
        info.height_ratio = height_ratio;
        info.volume_ratio = area_ratio * height_ratio;
        info.score = .7 * area_ratio * (1. - slenderness) + .3 * info.volume_ratio;
        static_info.push_back(info);
    }
    return static_info;
}

inline bool more_difficult(const vector<StaticTypeInfo>& info, const Problem& pb, size_t a, size_t b) {
    const auto& A = info[a];
    const auto& B = info[b];
    if (abs(A.score - B.score) > 1e-12)
        return A.score > B.score;
    if (abs(A.area_ratio - B.area_ratio) > 1e-12)
        return A.area_ratio > B.area_ratio;
    return pb.parts[a].id < pb.parts[b].id;
}
