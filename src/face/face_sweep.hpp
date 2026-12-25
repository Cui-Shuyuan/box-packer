#pragma once

// Included inside namespace face_tiling. The first axis is the translation direction.
namespace sweep {
using Range = pair<double, double>;
struct Edge {
    double low, high, x, slope;
    double at(double y) const {
        return x + (y - low) * slope;
    }
};
struct Span {
    double left0, left1, right0, right1;
};

class Sections {
    vector<Edge> edges;
    vector<const Edge*> active;
    size_t cursor = 0;

public:
    Sections(const Poly& polygon, Vec2 axis, Vec2 offset) {
        const Vec2 normal = perp_left(axis);
        for (auto [a, b] : all_edges(polygon)) {
            a = a + offset;
            b = b + offset;
            double lo = dot2(a, normal), hi = dot2(b, normal);
            if (hi < lo) {
                swap(lo, hi);
                swap(a, b);
            }
            if (hi - lo <= 1e-10)
                continue;
            double x = dot2(a, axis);
            edges.push_back({lo, hi, x, (dot2(b, axis) - x) / (hi - lo)});
        }
        sort(edges.begin(), edges.end(), [](const Edge& a, const Edge& b) { return a.low < b.low; });
    }

    void add_levels(vector<double>& levels) const {
        for (const auto& edge : edges) {
            levels.push_back(edge.low);
            levels.push_back(edge.high);
        }
    }

    void rewind() {
        active.clear();
        cursor = 0;
    }

    vector<Span> spans(double lo, double hi) {
        const double mid = (lo + hi) * .5;
        while (cursor < edges.size() && edges[cursor].low < mid)
            active.push_back(&edges[cursor++]);
        erase_if(active, [&](const Edge* edge) { return edge->high <= mid; });
        sort(active.begin(), active.end(),
             [&](const Edge* a, const Edge* b) { return a->at(mid) < b->at(mid); });
        vector<Span> result;
        for (size_t i = 1; i < active.size(); i += 2) {
            const auto& left = *active[i - 1];
            const auto& right = *active[i];
            result.push_back({left.at(lo), left.at(hi), right.at(lo), right.at(hi)});
        }
        return result;
    }
};

template <class Visit> static bool for_span_pairs(Sections& first, Sections& second, Visit visit) {
    first.rewind();
    second.rewind();
    vector<double> levels;
    first.add_levels(levels);
    second.add_levels(levels);
    sort(levels.begin(), levels.end());
    levels.erase(unique(levels.begin(), levels.end()), levels.end());
    for (size_t i = 1; i < levels.size(); ++i) {
        const double lo = levels[i - 1], hi = levels[i];
        if (hi - lo <= 1e-10)
            continue;
        const auto left = first.spans(lo, hi), right = second.spans(lo, hi);
        for (const auto& u : left)
            for (const auto& v : right)
                if (visit(u, v, hi - lo))
                    return true;
    }
    return false;
}

template <class Visit>
static bool for_span_pairs(const Poly& a, const Poly& b, Vec2 axis, Vec2 offset, Visit visit) {
    Sections first(a, axis, offset), second(b, axis, {0, 0});
    return for_span_pairs(first, second, visit);
}

static Range forbidden(const Span& a, const Span& b) {
    return {min(b.left0 - a.right0, b.left1 - a.right1), max(b.right0 - a.left0, b.right1 - a.left1)};
}

static bool overlap(const Poly& a, const Poly& b) {
    if (a.curve || b.curve)
        return curve_geom::profiles_overlap(effective_curve(a), effective_curve(b), 1e-8);
    if (!bbox_overlap2(a, b, 0))
        return false;
    return for_span_pairs(a, b, {1, 0}, {0, 0}, [](const Span& u, const Span& v, double) {
        const auto [lo, hi] = forbidden(u, v);
        return lo < -geometric_epsilon && hi > geometric_epsilon;
    });
}

// Positive part of a linear function, integrated over a slab of unit height.
static long double positive_integral(long double a, long double b) {
    if (a >= 0 && b >= 0)
        return (a + b) * .5L;
    const long double high = max(a, b);
    return high <= 0 ? 0 : .5L * high * high / abs(a - b);
}

static double shared_area(const Poly& a, const Poly& b) {
    if (a.curve || b.curve)
        return curve_geom::shared_area(effective_curve(a), effective_curve(b), 1e-8);
    if (!bbox_overlap2(a, b, 0))
        return 0;
    long double area = 0;
    for_span_pairs(a, b, {1, 0}, {0, 0}, [&](const Span& u, const Span& v, double height) {
        area += height * (positive_integral(u.right0 - v.left0, u.right1 - v.left1) -
                          positive_integral(u.left0 - v.left0, u.left1 - v.left1) -
                          positive_integral(u.right0 - v.right0, u.right1 - v.right1) +
                          positive_integral(u.left0 - v.right0, u.left1 - v.right1));
        return false;
    });
    return static_cast<double>(max(0.L, area));
}

struct AreaEvent {
    long double position, derivative_delta, quadratic_delta;
};

// Each occupied span pair contributes four integrated positive parts. A difference
// of squared positive parts represents a ramp between its two endpoint offsets.
static void add_ramp(vector<AreaEvent>& events, long double a, long double b, long double weight) {
    if (b < a)
        swap(a, b);
    if (b - a <= 1e-10L) {
        events.push_back({(a + b) * .5L, weight, 0});
    } else {
        const long double coefficient = weight / (2 * (b - a));
        events.push_back({a, 0, coefficient});
        events.push_back({b, 0, -coefficient});
    }
}

static void nonnegative_polynomial(vector<Range>& out, long double origin, long double lo, long double hi,
                                   long double a, long double b, long double c) {
    if (lo > hi)
        return;
    vector<long double> boundaries{lo, hi};
    auto add_root = [&](long double root) {
        if (lo < root && root < hi)
            boundaries.push_back(root);
    };
    if (abs(a) < 1e-19L) {
        if (abs(b) > 1e-19L)
            add_root(-c / b);
    } else {
        const long double discriminant = b * b - 4 * a * c;
        if (discriminant >= 0) {
            const long double term = -.5L * (b + copysign(sqrt(discriminant), b));
            add_root(term / a);
            if (term != 0)
                add_root(c / term);
        }
    }
    sort(boundaries.begin(), boundaries.end());
    auto value = [&](long double x) {
        return (a * x + b) * x + c;
    };
    constexpr long double error = 1e-8L;
    for (size_t i = 0; i < boundaries.size(); ++i) {
        const long double left = boundaries[i];
        if (value(left) >= -error)
            out.emplace_back(origin + left, origin + left);
        if (i + 1 == boundaries.size())
            break;
        const long double right = boundaries[i + 1];
        // Roots divide the polynomial into constant-sign intervals.
        if (value((left + right) * .5L) >= 0)
            out.emplace_back(origin + left, origin + right);
    }
}

static inline vector<Range> covered_support(const Poly& shape, const Poly& stand, Vec2 axis, Vec2 offset,
                                            Range domain, double minimum_area) {
    vector<AreaEvent> events;
    for_span_pairs(shape, stand, axis, offset, [&](const Span& a, const Span& b, double height) {
        add_ramp(events, b.left0 - a.right0, b.left1 - a.right1, height);
        add_ramp(events, b.left0 - a.left0, b.left1 - a.left1, -height);
        add_ramp(events, b.right0 - a.right0, b.right1 - a.right1, -height);
        add_ramp(events, b.right0 - a.left0, b.right1 - a.left1, height);
        return false;
    });
    sort(events.begin(), events.end(),
         [](const AreaEvent& a, const AreaEvent& b) { return a.position < b.position; });
    vector<Range> result;
    long double area = 0, derivative = 0, quadratic = 0;
    size_t i = 0;
    while (i < events.size()) {
        const long double x = events[i].position;
        if (x > domain.second)
            break;
        do {
            derivative += events[i].derivative_delta;
            quadratic += events[i].quadratic_delta;
            ++i;
        } while (i < events.size() && events[i].position == x);
        if (i == events.size())
            break;
        const long double dx = events[i].position - x;
        nonnegative_polynomial(result, x, max(0.L, static_cast<long double>(domain.first) - x),
                               min(dx, static_cast<long double>(domain.second) - x), quadratic, derivative,
                               area - minimum_area);
        area += (quadratic * dx + derivative) * dx;
        derivative += 2 * quadratic * dx;
    }
    return result;
}

static vector<Range> merge(vector<Range> ranges, bool closed) {
    sort(ranges.begin(), ranges.end());
    vector<Range> result;
    for (auto [lo, hi] : ranges) {
        if (hi < lo)
            continue;
        if (!result.empty() && (closed ? lo <= result.back().second : lo < result.back().second))
            result.back().second = max(hi, result.back().second);
        else
            result.emplace_back(lo, hi);
    }
    return result;
}
} // namespace sweep
