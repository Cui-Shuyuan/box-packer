#pragma once

// Included inside face_tiling. The benchmark fits horizontal material
// intervals; each interval has two independently certified boundaries.
namespace polynomial_fit {

static constexpr double boundary_guard = 1e-7;

struct Curve {
    array<double, 6> coefficients{};
    double error = 0;
    uint32_t degree = 0, padding = 0;

    double at(double u) const {
        double value = coefficients[degree];
        for (unsigned i = degree; i > 0; --i)
            value = value * u + coefficients[i - 1];
        return value;
    }
};

struct Band {
    double lo, hi, inv_height;
    vector<pair<Curve, Curve>> intervals;
};

struct Section {
    double lo, hi;
    vector<sweep::Span> spans;
};

struct Profile {
    vector<Band> bands;
    size_t original_sections = 0;
};

static pair<double, double> endpoints(const Section& section, size_t index, bool right) {
    const auto& span = section.spans[index];
    return right ? pair{span.right0, span.right1} : pair{span.left0, span.left1};
}

static double choose(unsigned n, unsigned k) {
    constexpr array<array<unsigned, 11>, 11> table{{{1},
                                                    {1, 1},
                                                    {1, 2, 1},
                                                    {1, 3, 3, 1},
                                                    {1, 4, 6, 4, 1},
                                                    {1, 5, 10, 10, 5, 1},
                                                    {1, 6, 15, 20, 15, 6, 1},
                                                    {1, 7, 21, 35, 35, 21, 7, 1},
                                                    {1, 8, 28, 56, 70, 56, 28, 8, 1},
                                                    {1, 9, 36, 84, 126, 126, 84, 36, 9, 1},
                                                    {1, 10, 45, 120, 210, 252, 210, 120, 45, 10, 1}}};
    return table[n][k];
}

static double bernstein_bound(array<double, 6> controls, unsigned degree, double target, unsigned depth = 0) {
    double bound = 0;
    for (unsigned i = 0; i <= degree; ++i)
        bound = max(bound, abs(controls[i]));
    if (bound <= target || depth == 3 || abs(controls[0]) > target || abs(controls[degree]) > target)
        return bound;
    array<double, 6> left{}, right{};
    left[0] = controls[0];
    right[degree] = controls[degree];
    for (unsigned level = 1; level <= degree; ++level) {
        for (unsigned i = 0; i <= degree - level; ++i)
            controls[i] = (controls[i] + controls[i + 1]) * .5;
        left[level] = controls[0];
        right[degree - level] = controls[degree - level];
    }
    return max(bernstein_bound(left, degree, target, depth + 1),
               bernstein_bound(right, degree, target, depth + 1));
}

static optional<Curve> fit_curve(const vector<Section>& source, size_t from, size_t to, size_t index,
                                 bool right, double tolerance, unsigned maximum_degree) {
    const double ymin = source[from].lo, inv_height = 1 / (source[to - 1].hi - ymin);
    const double first = endpoints(source[from], index, right).first;
    const double last = endpoints(source[to - 1], index, right).second;
    const double delta = last - first;
    auto residual = [&](const Curve& curve) {
        double worst = 0;
        for (size_t i = from; i < to; ++i) {
            const auto [x0, x1] = endpoints(source[i], index, right);
            const double lo = (source[i].lo - ymin) * inv_height, hi = (source[i].hi - ymin) * inv_height;
            if (curve.degree <= 1) {
                worst = max({worst, abs(curve.at(lo) - x0), abs(curve.at(hi) - x1)});
                continue;
            }
            // Restrict the polynomial to this source edge, then subtract the
            // edge's linear boundary. Bernstein controls bound the residual
            // on the entire interval, including points between observations.
            const double width = hi - lo;
            array<double, 6> shifted{};
            shifted[0] = curve.coefficients[curve.degree];
            for (unsigned step = 1; step <= curve.degree; ++step) {
                for (unsigned j = step; j > 0; --j)
                    shifted[j] = shifted[j] * lo + shifted[j - 1] * width;
                shifted[0] = shifted[0] * lo + curve.coefficients[curve.degree - step];
            }
            shifted[0] -= x0;
            shifted[1] -= x1 - x0;
            array<double, 6> controls{};
            for (unsigned k = 0; k <= curve.degree; ++k)
                for (unsigned j = 0; j <= k; ++j)
                    controls[k] += shifted[j] * choose(k, j) / choose(curve.degree, j);
            worst = max(worst, bernstein_bound(controls, curve.degree, tolerance - boundary_guard));
        }
        return worst + boundary_guard;
    };

    Curve line;
    line.coefficients[0] = first;
    line.coefficients[1] = delta;
    line.degree = delta == 0 ? 0 : 1;
    line.error = residual(line);
    if (line.error <= tolerance)
        return line;

    constexpr array<double, 3> nodes{.2386191860831969, .6612093864662645, .9324695142031520};
    constexpr array<double, 3> weights{.4679139345726910, .3607615730481386, .1713244923791704};
    for (unsigned degree = 2; degree <= maximum_degree; ++degree) {
        // Adjust only the interior Bernstein control points, keeping the two
        // endpoints fixed. The Gram matrix is the integral of basis products.
        const unsigned unknowns = degree - 1;
        array<array<double, 5>, 4> system{};
        for (unsigned r = 1; r < degree; ++r)
            for (unsigned c = 1; c < degree; ++c)
                system[r - 1][c - 1] =
                    choose(degree, r) * choose(degree, c) / ((2 * degree + 1) * choose(2 * degree, r + c));
        for (size_t i = from; i < to; ++i) {
            const auto [x0, x1] = endpoints(source[i], index, right);
            const double lo = (source[i].lo - ymin) * inv_height, hi = (source[i].hi - ymin) * inv_height;
            for (size_t node = 0; node < nodes.size(); ++node)
                for (double sign : {-1., 1.}) {
                    const double t = (1 + sign * nodes[node]) * .5;
                    const double u = clamp(lerp(lo, hi, t), 0., 1.);
                    const double weighted = (lerp(x0, x1, t) - line.at(u)) * weights[node] * ((hi - lo) * .5);
                    array<double, 6> p{1}, q{1};
                    for (unsigned j = 1; j <= degree; ++j) {
                        p[j] = p[j - 1] * u;
                        q[j] = q[j - 1] * (1 - u);
                    }
                    for (unsigned r = 1; r < degree; ++r)
                        system[r - 1][unknowns] += weighted * choose(degree, r) * p[r] * q[degree - r];
                }
        }
        for (unsigned r = 0; r < unknowns; ++r) {
            const double pivot = system[r][r];
            for (unsigned c = r; c <= unknowns; ++c)
                system[r][c] /= pivot;
            for (unsigned i = 0; i < unknowns; ++i) {
                if (i == r)
                    continue;
                const double factor = system[i][r];
                for (unsigned c = r; c <= unknowns; ++c)
                    system[i][c] -= factor * system[r][c];
            }
        }
        Curve fit = line;
        fit.degree = degree;
        for (unsigned i = 1; i < degree; ++i)
            for (unsigned j = i; j <= degree; ++j) {
                const double term = system[i - 1][unknowns] * choose(degree, i) * choose(degree - i, j - i);
                fit.coefficients[j] += (j - i) % 2 ? -term : term;
            }
        fit.error = residual(fit);
        if (fit.error <= tolerance)
            return fit;
    }
    return nullopt;
}

static void fit_band(Profile& result, const vector<Section>& source, size_t from, size_t to, double tolerance,
                     unsigned maximum_degree) {
    Band band{source[from].lo, source[to - 1].hi, 1 / (source[to - 1].hi - source[from].lo), {}};
    for (size_t i = 0; i < source[from].spans.size(); ++i) {
        const auto left = fit_curve(source, from, to, i, false, tolerance, maximum_degree);
        const auto right = fit_curve(source, from, to, i, true, tolerance, maximum_degree);
        if (left && right) {
            band.intervals.emplace_back(*left, *right);
            continue;
        }
        if (to - from == 1)
            throw runtime_error("Linear source section exceeded the polynomial fitting tolerance");
        const size_t mid = from + (to - from) / 2;
        fit_band(result, source, from, mid, tolerance, maximum_degree);
        fit_band(result, source, mid, to, tolerance, maximum_degree);
        return;
    }
    result.bands.push_back(move(band));
}

static inline Profile build(const Poly& shape, double tolerance, unsigned maximum_degree) {
    if (!isfinite(tolerance) || tolerance <= boundary_guard || maximum_degree < 1 || maximum_degree > 5)
        throw runtime_error("Invalid polynomial fit tolerance or degree");
    sweep::Sections sections(shape, {1, 0}, {0, 0});
    vector<double> levels;
    sections.add_levels(levels);
    sort(levels.begin(), levels.end());
    levels.erase(unique(levels.begin(), levels.end()), levels.end());
    vector<Section> source;
    for (size_t i = 1; i < levels.size(); ++i) {
        const double lo = levels[i - 1], hi = levels[i];
        if (hi - lo > 1e-10)
            source.push_back({lo, hi, sections.spans(lo, hi)});
    }
    Profile result{{}, source.size()};
    for (size_t from = 0; from < source.size();) {
        size_t to = from + 1;
        while (to < source.size() && source[to - 1].hi == source[to].lo &&
               source[to].spans.size() == source[from].spans.size())
            ++to;
        fit_band(result, source, from, to, tolerance, maximum_degree);
        from = to;
    }
    return result;
}

enum Classification : uint32_t { outside = 0, inside = 1, uncertain = 2 };

static inline Classification classify(const Profile& profile, Vec2 point) {
    const auto& bands = profile.bands;
    if (bands.empty())
        return uncertain;
    if (point.y < bands.front().lo - boundary_guard || point.y > bands.back().hi + boundary_guard)
        return outside;
    auto it = upper_bound(bands.begin(), bands.end(), point.y,
                          [](double y, const Band& band) { return y < band.lo; });
    if (it == bands.begin())
        return uncertain;
    const auto& band = *prev(it);
    if (point.y <= band.lo + boundary_guard || point.y >= band.hi - boundary_guard)
        return uncertain;
    const double u = (point.y - band.lo) * band.inv_height;
    bool near = false;
    for (const auto& [left, right] : band.intervals) {
        const double lo = left.at(u), hi = right.at(u);
        if (point.x > lo + left.error && point.x < hi - right.error)
            return inside;
        near |= point.x >= lo - left.error && point.x <= hi + right.error;
    }
    return near ? uncertain : outside;
}

// Conservative polygon-pair proof using fitted horizontal boundary polynomials.
// Returns separated/overlapping only when the error bounds prove them; otherwise
// the caller must fall back to exact geometry.
enum PairVerdict : uint32_t { pair_separated = 0, pair_overlapping = 1, pair_unresolved = 2 };

static inline void prepare_derivative_bounds(Profile& profile) {
    for (auto& band : profile.bands) {
        for (auto& [left, right] : band.intervals) {
            for (Curve* curve : {&left, &right}) {
                double bound = 0;
                for (unsigned degree = 1; degree <= curve->degree; ++degree)
                    bound += degree * abs(curve->coefficients[degree]);
                curve->padding = bit_cast<uint32_t>(nextafterf(static_cast<float>(bound * band.inv_height),
                                                               numeric_limits<float>::infinity()));
            }
        }
    }
}

static PairVerdict interval_pair(const Curve& a_left, const Curve& a_right, const Curve& b_left,
                                 const Curve& b_right, const Band& a, const Band& b, Vec2 offset, double lo,
                                 double hi) {
    struct Task {
        double lo, hi;
        unsigned depth;
    };
    array<Task, 4> stack{};
    stack[0] = {lo, hi, 0};
    unsigned todo = 1;
    bool uncertain = false;
    const double bound_ab = bit_cast<float>(a_right.padding) + bit_cast<float>(b_left.padding);
    const double bound_ba = bit_cast<float>(b_right.padding) + bit_cast<float>(a_left.padding);
    while (todo) {
        const Task task = stack[--todo];
        const double mid = (task.lo + task.hi) * .5;
        const double radius = (task.hi - task.lo) * .5;
        const double u = (mid - offset.y - a.lo) * a.inv_height;
        const double v = (mid - b.lo) * b.inv_height;
        const double al = a_left.at(u) + offset.x, ar = a_right.at(u) + offset.x;
        const double bl = b_left.at(v), br = b_right.at(v);
        if (ar - bl + a_right.error + b_left.error + bound_ab * radius < -boundary_guard ||
            br - al + b_right.error + a_left.error + bound_ba * radius < -boundary_guard)
            continue;
        const double inner_lo = max(al + a_left.error, bl + b_left.error);
        const double inner_hi = min(ar - a_right.error, br - b_right.error);
        if (inner_hi - inner_lo > boundary_guard)
            return pair_overlapping;
        if (task.depth == 2) {
            uncertain = true;
            continue;
        }
        stack[todo++] = {mid, task.hi, task.depth + 1};
        stack[todo++] = {task.lo, mid, task.depth + 1};
    }
    return uncertain ? pair_unresolved : pair_separated;
}

static inline PairVerdict overlap(const Profile& a, const Profile& b, Vec2 offset = {}) {
    if (a.bands.empty() || b.bands.empty())
        return pair_unresolved;
    size_t ai = 0, bi = 0;
    bool uncertain = false;
    while (ai < a.bands.size() && bi < b.bands.size()) {
        const auto& a_band = a.bands[ai];
        const auto& b_band = b.bands[bi];
        const double lo = max(a_band.lo + offset.y, b_band.lo);
        const double hi = min(a_band.hi + offset.y, b_band.hi);
        if (hi > lo) {
            for (const auto& [a_left, a_right] : a_band.intervals)
                for (const auto& [b_left, b_right] : b_band.intervals) {
                    const auto result =
                        interval_pair(a_left, a_right, b_left, b_right, a_band, b_band, offset, lo, hi);
                    if (result == pair_overlapping)
                        return result;
                    uncertain |= result == pair_unresolved;
                }
        }
        if (a_band.hi + offset.y <= b_band.hi)
            ++ai;
        else
            ++bi;
    }
    return uncertain ? pair_unresolved : pair_separated;
}

} // namespace polynomial_fit
