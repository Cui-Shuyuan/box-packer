#pragma once

// Included inside namespace face_tiling, after the sweep geometry.
namespace cavity_filter {

// A conservative bounding rectangle for translations of a part.
struct Window {
    Vec2 lo, hi;

    Window intersect(const Window& other) const {
        return {{max(lo.x, other.lo.x), max(lo.y, other.lo.y)},
                {min(hi.x, other.hi.x), min(hi.y, other.hi.y)}};
    }
    bool empty() const {
        return lo.x > hi.x || lo.y > hi.y;
    }
    bool contains(const Window& other) const {
        return lo.x <= other.lo.x && lo.y <= other.lo.y && hi.x >= other.hi.x && hi.y >= other.hi.y;
    }
    Window padded(double amount) const {
        return {lo - Vec2{amount, amount}, hi + Vec2{amount, amount}};
    }
};

// Keep the broad phase away from geometry's much smaller collision epsilon.
static constexpr double margin = 1e-5;

// Sweep the solid part of each height strip into convex trapezoids. Intersect
// their horizontal spans to obtain an inner cover of rectangles. Holes stay
// open. The inner cover can prove collisions but leaves uncertain cases alone.
static vector<Window> inner_rectangles(const Poly& polygon, Window bounds) {
    // Conservative inscribed-rectangle cover from the authoritative curve
    // profile. Each strip intersects horizontal intervals sampled inside the
    // strip; because every sampled interval lies inside the curved region, the
    // resulting rectangle is inside the region even when the sampling is coarse.
    constexpr int strip_count = 8;
    constexpr int samples_per_strip = 5;
    const auto& profile = effective_curve(polygon);
    array<double, strip_count + 1> strips;
    for (int i = 0; i <= strip_count; ++i)
        strips[i] = bounds.lo.y + (bounds.hi.y - bounds.lo.y) * i / strip_count;
    vector<Window> covered;
    for (int strip = 0; strip < strip_count; ++strip) {
        const double y0 = strips[strip], y1 = strips[strip + 1];
        if (y1 - y0 <= 1e-10)
            continue;
        vector<pair<double, double>> common;
        bool first = true;
        for (int k = 0; k < samples_per_strip; ++k) {
            const double t = (k + 0.5) / samples_per_strip;
            const double y = y0 + (y1 - y0) * t;
            auto intervals = curve_geom::profile_horizontal_intervals(profile, y, margin);
            if (first) {
                common = move(intervals);
                first = false;
                continue;
            }
            vector<pair<double, double>> next;
            for (const auto& a : common)
                for (const auto& b : intervals) {
                    const double lo = max(a.first, b.first), hi = min(a.second, b.second);
                    if (lo < hi)
                        next.emplace_back(lo, hi);
                }
            common = move(next);
        }
        for (const auto& interval : common) {
            const double left = interval.first + margin;
            const double right = interval.second - margin;
            if (left >= right)
                continue;
            auto adjacent = find_if(covered.begin(), covered.end(), [&](const Window& item) {
                return fabs(item.lo.x - left) < 1e-8 && fabs(item.hi.x - right) < 1e-8 &&
                       fabs(item.hi.y - y0) < 1e-8;
            });
            if (adjacent != covered.end())
                adjacent->hi.y = y1;
            else
                covered.push_back({{left, y0}, {right, y1}});
        }
    }
    auto area = [](Window window) {
        return (window.hi.x - window.lo.x) * (window.hi.y - window.lo.y);
    };
    stable_sort(covered.begin(), covered.end(), [&](Window a, Window b) { return area(a) > area(b); });
    if (covered.size() > 12)
        covered.resize(12);
    return covered;
}

static vector<Window> local_rectangles(const Poly& poly, bool box) {
    auto b = effective_curve(poly).bounds();
    Window bounds{b.lo, b.hi};
    if (box)
        return {bounds};
    return inner_rectangles(poly, bounds);
}

struct CoverRotation {
    double c, s, a, b;
    double norm_squared, half_inv_a, half_inv_b, inv_difference, inv_sum;

    CoverRotation(double cosine, double sine)
        : c(cosine), s(sine), a(abs(c)), b(abs(s)), norm_squared(a * a + b * b),
          half_inv_a(a > 1e-12 ? .5 / a : 0), half_inv_b(b > 1e-12 ? .5 / b : 0),
          inv_difference(abs(a * a - b * b) > 1e-12 ? 1 / (a * a - b * b) : 0),
          inv_sum(a + b > 0 ? 1 / (a + b) : 0) {}

    Window rectangle(Window local) const {
        const Vec2 h = (local.hi - local.lo) * .5;
        const Vec2 mid = (local.lo + local.hi) * .5;
        const Vec2 center{c * mid.x - s * mid.y, s * mid.x + c * mid.y};
        Vec2 best{a * h.x + b * h.y, b * h.x + a * h.y};
        if (a > 0 && b > 0) {
            // An axis-aligned half-size (x,y) lies inside the rotated source
            // iff a*x+b*y<=u and b*x+a*y<=v. Maximize x*y on that region.
            const double u = h.x * norm_squared, v = h.y * norm_squared;
            const double square = min(u, v) * inv_sum;
            best = {square, square};
            auto consider = [&](Vec2 p) {
                if (p.x > 0 && p.y > 0 && p.x * p.y > best.x * best.y && a * p.x + b * p.y <= u + margin &&
                    b * p.x + a * p.y <= v + margin)
                    best = p;
            };
            if (half_inv_a > 0 && half_inv_b > 0) {
                consider({u * half_inv_a, u * half_inv_b});
                consider({v * half_inv_b, v * half_inv_a});
            }
            if (inv_difference != 0)
                consider({(a * u - b * v) * inv_difference, (a * v - b * u) * inv_difference});
        }
        // Shrink inward to cover arithmetic at the boundary. A collapsed
        // rectangle can only weaken the screen.
        const double inset = 2 * margin * max(1., inv_sum);
        const Vec2 half = best - Vec2{inset, inset};
        return {center - half, center + half};
    }
};

static vector<Window> rotate_cover(const vector<Window>& local, double c, double s) {
    const CoverRotation transform(c, s);
    vector<Window> result;
    result.reserve(local.size());
    for (Window cell : local) {
        Window rotated = transform.rectangle(cell);
        if (!rotated.empty())
            result.push_back(rotated);
    }
    return result;
}

template <class Visit>
static void visit_forbidden(const vector<Window>& fixed, const vector<Window>& moving, Visit visit) {
    auto usable = [](Window cell) {
        return cell.hi.x - cell.lo.x > 2 * margin && cell.hi.y - cell.lo.y > 2 * margin;
    };
    for (Window a : fixed)
        if (usable(a))
            for (Window b : moving)
                if (usable(b)) {
                    if (visit(Window{a.lo - b.hi, a.hi - b.lo}.padded(-margin)))
                        return;
                }
}

// An outer approximation of the feasible translations. Only rectangles
// wholly inside the two solid footprints can prove that translations collide.
class FreeTranslations {
    static constexpr size_t max_cells = 64;
    vector<Window> cells;

    void subtract(const Window& blocked) {
        array<Window, max_cells> next;
        size_t used = 0;
        auto append = [&](Window window) {
            if (used == max_cells)
                return false;
            next[used++] = window;
            return true;
        };
        for (const Window& cell : cells) {
            const Window cut = cell.intersect(blocked);
            if (cut.empty()) {
                if (!append(cell))
                    return;
                continue;
            }
            // Keeping the cut boundaries is conservative. If fragmentation
            // grows too large, keep the previous, larger domain.
            if (cell.lo.x < cut.lo.x && !append({cell.lo, {cut.lo.x, cell.hi.y}}))
                return;
            if (cut.hi.x < cell.hi.x && !append({{cut.hi.x, cell.lo.y}, cell.hi}))
                return;
            if (cell.lo.y < cut.lo.y && !append({{cut.lo.x, cell.lo.y}, {cut.hi.x, cut.lo.y}}))
                return;
            if (cut.hi.y < cell.hi.y && !append({{cut.lo.x, cut.hi.y}, {cut.hi.x, cell.hi.y}}))
                return;
        }
        cells.assign(next.begin(), next.begin() + used);
    }

public:
    explicit FreeTranslations(Window box = {}) {
        if (!box.empty())
            cells.push_back(box);
    }

    bool empty() const {
        return cells.empty();
    }

    bool bounding_box(Vec2& lo, Vec2& hi) const {
        if (cells.empty())
            return false;
        lo = {1e300, 1e300};
        hi = {-1e300, -1e300};
        for (const auto& cell : cells) {
            lo.x = min(lo.x, cell.lo.x);
            lo.y = min(lo.y, cell.lo.y);
            hi.x = max(hi.x, cell.hi.x);
            hi.y = max(hi.y, cell.hi.y);
        }
        return true;
    }

    void restrict_to(const vector<Window>& windows) {
        vector<Window> next;
        for (const Window& cell : cells) {
            for (const Window& window : windows) {
                const Window shared = cell.intersect(window);
                if (shared.empty())
                    continue;
                if (next.size() == max_cells) {
                    // The envelope retains the entire union if it cannot
                    // be represented within the cell limit.
                    Window envelope = windows.front();
                    for (const Window& w : windows) {
                        envelope.lo = {min(envelope.lo.x, w.lo.x), min(envelope.lo.y, w.lo.y)};
                        envelope.hi = {max(envelope.hi.x, w.hi.x), max(envelope.hi.y, w.hi.y)};
                    }
                    for (auto& current : cells)
                        current = current.intersect(envelope);
                    erase_if(cells, [](const Window& w) { return w.empty(); });
                    return;
                }
                next.push_back(shared);
            }
        }
        cells = move(next);
    }

    uint64_t intersecting_cells(const Window& window) const {
        uint64_t mask = 0;
        for (size_t i = 0; i < cells.size(); ++i)
            if (!cells[i].intersect(window).empty())
                mask |= uint64_t{1} << i;
        return mask;
    }

    bool possible(Vec2 origin) const {
        return any_of(cells.begin(), cells.end(), [&](const Window& cell) {
            return origin.x >= cell.lo.x && origin.x <= cell.hi.x && origin.y >= cell.lo.y &&
                   origin.y <= cell.hi.y;
        });
    }

    void exclude(const vector<Window>& fixed, const vector<Window>& moving) {
        visit_forbidden(fixed, moving, [&](Window window) {
            subtract(window);
            return empty();
        });
    }
};

// Keep the forbidden windows intact. The fixed grid only indexes queries and
// contact pairs; positions continue to come from the contact equations.
class ConstraintTranslations {
    static constexpr int side = 8;
    Window bounds;
    vector<Window> allowed, forbidden;
    array<double, side + 1> x{}, y{};
    uint64_t active = 0;

    static uint64_t mask(int left, int right, int bottom, int top) {
        if (left > right || bottom > top)
            return 0;
        const uint64_t columns = (0xffULL << left) & (0xffULL >> (side - 1 - right));
        return (columns * 0x0101010101010101ULL) & (~0ULL << (side * bottom)) &
               (~0ULL >> (side * (side - 1 - top)));
    }

    uint64_t touching(Window window) const {
        if (window.empty())
            return 0;
        auto begin_cell = [](const auto& edges, double v) {
            return static_cast<int>(lower_bound(edges.begin() + 1, edges.end() - 1, v) - (edges.begin() + 1));
        };
        auto end_cell = [](const auto& edges, double v) {
            return static_cast<int>(upper_bound(edges.begin() + 1, edges.end() - 1, v) - (edges.begin() + 1));
        };
        return mask(begin_cell(x, window.lo.x), end_cell(x, window.hi.x), begin_cell(y, window.lo.y),
                    end_cell(y, window.hi.y));
    }

    uint64_t covered(Window window) const {
        auto first = [](const auto& edges, double v) {
            return static_cast<int>(lower_bound(edges.begin(), edges.end(), v) - edges.begin());
        };
        auto last = [](const auto& edges, double v) {
            return static_cast<int>(upper_bound(edges.begin(), edges.end(), v) - edges.begin()) - 2;
        };
        return mask(first(x, window.lo.x), last(x, window.hi.x), first(y, window.lo.y), last(y, window.hi.y));
    }

public:
    ConstraintTranslations(Window room, const vector<Window>* supports) : bounds(room) {
        if (supports) {
            for (Window support : *supports) {
                Window clip = room.intersect(support);
                if (!clip.empty())
                    allowed.push_back(clip);
            }
        } else if (!room.empty())
            allowed.push_back(room);
        if (allowed.empty())
            return;
        bounds = allowed.front();
        for (Window window : allowed) {
            bounds.lo = {min(bounds.lo.x, window.lo.x), min(bounds.lo.y, window.lo.y)};
            bounds.hi = {max(bounds.hi.x, window.hi.x), max(bounds.hi.y, window.hi.y)};
        }
        for (int i = 0; i <= side; ++i) {
            x[i] = lerp(bounds.lo.x, bounds.hi.x, static_cast<double>(i) / side);
            y[i] = lerp(bounds.lo.y, bounds.hi.y, static_cast<double>(i) / side);
        }
        for (Window window : allowed)
            active |= touching(window);
    }

    bool empty() const {
        return active == 0;
    }

    bool bounding_box(Vec2& lo, Vec2& hi) const {
        if (empty())
            return false;
        lo = bounds.lo;
        hi = bounds.hi;
        return true;
    }

    void exclude(const vector<Window>& fixed, const vector<Window>& moving) {
        visit_forbidden(fixed, moving, [&](Window window) {
            window = window.intersect(bounds);
            if (window.empty())
                return false;
            if (window.contains(bounds)) {
                active = 0;
                return true;
            }
            active &= ~covered(window);
            if (empty())
                return true;
            forbidden.push_back(window);
            return false;
        });
    }

    uint64_t intersecting_cells(Window window) const {
        window = window.intersect(bounds);
        const auto mask = touching(window) & active;
        if (!mask)
            return 0;
        if (any_of(forbidden.begin(), forbidden.end(),
                   [&](Window blocked) { return blocked.contains(window); }))
            return 0;
        return mask;
    }

    bool possible(Vec2 origin) const {
        const Window point{origin, origin};
        if (none_of(allowed.begin(), allowed.end(), [&](Window cell) { return cell.contains(point); }))
            return false;
        return none_of(forbidden.begin(), forbidden.end(),
                       [&](Window blocked) { return blocked.contains(point); });
    }
};

// A necessary translation condition for an overlap area. The two bounding
// boxes can overstate actual overlap; surviving poses still use exact outlines.
static inline optional<Window> horizontal_support_window(Window fixed, Window moving, double min_area) {
    const double x = min(fixed.hi.x - fixed.lo.x, moving.hi.x - moving.lo.x);
    const double y = min(fixed.hi.y - fixed.lo.y, moving.hi.y - moving.lo.y);
    if (x <= 0 || y <= 0 || x * y < min_area)
        return nullopt;
    const Vec2 overlap{min_area / y, min_area / x};
    return Window{fixed.lo + overlap - moving.hi, fixed.hi - overlap - moving.lo}.padded(margin);
}

// Transpose match membership into a bitset of matching faces per cell.
// Unioning the cells of one match gives its partners in original index order.
class CellMatchIndex {
    size_t match_count;
    size_t word_count;
    vector<uint64_t> cells;

public:
    template <class ReadMask>
    CellMatchIndex(size_t count, ReadMask mask_at) : match_count(count), word_count((count + 63) / 64) {
        uint64_t active_cells = 0;
        for (size_t i = 0; i < count; ++i)
            active_cells |= mask_at(i);
        cells.resize(bit_width(active_cells) * word_count);
        for (size_t i = 0; i < count; ++i) {
            for (uint64_t mask = mask_at(i); mask; mask &= mask - 1) {
                const size_t base = static_cast<size_t>(countr_zero(mask)) * word_count;
                cells[base + i / 64] |= uint64_t{1} << (i % 64);
            }
        }
    }

    void select(uint64_t membership, vector<uint64_t>& partners) const {
        partners.assign(word_count, 0);
        for (uint64_t mask = membership; mask; mask &= mask - 1) {
            const size_t base = static_cast<size_t>(countr_zero(mask)) * word_count;
            for (size_t word = 0; word < word_count; ++word)
                partners[word] |= cells[base + word];
        }
    }

    size_t next(const vector<uint64_t>& partners, size_t first) const {
        if (first >= match_count)
            return match_count;
        size_t word = first / 64;
        uint64_t bits = partners[word] & (~uint64_t{0} << (first % 64));
        while (!bits) {
            if (++word == word_count)
                return match_count;
            bits = partners[word];
        }
        return word * 64 + static_cast<size_t>(countr_zero(bits));
    }
};

static inline Window translation_window(const SideFace& moving, const SideFace& target, double target_offset,
                                        double tolerance) {
    const Vec2 delta = moving.b - moving.a;
    const double length = len2(delta);
    const Vec2 tangent = delta / length;
    const double det = cross2(target.normal, tangent);
    if (abs(det) < .5) {
        const double inf = numeric_limits<double>::infinity();
        return {{-inf, -inf}, {inf, inf}};
    }
    const double a = dot2(tangent, target.a - moving.a), b = dot2(tangent, target.b - moving.a);
    const double n = target_offset - dot2(target.normal, moving.a);
    const Vec2 center = {(n * tangent.y - target.normal.y * ((a + b - length) * .5)) / det,
                         (target.normal.x * ((a + b - length) * .5) - n * tangent.x) / det};
    const double half = (abs(a - b) + length) * .5;
    const Vec2 radius = {abs(tangent.y / det) * tolerance + abs(target.normal.y / det) * half,
                         abs(tangent.x / det) * tolerance + abs(target.normal.x / det) * half};
    return Window{center - radius, center + radius}.padded(margin);
}

struct ActiveProjections {
    vector<size_t> blocking;
    vector<size_t> supporting;
    vector<size_t> horizontal;
};

struct Screen {
    Window box;
    bool floor = false;
    vector<Window> support;
    vector<Window> forbidden;

    bool possible(Window window) const {
        window = window.intersect(box);
        if (window.empty())
            return false;
        if (!floor && none_of(support.begin(), support.end(),
                              [&](const Window& stand) { return !window.intersect(stand).empty(); }))
            return false;
        return none_of(forbidden.begin(), forbidden.end(),
                       [&](const Window& blocked) { return blocked.contains(window); });
    }
};

} // namespace cavity_filter
