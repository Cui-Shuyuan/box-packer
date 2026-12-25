#pragma once

// Included inside face_tiling. Enclosures cover every pose in an angular
// interval. An unresolved interval is retained for exact root verification.
namespace contact_paths {

struct Bound {
    double lo, hi;

    static Bound around(double lo, double hi) {
        const double pad = 8. * numeric_limits<double>::epsilon() * max(abs(lo), abs(hi)) + 1e-12;
        return {lo - pad, hi + pad};
    }

    Bound operator+(Bound b) const {
        return around(lo + b.lo, hi + b.hi);
    }
    Bound operator-(Bound b) const {
        return around(lo - b.hi, hi - b.lo);
    }
    Bound operator*(Bound b) const {
        const auto [a, z] = minmax({lo * b.lo, lo * b.hi, hi * b.lo, hi * b.hi});
        return around(a, z);
    }
    Bound operator*(double k) const {
        return *this * Bound{k, k};
    }

    Bound square() const {
        const double a = lo * lo, b = hi * hi;
        return around(lo <= 0. && hi >= 0. ? 0. : min(a, b), max(a, b));
    }
    Bound sqrt_nonnegative() const {
        return around(sqrt(max(0., lo)), sqrt(max(0., hi)));
    }
    bool hits(double low, double high) const {
        return lo <= high && hi >= low;
    }
    optional<Bound> inverse() const {
        if (hits(0., 0.))
            return nullopt;
        return around(1. / hi, 1. / lo);
    }
};

struct Bounds2 {
    Bound x, y;

    Bounds2 operator+(Bounds2 b) const {
        return {x + b.x, y + b.y};
    }
    Bounds2 operator-(Bounds2 b) const {
        return {x - b.x, y - b.y};
    }
    Bounds2 operator*(Bound k) const {
        return {x * k, y * k};
    }
    Bound dot(Bounds2 b) const {
        return x * b.x + y * b.y;
    }
    Bound cross(Bounds2 b) const {
        return x * b.y - y * b.x;
    }
    Bound norm_sq() const {
        return x.square() + y.square();
    }
    Bounds2 perpendicular() const {
        return {{-y.hi, -y.lo}, x};
    }
    Window window() const {
        return {{x.lo, y.lo}, {x.hi, y.hi}};
    }
};

static Bounds2 bounds(Window w) {
    return {{w.lo.x, w.hi.x}, {w.lo.y, w.hi.y}};
}
static Bounds2 point(Vec2 p) {
    return {{p.x, p.x}, {p.y, p.y}};
}
static Window cover(Window a, Window b) {
    return {{min(a.lo.x, b.lo.x), min(a.lo.y, b.lo.y)}, {max(a.hi.x, b.hi.x), max(a.hi.y, b.hi.y)}};
}

struct MotionLocus {
    bool circle;
    Path track; // Line normal or circle center.
    Wave offset;
    double radius = 0.;
};

static MotionLocus motion_locus(const Catalog& catalog, size_t id) {
    const auto& r = catalog.relations[id];
    const auto& m = catalog.moving[r.moving];
    const auto& f = catalog.fixed[r.fixed];
    if (r.kind == Kind::arc_arc)
        return {
            true, Path{Wave{f.center.x}, Wave{f.center.y}}.point(m.center * -1.), {}, abs(r.signed_radius)};
    if (r.kind == Kind::arc_line)
        return {false,
                {Wave{f.line->normal.x}, Wave{f.line->normal.y}},
                Path{}.point(m.center).project(f.line->normal) * -1. +
                    Wave{f.line->offset + r.signed_radius}};
    return {false, Path{}.point(m.line->normal),
            Path{}.point(m.line->normal).project(f.center) + Wave{-m.line->offset - r.signed_radius}};
}

static Bound bound(Wave wave, Range angle) {
    const auto [lo, hi] = wave.extent(angle);
    return Bound::around(lo, hi);
}

static Bounds2 bound(Path path, Range angle) {
    return {bound(path.x, angle), bound(path.y, angle)};
}

// Circle intersections have two continuous branches. Keep separate
// enclosures so an obstacle may rule out one branch without masking the other.
struct Intersections {
    array<Window, 2> boxes{};
    size_t count = 0;
};

struct LocusBounds {
    bool circle;
    Bounds2 track;
    Bound offset;
    double radius;
};

static LocusBounds enclose(const MotionLocus& locus, Range angle) {
    return {locus.circle, bound(locus.track, angle),
            locus.circle ? Bound{0., 0.} : bound(locus.offset, angle), locus.radius};
}

static inline Intersections pair_bounds(const LocusBounds& a, const LocusBounds& b, Window fallback) {
    if (a.circle && !b.circle)
        return pair_bounds(b, a, fallback);
    const auto u = a.track, v = b.track;
    if (!a.circle && !b.circle) {
        const auto inverse = u.cross(v).inverse();
        if (!inverse)
            return {{fallback}, 1};
        const Bounds2 location{(a.offset * v.y - u.y * b.offset) * (*inverse),
                               (u.x * b.offset - a.offset * v.x) * (*inverse)};
        return {{location.window()}, 1};
    }
    Bounds2 base, direction;
    Bound height_sq;
    double tolerance;
    if (!a.circle) {
        const auto distance = u.dot(v) - a.offset;
        base = v - u * distance;
        direction = u.perpendicular();
        height_sq = Bound{b.radius * b.radius, b.radius * b.radius} - distance.square();
        tolerance = max(1e-8, 1e-7 * max(1., b.radius));
    } else {
        const auto delta = v - u;
        const auto distance_sq = delta.norm_sq();
        const auto distance = distance_sq.sqrt_nonnegative();
        tolerance = max(1e-8, 1e-7 * max({1., a.radius, b.radius, distance.hi}));
        if (distance.lo <= tolerance)
            return {{fallback}, 1};
        const auto inverse = *distance.inverse();
        const double radii = (a.radius - b.radius) * (a.radius + b.radius);
        const auto along = (distance_sq + Bound{radii, radii}) * inverse * .5;
        const auto unit = delta * inverse;
        base = u + unit * along;
        direction = unit.perpendicular();
        height_sq = Bound{a.radius * a.radius, a.radius * a.radius} - along.square();
    }
    if (height_sq.hi < -tolerance)
        return {};
    // The exact intersection kernel treats near tangencies as a single foot.
    if (height_sq.lo <= tolerance)
        height_sq.lo = 0.;
    const auto step = direction * height_sq.sqrt_nonnegative();
    return {{(base + step).window(), (base - step).window()}, 2};
}

static inline Intersections pair_bounds(const MotionLocus& a, const MotionLocus& b, Range angle,
                                        Window fallback) {
    return pair_bounds(enclose(a, angle), enclose(b, angle), fallback);
}

struct Region {
    size_t heading;
    Window origins;
};

static constexpr size_t contact_angle_bins = 16;

struct CenterRegion {
    array<Window, contact_angle_bins> windows;
    uint32_t mask = 0;

    bool empty() const {
        return mask == 0;
    }
};

// Cache rotation bounds by angular interval. Bisection tightens a proof;
// it never limits which poses the exact solver is allowed to return.
class Reachable {
    static constexpr unsigned refinement = 6;
    static constexpr size_t node_count = size_t{1} << (refinement + 1);
    static constexpr size_t anchor_intervals = contact_angle_bins;

    struct Heading {
        Range angle;
        Bound c, s;
        Window room, footprint;
        vector<Window> features, witnesses;
        vector<optional<LocusBounds>> constraints;
    };
    struct Anchor {
        array<Window, anchor_intervals> origins;
        uint32_t mask = 0;
    };

    const Catalog& catalog;
    const vector<Vec2>& support_vertices;
    Vec2 room;
    const vector<Vec2>& witnesses;
    const InteriorBlockers& interior;
    const vector<Window>& supports;
    double support_area;
    vector<optional<Heading>> headings;
    vector<optional<Anchor>> anchors;
    vector<MotionLocus> loci;
    vector<Window> targets;
    vector<Window> indexed_targets;
    vector<size_t> by_left;
    vector<size_t> relation_at;
    vector<Angles> neighbor_domains;

    static Bounds2 rotate(Bounds2 p, const Heading& h) {
        return {p.x * h.c - p.y * h.s, p.x * h.s + p.y * h.c};
    }
    static Bounds2 unrotate(Bounds2 p, const Heading& h) {
        return {p.x * h.c + p.y * h.s, p.y * h.c - p.x * h.s};
    }
    static Window translated(Window a, Window b) {
        return {a.lo + b.lo, a.hi + b.hi};
    }
    static Window offsets(Window target, Window source) {
        return {target.lo - source.hi, target.hi - source.lo};
    }

    Heading& heading(size_t node, Range angle) {
        auto& entry = headings[node];
        if (entry)
            return *entry;
        Heading h{};
        h.angle = angle;
        h.c = bound(Wave{0., 1., 0.}, angle);
        h.s = bound(Wave{0., 0., 1.}, angle);
        const double inf = numeric_limits<double>::infinity();
        Vec2 earliest_min{inf, inf}, latest_max{-inf, -inf};
        h.footprint = {{inf, inf}, {-inf, -inf}};
        for (const Vec2 p : support_vertices) {
            const auto w = rotate(point(p), h).window();
            h.footprint = cover(h.footprint, w);
            earliest_min = {min(earliest_min.x, w.hi.x), min(earliest_min.y, w.hi.y)};
            latest_max = {max(latest_max.x, w.lo.x), max(latest_max.y, w.lo.y)};
        }
        h.room = Window{earliest_min * -1., room - latest_max}.padded(margin);
        for (const auto& feature : catalog.moving)
            h.features.push_back(rotate(bounds({feature.lo, feature.hi}), h).window());
        for (size_t i = 0; i < min<size_t>(witnesses.size(), 8); ++i)
            h.witnesses.push_back(Path{}.point(witnesses[i]).extent(angle).padded(margin));
        h.constraints.resize(loci.size());
        return entry.emplace(move(h));
    }

    Window can_place(Window origins, const Heading& h) const {
        origins = origins.intersect(h.room);
        if (origins.empty())
            return origins;
        if (!supports.empty()) {
            const Vec2 extent = h.footprint.hi - h.footprint.lo;
            Window bound{{1., 1.}, {0., 0.}};
            for (const auto& stand : supports) {
                const Vec2 possible{min(extent.x, stand.hi.x - stand.lo.x),
                                    min(extent.y, stand.hi.y - stand.lo.y)};
                if (possible.x <= 0. || possible.y <= 0. || possible.x * possible.y + margin < support_area)
                    continue;
                const double area = max(0., support_area - margin);
                const Vec2 required{area / possible.y, area / possible.x};
                const auto w = origins.intersect(
                    Window{stand.lo - h.footprint.hi + required, stand.hi - h.footprint.lo - required}.padded(
                        margin));
                if (!w.empty())
                    bound = bound.empty() ? w : cover(bound, w);
            }
            origins = bound;
        }
        if (origins.empty())
            return origins;
        for (const auto& witness : h.witnesses) {
            const auto actual = translated(origins, witness).padded(margin);
            if (interior.contains(actual))
                return {{1., 1.}, {0., 0.}};
        }
        return origins;
    }

    Window contact_box(size_t relation, const Heading& h) const {
        const auto& r = catalog.relations[relation];
        const auto& m = catalog.moving[r.moving];
        const auto& f = catalog.fixed[r.fixed];
        return offsets(targets[r.fixed], h.features[r.moving]).padded(margin + 2e-7 * (m.radius + f.radius));
    }

    bool reaches(size_t id, Window origin, const Heading& h) const {
        const auto& r = catalog.relations[id];
        const auto& m = catalog.moving[r.moving];
        const auto& f = catalog.fixed[r.fixed];
        const Window possible = origin.intersect(contact_box(id, h));
        if (possible.empty())
            return false;
        const auto t = bounds(possible);
        const auto on_segment = [](Bounds2 p, const LineContact& line) {
            const auto axis = perp_left(line.normal);
            const auto [lo, hi] = minmax({dot2(axis, line.p0), dot2(axis, line.p1)});
            return p.dot(point(axis)).hits(lo - margin, hi + margin);
        };
        if (r.kind == Kind::arc_line) {
            const auto center = t + rotate(point(m.center), h);
            const auto normal = point(f.line->normal);
            const double offset = f.line->offset + r.signed_radius;
            return center.dot(normal).hits(offset - margin, offset + margin) && on_segment(center, *f.line);
        }
        if (r.kind == Kind::line_arc) {
            const auto center = unrotate(point(f.center) - t, h);
            const auto normal = point(m.line->normal);
            const double offset = m.line->offset + r.signed_radius;
            return center.dot(normal).hits(offset - margin, offset + margin) && on_segment(center, *m.line);
        }
        const auto delta = point(f.center) - t - rotate(point(m.center), h);
        const double radius = abs(r.signed_radius);
        const double near = max(0., radius - margin), far = radius + margin;
        if (!delta.norm_sq().hits(near * near, far * far))
            return false;
        const double k = m.radius / r.signed_radius - 1.;
        const auto tangent = point(f.center) + delta * Bound{k, k};
        const double slack = margin * (1. + abs(k)) + 2e-7 * f.radius;
        return !tangent.window().intersect(Window{f.lo, f.hi}.padded(slack)).empty();
    }

    static Range bin(size_t i) {
        return {pi2 * i / anchor_intervals, pi2 * (i + 1) / anchor_intervals};
    }

    const Anchor& anchor(size_t id) {
        auto& cached = anchors[id];
        if (cached)
            return *cached;
        auto& result = cached.emplace();
        const auto& r = catalog.relations[id];
        const auto angles = arc_angles(r, catalog.moving[r.moving], catalog.fixed[r.fixed]);
        for (size_t i = 0; i < anchor_intervals; ++i) {
            const auto angle = bin(i);
            if (none_of(angles.begin(), angles.end(), [&](Range q) {
                    return angle.first <= q.second + 1e-9 && q.first <= angle.second + 1e-9;
                }))
                continue;
            const auto& h = heading(anchor_intervals + i, angle);
            const auto w = can_place(contact_box(id, h), h);
            if (w.empty() || !reaches(id, w, h))
                continue;
            result.origins[i] = w;
            result.mask |= uint32_t{1} << i;
        }
        return result;
    }

    void trace(size_t a, size_t b, const Angles& domain, size_t node, Range angle, Window parent,
               vector<Region>& out) {
        if (none_of(domain.begin(), domain.end(), [&](Range r) {
                return angle.first <= r.second + 1e-9 && r.first <= angle.second + 1e-9;
            }))
            return;
        auto& h = heading(node, angle);
        const auto possible =
            contact_box(a, h).intersect(contact_box(b, h)).intersect(h.room).intersect(parent);
        if (possible.empty())
            return;
        const auto constraint = [&](size_t id) -> const LocusBounds& {
            auto& slot = h.constraints[id];
            if (!slot)
                slot = enclose(loci[id], angle);
            return *slot;
        };
        const auto branches = pair_bounds(constraint(a), constraint(b), possible);
        array<Window, 2> reachable;
        size_t n = 0;
        for (size_t i = 0; i < branches.count; ++i) {
            auto w = can_place(branches.boxes[i].padded(margin).intersect(possible), h);
            if (!w.empty() && reaches(a, w, h) && reaches(b, w, h))
                reachable[n++] = w;
        }
        if (n == 0)
            return;
        if (node * 2 >= node_count) {
            for (size_t i = 0; i < n; ++i)
                out.push_back({node, reachable[i]});
            return;
        }
        const double mid = (angle.first + angle.second) * .5;
        const auto remaining = n == 1 ? reachable[0] : cover(reachable[0], reachable[1]);
        trace(a, b, domain, node * 2, {angle.first, mid}, remaining, out);
        trace(a, b, domain, node * 2 + 1, {mid, angle.second}, remaining, out);
    }

    Window center_extent(size_t id) const {
        const auto& r = catalog.relations[id];
        const auto& f = catalog.fixed[r.fixed];
        if (f.line) {
            const Vec2 offset = f.line->normal * r.signed_radius;
            return translated(targets[r.fixed], {offset, offset}).padded(margin);
        }
        const auto& m = catalog.moving[r.moving];
        const double side = copysign(1., m.radius / r.signed_radius - 1.);
        const double scale = -side * abs(r.signed_radius) / f.radius;
        const auto w = targets[r.fixed];
        const Vec2 a = f.center + (w.lo - f.center) * scale, b = f.center + (w.hi - f.center) * scale;
        return Window{{min(a.x, b.x), min(a.y, b.y)}, {max(a.x, b.x), max(a.y, b.y)}}.padded(
            margin + 2e-7 * abs(r.signed_radius));
    }

public:
    Reachable(const Catalog& catalog, const vector<Vec2>& support_vertices, Vec2 room,
              const vector<Vec2>& witnesses, const InteriorBlockers& interior, const vector<Window>& supports,
              double support_area)
        : catalog(catalog), support_vertices(support_vertices), room(room), witnesses(witnesses),
          interior(interior), supports(supports), support_area(support_area), headings(node_count),
          anchors(catalog.relations.size()), neighbor_domains(catalog.relations.size()) {
        for (size_t id = 0; id < catalog.relations.size(); ++id) {
            const auto& r = catalog.relations[id];
            loci.push_back(r.kind == Kind::line_line ? MotionLocus{} : motion_locus(catalog, id));
        }
        for (const auto& feature : catalog.fixed) {
            targets.push_back({feature.lo, feature.hi});
            indexed_targets.push_back(targets.back().padded(margin + 2e-7 * feature.radius));
            by_left.push_back(by_left.size());
        }
        sort(by_left.begin(), by_left.end(),
             [&](size_t a, size_t b) { return indexed_targets[a].lo.x < indexed_targets[b].lo.x; });
        const size_t n = catalog.fixed.size();
        relation_at.resize(catalog.moving.size() * n, catalog.relations.size());
        for (size_t id = 0; id < catalog.relations.size(); ++id) {
            const auto& r = catalog.relations[id];
            if (r.kind != Kind::line_line)
                relation_at[r.moving * n + r.fixed] = id;
        }
    }

    uint32_t common_bins(size_t a, size_t b) {
        const auto& first = anchor(a);
        const auto& second = anchor(b);
        auto common = first.mask & second.mask;
        for (size_t i = 0; i < anchor_intervals; ++i) {
            const auto bit = uint32_t{1} << i;
            if ((common & bit) && first.origins[i].intersect(second.origins[i]).empty())
                common &= ~bit;
        }
        return common;
    }

    vector<Region> pair_regions(size_t a, size_t b, const Angles& domain, uint32_t common) {
        vector<Region> out;
        const auto& first = anchor(a);
        const auto& second = anchor(b);
        for (size_t i = 0; i < anchor_intervals; ++i)
            if (common & (uint32_t{1} << i))
                trace(a, b, domain, anchor_intervals + i, bin(i),
                      first.origins[i].intersect(second.origins[i]), out);
        return out;
    }

    vector<Region> pair_regions(size_t a, size_t b, const Angles& domain) {
        return pair_regions(a, b, domain, common_bins(a, b));
    }

    Angles next(size_t relation, const vector<Region>& regions, const Angles& domain) const {
        Angles out;
        for (const auto& r : regions) {
            const auto& h = *headings[r.heading];
            if (!reaches(relation, r.origins, h))
                continue;
            out.push_back(h.angle);
        }
        return intersection(domain, sweep::merge(move(out), true));
    }

    vector<pair<size_t, Angles>> neighbors(const vector<Region>& regions, size_t after) {
        const size_t n = catalog.fixed.size(), end = catalog.relations.size();
        vector<size_t> seen;
        for (const auto& region : regions) {
            const auto& h = *headings[region.heading];
            for (size_t moving = 0; moving < catalog.moving.size(); ++moving) {
                const auto swept = translated(region.origins, h.features[moving])
                                       .padded(margin + 2e-7 * catalog.moving[moving].radius);
                for (size_t fixed : by_left) {
                    const auto& target = indexed_targets[fixed];
                    if (target.lo.x > swept.hi.x)
                        break;
                    const size_t id = relation_at[moving * n + fixed];
                    if (id <= after || id == end || swept.intersect(target).empty() ||
                        !reaches(id, region.origins, h))
                        continue;
                    if (neighbor_domains[id].empty())
                        seen.push_back(id);
                    neighbor_domains[id].push_back(h.angle);
                }
            }
        }
        vector<pair<size_t, Angles>> out;
        sort(seen.begin(), seen.end());
        out.reserve(seen.size());
        for (const size_t id : seen) {
            out.emplace_back(id, sweep::merge(move(neighbor_domains[id]), true));
            neighbor_domains[id].clear();
        }
        return out;
    }

    CenterRegion center_region(size_t id) {
        const auto& r = catalog.relations[id];
        const auto& m = catalog.moving[r.moving];
        const Window target = center_extent(id);
        CenterRegion result;
        // The cover spans the entire rotation domain. Each box retains
        // all centres that may fit at some heading in its interval.
        const auto& first = anchor(id);
        for (size_t i = 0; i < anchor_intervals; ++i) {
            if (!(first.mask & (uint32_t{1} << i)))
                continue;
            const auto& h = heading(anchor_intervals + i, bin(i));
            const auto rotated = rotate(point(m.center), h).window();
            const auto origin = first.origins[i].intersect(offsets(target, rotated).padded(margin));
            if (origin.empty())
                continue;
            const auto w = translated(origin, rotated).padded(margin).intersect(target);
            if (!w.empty()) {
                result.windows[i] = w;
                result.mask |= uint32_t{1} << i;
            }
        }
        return result;
    }

    CenterRegion shared_centers(size_t a, size_t b, const CenterRegion& first,
                                const CenterRegion& second) const {
        CenterRegion result;
        const auto common = first.mask & second.mask;
        for (size_t i = 0; i < anchor_intervals; ++i) {
            if (!(common & (uint32_t{1} << i)))
                continue;
            const auto overlap = first.windows[i].intersect(second.windows[i]);
            if (overlap.empty() || !center_locus_hits(a, overlap) || !center_locus_hits(b, overlap))
                continue;
            result.windows[i] = overlap.padded(margin);
            result.mask |= uint32_t{1} << i;
        }
        return result;
    }

    static bool center_possible(const CenterRegion& region, Vec2 center, optional<double> angle = {}) {
        for (size_t i = 0; i < anchor_intervals; ++i) {
            if (!(region.mask & (uint32_t{1} << i)))
                continue;
            const auto& w = region.windows[i];
            if (center.x < w.lo.x || center.x > w.hi.x || center.y < w.lo.y || center.y > w.hi.y)
                continue;
            if (!angle)
                return true;
            const auto [lo, hi] = bin(i);
            if ((*angle >= lo - 1e-9 && *angle <= hi + 1e-9) || (*angle <= 1e-9 && i + 1 == anchor_intervals))
                return true;
        }
        return false;
    }

    bool center_locus_hits(size_t id, Window w) const {
        const auto& r = catalog.relations[id];
        const auto& f = catalog.fixed[r.fixed];
        if (f.line) {
            const auto value = bounds(w).dot(point(f.line->normal));
            const double offset = f.line->offset + r.signed_radius;
            return value.hits(offset - margin, offset + margin);
        }
        const auto radius = (bounds(w) - point(f.center)).norm_sq();
        const double low = max(0., abs(r.signed_radius) - margin);
        const double high = abs(r.signed_radius) + margin;
        return radius.hits(low * low, high * high);
    }
};

} // namespace contact_paths
