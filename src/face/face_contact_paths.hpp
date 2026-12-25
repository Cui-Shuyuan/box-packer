#pragma once

// Included inside face_tiling. A contact path uses an angular parameter, not
// successive small rotations. Finite spans and occupied interiors clip it.
namespace contact_paths {

using contact_events::Catalog;
using contact_events::Feature;
using contact_events::Kind;
using contact_events::Relation;
using contact_events::Rotation;
using Range = pair<double, double>;
using Angles = vector<Range>;
using Window = cavity_filter::Window;
static constexpr double pi2 = 2. * PI;
static constexpr double margin = 4e-6;

struct Wave {
    double base = 0., c = 0., s = 0.;

    double at(double angle) const {
        return base + c * cos(angle) + s * sin(angle);
    }
    Wave operator+(Wave b) const {
        return {base + b.base, c + b.c, s + b.s};
    }
    Wave operator*(double k) const {
        return {base * k, c * k, s * k};
    }

    Range extent(Range domain, double radius) const {
        const double a = at(domain.first), b = at(domain.second);
        double lo = min(a, b), hi = max(a, b);
        const double peak = wrap_angle_0_2pi(atan2(s, c));
        const double trough = wrap_angle_0_2pi(peak + PI);
        if (peak >= domain.first && peak <= domain.second)
            hi = max(hi, base + radius);
        if (trough >= domain.first && trough <= domain.second)
            lo = min(lo, base - radius);
        return {lo, hi};
    }

    Range extent(Range domain) const {
        return extent(domain, hypot(c, s));
    }

    void roots(double value, vector<double>& out) const {
        const double radius = hypot(c, s);
        if (radius <= 1e-12 || abs(value - base) > radius + 1e-10)
            return;
        const double peak = atan2(s, c);
        const double angle = acos(clamp((value - base) / radius, -1., 1.));
        out.push_back(wrap_angle_0_2pi(peak - angle));
        out.push_back(wrap_angle_0_2pi(peak + angle));
    }
};

struct Path {
    Wave x, y;

    Path point(Vec2 p) const {
        return {x + Wave{0., p.x, -p.y}, y + Wave{0., p.y, p.x}};
    }
    Wave project(Vec2 axis) const {
        return x * axis.x + y * axis.y;
    }
    Vec2 at(double angle) const {
        return {x.at(angle), y.at(angle)};
    }

    Window extent(Range angles) const {
        const auto [x0, x1] = x.extent(angles);
        const auto [y0, y1] = y.extent(angles);
        return {{x0, y0}, {x1, y1}};
    }
};

// Every indexed window is an eroded rectangle wholly inside a fixed solid
// at this height. A moving witness is strictly inside a moving solid.
class InteriorBlockers {
    static constexpr size_t side = 8;
    const vector<Window>& windows;
    Vec2 scale;
    array<vector<size_t>, side * side> cells;

    array<size_t, 2> cell(Vec2 point) const {
        return {static_cast<size_t>(clamp(point.x * scale.x, 0., double(side - 1))),
                static_cast<size_t>(clamp(point.y * scale.y, 0., double(side - 1)))};
    }

public:
    InteriorBlockers(const vector<Window>& windows, Vec2 room)
        : windows(windows), scale{side / room.x, side / room.y} {
        for (size_t i = 0; i < windows.size(); ++i) {
            const auto lo = cell(windows[i].lo), hi = cell(windows[i].hi);
            for (size_t y = lo[1]; y <= hi[1]; ++y)
                for (size_t x = lo[0]; x <= hi[0]; ++x)
                    cells[y * side + x].push_back(i);
        }
    }

    const Window* containing(Vec2 point) const {
        const auto [x, y] = cell(point);
        for (const size_t i : cells[y * side + x])
            if (windows[i].contains({point, point}))
                return &windows[i];
        return nullptr;
    }

    bool contains(Window area) const {
        const auto [x, y] = cell((area.lo + area.hi) * .5);
        return any_of(cells[y * side + x].begin(), cells[y * side + x].end(),
                      [&](size_t i) { return windows[i].contains(area); });
    }

    bool blocks_pose(Rotation turn, Vec2 origin, const vector<Vec2>& witnesses) const {
        if (windows.empty())
            return false;
        return any_of(witnesses.begin(), witnesses.end(),
                      [&](Vec2 p) { return containing(origin + turn.apply(p)) != nullptr; });
    }

    // Keep an outer enclosure of feasible headings. A midpoint collision
    // only suggests where to subdivide. Only a whole-interval proof prunes.
    Angles possible_angles(const Angles& domain, Path path, const vector<Vec2>& witnesses) const {
        if (windows.empty() || witnesses.empty())
            return domain;
        Angles kept;
        const auto visit = [&](auto&& self, Range range, int splits) -> void {
            const double mid = (range.first + range.second) * .5;
            const Rotation turn{cos(mid), sin(mid)};
            const Vec2 origin = path.at(mid);
            bool collision = false;
            for (const Vec2 witness : witnesses) {
                const auto* blocker = containing(origin + turn.apply(witness));
                if (!blocker)
                    continue;
                collision = true;
                const auto motion = path.point(witness);
                // Contact roots are accepted just outside a closed interval
                // to absorb angle rounding. Certify that allowance as well.
                const double guard =
                    margin + 1e-9 * max(hypot(motion.x.c, motion.x.s), hypot(motion.y.c, motion.y.s));
                if (blocker->contains(motion.extent(range).padded(guard)))
                    return;
            }
            if (collision && splits > 0 && range.second - range.first > 1e-8) {
                self(self, {range.first, mid}, splits - 1);
                self(self, {mid, range.second}, splits - 1);
                return;
            }
            if (!kept.empty() && kept.back().second == range.first)
                kept.back().second = range.second;
            else
                kept.push_back(range);
        };
        for (const auto& range : domain)
            visit(visit, range, 2);
        return kept;
    }
};

static Angles interval(double start, double finish) {
    const double span = finish - start;
    if (span >= pi2)
        return {{0., pi2}};
    start = wrap_angle_0_2pi(start);
    finish = start + span;
    if (finish < pi2)
        return {{start, finish}};
    return {{0., finish - pi2}, {start, pi2}};
}

static Angles intersection(const Angles& a, const Angles& b) {
    Angles result;
    for (const auto& [lo, hi] : a)
        for (const auto& [left, right] : b) {
            const double start = max(lo, left);
            const double end = min(hi, right);
            if (start <= end)
                result.emplace_back(start, end);
        }
    return result;
}

static void clip(Angles& domain, Wave wave, double lo, double hi) {
    Angles kept;
    const double radius = hypot(wave.c, wave.s);
    const double outer_lo = wave.base - radius, outer_hi = wave.base + radius;
    for (auto range : domain) {
        if (outer_hi < lo || outer_lo > hi)
            continue;
        if (outer_lo >= lo && outer_hi <= hi) {
            kept.push_back(range);
            continue;
        }
        const auto [minimum, maximum] = wave.extent(range, radius);
        if (maximum < lo || minimum > hi)
            continue;
        if (minimum >= lo && maximum <= hi) {
            kept.push_back(range);
            continue;
        }
        vector<double> cuts{range.first, range.second};
        wave.roots(lo, cuts);
        wave.roots(hi, cuts);
        erase_if(cuts, [&](double a) { return a < range.first || a > range.second; });
        sort(cuts.begin(), cuts.end());
        cuts.erase(unique(cuts.begin(), cuts.end()), cuts.end());
        for (size_t i = 0; i < cuts.size(); ++i) {
            const double a = cuts[i], value = wave.at(a);
            if (value >= lo - 1e-10 && value <= hi + 1e-10)
                kept.emplace_back(a, a);
            if (i + 1 < cuts.size()) {
                const double b = cuts[i + 1], middle = wave.at((a + b) * .5);
                if (middle >= lo && middle <= hi)
                    kept.emplace_back(a, b);
            }
        }
    }
    domain = sweep::merge(move(kept), true);
}

static Angles arc_angles(const Relation& r, const Feature& m, const Feature& f) {
    constexpr double pad = 2e-7;
    if (r.kind == Kind::arc_line && m.arc) {
        const Vec2 radial = f.line->normal * (-m.side);
        const double from = atan2(radial.y, radial.x) - m.arc->start_angle;
        return interval(from - max(0., m.arc->sweep) - pad, from - min(0., m.arc->sweep) + pad);
    }
    if (r.kind == Kind::line_arc && f.arc) {
        const Vec2 radial = m.line->normal * (-f.side);
        const double from = f.arc->start_angle - atan2(radial.y, radial.x);
        return interval(from + min(0., f.arc->sweep) - pad, from + max(0., f.arc->sweep) + pad);
    }
    return {{0., pi2}};
}

// With one arc held against a finite line, translation along that line is
// still free. Each body point must be able to reach the box while it slides.
static Angles first_contact(const Relation& r, const Feature& m, const Feature& f,
                            const vector<Vec2>& support_vertices, Vec2 room) {
    Angles angles = arc_angles(r, m, f);
    if (r.kind != Kind::arc_line)
        return angles;
    const Vec2 offset = f.line->normal * r.signed_radius;
    const Vec2 a = f.line->p0 + offset, b = f.line->p1 + offset;
    for (const Vec2 point : support_vertices) {
        if (angles.empty())
            break;
        const auto relative = Path{}.point(point - m.center);
        clip(angles, relative.x, -max(a.x, b.x) - margin, room.x - min(a.x, b.x) + margin);
        clip(angles, relative.y, -max(a.y, b.y) - margin, room.y - min(a.y, b.y) + margin);
    }
    return angles;
}

// Intersect the two translation loci before looking for a third feature.
// A circle pair needs centre distance in [|r1-r2|,r1+r2]; a line and
// circle need a line-to-centre distance no greater than the radius.
static void intersect_loci(Angles& domain, const Catalog& catalog, size_t i, size_t j) {
    if (domain.empty())
        return;
    const auto& a = catalog.relations[i];
    const auto& b = catalog.relations[j];
    const auto& am = catalog.moving[a.moving];
    const auto& bm = catalog.moving[b.moving];
    const auto& af = catalog.fixed[a.fixed];
    const auto& bf = catalog.fixed[b.fixed];
    if (a.kind == Kind::arc_arc && b.kind == Kind::arc_arc) {
        const Vec2 fixed = af.center - bf.center, moving = am.center - bm.center;
        const Wave distance =
            Path{}.point(moving).project(fixed) * -2. + Wave{dot2(fixed, fixed) + dot2(moving, moving)};
        const double near = max(0., abs(abs(a.signed_radius) - abs(b.signed_radius)) - margin);
        const double far = abs(a.signed_radius) + abs(b.signed_radius) + margin;
        const double roundoff = 64. * numeric_limits<double>::epsilon() *
                                (abs(distance.base) + abs(distance.c) + abs(distance.s) + far * far);
        clip(domain, distance, near * near - roundoff, far * far + roundoff);
        return;
    }
    if (a.kind == Kind::arc_arc) {
        intersect_loci(domain, catalog, j, i);
        return;
    }
    if (b.kind == Kind::arc_arc) {
        Wave clearance;
        if (a.kind == Kind::arc_line)
            clearance = Path{}.point(am.center - bm.center).project(af.line->normal) +
                        Wave{dot2(af.line->normal, bf.center) - af.line->offset - a.signed_radius};
        else if (a.kind == Kind::line_arc)
            clearance = Path{}.point(am.line->normal).project(bf.center - af.center) +
                        Wave{am.line->offset + a.signed_radius - dot2(am.line->normal, bm.center)};
        else
            return;
        const double radius = abs(b.signed_radius) + margin;
        clip(domain, clearance, -radius, radius);
        return;
    }
    // Exactly parallel fixed normals leave a slide at the headings where
    // both offsets coincide. Near-parallel normals may intersect in the box.
    if (a.kind == Kind::arc_line && b.kind == Kind::arc_line &&
        cross2(af.line->normal, bf.line->normal) == 0.) {
        const Vec2 normal = af.line->normal;
        const double side = copysign(1., dot2(normal, bf.line->normal));
        const Wave difference =
            Path{}.point(bm.center - am.center).project(normal) +
            Wave{af.line->offset + a.signed_radius - side * (bf.line->offset + b.signed_radius)};
        clip(domain, difference, -margin, margin);
    }
}

static bool fixes_translation(const Catalog& catalog, size_t i, size_t j, double epsilon = 1e-8) {
    const auto& a = catalog.relations[i];
    const auto& b = catalog.relations[j];
    return a.kind == Kind::arc_line && b.kind == Kind::arc_line &&
           abs(cross2(catalog.fixed[a.fixed].line->normal, catalog.fixed[b.fixed].line->normal)) >= epsilon;
}

static Path between(const Catalog& catalog, size_t i, size_t j) {
    const auto row = [&](size_t k) {
        const auto& r = catalog.relations[k];
        const auto& f = *catalog.fixed[r.fixed].line;
        const auto m = Path{}.point(catalog.moving[r.moving].center).project(f.normal);
        return pair{f.normal, Wave{f.offset + r.signed_radius, -m.c, -m.s}};
    };
    const auto [a, u] = row(i);
    const auto [b, v] = row(j);
    const double det = cross2(a, b);
    return {(u * b.y + v * (-a.y)) * (1. / det), (u * (-b.x) + v * a.x) * (1. / det)};
}

static Wave arc_clearance(Path path, const Relation& r, const Feature& m, const Feature& f) {
    return path.point(m.center).project(f.line->normal) + Wave{-f.line->offset - r.signed_radius};
}

static void finite_span(Angles& domain, Path path, const Feature& m, const Feature& f) {
    const Vec2 axis = perp_left(f.line->normal);
    const auto [lo, hi] = minmax({dot2(axis, f.line->p0), dot2(axis, f.line->p1)});
    clip(domain, path.point(m.center).project(axis), lo - margin, hi + margin);
}

static void remove_rectangle(Angles& domain, Path point, Window occupied) {
    Angles blocked = domain;
    clip(blocked, point.x, occupied.lo.x, occupied.hi.x);
    clip(blocked, point.y, occupied.lo.y, occupied.hi.y);
    if (blocked.empty())
        return;
    Angles remaining;
    for (auto [lo, hi] : domain) {
        for (const auto& [a, b] : blocked) {
            if (b <= lo || a >= hi)
                continue;
            if (a > lo)
                remaining.emplace_back(lo, a);
            lo = max(lo, b);
        }
        if (lo < hi)
            remaining.emplace_back(lo, hi);
        else if (lo == hi) {
            const auto p = point.at(lo);
            if (!(p.x >= occupied.lo.x && p.x <= occupied.hi.x && p.y >= occupied.lo.y &&
                  p.y <= occupied.hi.y))
                remaining.emplace_back(lo, hi);
        }
    }
    domain = move(remaining);
}

static void clip_path(Angles& domain, Path path, const vector<Vec2>& support_vertices, Vec2 room,
                      const vector<Vec2>& witnesses, const vector<Window>& blockers,
                      const vector<Window>& supports, double support_area) {
    for (const Vec2 p : support_vertices) {
        if (domain.empty())
            return;
        const auto point = path.point(p);
        clip(domain, point.x, -margin, room.x + margin);
        clip(domain, point.y, -margin, room.y + margin);
    }
    if (!supports.empty())
        erase_if(domain, [&](Range angles) {
            Window sweep{{room.x, room.y}, {0., 0.}};
            for (const auto p : support_vertices) {
                const auto extent = path.point(p).extent(angles);
                sweep.lo = {min(sweep.lo.x, extent.lo.x), min(sweep.lo.y, extent.lo.y)};
                sweep.hi = {max(sweep.hi.x, extent.hi.x), max(sweep.hi.y, extent.hi.y)};
            }
            return none_of(supports.begin(), supports.end(), [&](const Window& support) {
                auto w = sweep.padded(margin).intersect(support);
                return !w.empty() && (w.hi.x - w.lo.x) * (w.hi.y - w.lo.y) + margin >= support_area;
            });
        });
    for (const Vec2 witness : witnesses) {
        if (domain.empty())
            return;
        const auto point = path.point(witness);
        Window swept{{room.x, room.y}, {0., 0.}};
        for (auto angles : domain) {
            const auto extent = point.extent(angles);
            swept.lo = {min(swept.lo.x, extent.lo.x), min(swept.lo.y, extent.lo.y)};
            swept.hi = {max(swept.hi.x, extent.hi.x), max(swept.hi.y, extent.hi.y)};
        }
        for (const auto& blocker : blockers) {
            if (domain.empty())
                return;
            if (!swept.intersect(blocker).empty())
                remove_rectangle(domain, point, blocker);
        }
    }
}

static bool contains_angle(const Angles& domain, double yaw) {
    const double a = wrap_angle_0_2pi(yaw);
    return any_of(domain.begin(), domain.end(), [&](Range r) {
        return (a >= r.first - 1e-9 && a <= r.second + 1e-9) || (a < 1e-9 && r.second >= pi2 - 1e-9);
    });
}

// Restrict translations to the finite features before testing their contact
// equation on the rail. For two circles, their tangent point is affine in the
// translation at any exact root, so both arc bounds can constrain the rail.
static bool finite_slide(Range& domain, const Relation& r, const Feature& m, const Feature& f, Rotation turn,
                         Vec2 offset, Vec2 direction) {
    const auto restrict = [&](double base, double rate, double lo, double hi) {
        if (abs(rate) <= 1e-14) {
            const auto [a, b] = minmax({base + rate * domain.first, base + rate * domain.second});
            return a <= hi && b >= lo;
        }
        const auto [a, b] = minmax({(lo - base) / rate, (hi - base) / rate});
        domain.first = max(domain.first, a);
        domain.second = min(domain.second, b);
        return domain.first <= domain.second;
    };
    const auto segment = [&](Vec2 p, Vec2 velocity, const LineContact& line) {
        const Vec2 edge = line.p1 - line.p0;
        const double length = len2(edge);
        if (length <= geometric_epsilon)
            return false;
        const Vec2 tangent = edge / length;
        return restrict(dot2(tangent, p - line.p0), dot2(tangent, velocity), -margin, length + margin);
    };
    if (r.kind == Kind::arc_line) {
        const Vec2 radial = f.line->normal * (-m.side);
        if (!contact_events::within_arc(m, unrotate_vec2(radial, turn.c, turn.s)))
            return false;
        return segment(offset + turn.apply(m.center) + radial * m.radius, direction, *f.line);
    }
    const Vec2 reverse = unrotate_vec2(direction * -1., turn.c, turn.s);
    if (r.kind == Kind::line_arc) {
        const Vec2 radial = turn.apply(m.line->normal) * (-f.side);
        if (!contact_events::within_arc(f, radial))
            return false;
        const Vec2 p = unrotate_vec2(f.center + radial * f.radius - offset, turn.c, turn.s);
        return segment(p, reverse, *m.line);
    }
    if (r.kind == Kind::line_line) {
        const Vec2 a = offset + turn.apply(m.line->p0), b = offset + turn.apply(m.line->p1);
        const Vec2 normal = f.line->normal;
        const double ga = dot2(normal, a) - f.line->offset, gb = dot2(normal, b) - f.line->offset;
        if (abs(ga - gb) > 2e-6 + 1e-9)
            return segment(ga < gb ? a : b, direction, *f.line);
        const Vec2 tangent = perp_left(normal);
        const auto [lo, hi] = minmax({dot2(tangent, a), dot2(tangent, b)});
        const auto [left, right] = minmax({dot2(tangent, f.line->p0), dot2(tangent, f.line->p1)});
        return restrict(0., dot2(tangent, direction), left - hi - margin, right - lo + margin);
    }
    const Vec2 delta = f.center - offset - turn.apply(m.center);
    const double k = m.radius / r.signed_radius;
    const Vec2 local = m.center + unrotate_vec2(delta, turn.c, turn.s) * k;
    const Vec2 world = f.center + delta * (k - 1.);
    // valid_contact accepts a small radius residual. Account for its
    // amplification at the tangent point near concentric arcs.
    const double local_slack = margin * (1. + abs(k)) + 2e-7 * m.radius;
    const double world_slack = margin * (1. + abs(k - 1.)) + 2e-7 * f.radius;
    return restrict(local.x, reverse.x * k, m.lo.x - local_slack, m.hi.x + local_slack) && restrict(
        local.y, reverse.y * k, m.lo.y - local_slack,
        m.hi.y + local_slack) && restrict(world.x, -direction.x * (k - 1.), f.lo.x - world_slack,
                                          f.hi.x + world_slack) && restrict(world.y, -direction.y * (k - 1.),
                                                                            f.lo.y - world_slack,
                                                                            f.hi.y + world_slack);
}

} // namespace contact_paths
