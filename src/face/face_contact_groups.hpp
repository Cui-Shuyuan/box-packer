#pragma once

// Included inside namespace face_tiling after the contact equation solver.
namespace contact_groups {

using contact_events::Feature;
using contact_events::Kind;
using contact_events::Relation;
using contact_events::Rotation;

// Only absorb floating-point roundoff in a rigid transform. Packing,
// fitting and contact tolerances have no role in flip equivalence.
static constexpr double flip_roundoff = 16. * numeric_limits<double>::epsilon();

struct FlipAlignment {
    Rotation turn;
    Vec2 from, to;

    bool maps(Vec2 a, Vec2 b) const {
        const double scale =
            max({1., abs(a.x), abs(a.y), abs(b.x), abs(b.y), abs(from.x), abs(from.y), abs(to.x), abs(to.y)});
        return len2(turn.apply(a - from) - (b - to)) <= flip_roundoff * scale;
    }
};

template <class T, class Match>
static bool same_members(const vector<T>& a, const vector<T>& b, Match matches) {
    if (a.size() != b.size())
        return false;
    vector<bool> used(b.size());
    for (const auto& item : a) {
        size_t i = 0;
        while (i < b.size() && (used[i] || !matches(item, b[i])))
            ++i;
        if (i == b.size())
            return false;
        used[i] = true;
    }
    return true;
}

static bool same_primitive(const ContourFeature& a, const ContourFeature& b, const FlipAlignment& rigid) {
    using Type = ContourFeature::Kind;
    if (a.kind != b.kind || a.candidate_anchor != b.candidate_anchor)
        return false;
    if (a.kind == Type::Line)
        return (rigid.maps(a.p0, b.p0) && rigid.maps(a.p1, b.p1)) ||
               (rigid.maps(a.p0, b.p1) && rigid.maps(a.p1, b.p0));
    if (a.kind != Type::Circle && a.kind != Type::Arc)
        return false;
    if (a.radius != b.radius || !rigid.maps(a.center, b.center))
        return false;
    if (a.kind == Type::Circle)
        return true;
    if (abs(a.sweep_deg) != abs(b.sweep_deg))
        return false;
    const auto radial = [](double degrees) {
        const double angle = remainder(degrees, 360.) * PI / 180.;
        return Vec2{cos(angle), sin(angle)};
    };
    const double start =
        signbit(a.sweep_deg) == signbit(b.sweep_deg) ? b.start_angle_deg : b.start_angle_deg + b.sweep_deg;
    return len2(rigid.turn.apply(radial(a.start_angle_deg)) - radial(start)) <= flip_roundoff;
}

// The flipped form already includes the mirror. Prove that a proper planar
// rotation and translation align both the collision geometry and the fitted
// primitives. A matching exterior alone says nothing about cutouts.
static inline bool same_fitted_form(const Form& original, const Form& flipped) {
    if (!original.contour_features || !flipped.contour_features || original.height != flipped.height)
        return false;
    const auto& a = original.poly.outer;
    const auto& b = flipped.poly.outer;
    if (a.size() != b.size() || a.size() < 3)
        return false;
    size_t axis = 0;
    for (size_t i = 1; i < a.size(); ++i)
        if (len2(a[i] - a[0]) > len2(a[axis] - a[0]))
            axis = i;
    if (!axis)
        return false;
    const Vec2 from = a[axis] - a[0];
    const double length = len2(from);
    for (size_t i = 0; i < b.size(); ++i) {
        const Vec2 to = b[(i + axis) % b.size()] - b[i];
        const double target_length = len2(to);
        if (target_length == 0. || abs(length - target_length) > flip_roundoff * max(length, target_length))
            continue;
        const FlipAlignment rigid{contact_events::align(from / length, to / target_length), a[0], b[i]};
        const auto same_ring = [&](const vector<Vec2>& p, const vector<Vec2>& q, size_t first) {
            for (size_t k = 0; k < p.size(); ++k)
                if (!rigid.maps(p[k], q[(first + k) % q.size()]))
                    return false;
            return true;
        };
        if (!same_ring(a, b, i))
            continue;
        const auto& front = *original.contour_features;
        const auto& back = *flipped.contour_features;
        if (front.holes.size() != original.poly.holes.size() ||
            back.holes.size() != flipped.poly.holes.size())
            continue;
        const auto same_features = [&](const auto& p, const auto& q) {
            return same_members(p, q,
                                [&](const auto& u, const auto& v) { return same_primitive(u, v, rigid); });
        };
        if (!same_features(front.outer, back.outer))
            continue;
        vector<bool> used(flipped.poly.holes.size());
        bool holes_match = original.poly.holes.size() == used.size();
        for (size_t h = 0; holes_match && h < original.poly.holes.size(); ++h) {
            const auto& p = original.poly.holes[h];
            holes_match = false;
            for (size_t j = 0; j < used.size() && !holes_match; ++j) {
                const auto& q = flipped.poly.holes[j];
                if (used[j] || p.size() != q.size())
                    continue;
                for (size_t first = 0; first < q.size(); ++first) {
                    if (!same_ring(p, q, first) || !same_features(front.holes[h], back.holes[j]))
                        continue;
                    used[j] = true;
                    holes_match = true;
                    break;
                }
            }
        }
        if (holes_match)
            return true;
    }
    return false;
}

// A line keeps its physical face ID. Arc spans sharing a centre on the
// same piece use one ID; their own span, radius and side still validate fit.
static vector<size_t> feature_ids(const vector<ContactPrimitive>& primitives) {
    map<pair<double, double>, size_t> centers;
    vector<size_t> ids;
    ids.reserve(primitives.size());
    for (size_t i = 0; i < primitives.size(); ++i) {
        const auto feature = contact_events::describe(primitives[i]);
        ids.push_back(feature.line
                          ? i
                          : centers.try_emplace(pair{feature.center.x, feature.center.y}, i).first->second);
    }
    return ids;
}

// An open gap follows the same sided contact as a zero gap. Project the
// prospective contact point onto the finite side before accepting it.
static optional<double> gap(const Relation& r, const Feature& m, const Feature& f, Rotation turn,
                            Vec2 origin) {
    using contact_events::within_arc;
    using contact_events::within_segment;
    const auto local = [&](Vec2 p) {
        return unrotate_vec2(p - origin, turn.c, turn.s);
    };
    if (r.kind == Kind::line_line) {
        const Vec2 n = f.line->normal;
        const Vec2 a = origin + turn.apply(m.line->p0), b = origin + turn.apply(m.line->p1);
        const double ga = dot2(n, a) - f.line->offset, gb = dot2(n, b) - f.line->offset;
        if (dot2(n, turn.apply(m.line->normal)) >= 0.)
            return nullopt;
        if (abs(ga - gb) <= 2e-6) {
            const Vec2 tangent = perp_left(n);
            const auto u = minmax({dot2(tangent, a), dot2(tangent, b)});
            const auto v = minmax({dot2(tangent, f.line->p0), dot2(tangent, f.line->p1)});
            if (min(u.second, v.second) < max(u.first, v.first) - 1e-6)
                return nullopt;
        } else if (!within_segment(ga < gb ? a : b, *f.line))
            return nullopt;
        return min(ga, gb);
    }
    if (r.kind == Kind::arc_line) {
        const Vec2 radial = f.line->normal * (-m.side);
        const Vec2 point = origin + turn.apply(m.center) + radial * m.radius;
        if (!within_arc(m, unrotate_vec2(radial, turn.c, turn.s)) || !within_segment(point, *f.line))
            return nullopt;
        return dot2(f.line->normal, point) - f.line->offset;
    }
    if (r.kind == Kind::line_arc) {
        const Vec2 radial = turn.apply(m.line->normal) * (-f.side);
        const Vec2 p = local(f.center + radial * f.radius);
        if (!within_arc(f, radial) || !within_segment(p, *m.line))
            return nullopt;
        return dot2(m.line->normal, p) - m.line->offset;
    }
    const Vec2 delta = f.center - origin - turn.apply(m.center);
    const double distance = len2(delta);
    if (distance <= geometric_epsilon)
        return nullopt;
    const Vec2 radial = delta * (copysign(1., r.signed_radius) / distance);
    if (!within_arc(m, unrotate_vec2(radial, turn.c, turn.s)) ||
        !within_arc(f, radial * (m.side == f.side ? -1. : 1.)))
        return nullopt;
    return contact_events::radial_gap(distance, r.signed_radius, m.side);
}

// The closest point on a collision-free slide is an interval boundary,
// a contact root or a distance extremum. Finite face/span ends add bounds.
static void slide_events(const Relation& r, const Feature& m, const Feature& f, Rotation turn, Vec2 offset,
                         Vec2 direction, vector<double>& out) {
    const auto q = contact_events::locus(r, m, f, turn);
    const auto finite_line = [&](Vec2 point, Vec2 velocity, Vec2 a, Vec2 b) {
        const Vec2 edge = b - a;
        const double rate = dot2(edge, velocity);
        if (abs(rate) < 1e-12)
            return;
        out.push_back(dot2(edge, a - point) / rate);
        out.push_back(dot2(edge, b - point) / rate);
    };
    const auto moving_segment = [&](Vec2 fixed_point) {
        finite_line(fixed_point, direction * -1., offset + turn.apply(m.line->p0),
                    offset + turn.apply(m.line->p1));
    };
    if (q.kind == ContactLocus::Kind::Line) {
        const double rate = dot2(q.normal, direction);
        if (abs(rate) >= 1e-12)
            out.push_back((q.offset - dot2(q.normal, offset)) / rate);
        switch (r.kind) {
            case Kind::line_line:
                for (Vec2 p : {m.line->p0, m.line->p1})
                    finite_line(offset + turn.apply(p), direction, f.line->p0, f.line->p1);
                moving_segment(f.line->p0);
                moving_segment(f.line->p1);
                break;
            case Kind::arc_line:
                finite_line(offset + turn.apply(m.center) - f.line->normal * r.signed_radius, direction,
                            f.line->p0, f.line->p1);
                break;
            case Kind::line_arc:
                moving_segment(f.center - turn.apply(m.line->normal) * r.signed_radius);
                break;
            case Kind::arc_arc:
                break;
        }
        return;
    }
    out.push_back(dot2(q.center - offset, direction));
    const Vec2 normal = perp_left(direction);
    for (const auto p : solve_contact_loci(ContactLocus::line(normal, dot2(normal, offset)), q))
        out.push_back(dot2(p - offset, direction));
    const auto arc_ends = [&](const ArcContact* arc, Rotation rotation) {
        if (!arc)
            return;
        for (double a : {arc->start_angle, arc->start_angle + arc->sweep}) {
            const Vec2 ray = rotation.apply({cos(a), sin(a)});
            const double det = cross2(direction, ray);
            if (abs(det) >= 1e-12)
                out.push_back(cross2(q.center - offset, ray) / det);
        }
    };
    arc_ends(m.arc, turn);
    arc_ends(f.arc, {});
}

using Number = tuple<size_t, size_t, int, int>;
using GroupKey = tuple<size_t, size_t, vector<Number>>;
using Score = tuple<int, double, double, double>;

static constexpr double contact_epsilon = 2e-6;

struct Representative {
    Score score;
    Tile tile;
    bool support_seeded = false;
};

using Support = pair<size_t, size_t>;

struct Workspace {
    map<GroupKey, Representative> groups;
    set<Support> resolved_supports;
    map<Support, pair<GroupKey, Representative>> fallbacks;
    set<vector<int64_t>> emitted;
};

} // namespace contact_groups
