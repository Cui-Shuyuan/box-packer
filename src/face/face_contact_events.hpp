#pragma once

// Included inside namespace face_tiling, after the no-fit root solver.
namespace contact_events {

struct Rotation {
    double c = 1., s = 0.;
    Vec2 apply(Vec2 p) const {
        return rotate_vec2(p, c, s);
    }
};

static Rotation align(Vec2 from, Vec2 to) {
    return {dot2(from, to), cross2(from, to)};
}

struct Feature {
    const LineContact* line = nullptr;
    const ArcContact* arc = nullptr;
    Vec2 center{};
    double radius = 0.;
    int side = 1;
    Vec2 lo{}, hi{};
};

static Feature describe(const ContactPrimitive& primitive) {
    Feature feature;
    tie(feature.lo, feature.hi) = contact_primitive_bounds(primitive);
    visit(
        [&](const auto& part) {
            using T = decay_t<decltype(part)>;
            if constexpr (is_same_v<T, LineContact>)
                feature.line = &part;
            else {
                feature.center = part.center;
                feature.radius = part.radius;
                feature.side = part.side;
                if constexpr (is_same_v<T, ArcContact>)
                    feature.arc = &part;
            }
        },
        primitive);
    return feature;
}

enum class Kind { line_line, arc_line, line_arc, arc_arc };

struct Relation {
    size_t moving, fixed;
    Kind kind;
    // For the arc pair, keep the sign to recover the actual tangent point.
    double signed_radius = 0.;
};

static Relation relation(size_t i, size_t j, const Feature& m, const Feature& f) {
    if (m.line && f.line)
        return {i, j, Kind::line_line};
    if (f.line)
        return {i, j, Kind::arc_line, m.side * m.radius};
    if (m.line)
        return {i, j, Kind::line_arc, f.side * f.radius};
    return {i, j, Kind::arc_arc, m.radius + (m.side == f.side ? f.radius : -f.radius)};
}

static ContactLocus locus(const Relation& r, const Feature& m, const Feature& f, Rotation turn) {
    switch (r.kind) {
        case Kind::line_line: {
            const Vec2 n = f.line->normal;
            const double edge = min(dot2(n, turn.apply(m.line->p0)), dot2(n, turn.apply(m.line->p1)));
            return ContactLocus::line(n, f.line->offset - edge);
        }
        case Kind::arc_line: {
            const Vec2 n = f.line->normal;
            return ContactLocus::line(n, f.line->offset + r.signed_radius - dot2(n, turn.apply(m.center)));
        }
        case Kind::line_arc: {
            const Vec2 n = turn.apply(m.line->normal);
            return ContactLocus::line(n, dot2(n, f.center) - m.line->offset - r.signed_radius);
        }
        case Kind::arc_arc:
            return ContactLocus::circle(f.center - turn.apply(m.center), abs(r.signed_radius));
    }
    throw logic_error("unknown contact relation");
}

static bool within_segment(Vec2 p, const LineContact& line) {
    const Vec2 edge = line.p1 - line.p0;
    const double length = len2(edge);
    if (length <= geometric_epsilon)
        return false;
    const double along = dot2(p - line.p0, edge) / length;
    return along >= -1e-6 && along <= length + 1e-6;
}

static bool within_arc(const Feature& feature, Vec2 radial) {
    if (!feature.arc)
        return true;
    const auto& arc = *feature.arc;
    const double angle = atan2(radial.y, radial.x);
    return angle_on_arc(angle, arc, 1e-7) || abs(remainder(angle - arc.start_angle, 2 * PI)) <= 1e-7;
}

static double arc_line_gap(Vec2 center, double radius, int side, const LineContact& line) {
    // The normal points to the line's free side. Use the selected tangent
    // point, whose normal coordinate is the centre coordinate minus side*r.
    return dot2(line.normal, center) - line.offset - side * radius;
}

static double radial_gap(double centers, double tangency_radius, int moving_side) {
    return moving_side * copysign(1., tangency_radius) * (centers - abs(tangency_radius));
}

static bool valid_contact(const Relation& r, const Feature& m, const Feature& f, Rotation turn, Vec2 origin) {
    const auto equation = locus(r, m, f, turn);
    if (equation.kind == ContactLocus::Kind::Line &&
        abs(dot2(equation.normal, origin) - equation.offset) > 2e-6)
        return false;
    const auto local = [&](Vec2 p) {
        return unrotate_vec2(p - origin, turn.c, turn.s);
    };
    switch (r.kind) {
        case Kind::line_line: {
            const Vec2 a = origin + turn.apply(m.line->p0), b = origin + turn.apply(m.line->p1);
            const Vec2 n = f.line->normal;
            const double ga = dot2(n, a) - f.line->offset, gb = dot2(n, b) - f.line->offset;
            if (abs(ga - gb) <= 2e-6) {
                if (dot2(n, turn.apply(m.line->normal)) > -1 + 1e-8)
                    return false;
                const Vec2 tangent = perp_left(n);
                const auto moving = minmax({dot2(tangent, a), dot2(tangent, b)});
                const auto fixed = minmax({dot2(tangent, f.line->p0), dot2(tangent, f.line->p1)});
                return min(moving.second, fixed.second) >= max(moving.first, fixed.first) - 1e-6;
            }
            return within_segment(ga < gb ? a : b, *f.line);
        }
        case Kind::arc_line: {
            const Vec2 center = origin + turn.apply(m.center);
            const Vec2 radial = f.line->normal * (-m.side);
            return abs(arc_line_gap(center, m.radius, m.side, *f.line)) <= 2e-6 &&
                   within_arc(m, unrotate_vec2(radial, turn.c, turn.s)) &&
                   within_segment(center + radial * m.radius, *f.line);
        }
        case Kind::line_arc: {
            const Vec2 radial = turn.apply(m.line->normal) * (-f.side);
            return within_arc(f, radial) && within_segment(local(f.center + radial * f.radius), *m.line);
        }
        case Kind::arc_arc: {
            const Vec2 moving_center = origin + turn.apply(m.center);
            const Vec2 delta = f.center - moving_center;
            if (abs(r.signed_radius) <= geometric_epsilon ||
                abs(radial_gap(len2(delta), r.signed_radius, m.side)) > 2e-6)
                return false;
            const Vec2 radial = delta / r.signed_radius;
            const Vec2 other = moving_center + radial * m.radius - f.center;
            return within_arc(m, unrotate_vec2(radial, turn.c, turn.s)) && within_arc(f, other);
        }
    }
    return false;
}

using Polynomial = cavity_nofit::Polynomial;

static Polynomial add(Polynomial a, const Polynomial& b, long double factor = 1.) {
    a.resize(max(a.size(), b.size()), 0.);
    for (size_t i = 0; i < b.size(); ++i)
        a[i] += factor * b[i];
    return a;
}

static Polynomial multiply(const Polynomial& a, const Polynomial& b) {
    Polynomial product(a.size() + b.size() - 1, 0.);
    for (size_t i = 0; i < a.size(); ++i)
        for (size_t j = 0; j < b.size(); ++j)
            product[i + j] += a[i] * b[j];
    return product;
}

static Polynomial difference_of_products(const Polynomial& a, const Polynomial& b, const Polynomial& c,
                                         const Polynomial& d) {
    return add(multiply(a, b), multiply(c, d), -1.);
}

static vector<long double> event_roots(Polynomial poly) {
    const long double scale =
        accumulate(poly.begin(), poly.end(), 0.L,
                   [](long double total, long double term) { return max(total, abs(term)); });
    if (scale <= 0.)
        return {};
    // Suppress roundoff in absent leading terms, not nearby physical roots.
    const long double noise = scale * 64 * numeric_limits<long double>::epsilon();
    while (poly.size() > 1 && abs(poly.back()) <= noise)
        poly.pop_back();
    return cavity_nofit::roots(move(poly));
}

struct Equation {
    // Line: a*x+b*y=d. Circle: x*x+y*y-2*a*x-2*b*y+d=0.
    // Every coefficient is divided by the common 1+q*q, q=tan(yaw/2).
    Polynomial a, b, d;
    bool circle = false;
};

static Equation angular_equation(const Relation& r, const Feature& m, const Feature& f, int chart) {
    const long double sign = chart ? -1. : 1.;
    const auto constant = [](long double x) -> Polynomial {
        return {x, 0., x};
    };
    const auto trig = [&](long double c, long double s, long double k = 0.) -> Polynomial {
        return {k + sign * c, 2 * sign * s, k - sign * c};
    };
    switch (r.kind) {
        case Kind::arc_line: {
            const auto n = f.line->normal;
            return {constant(n.x), constant(n.y),
                    trig(-dot2(n, m.center), cross2(n, m.center), f.line->offset + r.signed_radius)};
        }
        case Kind::line_arc: {
            const auto n = m.line->normal;
            return {trig(n.x, -n.y), trig(n.y, n.x),
                    trig(dot2(n, f.center), cross2(n, f.center), -m.line->offset - r.signed_radius)};
        }
        case Kind::arc_arc: {
            const long double constant_term =
                dot2(m.center, m.center) + dot2(f.center, f.center) - r.signed_radius * r.signed_radius;
            return {trig(-m.center.x, m.center.y, f.center.x), trig(-m.center.y, -m.center.x, f.center.y),
                    trig(-2 * dot2(m.center, f.center), -2 * cross2(m.center, f.center), constant_term),
                    true};
        }
        case Kind::line_line:
            break;
    }
    throw logic_error("unlocked line contact passed to angular solver");
}

static Equation subtract_circles(const Equation& first, const Equation& base) {
    return {add(first.a, base.a, -1.), add(first.b, base.b, -1.), add(add({}, first.d, .5), base.d, -.5)};
}

static vector<Rotation> triple_rotations(const array<const Relation*, 3>& relations,
                                         const vector<Feature>& moving, const vector<Feature>& fixed) {
    vector<Rotation> rotations;
    for (int chart = 0; chart < 2; ++chart) {
        array<Equation, 3> eq;
        for (size_t i = 0; i < 3; ++i) {
            const auto& r = *relations[i];
            eq[i] = angular_equation(r, moving[r.moving], fixed[r.fixed], chart);
        }
        const auto circle = find_if(eq.begin(), eq.end(), [](const Equation& e) { return e.circle; });
        if (circle != eq.end())
            iter_swap(circle, eq.begin() + 2);
        const auto& base = eq[2];
        for (size_t i = 0; i < 2; ++i)
            if (eq[i].circle)
                eq[i] = subtract_circles(eq[i], base);
        const auto& a = eq[0];
        const auto& b = eq[1];
        auto det = difference_of_products(a.a, b.b, b.a, a.b);
        const auto x = difference_of_products(a.d, b.b, b.d, a.b);
        const auto y = difference_of_products(a.a, b.d, b.a, a.d);
        Polynomial closure;
        if (base.circle) {
            const auto squares = multiply(add(multiply(x, x), multiply(y, y)), {1., 0., 1.});
            const auto cross = add(multiply(base.a, x), multiply(base.b, y));
            closure = add(add(squares, multiply(cross, det), -2.), multiply(base.d, multiply(det, det)));
        } else {
            closure = add(add(multiply(base.a, x), multiply(base.b, y)), multiply(base.d, det), -1.);
        }
        auto roots = event_roots(move(closure));
        // At coincident constraints a different pair may still isolate the translation.
        auto singular = event_roots(move(det));
        roots.insert(roots.end(), singular.begin(), singular.end());
        const long double sign = chart ? -1. : 1.;
        for (const auto q : roots) {
            const long double d = 1 + q * q;
            Rotation rotation{static_cast<double>(sign * (1 - q * q) / d),
                              static_cast<double>(sign * 2 * q / d)};
            if (none_of(rotations.begin(), rotations.end(), [&](Rotation known) {
                    return abs(known.c - rotation.c) < 1e-11 && abs(known.s - rotation.s) < 1e-11;
                }))
                rotations.push_back(rotation);
        }
    }
    return rotations;
}

struct DistanceRange {
    double lo, hi;
};

static DistanceRange span_between(const Feature& a, const Feature& b) {
    const double x = max({0., a.lo.x - b.hi.x, b.lo.x - a.hi.x});
    const double y = max({0., a.lo.y - b.hi.y, b.lo.y - a.hi.y});
    const double far_x = max(abs(a.lo.x - b.hi.x), abs(a.hi.x - b.lo.x));
    const double far_y = max(abs(a.lo.y - b.hi.y), abs(a.hi.y - b.lo.y));
    return {hypot(x, y), hypot(far_x, far_y)};
}

class Catalog {
    // Catalogs are shared across workers. Lazy compatibility memoization is
    // therefore done with relaxed atomics; the result is monotone and writes
    // are idempotent.
    mutable unique_ptr<atomic<int8_t>[]> compatibility;

public:
    struct Lock {
        size_t relation;
        Rotation turn;
    };
    // Feature stores pointers into these owning primitive copies.  Keeping the
    // copies inside Catalog makes cached catalogs independent of the caller's
    // temporary fixed/moving vectors.
    vector<ContactPrimitive> moving_storage, fixed_storage;
    vector<Feature> moving, fixed;
    vector<Relation> relations;
    vector<Lock> locks;
    vector<size_t> curved;

    Catalog(const vector<ContactPrimitive>& local, const vector<ContactPrimitive>& obstacles,
            bool axis_aligned_box = false) {
        moving_storage = local;
        fixed_storage = obstacles;
        moving.reserve(moving_storage.size());
        fixed.reserve(fixed_storage.size());
        for (const auto& p : moving_storage)
            moving.push_back(describe(p));
        for (const auto& p : fixed_storage)
            fixed.push_back(describe(p));
        for (size_t i = 0; i < moving.size(); ++i)
            for (size_t j = 0; j < fixed.size(); ++j) {
                const auto& m = moving[i];
                const auto& f = fixed[j];
                const auto r = relation(i, j, m, f);
                if (r.kind == Kind::arc_arc && abs(r.signed_radius) <= geometric_epsilon)
                    continue;
                const auto id = relations.size();
                relations.push_back(r);
                if (axis_aligned_box) {
                    for (const auto& [c, s] : box_planar_headings) {
                        const Rotation turn{c, s};
                        const Vec2 normal = turn.apply(m.line->normal);
                        // A box corner may touch an oblique line without rotating the box.
                        const bool can_touch =
                            f.line ? dot2(normal, f.line->normal) < 0. : within_arc(f, normal * (-f.side));
                        if (can_touch)
                            locks.push_back({id, turn});
                    }
                    continue;
                }
                if (r.kind == Kind::line_line) {
                    locks.push_back({id, align(m.line->normal, f.line->normal * -1.)});
                    continue;
                }
                curved.push_back(id);
                // Reaching either endpoint of a finite arc is a contact event.
                if (r.kind == Kind::arc_line && m.arc) {
                    for (const double a : {m.arc->start_angle, m.arc->start_angle + m.arc->sweep})
                        locks.push_back({id, align({cos(a), sin(a)}, f.line->normal * (-m.side))});
                } else if (r.kind == Kind::line_arc && f.arc) {
                    for (const double a : {f.arc->start_angle, f.arc->start_angle + f.arc->sweep})
                        locks.push_back({id, align(m.line->normal, Vec2{cos(a), sin(a)} * (-f.side))});
                }
            }
        if (relations.size() <= 1024) {
            const size_t count = relations.size() * relations.size();
            compatibility = make_unique<atomic<int8_t>[]>(count);
            for (size_t i = 0; i < count; ++i)
                compatibility[i].store(-1, memory_order_relaxed);
        }
    }

    bool compatible(size_t i, size_t j) const {
        if (i > j)
            swap(i, j);
        atomic<int8_t>* cached = compatibility ? &compatibility[i * relations.size() + j] : nullptr;
        if (cached) {
            const int8_t value = cached->load(memory_order_relaxed);
            if (value >= 0)
                return value;
        }
        const auto& a = relations[i];
        const auto& b = relations[j];
        if (a.fixed == b.fixed)
            return false;
        const auto first = span_between(moving[a.moving], moving[b.moving]);
        const auto second = span_between(fixed[a.fixed], fixed[b.fixed]);
        const bool result = min(first.hi, second.hi) + 2e-6 >= max(first.lo, second.lo);
        if (cached)
            cached->store(result, memory_order_relaxed);
        return result;
    }

    size_t estimated_bytes() const {
        size_t bytes = sizeof(*this);
        bytes += moving_storage.capacity() * sizeof(ContactPrimitive);
        bytes += fixed_storage.capacity() * sizeof(ContactPrimitive);
        bytes += moving.capacity() * sizeof(Feature);
        bytes += fixed.capacity() * sizeof(Feature);
        bytes += relations.capacity() * sizeof(Relation);
        bytes += locks.capacity() * sizeof(Lock);
        bytes += curved.capacity() * sizeof(size_t);
        if (compatibility && relations.size() <= 1024)
            bytes += relations.size() * relations.size() * sizeof(atomic<int8_t>);
        return bytes;
    }

    bool shares_moving_center(size_t i, size_t j) const {
        const auto& a = moving[relations[i].moving];
        const auto& b = moving[relations[j].moving];
        return !a.line && !b.line && len2(a.center - b.center) < 1e-9;
    }

    template <class Emit, class AllowCenter>
    void center_boundary_events(size_t i, size_t j, Emit emit, AllowCenter allow_center) const {
        const array pair{&relations[i], &relations[j]};
        const auto center_locus = [&](const Relation& r) {
            const auto& f = fixed[r.fixed];
            return f.line ? ContactLocus::line(f.line->normal, f.line->offset + r.signed_radius)
                          : ContactLocus::circle(f.center, abs(r.signed_radius));
        };
        for (const Vec2 center : solve_contact_loci(center_locus(*pair[0]), center_locus(*pair[1]))) {
            if (!allow_center(center))
                continue;
            const Vec2 local_center = moving[pair[0]->moving].center;
            for (const auto* contact : pair) {
                const auto& m = moving[contact->moving];
                if (!m.arc)
                    continue;
                const auto& f = fixed[contact->fixed];
                const Vec2 radial =
                    f.line ? f.line->normal * (-m.side) : (f.center - center) / contact->signed_radius;
                for (const double angle : {m.arc->start_angle, m.arc->start_angle + m.arc->sweep}) {
                    const auto turn = align({cos(angle), sin(angle)}, radial);
                    const Vec2 origin = center - turn.apply(local_center);
                    if (all_of(pair.begin(), pair.end(), [&](const Relation* r) {
                            return valid_contact(*r, moving[r->moving], fixed[r->fixed], turn, origin);
                        }))
                        emit(turn, origin);
                }
            }
        }
    }

    template <class Emit> void center_boundary_events(size_t i, size_t j, Emit emit) const {
        center_boundary_events(i, j, emit, [](Vec2) { return true; });
    }

    template <class Emit>
    void at_rotation(const array<const Relation*, 3>& set, size_t count, Rotation turn, Emit emit) const {
        array<ContactLocus, 3> eq;
        for (size_t i = 0; i < count; ++i) {
            const auto& r = *set[i];
            eq[i] = locus(r, moving[r.moving], fixed[r.fixed], turn);
        }
        // The first independent pair determines all translations at this angle.
        for (size_t i = 0; i < count; ++i)
            for (size_t j = i + 1; j < count; ++j) {
                const auto& a = eq[i];
                const auto& b = eq[j];
                using L = ContactLocus::Kind;
                if (a.kind == L::Line && b.kind == L::Line && abs(cross2(a.normal, b.normal)) < 1e-9)
                    continue;
                if (a.kind == L::Circle && b.kind == L::Circle && len2(a.center - b.center) < 1e-7)
                    continue;
                for (const Vec2 origin : solve_contact_loci(a, b)) {
                    bool valid = true;
                    for (size_t k = 0; k < count && valid; ++k) {
                        const auto& r = *set[k];
                        valid = valid_contact(r, moving[r.moving], fixed[r.fixed], turn, origin);
                    }
                    if (valid)
                        emit(turn, origin);
                }
                return;
            }
    }
};

} // namespace contact_events
