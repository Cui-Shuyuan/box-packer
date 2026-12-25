// Typed line/arc contact primitives, side faces and planar contact loci.
#include "contact_model.hpp"

#include <algorithm>
#include <cmath>
#include <variant>
#include <vector>

using namespace std;

double wrap_angle_0_2pi(double a) {
    const double two_pi = 2.0 * PI;
    a = fmod(a, two_pi);
    if (a < 0)
        a += two_pi;
    return a;
}
bool angle_on_arc(double angle, const ArcContact& arc, double angular_slack) {
    const double span = fabs(arc.sweep);
    if (span >= 2.0 * PI - 1e-7)
        return true;
    if (span <= 1e-12)
        return false;
    if (arc.sweep >= 0)
        return wrap_angle_0_2pi(angle - arc.start_angle) <= span + angular_slack;
    return wrap_angle_0_2pi(arc.start_angle - angle) <= span + angular_slack;
}
pair<Vec2, Vec2> contact_primitive_bounds(const ContactPrimitive& primitive) {
    Vec2 lo{1e300, 1e300}, hi{-1e300, -1e300};
    auto add = [&](Vec2 q) {
        lo.x = min(lo.x, q.x);
        lo.y = min(lo.y, q.y);
        hi.x = max(hi.x, q.x);
        hi.y = max(hi.y, q.y);
    };
    visit(
        [&](const auto& contact) {
            using T = decay_t<decltype(contact)>;
            if constexpr (is_same_v<T, LineContact>) {
                add(contact.p0);
                add(contact.p1);
            } else if constexpr (is_same_v<T, ArcContact>) {
                auto add_angle = [&](double angle) {
                    add(contact.center + Vec2{cos(angle), sin(angle)} * contact.radius);
                };
                add_angle(contact.start_angle);
                add_angle(contact.start_angle + contact.sweep);
                for (double angle : {0.0, 0.5 * PI, PI, 1.5 * PI})
                    if (angle_on_arc(angle, contact))
                        add_angle(angle);
            } else {
                add(contact.center + Vec2{contact.radius, contact.radius});
                add(contact.center - Vec2{contact.radius, contact.radius});
            }
        },
        primitive);
    if (lo.x > hi.x)
        return {{0, 0}, {0, 0}};
    return {lo, hi};
}
ArcContact arc_normal_span(ArcContact arc) {
    if (arc.side < 0) {
        arc.start_angle += PI;
        arc.end_angle += PI;
    }
    return arc;
}
bool arc_normal_spans_can_oppose(const ArcContact& first, const ArcContact& second, double angular_slack) {
    const ArcContact a = arc_normal_span(first);
    ArcContact b = arc_normal_span(second);
    b.start_angle += PI;
    b.end_angle += PI;
    return angle_on_arc(wrap_angle_0_2pi(b.start_angle), a, angular_slack) ||
           angle_on_arc(wrap_angle_0_2pi(a.start_angle), b, angular_slack) ||
           angle_on_arc(wrap_angle_0_2pi(b.end_angle), a, angular_slack) ||
           angle_on_arc(wrap_angle_0_2pi(a.end_angle), b, angular_slack);
}
Vec2 rotate_vec2(Vec2 q, double c, double s) {
    return {c * q.x - s * q.y, s * q.x + c * q.y};
}
Vec2 unrotate_vec2(Vec2 q, double c, double s) {
    return {c * q.x + s * q.y, -s * q.x + c * q.y};
}
ContactPrimitive transform_contact(const ContactPrimitive& primitive, double c, double s, Vec2 origin) {
    return visit(
        [&](const auto& contact) -> ContactPrimitive {
            using T = decay_t<decltype(contact)>;
            if constexpr (is_same_v<T, LineContact>) {
                LineContact out = contact;
                out.p0 = rotate_vec2(out.p0, c, s) + origin;
                out.p1 = rotate_vec2(out.p1, c, s) + origin;
                out.normal = rotate_vec2(out.normal, c, s);
                out.offset = dot2(out.normal, out.p0);
                return out;
            } else if constexpr (is_same_v<T, ArcContact>) {
                ArcContact out = contact;
                out.center = rotate_vec2(out.center, c, s) + origin;
                const double turn = atan2(s, c);
                out.start_angle += turn;
                out.end_angle += turn;
                return out;
            } else {
                CircleContact out = contact;
                out.center = rotate_vec2(out.center, c, s) + origin;
                return out;
            }
        },
        primitive);
}

// A single algebraic contact constraint on the unknown translation t.
//   Line:   normal dot t = offset
//   Circle: |t-center| = radius
// Pair solving below is the common kernel for line-line, line-arc,
// arc-line, arc-arc, circle-line, circle-arc and circle-circle candidates.
vector<Vec2> solve_contact_loci(const ContactLocus& first, const ContactLocus& second) {
    vector<Vec2> out;
    const auto line_line = [&] {
        const double det = cross2(first.normal, second.normal);
        if (fabs(det) < 1e-10)
            return;
        out.push_back(Vec2{(first.offset * second.normal.y - first.normal.y * second.offset) / det,
                           (first.normal.x * second.offset - first.offset * second.normal.x) / det});
    };
    const auto line_circle = [&](const ContactLocus& line, const ContactLocus& circle) {
        Vec2 normal = line.normal;
        const double nl = len2(normal);
        if (nl <= GEOM_EPS)
            return;
        normal = normal / nl;
        const double signed_distance = dot2(normal, circle.center) - line.offset / nl;
        const double h2 = circle.radius * circle.radius - signed_distance * signed_distance;
        const Vec2 foot = circle.center - normal * signed_distance;
        const double tol = max(1e-8, 1e-7 * max(1.0, circle.radius));
        if (h2 < -tol)
            return;
        if (fabs(h2) <= tol) {
            out.push_back(foot);
            return;
        }
        const Vec2 tangent = perp_left(normal) * sqrt(max(0.0, h2));
        out.push_back(foot + tangent);
        out.push_back(foot - tangent);
    };
    if (first.kind == ContactLocus::Kind::Line && second.kind == ContactLocus::Kind::Line) {
        line_line();
    } else if (first.kind == ContactLocus::Kind::Line && second.kind == ContactLocus::Kind::Circle) {
        line_circle(first, second);
    } else if (first.kind == ContactLocus::Kind::Circle && second.kind == ContactLocus::Kind::Line) {
        line_circle(second, first);
    } else {
        const double dx = second.center.x - first.center.x, dy = second.center.y - first.center.y;
        const double distance = hypot(dx, dy);
        const double tol = max(1e-8, 1e-7 * max({1.0, first.radius, second.radius, distance}));
        if (distance <= tol)
            return out;
        const double along =
            (first.radius * first.radius - second.radius * second.radius + distance * distance) /
            (2.0 * distance);
        const double h2 = first.radius * first.radius - along * along;
        if (h2 < -tol)
            return out;
        const Vec2 direction{dx / distance, dy / distance};
        const Vec2 base = first.center + direction * along;
        if (fabs(h2) <= tol) {
            out.push_back(base);
            return out;
        }
        const Vec2 tangent = perp_left(direction) * sqrt(max(0.0, h2));
        out.push_back(base + tangent);
        out.push_back(base - tangent);
    }
    return out;
}

vector<SideFace> build_side_faces(const Poly& p) {
    vector<SideFace> out;
    auto append = [&](Vec2 a, Vec2 b) {
        Vec2 e = b - a;
        double l = len2(e);
        if (l < 1e-9)
            return;
        Vec2 nrm = perp_right(e) / l;
        double off = dot2(nrm, a);
        if (!out.empty()) {
            SideFace& f = out.back();
            if (dot2(f.normal, nrm) > 1 - 1e-9 && fabs(f.offset - off) <= 1e-7 && dist2(f.b, a) <= 1e-7) {
                f.b = b;
                return;
            }
        }
        out.push_back({nrm, a, b, off});
    };
    if (p.curve) {
        // Arc edges are not silently converted into chords. Typed line/arc
        // contacts are generated directly from the curve profile instead.
        auto process_ring = [&](const curve_geom::Ring& ring) {
            for (const auto& e : ring.edges)
                if (e.is_line())
                    append(e.a, e.b);
        };
        process_ring(p.curve->outer);
        for (const auto& h : p.curve->holes)
            process_ring(h);
    } else {
        auto process = [&](const vector<Vec2>& contour) {
            size_t n = contour.size();
            if (n < 3)
                return;
            for (size_t i = 0; i < n; ++i)
                append(contour[i], contour[(i + 1) % n]);
        };
        process(p.outer);
        for (auto& h : p.holes)
            process(h);
    }
    if (out.size() >= 2) {
        SideFace& f = out.front();
        SideFace& l = out.back();
        if (dot2(f.normal, l.normal) > 1 - 1e-9 && fabs(f.offset - l.offset) <= 1e-7 &&
            dist2(l.b, f.a) <= 1e-7) {
            l.b = f.b;
            out.erase(out.begin());
        }
    }
    return out;
}
