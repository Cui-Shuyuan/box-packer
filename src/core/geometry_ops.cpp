// Shared polygon predicates and segment/contact geometry operations.
#include "geometry_ops.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

using namespace std;

void ensure_winding(vector<Vec2>& p, bool ccw) {
    if (p.size() < 3)
        return;
    bool isccw = signed_area(p) > 0;
    if (isccw != ccw)
        reverse(p.begin(), p.end());
}
vector<Vec2> clean_contour(const vector<Vec2>& in) {
    vector<Vec2> p;
    for (auto& q : in) {
        if (p.empty() || dist2(q, p.back()) > 1e-8)
            p.push_back(q);
    }
    if (p.size() > 1 && dist2(p.front(), p.back()) <= 1e-8)
        p.pop_back();
    bool changed = true;
    while (changed && p.size() >= 3) {
        changed = false;
        vector<Vec2> q;
        for (size_t i = 0; i < p.size(); ++i) {
            const Vec2 &a = p[(i + p.size() - 1) % p.size()], &b = p[i], &c = p[(i + 1) % p.size()];
            Vec2 ab = b - a, bc = c - b;
            if (fabs(cross2(ab, bc)) <= 1e-9 && dot2(ab, bc) >= 0) {
                changed = true;
                continue;
            }
            q.push_back(b);
        }
        if (q.size() < 3)
            break;
        p.swap(q);
    }
    return p;
}
void normalize_poly(Poly& p) {
    p.outer = clean_contour(p.outer);
    for (auto& h : p.holes)
        h = clean_contour(h);
    p.holes.erase(
        remove_if(p.holes.begin(), p.holes.end(), [](const vector<Vec2>& h) { return h.size() < 3; }),
        p.holes.end());
    double minx = 1e300, miny = 1e300, maxx = -1e300, maxy = -1e300;
    for (auto& q : p.outer) {
        minx = min(minx, q.x);
        miny = min(miny, q.y);
        maxx = max(maxx, q.x);
        maxy = max(maxy, q.y);
    }
    for (auto& h : p.holes)
        for (auto& q : h) {
            minx = min(minx, q.x);
            miny = min(miny, q.y);
            maxx = max(maxx, q.x);
            maxy = max(maxy, q.y);
        }
    if (!std::isfinite(minx) || maxx - minx < 1e-8 || maxy - miny < 1e-8)
        throw runtime_error("INVALID: degenerate polygon footprint");
    for (auto& q : p.outer) {
        q.x -= minx;
        q.y -= miny;
    }
    for (auto& h : p.holes)
        for (auto& q : h) {
            q.x -= minx;
            q.y -= miny;
        }
    ensure_winding(p.outer, true);
    for (auto& h : p.holes)
        ensure_winding(h, false);
    auto rot_min = [&](vector<Vec2>& v) {
        if (v.empty())
            return;
        size_t best = 0;
        for (size_t i = 1; i < v.size(); ++i) {
            if (v[i].x < v[best].x - 1e-10 || (fabs(v[i].x - v[best].x) <= 1e-10 && v[i].y < v[best].y))
                best = i;
        }
        rotate(v.begin(), v.begin() + best, v.end());
    };
    rot_min(p.outer);
    for (auto& h : p.holes)
        rot_min(h);
    sort(p.holes.begin(), p.holes.end(), [](const vector<Vec2>& a, const vector<Vec2>& b) {
        if (a.empty() || b.empty())
            return a.size() > b.size();
        if (fabs(a[0].x - b[0].x) > 1e-10)
            return a[0].x < b[0].x;
        return a[0].y < b[0].y;
    });
}
bool point_in_contour(const Vec2& p, const vector<Vec2>& poly, double tol, int* boundary) {
    bool in = false;
    int bd = 0;
    size_t n = poly.size();
    for (size_t i = 0; i < n; ++i) {
        Vec2 a = poly[i], b = poly[(i + 1) % n];
        Vec2 ab = b - a, ap = p - a;
        double cr = cross2(ab, ap), l = len2(ab);
        if (l > 0 && fabs(cr) / l <= tol && dot2(ap, ab) >= -tol && dot2(p - b, ab) <= tol) {
            bd = 1;
        }
        if (((a.y > p.y) != (b.y > p.y))) {
            double xint = a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
            if (xint > p.x)
                in = !in;
        }
    }
    if (boundary)
        *boundary = bd;
    return in;
}
// -1 outside, 0 on boundary, +1 strictly inside filled footprint (outer minus holes)
int point_in_poly(const Vec2& p, const Poly& poly, double tol) {
    if (poly.curve)
        return curve_geom::point_in_profile(*poly.curve, p, tol);
    int bo = 0;
    if (!point_in_contour(p, poly.outer, tol, &bo))
        return -1;
    if (bo)
        return 0;
    for (auto& h : poly.holes) {
        int bh = 0;
        bool hin = point_in_contour(p, h, tol, &bh);
        if (bh)
            return 0;
        if (hin)
            return -1;
    }
    return 1;
}
bool segments_touch(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d, double tol, Vec2* out);
vector<pair<Vec2, Vec2>> all_edges(const Poly& p);

static void add_unique_point(vector<Vec2>& pts, Vec2 q, double tol) {
    for (Vec2 r : pts)
        if (dist2(q, r) <= tol)
            return;
    pts.push_back(q);
}

vector<Vec2> line_poly_contact_points(Vec2 a, Vec2 b, const Poly& poly, double tol) {
    vector<Vec2> pts;
    if (poly.curve) {
        auto line = curve_geom::Edge::line(a, b);
        auto scan_ring = [&](const curve_geom::Ring& ring) {
            for (const auto& e : ring.edges) {
                auto hits = curve_geom::edge_intersections(line, e, tol);
                for (Vec2 q : hits)
                    add_unique_point(pts, q, tol);
            }
        };
        scan_ring(poly.curve->outer);
        for (const auto& h : poly.curve->holes)
            scan_ring(h);
    } else {
        for (const auto& e : all_edges(poly)) {
            Vec2 q;
            if (segments_touch(a, b, e.first, e.second, tol, &q))
                add_unique_point(pts, q, tol);
        }
    }
    if (pts.empty()) {
        if (point_in_poly(a, poly, tol) >= 0)
            add_unique_point(pts, a, tol);
        else if (point_in_poly(b, poly, tol) >= 0)
            add_unique_point(pts, b, tol);
    }
    return pts;
}

vector<Vec2> curve_face_overlap_witnesses(const Poly& A, const Poly& B, double tol) {
    vector<Vec2> pts;
    const auto& ca = effective_curve(A);
    const auto& cb = effective_curve(B);
    for (Vec2 q : curve_geom::profile_boundary_intersections(ca, cb, tol))
        add_unique_point(pts, q, tol);
    auto scan = [&](const curve_geom::Profile& source, const Poly& target) {
        auto scan_ring = [&](const curve_geom::Ring& ring) {
            for (const auto& e : ring.edges) {
                for (double t : {0.0, 0.25, 0.5, 0.75, 1.0}) {
                    Vec2 q = e.point(t);
                    if (point_in_poly(q, target, tol) >= 0)
                        add_unique_point(pts, q, tol);
                }
            }
        };
        scan_ring(source.outer);
        for (const auto& h : source.holes)
            scan_ring(h);
    };
    scan(ca, B);
    scan(cb, A);
    if (pts.size() < 2) {
        if (auto q = curve_geom::profile_interior_point(ca, tol))
            if (point_in_poly(*q, B, tol) >= 0)
                add_unique_point(pts, *q, tol);
        if (auto q = curve_geom::profile_interior_point(cb, tol))
            if (point_in_poly(*q, A, tol) >= 0)
                add_unique_point(pts, *q, tol);
    }
    return pts;
}

bool segments_proper_intersection(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d, Vec2* out) {
    Vec2 r = b - a, s = d - c;
    double den = cross2(r, s);
    if (fabs(den) < 1e-12)
        return false;
    Vec2 ac = c - a;
    double t = cross2(ac, s) / den, u = cross2(ac, r) / den;
    if (t > 1e-10 && t < 1 - 1e-10 && u > 1e-10 && u < 1 - 1e-10) {
        if (out)
            *out = a + r * t;
        return true;
    }
    return false;
}
bool segments_touch(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d, double tol, Vec2* out) {
    Vec2 r = b - a, s = d - c;
    double rl = len2(r), sl = len2(s);
    if (rl < tol && sl < tol) {
        if (dist2(a, c) <= tol) {
            if (out)
                *out = (a + c) * 0.5;
            return true;
        }
        return false;
    }
    if (rl < tol) {
        double u = dot2(a - c, s) / (sl * sl);
        if (u >= -tol / sl && u <= 1 + tol / sl) {
            Vec2 q = c + s * u;
            if (dist2(a, q) <= tol) {
                if (out)
                    *out = a;
                return true;
            }
        }
        return false;
    }
    if (sl < tol)
        return segments_touch(c, d, a, b, tol, out);
    double den = cross2(r, s);
    if (fabs(den) > 1e-12 * rl * sl) {
        Vec2 ac = c - a;
        double t = cross2(ac, s) / den, u = cross2(ac, r) / den;
        if (t >= -tol / rl && t <= 1 + tol / rl && u >= -tol / sl && u <= 1 + tol / sl) {
            if (out)
                *out = a + r * t;
            return true;
        }
        return false;
    }
    // Collinear: check projections onto r.
    double u0 = dot2(c - a, r) / (rl * rl), u1 = dot2(d - a, r) / (rl * rl);
    double lo = max(0.0, min(u0, u1)), hi = min(1.0, max(u0, u1));
    if (hi + tol / rl < lo)
        return false;
    // Ensure the lines are near each other (they are collinear only if c,d lie on line a-b).
    double d0 = fabs(cross2(r, c - a)) / rl, d1 = fabs(cross2(r, d - a)) / rl;
    if (min(d0, d1) > tol && max(d0, d1) > tol)
        return false;
    double mid = 0.5 * (lo + hi);
    if (out)
        *out = a + r * mid;
    return true;
}
vector<pair<Vec2, Vec2>> all_edges(const Poly& p) {
    vector<pair<Vec2, Vec2>> e;
    for (size_t i = 0; i < p.outer.size(); ++i)
        e.push_back({p.outer[i], p.outer[(i + 1) % p.outer.size()]});
    for (auto& h : p.holes)
        for (size_t i = 0; i < h.size(); ++i)
            e.push_back({h[i], h[(i + 1) % h.size()]});
    return e;
}
bool bbox_overlap2(const Poly& a, const Poly& b, double tol) {
    if (a.curve || b.curve) {
        const auto& ca = effective_curve(a);
        const auto& cb = effective_curve(b);
        return ca.bounds().overlaps(cb.bounds(), tol);
    }
    Vec2 amin{1e300, 1e300}, amax{-1e300, -1e300}, bmin{1e300, 1e300}, bmax{-1e300, -1e300};
    for (auto& q : a.outer) {
        amin.x = min(amin.x, q.x);
        amin.y = min(amin.y, q.y);
        amax.x = max(amax.x, q.x);
        amax.y = max(amax.y, q.y);
    }
    for (auto& q : b.outer) {
        bmin.x = min(bmin.x, q.x);
        bmin.y = min(bmin.y, q.y);
        bmax.x = max(bmax.x, q.x);
        bmax.y = max(bmax.y, q.y);
    }
    return amin.x <= bmax.x + tol && bmin.x <= amax.x + tol && amin.y <= bmax.y + tol &&
           bmin.y <= amax.y + tol;
}
// Filled-footprint intersection with positive area.  This is intentionally conservative
// for boundary-only contact: it returns false for a shared edge/point.
bool footprint_overlap_positive(const Poly& A, const Poly& B, double tol) {
    if (!bbox_overlap2(A, B, tol))
        return false;
    if (A.curve || B.curve)
        return curve_geom::profiles_overlap(effective_curve(A), effective_curve(B), tol);
    auto ea = all_edges(A), eb = all_edges(B);
    for (auto& [a, b] : ea)
        for (auto& [c, d] : eb) {
            Vec2 ip;
            if (segments_proper_intersection(a, b, c, d, &ip))
                return true;
            Vec2 r = b - a;
            double rl = len2(r);
            if (rl < 1e-9)
                continue;
            Vec2 n = perp_left(
                r); // interior side for CCW outer; for holes we also use edge orientation normalized by normalize_poly
            double nlen = len2(n);
            if (nlen > 0)
                n = n / nlen;
            // Collinear overlapping boundary: sample just inside A and test B.
            Vec2 dummy;
            if (segments_touch(a, b, c, d, tol, &dummy) &&
                fabs(cross2(r, d - c)) / (rl * max(1e-12, len2(d - c))) < 1e-7) {
                Vec2 sample = dummy + n * 1e-5;
                if (point_in_poly(sample, B, 1e-7) > 0)
                    return true;
                Vec2 r2 = d - c;
                Vec2 n2 = perp_left(r2);
                double l2 = len2(n2);
                if (l2 > 0)
                    n2 = n2 / l2;
                Vec2 sample2 = dummy + n2 * 1e-5;
                if (point_in_poly(sample2, A, 1e-7) > 0)
                    return true;
            }
        }
    for (auto& q : A.outer)
        if (point_in_poly(q, B, tol) > 0)
            return true;
    for (auto& h : A.holes)
        for (auto& q : h)
            if (point_in_poly(q, B, tol) > 0)
                return true;
    for (auto& q : B.outer)
        if (point_in_poly(q, A, tol) > 0)
            return true;
    for (auto& h : B.holes)
        for (auto& q : h)
            if (point_in_poly(q, A, tol) > 0)
                return true;
    return false;
}
