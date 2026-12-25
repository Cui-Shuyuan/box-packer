// Placements, contact reports and canonical search states.
#include "state.hpp"

#include "core/hash.hpp"
#include "core/geometry_ops.hpp"
#include "input/contact_model.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace std;

double um2mm(int64_t u) {
    return (double)u / (double)UM_PER_MM;
}
int64_t mm2um(double mm) {
    return (int64_t)llround(mm * (double)UM_PER_MM);
}
const OrientedShape& oriented_of(const Problem& pb, const Placement& p) {
    return pb.parts[p.type].versions[p.version].orientations[p.orient];
}
Poly world_footprint(const OrientedShape& o, const Placement& p) {
    const double x = um2mm(p.x_um), y = um2mm(p.y_um);
    if (o.footprint.curve) {
        auto profile = curve_geom::translate_profile(*o.footprint.curve, {x, y});
        return make_poly_from_curve(profile, g_curve_mesh_tolerance_mm);
    }
    Poly out;
    out.outer.reserve(o.footprint.outer.size());
    for (auto& q : o.footprint.outer)
        out.outer.push_back({q.x + x, q.y + y});
    for (auto& h : o.footprint.holes) {
        vector<Vec2> hh;
        hh.reserve(h.size());
        for (auto& q : h)
            hh.push_back({q.x + x, q.y + y});
        out.holes.push_back(move(hh));
    }
    return out;
}
double oriented_volume(const OrientedShape& o) {
    return poly_area_abs(o.footprint) * o.height;
}
vector<Vec2> sample_inside_footprint(const Poly& p, int maxn) {
    vector<Vec2> out;
    auto push_unique = [&](Vec2 q) {
        for (auto& r : out)
            if (dist2(q, r) < 1e-7)
                return;
        out.push_back(q);
    };
    // First try a 9x9 lattice over the bounding box; this is sampling of the face,
    // not a collision grid.  It is used only to obtain contact witnesses.
    double minx = 1e300, miny = 1e300, maxx = -1e300, maxy = -1e300;
    for (auto& q : p.outer) {
        minx = min(minx, q.x);
        miny = min(miny, q.y);
        maxx = max(maxx, q.x);
        maxy = max(maxy, q.y);
    }
    for (int i = 1; i <= 7 && (int)out.size() < maxn; ++i)
        for (int j = 1; j <= 7 && (int)out.size() < maxn; ++j) {
            Vec2 q(minx + (maxx - minx) * i / 8.0, miny + (maxy - miny) * j / 8.0);
            if (point_in_poly(q, p, 1e-9) > 0)
                push_unique(q);
        }
    if (out.empty())
        for (auto& q : p.outer)
            if (point_in_poly(q, p, 1e-9) >= 0) {
                push_unique(q);
                break;
            }
    return out;
}

static void add_contact(vector<ContactEvent>& ev, const string& a, const string& b, vector<Vec3> pts) {
    // Deduplicate points within this event.
    vector<Vec3> q;
    for (auto& p : pts) {
        bool dup = false;
        for (auto& r : q)
            if (dist3(p, r) <= 1e-5) {
                dup = true;
                break;
            }
        if (!dup)
            q.push_back(p);
    }
    if (q.empty())
        return;
    ev.push_back({a, b, move(q)});
}
static vector<Vec2> collect_face_overlap_points(const Poly& A, const Poly& B, double tol) {
    if (A.curve || B.curve)
        return curve_face_overlap_witnesses(A, B, tol);
    vector<Vec2> pts;
    auto add = [&](Vec2 q) {
        for (auto& r : pts)
            if (dist2(q, r) <= tol * 0.25 + 1e-6)
                return;
        pts.push_back(q);
    };
    for (auto& q : A.outer)
        if (point_in_poly(q, B, tol) >= 0)
            add(q);
    for (auto& h : A.holes)
        for (auto& q : h)
            if (point_in_poly(q, B, tol) >= 0)
                add(q);
    for (auto& q : B.outer)
        if (point_in_poly(q, A, tol) >= 0)
            add(q);
    for (auto& h : B.holes)
        for (auto& q : h)
            if (point_in_poly(q, A, tol) >= 0)
                add(q);
    auto ea = all_edges(A), eb = all_edges(B);
    for (auto& [a, b] : ea)
        for (auto& [c, d] : eb) {
            Vec2 q;
            if (segments_touch(a, b, c, d, tol, &q))
                add(q);
        }
    if (pts.size() < 2) {
        auto s = sample_inside_footprint(A, 16);
        for (auto& q : s)
            if (point_in_poly(q, B, tol) >= 0)
                add(q);
    }
    if (pts.size() < 2) {
        auto s = sample_inside_footprint(B, 16);
        for (auto& q : s)
            if (point_in_poly(q, A, tol) >= 0)
                add(q);
    }
    return pts;
}

vector<BoxWall> box_walls(const Problem& pb) {
    return {{{1, 0}, {0, 0}, "box:x0"},
            {{-1, 0}, {pb.boxL, 0}, "box:xL"},
            {{0, 1}, {0, 0}, "box:y0"},
            {{0, -1}, {0, pb.boxW}, "box:yL"}};
}
vector<Vec3> points_on_vertical_overlap(const Vec2& nA, const Vec2& segA0, const Vec2& segA1,
                                        const Vec2& segB0, const Vec2& segB1, double zA0, double zA1,
                                        double zB0, double zB1, const Vec2& posA, const Vec2& posB,
                                        double tol) {
    Vec2 t = perp_left(nA); // any tangent
    double a0 = dot2(segA0 + posA, t), a1 = dot2(segA1 + posA, t);
    if (a0 > a1)
        swap(a0, a1);
    double b0 = dot2(segB0 + posB, t), b1 = dot2(segB1 + posB, t);
    if (b0 > b1)
        swap(b0, b1);
    double lo = max(a0, b0), hi = min(a1, b1);
    if (lo > hi + tol)
        return {};
    double zlo = max(zA0, zB0), zhi = min(zA1, zB1);
    if (zlo > zhi + tol)
        return {};
    vector<Vec3> out;
    // Recover a 3D point on A's line.  SegA0 world is a point on the line.
    Vec2 p0 = segA0 + posA;
    double base = dot2(p0, t);
    auto point_at = [&](double tang, double z) {
        Vec2 xy = p0 + t * (tang - base);
        return Vec3{xy.x, xy.y, z};
    };
    double tm = 0.5 * (lo + hi), zm = 0.5 * (zlo + zhi);
    out.push_back(point_at(tm, zm));
    if (hi - lo > max(tol * 0.5, 1e-4)) {
        out.push_back(point_at(lo + 1e-6, zm));
        out.push_back(point_at(hi - 1e-6, zm));
    }
    if (zhi - zlo > max(tol * 0.5, 1e-4)) {
        out.push_back(point_at(tm, zlo + 1e-6));
        out.push_back(point_at(tm, zhi - 1e-6));
    }
    return out;
}
ContactReport evaluate_contacts(const Problem& pb, const Placement& p, const vector<Placement>& prior,
                                const SearchConfig& cfg) {
    ContactReport rep;
    const auto& o = oriented_of(pb, p);
    Poly PF = world_footprint(o, p);
    double pz0 = um2mm(p.z_um), pz1 = pz0 + o.height;
    double tol = cfg.contact_tol_mm;
    Vec2 ppos{um2mm(p.x_um), um2mm(p.y_um)};
    // Game-box floor.
    if (fabs(pz0) <= tol) {
        auto ins = sample_inside_footprint(PF, 5);
        vector<Vec3> pts;
        for (auto& q : ins)
            pts.push_back({q.x, q.y, pz0});
        add_contact(rep.events, "part:" + to_string(p.type) + ":f0", "box:bottom", pts);
    }
    // Game-box side walls.
    for (auto& w : box_walls(pb)) {
        for (size_t fi = 0; fi < o.sides.size(); ++fi) {
            const auto& sf = o.sides[fi];
            if (dot2(sf.normal, w.inward) > -0.9995)
                continue;
            // Target wall line expressed with the new face's normal.
            double target = dot2(sf.normal, w.point);
            double actual = sf.offset + dot2(sf.normal, ppos);
            if (fabs(actual - target) > tol)
                continue;
            Vec2 a = sf.a + ppos, b = sf.b + ppos;
            // Use a long interval for the wall and clamp candidate contact points to the wall extent.
            double zlo = max(pz0, 0.0), zhi = min(pz1, pb.zmax);
            if (zlo > zhi + tol)
                continue;
            Vec2 t = perp_left(sf.normal);
            double u0 = dot2(a, t), u1 = dot2(b, t);
            if (u0 > u1)
                swap(u0, u1);
            double umid = 0.5 * (u0 + u1), zm = 0.5 * (zlo + zhi);
            Vec2 xy = a + t * (umid - dot2(a, t));
            if (xy.x >= -tol && xy.x <= pb.boxL + tol && xy.y >= -tol && xy.y <= pb.boxW + tol) {
                vector<Vec3> pts{{xy.x, xy.y, zm}};
                if (zhi - zlo > 1e-4) {
                    pts.push_back({xy.x, xy.y, zlo + 1e-6});
                    pts.push_back({xy.x, xy.y, zhi - 1e-6});
                }
                add_contact(rep.events, "part:" + to_string(p.type) + ":f" + to_string(2 + fi), w.id, pts);
            }
        }
    }
    // Existing parts.
    for (size_t qi = 0; qi < prior.size(); ++qi) {
        const auto& q = prior[qi];
        const auto& qo = oriented_of(pb, q);
        Poly QF = world_footprint(qo, q);
        double qz0 = um2mm(q.z_um), qz1 = qz0 + qo.height;
        Vec2 qpos{um2mm(q.x_um), um2mm(q.y_um)};
        double pgapx = max({ppos.x - (qpos.x + qo.bboxW), qpos.x - (ppos.x + o.bboxW), 0.0});
        double pgapy = max({ppos.y - (qpos.y + qo.bboxD), qpos.y - (ppos.y + o.bboxD), 0.0});
        double pgapz = max({pz0 - qz1, qz0 - pz1, 0.0});
        if (max({pgapx, pgapy, pgapz}) > tol)
            continue;
        string qp = "part:" + to_string(q.type) + "@" + to_string(qi) + ":f";
        string pp = "part:" + to_string(p.type) + ":f";
        // horizontal-horizontal pair: p bottom on q top
        if (fabs(pz0 - qz1) <= tol) {
            auto xy = collect_face_overlap_points(PF, QF, tol);
            vector<Vec3> pts;
            for (auto& r : xy)
                pts.push_back({r.x, r.y, pz0});
            add_contact(rep.events, pp + "0", qp + "1", pts);
        }
        // p top on q bottom
        if (fabs(pz1 - qz0) <= tol) {
            auto xy = collect_face_overlap_points(PF, QF, tol);
            vector<Vec3> pts;
            for (auto& r : xy)
                pts.push_back({r.x, r.y, pz1});
            add_contact(rep.events, pp + "1", qp + "0", pts);
        }
        // vertical-vertical faces, using opposite-normal angle buckets so big
        // photo contours do not require O(nP*nQ) face-pair scans.
        for (size_t fi = 0; fi < o.sides.size(); ++fi) {
            const auto& a = o.sides[fi];
            int target = (normal_bucket_index(a.normal) + NORMAL_BUCKETS / 2) % NORMAL_BUCKETS;
            for (int off = -4; off <= 4; ++off) {
                int key = (target + off + NORMAL_BUCKETS) % NORMAL_BUCKETS;
                auto itb = qo.side_normal_buckets.find(key);
                if (itb == qo.side_normal_buckets.end())
                    continue;
                for (size_t gi : itb->second) {
                    const auto& b = qo.sides[gi];
                    if (dot2(a.normal, b.normal) > -0.9995)
                        continue;
                    double planeA = a.offset + dot2(a.normal, ppos);
                    Vec2 targetPoint = b.a + qpos;
                    double planeBTarget = dot2(a.normal, targetPoint);
                    if (fabs(planeA - planeBTarget) > tol)
                        continue;
                    auto pts = points_on_vertical_overlap(a.normal, a.a, a.b, b.a, b.b, pz0, pz1, qz0, qz1,
                                                          ppos, qpos, tol);
                    add_contact(rep.events, pp + to_string(2 + fi), qp + to_string(2 + gi), pts);
                }
            }
        }
        // p vertical side vs q horizontal faces
        for (size_t fi = 0; fi < o.sides.size(); ++fi) {
            const auto& sf = o.sides[fi];
            Vec2 a = sf.a + ppos, b = sf.b + ppos;
            for (int side = 0; side < 2; ++side) {
                double hz = side ? qz1 : qz0;
                if (hz < pz0 - tol || hz > pz1 + tol)
                    continue;
                // segment-vs-footprint closure
                vector<Vec2> hits = line_poly_contact_points(a, b, QF, tol);
                vector<Vec3> pts;
                for (auto& r : hits)
                    pts.push_back({r.x, r.y, hz});
                add_contact(rep.events, pp + to_string(2 + fi), qp + to_string(side ? 1 : 0), pts);
            }
        }
        // p horizontal faces vs q vertical sides
        for (size_t gi = 0; gi < qo.sides.size(); ++gi) {
            const auto& sf = qo.sides[gi];
            Vec2 a = sf.a + qpos, b = sf.b + qpos;
            for (int side = 0; side < 2; ++side) {
                double hz = side ? pz1 : pz0;
                if (hz < qz0 - tol || hz > qz1 + tol)
                    continue;
                vector<Vec2> hits = line_poly_contact_points(a, b, PF, tol);
                vector<Vec3> pts;
                for (auto& r : hits)
                    pts.push_back({r.x, r.y, hz});
                add_contact(rep.events, pp + to_string(side ? 1 : 0), qp + to_string(2 + gi), pts);
            }
        }
    }
    // Only the external/target face counts toward the "two different boundary
    // faces" rule.  The new part's own face is not a second environmental face.
    set<string> faces;
    for (auto& e : rep.events) {
        faces.insert(e.faceB);
    }
    rep.uniqueFaces = (int)faces.size();
    vector<Vec3> distinct;
    double pe = cfg.point_distinct_eps_mm;
    for (auto& e : rep.events)
        for (auto& p : e.points) {
            bool dup = false;
            for (auto& q : distinct)
                if (dist3(p, q) <= pe) {
                    dup = true;
                    break;
                }
            if (!dup)
                distinct.push_back(p);
        }
    rep.uniquePoints = (int)distinct.size();
    rep.satisfied = rep.uniqueFaces >= 2 && rep.uniquePoints >= 2;
    return rep;
}
bool placements_collide(const Problem& pb, const Placement& a, const Placement& b, double eps) {
    const auto& oa = oriented_of(pb, a);
    const auto& ob = oriented_of(pb, b);
    double ax = um2mm(a.x_um), ay = um2mm(a.y_um), az0 = um2mm(a.z_um), az1 = az0 + oa.height;
    double bx = um2mm(b.x_um), by = um2mm(b.y_um), bz0 = um2mm(b.z_um), bz1 = bz0 + ob.height;
    if (ax + oa.bboxW <= bx + 1e-9 || bx + ob.bboxW <= ax + 1e-9 || ay + oa.bboxD <= by + 1e-9 ||
        by + ob.bboxD <= ay + 1e-9)
        return false;
    double ov = min(az1, bz1) - max(az0, bz0);
    if (ov <= eps)
        return false;
    Poly A = world_footprint(oa, a), B = world_footprint(ob, b);
    return footprint_overlap_positive(A, B, 1e-7);
}
bool placement_in_bounds(const Problem& pb, const Placement& p, double tol) {
    const auto& o = oriented_of(pb, p);
    double x0 = um2mm(p.x_um), y0 = um2mm(p.y_um), z0 = um2mm(p.z_um);
    if (x0 < -tol || y0 < -tol || z0 < -tol)
        return false;
    if (x0 + o.bboxW > pb.boxL + tol || y0 + o.bboxD > pb.boxW + tol || z0 + o.height > pb.zmax + tol)
        return false;
    return true;
}
bool height_allowed(const Problem& pb, double top_z) {
    return top_z <= pb.zmax + 1e-9;
}

// State is a canonical graph node.  Placements are sorted for the key; witness keeps
// one valid insertion order so final contact validation does not have to guess an order.

static string pack_i64(int64_t v) {
    string s(8, '\0');
    uint64_t u = (uint64_t)v;
    for (int i = 0; i < 8; ++i)
        s[i] = (char)((u >> (8 * i)) & 0xff);
    return s;
}
string pack_i32(int32_t v) {
    string s(4, '\0');
    uint32_t u = (uint32_t)v;
    for (int i = 0; i < 4; ++i)
        s[i] = (char)((u >> (8 * i)) & 0xff);
    return s;
}
static void update_state_cache(const Problem& pb, State& s) {
    s.max_top = 0;
    s.placed_volume = 0;
    for (auto& p : s.placements) {
        const auto& o = oriented_of(pb, p);
        s.max_top = max(s.max_top, um2mm(p.z_um) + o.height);
        s.placed_volume += oriented_volume(o);
    }
    // Prefer low top, then more placed volume; phase progress comes first.
    s.score =
        (double)s.phase * 1e9 - s.max_top * 1e3 + s.placed_volume * 1e-3 + (double)s.placements.size() * 1e-6;
}
void rebuild_state_key(const Problem& pb, State& s) {
    // Sort placements into canonical geometry order.  The witness is intentionally not sorted.
    sort(s.placements.begin(), s.placements.end());
    string k;
    for (auto& p : s.placements) {
        k += "T" + to_string(p.type) + "V" + to_string(p.version) + "O" + to_string(p.orient);
        k += pack_i64(p.x_um);
        k += pack_i64(p.y_um);
        k += pack_i64(p.z_um);
    }
    k += "|R";
    for (int r : s.remaining)
        k += to_string(r) + ",";
    k += "|P" + to_string(s.phase);
    s.key = move(k);
    s.hash = fnv1a64(s.key);
    int ph = s.phase;
    while (ph < 3) {
        bool any = false;
        for (size_t i = 0; i < pb.parts.size(); ++i)
            if (pb.parts[i].phase == ph && s.remaining[i] > 0) {
                any = true;
                break;
            }
        if (any)
            break;
        ++ph;
    }
    if (ph != s.phase) {
        s.phase = ph; // If phase advanced, include it in the key too.
        s.key += "A" + to_string(s.phase);
        s.hash = fnv1a64(s.key);
    }
    update_state_cache(pb, s);
}
State make_start_state(const Problem& pb) {
    State s;
    s.remaining.resize(pb.parts.size());
    for (size_t i = 0; i < pb.parts.size(); ++i)
        s.remaining[i] = pb.parts[i].quantity;
    s.phase = 3;
    for (int ph = 0; ph < 3; ++ph) {
        for (size_t i = 0; i < pb.parts.size(); ++i)
            if (pb.parts[i].phase == ph && s.remaining[i] > 0) {
                s.phase = ph;
                goto done;
            }
    }
done:
    rebuild_state_key(pb, s);
    return s;
}
State make_child_state(const Problem& pb, const State& parent, const Placement& p) {
    State s;
    s.placements = parent.placements;
    s.placements.push_back(p);
    s.witness = parent.witness;
    s.witness.push_back(p);
    s.remaining = parent.remaining;
    if (p.type < 0 || p.type >= (int)s.remaining.size() || s.remaining[p.type] <= 0)
        throw runtime_error("INTERNAL: invalid child part type");
    --s.remaining[p.type];
    int ph = parent.phase;
    while (ph < 3) {
        bool any = false;
        for (size_t i = 0; i < pb.parts.size(); ++i)
            if (pb.parts[i].phase == ph && s.remaining[i] > 0) {
                any = true;
                break;
            }
        if (any)
            break;
        ++ph;
    }
    s.phase = ph;
    rebuild_state_key(pb, s);
    return s;
}
bool state_complete(const State& s) {
    return s.phase >= 3;
}

State state_from_witness(const Problem& pb, const vector<Placement>& witness) {
    State s;
    s.witness = witness;
    s.placements = witness;
    s.remaining.resize(pb.parts.size());
    for (size_t i = 0; i < pb.parts.size(); ++i)
        s.remaining[i] = pb.parts[i].quantity;
    for (auto& p : witness) {
        if (p.type < 0 || p.type >= (int)s.remaining.size() || s.remaining[p.type] <= 0)
            throw runtime_error("invalid witness placement count");
        --s.remaining[p.type];
    }
    s.phase = 3;
    for (int ph = 0; ph < 3; ++ph) {
        bool any = false;
        for (size_t i = 0; i < pb.parts.size(); ++i)
            if (pb.parts[i].phase == ph && s.remaining[i] > 0) {
                any = true;
                break;
            }
        if (any) {
            s.phase = ph;
            break;
        }
    }
    rebuild_state_key(pb, s);
    return s;
}
