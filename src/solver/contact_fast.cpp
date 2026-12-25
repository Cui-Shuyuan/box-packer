// Fast contact proof path used by candidate generation and validation tests.
#include "contact_fast.hpp"

#include "core/geometry_ops.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

using namespace std;

bool ContactProofAccumulator::add(std::uint64_t target_face, const std::vector<Vec3>& raw_points) {
    std::vector<Vec3> unique_raw;
    for (const auto& point : raw_points) {
        bool duplicate = false;
        for (const auto& prior : unique_raw)
            if (dist3(point, prior) <= 1e-5) {
                duplicate = true;
                break;
            }
        if (!duplicate)
            unique_raw.push_back(point);
    }
    if (unique_raw.empty())
        return false;
    ++events;
    if (!has_first) {
        has_first = true;
        first_face = target_face;
    } else if (target_face != first_face && !has_second) {
        has_second = true;
        second_face = target_face;
    }
    for (const auto& point : unique_raw) {
        ++points_examined;
        bool duplicate = false;
        for (const auto& prior : points)
            if (dist3(point, prior) <= point_distinct_eps) {
                duplicate = true;
                break;
            }
        if (!duplicate) {
            points.push_back(point);
            if (points.size() >= 2)
                break;
        }
    }
    return has_first && has_second && points.size() >= 2;
}

bool candidate_collides_cached(const OrientedShape& o, double z0, const Poly& candidateFootprint,
                               const CollisionAabbGrid& ctx, int qi, double eps) {
    const auto& qpoly = ctx.priorWorld[(size_t)qi];
    double qz0 = ctx.priorZ0[(size_t)qi], qz1 = ctx.priorZ1[(size_t)qi];
    double ov = min(z0 + o.height, qz1) - max(z0, qz0);
    if (ov <= eps)
        return false;
    return footprint_overlap_positive(candidateFootprint, qpoly, 1e-7);
}

// ---------------------------------------------------------------------------
// Contact fast path
// ---------------------------------------------------------------------------
// The slow reference evaluate_contacts() above remains the source of truth for
// final solution verification and diagnostics.  Search uses this path, which
// caches per-state prior footprints/edges and returns as soon as a valid proof
// (two distinct target faces plus two distinct points) has been accumulated.
// It mirrors evaluate_contacts()'s event generation and tolerances; tests must
// show zero satisfied/false differences against the reference corpus.

static vector<Vec2> collect_face_overlap_points_cached(const Poly& A, const Poly& B,
                                                       const vector<pair<Vec2, Vec2>>& ea,
                                                       const vector<pair<Vec2, Vec2>>& eb, double tol) {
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

bool evaluate_contacts_fast(const Problem& pb, const Placement& p, const vector<Placement>& prior,
                            const SearchConfig& cfg, const CollisionAabbGrid* cache, ContactFastResult* out) {
    ContactFastResult result;
    if (out)
        *out = result;
    if (!cache || cache->priorWorld.size() != prior.size() || cache->priorEdges.size() != prior.size() ||
        cache->priorBounds.size() != prior.size() || cache->priorZ0.size() != prior.size() ||
        cache->priorZ1.size() != prior.size()) {
        result.usedFallback = true;
        result.satisfied = evaluate_contacts(pb, p, prior, cfg).satisfied;
        if (out)
            *out = result;
        return result.satisfied;
    }
    const auto& o = oriented_of(pb, p);
    Poly PF = world_footprint(o, p);
    vector<pair<Vec2, Vec2>> pfEdges;
    bool pfEdgesReady = false;
    auto pf_edges = [&]() -> const vector<pair<Vec2, Vec2>>& {
        if (!pfEdgesReady) {
            pfEdges = all_edges(PF);
            pfEdgesReady = true;
        }
        return pfEdges;
    };
    const double pz0 = um2mm(p.z_um), pz1 = pz0 + o.height;
    const double tol = cfg.contact_tol_mm;
    const Vec2 ppos{um2mm(p.x_um), um2mm(p.y_um)};
    ContactProofAccumulator acc(cfg.point_distinct_eps_mm);
    auto process = [&](uint64_t face, const vector<Vec3>& pts) -> bool {
        bool ok = acc.add(face, pts);
        if (ok) {
            result.satisfied = true;
            result.eventsConsidered = acc.events;
            result.pointsExamined = acc.points_examined;
            if (out)
                *out = result;
        }
        return ok;
    };
    // Game-box floor.  The box top is intentionally not a contact target.
    if (fabs(pz0) <= tol) {
        auto ins = sample_inside_footprint(PF, 5);
        vector<Vec3> pts;
        for (auto& q : ins)
            pts.push_back({q.x, q.y, pz0});
        if (process(0, pts))
            return true;
    }
    // Game-box side walls, same wall order/ids and finite wall extent as the reference.
    auto walls = box_walls(pb);
    for (size_t wi = 0; wi < walls.size(); ++wi) {
        const auto& w = walls[wi];
        for (size_t fi = 0; fi < o.sides.size(); ++fi) {
            const auto& sf = o.sides[fi];
            if (dot2(sf.normal, w.inward) > -0.9995)
                continue;
            double target = dot2(sf.normal, w.point);
            double actual = sf.offset + dot2(sf.normal, ppos);
            if (fabs(actual - target) > tol)
                continue;
            Vec2 a = sf.a + ppos, b = sf.b + ppos;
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
                if (process(1 + wi, pts))
                    return true;
            }
        }
    }
    // Existing parts.  QF and QF edges are cached; the AABB gap rejection is
    // performed before touching the cached footprint.
    for (size_t qi = 0; qi < prior.size(); ++qi) {
        const auto& q = prior[qi];
        const auto& qo = oriented_of(pb, q);
        const auto& qb = cache->priorBounds[qi];
        const auto& QF = cache->priorWorld[qi];
        const auto& qe = cache->priorEdges[qi];
        const double qz0 = cache->priorZ0[qi], qz1 = cache->priorZ1[qi];
        const Vec2 qpos{um2mm(q.x_um), um2mm(q.y_um)};
        double pgapx = max({ppos.x - qb[2], qb[0] - (ppos.x + o.bboxW), 0.0});
        double pgapy = max({ppos.y - qb[3], qb[1] - (ppos.y + o.bboxD), 0.0});
        double pgapz = max({pz0 - qz1, qz0 - pz1, 0.0});
        // contact_tol expansion is essential: touching/edge/point contacts and
        // candidates within tolerance must not be pruned by a strict overlap test.
        if (max({pgapx, pgapy, pgapz}) > tol)
            continue;
        auto prior_face = [&](size_t face_index) -> uint64_t {
            return (uint64_t(qi + 1) << 32) | (uint32_t)face_index;
        };
        // Horizontal-horizontal: p bottom on q top.
        if (fabs(pz0 - qz1) <= tol) {
            auto xy = collect_face_overlap_points_cached(PF, QF, pf_edges(), qe, tol);
            vector<Vec3> pts;
            for (auto& r : xy)
                pts.push_back({r.x, r.y, pz0});
            if (process(prior_face(1), pts))
                return true;
        }
        // Horizontal-horizontal: p top on q bottom.
        if (fabs(pz1 - qz0) <= tol) {
            auto xy = collect_face_overlap_points_cached(PF, QF, pf_edges(), qe, tol);
            vector<Vec3> pts;
            for (auto& r : xy)
                pts.push_back({r.x, r.y, pz1});
            if (process(prior_face(0), pts))
                return true;
        }
        // Vertical-vertical faces, using the same opposite-normal bucket search.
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
                    if (process(prior_face((size_t)(2 + gi)), pts))
                        return true;
                }
            }
        }
        // p vertical side vs q horizontal faces.
        for (size_t fi = 0; fi < o.sides.size(); ++fi) {
            const auto& sf = o.sides[fi];
            Vec2 a = sf.a + ppos, b = sf.b + ppos;
            for (int side = 0; side < 2; ++side) {
                double hz = side ? qz1 : qz0;
                if (hz < pz0 - tol || hz > pz1 + tol)
                    continue;
                vector<Vec2> hits;
                for (auto& e : qe) {
                    Vec2 ip;
                    if (segments_touch(a, b, e.first, e.second, tol, &ip))
                        hits.push_back(ip);
                }
                if (hits.empty()) {
                    int s0 = point_in_poly(a, QF, tol), s1 = point_in_poly(b, QF, tol);
                    if (s0 >= 0)
                        hits.push_back(a);
                    else if (s1 >= 0)
                        hits.push_back(b);
                }
                vector<Vec3> pts;
                for (auto& r : hits)
                    pts.push_back({r.x, r.y, hz});
                if (process(prior_face((size_t)(side ? 1 : 0)), pts))
                    return true;
            }
        }
        // p horizontal faces vs q vertical sides.
        for (size_t gi = 0; gi < qo.sides.size(); ++gi) {
            const auto& sf = qo.sides[gi];
            Vec2 a = sf.a + qpos, b = sf.b + qpos;
            for (int side = 0; side < 2; ++side) {
                double hz = side ? pz1 : pz0;
                if (hz < qz0 - tol || hz > qz1 + tol)
                    continue;
                vector<Vec2> hits;
                for (auto& e : pf_edges()) {
                    Vec2 ip;
                    if (segments_touch(a, b, e.first, e.second, tol, &ip))
                        hits.push_back(ip);
                }
                if (hits.empty()) {
                    int s0 = point_in_poly(a, PF, tol), s1 = point_in_poly(b, PF, tol);
                    if (s0 >= 0)
                        hits.push_back(a);
                    else if (s1 >= 0)
                        hits.push_back(b);
                }
                vector<Vec3> pts;
                for (auto& r : hits)
                    pts.push_back({r.x, r.y, hz});
                if (process(prior_face((size_t)(2 + gi)), pts))
                    return true;
            }
        }
    }
    result.satisfied = acc.satisfied();
    result.eventsConsidered = acc.events;
    result.pointsExamined = acc.points_examined;
    if (out)
        *out = result;
    return result.satisfied;
}
