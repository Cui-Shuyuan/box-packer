#pragma once

// clearance.hpp - included inside the face_tiling namespace context.
// Clearance screening index and cavity helper types.
enum class ClearancePruneKind : uint8_t {
    DuplicateEndpoint = 0,
    CandidateSampleInsidePart = 1,
    PriorVertexInsideCandidate = 2,
    ClosedInterfaceProbe = 3,
    TargetVolumeLowerBound = 4,
    Count = 5
};

struct ClearancePruneStats {
    atomic<uint64_t> index_builds{0};
    atomic<uint64_t> interface_records{0};
    atomic<uint64_t> open_interface_records{0};
    atomic<uint64_t> zero_gap_interface_records{0};
    atomic<uint64_t> interface_probes{0};
    atomic<uint64_t> max_open_gap_um{0};
    atomic<uint64_t> target_checks{0};
    atomic<uint64_t> target_prunes{0};
    atomic<uint64_t> target_volume_prunes{0};
    atomic<uint64_t> target_box_free_space_checks{0};
    atomic<uint64_t> target_box_free_space_prunes{0};
    atomic<uint64_t> target_aabb_lookahead_checks{0};
    atomic<uint64_t> target_aabb_lookahead_prunes{0};
    atomic<uint64_t> target_aabb_lookahead_soundness_failures{0};
    atomic<uint64_t> target_prune_soundness_failures{0};
    atomic<uint64_t> candidate_checks{0};
    atomic<uint64_t> candidate_aabb_overlaps{0};
    atomic<uint64_t> candidate_prunes{0};
    atomic<uint64_t> duplicate_endpoint_prunes{0};
    atomic<uint64_t> candidate_sample_prunes{0};
    atomic<uint64_t> prior_vertex_prunes{0};
    atomic<uint64_t> closed_interface_probe_prunes{0};
    atomic<uint64_t> lower_bound_probes{0};
    array<atomic<uint64_t>, 128> candidate_prunes_by_type{};
    array<atomic<uint64_t>, 128> target_prunes_by_type{};

    ClearancePruneStats() {
        for (auto& value : candidate_prunes_by_type)
            value.store(0);
        for (auto& value : target_prunes_by_type)
            value.store(0);
    }

    void record_index(size_t interfaces, size_t open_edges, size_t zero_edges, size_t probes,
                      uint64_t max_gap_um) {
        index_builds.fetch_add(1, memory_order_relaxed);
        interface_records.fetch_add(interfaces, memory_order_relaxed);
        open_interface_records.fetch_add(open_edges, memory_order_relaxed);
        zero_gap_interface_records.fetch_add(zero_edges, memory_order_relaxed);
        interface_probes.fetch_add(probes, memory_order_relaxed);
        uint64_t current = max_open_gap_um.load(memory_order_relaxed);
        while (current < max_gap_um && !max_open_gap_um.compare_exchange_weak(
                                           current, max_gap_um, memory_order_relaxed, memory_order_relaxed)) {
        }
    }
    void record_candidate_prune(size_t type, ClearancePruneKind kind) {
        candidate_prunes.fetch_add(1, memory_order_relaxed);
        if (type < candidate_prunes_by_type.size())
            candidate_prunes_by_type[type].fetch_add(1, memory_order_relaxed);
        switch (kind) {
            case ClearancePruneKind::DuplicateEndpoint:
                duplicate_endpoint_prunes.fetch_add(1, memory_order_relaxed);
                break;
            case ClearancePruneKind::CandidateSampleInsidePart:
                candidate_sample_prunes.fetch_add(1, memory_order_relaxed);
                break;
            case ClearancePruneKind::PriorVertexInsideCandidate:
                prior_vertex_prunes.fetch_add(1, memory_order_relaxed);
                break;
            case ClearancePruneKind::ClosedInterfaceProbe:
                closed_interface_probe_prunes.fetch_add(1, memory_order_relaxed);
                break;
            default:
                break;
        }
    }
    void record_target_prune(size_t type) {
        target_prunes.fetch_add(1, memory_order_relaxed);
        if (type < target_prunes_by_type.size())
            target_prunes_by_type[type].fetch_add(1, memory_order_relaxed);
    }
};

struct ClearancePartBounds {
    ContactEndpointId endpoint;
    size_t layout_index = numeric_limits<size_t>::max();
    uint16_t type = numeric_limits<uint16_t>::max();
    double lo_x = 0., hi_x = 0., lo_y = 0., hi_y = 0., z = 0., top = 0.;
};

struct ClearanceInterfaceInfo {
    ContactEndpointId source;
    ContactEndpointId target;
    size_t source_part = numeric_limits<size_t>::max();
    size_t target_part = numeric_limits<size_t>::max();
    uint16_t source_type = numeric_limits<uint16_t>::max();
    uint16_t target_type = numeric_limits<uint16_t>::max();
    uint32_t feature_id = 0;
    int64_t gap_um = 0;
    uint8_t kind = 0;
    bool closed() const {
        return gap_um <= 0;
    }
    bool open_lateral() const {
        return kind == 1 && gap_um > 0;
    }
    double gap_mm() const {
        return static_cast<double>(gap_um) * 1e-6;
    }
};

struct ClearanceInterfaceProbe {
    Vec2 point{};
    size_t part_index = numeric_limits<size_t>::max();
    size_t interface_index = numeric_limits<size_t>::max();
};

inline double clearance_min_caliper(const Poly& poly) {
    if (poly.outer.size() < 3)
        return 0.;
    auto hull = convex_hull_vertices(poly.outer);
    if (hull.size() < 3)
        return 0.;
    double best = numeric_limits<double>::infinity();
    for (size_t i = 0; i < hull.size(); ++i) {
        const Vec2 edge = hull[(i + 1) % hull.size()] - hull[i];
        const double length = len2(edge);
        if (length <= geometric_epsilon)
            continue;
        const Vec2 normal = perp_left(edge) / length;
        double lo = numeric_limits<double>::infinity(), hi = -lo;
        for (const Vec2 point : hull) {
            const double value = dot2(normal, point);
            lo = min(lo, value);
            hi = max(hi, value);
        }
        best = min(best, hi - lo);
    }
    return isfinite(best) && best > 0. ? best : 0.;
}

inline bool clearance_tiles_identical(const Tile& a, const Tile& b) {
    if (a.type != b.type || abs(a.z - b.z) > 1e-9 || abs(a.height - b.height) > 1e-9)
        return false;
    if (abs(a.lo.x - b.lo.x) > 1e-9 || abs(a.lo.y - b.lo.y) > 1e-9 || abs(a.hi.x - b.hi.x) > 1e-9 ||
        abs(a.hi.y - b.hi.y) > 1e-9)
        return false;
    if (a.poly().outer.size() != b.poly().outer.size() || a.poly().holes.size() != b.poly().holes.size())
        return false;
    for (size_t i = 0; i < a.poly().outer.size(); ++i)
        if (dist2(a.poly().outer[i], b.poly().outer[i]) > 1e-18)
            return false;
    for (size_t h = 0; h < a.poly().holes.size(); ++h) {
        if (a.poly().holes[h].size() != b.poly().holes[h].size())
            return false;
        for (size_t i = 0; i < a.poly().holes[h].size(); ++i)
            if (dist2(a.poly().holes[h][i], b.poly().holes[h][i]) > 1e-18)
                return false;
    }
    return true;
}

struct ContactClearanceIndex {
    const Layout* layout = nullptr;
    vector<ClearancePartBounds> parts;
    vector<ClearanceInterfaceInfo> interfaces;
    vector<ClearanceInterfaceProbe> closed_interface_probes;
    size_t open_interface_count = 0;
    size_t zero_gap_interface_count = 0;
    double max_open_gap_mm = 0.;
    double box_volume_mm3 = 0.;
    double occupied_volume_mm3 = 0.;
    double box_width_mm = 0.;
    double box_depth_mm = 0.;
    bool built = false;

    void build(const Layout& source_layout, const shared_ptr<const ContactGraphOverlay>& graph,
               double box_volume, double box_width, double box_depth) {
        layout = &source_layout;
        parts.clear();
        interfaces.clear();
        closed_interface_probes.clear();
        open_interface_count = 0;
        zero_gap_interface_count = 0;
        max_open_gap_mm = 0.;
        box_volume_mm3 = box_volume;
        occupied_volume_mm3 = 0.;
        box_width_mm = box_width;
        box_depth_mm = box_depth;
        parts.reserve(source_layout.size());
        unordered_map<ContactEndpointId, size_t, ContactEndpointIdHash> endpoint_parts;
        endpoint_parts.reserve(source_layout.size() * 2 + 1);
        for (size_t i = 0; i < source_layout.size(); ++i) {
            const Tile& tile = source_layout[i];
            ClearancePartBounds bounds;
            bounds.endpoint = tile_contact_endpoint(tile);
            bounds.layout_index = i;
            bounds.type = static_cast<uint16_t>(tile.type);
            bounds.lo_x = tile.lo.x;
            bounds.hi_x = tile.hi.x;
            bounds.lo_y = tile.lo.y;
            bounds.hi_y = tile.hi.y;
            bounds.z = tile.z;
            bounds.top = tile.top();
            parts.push_back(bounds);
            endpoint_parts.emplace(bounds.endpoint, i);
            occupied_volume_mm3 += poly_area_abs(tile.poly()) * tile.height;
        }
        if (graph) {
            auto edge_ids = materialize_contact_graph(graph);
            interfaces.reserve(edge_ids.size());
            for (uint32_t edge_id : edge_ids) {
                auto evidence = contact_edge_provenance_lookup(edge_id);
                if (!evidence)
                    continue;
                auto source_found = endpoint_parts.find(evidence->source);
                if (source_found == endpoint_parts.end())
                    continue;
                if (evidence->target.type != numeric_limits<uint16_t>::max() &&
                    endpoint_parts.find(evidence->target) == endpoint_parts.end())
                    continue;
                ClearanceInterfaceInfo info;
                info.source = evidence->source;
                info.target = evidence->target;
                info.source_part = source_found->second;
                info.source_type = static_cast<uint16_t>(source_layout[info.source_part].type);
                if (evidence->target.type != numeric_limits<uint16_t>::max()) {
                    info.target_part = endpoint_parts.at(evidence->target);
                    info.target_type = static_cast<uint16_t>(source_layout[info.target_part].type);
                }
                info.feature_id = evidence->feature_id;
                info.gap_um = max<int64_t>(0, evidence->gap_um);
                info.kind = evidence->kind;
                if (info.closed())
                    ++zero_gap_interface_count;
                if (info.open_lateral()) {
                    ++open_interface_count;
                    max_open_gap_mm = max(max_open_gap_mm, info.gap_mm());
                }
                interfaces.push_back(info);
            }
            // Interface-derived collision witnesses.  A point strictly inside
            // one endpoint part is a sound witness if a candidate also contains
            // it: the candidate then overlaps that part locally.
            for (size_t interface_index = 0; interface_index < interfaces.size(); ++interface_index) {
                const auto& info = interfaces[interface_index];
                if (!info.closed() || info.target_part == numeric_limits<size_t>::max())
                    continue;
                const auto& source = parts[info.source_part];
                const auto& target = parts[info.target_part];
                const Vec2 source_center{(source.lo_x + source.hi_x) * .5, (source.lo_y + source.hi_y) * .5};
                const Vec2 target_center{(target.lo_x + target.hi_x) * .5, (target.lo_y + target.hi_y) * .5};
                auto add_probe = [&](Vec2 point, size_t part_index) {
                    if (point_in_poly(point, source_layout[part_index].poly(), 1e-8) > 0)
                        closed_interface_probes.push_back(
                            ClearanceInterfaceProbe{point, part_index, interface_index});
                };
                add_probe(source_center * .75 + target_center * .25, info.source_part);
                add_probe(source_center * .25 + target_center * .75, info.target_part);
                const Vec2 overlap_center{
                    (max(source.lo_x, target.lo_x) + min(source.hi_x, target.hi_x)) * .5,
                    (max(source.lo_y, target.lo_y) + min(source.hi_y, target.hi_y)) * .5};
                add_probe(overlap_center, info.source_part);
                add_probe(overlap_center, info.target_part);
            }
        }
        built = true;
    }

    bool target_volume_conservatively_impossible(double target_volume_mm3) const {
        const double free_volume = max(0., box_volume_mm3 - occupied_volume_mm3);
        return target_volume_mm3 > free_volume + 1e-6;
    }

    // Conservative 2D free-space feasibility for axis-aligned rectangular
    // targets.  All existing part AABBs are projected onto XY and treated as
    // obstacles regardless of Z.  No obstruction is removed and no Z clearing
    // is assumed.  Therefore a false result proves that no 3D placement of
    // the requested axis-aligned rectangle can exist; a true result is only a
    // necessary-condition pass and is never itself a placement proof.
    bool free_axis_aligned_rectangle_possible(double width_mm, double depth_mm, double z,
                                              double height) const {
        if (!(width_mm > 0.) || !(depth_mm > 0.))
            return false;
        if (width_mm > box_width_mm + geometric_epsilon || depth_mm > box_depth_mm + geometric_epsilon)
            return false;
        const double max_x = max(0., box_width_mm - width_mm);
        vector<double> candidate_x{0.};
        candidate_x.reserve(parts.size() + 1);
        for (const auto& part : parts) {
            // Only parts with positive Z overlap at this candidate layer are
            // obstacles.  Parts above/below the layer must not cause a prune.
            if (min(z + height, part.top) - max(z, part.z) <= geometric_epsilon)
                continue;
            const double right = part.hi_x;
            if (right >= -geometric_epsilon && right <= max_x + geometric_epsilon)
                candidate_x.push_back(clamp(right, 0., max_x));
            const double left = part.lo_x - width_mm;
            if (left >= -geometric_epsilon && left <= max_x + geometric_epsilon)
                candidate_x.push_back(clamp(left, 0., max_x));
        }
        sort(candidate_x.begin(), candidate_x.end());
        candidate_x.erase(unique(candidate_x.begin(), candidate_x.end(),
                                 [](double a, double b) { return abs(a - b) <= 1e-9; }),
                          candidate_x.end());
        for (double x : candidate_x) {
            if (x < -geometric_epsilon || x + width_mm > box_width_mm + geometric_epsilon)
                continue;
            vector<pair<double, double>> blocked_y;
            blocked_y.reserve(parts.size());
            for (const auto& part : parts) {
                if (min(z + height, part.top) - max(z, part.z) <= geometric_epsilon)
                    continue;
                if (min(x + width_mm, part.hi_x) - max(x, part.lo_x) <= geometric_epsilon)
                    continue;
                const double lo = max(0., part.lo_y);
                const double hi = min(box_depth_mm, part.hi_y);
                if (hi - lo > geometric_epsilon)
                    blocked_y.emplace_back(lo, hi);
            }
            sort(blocked_y.begin(), blocked_y.end());
            double cursor = 0.;
            bool fits = false;
            for (const auto& [lo, hi] : blocked_y) {
                if (lo - cursor >= depth_mm - geometric_epsilon) {
                    fits = true;
                    break;
                }
                cursor = max(cursor, hi);
            }
            if (!fits && box_depth_mm - cursor >= depth_mm - geometric_epsilon)
                fits = true;
            if (fits)
                return true;
        }
        return false;
    }

    // 3D-aware conservative lower bound for an axis-aligned box.  A free
    // placement can be translated vertically until it reaches the floor/ceiling
    // or touches a part boundary, so testing z=0, z=boxH-height, every part
    // top, and every part bottom-height covers all obstacle-set regimes.  For
    // each layer we require an empty axis-aligned rectangle in XY.  Failure is
    // a proof that the axis-aligned box cannot fit; success remains only a
    // necessary-condition pass.
    bool free_axis_aligned_box_possible(double width_mm, double depth_mm, double height_mm) const {
        if (!(height_mm > 0.) || height_mm > model_box_height() + geometric_epsilon)
            return false;
        const double max_z = max(0., model_box_height() - height_mm);
        vector<double> candidate_z{0., max_z};
        candidate_z.reserve(parts.size() * 2 + 2);
        for (const auto& part : parts) {
            candidate_z.push_back(clamp(part.top, 0., max_z));
            candidate_z.push_back(clamp(part.z - height_mm, 0., max_z));
        }
        sort(candidate_z.begin(), candidate_z.end());
        candidate_z.erase(unique(candidate_z.begin(), candidate_z.end(),
                                 [](double a, double b) { return abs(a - b) <= 1e-9; }),
                          candidate_z.end());
        for (double z : candidate_z)
            if (free_axis_aligned_rectangle_possible(width_mm, depth_mm, z, height_mm))
                return true;
        return false;
    }

    double model_box_height() const {
        if (box_width_mm <= 0. || box_depth_mm <= 0.)
            return 0.;
        return box_volume_mm3 / (box_width_mm * box_depth_mm);
    }

    // Returns true only when a compact collision witness proves the candidate
    // cannot be legal.  The caller still keeps exact validation authoritative
    // for every non-rejected candidate.
    bool conservatively_reject(const Tile& candidate, ClearancePruneStats& stats) const {
        stats.candidate_checks.fetch_add(1, memory_order_relaxed);
        if (!built || !layout)
            return false;
        const double min_caliper = clearance_min_caliper(candidate.poly());
        vector<Vec2> samples;
        samples.reserve(96);
        auto add_sample = [&](Vec2 point) {
            if (samples.size() < 96)
                samples.push_back(point);
        };
        for (size_t i = 0; i < candidate.poly().outer.size(); ++i) {
            const Vec2 a = candidate.poly().outer[i];
            const Vec2 b = candidate.poly().outer[(i + 1) % candidate.poly().outer.size()];
            add_sample(a);
            add_sample((a + b) * .5);
        }
        for (const auto& hole : candidate.poly().holes) {
            for (size_t i = 0; i < hole.size(); ++i) {
                const Vec2 a = hole[i], b = hole[(i + 1) % hole.size()];
                add_sample(a);
                add_sample((a + b) * .5);
            }
        }
        const Vec2 aabb_center{(candidate.lo.x + candidate.hi.x) * .5,
                               (candidate.lo.y + candidate.hi.y) * .5};
        if (point_in_poly(aabb_center, candidate.poly(), 1e-8) > 0)
            add_sample(aabb_center);
        const double step = max(min_caliper * .5, 1e-3);
        const double width = max(0., candidate.hi.x - candidate.lo.x);
        const double depth = max(0., candidate.hi.y - candidate.lo.y);
        const int grid_x = min(7, max(1, static_cast<int>(ceil(width / step))));
        const int grid_y = min(7, max(1, static_cast<int>(ceil(depth / step))));
        for (int gy = 0; gy < grid_y; ++gy) {
            for (int gx = 0; gx < grid_x; ++gx) {
                const Vec2 point{candidate.lo.x + width * (gx + .5) / grid_x,
                                 candidate.lo.y + depth * (gy + .5) / grid_y};
                if (point_in_poly(point, candidate.poly(), 1e-8) > 0)
                    add_sample(point);
            }
        }
        stats.lower_bound_probes.fetch_add(samples.size(), memory_order_relaxed);
        const ContactEndpointId candidate_endpoint = tile_contact_endpoint(candidate);
        auto reject = [&](ClearancePruneKind kind) {
            stats.record_candidate_prune(candidate.type, kind);
            return true;
        };
        bool had_aabb_overlap = false;
        for (const auto& part : parts) {
            if (min(candidate.top(), part.top) - max(candidate.z, part.z) <= geometric_epsilon)
                continue;
            if (min(candidate.hi.x, part.hi_x) - max(candidate.lo.x, part.lo_x) <= geometric_epsilon)
                continue;
            if (min(candidate.hi.y, part.hi_y) - max(candidate.lo.y, part.lo_y) <= geometric_epsilon)
                continue;
            if (!had_aabb_overlap) {
                had_aabb_overlap = true;
                stats.candidate_aabb_overlaps.fetch_add(1, memory_order_relaxed);
            }
            const Tile& prior = (*layout)[part.layout_index];
            if (candidate_endpoint == part.endpoint && clearance_tiles_identical(candidate, prior))
                return reject(ClearancePruneKind::DuplicateEndpoint);
            for (const Vec2 vertex : prior.poly().outer)
                if (point_in_poly(vertex, candidate.poly(), 1e-8) > 0)
                    return reject(ClearancePruneKind::PriorVertexInsideCandidate);
            for (const auto& hole : prior.poly().holes)
                for (const Vec2 vertex : hole)
                    if (point_in_poly(vertex, candidate.poly(), 1e-8) > 0)
                        return reject(ClearancePruneKind::PriorVertexInsideCandidate);
            for (const Vec2 sample : samples)
                if (point_in_poly(sample, prior.poly(), 1e-8) > 0)
                    return reject(ClearancePruneKind::CandidateSampleInsidePart);
        }
        if (had_aabb_overlap) {
            for (const auto& probe : closed_interface_probes) {
                if (probe.point.x < candidate.lo.x - geometric_epsilon ||
                    probe.point.x > candidate.hi.x + geometric_epsilon ||
                    probe.point.y < candidate.lo.y - geometric_epsilon ||
                    probe.point.y > candidate.hi.y + geometric_epsilon)
                    continue;
                if (probe.part_index >= parts.size())
                    continue;
                const auto& witness_part = parts[probe.part_index];
                // The witness point lies strictly inside witness_part.  A
                // candidate containing it is only a collision proof when their
                // Z intervals also have positive overlap.
                if (min(candidate.top(), witness_part.top) - max(candidate.z, witness_part.z) <=
                    geometric_epsilon)
                    continue;
                if (point_in_poly(probe.point, candidate.poly(), 1e-8) >= 0)
                    return reject(ClearancePruneKind::ClosedInterfaceProbe);
            }
        }
        return false;
    }
};

struct ClearancePruneContext {
    ContactClearanceIndex index;
    ClearancePruneStats* stats = nullptr;
    bool reject(const Tile& candidate) const {
        return stats && index.conservatively_reject(candidate, *stats);
    }
};

#include "face/face_contact_groups.hpp"
#include "face/face_contact_paths.hpp"
#include "face/face_contact_envelopes.hpp"
struct CavityStats {
    uint64_t yaws = 0, rejected_yaws = 0, rejected_pairs = 0, rejected_origins = 0, prefix_hits = 0;
    uint64_t equivalent_empty_yaws = 0, visited_pairs = 0, rejected_horizontal_yaws = 0;
    uint64_t moving_cover_cache_hits = 0, moving_cover_cache_misses = 0;
};
