#pragma once

// Included inside namespace face_tiling, after face_cavity_shape.hpp.
namespace cavity_nofit {
using Polygon = vector<Vec2>;
using Pieces = vector<Polygon>;

enum class Result { possible, excluded, unresolved };

struct Budget;
struct Line;

// Optional, non-owning no-fit backend hook. The backend is injected
// explicitly through Budget and is invoked at the same point where the old
// test-only GPU macro used to run: after support-line screening and before the
// CPU critical-angle flow.
//
// Contract:
// - returning std::nullopt means "not handled"; any_yaw continues with the
//   unchanged CPU critical-angle path;
// - returning Result replaces the complete subsequent CPU any_yaw result;
// - the backend must obey Budget (including expiration and stop flags);
// - the backend must not change the semantics of the supplied outer, moving,
//   solids, room, or lines;
// - the backend is non-owning and must outlive every Budget copy that carries
//   its pointer.
struct Backend {
    virtual ~Backend() = default;
    virtual std::optional<Result> try_any_yaw(const Polygon& outer, const Pieces& moving,
                                              const Pieces& solids, cavity_filter::Window room,
                                              const std::vector<Line>& lines, Budget& budget) = 0;
};

struct Budget {
    chrono::steady_clock::time_point deadline;
    size_t critical_angles = 0;
    size_t projections = 0, core_exclusions = 0;
    size_t minkowski_bbox_skips = 0;
    size_t arrangements_started = 0, arrangements_completed = 0, event_equations = 0;
    // Candidate-scale diagnostics. "total" is the full combinatorial count
    // before the conservative active-domain screen; "rejected" is the part
    // whose supporting vertices cannot be simultaneously active.
    size_t raw_support_line_candidates = 0, boundary_support_line_candidates = 0;
    size_t support_lines_generated = 0, support_lines_kept = 0, support_lines_empty_removed = 0;
    size_t support_groups = 0;
    size_t pair_bbox_candidates = 0;
    size_t free_space_cells = 0;
    double free_space_bbox_area = 0;
    size_t wall_lines_kept = 0, fixed_lines_kept = 0, rotating_lines_kept = 0, point_domain_lines = 0;
    size_t pair_combinations = 0, pair_domain_rejected = 0, pair_spatial_rejected = 0;
    size_t pair_normal_angle_pairs = 0, pair_offset_equations = 0, pair_domain_events = 0;
    size_t pair_feasible_edges = 0;
    size_t triple_combinations = 0, triple_domain_rejected = 0, triple_spatial_rejected = 0,
           triple_equations = 0;
    size_t triple_candidates_after_pair_graph = 0;
    // Conservative point-translation free-space cells for the current z
    // projection. A valid pose's translation must lie in this over-approximate
    // set, so it is safe to reject candidate event positions outside it.
    const Pieces* free_space_projection = nullptr;
    double moving_contact_diameter = 0;
    double moving_spatial_radius = 0;
    Vec2 moving_spatial_center{};
    const atomic<bool>* stop = nullptr;
    const atomic<bool>* checkpoint_requested = nullptr;
    // Optional explicit no-fit backend. Kept last and default-nullptr so all
    // existing aggregate initializers remain source-compatible. This pointer
    // is copied with Budget; ownership stays with the caller.
    Backend* backend = nullptr;

    // Production exact-prune line localization. These counters are cheap and
    // are updated only when the explicit --cavity-line-localization path is
    // enabled. The cache can be disabled for diagnostic audit reruns so that
    // audit work cannot populate or evict the production thread-local cache.
    bool line_localization_enabled = false;
    bool line_localization_cache_enabled = true;
    size_t line_localization_calls = 0, line_localization_used = 0, line_localization_fallback = 0;
    size_t support_lines_before = 0, support_lines_after = 0;
    size_t support_localization_checks = 0;

    // Opt-in conservative source-solid pre-screen. The resulting keep mask is
    // consulted only while generating obstacle support lines; exact at_angle
    // checks and critical_events always continue to use the complete solids.
    bool source_prescreen_enabled = false;
    size_t source_prescreen_calls = 0;
    size_t source_prescreen_used = 0;
    size_t source_prescreen_fallback = 0;
    size_t source_solids_before = 0;
    size_t source_solids_after = 0;
    size_t source_solids_skipped = 0;
    // Center-domain reuse accounting. center_domain_available is the number
    // of pre-screen calls that had a complete conservative domain; the cell
    // statistics describe those domains only. Fallback reason counters are
    // mutually exclusive per pre-screen call.
    size_t source_center_domain_available = 0;
    size_t source_center_domain_incomplete_cell_limit = 0;
    size_t source_center_domain_incomplete_budget = 0;
    size_t source_center_cells_total = 0;
    size_t source_center_cells_samples = 0;
    size_t source_center_cells_min = numeric_limits<size_t>::max();
    size_t source_center_cells_max = 0;
    long double source_center_cells_sum = 0;
    size_t source_prescreen_before_free_space = 0;
    size_t source_prescreen_fallback_disabled = 0;
    size_t source_prescreen_fallback_no_center_domain = 0;
    size_t source_prescreen_fallback_budget_expired = 0;
    size_t source_prescreen_fallback_radius_invalid = 0;
    size_t source_prescreen_fallback_no_reduction = 0;
    size_t source_prescreen_fallback_all_solids_skipped = 0;
    size_t source_prescreen_fallback_exception_or_failure = 0;
    double source_prescreen_ms = 0;

    // Opt-in diagnostic accumulation. When metrics_enabled is false, timing
    // scopes do not call the clock and no support-line histograms are updated.
    bool metrics_enabled = false;
    size_t support_line_samples = 0, support_lines_min = numeric_limits<size_t>::max(), support_lines_max = 0;
    long double support_lines_sum = 0;
    size_t yaw_projection_checks = 0;
    size_t active_solids_samples = 0, active_solids_min = numeric_limits<size_t>::max(),
           active_solids_max = 0;
    long double active_solids_sum = 0;
    array<size_t, 8> active_solids_histogram{};
    double support_localization_ms = 0;
    double exact_zero_angle_ms = 0, exact_free_space_ms = 0, support_line_generation_ms = 0;
    double critical_events_ms = 0, at_angle_verification_ms = 0, core_exclusion_ms = 0,
           z_projection_setup_ms = 0;

    // Set when an exact at_angle call cannot finish because a conservative
    // convex-cell cap was reached. It is deliberately separate from an
    // exhausted wall-clock/stop budget.
    mutable bool exact_cell_limit_exceeded = false;

    bool expired() const {
        return chrono::steady_clock::now() >= deadline || (stop && stop->load(memory_order_relaxed)) ||
               (checkpoint_requested && checkpoint_requested->load(memory_order_relaxed));
    }
    bool deadline_reached() const {
        return chrono::steady_clock::now() >= deadline;
    }
};

// RAII phase timer used only by the opt-in cavity metrics path. stop() allows
// a scope to cover only the intended algorithm stage while still accumulating
// elapsed time on every early-return path.
class ScopedBudgetTimer {
    bool active_ = false;
    double* target_ = nullptr;
    chrono::steady_clock::time_point start_{};

public:
    ScopedBudgetTimer(Budget& budget, double& target) : active_(budget.metrics_enabled), target_(&target) {
        if (active_)
            start_ = chrono::steady_clock::now();
    }
    ScopedBudgetTimer(const ScopedBudgetTimer&) = delete;
    ScopedBudgetTimer& operator=(const ScopedBudgetTimer&) = delete;
    void stop() {
        if (!active_)
            return;
        *target_ += chrono::duration<double, milli>(chrono::steady_clock::now() - start_).count();
        active_ = false;
    }
    ~ScopedBudgetTimer() {
        stop();
    }
};

struct Plane {
    Vec2 normal;
    double offset;
};

static Polygon rectangle(cavity_filter::Window w) {
    return {w.lo, {w.hi.x, w.lo.y}, w.hi, {w.lo.x, w.hi.y}};
}

static optional<Pieces> decompose(const Poly& poly, const Budget* budget = nullptr) {
    if (poly.holes.empty()) {
        bool convex = true;
        auto ring = poly.outer;
        if (signed_area(ring) < 0)
            reverse(ring.begin(), ring.end());
        for (size_t i = 0; i < ring.size(); ++i)
            if (cross2(ring[(i + 1) % ring.size()] - ring[i],
                       ring[(i + 2) % ring.size()] - ring[(i + 1) % ring.size()]) < 0)
                convex = false;
        if (convex)
            return Pieces{cavity_shape::convex_hull(move(ring))};
    }
    sweep::Sections sections(poly, {1, 0}, {0, 0});
    vector<double> levels;
    auto add = [&](const Polygon& ring) {
        for (Vec2 point : ring)
            levels.push_back(point.y);
    };
    add(poly.outer);
    for (const auto& hole : poly.holes)
        add(hole);
    sort(levels.begin(), levels.end());
    levels.erase(unique(levels.begin(), levels.end()), levels.end());
    Pieces pieces;
    for (size_t i = 1; i < levels.size(); ++i) {
        if (budget && budget->expired())
            return nullopt;
        const double lo = levels[i - 1], hi = levels[i];
        // Near-horizontal sweep edges only affect strips between their own
        // endpoints. Omit those strips to understate the solid conservatively.
        if (hi - lo <= 1e-10)
            continue;
        for (const auto& span : sections.spans(lo, hi)) {
            auto cell = cavity_shape::convex_hull(
                {{span.left0, lo}, {span.right0, lo}, {span.right1, hi}, {span.left1, hi}});
            if (cell.size() >= 3)
                pieces.push_back(move(cell));
        }
    }
    if (pieces.empty())
        return nullopt;
    stable_sort(pieces.begin(), pieces.end(),
                [](const Polygon& a, const Polygon& b) { return signed_area(a) > signed_area(b); });
    return pieces;
}

template <class Visit> static void normals(const Polygon& poly, Visit visit) {
    for (size_t i = 0; i < poly.size(); ++i) {
        const Vec2 edge = poly[(i + 1) % poly.size()] - poly[i];
        if (len2(edge) > 0)
            visit(perp_right(edge) / len2(edge));
    }
}

static double support(const Polygon& poly, Vec2 direction) {
    double value = dot2(poly.front(), direction);
    for (Vec2 point : poly)
        value = max(value, dot2(point, direction));
    return value;
}

static Polygon clip(const Polygon& polygon, Plane plane) {
    Polygon result;
    if (polygon.empty())
        return result;
    Vec2 previous = polygon.back();
    double a = plane.offset - dot2(plane.normal, previous);
    for (Vec2 point : polygon) {
        const double b = plane.offset - dot2(plane.normal, point);
        if ((a < 0 && b > 0) || (b < 0 && a > 0))
            result.push_back(previous + (point - previous) * (a / (a - b)));
        if (b >= 0)
            result.push_back(point);
        previous = point;
        a = b;
    }
    return result;
}

// Keep the boundary of the forbidden convex interior. A point or segment
// left in the domain can represent a valid, exactly touching placement.
static bool subtract(Pieces& domain, const vector<Plane>& forbidden, size_t max_cells = 128,
                     const Budget* budget = nullptr) {
    Pieces rest;
    for (auto cell : domain) {
        if (budget && budget->expired())
            return false;
        if (any_of(forbidden.begin(), forbidden.end(),
                   [&](Plane plane) { return -support(cell, plane.normal * -1) >= plane.offset; })) {
            rest.push_back(move(cell));
        } else {
            for (Plane plane : forbidden) {
                if (budget && budget->expired())
                    return false;
                if (cell.empty())
                    break;
                auto outside = clip(cell, {plane.normal * -1, -plane.offset});
                if (!outside.empty())
                    rest.push_back(move(outside));
                cell = clip(cell, plane);
            }
        }
        if (rest.size() > max_cells)
            return false;
    }
    domain = move(rest);
    return true;
}

// Boolean difference in the physical plane, represented as convex cells.
static optional<Pieces> free_space(cavity_filter::Window room, const Pieces& solids, double guard = 0,
                                   const Budget* budget = nullptr) {
    Pieces free{rectangle(room.padded(guard))};
    for (const auto& solid : solids) {
        if (budget && budget->expired())
            return nullopt;
        vector<Plane> planes;
        normals(solid, [&](Vec2 n) { planes.push_back({n, support(solid, n) - guard}); });
        if (!subtract(free, planes, 4096, budget))
            return nullopt;
        if (free.empty())
            break;
    }
    return free;
}

static Vec2 rotate(Vec2 p, double c, double s) {
    return {c * p.x - s * p.y, s * p.x + c * p.y};
}

// The supporting directions of A + B are the union of the supporting
// directions of A and B. The supporting offsets add.
static vector<Plane> minkowski(const Polygon& fixed, const Polygon& reflected, double guard) {
    vector<Plane> planes;
    auto add = [&](Vec2 n) {
        planes.push_back({n, support(fixed, n) + support(reflected, n) - guard});
    };
    normals(fixed, add);
    normals(reflected, add);
    return planes;
}

struct Bounds {
    double lo_x, hi_x, lo_y, hi_y;
};

static Bounds bounds_of(const Polygon& polygon) {
    Bounds bounds{polygon.front().x, polygon.front().x, polygon.front().y, polygon.front().y};
    for (Vec2 point : polygon) {
        bounds.lo_x = min(bounds.lo_x, point.x);
        bounds.hi_x = max(bounds.hi_x, point.x);
        bounds.lo_y = min(bounds.lo_y, point.y);
        bounds.hi_y = max(bounds.hi_y, point.y);
    }
    return bounds;
}

static bool bounds_overlap(const Bounds& a, const Bounds& b, double tolerance = 1e-9) {
    return max(a.lo_x, b.lo_x) <= min(a.hi_x, b.hi_x) + tolerance &&
           max(a.lo_y, b.lo_y) <= min(a.hi_y, b.hi_y) + tolerance;
}

static optional<Bounds> bounds_of_pieces(const Pieces& pieces) {
    optional<Bounds> result;
    for (const auto& piece : pieces) {
        if (piece.empty())
            continue;
        const Bounds bounds = bounds_of(piece);
        if (!result)
            result = bounds;
        else {
            result->lo_x = min(result->lo_x, bounds.lo_x);
            result->hi_x = max(result->hi_x, bounds.hi_x);
            result->lo_y = min(result->lo_y, bounds.lo_y);
            result->hi_y = max(result->hi_y, bounds.hi_y);
        }
    }
    return result;
}

// Static AABB tree over the obstacle pieces. at_angle uses it to restrict a
// local translation cell to the solids whose Minkowski forbidden region can
// actually reach that cell. This is only an acceleration structure: every
// candidate that can remove part of the cell is returned, and the exact
// convex subtraction remains unchanged.
class SolidBoxIndex {
    struct Node {
        Bounds bounds{};
        uint32_t begin = 0, count = 0;
        int32_t left = -1, right = -1;
    };
    vector<Bounds> boxes_;
    vector<uint32_t> order_;
    vector<uint32_t> priority_;
    vector<Node> nodes_;
    static Bounds merge(const Bounds& a, const Bounds& b) {
        return {min(a.lo_x, b.lo_x), max(a.hi_x, b.hi_x), min(a.lo_y, b.lo_y), max(a.hi_y, b.hi_y)};
    }
    int32_t build(uint32_t begin, uint32_t end) {
        const int32_t node_index = static_cast<int32_t>(nodes_.size());
        nodes_.push_back({});
        Bounds box = boxes_[order_[begin]];
        for (uint32_t i = begin + 1; i < end; ++i)
            box = merge(box, boxes_[order_[i]]);
        Node& node = nodes_[node_index];
        node.bounds = box;
        node.begin = begin;
        node.count = end - begin;
        if (end - begin <= 4)
            return node_index;
        const double extent_x = box.hi_x - box.lo_x;
        const double extent_y = box.hi_y - box.lo_y;
        const bool split_x = extent_x >= extent_y;
        const uint32_t middle = begin + (end - begin) / 2;
        nth_element(order_.begin() + begin, order_.begin() + middle, order_.begin() + end,
                    [&](uint32_t a, uint32_t b) {
                        const Bounds& ba = boxes_[a];
                        const Bounds& bb = boxes_[b];
                        const double ca = split_x ? ba.lo_x + ba.hi_x : ba.lo_y + ba.hi_y;
                        const double cb = split_x ? bb.lo_x + bb.hi_x : bb.lo_y + bb.hi_y;
                        return ca < cb;
                    });
        const int32_t left = build(begin, middle);
        const int32_t right = build(middle, end);
        nodes_[node_index].left = left;
        nodes_[node_index].right = right;
        return node_index;
    }
    void query_node(int32_t index, const Bounds& box, vector<uint32_t>& result) const {
        if (index < 0)
            return;
        const Node& node = nodes_[index];
        if (!bounds_overlap(node.bounds, box, 1e-7))
            return;
        if (node.left < 0) {
            for (uint32_t i = node.begin; i < node.begin + node.count; ++i)
                result.push_back(order_[i]);
            return;
        }
        query_node(node.left, box, result);
        query_node(node.right, box, result);
    }

public:
    SolidBoxIndex() = default;
    explicit SolidBoxIndex(const Pieces& solids) {
        boxes_.reserve(solids.size());
        order_.reserve(solids.size());
        for (uint32_t i = 0; i < solids.size(); ++i) {
            boxes_.push_back(bounds_of(solids[i]));
            order_.push_back(i);
        }
        if (!order_.empty())
            build(0, static_cast<uint32_t>(order_.size()));
        priority_ = order_;
        sort(priority_.begin(), priority_.end(), [&](uint32_t a, uint32_t b) {
            const Bounds& ba = boxes_[a];
            const Bounds& bb = boxes_[b];
            const double area_a = (ba.hi_x - ba.lo_x) * (ba.hi_y - ba.lo_y);
            const double area_b = (bb.hi_x - bb.lo_x) * (bb.hi_y - bb.lo_y);
            return tuple{-area_a, a} < tuple{-area_b, b};
        });
    }
    const vector<uint32_t>& priority_order() const {
        return priority_;
    }
    void query(const Bounds& box, vector<uint32_t>& result) const {
        result.clear();
        if (nodes_.empty())
            return;
        query_node(0, box, result);
    }
    size_t size() const {
        return boxes_.size();
    }
};

struct EdgeSupport {
    Vec2 normal;
    double support = 0;
    uint32_t normal_index = 0;
};

struct ExactSolidGeometry {
    vector<EdgeSupport> edges;
};

struct ExactMovingGeometry {
    vector<EdgeSupport> edges;
};

struct PreparedExactGeometry {
    vector<Vec2> solid_normals;
    vector<ExactSolidGeometry> solids;
    size_t edge_count = 0;
};

static bool exact_normal_less(const Vec2& a, const Vec2& b) {
    return tuple{a.x, a.y} < tuple{b.x, b.y};
}
static bool exact_normal_equal(const Vec2& a, const Vec2& b) {
    return a.x == b.x && a.y == b.y;
}

// Cache the support value for every unique outward edge normal of a convex
// polygon. Values are exact dot-product supports; only the evaluation order
// changes. Duplicate normals are deduplicated only when their coordinates are
// exactly identical, so distinct near-parallel planes are never merged.
static void collect_edge_supports(const Polygon& polygon, vector<EdgeSupport>& result) {
    result.clear();
    normals(polygon, [&](Vec2 normal) { result.push_back({normal, support(polygon, normal), 0}); });
    sort(result.begin(), result.end(),
         [](const EdgeSupport& a, const EdgeSupport& b) { return exact_normal_less(a.normal, b.normal); });
    size_t used = 0;
    for (const auto& entry : result) {
        if (!used || !exact_normal_equal(entry.normal, result[used - 1].normal)) {
            result[used++] = entry;
        } else {
            // For a convex polygon identical outward normals have the same
            // support. Taking the maximum is a harmless conservative choice
            // for numerically collapsed duplicate edges.
            result[used - 1].support = max(result[used - 1].support, entry.support);
        }
    }
    result.resize(used);
}

static PreparedExactGeometry prepare_exact_geometry(const Pieces& solids) {
    PreparedExactGeometry prepared;
    prepared.solids.resize(solids.size());
    vector<Vec2> all_normals;
    for (size_t si = 0; si < solids.size(); ++si) {
        auto& solid = prepared.solids[si];
        collect_edge_supports(solids[si], solid.edges);
        prepared.edge_count += solid.edges.size();
        for (const auto& edge : solid.edges)
            all_normals.push_back(edge.normal);
    }
    sort(all_normals.begin(), all_normals.end(), exact_normal_less);
    all_normals.erase(unique(all_normals.begin(), all_normals.end(), exact_normal_equal), all_normals.end());
    prepared.solid_normals = move(all_normals);
    for (auto& solid : prepared.solids) {
        for (auto& edge : solid.edges) {
            const auto where = lower_bound(prepared.solid_normals.begin(), prepared.solid_normals.end(),
                                           edge.normal, exact_normal_less);
            if (where == prepared.solid_normals.end() || !exact_normal_equal(*where, edge.normal))
                throw runtime_error("internal exact-normal index mismatch");
            edge.normal_index = static_cast<uint32_t>(where - prepared.solid_normals.begin());
        }
    }
    return prepared;
}

static ExactMovingGeometry prepare_exact_moving_geometry(const Polygon& reflected) {
    ExactMovingGeometry moving;
    collect_edge_supports(reflected, moving.edges);
    return moving;
}

// Build exactly the same Minkowski supporting planes as minkowski(), using
// precomputed polygon supports. The only remaining per-solid work is the
// cross-support terms for the moving edge normals.
static void append_prepared_minkowski_planes(vector<Plane>& planes, const Polygon& solid,
                                             const Polygon& reflected,
                                             const ExactSolidGeometry& solid_geometry,
                                             const ExactMovingGeometry& moving_geometry, double guard) {
    planes.clear();
    planes.reserve(solid_geometry.edges.size() + moving_geometry.edges.size());
    for (const auto& edge : solid_geometry.edges) {
        planes.push_back({edge.normal, support(reflected, edge.normal) + edge.support - guard});
    }
    for (const auto& edge : moving_geometry.edges)
        planes.push_back({edge.normal, support(solid, edge.normal) + edge.support - guard});
}

// Cell-local exact subtraction. The translation domain can contain many
// disjoint convex cells. For each solid, only cells whose bbox can meet that
// solid's Minkowski forbidden region need to be clipped; every other cell is
// copied unchanged. Cell bounds are cached once per solid and support data is
// precomputed per arrangement / per reflected piece.
static Result at_angle_local_cells(const Polygon& outer, const Pieces& moving, const Pieces& solids,
                                   cavity_filter::Window room, double angle, double guard, Budget* budget,
                                   const vector<Bounds>& solid_bounds, const SolidBoxIndex& solid_index,
                                   const PreparedExactGeometry* exact_geometry) {
    if (moving.empty())
        return Result::possible;
    if (room.empty())
        return Result::excluded;
    const bool use_prepared = exact_geometry && exact_geometry->solids.size() == solids.size();
    const double c = cos(angle), s = sin(angle);
    const vector<uint32_t>& order = solid_index.priority_order();
    Pieces domain{rectangle(room)};
    vector<Bounds> domain_bounds;
    vector<Plane> prepared_planes;
    bool incomplete = false;
    for (const auto& piece : moving) {
        Polygon reflected;
        reflected.reserve(piece.size());
        for (Vec2 p : piece)
            reflected.push_back(rotate(p, c, s) * -1);
        const Bounds reflected_bounds = bounds_of(reflected);
        ExactMovingGeometry moving_geometry;
        if (use_prepared)
            moving_geometry = prepare_exact_moving_geometry(reflected);
        for (uint32_t si : order) {
            if (budget && budget->expired())
                return Result::unresolved;
            const Bounds& sb = solid_bounds[si];
            const Bounds minkowski_bounds{sb.lo_x + reflected_bounds.lo_x, sb.hi_x + reflected_bounds.hi_x,
                                          sb.lo_y + reflected_bounds.lo_y, sb.hi_y + reflected_bounds.hi_y};
            domain_bounds.resize(domain.size());
            for (size_t ci = 0; ci < domain.size(); ++ci)
                domain_bounds[ci] = bounds_of(domain[ci]);
            bool may_intersect = false;
            for (const auto& cell_bounds : domain_bounds) {
                if (bounds_overlap(minkowski_bounds, cell_bounds, 1e-7)) {
                    may_intersect = true;
                    break;
                }
            }
            if (!may_intersect) {
                if (budget)
                    ++budget->minkowski_bbox_skips;
                continue;
            }
            const vector<Plane>* forbidden = nullptr;
            if (use_prepared) {
                append_prepared_minkowski_planes(prepared_planes, solids[si], reflected,
                                                 exact_geometry->solids[si], moving_geometry, guard);
                forbidden = &prepared_planes;
            } else {
                prepared_planes = minkowski(solids[si], reflected, guard);
                forbidden = &prepared_planes;
            }
            Pieces next;
            next.reserve(domain.size());
            for (size_t ci = 0; ci < domain.size(); ++ci) {
                if (budget && budget->expired())
                    return Result::unresolved;
                if (!bounds_overlap(minkowski_bounds, domain_bounds[ci], 1e-7)) {
                    next.push_back(move(domain[ci]));
                    continue;
                }
                Pieces local;
                local.push_back(move(domain[ci]));
                if (!subtract(local, *forbidden, 128, budget)) {
                    incomplete = true;
                    if (budget && !budget->expired())
                        budget->exact_cell_limit_exceeded = true;
                }
                if (next.size() + local.size() > 8192) {
                    if (budget)
                        budget->exact_cell_limit_exceeded = true;
                    return Result::unresolved;
                }
                next.insert(next.end(), make_move_iterator(local.begin()), move_iterator(local.end()));
            }
            domain = move(next);
            if (domain.empty())
                return Result::excluded;
        }
    }
    return incomplete ? Result::unresolved : Result::possible;
}

static Result at_angle(const Polygon& outer, const Pieces& moving, const Pieces& solids,
                       cavity_filter::Window room, double angle, double guard, Budget* budget = nullptr,
                       const vector<Bounds>* prepared_solid_bounds = nullptr,
                       const SolidBoxIndex* prepared_solid_index = nullptr,
                       const PreparedExactGeometry* prepared_exact_geometry = nullptr,
                       const Bounds* center_domain_bbox = nullptr, Vec2 center_local = {}) {
    const double c = cos(angle), s = sin(angle);
    Vec2 lo = rotate(outer.front(), c, s), hi = lo;
    for (Vec2 p : outer) {
        p = rotate(p, c, s);
        lo = {min(lo.x, p.x), min(lo.y, p.y)};
        hi = {max(hi.x, p.x), max(hi.y, p.y)};
    }
    room = cavity_filter::Window{room.lo - lo, room.hi - hi}.padded(guard);
    if (room.empty())
        return Result::excluded;
    if (center_domain_bbox) {
        const Vec2 center_shift = rotate(center_local, c, s);
        const Bounds q_limit{center_domain_bbox->lo_x - center_shift.x - guard,
                             center_domain_bbox->hi_x - center_shift.x + guard,
                             center_domain_bbox->lo_y - center_shift.y - guard,
                             center_domain_bbox->hi_y - center_shift.y + guard};
        room.lo.x = max(room.lo.x, q_limit.lo_x);
        room.lo.y = max(room.lo.y, q_limit.lo_y);
        room.hi.x = min(room.hi.x, q_limit.hi_x);
        room.hi.y = min(room.hi.y, q_limit.hi_y);
        if (room.empty())
            return Result::excluded;
    }
    vector<Bounds> local_solid_bounds;
    const vector<Bounds>* solid_bounds = prepared_solid_bounds;
    if (!solid_bounds) {
        local_solid_bounds.reserve(solids.size());
        for (const auto& solid : solids)
            local_solid_bounds.push_back(bounds_of(solid));
        solid_bounds = &local_solid_bounds;
    }
    if (prepared_solid_index && prepared_solid_index->size() == solids.size())
        return at_angle_local_cells(outer, moving, solids, room, angle, guard, budget, *solid_bounds,
                                    *prepared_solid_index, prepared_exact_geometry);
    Pieces domain{rectangle(room)};
    Bounds domain_bounds{room.lo.x, room.hi.x, room.lo.y, room.hi.y};
    bool incomplete = false;
    for (const auto& piece : moving) {
        Polygon reflected;
        for (Vec2 p : piece)
            reflected.push_back(rotate(p, c, s) * -1);
        const Bounds reflected_bounds = bounds_of(reflected);
        for (size_t si = 0; si < solids.size(); ++si) {
            if (budget && budget->expired())
                return Result::unresolved;
            const auto& solid = solids[si];
            const Bounds& sb = (*solid_bounds)[si];
            const Bounds minkowski_bounds{sb.lo_x + reflected_bounds.lo_x, sb.hi_x + reflected_bounds.hi_x,
                                          sb.lo_y + reflected_bounds.lo_y, sb.hi_y + reflected_bounds.hi_y};
            if (!bounds_overlap(minkowski_bounds, domain_bounds)) {
                if (budget)
                    ++budget->minkowski_bbox_skips;
                continue;
            }
            if (!subtract(domain, minkowski(solid, reflected, guard), 128, budget)) {
                incomplete = true;
                if (budget && !budget->expired())
                    budget->exact_cell_limit_exceeded = true;
            }
            if (domain.empty())
                return Result::excluded;
            const auto updated = bounds_of_pieces(domain);
            if (!updated)
                return Result::excluded;
            domain_bounds = *updated;
        }
    }
    return incomplete ? Result::unresolved : Result::possible;
}

static double inscribed_radius(const Pieces& pieces) {
    double radius = 0;
    for (const auto& piece : pieces) {
        Vec2 center{};
        for (Vec2 point : piece)
            center = center + point;
        center = center / static_cast<double>(piece.size());
        double local = numeric_limits<double>::infinity();
        normals(piece, [&](Vec2 n) { local = min(local, support(piece, n) - dot2(n, center)); });
        radius = max(radius, local);
    }
    return max(0., radius - cavity_filter::margin);
}

struct InscribedDisk {
    Vec2 center{};
    double radius = 0;
};

// Return a disk contained in the moving part for every rotation. The disk is
// centred at one convex piece centroid and uses that piece's minimum
// half-plane support distance.
static InscribedDisk moving_inscribed_disk(const Pieces& pieces) {
    InscribedDisk best;
    for (const auto& piece : pieces) {
        if (piece.size() < 3)
            continue;
        Vec2 center{};
        for (Vec2 point : piece)
            center = center + point;
        center = center / static_cast<double>(piece.size());
        double local = numeric_limits<double>::infinity();
        normals(piece, [&](Vec2 n) { local = min(local, support(piece, n) - dot2(n, center)); });
        local -= cavity_filter::margin;
        if (local > best.radius) {
            best.center = center;
            best.radius = local;
        }
    }
    if (!(best.radius > 0))
        best = {};
    return best;
}

// A disk inside the part remains inside for every yaw. Use an octagon
// contained in that disk to prove that no centre can avoid the obstacles.
//
// The optional center_free_cells output exposes the conservative translation
// domain left after subtracting every inflated solid. It is published only
// when the whole subtraction completed without an expired budget, a failed
// subtract, or a cell-limit truncation. A partial domain is never a safe
// superset and therefore must not be used by a later conservative filter.
// When center_free_cells is null this function retains its original behavior
// exactly (including ignoring a failed subtract and continuing with the old
// larger domain).
static bool excludes_core(const Pieces& solids, cavity_filter::Window room, double radius, Budget& budget,
                          Pieces* center_free_cells = nullptr, bool* center_free_complete = nullptr) {
    if (center_free_complete)
        *center_free_complete = false;
    constexpr double guard = 4 * cavity_filter::margin;
    if (radius <= guard)
        return false;
    room = room.padded(guard - radius);
    if (room.empty())
        return true;
    const double diagonal = radius * sqrt(.5);
    const Polygon reflected{{radius, 0},  {diagonal, diagonal},   {0, radius},  {-diagonal, diagonal},
                            {-radius, 0}, {-diagonal, -diagonal}, {0, -radius}, {diagonal, -diagonal}};
    Pieces domain{rectangle(room)};
    bool complete = true;
    for (const auto& solid : solids) {
        if (budget.expired()) {
            if (center_free_cells)
                return false;
            return false;
        }
        // The production core-exclusion path historically used a 128-cell
        // cap and ignored overflow. When a caller asks for the center domain,
        // use a larger conservative representation so the domain can still be
        // published when complete. The cap remains a hard completeness gate:
        // overflow is never treated as a partial domain.
        const size_t max_cells = center_free_cells ? 4096 : 128;
        const bool subtracted = subtract(domain, minkowski(solid, reflected, guard), max_cells, &budget);
        if (!subtracted) {
            complete = false;
            // A partial domain is unusable as a conservative center domain.
            // Returning false asks the caller to fall back to the full solids
            // path; it can never introduce a false exclusion.
            if (center_free_cells) {
                if (budget.expired())
                    ++budget.source_center_domain_incomplete_budget;
                else
                    ++budget.source_center_domain_incomplete_cell_limit;
                return false;
            }
        }
        if (domain.empty())
            return true;
    }
    if (center_free_cells) {
        if (!complete || domain.empty())
            return false;
        *center_free_cells = move(domain);
        if (center_free_complete)
            *center_free_complete = true;
    }
    return false;
}

// A configuration-space supporting line has a fixed or rotating normal.
// Its offset is affine in cos(angle), sin(angle). These are all the possible
// supporting lines, including inactive ones when the supporting vertex changes.
enum class LineKind : uint8_t { unknown = 0, wall = 1, obstacle_fixed = 2, obstacle_rotating = 3 };
enum class DomainState : uint8_t { unfiltered = 0, empty = 1, arc = 2, full = 3 };

// A support vertex is active only while its support direction lies in a
// (possibly wrapping) angular interval. The line arrangement can be screened
// by intersecting these domains before any pair/triple equation is built.
struct Line {
    Vec2 normal, point;
    double base;
    bool rotating;
    LineKind kind = LineKind::unknown;
    DomainState domain_state = DomainState::unfiltered;
    double domain_begin = 0;  // normalised to [0,2*pi)
    double domain_length = 0; // 0 is a single tangent angle; 2*pi is full turn
    // World-space contact feature used by the local spatial index. A point is
    // stored as a degenerate segment. Keeping the source feature (rather than
    // just the infinite support line) lets us reject pairs of contacts that
    // are farther apart than the moving part's diameter.
    bool has_feature = false;
    bool feature_is_segment = false;
    Vec2 feature_a{}, feature_b{};
    // The corresponding feature on the moving outline. Fixed/wall lines use
    // one moving vertex (a point); rotating lines use the moving edge (a
    // segment). The fixed distance range between two moving features gives a
    // strong necessary condition for simultaneous contacts.
    bool has_moving_feature = false;
    bool moving_feature_is_segment = false;
    Vec2 moving_feature_a{}, moving_feature_b{};
};

// Production wrapper implemented once in face_localization.hpp.  It applies
// the same conservative inscribed-cavity line filter used by the layout gate;
// the declaration is placed here so any_yaw() (defined before the localization
// module is included) can call it without an include cycle.
bool localize_support_lines_for_exact_prune(vector<Line>& lines, const Pieces& solids, const Pieces& moving,
                                            cavity_filter::Window room, Budget& budget);

// Conservative source-solid pre-screen implemented once in
// face_localization.hpp. It consumes the conservative center-free cells
// already produced by excludes_core() and reports a keep mask for obstacle
// support-line generation only. It never performs a second cavity erosion.
// A missing/incomplete center domain, failed result, expired budget, or
// no useful reduction returns keep all true and used=false; callers must
// then retain the original complete solid set.
struct SourceSolidScreenResult {
    bool used = false;
    vector<uint8_t> keep;
    size_t solids_before = 0;
    size_t solids_after = 0;
};

SourceSolidScreenResult screen_source_solids_for_exact_prune(const Pieces& solids, const Pieces& moving,
                                                             const Pieces* center_free_cells, Budget& budget);

struct SupportDomain {
    DomainState state = DomainState::empty;
    double begin = 0, length = 0;
};

static constexpr double domain_two_pi = 2 * acos(-1.);

static double domain_wrap(double angle) {
    angle = remainder(angle, domain_two_pi);
    if (angle < 0)
        angle += domain_two_pi;
    if (angle >= domain_two_pi)
        angle -= domain_two_pi;
    return angle;
}

// beta(theta) = beta0 + sign*theta. Convert a support-direction interval to
// a closed interval in theta coordinates.
static SupportDomain make_support_domain(double beta_lo, double beta_hi, double beta0, int sign) {
    double length = beta_hi - beta_lo;
    if (!(length >= 0) || !isfinite(length))
        return {};
    if (length >= domain_two_pi - 1e-12) {
        return {DomainState::full, 0, domain_two_pi};
    }
    const double theta_lo = sign > 0 ? beta_lo - beta0 : beta0 - beta_hi;
    return {DomainState::arc, domain_wrap(theta_lo), length};
}

static bool same_point(Vec2 a, Vec2 b, double tolerance = 1e-10) {
    return abs(a.x - b.x) <= tolerance && abs(a.y - b.y) <= tolerance;
}

static bool point_on_segment(Vec2 p, Vec2 a, Vec2 b, double tolerance = 1e-9) {
    const Vec2 edge = b - a;
    const double length2 = dot2(edge, edge);
    if (length2 <= 1e-24)
        return same_point(p, a, tolerance);
    const double scale = max(1., sqrt(length2));
    if (abs(cross2(edge, p - a)) > tolerance * scale)
        return false;
    const double t = dot2(p - a, edge) / length2;
    return t >= -tolerance && t <= 1 + tolerance;
}

// For a direction beta, mark which input vertices can attain the maximum dot
// product. Each strict hull vertex owns the angular wedge between the two
// adjacent edge outward normals. Collinear boundary vertices get a zero-width
// domain at their edge normal so exact tangencies are not discarded.
static vector<SupportDomain> support_domains(const Polygon& points, double beta0, int sign) {
    vector<SupportDomain> result(points.size());
    if (points.empty())
        return result;
    auto hull = cavity_shape::convex_hull(points);
    if (hull.empty())
        return result;
    if (hull.size() == 1) {
        for (auto& domain : result)
            domain = {DomainState::full, 0, domain_two_pi};
        return result;
    }
    if (hull.size() == 2) {
        const Vec2 a = hull[0], b = hull[1];
        const double alpha = atan2(b.y - a.y, b.x - a.x);
        const auto a_domain =
            make_support_domain(alpha + acos(-1.) / 2, alpha + 3 * acos(-1.) / 2, beta0, sign);
        const auto b_domain = make_support_domain(alpha - acos(-1.) / 2, alpha + acos(-1.) / 2, beta0, sign);
        bool has_collinear_interior = false;
        for (const Vec2 p : points)
            if (!same_point(p, a) && !same_point(p, b) && point_on_segment(p, a, b))
                has_collinear_interior = true;
        for (size_t i = 0; i < points.size(); ++i) {
            if (same_point(points[i], a))
                result[i] = a_domain;
            else if (same_point(points[i], b))
                result[i] = b_domain;
            else if (point_on_segment(points[i], a, b)) {
                // A point inside a degenerate support edge ties at two
                // antipodal normals. We only carry one interval per line, so
                // keep the conservative full domain for this rare case.
                result[i] = {DomainState::full, 0, domain_two_pi};
            }
        }
        (void)has_collinear_interior;
        return result;
    }
    if (signed_area(hull) < 0)
        reverse(hull.begin(), hull.end());
    const size_t m = hull.size();
    vector<double> beta(m);
    for (size_t i = 0; i < m; ++i) {
        const Vec2 edge = hull[(i + 1) % m] - hull[i];
        beta[i] = atan2(-edge.x, edge.y);
        if (beta[i] < 0)
            beta[i] += domain_two_pi;
    }
    // The edge outward normals must be increasing around the CCW hull.
    for (size_t i = 1; i < m; ++i) {
        while (beta[i] <= beta[i - 1] + 1e-13)
            beta[i] += domain_two_pi;
    }
    for (size_t i = 0; i < m; ++i) {
        const double lo = i ? beta[i - 1] : beta[m - 1] - domain_two_pi;
        const double hi = beta[i];
        const auto domain = make_support_domain(lo, hi, beta0, sign);
        for (size_t j = 0; j < points.size(); ++j)
            if (same_point(points[j], hull[i]))
                result[j] = domain;
    }
    for (size_t i = 0; i < points.size(); ++i) {
        if (result[i].state != DomainState::empty)
            continue;
        for (size_t edge = 0; edge < m; ++edge) {
            const Vec2 a = hull[edge], b = hull[(edge + 1) % m];
            if (!point_on_segment(points[i], a, b))
                continue;
            const Vec2 direction = b - a;
            const double normal_beta = atan2(-direction.x, direction.y);
            if (result[i].state == DomainState::empty)
                result[i] = make_support_domain(normal_beta, normal_beta, beta0, sign);
            break;
        }
    }
    return result;
}

static bool point_on_ring_boundary(const Poly& poly, Vec2 point, double tolerance) {
    if (point_on_segment(point, poly.outer.back(), poly.outer.front(), tolerance))
        return true;
    for (size_t i = 0; i + 1 < poly.outer.size(); ++i)
        if (point_on_segment(point, poly.outer[i], poly.outer[i + 1], tolerance))
            return true;
    for (const auto& hole : poly.holes) {
        if (hole.empty())
            continue;
        if (point_on_segment(point, hole.back(), hole.front(), tolerance))
            return true;
        for (size_t i = 0; i + 1 < hole.size(); ++i)
            if (point_on_segment(point, hole[i], hole[i + 1], tolerance))
                return true;
    }
    return false;
}

static bool point_on_any_boundary(const vector<const Poly*>& sources, Vec2 point, double tolerance = 1e-7) {
    for (const Poly* poly : sources)
        if (poly && point_on_ring_boundary(*poly, point, tolerance))
            return true;
    return false;
}

static bool edge_on_any_boundary(const vector<const Poly*>& sources, Vec2 a, Vec2 b,
                                 double tolerance = 1e-7) {
    if (sources.empty())
        return true;
    const Vec2 midpoint = (a + b) / 2;
    return point_on_any_boundary(sources, a, tolerance) && point_on_any_boundary(sources, b, tolerance) &&
           point_on_any_boundary(sources, midpoint, tolerance);
}

static Polygon filter_boundary_vertices(const Polygon& cell, const vector<const Poly*>& sources) {
    if (sources.empty())
        return cell;
    Polygon result;
    for (Vec2 point : cell)
        if (point_on_any_boundary(sources, point))
            result.push_back(point);
    return result;
}

template <class MakeLine>
static void append_support_group(vector<Line>& lines, const Polygon& points, Vec2 support_direction, int sign,
                                 LineKind kind, const MakeLine& make, Budget& budget, Vec2 feature_a = {},
                                 Vec2 feature_b = {}, bool feature_segment = false,
                                 Vec2 moving_feature_a = {}, Vec2 moving_feature_b = {},
                                 bool moving_feature_segment = false) {
    ++budget.support_groups;
    const auto domains = support_domains(points, atan2(support_direction.y, support_direction.x), sign);
    for (size_t i = 0; i < points.size(); ++i) {
        Line line = make(points[i]);
        line.kind = kind;
        line.domain_state = domains[i].state;
        line.domain_begin = domains[i].begin;
        line.domain_length = domains[i].length;
        line.has_feature = true;
        if (kind == LineKind::obstacle_rotating) {
            // The source feature of a rotating-obstacle support line is the
            // fixed solid vertex p used to build the line. feature_a/feature_b
            // are intentionally unset by the caller for this kind.
            line.feature_is_segment = false;
            line.feature_a = points[i];
            line.feature_b = points[i];
        } else {
            line.feature_is_segment = feature_segment;
            line.feature_a = feature_segment ? feature_a : points[i];
            line.feature_b = feature_segment ? feature_b : points[i];
        }
        line.has_moving_feature = true;
        line.moving_feature_is_segment = moving_feature_segment;
        line.moving_feature_a = moving_feature_segment ? moving_feature_a : points[i];
        line.moving_feature_b = moving_feature_segment ? moving_feature_b : points[i];
        lines.push_back(move(line));
    }
    budget.support_lines_generated += points.size();
}

static bool domain_is_full(const Line& line) {
    return line.domain_state == DomainState::unfiltered || line.domain_state == DomainState::full;
}

// Closed angular interval as up to two ordinary [lo,hi] segments.
static vector<pair<double, double>> domain_segments(const Line& line) {
    if (domain_is_full(line))
        return {{0, domain_two_pi}};
    if (line.domain_state == DomainState::empty)
        return {};
    double begin = domain_wrap(line.domain_begin);
    double length = max(0., min(line.domain_length, domain_two_pi));
    if (length > 0 && begin + length > domain_two_pi) {
        return {{begin, domain_two_pi}, {0, begin + length - domain_two_pi}};
    }
    return {{begin, begin + length}};
}

static double circular_distance(double a, double b) {
    const double d = abs(domain_wrap(a - b));
    return min(d, domain_two_pi - d);
}

static bool domain_contains(const Line& line, double angle, double tolerance) {
    if (domain_is_full(line))
        return true;
    if (line.domain_state == DomainState::empty)
        return false;
    const double length = max(0., min(line.domain_length, domain_two_pi));
    if (length <= 1e-14)
        return circular_distance(line.domain_begin, angle) <= tolerance;
    double delta = domain_wrap(angle - line.domain_begin);
    return delta <= length + tolerance || domain_two_pi - delta <= tolerance;
}

static bool domains_intersect(const Line& a, const Line& b, double tolerance) {
    if (a.domain_state == DomainState::empty || b.domain_state == DomainState::empty)
        return false;
    if (domain_is_full(a) || domain_is_full(b))
        return true;
    const auto first = domain_segments(a), second = domain_segments(b);
    for (const auto& x : first)
        for (const auto& y : second)
            if (max(x.first, y.first) <= min(x.second, y.second) + tolerance)
                return true;
    return false;
}

// For closed circular arcs, a nonempty triple intersection contains an
// endpoint of at least one arc. Checking all six endpoints is exact up to the
// supplied conservative tolerance.
static bool domains_intersect(const Line& a, const Line& b, const Line& c, double tolerance) {
    if (a.domain_state == DomainState::empty || b.domain_state == DomainState::empty ||
        c.domain_state == DomainState::empty)
        return false;
    if (!domains_intersect(a, b, tolerance) || !domains_intersect(a, c, tolerance) ||
        !domains_intersect(b, c, tolerance))
        return false;
    if (domain_is_full(a) && domain_is_full(b) && domain_is_full(c))
        return true;
    array<const Line*, 3> lines{&a, &b, &c};
    for (const Line* line : lines) {
        if (domain_is_full(*line))
            continue;
        const double candidate[2] = {domain_wrap(line->domain_begin),
                                     domain_wrap(line->domain_begin + line->domain_length)};
        for (double angle : candidate) {
            bool inside = true;
            for (const Line* other : lines)
                inside &= domain_contains(*other, angle, tolerance);
            if (inside)
                return true;
        }
    }
    return false;
}

struct ScalarInterval {
    double lo, hi;
};

static ScalarInterval interval_add(ScalarInterval a, ScalarInterval b) {
    return {a.lo + b.lo, a.hi + b.hi};
}
static ScalarInterval interval_sub(ScalarInterval a, ScalarInterval b) {
    return {a.lo - b.hi, a.hi - b.lo};
}
static ScalarInterval interval_mul(ScalarInterval a, ScalarInterval b) {
    const array<double, 4> values{a.lo * b.lo, a.lo * b.hi, a.hi * b.lo, a.hi * b.hi};
    return {*min_element(values.begin(), values.end()), *max_element(values.begin(), values.end())};
}
static bool interval_divide(ScalarInterval a, ScalarInterval b, ScalarInterval& result) {
    if (b.lo <= 0 && b.hi >= 0)
        return false;
    const array<double, 4> values{a.lo / b.lo, a.lo / b.hi, a.hi / b.lo, a.hi / b.hi};
    result = {*min_element(values.begin(), values.end()), *max_element(values.begin(), values.end())};
    return isfinite(result.lo) && isfinite(result.hi);
}

static ScalarInterval cos_interval(double lo, double hi) {
    if (hi - lo >= domain_two_pi - 1e-12)
        return {-1, 1};
    double minimum = min(cos(lo), cos(hi)), maximum = max(cos(lo), cos(hi));
    auto include = [&](double critical, bool use_minimum) {
        double first = ceil((lo - critical) / domain_two_pi);
        for (double angle = critical + first * domain_two_pi; angle <= hi + 1e-14; angle += domain_two_pi) {
            if (use_minimum)
                minimum = min(minimum, cos(angle));
            else
                maximum = max(maximum, cos(angle));
        }
    };
    include(0, false);
    include(acos(-1.), true);
    return {minimum, maximum};
}

static ScalarInterval sin_interval(double lo, double hi) {
    if (hi - lo >= domain_two_pi - 1e-12)
        return {-1, 1};
    double minimum = min(sin(lo), sin(hi)), maximum = max(sin(lo), sin(hi));
    auto include = [&](double critical, bool use_minimum) {
        double first = ceil((lo - critical) / domain_two_pi);
        for (double angle = critical + first * domain_two_pi; angle <= hi + 1e-14; angle += domain_two_pi) {
            if (use_minimum)
                minimum = min(minimum, sin(angle));
            else
                maximum = max(maximum, sin(angle));
        }
    };
    include(acos(-1.) / 2, false);
    include(-acos(-1.) / 2, true);
    return {minimum, maximum};
}

struct LineAngleBounds {
    ScalarInterval nx, ny, offset;
    ScalarInterval nx_derivative, ny_derivative, offset_derivative;
};

static LineAngleBounds line_angle_bounds(const Line& line, double lo, double hi) {
    const auto c = cos_interval(lo, hi), s = sin_interval(lo, hi);
    const auto [x, y] = line.normal;
    const auto [px, py] = line.point;
    ScalarInterval nx{x, x}, ny{y, y};
    ScalarInterval nx_derivative{0, 0}, ny_derivative{0, 0};
    if (line.rotating) {
        nx = interval_sub(interval_mul({x, x}, c), interval_mul({y, y}, s));
        ny = interval_add(interval_mul({x, x}, s), interval_mul({y, y}, c));
        nx_derivative = interval_sub(interval_mul({-x, -x}, s), interval_mul({y, y}, c));
        ny_derivative = interval_sub(interval_mul({x, x}, c), interval_mul({y, y}, s));
    }
    const double a = x * px + y * py;
    // R(theta)*n has dot(R(theta)*n,p)=a*cos(theta)+b*sin(theta) with
    // b=x*py-y*px. A fixed normal dotted with R(theta)*p uses the opposite
    // sine term, b=-x*py+y*px.
    const double b = line.rotating ? x * py - y * px : -x * py + y * px;
    const ScalarInterval offset =
        interval_add({line.base, line.base}, interval_add(interval_mul({a, a}, c), interval_mul({b, b}, s)));
    const ScalarInterval offset_derivative = interval_add(interval_mul({-a, -a}, s), interval_mul({b, b}, c));
    return {nx, ny, offset, nx_derivative, ny_derivative, offset_derivative};
}

static Vec2 rotate_point(Vec2 point, double c, double s) {
    return {c * point.x - s * point.y, s * point.x + c * point.y};
}

struct LineAtAngle {
    Vec2 normal;
    double offset;
};

static LineAtAngle line_at_angle(const Line& line, double angle) {
    const double c = cos(angle), s = sin(angle);
    if (line.rotating) {
        const Vec2 normal = rotate_point(line.normal, c, s);
        return {normal, line.base + dot2(normal, line.point)};
    }
    return {line.normal, line.base + dot2(line.normal, rotate_point(line.point, c, s))};
}

static double point_segment_distance_squared(Vec2 point, Vec2 a, Vec2 b) {
    const Vec2 edge = b - a;
    const double length2 = dot2(edge, edge);
    if (length2 <= 1e-24)
        return dot2(point - a, point - a);
    double t = dot2(point - a, edge) / length2;
    t = max(0., min(1., t));
    const Vec2 closest = a + edge * t;
    return dot2(point - closest, point - closest);
}

static bool segments_intersect(Vec2 a, Vec2 b, Vec2 c, Vec2 d) {
    auto orientation = [](Vec2 p, Vec2 q, Vec2 r) {
        const double value = cross2(q - p, r - p);
        return value > 0 ? 1 : value < 0 ? -1 : 0;
    };
    const int o1 = orientation(a, b, c), o2 = orientation(a, b, d);
    const int o3 = orientation(c, d, a), o4 = orientation(c, d, b);
    if (o1 != o2 && o3 != o4)
        return true;
    auto on_segment = [](Vec2 p, Vec2 q, Vec2 r) {
        return q.x >= min(p.x, r.x) && q.x <= max(p.x, r.x) && q.y >= min(p.y, r.y) && q.y <= max(p.y, r.y);
    };
    if (o1 == 0 && on_segment(a, c, b))
        return true;
    if (o2 == 0 && on_segment(a, d, b))
        return true;
    if (o3 == 0 && on_segment(c, a, d))
        return true;
    if (o4 == 0 && on_segment(c, b, d))
        return true;
    return false;
}

struct DistanceRange {
    double lower, upper;
};

static double point_point_distance(Vec2 a, Vec2 b) {
    return sqrt(dot2(a - b, a - b));
}

// Distance between one point chosen from each feature ranges over a closed
// interval. For convex point/segment features the extrema are attained at
// endpoints (minimum additionally on segment intersections).
static DistanceRange distance_range(bool segment_a, Vec2 a0, Vec2 a1, bool segment_b, Vec2 b0, Vec2 b1) {
    if (!segment_a && !segment_b) {
        const double distance = point_point_distance(a0, b0);
        return {distance, distance};
    }
    if (!segment_a) {
        const double lower = sqrt(point_segment_distance_squared(a0, b0, b1));
        const double upper = max(point_point_distance(a0, b0), point_point_distance(a0, b1));
        return {lower, upper};
    }
    if (!segment_b) {
        const double lower = sqrt(point_segment_distance_squared(b0, a0, a1));
        const double upper = max(point_point_distance(b0, a0), point_point_distance(b0, a1));
        return {lower, upper};
    }
    double lower = 0;
    if (!segments_intersect(a0, a1, b0, b1))
        lower = sqrt(
            min({point_segment_distance_squared(a0, b0, b1), point_segment_distance_squared(a1, b0, b1),
                 point_segment_distance_squared(b0, a0, a1), point_segment_distance_squared(b1, a0, a1)}));
    const double upper = max({point_point_distance(a0, b0), point_point_distance(a0, b1),
                              point_point_distance(a1, b0), point_point_distance(a1, b1)});
    return {lower, upper};
}

struct AxisBox {
    double lo_x, hi_x, lo_y, hi_y;
};

static AxisBox expanded_source_box(const Line& line, double radius) {
    const double lo_x = min(line.feature_a.x, line.feature_b.x) - radius;
    const double hi_x = max(line.feature_a.x, line.feature_b.x) + radius;
    const double lo_y = min(line.feature_a.y, line.feature_b.y) - radius;
    const double hi_y = max(line.feature_a.y, line.feature_b.y) + radius;
    return {lo_x, hi_x, lo_y, hi_y};
}

static bool boxes_intersect(const AxisBox& a, const AxisBox& b, double tolerance = 1e-6) {
    return max(a.lo_x, b.lo_x) <= min(a.hi_x, b.hi_x) + tolerance &&
           max(a.lo_y, b.lo_y) <= min(a.hi_y, b.hi_y) + tolerance;
}

static bool boxes_intersect(const AxisBox& a, const AxisBox& b, const AxisBox& c, double tolerance = 1e-6) {
    return max({a.lo_x, b.lo_x, c.lo_x}) <= min({a.hi_x, b.hi_x, c.hi_x}) + tolerance &&
           max({a.lo_y, b.lo_y, c.lo_y}) <= min({a.hi_y, b.hi_y, c.hi_y}) + tolerance;
}

static bool feature_boxes_may_share_center(const Line& a, const Line& b, double radius) {
    if (!(radius > 0) || !a.has_feature || !b.has_feature)
        return true;
    return boxes_intersect(expanded_source_box(a, radius), expanded_source_box(b, radius));
}

static bool feature_boxes_may_share_center(const Line& a, const Line& b, const Line& c, double radius) {
    if (!(radius > 0) || !a.has_feature || !b.has_feature || !c.has_feature)
        return true;
    return boxes_intersect(expanded_source_box(a, radius), expanded_source_box(b, radius),
                           expanded_source_box(c, radius));
}

static optional<DistanceRange> pair_contact_distance_intersection(const Line& a, const Line& b) {
    if (!a.has_feature || !b.has_feature || !a.has_moving_feature || !b.has_moving_feature)
        return nullopt;
    const auto source = distance_range(a.feature_is_segment, a.feature_a, a.feature_b, b.feature_is_segment,
                                       b.feature_a, b.feature_b);
    const auto moving = distance_range(a.moving_feature_is_segment, a.moving_feature_a, a.moving_feature_b,
                                       b.moving_feature_is_segment, b.moving_feature_a, b.moving_feature_b);
    const double lower = max(source.lower, moving.lower);
    const double upper = min(source.upper, moving.upper);
    if (lower > upper + 1e-6)
        return nullopt;
    return DistanceRange{lower, max(lower, upper)};
}

static bool triple_contact_distances_maybe_consistent(const Line& a, const Line& b, const Line& c) {
    const auto ab = pair_contact_distance_intersection(a, b);
    const auto bc = pair_contact_distance_intersection(b, c);
    const auto ca = pair_contact_distance_intersection(c, a);
    if (!ab || !bc || !ca)
        return false;
    constexpr double tolerance = 1e-6;
    auto minimum_absolute_difference = [](DistanceRange x, DistanceRange y) {
        if (x.upper < y.lower)
            return y.lower - x.upper;
        if (y.upper < x.lower)
            return x.lower - y.upper;
        return 0.;
    };
    if (ab->upper + bc->upper + tolerance < ca->lower)
        return false;
    if (bc->upper + ca->upper + tolerance < ab->lower)
        return false;
    if (ca->upper + ab->upper + tolerance < bc->lower)
        return false;
    if (minimum_absolute_difference(*bc, *ca) > ab->upper + tolerance)
        return false;
    if (minimum_absolute_difference(*ca, *ab) > bc->upper + tolerance)
        return false;
    if (minimum_absolute_difference(*ab, *bc) > ca->upper + tolerance)
        return false;
    return true;
}

static bool contact_features_can_coexist(const Line& a, const Line& b, double moving_diameter,
                                         double spatial_radius = 0) {
    if (!feature_boxes_may_share_center(a, b, spatial_radius))
        return false;
    if (!a.has_feature || !b.has_feature)
        return true;
    if (!a.has_moving_feature || !b.has_moving_feature) {
        if (moving_diameter <= 0)
            return true;
        const auto source = distance_range(a.feature_is_segment, a.feature_a, a.feature_b,
                                           b.feature_is_segment, b.feature_a, b.feature_b);
        return source.lower <= moving_diameter + 1e-6;
    }
    const auto source = distance_range(a.feature_is_segment, a.feature_a, a.feature_b, b.feature_is_segment,
                                       b.feature_a, b.feature_b);
    const auto moving = distance_range(a.moving_feature_is_segment, a.moving_feature_a, a.moving_feature_b,
                                       b.moving_feature_is_segment, b.moving_feature_a, b.moving_feature_b);
    constexpr double guard = 1e-6;
    return !(source.upper + guard < moving.lower || moving.upper + guard < source.lower);
}

static double moving_outline_diameter(const Polygon& outer) {
    double diameter2 = 0;
    for (size_t i = 0; i < outer.size(); ++i)
        for (size_t j = i + 1; j < outer.size(); ++j)
            diameter2 = max(diameter2, dot2(outer[i] - outer[j], outer[i] - outer[j]));
    return sqrt(diameter2);
}

static pair<Vec2, double> moving_spatial_circle(const Pieces& pieces) {
    if (pieces.empty())
        return {{0, 0}, 0};
    size_t best = 0;
    double best_area = abs(signed_area(pieces[0]));
    for (size_t i = 1; i < pieces.size(); ++i) {
        const double area = abs(signed_area(pieces[i]));
        if (area > best_area) {
            best = i;
            best_area = area;
        }
    }
    Vec2 center{};
    for (Vec2 point : pieces[best])
        center = center + point;
    if (!pieces[best].empty())
        center = center / static_cast<double>(pieces[best].size());
    double radius2 = 0;
    for (const auto& piece : pieces)
        for (Vec2 point : piece)
            radius2 = max(radius2, dot2(point - center, point - center));
    return {center, sqrt(radius2)};
}

static bool interval_bbox_hits_feature(ScalarInterval x, ScalarInterval y, bool is_segment, Vec2 a, Vec2 b,
                                       double tolerance) {
    if (!is_segment) {
        return x.lo <= a.x + tolerance && x.hi >= a.x - tolerance && y.lo <= a.y + tolerance &&
               y.hi >= a.y - tolerance;
    }
    const Vec2 direction = b - a;
    if (len2(direction) <= 1e-24)
        return interval_bbox_hits_feature(x, y, false, a, b, tolerance);
    const ScalarInterval projected = interval_add(interval_mul({direction.x, direction.x}, x),
                                                  interval_mul({direction.y, direction.y}, y));
    const double first = dot2(direction, a), second = dot2(direction, b);
    const double scale = sqrt(dot2(direction, direction));
    return projected.hi >= min(first, second) - tolerance * scale &&
           projected.lo <= max(first, second) + tolerance * scale;
}

// Given a conservative box for the translation q and the yaw interval, test
// whether the support-line contact point can lie on both its fixed source
// feature and its moving feature. This is a necessary condition for the line
// to participate in a two-contact event.
static bool contact_point_maybe_on_features(const Line& line, ScalarInterval qx, ScalarInterval qy,
                                            ScalarInterval c_range, ScalarInterval s_range,
                                            double tolerance) {
    if (!line.has_feature || !line.has_moving_feature)
        return true;
    if (!line.rotating) {
        if (line.moving_feature_is_segment)
            return true;
        const Vec2 point = line.moving_feature_a;
        const ScalarInterval rotated_x = interval_sub(interval_mul({point.x, point.x}, c_range),
                                                      interval_mul({point.y, point.y}, s_range));
        const ScalarInterval rotated_y = interval_add(interval_mul({point.x, point.x}, s_range),
                                                      interval_mul({point.y, point.y}, c_range));
        const ScalarInterval contact_x = interval_add(qx, rotated_x);
        const ScalarInterval contact_y = interval_add(qy, rotated_y);
        return interval_bbox_hits_feature(contact_x, contact_y, line.feature_is_segment, line.feature_a,
                                          line.feature_b, tolerance);
    }
    if (line.feature_is_segment)
        return true;
    const Vec2 source = line.feature_a;
    const ScalarInterval dx = interval_sub({source.x, source.x}, qx);
    const ScalarInterval dy = interval_sub({source.y, source.y}, qy);
    // R(-theta) (source-q) = (c*dx+s*dy, -s*dx+c*dy)
    const ScalarInterval local_x = interval_add(interval_mul(c_range, dx), interval_mul(s_range, dy));
    const ScalarInterval local_y = interval_sub(interval_mul(c_range, dy), interval_mul(s_range, dx));
    return interval_bbox_hits_feature(local_x, local_y, line.moving_feature_is_segment, line.moving_feature_a,
                                      line.moving_feature_b, tolerance);
}

// Conservative test: can the intersection of the two support lines at some
// angle in their common active domain place the whole moving outline inside
// the box? If not, no triple containing this pair can describe a valid pose.
static bool pair_translation_may_fit(const Polygon& outer, cavity_filter::Window room, const Line& a,
                                     const Line& b, double moving_diameter, double spatial_radius,
                                     const Pieces* free_cells = nullptr) {
    constexpr double domain_tolerance = 1e-9;
    constexpr double reject_margin = 1e-7;
    if (!contact_features_can_coexist(a, b, moving_diameter, spatial_radius))
        return false;
    if (!domains_intersect(a, b, domain_tolerance))
        return false;
    const auto first = domain_segments(a), second = domain_segments(b);
    bool had_overlap = false, uncertain = false;
    for (const auto& sa : first)
        for (const auto& sb : second) {
            double lo = max(sa.first, sb.first);
            double hi = min(sa.second, sb.second);
            if (lo > hi + domain_tolerance)
                continue;
            had_overlap = true;
            lo = max(0., lo - domain_tolerance);
            hi = min(domain_two_pi, hi + domain_tolerance);
            if (hi < lo)
                continue;
            const auto A = line_angle_bounds(a, lo, hi);
            const auto B = line_angle_bounds(b, lo, hi);
            const ScalarInterval det = interval_sub(interval_mul(A.nx, B.ny), interval_mul(A.ny, B.nx));
            if (det.lo <= 0 && det.hi >= 0) {
                uncertain = true;
                continue;
            }
            const ScalarInterval det_derivative = interval_add(
                interval_sub(interval_mul(A.nx_derivative, B.ny), interval_mul(A.ny_derivative, B.nx)),
                interval_sub(interval_mul(A.nx, B.ny_derivative), interval_mul(A.ny, B.nx_derivative)));
            const ScalarInterval numx =
                interval_sub(interval_mul(A.offset, B.ny), interval_mul(B.offset, A.ny));
            const ScalarInterval numy =
                interval_sub(interval_mul(A.nx, B.offset), interval_mul(B.nx, A.offset));
            const ScalarInterval numx_derivative =
                interval_add(interval_sub(interval_mul(A.offset_derivative, B.ny),
                                          interval_mul(B.offset_derivative, A.ny)),
                             interval_sub(interval_mul(A.offset, B.ny_derivative),
                                          interval_mul(B.offset, A.ny_derivative)));
            const ScalarInterval numy_derivative =
                interval_add(interval_sub(interval_mul(A.nx_derivative, B.offset),
                                          interval_mul(B.nx_derivative, A.offset)),
                             interval_sub(interval_mul(A.nx, B.offset_derivative),
                                          interval_mul(B.nx, A.offset_derivative)));
            ScalarInterval qx_direct, qy_direct;
            if (!interval_divide(numx, det, qx_direct) || !interval_divide(numy, det, qy_direct)) {
                uncertain = true;
                continue;
            }
            const ScalarInterval det_squared = interval_mul(det, det);
            ScalarInterval qx_derivative, qy_derivative;
            if (!interval_divide(
                    interval_sub(interval_mul(numx_derivative, det), interval_mul(numx, det_derivative)),
                    det_squared, qx_derivative)) {
                uncertain = true;
                continue;
            }
            if (!interval_divide(
                    interval_sub(interval_mul(numy_derivative, det), interval_mul(numy, det_derivative)),
                    det_squared, qy_derivative)) {
                uncertain = true;
                continue;
            }
            const double middle = midpoint(lo, hi), half_width = (hi - lo) / 2;
            const auto at_a = line_at_angle(a, middle), at_b = line_at_angle(b, middle);
            const double middle_det = cross2(at_a.normal, at_b.normal);
            if (abs(middle_det) <= 1e-15) {
                uncertain = true;
                continue;
            }
            const double middle_qx = (at_a.offset * at_b.normal.y - at_b.offset * at_a.normal.y) / middle_det;
            const double middle_qy = (at_a.normal.x * at_b.offset - at_b.normal.x * at_a.offset) / middle_det;
            const double qx_radius =
                max(abs(qx_derivative.lo), abs(qx_derivative.hi)) * half_width + reject_margin;
            const double qy_radius =
                max(abs(qy_derivative.lo), abs(qy_derivative.hi)) * half_width + reject_margin;
            ScalarInterval qx{max(qx_direct.lo, middle_qx - qx_radius),
                              min(qx_direct.hi, middle_qx + qx_radius)};
            ScalarInterval qy{max(qy_direct.lo, middle_qy - qy_radius),
                              min(qy_direct.hi, middle_qy + qy_radius)};
            if (qx.lo > qx.hi + 1e-9 || qy.lo > qy.hi + 1e-9) {
                uncertain = true;
                continue;
            }
            if (qx.lo > qx.hi)
                qx = {min(qx.lo, qx.hi), max(qx.lo, qx.hi)};
            if (qy.lo > qy.hi)
                qy = {min(qy.lo, qy.hi), max(qy.lo, qy.hi)};
            const auto contact_c = cos_interval(lo, hi), contact_s = sin_interval(lo, hi);
            if (!contact_point_maybe_on_features(a, qx, qy, contact_c, contact_s, reject_margin) ||
                !contact_point_maybe_on_features(b, qx, qy, contact_c, contact_s, reject_margin))
                continue;
            if (free_cells && !free_cells->empty()) {
                bool near_free_cell = false;
                for (const auto& cell : *free_cells) {
                    Vec2 cell_lo = cell.front(), cell_hi = cell.front();
                    for (Vec2 point : cell) {
                        cell_lo = {min(cell_lo.x, point.x), min(cell_lo.y, point.y)};
                        cell_hi = {max(cell_hi.x, point.x), max(cell_hi.y, point.y)};
                    }
                    if (qx.hi >= cell_lo.x - reject_margin && qx.lo <= cell_hi.x + reject_margin &&
                        qy.hi >= cell_lo.y - reject_margin && qy.lo <= cell_hi.y + reject_margin) {
                        near_free_cell = true;
                        break;
                    }
                }
                if (!near_free_cell)
                    continue;
            }
            const double c = cos(middle), s = sin(middle);
            const auto& c_range = contact_c;
            const auto& s_range = contact_s;
            bool all_vertices_can_fit = true;
            for (Vec2 point : outer) {
                const Vec2 rotated = rotate_point(point, c, s);
                const double rotation_derivative_bound = sqrt(dot2(point, point));
                const double world_x_radius =
                    (max(abs(qx_derivative.lo), abs(qx_derivative.hi)) + rotation_derivative_bound) *
                        half_width +
                    reject_margin;
                const double world_y_radius =
                    (max(abs(qy_derivative.lo), abs(qy_derivative.hi)) + rotation_derivative_bound) *
                        half_width +
                    reject_margin;
                const double world_x = middle_qx + rotated.x;
                const double world_y = middle_qy + rotated.y;
                const ScalarInterval derivative_world_x{world_x - world_x_radius, world_x + world_x_radius};
                const ScalarInterval derivative_world_y{world_y - world_y_radius, world_y + world_y_radius};
                const ScalarInterval rotated_x = interval_sub(interval_mul({point.x, point.x}, c_range),
                                                              interval_mul({point.y, point.y}, s_range));
                const ScalarInterval rotated_y = interval_add(interval_mul({point.x, point.x}, s_range),
                                                              interval_mul({point.y, point.y}, c_range));
                const ScalarInterval direct_world_x = interval_add(qx, rotated_x);
                const ScalarInterval direct_world_y = interval_add(qy, rotated_y);
                const double lo_x = max(derivative_world_x.lo, direct_world_x.lo);
                const double hi_x = min(derivative_world_x.hi, direct_world_x.hi);
                const double lo_y = max(derivative_world_y.lo, direct_world_y.lo);
                const double hi_y = min(derivative_world_y.hi, direct_world_y.hi);
                if (hi_x + reject_margin < lo_x || hi_y + reject_margin < lo_y) {
                    all_vertices_can_fit = false;
                    break;
                }
                if (hi_x < room.lo.x - reject_margin || lo_x > room.hi.x + reject_margin ||
                    hi_y < room.lo.y - reject_margin || lo_y > room.hi.y + reject_margin) {
                    all_vertices_can_fit = false;
                    break;
                }
            }
            if (all_vertices_can_fit)
                return true;
        }
    if (uncertain)
        return true;
    return false;
}

static void canonicalize_lines(vector<Line>& lines);

static void screen_support_lines(vector<Line>& lines, Budget& budget) {
    canonicalize_lines(lines);
    const size_t before = lines.size();
    lines.erase(remove_if(lines.begin(), lines.end(),
                          [](const Line& line) { return line.domain_state == DomainState::empty; }),
                lines.end());
    budget.support_lines_kept = lines.size();
    budget.support_lines_empty_removed += before - lines.size();
    for (const auto& line : lines) {
        if (line.kind == LineKind::wall)
            ++budget.wall_lines_kept;
        else if (line.kind == LineKind::obstacle_fixed)
            ++budget.fixed_lines_kept;
        else if (line.kind == LineKind::obstacle_rotating)
            ++budget.rotating_lines_kept;
        if (line.domain_state == DomainState::arc && line.domain_length <= 1e-14)
            ++budget.point_domain_lines;
    }
}

using Linear = array<long double, 3>;
using Quadratic = array<long double, 6>;
using Polynomial = vector<long double>;

static Linear offset(const Line& line) {
    const auto [x, y] = line.normal;
    const auto [u, v] = line.point;
    return {line.base, dot2(line.normal, line.point), line.rotating ? x * v - y * u : y * u - x * v};
}

static void product(Quadratic& out, Linear a, Linear b, long double factor) {
    constexpr int term[3][3] = {{0, 1, 2}, {1, 3, 4}, {2, 4, 5}};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            out[term[i][j]] += factor * a[i] * b[j];
}

static long double evaluate(const Polynomial& poly, long double x) {
    long double value = 0;
    for (auto coefficient = poly.rbegin(); coefficient != poly.rend(); ++coefficient)
        value = value * x + *coefficient;
    return value;
}

// Derivative roots split the quartic into monotone pieces. Refine roots
// of an event equation only; this never subdivides the yaw search space.
static vector<long double> roots(Polynomial poly) {
    const long double resolution = 128 * numeric_limits<long double>::epsilon();
    while (poly.size() > 1 && poly.back() == 0)
        poly.pop_back();
    if (poly.size() < 2)
        return {};
    const long double scale = accumulate(poly.begin(), poly.end(), 0.L,
                                         [](long double total, long double x) { return total + abs(x); });
    if (poly.size() == 2) {
        const long double x = -poly[0] / poly[1];
        return x >= -1 && x <= 1 ? vector<long double>{x} : vector<long double>{};
    }
    Polynomial derivative;
    for (size_t i = 1; i < poly.size(); ++i)
        derivative.push_back(i * poly[i]);
    auto ends = roots(move(derivative));
    ends.insert(ends.begin(), -1);
    ends.push_back(1);
    vector<long double> answer;
    for (size_t i = 0; i < ends.size(); ++i) {
        const long double at = evaluate(poly, ends[i]);
        if (abs(at) <= resolution * scale)
            answer.push_back(ends[i]);
        if (i + 1 == ends.size())
            break;
        long double left = ends[i], right = ends[i + 1];
        if ((at < 0) == (evaluate(poly, right) < 0))
            continue;
        for (int step = 0; step < 60; ++step) {
            const long double middle = midpoint(left, right);
            if ((evaluate(poly, middle) < 0) == (at < 0))
                left = middle;
            else
                right = middle;
        }
        answer.push_back(midpoint(left, right));
    }
    return answer;
}

static void add_events(Quadratic q, bool reverse_frame, vector<double>& angles) {
    auto [a, b, c, d, e, f] = q;
    if (a == 0 && b == 0 && c == 0 && d == 0 && e == 0 && f == 0)
        return;
    // t = tan(angle/2). Two bounded charts avoid the singularity at pi.
    for (int chart = 0; chart < 2; ++chart) {
        for (auto t : roots({a + b + d, 2 * (c + e), 2 * a - 2 * d + 4 * f, 2 * (c - e), a - b + d})) {
            const double angle = static_cast<double>(2 * atan(t) + chart * acos(-1.L));
            angles.push_back(reverse_frame ? -angle : angle);
        }
        b = -b;
        c = -c;
    }
}

static void merge_coincident_events(vector<double>& angles) {
    const double full_turn = 2 * acos(-1.);
    for (auto& angle : angles)
        angle = remainder(angle, full_turn);
    sort(angles.begin(), angles.end());
    size_t used = 0;
    for (double angle : angles)
        // Only collapse bit-identical events. Approximate merging changes the
        // set of critical angles with GPU readback grouping; keeping every
        // distinct computed angle is the conservative choice for the proof.
        if (!used || angle != angles[used - 1])
            angles[used++] = angle;
    angles.resize(used);
}

static optional<pair<Quadratic, bool>> triple_equation(Line a, Line b, Line c) {
    if (a.rotating != b.rotating) {
        if (a.rotating == c.rotating)
            swap(b, c);
        else
            swap(a, c);
    }
    const bool reverse_frame = a.rotating;
    if (reverse_frame) {
        a.rotating = false;
        b.rotating = false;
        c.rotating = !c.rotating;
    }
    const double det = cross2(a.normal, b.normal);
    if (det == 0)
        return nullopt;
    const auto u = offset(a), v = offset(b), w = offset(c);
    Linear x{}, y{};
    for (size_t l = 0; l < 3; ++l) {
        x[l] = u[l] * b.normal.y - v[l] * a.normal.y;
        y[l] = a.normal.x * v[l] - b.normal.x * u[l];
    }
    Quadratic q{-det * w[0], -det * w[1], -det * w[2], 0, 0, 0};
    product(q, c.rotating ? Linear{0, c.normal.x, -c.normal.y} : Linear{c.normal.x, 0, 0}, x, 1);
    product(q, c.rotating ? Linear{0, c.normal.y, c.normal.x} : Linear{c.normal.y, 0, 0}, y, 1);
    return pair{q, reverse_frame};
}

static void canonicalize_lines(vector<Line>& lines) {
    auto key = [](const Line& line) {
        // Identical geometry can come from multiple source features with
        // different active domains. Keep those domains separate; merging them
        // into one conservative full-turn line would destroy the candidate
        // screening this path relies on.
        return tuple{line.rotating,
                     line.normal.x,
                     line.normal.y,
                     offset(line),
                     static_cast<int>(line.kind),
                     static_cast<int>(line.domain_state),
                     line.domain_begin,
                     line.domain_length,
                     line.feature_a.x,
                     line.feature_a.y,
                     line.feature_b.x,
                     line.feature_b.y,
                     line.feature_is_segment,
                     line.moving_feature_a.x,
                     line.moving_feature_a.y,
                     line.moving_feature_b.x,
                     line.moving_feature_b.y,
                     line.moving_feature_is_segment};
    };
    sort(lines.begin(), lines.end(), [&](const Line& a, const Line& b) { return key(a) < key(b); });
    lines.erase(
        unique(lines.begin(), lines.end(), [&](const Line& a, const Line& b) { return key(a) == key(b); }),
        lines.end());
}

// Critical angles of a support-line arrangement have two sources:
//  * a support-vertex switch (an endpoint of an active-domain arc), and
//  * coincidence of two parallel support lines (only pairs within one
//    parallel-normal class need an offset equation).
// For a rotating/fixed pair the determinant is A*cos(theta)+B*sin(theta), so
// the angle depends only on the two directions. Enumerating unique directions
// replaces the old O(N^2) pass over every line pair.
static bool add_pair_event_angles(const vector<Line>& lines, vector<double>& angles, Budget& budget) {
    constexpr double domain_tolerance = 1e-9;
    constexpr double direction_group_tolerance = 1e-8;
    auto add_angle = [&](double angle) {
        angles.push_back(remainder(angle, domain_two_pi));
    };
    for (const auto& line : lines) {
        if (line.domain_state == DomainState::arc) {
            add_angle(line.domain_begin);
            add_angle(line.domain_begin + line.domain_length);
            ++budget.pair_domain_events;
        }
    }
    struct DirectionLine {
        uint32_t index;
        double angle; // canonical direction modulo pi
        bool rotating;
    };
    vector<DirectionLine> directions;
    directions.reserve(lines.size());
    auto canonical_angle = [](Vec2 n) {
        double length = sqrt(dot2(n, n));
        if (length <= 1e-24)
            return 0.;
        n = n / length;
        double angle = atan2(n.y, n.x);
        if (angle < 0)
            angle += acos(-1.);
        if (angle >= acos(-1.))
            angle -= acos(-1.);
        return angle;
    };
    for (uint32_t i = 0; i < lines.size(); ++i) {
        if (lines[i].has_feature || lines[i].domain_state != DomainState::empty)
            directions.push_back({i, canonical_angle(lines[i].normal), lines[i].rotating});
    }
    sort(directions.begin(), directions.end(), [](const DirectionLine& a, const DirectionLine& b) {
        return tuple{a.rotating, a.angle, a.index} < tuple{b.rotating, b.angle, b.index};
    });
    vector<Line> rotating_representatives, fixed_representatives;
    vector<double> rotating_direction_angles, fixed_direction_angles;
    for (const auto& direction : directions) {
        auto& reps = direction.rotating ? rotating_representatives : fixed_representatives;
        auto& known = direction.rotating ? rotating_direction_angles : fixed_direction_angles;
        if (known.empty() || direction.angle != known.back()) {
            known.push_back(direction.angle);
            reps.push_back(lines[direction.index]);
        }
    }
    for (const auto& rotating : rotating_representatives)
        for (const auto& fixed : fixed_representatives) {
            if (budget.expired())
                return false;
            const Vec2 a = rotating.normal, b = fixed.normal;
            const double A = a.x * b.y - a.y * b.x;
            const double B = -a.y * b.y - a.x * b.x;
            if (abs(A) < 1e-18 && abs(B) < 1e-18)
                continue;
            ++budget.pair_normal_angle_pairs;
            const double phase = atan2(B, A);
            add_angle(phase + acos(-1.) / 2);
            add_angle(phase - acos(-1.) / 2);
        }
    // Same-flag parallel lines: only those can have a line-coincidence event.
    // Group by canonical direction, then evaluate the original linear offset
    // equation inside each class.
    for (size_t first = 0; first < directions.size();) {
        size_t last = first + 1;
        while (last < directions.size() && directions[last].rotating == directions[first].rotating &&
               abs(directions[last].angle - directions[first].angle) <= direction_group_tolerance)
            ++last;
        for (size_t i = first; i < last; ++i)
            for (size_t j = i + 1; j < last; ++j) {
                if (budget.expired())
                    return false;
                const auto& a = lines[directions[i].index];
                const auto& b = lines[directions[j].index];
                ++budget.pair_combinations;
                if (!domains_intersect(a, b, domain_tolerance)) {
                    ++budget.pair_domain_rejected;
                    continue;
                }
                if (!contact_features_can_coexist(a, b, budget.moving_contact_diameter,
                                                  budget.moving_spatial_radius)) {
                    ++budget.pair_spatial_rejected;
                    continue;
                }
                const double det = cross2(a.normal, b.normal);
                if (det != 0)
                    continue; // only exact parallel pairs are pair events
                const double dot = dot2(a.normal, b.normal);
                const auto u = offset(a), v = offset(b);
                const int sign = dot > 0 ? 1 : -1;
                add_events({u[0] - sign * v[0], u[1] - sign * v[1], u[2] - sign * v[2], 0, 0, 0}, false,
                           angles);
                ++budget.event_equations;
                ++budget.pair_offset_equations;
            }
        first = last;
    }
    return true;
}

static bool critical_events(vector<Line> lines, vector<double>& angles, Budget& budget,
                            bool include_triples = true, const Polygon* outer = nullptr,
                            const cavity_filter::Window* room = nullptr, const Pieces* free_cells = nullptr) {
    canonicalize_lines(lines);
#ifdef PACKER_BENCH_CAPTURE_NOFIT_LINES
    PACKER_BENCH_CAPTURE_NOFIT_LINES(lines);
#endif
    size_t merge_at = 20000;
    auto add = [&](Quadratic q, bool reverse_frame) {
        ++budget.event_equations;
        add_events(q, reverse_frame, angles);
        if (angles.size() >= merge_at) {
            merge_coincident_events(angles);
            merge_at = angles.size() + 4096;
        }
        return !budget.expired();
    };
    if (!add_pair_event_angles(lines, angles, budget))
        return false;
    if (!include_triples)
        return true;
    constexpr double domain_tolerance = 1e-9;

    const size_t n = lines.size();
    if (n >= 3)
        budget.triple_combinations += n * (n - 1) * (n - 2) / 6;
    for (size_t i = 0; i < n; ++i)
        for (size_t j = i + 1; j < n; ++j) {
            if (budget.expired())
                return false;
            if (!domains_intersect(lines[i], lines[j], domain_tolerance)) {
                budget.triple_domain_rejected += n - (j + 1);
                continue;
            }
            if (outer && room &&
                !pair_translation_may_fit(*outer, *room, lines[i], lines[j], budget.moving_contact_diameter,
                                          budget.moving_spatial_radius, free_cells)) {
                budget.triple_spatial_rejected += n - (j + 1);
                continue;
            }
            for (size_t k = j + 1; k < n; ++k) {
                if (((k - j) & 63u) == 0 && budget.expired())
                    return false;
                if (!domains_intersect(lines[i], lines[j], lines[k], domain_tolerance)) {
                    ++budget.triple_domain_rejected;
                    continue;
                }
                if (!feature_boxes_may_share_center(lines[i], lines[j], lines[k],
                                                    budget.moving_spatial_radius) ||
                    !triple_contact_distances_maybe_consistent(lines[i], lines[j], lines[k])) {
                    ++budget.triple_spatial_rejected;
                    continue;
                }
                if (outer && room &&
                    (!pair_translation_may_fit(*outer, *room, lines[i], lines[k],
                                               budget.moving_contact_diameter, budget.moving_spatial_radius,
                                               free_cells) ||
                     !pair_translation_may_fit(*outer, *room, lines[j], lines[k],
                                               budget.moving_contact_diameter, budget.moving_spatial_radius,
                                               free_cells))) {
                    ++budget.triple_spatial_rejected;
                    continue;
                }
                const auto equation = triple_equation(lines[i], lines[j], lines[k]);
                if (equation) {
                    ++budget.triple_equations;
                    if (!add(equation->first, equation->second))
                        return false;
                }
            }
        }
    return true;
}

static Result any_yaw(const Polygon& outer, const Pieces& moving, const Pieces& solids,
                      cavity_filter::Window room, Budget& budget,
                      const vector<const Poly*>& moving_boundary_sources = {},
                      const vector<const Poly*>& solid_boundary_sources = {},
                      const Pieces* precomputed_center_free_cells = nullptr) {
    constexpr double event_guard = 2 * cavity_filter::margin;
    constexpr double check_guard = 4 * cavity_filter::margin;
    if (budget.expired())
        return Result::unresolved;
    if (budget.metrics_enabled) {
        ++budget.yaw_projection_checks;
        ++budget.active_solids_samples;
        budget.active_solids_min = min(budget.active_solids_min, solids.size());
        budget.active_solids_max = max(budget.active_solids_max, solids.size());
        budget.active_solids_sum += static_cast<long double>(solids.size());
        const size_t n = solids.size();
        const size_t bucket = n == 0    ? 0
                              : n == 1  ? 1
                              : n <= 3  ? 2
                              : n <= 7  ? 3
                              : n <= 15 ? 4
                              : n <= 31 ? 5
                              : n <= 63 ? 6
                                        : 7;
        ++budget.active_solids_histogram[bucket];
    }
    vector<Bounds> solid_angle_bounds;
    solid_angle_bounds.reserve(solids.size());
    for (const auto& solid : solids)
        solid_angle_bounds.push_back(bounds_of(solid));
    const SolidBoxIndex solid_angle_index(solids);
    const auto exact_geometry = prepare_exact_geometry(solids);
    Result at_zero = Result::unresolved;
    {
        ScopedBudgetTimer timer(budget, budget.exact_zero_angle_ms);
        at_zero = at_angle(outer, moving, solids, room, 0, check_guard, &budget, &solid_angle_bounds,
                           &solid_angle_index, &exact_geometry);
    }
    if (at_zero != Result::excluded)
        return at_zero;

    // Conservative pre-screen runs after the unchanged at-zero exact check but
    // before the point-projection free-space erosion and before any support
    // line generation. The center-free domain was already computed by the
    // caller's excludes_core() pass, so this stage only performs bbox tests.
    // The keep mask affects obstacle support-line generation only; all exact
    // collision checks below retain the complete solids.
    vector<uint8_t> source_keep;
    if (budget.source_prescreen_enabled) {
        ++budget.source_prescreen_before_free_space;
        ScopedBudgetTimer prescreen_timer(budget, budget.source_prescreen_ms);
        auto screen =
            screen_source_solids_for_exact_prune(solids, moving, precomputed_center_free_cells, budget);
        prescreen_timer.stop();
        if (screen.used && screen.keep.size() == solids.size())
            source_keep = move(screen.keep);
    }

    optional<Pieces> free;
    {
        ScopedBudgetTimer timer(budget, budget.exact_free_space_ms);
        free = free_space(room, solids, event_guard, &budget);
    }
    if (free && free->empty())
        return Result::excluded;
    budget.free_space_projection = free ? &*free : nullptr;
    if (free) {
        budget.free_space_cells += free->size();
        Vec2 lo{0, 0}, hi{0, 0};
        bool first = true;
        for (const auto& cell : *free)
            for (Vec2 point : cell) {
                if (first) {
                    lo = hi = point;
                    first = false;
                } else {
                    lo = {min(lo.x, point.x), min(lo.y, point.y)};
                    hi = {max(hi.x, point.x), max(hi.y, point.y)};
                }
            }
        if (!first)
            budget.free_space_bbox_area += (hi.x - lo.x) * (hi.y - lo.y);
    }
    budget.moving_contact_diameter = moving_outline_diameter(outer);
    const auto [spatial_center, spatial_radius] = moving_spatial_circle(moving);
    budget.moving_spatial_center = spatial_center;
    budget.moving_spatial_radius = spatial_radius;

    // Generation is timed as one stage. If the budget expires inside a loop,
    // the RAII timer still accounts for the completed generation work.
    ScopedBudgetTimer generation_timer(budget, budget.support_line_generation_ms);
    vector<Line> lines;
    auto add_wall = [&](Vec2 n, double base, Vec2 feature_a, Vec2 feature_b) {
        append_support_group(
            lines, outer, n, -1, LineKind::wall, [&](Vec2 p) { return Line{n, p * -1, base, false}; }, budget,
            feature_a, feature_b, true);
    };
    add_wall({1, 0}, room.hi.x + event_guard, {room.hi.x, room.lo.y}, {room.hi.x, room.hi.y});
    add_wall({0, 1}, room.hi.y + event_guard, {room.lo.x, room.hi.y}, {room.hi.x, room.hi.y});
    add_wall({-1, 0}, -room.lo.x + event_guard, {room.lo.x, room.lo.y}, {room.lo.x, room.hi.y});
    add_wall({0, -1}, -room.lo.y + event_guard, {room.lo.x, room.lo.y}, {room.hi.x, room.lo.y});
    vector<Polygon> moving_points;
    moving_points.reserve(moving.size());
    for (const auto& part : moving)
        moving_points.push_back(filter_boundary_vertices(part, moving_boundary_sources));
    auto source_allowed = [&](size_t si) {
        return source_keep.empty() || source_keep[si] != 0;
    };
    vector<Polygon> solid_points(solids.size());
    for (size_t si = 0; si < solids.size(); ++si)
        if (source_allowed(si))
            solid_points[si] = filter_boundary_vertices(solids[si], solid_boundary_sources);
    for (size_t si = 0; si < solids.size(); ++si) {
        if (!source_allowed(si))
            continue;
        const auto& solid = solids[si];
        for (size_t mi = 0; mi < moving.size(); ++mi) {
            const auto& part = moving[mi];
            budget.raw_support_line_candidates += solid.size() * part.size() * 2;
            size_t solid_boundary_edges = 0, moving_boundary_edges = 0;
            for (size_t edge = 0; edge < solid.size(); ++edge) {
                const Vec2 a = solid[edge], b = solid[(edge + 1) % solid.size()];
                if (edge_on_any_boundary(solid_boundary_sources, a, b))
                    ++solid_boundary_edges;
            }
            for (size_t edge = 0; edge < part.size(); ++edge) {
                const Vec2 a = part[edge], b = part[(edge + 1) % part.size()];
                if (edge_on_any_boundary(moving_boundary_sources, a, b))
                    ++moving_boundary_edges;
            }
            if (!moving_points[mi].empty() && !solid_points[si].empty())
                budget.boundary_support_line_candidates += solid_boundary_edges * moving_points[mi].size() +
                                                           moving_boundary_edges * solid_points[si].size();
        }
    }
    for (size_t si = 0; si < solids.size(); ++si) {
        if (!source_allowed(si))
            continue;
        const auto& solid = solids[si];
        const auto& solid_vertices = solid_points[si];
        for (size_t mi = 0; mi < moving.size(); ++mi) {
            if (budget.expired())
                return Result::unresolved;
            const auto& part = moving[mi];
            const auto& moving_vertices = moving_points[mi];
            if (moving_vertices.empty() || solid_vertices.empty())
                continue;
            for (size_t edge = 0; edge < solid.size(); ++edge) {
                const Vec2 a = solid[edge], b = solid[(edge + 1) % solid.size()];
                if (!edge_on_any_boundary(solid_boundary_sources, a, b) || len2(b - a) <= 1e-24)
                    continue;
                const Vec2 n = perp_right(b - a) / len2(b - a);
                append_support_group(
                    lines, moving_vertices, {-n.x, -n.y}, -1, LineKind::obstacle_fixed,
                    [&](Vec2 p) { return Line{n, p * -1, support(solid, n) - event_guard, false}; }, budget,
                    a, b, true);
            }
            for (size_t edge = 0; edge < part.size(); ++edge) {
                const Vec2 a = part[edge], b = part[(edge + 1) % part.size()];
                if (!edge_on_any_boundary(moving_boundary_sources, a, b) || len2(b - a) <= 1e-24)
                    continue;
                const Vec2 n = (perp_right(b - a) / len2(b - a)) * -1;
                append_support_group(
                    lines, solid_vertices, n, +1, LineKind::obstacle_rotating,
                    [&](Vec2 p) { return Line{n, p, support(part, n * -1) - event_guard, true}; }, budget, {},
                    {}, false, a, b, true);
            }
        }
    }
    screen_support_lines(lines, budget);
    generation_timer.stop();

    const size_t lines_before_localization = lines.size();
    if (budget.metrics_enabled) {
        budget.support_lines_before += lines_before_localization;
        ++budget.support_line_samples;
    }
    if (budget.line_localization_enabled) {
        ++budget.support_localization_checks;
        ScopedBudgetTimer localization_timer(budget, budget.support_localization_ms);
        localize_support_lines_for_exact_prune(lines, solids, moving, room, budget);
    }
    const size_t lines_after_localization = lines.size();
    if (budget.metrics_enabled) {
        budget.support_lines_after += lines_after_localization;
        budget.support_lines_min = min(budget.support_lines_min, lines_after_localization);
        budget.support_lines_max = max(budget.support_lines_max, lines_after_localization);
        budget.support_lines_sum += static_cast<long double>(lines_after_localization);
    }

    if (budget.backend) {
        if (auto observed = budget.backend->try_any_yaw(outer, moving, solids, room, lines, budget))
            return *observed;
    }
    vector<double> angles;
    ++budget.arrangements_started;
    bool critical_ok = false;
    {
        ScopedBudgetTimer timer(budget, budget.critical_events_ms);
        critical_ok =
            critical_events(move(lines), angles, budget, true, &outer, &room, budget.free_space_projection);
    }
    if (!critical_ok)
        return Result::unresolved;
    ++budget.arrangements_completed;
    merge_coincident_events(angles);
    // Feasibility is closed (touches are allowed). If angle zero was excluded
    // but any pose exists, its first feasible angle is a boundary event.
    {
        ScopedBudgetTimer timer(budget, budget.at_angle_verification_ms);
        for (double angle : angles) {
            if (budget.expired())
                return Result::unresolved;
            ++budget.critical_angles;
            const auto result = at_angle(outer, moving, solids, room, angle, check_guard, &budget,
                                         &solid_angle_bounds, &solid_angle_index, &exact_geometry);
            if (result != Result::excluded)
                return result;
        }
    }
    return Result::excluded;
}

struct Obstacle {
    const Poly* footprint;
    double bottom, top;
    mutable optional<Pieces> pieces;
};

static Result check(const Poly& poly, const Pieces& moving, double height, cavity_filter::Window room,
                    double ceiling, const vector<Obstacle>& obstacles, bool floor_only, Budget& budget,
                    double radius = 0.) {
    if (height <= 2 * geometric_epsilon)
        return Result::unresolved;
    const double low = -geometric_epsilon;
    const double high = min(ceiling - height + geometric_epsilon,
                            floor_only ? geometric_epsilon : numeric_limits<double>::infinity());
    if (high < low)
        return Result::excluded;
    // Between the two vertical contact events of each obstacle, the
    // projection that a prism must avoid is constant.
    constexpr double z_guard = 2 * geometric_epsilon;
    vector<double> events{low, high};
    for (const auto& obstacle : obstacles) {
        events.push_back(clamp(obstacle.bottom - height + z_guard, low, high));
        events.push_back(clamp(obstacle.top - z_guard, low, high));
    }
    sort(events.begin(), events.end());
    events.erase(unique(events.begin(), events.end()), events.end());
    set<vector<size_t>> seen;
    bool unresolved = false;
    for (size_t i = 0; i < events.size(); ++i)
        for (int point = 0; point <= 1; ++point) {
            if (!point && i + 1 == events.size())
                continue;
            if (budget.expired())
                return Result::unresolved;
            ScopedBudgetTimer projection_setup_timer(budget, budget.z_projection_setup_ms);
            const double z = point ? events[i] : midpoint(events[i], events[i + 1]);
            vector<size_t> active;
            for (size_t j = 0; j < obstacles.size(); ++j) {
                const auto& obstacle = obstacles[j];
                if (obstacle.top - obstacle.bottom <= z_guard)
                    continue;
                if (obstacle.bottom - height + z_guard < z && z < obstacle.top - z_guard)
                    active.push_back(j);
            }
            if (!seen.insert(active).second)
                continue;
            Pieces solids;
            for (size_t j : active) {
                const auto& obstacle = obstacles[j];
                if (!obstacle.pieces)
                    obstacle.pieces = decompose(*obstacle.footprint, &budget);
                if (budget.expired())
                    return Result::unresolved;
                if (!obstacle.pieces)
                    continue;
                solids.insert(solids.end(), obstacle.pieces->begin(), obstacle.pieces->end());
            }
            ++budget.projections;
            projection_setup_timer.stop();
            Pieces center_free_cells;
            bool center_free_available = false;
            bool core_excluded = false;
            {
                ScopedBudgetTimer core_timer(budget, budget.core_exclusion_ms);
                core_excluded =
                    excludes_core(solids, room, radius, budget,
                                  budget.source_prescreen_enabled ? &center_free_cells : nullptr,
                                  budget.source_prescreen_enabled ? &center_free_available : nullptr);
            }
            if (core_excluded) {
                ++budget.core_exclusions;
                continue;
            }
            vector<const Poly*> solid_boundary_sources;
            solid_boundary_sources.reserve(active.size());
            for (size_t j : active)
                solid_boundary_sources.push_back(obstacles[j].footprint);
            const auto result =
                any_yaw(poly.outer, moving, solids, room, budget, {&poly}, solid_boundary_sources,
                        center_free_available ? &center_free_cells : nullptr);
            if (result == Result::possible)
                return result;
            unresolved |= result == Result::unresolved;
        }
    return unresolved ? Result::unresolved : Result::excluded;
}
}
