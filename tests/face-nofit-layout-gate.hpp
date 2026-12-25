#include "face-nofit-gate-options.hpp"

namespace nofit_bench {
struct GateStats {
    size_t arrangements = 0, triple_combinations = 0, triples_submitted = 0;
    size_t triples_total = 0, triples_domain_rejected = 0, triples_spatial_rejected = 0;
    size_t triples_after_pair_graph = 0, pair_feasible_edges = 0;
    size_t free_space_cells = 0;
    double free_space_bbox_area = 0;
    size_t pairs_total = 0, pairs_domain_rejected = 0, pairs_spatial_rejected = 0;
    size_t support_lines = 0, support_lines_generated = 0, support_lines_empty_removed = 0,
           support_groups = 0;
    size_t cavity_localized_support_lines = 0;
    size_t local_verification_solids = 0;
    size_t cavity_eroded_cells = 0;
    double moving_inscribed_radius = 0;
    size_t raw_support_line_candidates = 0, boundary_support_line_candidates = 0;
    size_t pair_bbox_candidates = 0;
    size_t wall_lines = 0, fixed_lines = 0, rotating_lines = 0, point_domain_lines = 0;
    size_t minkowski_bbox_skips = 0;
    size_t angles_examined = 0, cpu_fallbacks = 0;
    size_t roots_outside_room = 0, roots_outside_free_space = 0, roots_outside_center_free_space = 0;
    size_t gpu_root_records = 0;
    size_t readback_group_size = 0;
    size_t free_space_local_triples_upper = 0, free_space_max_local_lines = 0;
    double free_space_local_lines_mean = 0;
    double free_space_index_build_ms = 0;
    double kernel_ms = 0;
    double root_parse_ms = 0, exact_verify_ms = 0;
    double gpu_submit_ms = 0, gpu_readback_ms = 0;
    double pipeline_wait_ms = 0, enumeration_wait_ms = 0, pair_generation_wait_ms = 0;
    double cavity_localization_ms = 0;
    double cache_lookup_ms = 0, cache_compute_ms = 0, cache_store_ms = 0;
    size_t cache_hits = 0, cache_misses = 0, cache_bypasses = 0;
    size_t cache_geometry_hits = 0, cache_full_hits = 0;
    size_t cache_inserts = 0, cache_evictions = 0;
    size_t geometry_cache_inserts = 0, geometry_cache_evictions = 0;
    size_t line_cache_inserts = 0, line_cache_evictions = 0;
    size_t cache_entries = 0, cache_bytes = 0;
    size_t geometry_cache_entries = 0, geometry_cache_bytes = 0;
    size_t line_cache_entries = 0, line_cache_bytes = 0;
    bool cache_enabled = true;
    bool small_batch_fast_path = false;
    bool verify_worker_pool = false;
};

struct GateContext {
    // Owned by layout_gate()/the active probe.  The GPU device pointer is a
    // non-owning view that is cleared when a probe finishes; all other stages
    // receive this context by reference and never consult process globals.
    const Compute* device = nullptr;
    GateStats stats;
    bool debug = false;
    const GateOptions* options = nullptr;
};

static void gate_log(const GateContext& context, const char* format, ...) {
    if (!context.debug)
        return;
    va_list args;
    va_start(args, format);
    fprintf(stderr, "[nofit-debug] ");
    vfprintf(stderr, format, args);
    fprintf(stderr, "\n");
    fflush(stderr);
    va_end(args);
}

static double elapsed_ms(Clock::time_point start) {
    return chrono::duration<double, milli>(Clock::now() - start).count();
}

class VerifyWorkerPool {
    size_t worker_count_ = 0;
    mutex mutex_;
    condition_variable work_cv_, done_cv_;
    function<void(unsigned)> task_;
    uint64_t generation_ = 0;
    size_t active_ = 0, limit_ = 0;
    bool stop_ = false;
    vector<jthread> workers_;

    void worker_loop(unsigned id, uint64_t initial_generation) {
        uint64_t seen = initial_generation;
        for (;;) {
            function<void(unsigned)> task;
            {
                unique_lock lock(mutex_);
                work_cv_.wait(lock, [&] { return stop_ || generation_ != seen; });
                if (stop_)
                    return;
                seen = generation_;
                if (id >= limit_)
                    continue;
                task = task_;
            }
            task(id);
            {
                lock_guard lock(mutex_);
                if (--active_ == 0)
                    done_cv_.notify_all();
            }
        }
    }

public:
    explicit VerifyWorkerPool(unsigned worker_count) : worker_count_(worker_count) {
        workers_.reserve(worker_count_);
        for (unsigned id = 0; id < worker_count_; ++id)
            workers_.emplace_back([this, id] { worker_loop(id, 0); });
    }
    void run(function<void(unsigned)> task, unsigned limit) {
        unique_lock lock(mutex_);
        task_ = move(task);
        limit_ = min<size_t>(limit, worker_count_);
        active_ = limit_;
        ++generation_;
        work_cv_.notify_all();
        done_cv_.wait(lock, [&] { return active_ == 0; });
        task_ = nullptr;
    }
    ~VerifyWorkerPool() {
        {
            lock_guard lock(mutex_);
            stop_ = true;
        }
        work_cv_.notify_all();
        for (auto& worker : workers_)
            if (worker.joinable())
                worker.join();
    }
};

struct AxisBox {
    double lo_x, hi_x, lo_y, hi_y;
};

static bool axis_boxes_intersect(const AxisBox& a, const AxisBox& b) {
    return max(a.lo_x, b.lo_x) <= min(a.hi_x, b.hi_x) + 1e-9 &&
           max(a.lo_y, b.lo_y) <= min(a.hi_y, b.hi_y) + 1e-9;
}

static AxisBox intersect_axis_boxes(const AxisBox& a, const AxisBox& b) {
    return {max(a.lo_x, b.lo_x), min(a.hi_x, b.hi_x), max(a.lo_y, b.lo_y), min(a.hi_y, b.hi_y)};
}

class FreeSpaceOccupancy {
    double lo_x = 0, hi_x = 0, lo_y = 0, hi_y = 0;
    double cell_size = 4;
    int nx = 1, ny = 1;
    vector<uint32_t> prefix; // 2D summed-area table of marked cells
public:
    FreeSpaceOccupancy() = default;
    explicit FreeSpaceOccupancy(const Pieces& cells) {
        if (cells.empty())
            return;
        lo_x = hi_x = cells.front().front().x;
        lo_y = hi_y = cells.front().front().y;
        for (const auto& cell : cells)
            for (Vec2 point : cell) {
                lo_x = min(lo_x, point.x);
                hi_x = max(hi_x, point.x);
                lo_y = min(lo_y, point.y);
                hi_y = max(hi_y, point.y);
            }
        nx = clamp(static_cast<int>(ceil((hi_x - lo_x) / cell_size)), 1, 2048);
        ny = clamp(static_cast<int>(ceil((hi_y - lo_y) / cell_size)), 1, 2048);
        vector<uint8_t> marked(static_cast<size_t>(nx) * ny, 0);
        for (const auto& cell : cells) {
            double bx0 = cell.front().x, bx1 = cell.front().x;
            double by0 = cell.front().y, by1 = cell.front().y;
            for (Vec2 point : cell) {
                bx0 = min(bx0, point.x);
                bx1 = max(bx1, point.x);
                by0 = min(by0, point.y);
                by1 = max(by1, point.y);
            }
            const int x0 = clamp(static_cast<int>(floor((bx0 - lo_x) / cell_size)), 0, nx - 1);
            const int x1 = clamp(static_cast<int>(floor((bx1 - lo_x) / cell_size)), 0, nx - 1);
            const int y0 = clamp(static_cast<int>(floor((by0 - lo_y) / cell_size)), 0, ny - 1);
            const int y1 = clamp(static_cast<int>(floor((by1 - lo_y) / cell_size)), 0, ny - 1);
            for (int y = y0; y <= y1; ++y)
                for (int x = x0; x <= x1; ++x)
                    marked[static_cast<size_t>(y) * nx + x] = 1;
        }
        prefix.assign(static_cast<size_t>(nx + 1) * (ny + 1), 0);
        for (int y = 1; y <= ny; ++y)
            for (int x = 1; x <= nx; ++x) {
                const size_t row = static_cast<size_t>(y) * (nx + 1) + x;
                prefix[row] = marked[static_cast<size_t>(y - 1) * nx + (x - 1)] + prefix[row - 1] +
                              prefix[row - (nx + 1)] - prefix[row - (nx + 2)];
            }
    }
    bool box_may_intersect(const AxisBox& box) const {
        if (nx <= 0 || ny <= 0)
            return false;
        constexpr double tolerance = 1e-9;
        if (box.hi_x < lo_x - tolerance || box.lo_x > hi_x + tolerance || box.hi_y < lo_y - tolerance ||
            box.lo_y > hi_y + tolerance)
            return false;
        const int x0 = clamp(static_cast<int>(floor((box.lo_x - lo_x) / cell_size)), 0, nx - 1);
        const int x1 = clamp(static_cast<int>(floor((box.hi_x - lo_x) / cell_size)), 0, nx - 1);
        const int y0 = clamp(static_cast<int>(floor((box.lo_y - lo_y) / cell_size)), 0, ny - 1);
        const int y1 = clamp(static_cast<int>(floor((box.hi_y - lo_y) / cell_size)), 0, ny - 1);
        auto sum = [&](int xa, int ya, int xb, int yb) -> uint32_t {
            if (xa < 0 || ya < 0 || xb > nx || yb > ny || xa >= xb || ya >= yb)
                return 0;
            return prefix[static_cast<size_t>(yb) * (nx + 1) + xb] -
                   prefix[static_cast<size_t>(ya) * (nx + 1) + xb] -
                   prefix[static_cast<size_t>(yb) * (nx + 1) + xa] +
                   prefix[static_cast<size_t>(ya) * (nx + 1) + xa];
        };
        return sum(x0, y0, x1 + 1, y1 + 1) > 0;
    }
};

struct CandidateTriple {
    uint16_t i, j, k;
};
static_assert(sizeof(CandidateTriple) == 6);
static constexpr size_t candidate_chunk_size = 1u << 18;

struct TranslationBox {
    double lo_x, hi_x, lo_y, hi_y;
};

static TranslationBox unbounded_translation_box() {
    return {-numeric_limits<double>::infinity(), numeric_limits<double>::infinity(),
            -numeric_limits<double>::infinity(), numeric_limits<double>::infinity()};
}

// Conservative box of translation q values for one pair over all angles in
// the pair's common active domain. Any q that satisfies both support-line
// equations lies in this box. If the pair can become parallel, the box is
// unbounded and the caller keeps all triples containing it.
static TranslationBox pair_translation_q_bounds(const Line& a, const Line& b) {
    constexpr double domain_tolerance = 1e-9;
    TranslationBox result = unbounded_translation_box();
    bool any = false;
    const auto first = cavity_nofit::domain_segments(a);
    const auto second = cavity_nofit::domain_segments(b);
    for (const auto& sa : first)
        for (const auto& sb : second) {
            double lo = max(sa.first, sb.first);
            double hi = min(sa.second, sb.second);
            if (lo > hi + domain_tolerance)
                continue;
            lo = max(0., lo - domain_tolerance);
            hi = min(cavity_nofit::domain_two_pi, hi + domain_tolerance);
            if (hi < lo)
                continue;
            const auto A = cavity_nofit::line_angle_bounds(a, lo, hi);
            const auto B = cavity_nofit::line_angle_bounds(b, lo, hi);
            const auto det = cavity_nofit::interval_sub(cavity_nofit::interval_mul(A.nx, B.ny),
                                                        cavity_nofit::interval_mul(A.ny, B.nx));
            if (det.lo <= 0 && det.hi >= 0)
                return unbounded_translation_box();
            const auto numx = cavity_nofit::interval_sub(cavity_nofit::interval_mul(A.offset, B.ny),
                                                         cavity_nofit::interval_mul(B.offset, A.ny));
            const auto numy = cavity_nofit::interval_sub(cavity_nofit::interval_mul(A.nx, B.offset),
                                                         cavity_nofit::interval_mul(B.nx, A.offset));
            cavity_nofit::ScalarInterval qx, qy;
            if (!cavity_nofit::interval_divide(numx, det, qx) ||
                !cavity_nofit::interval_divide(numy, det, qy) || !isfinite(qx.lo) || !isfinite(qx.hi) ||
                !isfinite(qy.lo) || !isfinite(qy.hi))
                return unbounded_translation_box();
            if (!any) {
                result = {qx.lo, qx.hi, qy.lo, qy.hi};
                any = true;
            } else {
                result.lo_x = min(result.lo_x, qx.lo);
                result.hi_x = max(result.hi_x, qx.hi);
                result.lo_y = min(result.lo_y, qy.lo);
                result.hi_y = max(result.hi_y, qy.hi);
            }
        }
    return any ? result : unbounded_translation_box();
}

static bool triple_q_boxes_intersect(const TranslationBox& a, const TranslationBox& b,
                                     const TranslationBox& c) {
    constexpr double tolerance = 1e-6;
    return max({a.lo_x, b.lo_x, c.lo_x}) <= min({a.hi_x, b.hi_x, c.hi_x}) + tolerance &&
           max({a.lo_y, b.lo_y, c.lo_y}) <= min({a.hi_y, b.hi_y, c.hi_y}) + tolerance;
}

struct Neighbor {
    uint32_t to;
    DistanceRange distance;
    TranslationBox q_bounds;
};

struct PairRangeEdge {
    uint32_t i, j;
    DistanceRange distance;
    TranslationBox q_bounds;
};

static bool triple_contact_ranges_maybe_consistent(DistanceRange ab, DistanceRange bc, DistanceRange ca) {
    constexpr double tolerance = 1e-6;
    auto minimum_absolute_difference = [](DistanceRange x, DistanceRange y) {
        if (x.upper < y.lower)
            return y.lower - x.upper;
        if (y.upper < x.lower)
            return x.lower - y.upper;
        return 0.;
    };
    if (ab.upper + bc.upper + tolerance < ca.lower)
        return false;
    if (bc.upper + ca.upper + tolerance < ab.lower)
        return false;
    if (ca.upper + ab.upper + tolerance < bc.lower)
        return false;
    if (minimum_absolute_difference(bc, ca) > ab.upper + tolerance)
        return false;
    if (minimum_absolute_difference(ca, ab) > bc.upper + tolerance)
        return false;
    if (minimum_absolute_difference(ab, bc) > ca.upper + tolerance)
        return false;
    return true;
}

class TripleBatches {
    const vector<Line>& lines;
    GateContext& context;
    uint32_t line_count = 0;
    double spatial_radius = 0;
    Budget* budget = nullptr;
    vector<AxisBox> line_boxes;
    vector<vector<Neighbor>> adjacency;
    FreeSpaceOccupancy occupancy;

    mutex queue_mutex;
    condition_variable queue_cv;
    deque<vector<CandidateTriple>> candidate_chunks;
    static constexpr size_t max_queued_chunks = 32;
    bool enumeration_done = false;
    atomic<bool> stop_enumeration{false};
    vector<CandidateTriple> current_chunk;
    size_t element_cursor = 0;
    size_t total_candidates_ = 0, enum_domain_rejected_ = 0, enum_spatial_rejected_ = 0;
    bool stats_finalized = false;
    jthread enumerator_thread;

    bool feature_boxes_may_share_center_precomputed(uint32_t u, uint32_t v, uint32_t k) const {
        if (!(spatial_radius > 0) || !lines[u].has_feature || !lines[v].has_feature || !lines[k].has_feature)
            return true;
        const AxisBox uv = intersect_axis_boxes(line_boxes[u], line_boxes[v]);
        const AxisBox uvw = intersect_axis_boxes(uv, line_boxes[k]);
        return uvw.lo_x <= uvw.hi_x + 1e-9 && uvw.lo_y <= uvw.hi_y + 1e-9;
    }
    bool triple_boxes_may_share_free_center(uint32_t u, uint32_t v, uint32_t k) const {
        const AxisBox uv = intersect_axis_boxes(line_boxes[u], line_boxes[v]);
        const AxisBox uvw = intersect_axis_boxes(uv, line_boxes[k]);
        return uvw.lo_x <= uvw.hi_x + 1e-9 && uvw.lo_y <= uvw.hi_y + 1e-9 && occupancy.box_may_intersect(uvw);
    }

    void run_triangle_enumeration() {
        constexpr double domain_tolerance = 1e-9;
        const auto enum_start = Clock::now();
        const uint32_t n = line_count;
        const unsigned thread_count = min(24u, max(1u, thread::hardware_concurrency()));
        struct WorkerStats {
            size_t domain = 0, spatial = 0, count = 0;
        };
        vector<WorkerStats> stats(thread_count);
        {
            vector<jthread> workers;
            workers.reserve(thread_count);
            for (unsigned worker = 0; worker < thread_count; ++worker) {
                workers.emplace_back([&, worker] {
                    auto& local = stats[worker];
                    vector<CandidateTriple> chunk;
                    chunk.reserve(candidate_chunk_size);
                    size_t inspected = 0;
                    auto flush = [&]() -> bool {
                        if (chunk.empty())
                            return true;
                        unique_lock lock(queue_mutex);
                        queue_cv.wait(lock, [&] {
                            return stop_enumeration.load(memory_order_relaxed) ||
                                   candidate_chunks.size() < max_queued_chunks;
                        });
                        if (stop_enumeration.load(memory_order_relaxed))
                            return false;
                        candidate_chunks.push_back(move(chunk));
                        chunk.clear();
                        chunk.reserve(candidate_chunk_size);
                        queue_cv.notify_all();
                        return true;
                    };
                    auto add = [&](uint32_t u, uint32_t v, uint32_t k) -> bool {
                        chunk.push_back(
                            {static_cast<uint16_t>(u), static_cast<uint16_t>(v), static_cast<uint16_t>(k)});
                        ++local.count;
                        if (chunk.size() == candidate_chunk_size)
                            return flush();
                        return true;
                    };
                    for (uint32_t u = worker; u + 2 < n; u += thread_count) {
                        if (stop_enumeration.load(memory_order_relaxed) || budget->expired())
                            return;
                        const auto& first_adj = adjacency[u];
                        for (const auto& uv : first_adj) {
                            if (stop_enumeration.load(memory_order_relaxed))
                                return;
                            const uint32_t v = uv.to;
                            if (v <= u)
                                continue;
                            if ((v & 63u) == 0 && budget->expired())
                                return;
                            const auto& second_adj = adjacency[v];
                            auto first_it = upper_bound(first_adj.begin(), first_adj.end(), v,
                                                        [](uint32_t value, const Neighbor& neighbour) {
                                                            return value < neighbour.to;
                                                        });
                            auto second_it = upper_bound(second_adj.begin(), second_adj.end(), v,
                                                         [](uint32_t value, const Neighbor& neighbour) {
                                                             return value < neighbour.to;
                                                         });
                            size_t common_checked = 0;
                            while (first_it != first_adj.end() && second_it != second_adj.end()) {
                                if ((++common_checked & 63u) == 0 &&
                                    (stop_enumeration.load(memory_order_relaxed) || budget->expired()))
                                    return;
                                if (first_it->to < second_it->to) {
                                    ++first_it;
                                    continue;
                                }
                                if (second_it->to < first_it->to) {
                                    ++second_it;
                                    continue;
                                }
                                const uint32_t k = first_it->to;
                                if (context.debug && (++inspected % 1048576u) == 0)
                                    gate_log(
                                        context,
                                        "triangle worker %u inspected=%zu candidates=%zu elapsed=%.1f ms",
                                        worker, inspected, local.count, elapsed_ms(enum_start));
                                if (!triple_q_boxes_intersect(uv.q_bounds, second_it->q_bounds,
                                                              first_it->q_bounds)) {
                                    ++local.spatial;
                                } else if (!triple_contact_ranges_maybe_consistent(
                                               uv.distance, second_it->distance, first_it->distance)) {
                                    ++local.spatial;
                                } else if (!domains_intersect(lines[u], lines[v], lines[k],
                                                              domain_tolerance)) {
                                    ++local.domain;
                                } else if (!triple_boxes_may_share_free_center(u, v, k) ||
                                           !feature_boxes_may_share_center_precomputed(u, v, k)) {
                                    ++local.spatial;
                                } else if (!add(u, v, k)) {
                                    return;
                                }
                                ++first_it;
                                ++second_it;
                            }
                        }
                    }
                    if (!stop_enumeration.load(memory_order_relaxed))
                        flush();
                });
            }
            for (auto& worker : workers)
                worker.join();
        }
        size_t total = 0, domain = 0, spatial = 0;
        for (const auto& local : stats) {
            total += local.count;
            domain += local.domain;
            spatial += local.spatial;
        }
        {
            lock_guard lock(queue_mutex);
            total_candidates_ = total;
            enum_domain_rejected_ = domain;
            enum_spatial_rejected_ = spatial;
            enumeration_done = true;
        }
        queue_cv.notify_all();
        gate_log(
            context,
            "triangle enumeration done candidates=%zu domain_rejected=%zu spatial_rejected=%zu elapsed=%.1f ms",
            total, domain, spatial, elapsed_ms(enum_start));
    }

public:
    struct Packed {
        vector<Job> jobs;
        vector<uint32_t> k_indices;
    };
    TripleBatches(GateContext& context_source, const vector<Line>& source, const vector<Vec2>& outer,
                  cavity_filter::Window room, Budget& budget_source)
        : lines(source), context(context_source), budget(&budget_source) {
        constexpr double domain_tolerance = 1e-9;
        const auto build_start = Clock::now();
        line_count = static_cast<uint32_t>(lines.size());
        spatial_radius = budget->moving_spatial_radius;
        const uint32_t n = line_count;
        if (n < 3) {
            lock_guard lock(queue_mutex);
            enumeration_done = true;
            return;
        }
        budget->triple_combinations += static_cast<size_t>(n) * (n - 1) * (n - 2) / 6;
        const unsigned thread_count = min(24u, max(1u, thread::hardware_concurrency()));
        gate_log(context, "triple-build begin lines=%u threads=%u spatial_radius=%.6f free_cells=%zu", n,
                 thread_count, spatial_radius,
                 budget->free_space_projection ? budget->free_space_projection->size() : 0);

        struct ExpandedBox {
            double lo_x, hi_x, lo_y, hi_y;
            uint32_t index;
        };
        vector<ExpandedBox> boxes;
        boxes.reserve(n);
        for (uint32_t i = 0; i < n; ++i) {
            const auto& line = lines[i];
            if (!(spatial_radius > 0) || !line.has_feature) {
                boxes.push_back({-1e100, 1e100, -1e100, 1e100, i});
                continue;
            }
            boxes.push_back({min(line.feature_a.x, line.feature_b.x) - spatial_radius,
                             max(line.feature_a.x, line.feature_b.x) + spatial_radius,
                             min(line.feature_a.y, line.feature_b.y) - spatial_radius,
                             max(line.feature_a.y, line.feature_b.y) + spatial_radius, i});
        }
        line_boxes.resize(n);
        for (const auto& box : boxes)
            line_boxes[box.index] = {box.lo_x, box.hi_x, box.lo_y, box.hi_y};
        sort(boxes.begin(), boxes.end(), [](const ExpandedBox& a, const ExpandedBox& b) {
            return tuple{a.lo_x, a.lo_y, a.index} < tuple{b.lo_x, b.lo_y, b.index};
        });
        if (budget->free_space_projection && !budget->free_space_projection->empty())
            occupancy = FreeSpaceOccupancy(*budget->free_space_projection);
        vector<pair<uint32_t, uint32_t>> candidate_pairs;
        for (size_t first = 0; first < boxes.size(); ++first) {
            if ((first & 127u) == 0 && budget->expired())
                return;
            for (size_t second = first + 1;
                 second < boxes.size() && boxes[second].lo_x <= boxes[first].hi_x + 1e-9; ++second) {
                if (boxes[second].lo_y > boxes[first].hi_y + 1e-9 ||
                    boxes[first].lo_y > boxes[second].hi_y + 1e-9)
                    continue;
                candidate_pairs.emplace_back(boxes[first].index, boxes[second].index);
            }
        }
        budget->pair_bbox_candidates += candidate_pairs.size();
        gate_log(context, "bbox pair index done candidates=%zu elapsed=%.1f ms", candidate_pairs.size(),
                 elapsed_ms(build_start));
        struct PairLocal {
            size_t pairs = 0, domain = 0, spatial = 0;
            vector<PairRangeEdge> edges;
        };
        vector<PairLocal> pair_locals(thread_count);
        {
            vector<jthread> workers;
            workers.reserve(thread_count);
            for (unsigned worker = 0; worker < thread_count; ++worker) {
                workers.emplace_back([&, worker] {
                    auto& local = pair_locals[worker];
                    size_t progress = 0;
                    for (size_t position = worker; position < candidate_pairs.size();
                         position += thread_count) {
                        if ((position & 255u) == 0 && budget->expired())
                            return;
                        if (context.debug && (++progress % 1048576u) == 0)
                            gate_log(context, "pair worker %u processed=%zu elapsed=%.1f ms", worker,
                                     progress, elapsed_ms(build_start));
                        const auto [i, j] = candidate_pairs[position];
                        ++local.pairs;
                        const auto& a = lines[i];
                        const auto& b = lines[j];
                        const AxisBox pair_box = intersect_axis_boxes(line_boxes[i], line_boxes[j]);
                        if ((pair_box.lo_x > pair_box.hi_x + 1e-9 || pair_box.lo_y > pair_box.hi_y + 1e-9) ||
                            !occupancy.box_may_intersect(pair_box)) {
                            ++local.spatial;
                            continue;
                        }
                        if (!domains_intersect(a, b, domain_tolerance)) {
                            ++local.domain;
                            continue;
                        }
                        if (!pair_translation_may_fit(outer, room, a, b, budget->moving_contact_diameter,
                                                      budget->moving_spatial_radius,
                                                      budget->free_space_projection)) {
                            ++local.spatial;
                            continue;
                        }
                        const auto distance = pair_contact_distance_intersection(a, b);
                        if (!distance) {
                            ++local.spatial;
                            continue;
                        }
                        local.edges.push_back({i, j, *distance, pair_translation_q_bounds(a, b)});
                    }
                });
            }
            for (auto& worker : workers)
                worker.join();
        }
        gate_log(context, "pair feasibility done feasible_directed=%zu elapsed=%.1f ms",
                 accumulate(pair_locals.begin(), pair_locals.end(), size_t{0},
                            [](size_t total, const PairLocal& local) { return total + local.edges.size(); }),
                 elapsed_ms(build_start));
        adjacency.assign(n, {});
        size_t edge_count = 0;
        for (const auto& local : pair_locals) {
            budget->pair_combinations += local.pairs;
            budget->pair_domain_rejected += local.domain;
            budget->pair_spatial_rejected += local.spatial;
            edge_count += local.edges.size();
        }
        budget->pair_feasible_edges += edge_count;
        if (budget->expired()) {
            lock_guard lock(queue_mutex);
            enumeration_done = true;
            return;
        }
        for (auto& local : pair_locals) {
            for (const auto& edge : local.edges) {
                adjacency[edge.i].push_back({edge.j, edge.distance, edge.q_bounds});
                adjacency[edge.j].push_back({edge.i, edge.distance, edge.q_bounds});
            }
        }
        for (auto& neighbours : adjacency)
            sort(neighbours.begin(), neighbours.end(),
                 [](const Neighbor& a, const Neighbor& b) { return a.to < b.to; });
        {
            size_t adjacency_entries = 0, duplicate_entries = 0;
            for (const auto& neighbours : adjacency) {
                adjacency_entries += neighbours.size();
                for (size_t i = 1; i < neighbours.size(); ++i)
                    if (neighbours[i].to == neighbours[i - 1].to)
                        ++duplicate_entries;
            }
            gate_log(context, "adjacency diagnostic entries=%zu duplicate_entries=%zu local_edges=%zu",
                     adjacency_entries, duplicate_entries, edge_count);
        }
        gate_log(context, "adjacency done feasible_edges=%zu elapsed=%.1f ms", edge_count,
                 elapsed_ms(build_start));
        enumerator_thread = std::jthread([this] { run_triangle_enumeration(); });
    }

    ~TripleBatches() {
        cancel();
        if (enumerator_thread.joinable())
            enumerator_thread.join();
    }

    void cancel() {
        {
            lock_guard lock(queue_mutex);
            stop_enumeration.store(true, memory_order_relaxed);
        }
        queue_cv.notify_all();
    }

    void finalize_stats(Budget& destination) {
        size_t total, domain, spatial;
        {
            lock_guard lock(queue_mutex);
            if (stats_finalized)
                return;
            stats_finalized = true;
            total = total_candidates_;
            domain = enum_domain_rejected_;
            spatial = enum_spatial_rejected_;
        }
        destination.triple_candidates_after_pair_graph += total;
        destination.triple_domain_rejected += domain;
        destination.triple_spatial_rejected += spatial;
    }

    void wait_until_enumeration_done() {
        unique_lock lock(queue_mutex);
        queue_cv.wait(lock, [&] { return stop_enumeration.load(memory_order_relaxed) || enumeration_done; });
    }

    Packed next(size_t job_count) {
        Packed batch;
        while (batch.jobs.size() < job_count) {
            if (stop_enumeration.load(memory_order_relaxed))
                break;
            if (element_cursor >= current_chunk.size()) {
                current_chunk.clear();
                element_cursor = 0;
                unique_lock lock(queue_mutex);
                queue_cv.wait(lock, [&] {
                    return stop_enumeration.load(memory_order_relaxed) || !candidate_chunks.empty() ||
                           enumeration_done;
                });
                if (stop_enumeration.load(memory_order_relaxed))
                    break;
                if (candidate_chunks.empty()) {
                    if (enumeration_done)
                        break;
                    continue;
                }
                current_chunk = move(candidate_chunks.front());
                candidate_chunks.pop_front();
                element_cursor = 0;
                queue_cv.notify_all();
            }
            const auto offset = static_cast<uint32_t>(batch.k_indices.size());
            size_t count = 0;
            while (count < 32 && element_cursor < current_chunk.size()) {
                const auto& candidate = current_chunk[element_cursor++];
                batch.k_indices.push_back(static_cast<uint32_t>(candidate.i));
                batch.k_indices.push_back(static_cast<uint32_t>(candidate.j));
                batch.k_indices.push_back(static_cast<uint32_t>(candidate.k));
                ++count;
            }
            if (count != 0)
                batch.jobs.push_back({offset | 0x80000000u, 0, 0, static_cast<uint32_t>(count)});
        }
        return batch;
    }
};

// Returns false for a numerically unsafe near-parallel triple; those roots
// must still be passed to the full polygon check.
static bool triple_root_translation(const Line& a, const Line& b, const Line& c, double angle,
                                    Vec2& translation) {
    const double cos_a = cos(angle), sin_a = sin(angle);
    const array<const Line*, 3> source{&a, &b, &c};
    array<Vec2, 3> normals;
    array<double, 3> offsets;
    for (size_t i = 0; i < source.size(); ++i) {
        const auto& line = *source[i];
        normals[i] = line.rotating ? rotate(line.normal, cos_a, sin_a) : line.normal;
        offsets[i] = line.base + (line.rotating ? dot2(normals[i], line.point)
                                                : dot2(line.normal, rotate(line.point, cos_a, sin_a)));
    }
    size_t i = 0, j = 1;
    double det = cross2(normals[i], normals[j]);
    for (const auto [u, v] : {pair{0u, 2u}, pair{1u, 2u}}) {
        const double candidate = cross2(normals[u], normals[v]);
        if (abs(candidate) > abs(det)) {
            i = u;
            j = v;
            det = candidate;
        }
    }
    if (abs(det) < 1e-5)
        return false;
    translation = {(offsets[i] * normals[j].y - offsets[j] * normals[i].y) / det,
                   (normals[i].x * offsets[j] - normals[j].x * offsets[i]) / det};
    return true;
}

// This only skips concurrence events outside the translation domain.
// Parallel and poorly conditioned intersections need the full check.
static bool event_outside_room(const vector<Vec2>& outer, cavity_filter::Window room, const Line& a,
                               const Line& b, const Line& c, double angle, Vec2* intersection = nullptr) {
    constexpr double margin = 1e-3;
    Vec2 point;
    if (!triple_root_translation(a, b, c, angle, point))
        return false;
    if (intersection)
        *intersection = point;
    const double cos_a = cos(angle), sin_a = sin(angle);
    room = room.padded(margin);
    for (Vec2 part_vertex : outer) {
        const Vec2 world = point + rotate(part_vertex, cos_a, sin_a);
        if (world.x < room.lo.x || world.x > room.hi.x || world.y < room.lo.y || world.y > room.hi.y)
            return true;
    }
    return false;
}

static bool point_in_convex_cell(const Vec2& point, const Vec2& cell_lo, const Vec2& cell_hi,
                                 double cell_sign, const vector<Vec2>& cell) {
    constexpr double absolute_tolerance = 1e-6;
    if (point.x < cell_lo.x - absolute_tolerance || point.x > cell_hi.x + absolute_tolerance ||
        point.y < cell_lo.y - absolute_tolerance || point.y > cell_hi.y + absolute_tolerance)
        return false;
    for (size_t i = 0; i < cell.size(); ++i) {
        const Vec2 a = cell[i], b = cell[(i + 1) % cell.size()];
        const double scale = max(1., sqrt(dot2(b - a, b - a)));
        if (cell_sign * cross2(b - a, point - a) < -absolute_tolerance * scale)
            return false;
    }
    return true;
}

static vector<uint32_t> build_free_space_gpu_grid(const Pieces& cells, Vec2 center, const vector<Vec2>& outer,
                                                  cavity_filter::Window room,
                                                  double requested_cell_size = 0.5) {
    if (cells.empty())
        return {0};
    double lo_x = cells.front().front().x, hi_x = lo_x;
    double lo_y = cells.front().front().y, hi_y = lo_y;
    for (const auto& cell : cells)
        for (Vec2 point : cell) {
            lo_x = min(lo_x, point.x);
            hi_x = max(hi_x, point.x);
            lo_y = min(lo_y, point.y);
            hi_y = max(hi_y, point.y);
        }
    const int nx = clamp(static_cast<int>(ceil(max(1e-9, hi_x - lo_x) / requested_cell_size)), 1, 2048);
    const int ny = clamp(static_cast<int>(ceil(max(1e-9, hi_y - lo_y) / requested_cell_size)), 1, 2048);
    const double cell_size_x = max(1e-9, hi_x - lo_x) / nx;
    const double cell_size_y = max(1e-9, hi_y - lo_y) / ny;
    const double cell_size = max(cell_size_x, cell_size_y);
    const size_t cell_count = static_cast<size_t>(nx) * ny;
    constexpr size_t data_word_offset = 64;
    vector<uint32_t> grid(data_word_offset + (cell_count + 31) / 32, 0);
    grid[0] = 0x46535031u;
    grid[1] = static_cast<uint32_t>(nx);
    grid[2] = static_cast<uint32_t>(ny);
    grid[3] = bit_cast<uint32_t>(static_cast<float>(lo_x));
    grid[4] = bit_cast<uint32_t>(static_cast<float>(lo_y));
    grid[5] = bit_cast<uint32_t>(static_cast<float>(cell_size));
    grid[6] = bit_cast<uint32_t>(static_cast<float>(center.x));
    grid[7] = bit_cast<uint32_t>(static_cast<float>(center.y));
    const double room_pad = 0.01;
    grid[8] = bit_cast<uint32_t>(static_cast<float>(room.lo.x - room_pad));
    grid[9] = bit_cast<uint32_t>(static_cast<float>(room.lo.y - room_pad));
    grid[10] = bit_cast<uint32_t>(static_cast<float>(room.hi.x + room_pad));
    grid[11] = bit_cast<uint32_t>(static_cast<float>(room.hi.y + room_pad));
    const size_t vertex_count = min<size_t>(16, outer.size());
    grid[12] = static_cast<uint32_t>(vertex_count);
    for (size_t i = 0; i < vertex_count; ++i) {
        grid[13 + 2 * i] = bit_cast<uint32_t>(static_cast<float>(outer[i].x));
        grid[14 + 2 * i] = bit_cast<uint32_t>(static_cast<float>(outer[i].y));
    }
    for (const auto& cell : cells) {
        double bx0 = cell.front().x, bx1 = cell.front().x;
        double by0 = cell.front().y, by1 = cell.front().y;
        for (Vec2 point : cell) {
            bx0 = min(bx0, point.x);
            bx1 = max(bx1, point.x);
            by0 = min(by0, point.y);
            by1 = max(by1, point.y);
        }
        const int x0 = clamp(static_cast<int>(floor((bx0 - lo_x) / cell_size)) - 1, 0, nx - 1);
        const int x1 = clamp(static_cast<int>(floor((bx1 - lo_x) / cell_size)) + 1, 0, nx - 1);
        const int y0 = clamp(static_cast<int>(floor((by0 - lo_y) / cell_size)) - 1, 0, ny - 1);
        const int y1 = clamp(static_cast<int>(floor((by1 - lo_y) / cell_size)) + 1, 0, ny - 1);
        for (int y = y0; y <= y1; ++y)
            for (int x = x0; x <= x1; ++x) {
                const size_t bit = static_cast<size_t>(y) * nx + x;
                grid[data_word_offset + (bit >> 5)] |= uint32_t{1} << (bit & 31u);
            }
    }
    return grid;
}

class FreeSpacePointIndex {
    struct CellBox {
        double lo_x, hi_x, lo_y, hi_y;
    };
    const Pieces& cells;
    vector<CellBox> cell_boxes;
    Vec2 domain_lo{}, domain_hi{};
    double cell_size = 8;
    int nx = 1, ny = 1;
    vector<vector<uint32_t>> bins;

public:
    explicit FreeSpacePointIndex(const Pieces& source) : cells(source) {
        if (cells.empty())
            return;
        domain_lo = domain_hi = cells.front().front();
        for (const auto& cell : cells)
            for (Vec2 point : cell) {
                domain_lo = {min(domain_lo.x, point.x), min(domain_lo.y, point.y)};
                domain_hi = {max(domain_hi.x, point.x), max(domain_hi.y, point.y)};
            }
        cell_boxes.reserve(cells.size());
        for (const auto& cell : cells) {
            CellBox box{cell.front().x, cell.front().x, cell.front().y, cell.front().y};
            for (Vec2 point : cell) {
                box.lo_x = min(box.lo_x, point.x);
                box.hi_x = max(box.hi_x, point.x);
                box.lo_y = min(box.lo_y, point.y);
                box.hi_y = max(box.hi_y, point.y);
            }
            cell_boxes.push_back(box);
        }
        const double width = max(1e-9, domain_hi.x - domain_lo.x);
        const double height = max(1e-9, domain_hi.y - domain_lo.y);
        const double area = width * height;
        cell_size = max(2., sqrt(area / max<size_t>(1, cells.size())) * 1.25);
        nx = clamp(static_cast<int>(ceil(width / cell_size)), 1, 2048);
        ny = clamp(static_cast<int>(ceil(height / cell_size)), 1, 2048);
        bins.assign(static_cast<size_t>(nx) * ny, {});
        for (uint32_t id = 0; id < cell_boxes.size(); ++id) {
            const auto& box = cell_boxes[id];
            const int x0 = clamp(static_cast<int>(floor((box.lo_x - domain_lo.x) / cell_size)), 0, nx - 1);
            const int x1 = clamp(static_cast<int>(floor((box.hi_x - domain_lo.x) / cell_size)), 0, nx - 1);
            const int y0 = clamp(static_cast<int>(floor((box.lo_y - domain_lo.y) / cell_size)), 0, ny - 1);
            const int y1 = clamp(static_cast<int>(floor((box.hi_y - domain_lo.y) / cell_size)), 0, ny - 1);
            for (int y = y0; y <= y1; ++y)
                for (int x = x0; x <= x1; ++x)
                    bins[static_cast<size_t>(y) * nx + x].push_back(id);
        }
    }
    bool contains(Vec2 point) const {
        if (cells.empty())
            return false;
        constexpr double tolerance = 1e-6;
        if (point.x < domain_lo.x - tolerance || point.x > domain_hi.x + tolerance ||
            point.y < domain_lo.y - tolerance || point.y > domain_hi.y + tolerance)
            return false;
        const int x = clamp(static_cast<int>((point.x - domain_lo.x) / cell_size), 0, nx - 1);
        const int y = clamp(static_cast<int>((point.y - domain_lo.y) / cell_size), 0, ny - 1);
        for (uint32_t id : bins[static_cast<size_t>(y) * nx + x]) {
            const auto& box = cell_boxes[id];
            if (point.x < box.lo_x - tolerance || point.x > box.hi_x + tolerance ||
                point.y < box.lo_y - tolerance || point.y > box.hi_y + tolerance)
                continue;
            const auto& cell = cells[id];
            const double sign = signed_area(cell) >= 0 ? 1. : -1.;
            if (point_in_convex_cell(point, {box.lo_x, box.lo_y}, {box.hi_x, box.hi_y}, sign, cell))
                return true;
        }
        return false;
    }
};

static bool point_in_free_space(const Pieces& cells, Vec2 point) {
    for (const auto& cell : cells) {
        if (cell.size() < 3)
            continue;
        Vec2 lo = cell.front(), hi = cell.front();
        for (Vec2 vertex : cell) {
            lo = {min(lo.x, vertex.x), min(lo.y, vertex.y)};
            hi = {max(hi.x, vertex.x), max(hi.y, vertex.y)};
        }
        constexpr double bbox_tolerance = 1e-6;
        if (point.x < lo.x - bbox_tolerance || point.x > hi.x + bbox_tolerance ||
            point.y < lo.y - bbox_tolerance || point.y > hi.y + bbox_tolerance)
            continue;
        const double sign = signed_area(cell) >= 0 ? 1. : -1.;
        if (point_in_convex_cell(point, lo, hi, sign, cell))
            return true;
    }
    return false;
}

static void verify_free_space_index_fixtures() {
    Pieces cells{cavity_nofit::rectangle({{0, 0}, {4, 4}}), cavity_nofit::rectangle({{6, 2}, {10, 8}}),
                 cavity_nofit::rectangle({{2, 6}, {5, 9}})};
    FreeSpacePointIndex index(cells);
    for (double x = -1; x <= 11; x += 0.25)
        for (double y = -1; y <= 10; y += 0.25) {
            const bool expected = point_in_free_space(cells, {x, y});
            const bool actual = index.contains({x, y});
            if (expected != actual)
                throw runtime_error("free-space point index mismatch");
        }
}

static void verify_pair_q_box_fixtures() {
    mt19937 engine(20261129);
    uniform_real_distribution<double> coordinate(-8, 8), angle(0, 2 * acos(-1.));
    uniform_int_distribution<int> rotating(0, 1);
    constexpr double full_turn = 2 * acos(-1.);
    size_t checked_roots = 0;
    for (int trial = 0; trial < 80; ++trial) {
        vector<Line> lines;
        for (int i = 0; i < 14; ++i) {
            Line line;
            line.normal = {cos(angle(engine)), sin(angle(engine))};
            line.point = {coordinate(engine), coordinate(engine)};
            line.base = coordinate(engine);
            line.rotating = rotating(engine) != 0;
            if ((i % 5) == 0) {
                line.domain_state = DomainState::full;
            } else {
                line.domain_state = DomainState::arc;
                line.domain_begin = angle(engine);
                line.domain_length = angle(engine);
            }
            lines.push_back(line);
        }
        uniform_int_distribution<int> pick(0, static_cast<int>(lines.size()) - 1);
        for (int sample = 0; sample < 80; ++sample) {
            int i = pick(engine), j = pick(engine), k = pick(engine);
            if (i == j || i == k || j == k)
                continue;
            const auto& a = lines[i];
            const auto& b = lines[j];
            const auto& c = lines[k];
            const auto equation = triple_equation(a, b, c);
            if (!equation)
                continue;
            vector<double> roots;
            add_events(equation->first, equation->second, roots);
            merge_coincident_events(roots);
            const auto qab = pair_translation_q_bounds(a, b);
            const auto qbc = pair_translation_q_bounds(b, c);
            const auto qca = pair_translation_q_bounds(c, a);
            for (double root_angle : roots) {
                if (!domain_contains(a, root_angle, 1e-8) || !domain_contains(b, root_angle, 1e-8) ||
                    !domain_contains(c, root_angle, 1e-8))
                    continue;
                Vec2 q;
                if (!triple_root_translation(a, b, c, root_angle, q))
                    continue;
                ++checked_roots;
                auto inside = [](Vec2 point, const TranslationBox& box) {
                    constexpr double tolerance = 1e-4;
                    return point.x >= box.lo_x - tolerance && point.x <= box.hi_x + tolerance &&
                           point.y >= box.lo_y - tolerance && point.y <= box.hi_y + tolerance;
                };
                if (!inside(q, qab) || !inside(q, qbc) || !inside(q, qca)) {
                    ostringstream message;
                    message << setprecision(17) << "pair q-box rejected active root angle=" << root_angle
                            << " q=(" << q.x << "," << q.y << ")"
                            << " qab=[" << qab.lo_x << "," << qab.hi_x << "]x[" << qab.lo_y << "," << qab.hi_y
                            << "]"
                            << " qbc=[" << qbc.lo_x << "," << qbc.hi_x << "]x[" << qbc.lo_y << "," << qbc.hi_y
                            << "]"
                            << " qca=[" << qca.lo_x << "," << qca.hi_x << "]x[" << qca.lo_y << "," << qca.hi_y
                            << "]";
                    for (const Line* line : {&a, &b, &c}) {
                        message << " line n=(" << line->normal.x << "," << line->normal.y << ")"
                                << " p=(" << line->point.x << "," << line->point.y << ")"
                                << " base=" << line->base << " rot=" << line->rotating
                                << " domain=" << static_cast<int>(line->domain_state)
                                << " begin=" << line->domain_begin << " len=" << line->domain_length;
                    }
                    throw runtime_error(message.str());
                }
            }
        }
    }
    if (checked_roots == 0)
        throw runtime_error("pair q-box fixture produced no active concurrent roots");
}

// Thin adapter around the formal localization/cache module.  The gate owns
// only debug-log formatting, GateStats mapping, and the regression fixture; all
// key construction, equality, LRU management, and localization logic lives in
// src/face/face_localization.hpp.
static void log_cavity_geometry_digest(const GateContext& context, uint64_t sequence_hash,
                                       uint64_t sorted_hash, size_t solids, size_t moving) {
    gate_log(context, "cavity geometry digest seq=%016llx sorted=%016llx solids=%zu moving=%zu",
             static_cast<unsigned long long>(sequence_hash), static_cast<unsigned long long>(sorted_hash),
             solids, moving);
}

static face_tiling::localization::LineLocalizationResult localize_support_lines_by_inscribed_cavity(
    const vector<Line>& all_lines, const Pieces& solids, const Pieces& moving, cavity_filter::Window room,
    Budget& budget, GateContext& context,
    const face_tiling::localization::CacheOptions* cache_options = nullptr) {
    // LocalizationDiagnostics has a plain function-pointer callback and no
    // user-data slot.  Rather than reintroduce a global/thread-local context
    // pointer, preserve the same debug-only digest by computing the two public
    // exact keys immediately before the call.  The cache itself still computes
    // and uses its key internally exactly as before.
    const bool cache_enabled = !cache_options || cache_options->enabled;
    if (context.debug && cache_enabled && !budget.expired() && !all_lines.empty() && !solids.empty() &&
        !moving.empty()) {
        try {
            const auto sequence_key =
                face_tiling::localization::make_cavity_geometry_cache_key(solids, moving, room);
            const auto sorted_key =
                face_tiling::localization::make_sorted_cavity_geometry_key(solids, moving, room);
            log_cavity_geometry_digest(context,
                                       std::hash<face_tiling::localization::GeometryCacheKey>{}(sequence_key),
                                       std::hash<face_tiling::localization::GeometryCacheKey>{}(sorted_key),
                                       solids.size(), moving.size());
        } catch (...) {
            // Key-construction diagnostics must never affect localization.
        }
    }
    face_tiling::localization::LocalizationDiagnostics diagnostics;
    return face_tiling::localization::localize_support_lines_by_inscribed_cavity(
        all_lines, solids, moving, room, budget, &diagnostics, cache_options);
}

static auto cavity_localization_cache_snapshot() {
    return face_tiling::localization::cavity_localization_cache_snapshot();
}

static void cavity_localization_cache_clear() {
    face_tiling::localization::cavity_localization_cache_clear();
}

static void verify_cavity_line_localization_fixture(
    GateContext& context, const face_tiling::localization::CacheOptions* cache_options = nullptr) {
    const bool cache_enabled = !cache_options || cache_options->enabled;
    const cavity_filter::Window room{{0, 0}, {20, 20}};
    Pieces solids{cavity_nofit::rectangle({{0, 0}, {8, 20}}), cavity_nofit::rectangle({{12, 0}, {20, 20}}),
                  cavity_nofit::rectangle({{8, 0}, {12, 8}}), cavity_nofit::rectangle({{8, 12}, {12, 20}})};
    const Pieces moving{cavity_nofit::rectangle({{-1, -1}, {1, 1}})};
    auto make_line = [&](Vec2 feature, LineKind kind) {
        Line line;
        line.normal = {1, 0};
        line.point = {0, 0};
        line.base = 0;
        line.rotating = false;
        line.kind = kind;
        line.domain_state = DomainState::full;
        line.has_feature = true;
        line.feature_is_segment = false;
        line.feature_a = feature;
        line.feature_b = feature;
        return line;
    };
    vector<Line> lines;
    for (Vec2 point : {Vec2{9, 9}, Vec2{9, 10}, Vec2{10, 9}, Vec2{10, 10}})
        lines.push_back(make_line(point, LineKind::obstacle_fixed));
    for (Vec2 point : {Vec2{1, 1}, Vec2{1, 2}, Vec2{2, 1}, Vec2{2, 2}})
        lines.push_back(make_line(point, LineKind::obstacle_fixed));
    lines.push_back(make_line({0, 0}, LineKind::wall));
    lines.push_back(make_line({20, 20}, LineKind::wall));
    Budget budget{chrono::steady_clock::time_point::max()};
    cavity_localization_cache_clear();
    const auto localized = localize_support_lines_by_inscribed_cavity(lines, solids, moving, room, budget,
                                                                      context, cache_options);
    if (!localized.used)
        throw runtime_error("cavity line localization fixture did not localize");
    size_t near = 0, far = 0, walls = 0;
    for (const auto& line : localized.lines) {
        if (line.kind == LineKind::wall)
            ++walls;
        else if (line.feature_a.x <= 5)
            ++far;
        else
            ++near;
    }
    if (near != 4 || far != 0 || walls != 2)
        throw runtime_error("cavity line localization fixture retained the wrong lines");

    // Cold path must miss and insert both cache levels.
    const auto cache_after_cold = cavity_localization_cache_snapshot();
    if (cache_enabled) {
        if (cache_after_cold.misses != 1 || cache_after_cold.hits != 0 ||
            cache_after_cold.geometry_hits != 0 || cache_after_cold.full_hits != 0)
            throw runtime_error("cavity localization cache fixture did not miss cold");
        if (cache_after_cold.geometry_inserts != 1 || cache_after_cold.line_inserts != 1)
            throw runtime_error("cavity localization cache fixture did not insert cold");
    }

    // Verify that a warm hit reproduces every field, including the line order
    // seen by the caller, without rerunning the localization geometry.
    const auto cache_before = cache_after_cold;
    Budget warm_budget{chrono::steady_clock::time_point::max()};
    const auto warm = localize_support_lines_by_inscribed_cavity(lines, solids, moving, room, warm_budget,
                                                                 context, cache_options);
    const auto cache_after = cavity_localization_cache_snapshot();
    if (cache_enabled) {
        if (cache_after.hits != cache_before.hits + 1)
            throw runtime_error("cavity localization cache fixture did not hit");
        if (cache_after.misses != cache_before.misses)
            throw runtime_error("cavity localization cache fixture unexpectedly missed");
        if (cache_after.geometry_hits != cache_before.geometry_hits + 1 ||
            cache_after.full_hits != cache_before.full_hits + 1)
            throw runtime_error("cavity localization cache fixture did not hit both levels");
    }
    if (warm.used != localized.used || warm.eroded_cells != localized.eroded_cells ||
        bit_cast<uint64_t>(warm.inscribed_radius) != bit_cast<uint64_t>(localized.inscribed_radius) ||
        bit_cast<uint64_t>(warm.center_local.x) != bit_cast<uint64_t>(localized.center_local.x) ||
        bit_cast<uint64_t>(warm.center_local.y) != bit_cast<uint64_t>(localized.center_local.y) ||
        bit_cast<uint64_t>(warm.center_radius) != bit_cast<uint64_t>(localized.center_radius) ||
        warm.has_center_bbox != localized.has_center_bbox ||
        bit_cast<uint64_t>(warm.center_bbox.lo_x) != bit_cast<uint64_t>(localized.center_bbox.lo_x) ||
        bit_cast<uint64_t>(warm.center_bbox.hi_x) != bit_cast<uint64_t>(localized.center_bbox.hi_x) ||
        bit_cast<uint64_t>(warm.center_bbox.lo_y) != bit_cast<uint64_t>(localized.center_bbox.lo_y) ||
        bit_cast<uint64_t>(warm.center_bbox.hi_y) != bit_cast<uint64_t>(localized.center_bbox.hi_y) ||
        warm.lines.size() != localized.lines.size())
        throw runtime_error("cavity localization cache changed scalar result fields");
    for (size_t i = 0; i < warm.lines.size(); ++i)
        if (!face_tiling::localization::same_line_exact(warm.lines[i], localized.lines[i]))
            throw runtime_error("cavity localization cache changed a support line");
    cavity_localization_cache_clear();
}

struct PreparedArrangement {
    std::vector<cavity_nofit::Line> lines;
    std::vector<cavity_nofit::Line> pair_source_lines;
    localization::LineLocalizationResult localization;
    uint32_t line_count = 0;

    const cavity_nofit::Pieces* original_solids = nullptr;
    cavity_nofit::Pieces local_verification_solids;
    bool using_all_solids = true;
    std::optional<cavity_nofit::Bounds> center_domain;
    Vec2 center_local{};

    cavity_nofit::PreparedExactGeometry exact_geometry;
    std::vector<cavity_nofit::Bounds> prepared_solid_bounds;
    cavity_nofit::SolidBoxIndex solid_index;

    const cavity_nofit::Pieces& exact_solids() const {
        return using_all_solids ? *original_solids : local_verification_solids;
    }
    const cavity_nofit::Bounds* center_domain_bbox() const {
        return center_domain ? &*center_domain : nullptr;
    }
};

// Input validation, canonicalization, cavity localization and the exact-geometry
// preparation shared by all subsequent exact polygon checks.  The returned
// object owns the localized lines and, when localization narrowed the search,
// its local solid subset.  A nullopt result means the compact16 limit requires
// the caller to return Result::unresolved.
static std::optional<PreparedArrangement> prepare_arrangement(GateContext& context, const vector<Vec2>& outer,
                                                              const Pieces& moving, const Pieces& solids,
                                                              cavity_filter::Window room, vector<Line> lines,
                                                              Budget& budget) {
    (void)outer;
    canonicalize_lines(lines);
    ++context.stats.arrangements;
    const size_t global_line_count = lines.size();
    context.stats.support_lines += lines.size();

    PreparedArrangement prepared;
    prepared.original_solids = &solids;
    prepared.localization = localize_support_lines_by_inscribed_cavity(
        lines, solids, moving, room, budget, context, &context.options->localization_cache);
    if (prepared.localization.used) {
        lines = move(prepared.localization.lines);
        gate_log(context,
                 "cavity line localization used=%d global_lines=%zu local_lines=%zu "
                 "eroded_cells=%zu inscribed_radius=%.6f",
                 (int)prepared.localization.used, global_line_count, lines.size(),
                 prepared.localization.eroded_cells, prepared.localization.inscribed_radius);
    } else {
        gate_log(context,
                 "cavity line localization unused global_lines=%zu "
                 "eroded_cells=%zu inscribed_radius=%.6f",
                 lines.size(), prepared.localization.eroded_cells, prepared.localization.inscribed_radius);
    }
    context.stats.cavity_localized_support_lines = lines.size();
    context.stats.cavity_eroded_cells = prepared.localization.eroded_cells;
    context.stats.moving_inscribed_radius = prepared.localization.inscribed_radius;

    // A valid pose's support lines are all in the localized set, so pair
    // events can be generated from the same set without losing possible
    // two-contact/event angles.
    prepared.pair_source_lines = lines;
    const auto n = static_cast<uint32_t>(lines.size());
    prepared.line_count = n;
    if (n > 0xffffu) {
        gate_log(context, "cavity compact16 line limit exceeded lines=%u; returning unresolved", n);
        return std::nullopt;
    }
    if (n >= 3)
        budget.triple_combinations += static_cast<size_t>(n) * (n - 1) * (n - 2) / 6;

    // If cavity localization succeeded, the moving part's inscribed centre is
    // confined to localization.center_bbox. Only solids within center_radius of
    // that bbox can possibly collide, and at_angle can additionally restrict q
    // to center_bbox - R*center_local.
    if (prepared.localization.used && prepared.localization.has_center_bbox) {
        const double search_pad = prepared.localization.center_radius + 2 * cavity_filter::margin;
        const Bounds center_search{prepared.localization.center_bbox.lo_x - search_pad,
                                   prepared.localization.center_bbox.hi_x + search_pad,
                                   prepared.localization.center_bbox.lo_y - search_pad,
                                   prepared.localization.center_bbox.hi_y + search_pad};
        prepared.local_verification_solids.reserve(solids.size());
        for (const auto& solid : solids) {
            const auto solid_bounds = cavity_nofit::bounds_of(solid);
            if (max(solid_bounds.lo_x, center_search.lo_x) <=
                    min(solid_bounds.hi_x, center_search.hi_x) + 1e-9 &&
                max(solid_bounds.lo_y, center_search.lo_y) <=
                    min(solid_bounds.hi_y, center_search.hi_y) + 1e-9)
                prepared.local_verification_solids.push_back(solid);
        }
        prepared.using_all_solids = false;
        prepared.center_domain =
            Bounds{prepared.localization.center_bbox.lo_x, prepared.localization.center_bbox.hi_x,
                   prepared.localization.center_bbox.lo_y, prepared.localization.center_bbox.hi_y};
        prepared.center_local = prepared.localization.center_local;
    }
    context.stats.local_verification_solids = prepared.exact_solids().size();
    prepared.prepared_solid_bounds.reserve(prepared.exact_solids().size());
    for (const auto& solid : prepared.exact_solids())
        prepared.prepared_solid_bounds.push_back(cavity_nofit::bounds_of(solid));
    prepared.solid_index = cavity_nofit::SolidBoxIndex(prepared.exact_solids());
    prepared.exact_geometry = cavity_nofit::prepare_exact_geometry(prepared.exact_solids());
    gate_log(context,
             "exact geometry solids=%zu edge_supports=%zu unique_normals=%zu "
             "moving_pieces=%zu center_domain=%d center_radius=%.6f",
             prepared.exact_solids().size(), prepared.exact_geometry.edge_count,
             prepared.exact_geometry.solid_normals.size(), moving.size(),
             (int)(prepared.center_domain_bbox() != nullptr), prepared.localization.center_radius);
    prepared.lines = move(lines);
    return prepared;
}

// Owns the background pair-event generator.  All non-local exits eventually
// run the destructor, which cancels and joins the thread.  The ordinary path
// calls join() explicitly so that the pair Budget can be merged only after the
// thread has stopped.
class PairEventJob {
    Budget pair_budget_;
    vector<double> events_;
    atomic<bool> cancel_{false};
    bool ok_ = false;
    exception_ptr error_;
    jthread thread_;

public:
    PairEventJob(vector<Line> source_lines, Budget& budget) : pair_budget_(budget) {
        pair_budget_.stop = &cancel_;
        thread_ = jthread([this, source = move(source_lines)]() mutable {
            try {
                ok_ = critical_events(move(source), events_, pair_budget_, false);
            } catch (...) {
                error_ = current_exception();
            }
        });
    }
    PairEventJob(const PairEventJob&) = delete;
    PairEventJob& operator=(const PairEventJob&) = delete;

    ~PairEventJob() noexcept {
        cancel();
        try {
            if (thread_.joinable())
                thread_.join();
        } catch (...) {
            // A destructor must not throw.  std::jthread's own destructor will
            // still request stop and join if this rare join failure occurs.
        }
    }

    void cancel() noexcept {
        cancel_.store(true, memory_order_relaxed);
    }
    void join() {
        if (thread_.joinable())
            thread_.join();
    }
    bool ok() const {
        return ok_;
    }
    std::exception_ptr exception() const {
        return error_;
    }
    vector<double>& events() {
        return events_;
    }
    const vector<double>& events() const {
        return events_;
    }

    void merge_stats(Budget& destination) const {
        destination.pair_combinations += pair_budget_.pair_combinations;
        destination.pair_domain_rejected += pair_budget_.pair_domain_rejected;
        destination.pair_spatial_rejected += pair_budget_.pair_spatial_rejected;
        destination.pair_normal_angle_pairs += pair_budget_.pair_normal_angle_pairs;
        destination.pair_offset_equations += pair_budget_.pair_offset_equations;
        destination.pair_domain_events += pair_budget_.pair_domain_events;
        destination.event_equations += pair_budget_.event_equations;
    }
};

struct GpuFreeSpaceInput {
    vector<uint32_t> grid{0};
};

static GpuFreeSpaceInput prepare_gpu_free_space_input(GateContext& context, const vector<Vec2>& outer,
                                                      cavity_filter::Window room, Budget& budget) {
    GpuFreeSpaceInput input;
    if (budget.free_space_projection && !budget.free_space_projection->empty()) {
        const auto index_start = Clock::now();
        input.grid = build_free_space_gpu_grid(*budget.free_space_projection, budget.moving_spatial_center,
                                               outer, room);
        const double index_ms = elapsed_ms(index_start);
        context.stats.free_space_index_build_ms += index_ms;
        gate_log(context, "free-space point index built cells=%zu grid_words=%zu in %.1f ms",
                 budget.free_space_projection->size(), input.grid.size(), index_ms);
    }
    return input;
}

static AxisBox axis_box_of_cell(const cavity_nofit::Polygon& cell) {
    AxisBox box{cell.front().x, cell.front().x, cell.front().y, cell.front().y};
    for (Vec2 point : cell) {
        box.lo_x = min(box.lo_x, point.x);
        box.hi_x = max(box.hi_x, point.x);
        box.lo_y = min(box.lo_y, point.y);
        box.hi_y = max(box.hi_y, point.y);
    }
    return box;
}

struct ComponentGroupingStats {
    size_t component_count = 0;
    size_t total_component_lines = 0;
    size_t max_component_lines = 0;
    size_t max_component_cells = 0;
};

// Shared union-find/line-box diagnostic used by both the free-space and eroded
// free-space component reports.  Only debug diagnostics call this helper.
static ComponentGroupingStats analyze_component_grouping(const vector<AxisBox>& cell_boxes,
                                                         const vector<AxisBox>& line_boxes) {
    struct CellBoxInfo {
        AxisBox box;
        uint32_t parent;
    };
    vector<CellBoxInfo> cells;
    cells.reserve(cell_boxes.size());
    for (uint32_t id = 0; id < cell_boxes.size(); ++id)
        cells.push_back({cell_boxes[id], id});
    auto find_root = [&](uint32_t value) {
        while (cells[value].parent != value) {
            cells[value].parent = cells[cells[value].parent].parent;
            value = cells[value].parent;
        }
        return value;
    };
    auto unite = [&](uint32_t a, uint32_t b) {
        a = find_root(a);
        b = find_root(b);
        if (a != b)
            cells[a].parent = b;
    };
    for (uint32_t i = 0; i < cells.size(); ++i)
        for (uint32_t j = i + 1; j < cells.size(); ++j)
            if (cells[i].box.lo_x <= cells[j].box.hi_x + 1e-6 &&
                cells[j].box.lo_x <= cells[i].box.hi_x + 1e-6 &&
                cells[i].box.lo_y <= cells[j].box.hi_y + 1e-6 &&
                cells[j].box.lo_y <= cells[i].box.hi_y + 1e-6)
                unite(i, j);
    vector<vector<uint32_t>> components(cells.size());
    for (uint32_t i = 0; i < cells.size(); ++i)
        components[find_root(i)].push_back(i);
    vector<uint8_t> local_line_mask(line_boxes.size(), 0);
    ComponentGroupingStats stats;
    for (const auto& component : components) {
        if (component.empty())
            continue;
        ++stats.component_count;
        fill(local_line_mask.begin(), local_line_mask.end(), 0);
        for (uint32_t cell_id : component) {
            const AxisBox& box = cells[cell_id].box;
            for (uint32_t line_id = 0; line_id < line_boxes.size(); ++line_id) {
                const auto& line_box = line_boxes[line_id];
                if (line_box.lo_x <= box.hi_x + 1e-6 && box.lo_x <= line_box.hi_x + 1e-6 &&
                    line_box.lo_y <= box.hi_y + 1e-6 && box.lo_y <= line_box.hi_y + 1e-6)
                    local_line_mask[line_id] = 1;
            }
        }
        const size_t local_count = accumulate(local_line_mask.begin(), local_line_mask.end(), size_t{0});
        stats.total_component_lines += local_count;
        stats.max_component_lines = max(stats.max_component_lines, local_count);
        stats.max_component_cells = max<size_t>(stats.max_component_cells, component.size());
    }
    return stats;
}

// Free-space local-line grouping and the opt-in component diagnostics.  The
// expensive union-find/inflation work is only reachable when
// options.component_diag is true.
static void compute_free_space_diagnostics(GateContext& context, const PreparedArrangement& prepared,
                                           const Pieces& moving, const Pieces& solids,
                                           cavity_filter::Window room, Budget& budget,
                                           Clock::time_point arrangement_start) {
    if (!budget.free_space_projection || budget.free_space_projection->empty())
        return;
    const auto& lines = prepared.lines;
    const auto n = prepared.line_count;

    vector<cavity_nofit::AxisBox> line_boxes;
    line_boxes.reserve(lines.size());
    for (const auto& line : lines) {
        if (line.has_feature)
            line_boxes.push_back(cavity_nofit::expanded_source_box(line, budget.moving_spatial_radius));
        else
            line_boxes.push_back({-1e100, 1e100, -1e100, 1e100});
    }
    size_t total_local = 0, triples_upper = 0, max_local = 0;
    for (const auto& cell : *budget.free_space_projection) {
        const auto cell_box = axis_box_of_cell(cell);
        const cavity_nofit::AxisBox cavity_cell_box{cell_box.lo_x, cell_box.hi_x, cell_box.lo_y,
                                                    cell_box.hi_y};
        size_t local = 0;
        for (const auto& box : line_boxes)
            if (cavity_nofit::boxes_intersect(box, cavity_cell_box, 1e-6))
                ++local;
        total_local += local;
        max_local = max(max_local, local);
        if (local >= 3) {
            const __int128 value = static_cast<__int128>(local) * (local - 1) * (local - 2) / 6;
            triples_upper = static_cast<size_t>(
                min<__int128>(value, static_cast<__int128>(numeric_limits<size_t>::max()) - triples_upper) +
                triples_upper);
        }
    }
    context.stats.free_space_local_triples_upper += triples_upper;
    context.stats.free_space_max_local_lines = max(context.stats.free_space_max_local_lines, max_local);
    context.stats.free_space_local_lines_mean =
        static_cast<double>(total_local) / budget.free_space_projection->size();
    gate_log(context,
             "free-space local line grouping free_cells=%zu mean_local_lines=%.1f "
             "max_local_lines=%zu triple_upper=%zu elapsed=%.1f ms",
             budget.free_space_projection->size(), context.stats.free_space_local_lines_mean, max_local,
             triples_upper, elapsed_ms(arrangement_start));

    if (!context.options->component_diag)
        return;

    // Diagnostic: merge free-space cells by bbox contact and measure how many
    // support lines each connected component could require.
    {
        vector<AxisBox> free_cell_boxes;
        free_cell_boxes.reserve(budget.free_space_projection->size());
        for (const auto& cell : *budget.free_space_projection)
            free_cell_boxes.push_back(axis_box_of_cell(cell));
        vector<AxisBox> diagnostic_line_boxes;
        diagnostic_line_boxes.reserve(line_boxes.size());
        for (const auto& box : line_boxes)
            diagnostic_line_boxes.push_back({box.lo_x, box.hi_x, box.lo_y, box.hi_y});
        const auto grouping = analyze_component_grouping(free_cell_boxes, diagnostic_line_boxes);
        gate_log(context,
                 "free-space component grouping components=%zu mean_lines=%.1f "
                 "max_lines=%zu max_cells=%zu elapsed=%.1f ms",
                 grouping.component_count,
                 grouping.component_count
                     ? static_cast<double>(grouping.total_component_lines) / grouping.component_count
                     : 0.,
                 grouping.max_component_lines, grouping.max_component_cells, elapsed_ms(arrangement_start));
    }

    // Conservative eroded free-space diagnostic: inflate each solid by an
    // octagon contained in the moving part's inscribed disk. The resulting
    // free space is a superset of all feasible representative centres.
    if (context.stats.arrangements == 1 && !moving.empty()) {
        const auto inscribed = cavity_nofit::moving_inscribed_disk(moving);
        gate_log(context, "moving inscribed disk radius=%.6f center=(%.6f,%.6f)", inscribed.radius,
                 inscribed.center.x, inscribed.center.y);
        if (inscribed.radius > 0) {
            const double radius = inscribed.radius;
            const double diagonal = radius * sqrt(.5);
            const cavity_nofit::Polygon octagon{
                {radius, 0},  {diagonal, diagonal},   {0, radius},  {-diagonal, diagonal},
                {-radius, 0}, {-diagonal, -diagonal}, {0, -radius}, {diagonal, -diagonal}};
            Pieces inflated;
            inflated.reserve(solids.size());
            for (const auto& solid : solids) {
                cavity_nofit::Polygon sums;
                sums.reserve(solid.size() * octagon.size());
                for (Vec2 a : solid)
                    for (Vec2 b : octagon)
                        sums.push_back({a.x + b.x, a.y + b.y});
                auto hull = face_tiling::cavity_shape::convex_hull(sums);
                if (hull.size() >= 3)
                    inflated.push_back(move(hull));
            }
            Budget diagnostic_budget{chrono::steady_clock::time_point::max()};
            const auto eroded = free_space(room, inflated, 2 * cavity_filter::margin, &diagnostic_budget);
            if (eroded && !eroded->empty()) {
                double center_radius = 0;
                for (const auto& piece : moving)
                    for (Vec2 point : piece)
                        center_radius = max(center_radius,
                                            sqrt(dot2(point - inscribed.center, point - inscribed.center)));
                vector<AxisBox> center_line_boxes(n);
                for (uint32_t i = 0; i < n; ++i) {
                    const auto& line = lines[i];
                    if (!line.has_feature) {
                        center_line_boxes[i] = {-1e100, 1e100, -1e100, 1e100};
                        continue;
                    }
                    center_line_boxes[i] = {min(line.feature_a.x, line.feature_b.x) - center_radius,
                                            max(line.feature_a.x, line.feature_b.x) + center_radius,
                                            min(line.feature_a.y, line.feature_b.y) - center_radius,
                                            max(line.feature_a.y, line.feature_b.y) + center_radius};
                }
                vector<AxisBox> eroded_cell_boxes;
                eroded_cell_boxes.reserve(eroded->size());
                for (const auto& cell : *eroded)
                    eroded_cell_boxes.push_back(axis_box_of_cell(cell));
                const auto grouping = analyze_component_grouping(eroded_cell_boxes, center_line_boxes);
                gate_log(context,
                         "eroded free-space grouping radius=%.6f center_radius=%.6f "
                         "eroded_cells=%zu components=%zu mean_lines=%.1f "
                         "max_lines=%zu max_cells=%zu elapsed=%.1f ms",
                         radius, center_radius, eroded->size(), grouping.component_count,
                         grouping.component_count
                             ? static_cast<double>(grouping.total_component_lines) / grouping.component_count
                             : 0.,
                         grouping.max_component_lines, grouping.max_component_cells,
                         elapsed_ms(arrangement_start));
            } else {
                gate_log(context, "eroded free-space grouping failed or empty");
            }
        }
    }
}

static void publish_arrangement_stats(Budget& budget, GateContext& context) {
    context.stats.support_lines_generated = budget.support_lines_generated;
    context.stats.raw_support_line_candidates = budget.raw_support_line_candidates;
    context.stats.boundary_support_line_candidates = budget.boundary_support_line_candidates;
    context.stats.pair_bbox_candidates = budget.pair_bbox_candidates;
    context.stats.support_lines_empty_removed = budget.support_lines_empty_removed;
    context.stats.support_groups = budget.support_groups;
    context.stats.wall_lines = budget.wall_lines_kept;
    context.stats.fixed_lines = budget.fixed_lines_kept;
    context.stats.rotating_lines = budget.rotating_lines_kept;
    context.stats.point_domain_lines = budget.point_domain_lines;
    context.stats.minkowski_bbox_skips = budget.minkowski_bbox_skips;
    context.stats.triples_total = budget.triple_combinations;
    context.stats.triples_domain_rejected = budget.triple_domain_rejected;
    context.stats.triples_spatial_rejected = budget.triple_spatial_rejected;
    context.stats.triples_after_pair_graph = budget.triple_candidates_after_pair_graph;
    context.stats.pair_feasible_edges = budget.pair_feasible_edges;
    context.stats.pairs_total = budget.pair_combinations;
    context.stats.pairs_domain_rejected = budget.pair_domain_rejected;
    context.stats.pairs_spatial_rejected = budget.pair_spatial_rejected;
    context.stats.free_space_cells = budget.free_space_cells;
    context.stats.free_space_bbox_area = budget.free_space_bbox_area;
}

// Exact-verification stage shared by GPU root angles and pair-event angles.
// The seen set and unresolved flag deliberately persist for the whole
// arrangement, matching the previous single verify lambda.
class AngleVerifier {
    const vector<Vec2>& outer_;
    const Pieces& moving_;
    const PreparedArrangement& prepared_;
    cavity_filter::Window room_;
    GateContext& context;
    Budget& budget_;
    unordered_set<uint64_t> seen_;
    bool unresolved_ = false;

public:
    AngleVerifier(const vector<Vec2>& outer, const Pieces& moving, const PreparedArrangement& prepared,
                  cavity_filter::Window room, GateContext& context_source, Budget& budget)
        : outer_(outer), moving_(moving), prepared_(prepared), room_(room), context(context_source),
          budget_(budget) {}

    bool unresolved() const {
        return unresolved_;
    }

    Result verify(vector<double>& angles) {
        const auto verify_start = Clock::now();
        merge_coincident_events(angles);
        vector<double> pending;
        pending.reserve(angles.size());
        for (double angle : angles)
            if (seen_.insert(bit_cast<uint64_t>(angle)).second)
                pending.push_back(angle);
        gate_log(context, "verify begin candidate_angles=%zu unseen=%zu", angles.size(), pending.size());
        if (pending.empty())
            return Result::excluded;
        const unsigned max_thread_count =
            static_cast<unsigned>(min<size_t>(24, max<size_t>(1, max(1u, thread::hardware_concurrency()))));
        const unsigned thread_count =
            static_cast<unsigned>(min<size_t>(max_thread_count, max<size_t>(1, pending.size())));
        vector<int8_t> outcomes(pending.size(), -1);
        atomic<bool> possible_found = false;
        atomic<size_t> next_angle{0};
        auto worker_task = [&](unsigned) {
            Budget local = budget_;
            for (;;) {
                if (possible_found.load(memory_order_relaxed))
                    return;
                const size_t i = next_angle.fetch_add(1, memory_order_relaxed);
                if (i >= pending.size())
                    return;
                if (local.expired()) {
                    outcomes[i] = static_cast<int8_t>(Result::unresolved);
                    continue;
                }
                const Result result = at_angle(
                    outer_, moving_, prepared_.exact_solids(), room_, pending[i], 4 * cavity_filter::margin,
                    &local, &prepared_.prepared_solid_bounds, &prepared_.solid_index,
                    &prepared_.exact_geometry, prepared_.center_domain_bbox(), prepared_.center_local);
                outcomes[i] = static_cast<int8_t>(result);
                if (result == Result::possible) {
                    possible_found.store(true, memory_order_relaxed);
                    return;
                }
            }
        };
        if (context.options->verify_worker_pool && thread_count > 1) {
            context.stats.verify_worker_pool = true;
            static thread_local unique_ptr<VerifyWorkerPool> pool;
            if (!pool)
                pool = make_unique<VerifyWorkerPool>(max_thread_count);
            pool->run(worker_task, thread_count);
        } else {
            if (thread_count == 1) {
                worker_task(0);
            } else {
                vector<jthread> workers;
                workers.reserve(thread_count);
                for (unsigned worker = 0; worker < thread_count; ++worker)
                    workers.emplace_back(worker_task, worker);
                for (auto& worker : workers)
                    worker.join();
            }
        }
        if (possible_found.load(memory_order_relaxed))
            return Result::possible;
        size_t checked = 0;
        bool incomplete = false;
        for (int8_t outcome : outcomes) {
            if (outcome < 0) {
                incomplete = true;
                continue;
            }
            ++checked;
            if (outcome == static_cast<int8_t>(Result::unresolved))
                incomplete = true;
        }
        context.stats.angles_examined += checked;
        context.stats.exact_verify_ms += elapsed_ms(verify_start);
        if (incomplete)
            unresolved_ = true;
        gate_log(context, "verify done checked=%zu total_checked=%zu incomplete=%d wall_ms=%.1f", checked,
                 context.stats.angles_examined, (int)incomplete, elapsed_ms(verify_start));
        return incomplete ? Result::unresolved : Result::excluded;
    }
};

struct GpuPipelineOutcome {
    Result result = Result::unresolved;
    bool completed = false;
};

// GPU batch construction, producer/consumer scheduling, root parsing and the
// exact-verify handoff.  The producer jthread and all queue state live in this
// stage object; stop_producer() is called on every ordinary exit and the
// destructor is the final backstop for early exits and exceptions.
class GpuBatchPipeline {
    struct GpuBatchResult {
        vector<CompactRootRecord> records;
        size_t dispatched = 0;
        double submit = 0, readback = 0, kernel = 0;
    };

    const PreparedArrangement& prepared_;
    const GpuFreeSpaceInput& free_space_;
    AngleVerifier& verifier_;
    GateContext& context;
    Budget& budget_;
    TripleBatches& triples_;
    ID3D11ShaderResourceView* geometry_;
    Clock::time_point arrangement_start_;
    size_t& batch_index_;

    static constexpr size_t jobs_per_dispatch = 16384;
    size_t dispatches_per_readback_ = 0;

    mutex queue_mutex_;
    condition_variable queue_cv_;
    deque<GpuBatchResult> ready_;
    static constexpr size_t max_ready_batches = 512;
    atomic<bool> cancel_producer_{false};
    bool producer_done_ = false;
    exception_ptr producer_error_;
    jthread producer_;
    bool producer_stopped_ = false;

    TripleBatches::Packed make_combined_batch() {
        TripleBatches::Packed batch;
        for (size_t group = 0; group < dispatches_per_readback_; ++group) {
            auto part = triples_.next(jobs_per_dispatch);
            if (part.jobs.empty())
                break;
            const uint32_t index_base = static_cast<uint32_t>(batch.k_indices.size());
            for (auto job : part.jobs) {
                job[0] = ((job[0] & 0x7fffffffu) + index_base) | 0x80000000u;
                batch.jobs.push_back(job);
            }
            batch.k_indices.insert(batch.k_indices.end(), part.k_indices.begin(), part.k_indices.end());
        }
        return batch;
    }

    Result process_gpu_result(GpuBatchResult result, size_t current_batch_index) {
        context.stats.kernel_ms += result.kernel;
        context.stats.gpu_submit_ms += result.submit;
        context.stats.gpu_readback_ms += result.readback;

        const auto batch_parse_start = Clock::now();
        struct BatchLocal {
            size_t cpu_fallbacks = 0, records = 0;
            vector<double> angles;
        };
        const unsigned root_thread_count = min(24u, max(1u, thread::hardware_concurrency()));
        vector<BatchLocal> batch_locals(root_thread_count);
        atomic<bool> budget_hit = false;
        {
            vector<jthread> workers;
            workers.reserve(root_thread_count);
            for (unsigned worker = 0; worker < root_thread_count; ++worker) {
                workers.emplace_back([&, worker] {
                    auto& local = batch_locals[worker];
                    vector<double> work;
                    for (size_t position = worker; position < result.records.size();
                         position += root_thread_count) {
                        if (budget_.expired()) {
                            budget_hit.store(true, memory_order_relaxed);
                            return;
                        }
                        const auto& record = result.records[position];
                        ++local.records;
                        work.clear();
                        const uint32_t i = record.ij & 0xffffu;
                        const uint32_t j = record.ij >> 16u;
                        const uint32_t k = record.k_flags & 0xffffu;
                        const uint32_t flags = record.k_flags >> 16u;
                        if (flags & 1u) {
                            ++local.cpu_fallbacks;
                            if (i >= prepared_.lines.size() || j >= prepared_.lines.size() ||
                                k >= prepared_.lines.size()) {
                                budget_hit.store(true, memory_order_relaxed);
                                return;
                            }
                            if (const auto equation = triple_equation(prepared_.lines[i], prepared_.lines[j],
                                                                      prepared_.lines[k]))
                                add_events(equation->first, equation->second, work);
                            local.angles.insert(local.angles.end(), work.begin(), work.end());
                        } else {
                            local.angles.push_back(record.angle);
                        }
                    }
                });
            }
            for (auto& worker : workers)
                worker.join();
        }
        vector<double> angles;
        size_t batch_submitted = result.dispatched, batch_records = 0;
        for (auto& local : batch_locals) {
            batch_records += local.records;
            context.stats.cpu_fallbacks += local.cpu_fallbacks;
            angles.insert(angles.end(), local.angles.begin(), local.angles.end());
        }
        context.stats.triple_combinations += batch_submitted;
        context.stats.triples_submitted += batch_submitted;
        context.stats.gpu_root_records += batch_records;
        context.stats.root_parse_ms += elapsed_ms(batch_parse_start);
        if (budget_hit.load(memory_order_relaxed) || budget_.expired())
            return Result::unresolved;
        if ((current_batch_index & 3u) == 0)
            gate_log(
                context,
                "readback-group %zu dispatched=%zu compact_records=%zu angles_kept=%zu submitted_total=%zu "
                "angles_checked=%zu gpu_records_total=%zu elapsed=%.1f ms",
                current_batch_index, batch_submitted, batch_records, angles.size(),
                context.stats.triples_submitted, context.stats.angles_examined,
                context.stats.gpu_root_records, elapsed_ms(arrangement_start_));
        const auto found = verifier_.verify(angles);
        publish_arrangement_stats(budget_, context);
        return found;
    }

    GpuBatchResult submit_packed_batch(const TripleBatches::Packed& batch) {
        GpuBatchResult result;
        for (const auto& job : batch.jobs)
            result.dispatched += job[3];
        result.records =
            context.device->run_compact_roots(geometry_, batch.k_indices, batch.jobs, free_space_.grid,
                                              result.submit, result.readback, result.kernel, 32);
        return result;
    }

public:
    GpuBatchPipeline(const PreparedArrangement& prepared, const GpuFreeSpaceInput& free_space,
                     AngleVerifier& verifier, GateContext& context_source, Budget& budget,
                     TripleBatches& triples, ID3D11ShaderResourceView* geometry,
                     Clock::time_point arrangement_start, size_t& batch_index)
        : prepared_(prepared), free_space_(free_space), verifier_(verifier), context(context_source),
          budget_(budget), triples_(triples), geometry_(geometry), arrangement_start_(arrangement_start),
          batch_index_(batch_index) {}

    ~GpuBatchPipeline() noexcept {
        try {
            stop_producer();
        } catch (...) {
        }
    }

    void stop_producer() {
        if (producer_stopped_)
            return;
        producer_stopped_ = true;
        cancel_producer_.store(true, memory_order_relaxed);
        triples_.cancel();
        queue_cv_.notify_all();
        if (producer_.joinable())
            producer_.join();
    }

    GpuPipelineOutcome run() {
        constexpr size_t jobs_per_dispatch_local = jobs_per_dispatch;
        dispatches_per_readback_ = context.options->readback_group;
        context.stats.readback_group_size = dispatches_per_readback_;
        gate_log(context, "compact readback group=%zu jobs_per_dispatch=%zu pipeline=1",
                 dispatches_per_readback_, jobs_per_dispatch_local);
        const bool use_small_batch_fast_path = context.options->enable_small_batch_fast_path &&
                                               prepared_.localization.used && prepared_.line_count <= 2000;

        if (use_small_batch_fast_path) {
            context.stats.small_batch_fast_path = true;
            const auto enum_wait_start = Clock::now();
            triples_.wait_until_enumeration_done();
            context.stats.enumeration_wait_ms += elapsed_ms(enum_wait_start);
            while (!budget_.expired()) {
                auto batch = make_combined_batch();
                if (batch.jobs.empty())
                    break;
                ++batch_index_;
                if (batch.k_indices.empty())
                    batch.k_indices.push_back(0);
                auto result = submit_packed_batch(batch);
                const auto found = process_gpu_result(move(result), batch_index_);
                if (found != Result::excluded)
                    return {found, false};
            }
        } else {
            // Producer: submit GPU batches and wait for their compact
            // readbacks. Consumer (this thread): parse roots and run exact
            // polygon verification. The stages overlap; no geometric work is
            // skipped or reordered.
            producer_ = jthread([this] {
                try {
                    while (!budget_.expired() && !cancel_producer_.load(memory_order_relaxed)) {
                        auto batch = make_combined_batch();
                        if (batch.jobs.empty())
                            break;
                        if (batch.k_indices.empty())
                            batch.k_indices.push_back(0);
                        auto result = submit_packed_batch(batch);
                        unique_lock lock(queue_mutex_);
                        queue_cv_.wait(lock, [&] {
                            return cancel_producer_.load(memory_order_relaxed) ||
                                   ready_.size() < max_ready_batches;
                        });
                        if (cancel_producer_.load(memory_order_relaxed))
                            break;
                        ready_.push_back(move(result));
                        queue_cv_.notify_all();
                    }
                } catch (...) {
                    {
                        lock_guard lock(queue_mutex_);
                        producer_error_ = current_exception();
                    }
                }
                {
                    lock_guard lock(queue_mutex_);
                    producer_done_ = true;
                }
                queue_cv_.notify_all();
            });

            // Let GPU production overlap triangle enumeration, but defer root
            // parse and exact verification until enumeration workers have
            // released the CPU.
            {
                const auto enum_wait_start = Clock::now();
                triples_.wait_until_enumeration_done();
                context.stats.enumeration_wait_ms += elapsed_ms(enum_wait_start);
            }

            while (!budget_.expired()) {
                GpuBatchResult result;
                {
                    unique_lock lock(queue_mutex_);
                    const auto wait_start = Clock::now();
                    queue_cv_.wait(lock, [&] {
                        return !ready_.empty() || producer_done_ ||
                               cancel_producer_.load(memory_order_relaxed);
                    });
                    context.stats.pipeline_wait_ms += elapsed_ms(wait_start);
                    if (ready_.empty()) {
                        if (producer_done_)
                            break;
                        continue;
                    }
                    result = move(ready_.front());
                    ready_.pop_front();
                }
                queue_cv_.notify_all();
                ++batch_index_;
                const auto found = process_gpu_result(move(result), batch_index_);
                if (found != Result::excluded) {
                    stop_producer();
                    return {found, false};
                }
            }
            stop_producer();
            if (producer_error_)
                rethrow_exception(producer_error_);
        }

        triples_.finalize_stats(budget_);
        publish_arrangement_stats(budget_, context);
        gate_log(context, "triple-build finalized candidates=%zu submitted=%zu elapsed=%.1f ms",
                 budget_.triple_candidates_after_pair_graph, context.stats.triples_submitted,
                 elapsed_ms(arrangement_start_));
        gate_log(context,
                 "triple verify loop finished batches=%zu submitted=%zu angles_checked=%zu elapsed=%.1f ms",
                 batch_index_, context.stats.triples_submitted, context.stats.angles_examined,
                 elapsed_ms(arrangement_start_));
        return {budget_.expired() ? Result::unresolved : Result::excluded, true};
    }
};

static Result finalize_arrangement_result(Result verify_result, bool unresolved, Budget& budget) {
    (void)budget;
    return verify_result == Result::excluded && unresolved ? Result::unresolved : verify_result;
}

static Result check_gpu_arrangement(GateContext& context, const vector<Vec2>& outer, const Pieces& moving,
                                    const Pieces& solids, cavity_filter::Window room, vector<Line> lines,
                                    Budget& budget) {
    const auto arrangement_start = Clock::now();
    auto prepared_optional = prepare_arrangement(context, outer, moving, solids, room, move(lines), budget);
    if (!prepared_optional)
        return Result::unresolved;
    auto& prepared = *prepared_optional;

    // Start pair-event generation before GPU work so its CPU cost overlaps
    // candidate enumeration and readback.  PairEventJob's destructor is the
    // cancellation/join backstop for every early-return and exception path.
    PairEventJob pair_events(move(prepared.pair_source_lines), budget);

    const auto free_space_input = prepare_gpu_free_space_input(context, outer, room, budget);
    compute_free_space_diagnostics(context, prepared, moving, solids, room, budget, arrangement_start);
    gate_log(context, "arrangement begin lines=%u arrangement=%zu free_cells=%zu elapsed=%.1f ms",
             prepared.line_count, context.stats.arrangements,
             budget.free_space_projection ? budget.free_space_projection->size() : 0,
             elapsed_ms(arrangement_start));
    publish_arrangement_stats(budget, context);

    const auto geometry = context.device->upload_geometry(uploadable(prepared.lines));
    const auto build_start = Clock::now();
    TripleBatches triples(context, prepared.lines, outer, room, budget);
    gate_log(context, "candidate enumeration stream started elapsed=%.1f ms total_elapsed=%.1f ms",
             elapsed_ms(build_start), elapsed_ms(arrangement_start));
    AngleVerifier verifier(outer, moving, prepared, room, context, budget);
    size_t batch_index = 0;
    GpuBatchPipeline pipeline(prepared, free_space_input, verifier, context, budget, triples, geometry.get(),
                              arrangement_start, batch_index);
    const auto pipeline_outcome = pipeline.run();
    if (!pipeline_outcome.completed)
        return pipeline_outcome.result;
    if (budget.expired())
        return Result::unresolved;

    {
        const auto pair_join_start = Clock::now();
        pair_events.join();
        context.stats.pair_generation_wait_ms += elapsed_ms(pair_join_start);
        if (const auto error = pair_events.exception())
            rethrow_exception(error);
        pair_events.merge_stats(budget);
        publish_arrangement_stats(budget, context);
    }
    if (!pair_events.ok()) {
        gate_log(context, "pair-event generation aborted by budget elapsed=%.1f ms",
                 elapsed_ms(arrangement_start));
        return Result::unresolved;
    }
    gate_log(context, "pair-event stage verify begin roots=%zu generation_wait_ms=%.1f elapsed=%.1f ms",
             pair_events.events().size(), context.stats.pair_generation_wait_ms,
             elapsed_ms(arrangement_start));
    const auto found = verifier.verify(pair_events.events());
    publish_arrangement_stats(budget, context);
    const auto final_result = finalize_arrangement_result(found, verifier.unresolved(), budget);
    gate_log(context, "arrangement done result=%d lines=%u angles_checked=%zu elapsed=%.1f ms",
             (int)final_result, prepared.line_count, context.stats.angles_examined,
             elapsed_ms(arrangement_start));
    return final_result;
}

// Explicit bridge from the production cavity_nofit backend interface to the
// existing GPU arrangement verifier. The adapter owns no state beyond the
// gate's current device pointer and does not alter core geometry.
class GpuNofitBackend final : public cavity_nofit::Backend {
    GateContext& context;

public:
    explicit GpuNofitBackend(GateContext& context_source) : context(context_source) {}
    std::optional<cavity_nofit::Result>
    try_any_yaw(const cavity_nofit::Polygon& outer, const cavity_nofit::Pieces& moving,
                const cavity_nofit::Pieces& solids, cavity_filter::Window room,
                const std::vector<cavity_nofit::Line>& lines, cavity_nofit::Budget& budget) override {
        if (!context.device)
            return std::nullopt;
        return check_gpu_arrangement(context, outer, moving, solids, room, lines, budget);
    }
};

static Json active_domain_statistics(const vector<Line>& lines) {
    struct Occurrence {
        double lo, hi;
        uint32_t line;
    };
    struct Event {
        double angle;
        bool start;
        uint32_t line;
    };
    vector<Occurrence> occurrences;
    vector<Event> events;
    for (uint32_t i = 0; i < lines.size(); ++i) {
        for (auto [lo, hi] : domain_segments(lines[i])) {
            if (hi < lo)
                swap(lo, hi);
            occurrences.push_back({lo, hi, i});
            events.push_back({lo, true, i});
            events.push_back({hi, false, i});
        }
    }
    sort(events.begin(), events.end(), [](const Event& a, const Event& b) {
        if (a.angle != b.angle)
            return a.angle < b.angle;
        return a.start > b.start;
    });
    unordered_map<uint32_t, int> counts;
    vector<uint32_t> active;
    size_t active_unique = 0, max_active = 0, active_samples = 0;
    double active_sum = 0;
    auto add_line = [&](uint32_t id) {
        if (counts[id]++ == 0) {
            active.push_back(id);
            ++active_unique;
        }
    };
    auto remove_line = [&](uint32_t id) {
        auto it = counts.find(id);
        if (it == counts.end())
            return;
        if (--it->second == 0) {
            counts.erase(it);
            --active_unique;
            auto where = find(active.begin(), active.end(), id);
            if (where != active.end()) {
                *where = active.back();
                active.pop_back();
            }
        }
    };
    size_t at = 0;
    while (at < events.size()) {
        const double angle = events[at].angle;
        while (at < events.size() && events[at].angle == angle && events[at].start)
            add_line(events[at++].line);
        max_active = max(max_active, active_unique);
        active_sum += static_cast<double>(active_unique);
        ++active_samples;
        while (at < events.size() && events[at].angle == angle && !events[at].start)
            remove_line(events[at++].line);
    }
    size_t walls = 0, fixed = 0, rotating = 0, full = 0, point = 0;
    set<tuple<bool, double, double, double>> groups;
    for (const auto& line : lines) {
        if (line.kind == LineKind::wall)
            ++walls;
        else if (line.kind == LineKind::obstacle_fixed)
            ++fixed;
        else if (line.kind == LineKind::obstacle_rotating)
            ++rotating;
        if (line.domain_state == DomainState::full)
            ++full;
        if (line.domain_state == DomainState::arc && line.domain_length <= 1e-14)
            ++point;
        groups.emplace(line.rotating, line.normal.x, line.normal.y, line.base);
    }
    return Json::Object{{"active_lines_max", max_active},
                        {"active_lines_mean_at_events", active_samples ? active_sum / active_samples : 0.},
                        {"occurrence_count", occurrences.size()},
                        {"line_groups_by_normal_offset", groups.size()},
                        {"wall_lines", walls},
                        {"fixed_lines", fixed},
                        {"rotating_lines", rotating},
                        {"full_domain_lines", full},
                        {"point_domain_lines", point}};
}

static void verify_gpu_arrangement_fixtures() {
    const cavity_filter::Window room{{0, 0}, {10, 10}};
    for (const auto& [a, b, expected] :
         array{tuple{13., 1., Result::possible}, tuple{12., 3., Result::excluded}}) {
        const Poly part{cavity_nofit::rectangle({{0, 0}, {a, b}}), {}};
        const auto moving = decompose(part);
        Budget time{Clock::now() + chrono::seconds(5)};
        if (!moving || any_yaw(part.outer, *moving, {}, room, time) != expected)
            throw runtime_error("GPU arrangement fixture failed");
    }
    Poly frame;
    frame.outer = cavity_nofit::rectangle(room);
    frame.holes = {{{2, 2}, {2, 8}, {8, 8}, {8, 2}}};
    const auto frame_pieces = decompose(frame);
    if (!frame_pieces)
        throw runtime_error("GPU cavity frame decomposition failed");
    for (const auto& [size, expected] : array{tuple{6., Result::possible}, tuple{6.1, Result::excluded}}) {
        const Poly part{cavity_nofit::rectangle({{0, 0}, {size, 6}}), {}};
        const auto moving = decompose(part);
        Budget time{Clock::now() + chrono::seconds(5)};
        if (!moving || any_yaw(part.outer, *moving, *frame_pieces, room, time) != expected)
            throw runtime_error("GPU cavity localization fixture failed");
    }
}

static int layout_gate(const string& shader, const string& input, const string& checkpoint,
                       double milliseconds, bool debug, size_t case_limit = 0) {
    if (shader.find("face-nofit-roots-compact-gpu.hlsl") == string::npos)
        throw runtime_error("The layout gate now requires tests/face-nofit-roots-compact-gpu.hlsl");
    if (!isfinite(milliseconds) || milliseconds < 0)
        throw runtime_error("Gate expects a nonnegative budget; 0 means unlimited");
    // Parse all environment-driven gate configuration exactly once.  The
    // resulting object is passed explicitly down the backend/arrangement path;
    // no deeper function reads the process environment.
    GateOptions options = GateOptions::from_environment();
    options.debug = debug;
    GateContext context;
    context.debug = false; // Fixtures historically ran before gate debug was enabled.
    context.options = &options;
    const auto problem = parse_problem(parse_json_file(input), input, false);
    Model model(problem, true, true);
    model.enable_cavity_exact_prune();
    collect(model, checkpoint);
    Compute gpu(shader);
    {
        GateContext fixture_context;
        fixture_context.device = &gpu;
        fixture_context.debug = false;
        fixture_context.options = &options;
        verify_gpu_arrangement_fixtures();
        verify_free_space_index_fixtures();
        verify_pair_q_box_fixtures();
        verify_cavity_line_localization_fixture(fixture_context, &options.localization_cache);
    }
    context.debug = debug;
    for (const auto& warning : options.warnings)
        gate_log(context, "gate option warning: %s", warning.c_str());
    gate_log(context, "effective options=%s", json_dump(options.to_json(), 0).c_str());
    gate_log(context, "gate start input=%s checkpoint=%s budget_ms=%.0f (%s) debug=%d samples=%zu",
             input.c_str(), checkpoint.c_str(), milliseconds, milliseconds == 0 ? "unlimited" : "limited",
             (int)debug, samples.size());
    Json::Array cases;
    if (case_limit == 0 || case_limit > samples.size())
        case_limit = samples.size();
    size_t case_index = 0;
    for (const auto& sample : samples) {
        if (case_index++ >= case_limit)
            break;
        auto probe = [&](const Compute* device) {
            struct DeviceReset {
                GateContext& context;
                ~DeviceReset() {
                    context.device = nullptr;
                }
            } device_reset{context};
            context.device = device;
            context.stats = {};
            GpuNofitBackend backend(context);
            const auto unresolved_count = model.cavity_exact_unresolved.load();
            const auto cache_before = cavity_localization_cache_snapshot();
            const auto start = Clock::now();
            gate_log(context, "layout begin case=%zu depth=%zu part=%s path=%s budget_ms=%.0f", case_index,
                     sample.depth, problem.parts[sample.type].id.c_str(), device ? "gpu" : "cpu",
                     milliseconds);
            const bool retain = model.has_geometric_cavity_room(
                sample.type, sample.layout, search_deadline_after(start, milliseconds / 1000.), nullptr,
                nullptr, device ? &backend : nullptr);
            context.device = nullptr;
            const double time = elapsed(start);
            const auto cache_after = cavity_localization_cache_snapshot();
            context.stats.cache_enabled = options.localization_cache.enabled;
            context.stats.cache_hits = static_cast<size_t>(cache_after.hits - cache_before.hits);
            context.stats.cache_misses = static_cast<size_t>(cache_after.misses - cache_before.misses);
            context.stats.cache_bypasses = static_cast<size_t>(cache_after.bypasses - cache_before.bypasses);
            context.stats.cache_geometry_hits =
                static_cast<size_t>(cache_after.geometry_hits - cache_before.geometry_hits);
            context.stats.cache_full_hits =
                static_cast<size_t>(cache_after.full_hits - cache_before.full_hits);
            context.stats.geometry_cache_inserts =
                static_cast<size_t>(cache_after.geometry_inserts - cache_before.geometry_inserts);
            context.stats.geometry_cache_evictions =
                static_cast<size_t>(cache_after.geometry_evictions - cache_before.geometry_evictions);
            context.stats.line_cache_inserts =
                static_cast<size_t>(cache_after.line_inserts - cache_before.line_inserts);
            context.stats.line_cache_evictions =
                static_cast<size_t>(cache_after.line_evictions - cache_before.line_evictions);
            context.stats.cache_inserts =
                context.stats.geometry_cache_inserts + context.stats.line_cache_inserts;
            context.stats.cache_evictions =
                context.stats.geometry_cache_evictions + context.stats.line_cache_evictions;
            context.stats.cache_lookup_ms = cache_after.lookup_ms - cache_before.lookup_ms;
            context.stats.cache_compute_ms = cache_after.compute_ms - cache_before.compute_ms;
            context.stats.cache_store_ms = cache_after.store_ms - cache_before.store_ms;
            context.stats.cavity_localization_ms = cache_after.localization_ms - cache_before.localization_ms;
            context.stats.cache_entries = cache_after.entries;
            context.stats.cache_bytes = cache_after.bytes;
            context.stats.geometry_cache_entries = cache_after.geometry_entries;
            context.stats.geometry_cache_bytes = cache_after.geometry_bytes;
            context.stats.line_cache_entries = cache_after.line_entries;
            context.stats.line_cache_bytes = cache_after.line_bytes;
            context.device = nullptr;
            const char* outcome = !retain                                                    ? "excluded"
                                  : model.cavity_exact_unresolved.load() != unresolved_count ? "unresolved"
                                                                                             : "possible";
            gate_log(context,
                     "layout end case=%zu depth=%zu path=%s outcome=%s wall_ms=%.1f "
                     "support_lines=%zu pair_edges=%zu triples_after_graph=%zu submitted=%zu "
                     "angles_checked=%zu roots_room_rejected=%zu roots_free_rejected=%zu "
                     "localization_ms=%.2f cache_hits=%zu cache_misses=%zu "
                     "cache_bypasses=%zu cache_geometry_hits=%zu cache_full_hits=%zu "
                     "cache_lookup_ms=%.2f cache_compute_ms=%.2f "
                     "cache_entries=%zu cache_bytes=%zu",
                     case_index, sample.depth, device ? "gpu" : "cpu", outcome, time,
                     context.stats.support_lines, context.stats.pair_feasible_edges,
                     context.stats.triples_after_pair_graph, context.stats.triples_submitted,
                     context.stats.angles_examined, context.stats.roots_outside_room,
                     context.stats.roots_outside_free_space, context.stats.cavity_localization_ms,
                     context.stats.cache_hits, context.stats.cache_misses, context.stats.cache_bypasses,
                     context.stats.cache_geometry_hits, context.stats.cache_full_hits,
                     context.stats.cache_lookup_ms, context.stats.cache_compute_ms,
                     context.stats.cache_entries, context.stats.cache_bytes);
            return Json::Object{
                {"outcome", outcome},
                {"wall_ms", time},
                {"arrangements_entered", context.stats.arrangements},
                {"support_lines_after_filter", context.stats.support_lines},
                {"cavity_localized_support_lines", context.stats.cavity_localized_support_lines},
                {"local_verification_solids", context.stats.local_verification_solids},
                {"cavity_eroded_cells", context.stats.cavity_eroded_cells},
                {"moving_inscribed_radius", context.stats.moving_inscribed_radius},
                {"support_lines_generated_before_canonical_dedup", context.stats.support_lines_generated},
                {"raw_support_line_candidates_from_convex_cells", context.stats.raw_support_line_candidates},
                {"boundary_support_line_candidates", context.stats.boundary_support_line_candidates},
                {"support_groups_generated", context.stats.support_groups},
                {"bbox_expanded_feature_pair_candidates", context.stats.pair_bbox_candidates},
                {"support_lines_removed_empty_or_nonhull", context.stats.support_lines_empty_removed},
                {"wall_support_lines", context.stats.wall_lines},
                {"fixed_obstacle_support_lines", context.stats.fixed_lines},
                {"rotating_obstacle_support_lines", context.stats.rotating_lines},
                {"zero_width_tangent_support_lines", context.stats.point_domain_lines},
                {"minkowski_bbox_skips", context.stats.minkowski_bbox_skips},
                {"triples_total", context.stats.triples_total},
                {"triples_skipped_by_active_domain", context.stats.triples_domain_rejected},
                {"triples_skipped_by_translation_box", context.stats.triples_spatial_rejected},
                {"triples_submitted_to_gpu", context.stats.triples_submitted},
                {"triples_generated", context.stats.triple_combinations},
                {"pairs_total", context.stats.pairs_total},
                {"pairs_skipped_by_active_domain", context.stats.pairs_domain_rejected},
                {"pairs_skipped_by_translation_box", context.stats.pairs_spatial_rejected},
                {"free_space_cell_count_total", context.stats.free_space_cells},
                {"free_space_bbox_area_total", context.stats.free_space_bbox_area},
                {"pair_edges_after_graph", context.stats.pair_feasible_edges},
                {"triples_after_pair_graph", context.stats.triples_after_pair_graph},
                {"angles_checked_against_polygon", context.stats.angles_examined},
                {"roots_rejected_outside_room", context.stats.roots_outside_room},
                {"roots_rejected_outside_free_space", context.stats.roots_outside_free_space},
                {"roots_rejected_by_center_free_space", context.stats.roots_outside_center_free_space},
                {"gpu_root_records_returned", context.stats.gpu_root_records},
                {"compact_readback_group_size", context.stats.readback_group_size},
                {"free_space_local_line_triples_upper", context.stats.free_space_local_triples_upper},
                {"free_space_max_local_lines", context.stats.free_space_max_local_lines},
                {"free_space_mean_local_lines", context.stats.free_space_local_lines_mean},
                {"free_space_point_index_build_ms", context.stats.free_space_index_build_ms},
                {"numerically_uncertain_triples_recomputed", context.stats.cpu_fallbacks},
                {"gpu_kernel_ms", context.stats.kernel_ms},
                {"root_parse_ms", context.stats.root_parse_ms},
                {"exact_verify_ms", context.stats.exact_verify_ms},
                {"gpu_submit_ms", context.stats.gpu_submit_ms},
                {"gpu_readback_ms", context.stats.gpu_readback_ms},
                {"pipeline_wait_ms", context.stats.pipeline_wait_ms},
                {"enumeration_wait_ms", context.stats.enumeration_wait_ms},
                {"pair_generation_wait_ms", context.stats.pair_generation_wait_ms},
                {"cavity_localization_ms", context.stats.cavity_localization_ms},
                {"localization_cache_enabled", context.stats.cache_enabled},
                {"localization_cache_hits", context.stats.cache_hits},
                {"localization_cache_misses", context.stats.cache_misses},
                {"localization_cache_bypasses", context.stats.cache_bypasses},
                {"localization_cache_geometry_hits", context.stats.cache_geometry_hits},
                {"localization_cache_full_line_hits", context.stats.cache_full_hits},
                {"localization_cache_inserts", context.stats.cache_inserts},
                {"localization_cache_evictions", context.stats.cache_evictions},
                {"localization_geometry_cache_inserts", context.stats.geometry_cache_inserts},
                {"localization_geometry_cache_evictions", context.stats.geometry_cache_evictions},
                {"localization_line_cache_inserts", context.stats.line_cache_inserts},
                {"localization_line_cache_evictions", context.stats.line_cache_evictions},
                {"localization_cache_hit_rate",
                 context.stats.cache_hits + context.stats.cache_misses
                     ? static_cast<double>(context.stats.cache_hits) /
                           static_cast<double>(context.stats.cache_hits + context.stats.cache_misses)
                     : 0.},
                {"localization_cache_lookup_ms", context.stats.cache_lookup_ms},
                {"localization_cache_compute_ms", context.stats.cache_compute_ms},
                {"localization_cache_store_ms", context.stats.cache_store_ms},
                {"localization_cache_entries", context.stats.cache_entries},
                {"localization_cache_bytes", context.stats.cache_bytes},
                {"localization_geometry_cache_entries", context.stats.geometry_cache_entries},
                {"localization_geometry_cache_bytes", context.stats.geometry_cache_bytes},
                {"localization_line_cache_entries", context.stats.line_cache_entries},
                {"localization_line_cache_bytes", context.stats.line_cache_bytes},
                {"small_batch_fast_path", context.stats.small_batch_fast_path},
                {"verify_worker_pool", context.stats.verify_worker_pool}};
        };
        Json cpu_result;
        if (debug)
            cpu_result = Json::Object{{"outcome", "skipped_debug"}, {"wall_ms", 0.0}};
        else
            cpu_result = probe(nullptr);
        const auto gpu_result = probe(&gpu);
        Json case_result = Json::Object{{"depth", sample.depth},
                                        {"part", problem.parts[sample.type].id},
                                        {"captured_support_lines", sample.lines.size()},
                                        {"active_domains", active_domain_statistics(sample.lines)},
                                        {"cpu", cpu_result},
                                        {"gpu", gpu_result}};
        if (options.cavity_cache_warm_probe)
            case_result["warm_repeat"] = probe(&gpu);
        cases.emplace_back(move(case_result));
    }
    gate_log(context, "gate done cases=%zu", cases.size());
    cout << json_dump(Json::Object{{"budget_per_layout_ms", milliseconds},
                                   {"unlimited_budget", milliseconds == 0},
                                   {"debug_mode", debug},
                                   {"effective_options", options.to_json()},
                                   {"geometry_fixtures_passed", true},
                                   {"cases", move(cases)}},
                      2)
         << endl;
    return 0;
}
}
