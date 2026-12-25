#pragma once

// Included inside namespace face_tiling.
enum class ProfilePhase : size_t {
    worker,
    queue_wait,
    checkpoint_pause,
    preparation,
    orientation,
    empty_cache,
    cavity,
    cavity_projection_cache,
    cavity_layer_decisions,
    cavity_prefix_cache,
    cavity_moving_cover_cache,
    cavity_layout_gate,
    cavity_exact_proof,
    cavity_moving_cover,
    cavity_fixed_cover,
    cavity_subtraction,
    cavity_constraint_build,
    cavity_screen_build,
    cavity_horizontal_windows,
    cavity_horizontal_restriction,
    cavity_screen_checks,
    cavity_cell_membership,
    cavity_origin_checks,
    contact_index,
    contact_pairs,
    equations,
    pose_validation,
    fit_bounds,
    polygon_collision,
    horizontal_overlap,
    register_children,
    candidate_generation,
    feature_exposure,
    slide_collision_sweep,
    vertical_intervals,
    candidate_dedup,
    count
};

struct PhaseTotals {
    static constexpr array names{"worker_other",
                                 "queue_wait",
                                 "checkpoint_pause",
                                 "layout_and_contact_preparation",
                                 "orientation_geometry",
                                 "empty_result_cache",
                                 "cavity_query_other",
                                 "cavity_projection_cache",
                                 "cavity_layer_decisions",
                                 "cavity_prefix_cache",
                                 "cavity_moving_cover_cache",
                                 "cavity_layout_gate",
                                 "cavity_exact_proof",
                                 "cavity_moving_cover",
                                 "cavity_fixed_cover",
                                 "cavity_obstacle_subtraction",
                                 "cavity_constraint_build",
                                 "cavity_screen_build",
                                 "cavity_horizontal_windows",
                                 "cavity_horizontal_restriction",
                                 "cavity_screen_checks",
                                 "cavity_cell_membership",
                                 "cavity_origin_checks",
                                 "contact_index",
                                 "contact_pair_filtering",
                                 "equation_solving",
                                 "pose_construction_and_local_dedup",
                                 "fit_bounds_and_dispatch",
                                 "exact_polygon_collision",
                                 "exact_horizontal_overlap",
                                 "register_children",
                                 "candidate_generation_unattributed",
                                 "feature_exposure_checks",
                                 "slide_trim_and_collision_sweep",
                                 "vertical_interval_solving",
                                 "candidate_dedup"};
    static_assert(names.size() == static_cast<size_t>(ProfilePhase::count));
    array<uint64_t, names.size()> ns{}, entries{};

    void merge(const PhaseTotals& other) {
        for (size_t i = 0; i < names.size(); ++i) {
            ns[i] += other.ns[i];
            entries[i] += other.entries[i];
        }
    }

    Json report() const {
        Json phases(Json::Object{});
        uint64_t total = 0, waiting = 0;
        for (size_t i = 0; i < names.size(); ++i) {
            total += ns[i];
            if (i == static_cast<size_t>(ProfilePhase::queue_wait) ||
                i == static_cast<size_t>(ProfilePhase::checkpoint_pause))
                waiting += ns[i];
            phases[names[i]] = Json::Object{{"worker_seconds", ns[i] / 1e9},
                                            {"scope_entries", static_cast<int64_t>(entries[i])}};
        }
        return Json::Object{{"worker_seconds_total", total / 1e9},
                            {"worker_seconds_excluding_wait", (total - waiting) / 1e9},
                            {"phases", move(phases)}};
    }
};

class WorkerProfile {
    using Clock = chrono::steady_clock;
    ProfilePhase active = ProfilePhase::count;
    Clock::time_point previous;

public:
    PhaseTotals totals;

    ProfilePhase change(ProfilePhase phase) {
        const auto now = Clock::now();
        if (active != ProfilePhase::count)
            totals.ns[static_cast<size_t>(active)] +=
                chrono::duration_cast<chrono::nanoseconds>(now - previous).count();
        previous = now;
        const auto old = active;
        active = phase;
        return old;
    }
};

// Switch phases on entry and restore the parent on exit so nested scopes
// account for each elapsed interval exactly once.
class ProfileScope {
    WorkerProfile* profile;
    ProfilePhase parent = ProfilePhase::count;

public:
    ProfileScope(WorkerProfile* profile, ProfilePhase phase) : profile(profile) {
        if (!profile)
            return;
        parent = profile->change(phase);
        ++profile->totals.entries[static_cast<size_t>(phase)];
    }
    ProfileScope(const ProfileScope&) = delete;
    ProfileScope& operator=(const ProfileScope&) = delete;
    ~ProfileScope() {
        if (profile)
            profile->change(parent);
    }
};
