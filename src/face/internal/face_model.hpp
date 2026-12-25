#pragma once

// face_model.hpp - included inside the face_tiling namespace context.
// Layered/contact Model declaration.
struct Model {
    const Problem& input;
    double width, depth, thickness, ratio, support_ratio, contact_tol;
    bool symmetry = true;
    bool allow_endpoint_anchor, layered, strict_limit;
    int min_contact_faces;
    bool rank_wide_contacts, fitted_contact_bands, fitted_contact_fallback_only, fixed_support_fallback;
    bool rectangular_cavity_filter;
    bool local_rect_cover;
    bool cavity_constraints;
    size_t lazy_batch = 0;
    bool lazy_reuse_workspace = true;
    bool geometric_packing = false, improve_after_solution = false;
    bool batch_by_part = false;
    bool nominal_three_contacts = false;
    // Physical packing still requires collision/bounds/side-contact candidates,
    // but this can relax the coplanar top-face support rule for research runs.
    bool require_horizontal_support = true;
    bool use_contact_events = false;
    bool use_contact_groups = false;
    // Contact-group runs use a layout-graph search by default. The legacy
    // add-only generator remains available for controlled A/B comparison.
    bool layout_graph_search = false;
    // Version 2 searches floating single-step layouts.  Candidate generation
    // uses the same contact equations but does not require a support face.
    bool floating_candidates = false;
    bool root_face_first = false;
    double fixed_floor_z = 0.;
    Poly fixed_floor_support;
    mutable atomic<uint64_t> root_face_first_poses{0};
    mutable atomic<uint64_t> contact_event_pairs{0}, contact_event_circle_pairs{0}, contact_event_triples{0},
        contact_event_candidates{0};
    mutable atomic<uint64_t> exact_contact_slides{0}, surviving_contact_slides{0};
    // Conservative collision prefilter: inner rectangles can prove that every
    // translation on a rail is blocked without constructing exact polygon spans.
    mutable atomic<uint64_t> inner_cover_slide_checks{0}, inner_cover_slide_prunes{0};
    mutable atomic<uint64_t> contact_group_count{0}, contact_group_fallbacks{0};
    mutable atomic<uint64_t> contact_paths_started{0}, contact_paths_survived{0}, contact_path_roots{0};
    mutable atomic<uint64_t> mixed_paths_started{0}, mixed_paths_survived{0};
    mutable atomic<uint64_t> contact_pose_proposals{0}, contact_pose_screened{0}, contact_pose_fits{0},
        contact_pose_fit_reuses{0}, contact_path_collision_prunes{0};
    // Research fallback: if no normal two-side-contact pose exists, slide along
    // one side contact and use collision/support interval endpoints (which are
    // themselves critical-contact positions) as extra candidates.
    bool single_side_contact_fallback = false;
    size_t single_side_contact_fallback_min_depth = 0;
    // Add all top/bottom alignment heights as Z candidates, not only floor and
    // prior top faces.  Relevant when side-held/suspended arrangements are
    // allowed; support filtering still applies if enabled.
    bool critical_z_alignments = false;
    // Optional probe mode: generate candidates for one specific part type while
    // treating the supplied seed layout as fixed obstacles.  This is a local
    // constructive probe, not an infeasibility proof.
    optional<size_t> probe_target_type;
    bool probe_ignore_horizontal_support = false;
    bool polynomial_collision = false;
    double polynomial_tolerance = .005;
    unsigned polynomial_degree = 4;
    struct PolynomialProfileCacheEntry {
        shared_ptr<const Poly> owner;
        shared_ptr<const polynomial_fit::Profile> profile;
    };
    mutable mutex polynomial_cache_lock;
    mutable map<array<uint64_t, 4>, shared_ptr<const polynomial_fit::Profile>> polynomial_pose_profiles;
    mutable map<const Poly*, PolynomialProfileCacheEntry> polynomial_world_profiles;
    mutable atomic<uint64_t> polynomial_profile_builds{0};
    mutable atomic<uint64_t> polynomial_checks{0}, polynomial_separated{0};
    mutable atomic<uint64_t> polynomial_overlapping{0}, polynomial_unresolved{0};
    bool largest_remaining_cavity_prune = false;
    bool largest_remaining_cavity_shape_prune = false;
    bool largest_remaining_cavity_exact_prune = false;
    // Conservative lookahead: replace every prior solid by a subset made of
    // world-axis-aligned inner rectangles, and require the largest remaining
    // box type to have at least one collision-free axis-aligned placement at a
    // candidate support level. Since the covers are subsets of the real solids,
    // the tested free space is an over-approximation; failure is therefore a
    // sound impossibility proof for the current layout. Support/contact are
    // deliberately ignored, so the test only prunes states that cannot fit even
    // under relaxed support conditions.
    bool box_aabb_lookahead_prune = false;
    size_t box_aabb_lookahead_horizon = 6;
    mutable atomic<uint64_t> box_aabb_lookahead_checks{0}, box_aabb_lookahead_type_checks{0};
    mutable atomic<uint64_t> box_aabb_lookahead_deferred{0};
    mutable atomic<uint64_t> box_aabb_lookahead_fits{0}, box_aabb_lookahead_prunes{0};
    mutable atomic<uint64_t> box_aabb_lookahead_ns{0};
    // Experimental sibling-candidate reuse. A child candidate generated for a
    // parent P can be reused for a sibling parent P' when only the last tile of
    // P changed and the candidate does not interact with either pose. The old
    // candidate is always revalidated with fits() before reuse.
    bool candidate_reuse_probe = false;
    bool contact_provenance = false;
    bool clearance_prune = false;
    bool clearance_target_prune = false;
    mutable atomic<uint64_t> candidate_reuse_queries{0}, candidate_reuse_tested{0};
    mutable atomic<uint64_t> candidate_reuse_kept{0}, candidate_reuse_skips{0};
    mutable atomic<uint64_t> candidate_reuse_cached{0}, candidate_reuse_ns{0};
    mutable atomic<uint64_t> candidate_reuse_bucket_hits{0}, candidate_reuse_near_rejects{0};
    mutable atomic<uint64_t> candidate_reuse_dependency_rejects{0};
    mutable atomic<uint64_t> candidate_reuse_fit_rejects{0};
    mutable atomic<uint64_t> candidate_reuse_add_calls{0}, candidate_reuse_add_stored{0};
    mutable atomic<uint64_t> candidate_reuse_add_no_deps{0}, candidate_reuse_bucket_lookups{0};
    mutable atomic<uint64_t> floating_catalog_builds{0}, floating_catalog_reuses{0};
    mutable atomic<uint64_t> floating_catalog_ns{0};
    // All producer tasks share one bounded catalog cache.  The key is an exact
    // serialization of the immutable moving/fixed contact primitives, not a
    // transient feature ordinal from one call site.
    mutable mutex floating_catalog_cache_mutex;
    mutable map<vector<uint64_t>, shared_ptr<const contact_events::Catalog>> floating_catalog_cache;
    size_t floating_catalog_cache_capacity = 512;
    // Continuation-state telemetry.  These distinguish a genuine catalog
    // object reuse from a cursor resume and from skipping an exactly completed
    // (form, height, signature) segment.  The last must never be inferred from
    // a signature alone.
    mutable atomic<uint64_t> floating_catalog_resumes{0};
    mutable atomic<uint64_t> floating_completed_segment_skips{0};
    mutable atomic<uint64_t> floating_planar_solves{0}, floating_planar_ns{0};
    mutable atomic<uint64_t> floating_z_interval_queries{0}, floating_z_interval_cache_hits{0};
    mutable atomic<uint64_t> floating_z_interval_ns{0};
    mutable atomic<uint64_t> floating_validation_checks{0}, floating_validation_ns{0};
    struct BoxLookaheadCoverCacheEntry {
        shared_ptr<const Poly> owner;
        vector<array<double, 4>> rectangles;
    };
    mutable mutex box_lookahead_cover_cache_mutex;
    mutable unordered_map<const Poly*, BoxLookaheadCoverCacheEntry> box_lookahead_cover_cache;
    static constexpr size_t box_lookahead_cover_cache_capacity = 32768;
    vector<double> part_volumes_mm3;
    mutable atomic<uint64_t> cavity_probe_checks{0}, cavity_probe_fits{0};
    mutable atomic<uint64_t> cavity_probe_prunes{0}, cavity_probe_volume_prunes{0};
    mutable atomic<uint64_t> cavity_shape_checks{0}, cavity_shape_prunes{0}, cavity_shape_ns{0};
    mutable atomic<uint64_t> cavity_exact_checks{0}, cavity_exact_prunes{0}, cavity_exact_unresolved{0};
    mutable atomic<uint64_t> cavity_exact_angles{0}, cavity_exact_ns{0};
    mutable atomic<uint64_t> cavity_exact_projections{0}, cavity_exact_core_exclusions{0},
        cavity_exact_timeouts{0};
    mutable atomic<uint64_t> cavity_arrangements_started{0}, cavity_arrangements_completed{0},
        cavity_event_equations{0};
    // Fast exact path for box types. The search restricts boxes to 0/90-degree
    // yaw, so the generic arbitrary-yaw exact no-fit engine is unnecessarily
    // expensive. The inner-cover check below proves impossibility for the
    // relaxed free space and therefore safely prunes the real geometry.
    mutable atomic<uint64_t> cavity_box_fast_checks{0}, cavity_box_fast_prunes{0};
    mutable atomic<uint64_t> cavity_box_fast_possible{0}, cavity_box_fast_ns{0};
    bool cavity_metrics = false;
    bool cavity_line_localization = false;
    bool cavity_source_prescreen = false;
    static constexpr size_t cavity_duplicate_stats_capacity = 262144;

    struct CavityDiagnosticsData {
        uint64_t exact_calls = 0, exact_excluded = 0, exact_possible = 0, exact_unresolved = 0;
        uint64_t exact_timeouts = 0, exact_deadline_exceeded = 0, exact_incomplete_cell_limit = 0;
        array<uint64_t, 9> exact_duration_histogram{};
        uint64_t exact_query_total = 0, exact_query_unique_approx = 0;
        uint64_t exact_query_duplicates_approx = 0, duplicate_stats_observed_queries = 0;
        bool duplicate_stats_capped = false;
        uint64_t cavity_pruned_states = 0;
        array<uint64_t, 8> pruned_at_depth_histogram{};
        array<uint64_t, 8> pruned_remaining_part_count_histogram{};
        uint64_t pruned_total_remaining_quantity = 0;
        double prior_size_sum = 0;
        uint64_t support_line_samples = 0, support_lines_before = 0, support_lines_after = 0;
        uint64_t support_localization_checks = 0, support_localization_used = 0,
                 support_localization_fallback = 0;
        uint64_t source_prescreen_checks = 0, source_prescreen_used = 0, source_prescreen_fallback = 0;
        uint64_t source_solids_before = 0, source_solids_after = 0, source_solids_skipped = 0;
        uint64_t source_center_domain_available = 0;
        uint64_t source_center_domain_incomplete_cell_limit = 0;
        uint64_t source_center_domain_incomplete_budget = 0;
        uint64_t source_center_cells_total = 0;
        uint64_t source_center_cells_samples = 0;
        size_t source_center_cells_min = numeric_limits<size_t>::max();
        size_t source_center_cells_max = 0;
        long double source_center_cells_sum = 0;
        uint64_t source_prescreen_before_free_space = 0;
        uint64_t source_prescreen_fallback_disabled = 0;
        uint64_t source_prescreen_fallback_no_center_domain = 0;
        uint64_t source_prescreen_fallback_budget_expired = 0;
        uint64_t source_prescreen_fallback_radius_invalid = 0;
        uint64_t source_prescreen_fallback_no_reduction = 0;
        uint64_t source_prescreen_fallback_all_solids_skipped = 0;
        uint64_t source_prescreen_fallback_exception_or_failure = 0;
        size_t support_lines_min = numeric_limits<size_t>::max(), support_lines_max = 0;
        long double support_lines_sum = 0;
        uint64_t yaw_projection_checks = 0;
        uint64_t active_solids_samples = 0;
        size_t active_solids_min = numeric_limits<size_t>::max(), active_solids_max = 0;
        long double active_solids_sum = 0;
        array<uint64_t, 8> active_solids_histogram{};
        double support_localization_ms = 0;
        double source_prescreen_ms = 0;
        double exact_zero_angle_ms = 0, exact_free_space_ms = 0, support_line_generation_ms = 0;
        double critical_events_ms = 0, at_angle_verification_ms = 0, core_exclusion_ms = 0,
               z_projection_setup_ms = 0;
    };
    mutable mutex cavity_diag_mutex;
    mutable CavityDiagnosticsData cavity_diag;
    mutable unordered_set<uint64_t> cavity_query_keys;

    static size_t count_histogram_bucket(size_t value);
    static size_t duration_histogram_bucket(double milliseconds);
    void record_exact_query_metric(size_t type, const Layout& prior) const;
    void record_exact_outcome_metric(cavity_nofit::Result combined, const Layout& prior, double duration_ms,
                                     bool deadline_hit, const cavity_nofit::Budget& budget) const;
    bool uses_cursor() const;
    vector<size_t> lazy_type_order, part_priority;
    size_t max_anchor_faces;
    // Optional feature-driven candidate generation.  Exact collision and
    // support still use Poly only.
    bool use_contour_features = false;
    double contour_anchor_min_length_mm = 2.0;
    // A tiny arc is usually a chamfer/fillet detail.  It must not become a
    // candidate-generation circle/tangent anchor; exact raw geometry still
    // contains it for collision.
    double contour_arc_candidate_min_length_mm = 5.0;
    double contour_arc_candidate_min_radius_mm = 1.0;
    size_t contour_arc_tangent_samples = 8;
    size_t contour_circle_tangent_samples = 8;
    bool contour_circle_contacts = true;
    mutable atomic<uint64_t> contour_anchor_face_builds{0}, contour_anchor_faces_emitted{0};
    mutable atomic<uint64_t> contour_anchor_cache_hits{0};
    mutable atomic<uint64_t> contour_yaw_candidates{0};
    mutable atomic<uint64_t> contour_circle_contact_checks{0}, contour_circle_origins_emitted{0};
    mutable atomic<uint64_t> contour_circle_analytic_passes{0}, contour_circle_line_targets_total{0};
    mutable atomic<uint64_t> contour_circle_unique_line_groups_total{0};
    mutable atomic<uint64_t> contour_circle_origin_duplicates{0};
    mutable atomic<uint64_t> contour_typed_anchor_builds{0}, contour_typed_anchors_emitted{0};
    mutable atomic<uint64_t> contour_typed_matches_considered{0}, contour_typed_pairs_considered{0};
    mutable atomic<uint64_t> contour_typed_origins_emitted{0}, contour_typed_line_arc{0};
    mutable atomic<uint64_t> contour_typed_arc_line{0}, contour_typed_arc_arc{0};
    mutable atomic<uint64_t> contour_typed_circle_line{0}, contour_typed_circle_arc{0};
    mutable atomic<uint64_t> contour_typed_circle_circle{0};
    mutable atomic<uint64_t> contour_typed_pairs_spatially_rejected{0};
    mutable atomic<uint64_t> contour_typed_matches_cavity_rejected{0};
    mutable atomic<uint64_t> contour_typed_matches_attempted{0};
    mutable atomic<uint64_t> contour_placements_calls{0};
    mutable atomic<uint64_t> contour_yaw_lists_built{0};
    mutable atomic<uint64_t> contour_yaw_entries_total{0}, contour_yaw_entries_max{0};
    mutable atomic<uint64_t> contour_typed_blocks{0};
    mutable atomic<uint64_t> contour_typed_constraints_total{0}, contour_typed_constraints_max{0};
    mutable atomic<uint64_t> contour_typed_pair_checks_total{0}, contour_typed_pair_checks_max{0};
    mutable atomic<uint64_t> contour_typed_yaws_with_constraints{0};
    mutable atomic<uint64_t> contour_yaw_normal_pairs_raw{0};
    mutable atomic<uint64_t> contour_yaw_quantized_unique_total{0};
    mutable atomic<uint64_t> contour_yaw_moving_normals_total{0};
    mutable atomic<uint64_t> contour_yaw_target_normals_total{0};
    mutable atomic<uint64_t> contour_yaw_normal_count_max{0};
    mutable atomic<uint64_t> contour_typed_arc_arc_normal_rejected{0};
    mutable atomic<uint64_t> contour_typed_match_arc_line{0}, contour_typed_match_line_arc{0};
    mutable atomic<uint64_t> contour_typed_match_arc_arc{0}, contour_typed_match_circle_line{0};
    mutable atomic<uint64_t> contour_typed_match_circle_arc{0}, contour_typed_match_circle_circle{0};
    mutable atomic<uint64_t> contour_typed_blocks_skipped_no_typed{0};
    mutable atomic<uint64_t> contour_typed_contact_relations_examined{0};
    mutable atomic<uint64_t> contour_typed_origin_bounds_rejected{0};
    mutable atomic<uint64_t> contour_yaw_moving_directions_unique_total{0};
    mutable atomic<uint64_t> contour_yaw_target_directions_unique_total{0};
    mutable atomic<uint64_t> contour_target_anchors_buried_filtered{0};
    mutable atomic<uint64_t> contour_typed_targets_buried_filtered{0};
    mutable mutex contour_anchor_cache_mutex;
    mutable unordered_map<const Form*, vector<SideFace>> contour_anchor_cache;
    mutable mutex contour_contact_cache_mutex;
    mutable unordered_map<const Form*, shared_ptr<const FeatureContactSet>> contour_contact_cache;
    vector<vector<Form>> shapes;
    vector<bool> at_floor_only;
    vector<bool> general_outline;
    vector<Surface> walls;
    size_t quantity = 0;

    explicit Model(const Problem& p, bool reuse_local_cover = false, bool query_cavity_constraints = false,
                   bool prepare_contact_groups = false);

    shared_ptr<const polynomial_fit::Profile> build_polynomial_profile(const Poly& poly) const;

    // Returns a profile and the translation from the profile's local frame to
    // world coordinates. Pose-keyed moving profiles share fitting work across
    // every origin with the same form/yaw; checkpoint tiles fall back to a
    // geometry-keyed world profile.
    optional<pair<shared_ptr<const polynomial_fit::Profile>, Vec2>>
    polynomial_profile_for(const Tile& tile) const;

    optional<bool> polynomial_collision_check(const Tile& moving, const Tile& fixed) const;

    Json polynomial_collision_stats() const;

    size_t largest_remaining_type(const Layout& layout) const;

    void enable_cavity_dimension_prune();

    void enable_cavity_exact_prune();

    bool box_fast_cavity_fits(size_t type, const Layout& prior) const;

    // Exact monotone cavity-volume filter. The free space is over-approximated
    // by subtracting inner rectangle covers of the active parts, then split at
    // all obstacle and slab coordinates. This produces exact rectangular cells
    // for that conservative free-space model. Components are connected across
    // adjacent z slabs when their free cells overlap with positive area.
    // If every such cavity is smaller in volume than the remaining part, no
    // later placement can help.
    bool has_geometric_cavity_room(
        size_t type, const Layout& prior,
        chrono::steady_clock::time_point search_deadline = chrono::steady_clock::time_point::max(),
        const atomic<bool>* stop = nullptr, const atomic<bool>* checkpoint_requested = nullptr,
        cavity_nofit::Backend* backend = nullptr, WorkerProfile* profile = nullptr) const;

    Json cavity_metrics_stats() const;

    Json cavity_prune_stats() const;

    Json box_aabb_lookahead_stats() const;

    Json candidate_reuse_stats() const;

    bool cavity_allows_layout(const Layout& layout, chrono::steady_clock::time_point deadline,
                              const atomic<bool>* stop = nullptr,
                              const atomic<bool>* checkpoint_requested = nullptr,
                              WorkerProfile* profile = nullptr) const;

    vector<array<double, 4>> tile_lookahead_rectangles(const Tile& tile) const;

    struct AabbLookaheadObstacle {
        array<double, 4> rect;
        double z = 0, top = 0;
    };

    bool aabb_origin_is_free_for_box(const vector<AabbLookaheadObstacle>& obstacles, double z, double w,
                                     double d, double h) const;

    bool box_type_has_aabb_placement(size_t type, const Layout& prior) const;

    // Exact axis-aligned candidate poses for a box target.  Candidate origins
    // are generated from the boundaries of conservative inner-rectangle covers
    // of the fixed solids, then every emitted tile is checked with the exact
    // fitted outline via fits().  This is the fallback when the relaxed AABB
    // test passes but contact-derived generation finds no legal pose.
    vector<Tile> box_type_aabb_placements(size_t type, const Layout& prior, size_t limit = 64) const;

    size_t largest_remaining_box_type(const Layout& layout) const;

    size_t remaining_units_before_type(const Layout& layout, size_t target) const;

    bool box_aabb_lookahead_allows_layout(const Layout& layout) const;

    bool height_ok(double top) const;

    Key key(const Layout& boxes) const;

    static Poly rotate(const Poly& poly, double c, double s);

    vector<SideFace> anchor_faces(const Poly& poly, bool fitted = false) const;

    // Build candidate-generation side anchors from parsed line features.
    // Arc/circle features are deliberately excluded here: they are consumed by
    // the typed contact equations in feature_contact_primitives().  Expanding
    // them into tangent SideFaces is exactly the approximation this backend
    // removes.
    vector<SideFace> feature_anchor_faces(const Form& form, bool fitted = false) const;

    shared_ptr<const FeatureContactSet> feature_contact_primitives(const Form& form) const;

    vector<ContactPrimitive> local_lateral_contacts(const Form& form) const;

    const PreparedContactFaces* prepared_contact_faces(const Tile& tile) const;

    bool accepts_top_contact(const Tile& tile) const;

    vector<ContactPrimitive> target_contact_primitives(const Tile& tile) const;

    Json contact_face_roles() const;

    vector<SideFace> target_anchor_faces(const Tile& tile, bool fitted = false) const;

    const ContourFeature* whole_circle_feature(const Form& form) const;

    void merge_contour_feature_metrics(const Model& other);

    Json contour_feature_stats() const;

    static bool convex_overlap(const Poly& a, const Poly& b);

    static double shared_area(const Poly& a, const Poly& b);

    static bool touches_horizontal_plane(double z, double h, const Tile& placed);

    bool is_box_type(size_t type) const;

    double floor_support_area(const Poly& footprint) const;

    bool fits(const Tile& tile, const Layout& prior, bool require_horizontal_contact = false,
              WorkerProfile* profile = nullptr, PlacementDiagnostics* diagnostics = nullptr,
              bool allow_floating = false) const;

    static bool opposite(const SideFace& a, const SideFace& b);

    double preferred_overlap(const Surface& target) const;

    bool usable_side_contact(double fraction, const Surface& target) const;

    bool may_overlap_vertically(const Surface& target, double z, double height) const;

    bool probe_point_is_blocked(Vec2 point, size_t owner, double z, double height, const Layout& prior) const;

    bool target_point_is_exposed(Vec2 point, Vec2 outward, size_t owner, double z, double height,
                                 const Layout& prior) const;

    bool target_line_is_exposed(const Vec2& a, const Vec2& b, const Vec2& normal, size_t owner, double z,
                                double height, const Layout& prior) const;

    bool target_primitive_is_exposed(const ContactPrimitive& primitive, size_t owner, double z, double height,
                                     const Layout& prior) const;

    double side_overlap_fraction(const SideFace& moving, const Surface& target, Vec2 offset, double z,
                                 double height, bool fitted = false) const;

    using Interval = pair<double, double>;
    struct Slide {
        Vec2 offset, direction;
        Interval range;
    };

    static bool clip(Interval& domain, double base, double rate, double lower, double upper);

    bool clip_overlap(Interval& domain, const SideFace& side, const Surface& target, const Slide& slide,
                      double z, double height) const;

    optional<Slide> contact_slide(const Poly& shape, const SideFace& side, const Surface& target, double z,
                                  double height) const;

    static vector<Interval> collision_free_ranges(const Poly& shape, const Slide& slide, double z,
                                                  double height, const Layout& prior, double guard = 0.);

    vector<Interval> legal_ranges(const Poly& shape, const Slide& slide, double z, double height,
                                  const Layout& prior) const;

#include "face/face_contact_event_search.hpp"

    vector<Tile>
    placements(const Layout& prior, uint64_t& match_count,
               chrono::steady_clock::time_point deadline = chrono::steady_clock::time_point::max(),
               bool* interrupted = nullptr, const atomic<bool>* canceled = nullptr, bool exact_only = false,
               PlacementCursor* cursor = nullptr, CavityMemo* cavity_memo = nullptr,
               WorkerProfile* profile = nullptr, PlacementDiagnostics* diagnostics = nullptr,
               bool force_support_candidates = false) const;

    Json encode(const Layout& layout) const;

    Tile decode_tile(const Json& item) const;

    Layout decode(const Json& j) const;
};
