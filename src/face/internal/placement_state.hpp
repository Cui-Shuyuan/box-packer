#pragma once

// placement_state.hpp - included inside the face_tiling namespace context.
// Placement workspaces, cursors and diagnostics.
struct PlacementWorkspace {
    vector<int> remaining;
    vector<Surface> targets;
    vector<WorldTypedContact> typed_targets;
    vector<double> levels{0};
    map<pair<double, double>, cavity_filter::ActiveProjections> projection_cache;
    vector<optional<vector<cavity_filter::Window>>> solid_projections;
    optional<array<size_t, 3>> yaw_list_for;
    vector<pair<double, double>> yaws;
    optional<array<size_t, 4>> prepared_for;
    optional<PreparedYaw> prepared;
    optional<size_t> visited_type;
    set<SharedTileKey, decltype(&tile_key_less)> emitted{tile_key_less};
};
struct PlacementCursor {
    // Last processed part, form, height, yaw and pair indices.
    array<size_t, 6> after{};
    bool started = false, positioned = false, finished = false, at_type_start = false, single_type = false;
    shared_ptr<PlacementWorkspace> workspace;
    shared_ptr<contact_groups::Workspace> contact_group_workspace;
    // Whole-circle analytic equations can be revisited when a producer batch
    // yields.  Key includes z and form so a centre valid at one layer is not
    // incorrectly suppressed at another.
    // Key is the WORLD circle centre (x,y,z).  Form-local origins must not
    // be used: a reflected circle form has a different local origin but the
    // same physical centre.
    set<tuple<int64_t, int64_t, int64_t>> analytic_circle_origins;
    // Floating candidates: the same planar pose can be reached from several
    // seed heights or contact branches.  Cache its exact free-Z interval so
    // the interval arithmetic is performed once per physical planar pose.
    unordered_map<uint64_t, vector<double>> floating_height_cache;
};

// Diagnostic-only counters for candidate generation.  These never gate a
// placement, mutate a candidate, or participate in pruning.  They answer the
// practical question: when a probe returns zero, did it fail because every
// constructed pose collided, or because the generator never constructed the
// needed contact/support pose in the first place?
enum class PlacementRejectReason : size_t {
    FitCall,
    FitPass,
    FitHeight,
    FitFloorOnly,
    FitBounds,
    FitCollision,
    FitBoxHeading,
    FitNoHorizontalContact,
    FitInsufficientSupport,
    YawConsidered,
    YawKnownEmpty,
    YawTranslationNoFit,
    YawHorizontalSupportEmpty,
    YawCavityEmpty,
    YawCacheEmpty,
    YawNoFeasibleOrigin,
    AnchorMatch,
    MatchScreenReject,
    PairConsidered,
    PairParallel,
    PairScreenReject,
    PairYawFilter,
    PairFaceNormalsParallel,
    PairContactBandFail,
    PairSolveDomainEmpty,
    PairOriginSolveFail,
    PairPrimarySideOverlapFail,
    PairSecondSideOverlapFail,
    PoseAttempt,
    PoseOriginBounds,
    PoseCavityReject,
    PoseDuplicateOrigin,
    PoseDuplicateGeometry,
    PoseFitReject,
    CandidateAccepted,
    Count
};
inline constexpr size_t placement_reject_reason_count = static_cast<size_t>(PlacementRejectReason::Count);
inline const char* placement_reject_reason_name(PlacementRejectReason reason) {
    switch (reason) {
        case PlacementRejectReason::FitCall:
            return "fit_calls";
        case PlacementRejectReason::FitPass:
            return "fit_passed";
        case PlacementRejectReason::FitHeight:
            return "fit_rejected_height";
        case PlacementRejectReason::FitFloorOnly:
            return "fit_rejected_floor_only";
        case PlacementRejectReason::FitBounds:
            return "fit_rejected_bounds";
        case PlacementRejectReason::FitBoxHeading:
            return "fit_rejected_box_heading";
        case PlacementRejectReason::FitCollision:
            return "fit_rejected_collision";
        case PlacementRejectReason::FitNoHorizontalContact:
            return "fit_rejected_no_horizontal_contact";
        case PlacementRejectReason::FitInsufficientSupport:
            return "fit_rejected_insufficient_support";
        case PlacementRejectReason::YawConsidered:
            return "yaws_considered";
        case PlacementRejectReason::YawKnownEmpty:
            return "yaws_cached_empty";
        case PlacementRejectReason::YawTranslationNoFit:
            return "yaws_translation_bounds_zero";
        case PlacementRejectReason::YawHorizontalSupportEmpty:
            return "yaws_horizontal_support_windows_empty";
        case PlacementRejectReason::YawCavityEmpty:
            return "yaws_cavity_domain_empty";
        case PlacementRejectReason::YawCacheEmpty:
            return "yaws_prepared_cache_empty";
        case PlacementRejectReason::YawNoFeasibleOrigin:
            return "yaws_no_feasible_origin";
        case PlacementRejectReason::AnchorMatch:
            return "anchor_matches_built";
        case PlacementRejectReason::MatchScreenReject:
            return "anchor_matches_screen_rejected";
        case PlacementRejectReason::PairConsidered:
            return "contact_pairs_considered";
        case PlacementRejectReason::PairParallel:
            return "contact_pairs_parallel";
        case PlacementRejectReason::PairScreenReject:
            return "contact_pairs_screen_rejected";
        case PlacementRejectReason::PairYawFilter:
            return "contact_pairs_yaw_filtered";
        case PlacementRejectReason::PairFaceNormalsParallel:
            return "contact_pairs_face_normals_parallel";
        case PlacementRejectReason::PairContactBandFail:
            return "contact_pairs_contact_band_failed";
        case PlacementRejectReason::PairSolveDomainEmpty:
            return "contact_pairs_solve_domain_empty";
        case PlacementRejectReason::PairOriginSolveFail:
            return "contact_pairs_origin_solve_failed";
        case PlacementRejectReason::PairPrimarySideOverlapFail:
            return "contact_pairs_primary_overlap_failed";
        case PlacementRejectReason::PairSecondSideOverlapFail:
            return "contact_pairs_second_overlap_failed";
        case PlacementRejectReason::PoseAttempt:
            return "poses_attempted";
        case PlacementRejectReason::PoseOriginBounds:
            return "poses_origin_outside_bbox";
        case PlacementRejectReason::PoseCavityReject:
            return "poses_cavity_rejected";
        case PlacementRejectReason::PoseDuplicateOrigin:
            return "poses_duplicate_origin";
        case PlacementRejectReason::PoseDuplicateGeometry:
            return "poses_duplicate_geometry";
        case PlacementRejectReason::PoseFitReject:
            return "poses_fit_rejected";
        case PlacementRejectReason::CandidateAccepted:
            return "candidates_accepted";
        case PlacementRejectReason::Count:
            break;
    }
    return "unknown";
}
struct PlacementDiagnostics {
    array<uint64_t, placement_reject_reason_count> totals{};
    vector<array<uint64_t, placement_reject_reason_count>> forms;
    size_t current_form = 0;
    void ensure_forms(size_t count) {
        if (forms.size() < count)
            forms.resize(count, array<uint64_t, placement_reject_reason_count>{});
    }
    void set_form(size_t form) {
        ensure_forms(form + 1);
        current_form = form;
    }
    void bump(PlacementRejectReason reason) {
        const size_t index = static_cast<size_t>(reason);
        ++totals[index];
        ensure_forms(current_form + 1);
        ++forms[current_form][index];
    }
    void merge(const PlacementDiagnostics& other) {
        for (size_t i = 0; i < totals.size(); ++i)
            totals[i] += other.totals[i];
        ensure_forms(other.forms.size());
        for (size_t f = 0; f < other.forms.size(); ++f)
            for (size_t i = 0; i < totals.size(); ++i)
                forms[f][i] += other.forms[f][i];
    }
};
inline Json placement_diagnostics_json(const PlacementDiagnostics& diagnostics, bool include_forms = true) {
    Json totals(Json::Object{});
    for (size_t i = 0; i < placement_reject_reason_count; ++i)
        if (diagnostics.totals[i])
            totals[placement_reject_reason_name(static_cast<PlacementRejectReason>(i))] =
                static_cast<int64_t>(diagnostics.totals[i]);
    Json out(Json::Object{});
    out["totals"] = move(totals);
    if (!include_forms)
        return out;
    Json forms(Json::Array{});
    for (size_t f = 0; f < diagnostics.forms.size(); ++f) {
        Json reasons(Json::Object{});
        bool any = false;
        for (size_t i = 0; i < placement_reject_reason_count; ++i)
            if (diagnostics.forms[f][i]) {
                reasons[placement_reject_reason_name(static_cast<PlacementRejectReason>(i))] =
                    static_cast<int64_t>(diagnostics.forms[f][i]);
                any = true;
            }
        if (!any)
            continue;
        Json entry(Json::Object{});
        entry["form_index"] = static_cast<int64_t>(f);
        entry["reasons"] = move(reasons);
        forms.push_back(move(entry));
    }
    out["by_form"] = move(forms);
    return out;
}
inline bool tile_key_less(const SharedTileKey& a, const SharedTileKey& b) {
    return a != b && a->values < b->values;
}
