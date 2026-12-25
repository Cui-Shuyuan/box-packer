// Out-of-line implementation of the layered/contact Model.
#include "face_tiling_internal.hpp"

namespace face_tiling {

size_t Model::count_histogram_bucket(size_t value) {
    return value == 0    ? 0
           : value <= 4  ? 1
           : value <= 9  ? 2
           : value <= 19 ? 3
           : value <= 29 ? 4
           : value <= 39 ? 5
           : value <= 49 ? 6
                         : 7;
}

size_t Model::duration_histogram_bucket(double milliseconds) {
    if (milliseconds < 5)
        return 0;
    if (milliseconds < 20)
        return 1;
    if (milliseconds < 50)
        return 2;
    if (milliseconds < 100)
        return 3;
    if (milliseconds < 149)
        return 4;
    if (milliseconds < 200)
        return 5;
    if (milliseconds < 500)
        return 6;
    if (milliseconds < 1000)
        return 7;
    return 8;
}

void Model::record_exact_query_metric(size_t type, const Layout& prior) const {
    if (!cavity_metrics)
        return;
    uint64_t key = layout_key(prior, width, depth, symmetry).hash;
    key ^= static_cast<uint64_t>(type) + 0x9e3779b97f4a7c15ULL + (key << 6) + (key >> 2);
    lock_guard lock(cavity_diag_mutex);
    auto& data = cavity_diag;
    ++data.exact_query_total;
    if (cavity_query_keys.size() >= cavity_duplicate_stats_capacity) {
        data.duplicate_stats_capped = true;
        return;
    }
    ++data.duplicate_stats_observed_queries;
    if (cavity_query_keys.insert(key).second)
        ++data.exact_query_unique_approx;
    else
        ++data.exact_query_duplicates_approx;
}

void Model::record_exact_outcome_metric(cavity_nofit::Result combined, const Layout& prior,
                                        double duration_ms, bool deadline_hit,
                                        const cavity_nofit::Budget& budget) const {
    if (!cavity_metrics)
        return;
    lock_guard lock(cavity_diag_mutex);
    auto& data = cavity_diag;
    ++data.exact_calls;
    if (combined == cavity_nofit::Result::excluded)
        ++data.exact_excluded;
    else if (combined == cavity_nofit::Result::possible)
        ++data.exact_possible;
    else
        ++data.exact_unresolved;
    if (combined == cavity_nofit::Result::unresolved && deadline_hit)
        ++data.exact_timeouts;
    if (deadline_hit)
        ++data.exact_deadline_exceeded;
    if (combined == cavity_nofit::Result::unresolved && budget.exact_cell_limit_exceeded)
        ++data.exact_incomplete_cell_limit;
    ++data.exact_duration_histogram[duration_histogram_bucket(duration_ms)];

    data.support_line_samples += budget.support_line_samples;
    data.support_lines_before += budget.support_lines_before;
    data.support_lines_after += budget.support_lines_after;
    data.support_localization_checks += budget.support_localization_checks;
    data.support_localization_used += budget.line_localization_used;
    data.support_localization_fallback += budget.line_localization_fallback;
    data.source_prescreen_checks += budget.source_prescreen_calls;
    data.source_prescreen_used += budget.source_prescreen_used;
    data.source_prescreen_fallback += budget.source_prescreen_fallback;
    data.source_solids_before += budget.source_solids_before;
    data.source_solids_after += budget.source_solids_after;
    data.source_solids_skipped += budget.source_solids_skipped;
    data.source_center_domain_available += budget.source_center_domain_available;
    data.source_center_domain_incomplete_cell_limit += budget.source_center_domain_incomplete_cell_limit;
    data.source_center_domain_incomplete_budget += budget.source_center_domain_incomplete_budget;
    data.source_center_cells_total += budget.source_center_cells_total;
    data.source_center_cells_samples += budget.source_center_cells_samples;
    data.source_center_cells_min = min(data.source_center_cells_min, budget.source_center_cells_min);
    data.source_center_cells_max = max(data.source_center_cells_max, budget.source_center_cells_max);
    data.source_center_cells_sum += budget.source_center_cells_sum;
    data.source_prescreen_before_free_space += budget.source_prescreen_before_free_space;
    data.source_prescreen_fallback_disabled += budget.source_prescreen_fallback_disabled;
    data.source_prescreen_fallback_no_center_domain += budget.source_prescreen_fallback_no_center_domain;
    data.source_prescreen_fallback_budget_expired += budget.source_prescreen_fallback_budget_expired;
    data.source_prescreen_fallback_radius_invalid += budget.source_prescreen_fallback_radius_invalid;
    data.source_prescreen_fallback_no_reduction += budget.source_prescreen_fallback_no_reduction;
    data.source_prescreen_fallback_all_solids_skipped += budget.source_prescreen_fallback_all_solids_skipped;
    data.source_prescreen_fallback_exception_or_failure +=
        budget.source_prescreen_fallback_exception_or_failure;
    data.source_prescreen_ms += budget.source_prescreen_ms;
    data.support_lines_min = min(data.support_lines_min, budget.support_lines_min);
    data.support_lines_max = max(data.support_lines_max, budget.support_lines_max);
    data.support_lines_sum += budget.support_lines_sum;
    data.support_localization_ms += budget.support_localization_ms;
    data.yaw_projection_checks += budget.yaw_projection_checks;
    data.active_solids_samples += budget.active_solids_samples;
    data.active_solids_min = min(data.active_solids_min, budget.active_solids_min);
    data.active_solids_max = max(data.active_solids_max, budget.active_solids_max);
    data.active_solids_sum += budget.active_solids_sum;
    for (size_t i = 0; i < data.active_solids_histogram.size(); ++i)
        data.active_solids_histogram[i] += budget.active_solids_histogram[i];
    data.exact_zero_angle_ms += budget.exact_zero_angle_ms;
    data.exact_free_space_ms += budget.exact_free_space_ms;
    data.support_line_generation_ms += budget.support_line_generation_ms;
    data.critical_events_ms += budget.critical_events_ms;
    data.at_angle_verification_ms += budget.at_angle_verification_ms;
    data.core_exclusion_ms += budget.core_exclusion_ms;
    data.z_projection_setup_ms += budget.z_projection_setup_ms;

    if (combined == cavity_nofit::Result::excluded) {
        ++data.cavity_pruned_states;
        ++data.pruned_at_depth_histogram[count_histogram_bucket(prior.size())];
        const size_t remaining = quantity >= prior.size() ? quantity - prior.size() : 0;
        ++data.pruned_remaining_part_count_histogram[count_histogram_bucket(remaining)];
        data.pruned_total_remaining_quantity += remaining;
        data.prior_size_sum += static_cast<double>(prior.size());
    }
}

bool Model::uses_cursor() const {
    return lazy_batch || batch_by_part;
}

Model::Model(const Problem& p, bool reuse_local_cover, bool query_cavity_constraints,
             bool prepare_contact_groups)
    : input(p), width(p.boxL), depth(p.boxW),
      thickness(p.parts.empty() ? 0 : p.parts.front().versions.front().shape.height),
      ratio(p.cfg.extra.at("min_face_overlap_ratio").n(.5)),
      support_ratio(p.cfg.extra.at("min_support_overlap_ratio").n(.1)),
      contact_tol(p.cfg.extra.at("contact_tol_mm").n(0)),
      allow_endpoint_anchor(p.cfg.extra.at("allow_endpoint_anchor").b(false)),
      layered(p.cfg.extra.at("allow_layers").b(false)),
      strict_limit(p.cfg.extra.at("strict_lid_limit").b(false)),
      min_contact_faces(p.cfg.extra.at("min_contact_faces").n(3) == 2 ? 2 : 3),
      rank_wide_contacts(p.cfg.extra.at("rank_wide_side_contacts").b(min_contact_faces == 2)),
      fitted_contact_bands(p.cfg.extra.at("fitted_contact_bands").b(false)),
      fitted_contact_fallback_only(p.cfg.extra.at("fitted_contact_fallback_only").b(false)),
      fixed_support_fallback(p.cfg.extra.at("fixed_support_fallback").b(false)),
      rectangular_cavity_filter(p.cfg.extra.at("rectangular_cavity_filter").b(false)),
      local_rect_cover(reuse_local_cover), cavity_constraints(query_cavity_constraints), max_anchor_faces(0) {
    double requested = p.cfg.extra.at("min_contact_faces").n(3);
    if (requested != min_contact_faces)
        throw runtime_error("INVALID: min_contact_faces must be 2 or 3");
    if (!(contact_tol >= 0) || !isfinite(contact_tol))
        throw runtime_error("INVALID: finite nonnegative contact_tol_mm required");
    if (!(ratio > 0 && ratio <= 1))
        throw runtime_error("INVALID: min_face_overlap_ratio must be in (0,1]");
    if (!(support_ratio > 0 && support_ratio <= 1))
        throw runtime_error("INVALID: min_support_overlap_ratio must be in (0,1]");
    double face_limit = p.cfg.extra.at("max_anchor_faces_per_part").n(0);
    if (!(face_limit >= 0 && face_limit <= 100000 && floor(face_limit) == face_limit))
        throw runtime_error("INVALID: max_anchor_faces_per_part must be a nonnegative integer");
    max_anchor_faces = static_cast<size_t>(face_limit);
    // The curve/line profile is authoritative. Use its analytic primitives
    // for candidate contacts for every profile; this is not optional.
    use_contour_features = true;
    {
        const double requested_catalog_cache = p.cfg.extra.at("layout_graph_catalog_cache_capacity").n(512.0);
        if (!(requested_catalog_cache >= 0 && requested_catalog_cache <= 8192 &&
              floor(requested_catalog_cache) == requested_catalog_cache))
            throw runtime_error(
                "INVALID: layout_graph_catalog_cache_capacity must be an integer in [0,8192]");
        floating_catalog_cache_capacity = static_cast<size_t>(requested_catalog_cache);
    }
    contour_anchor_min_length_mm = p.cfg.extra.at("contour_anchor_min_length_mm").n(2.0);
    contour_arc_candidate_min_length_mm = p.cfg.extra.at("contour_arc_candidate_min_length_mm").n(5.0);
    contour_arc_candidate_min_radius_mm = p.cfg.extra.at("contour_arc_candidate_min_radius_mm").n(1.0);
    contour_arc_tangent_samples =
        static_cast<size_t>(max(1.0, floor(p.cfg.extra.at("contour_arc_tangent_samples").n(8.0))));
    contour_circle_tangent_samples =
        static_cast<size_t>(max(1.0, floor(p.cfg.extra.at("contour_circle_tangent_samples").n(8.0))));
    contour_circle_contacts = p.cfg.extra.at("contour_circle_contacts").b(true);
    if (!(contour_anchor_min_length_mm >= 0) || !isfinite(contour_anchor_min_length_mm))
        throw runtime_error("INVALID: contour_anchor_min_length_mm must be finite and nonnegative");
    if (!(contour_arc_candidate_min_length_mm >= 0) || !isfinite(contour_arc_candidate_min_length_mm))
        throw runtime_error("INVALID: contour_arc_candidate_min_length_mm must be finite and nonnegative");
    if (!(contour_arc_candidate_min_radius_mm >= 0) || !isfinite(contour_arc_candidate_min_radius_mm))
        throw runtime_error("INVALID: contour_arc_candidate_min_radius_mm must be finite and nonnegative");
    if (fitted_contact_bands && (min_contact_faces != 3 || !layered || contact_tol <= 0))
        throw runtime_error(
            "INVALID: fitted contact bands require layered three-face search and positive contact tolerance");
    if (p.parts.empty() || (!layered && (thickness > p.boxH || !height_ok(thickness))))
        throw runtime_error(
            "UNSUPPORTED: single-layer face-tiling requires the parts to fit beneath the rim");

    const double min_down_area = p.cfg.extra.at("min_down_face_area_mm2").n(0);
    const double batch = p.cfg.extra.at("lazy_candidate_batch").n(0);
    if (batch < 0 || batch > 32 || floor(batch) != batch)
        throw runtime_error("INVALID: lazy_candidate_batch must be an integer from 0 to 32");
    lazy_batch = static_cast<size_t>(batch);
    lazy_reuse_workspace = p.cfg.extra.at("lazy_reuse_workspace").b(true);
    geometric_packing = p.cfg.extra.at("geometric_packing").b(false);
    nominal_three_contacts = p.cfg.extra.at("nominal_three_contacts").b(false);
    require_horizontal_support = p.cfg.extra.at("require_horizontal_support").b(true);
    root_face_first = p.cfg.extra.at("root_face_first").b(false);
    const auto& floor_support = p.cfg.extra.at("fixed_floor_support");
    if (floor_support.is_obj()) {
        fixed_floor_z = floor_support.at("world_z_mm").n(-1.);
        const auto read_ring = [](const Json& ring) {
            vector<Vec2> points;
            for (const auto& point : ring.a()) {
                if (point.a().size() != 2 || !point.a()[0].is_num() || !point.a()[1].is_num())
                    throw runtime_error("INVALID: fixed floor support requires XY points");
                const double x = point.a()[0].n(), y = point.a()[1].n();
                if (!isfinite(x) || !isfinite(y))
                    throw runtime_error("INVALID: fixed floor support requires finite XY points");
                points.push_back({x, y});
            }
            if (points.size() < 3)
                throw runtime_error("INVALID: fixed floor support ring has fewer than three points");
            return points;
        };
        fixed_floor_support.outer = read_ring(floor_support.at("outer_mm"));
        for (const auto& hole : floor_support.at("holes_mm").a())
            fixed_floor_support.holes.push_back(read_ring(hole));
        if (!(fixed_floor_z > 0.) || !isfinite(fixed_floor_z) ||
            !(poly_area_abs(fixed_floor_support) > geometric_epsilon))
            throw runtime_error("INVALID: fixed floor support needs a positive height and area");
        // The physical support can be asymmetric even if the box is not.
        symmetry = false;
    }
    single_side_contact_fallback = p.cfg.extra.at("single_side_contact_fallback").b(false);
    single_side_contact_fallback_min_depth =
        static_cast<size_t>(max(0.0, floor(p.cfg.extra.at("single_side_contact_fallback_min_depth").n(0))));
    critical_z_alignments = p.cfg.extra.at("critical_z_alignments").b(false);
    const bool auto_polynomial_collision =
        geometric_packing && nominal_three_contacts && p.cfg.extra.at("batch_by_part").b(false);
    polynomial_collision = p.cfg.extra.at("polynomial_collision").b(auto_polynomial_collision);
    polynomial_tolerance = p.cfg.extra.at("polynomial_tolerance_mm").n(.005);
    polynomial_degree = static_cast<unsigned>(p.cfg.extra.at("polynomial_max_degree").n(4));
    if (polynomial_collision &&
        (!(polynomial_tolerance > polynomial_fit::boundary_guard) || !isfinite(polynomial_tolerance) ||
         polynomial_degree < 1 || polynomial_degree > 5))
        throw runtime_error("INVALID: polynomial collision requires tolerance > guard and degree 1..5");
    largest_remaining_cavity_prune = p.cfg.extra.at("largest_remaining_cavity_prune").b(false);
    box_aabb_lookahead_prune = p.cfg.extra.at("box_aabb_lookahead_prune").b(false);
    box_aabb_lookahead_horizon =
        static_cast<size_t>(max(0.0, floor(p.cfg.extra.at("box_aabb_lookahead_horizon").n(6.0))));
    candidate_reuse_probe = p.cfg.extra.at("candidate_reuse_probe").b(false);
    contact_provenance = p.cfg.extra.at("layout_graph_contact_provenance").b(false);
    clearance_prune = p.cfg.extra.at("layout_graph_clearance_prune").b(false);
    clearance_target_prune = p.cfg.extra.at("layout_graph_clearance_target_prune").b(clearance_prune);
    if (clearance_prune && !contact_provenance)
        throw runtime_error("INVALID: layout_graph_clearance_prune requires contact provenance");
    if (clearance_target_prune && !clearance_prune)
        throw runtime_error(
            "INVALID: layout_graph_clearance_target_prune requires layout_graph_clearance_prune");
    // Default to the first-solution-then-improve DFS policy whenever the
    // input uses the default DFS scheduler.  An explicit
    // first_solution_only=false still selects the layer-BFS mode.
    improve_after_solution =
        p.cfg.extra.at("improve_after_solution").b(p.cfg.extra.at("first_solution_only").b(true));
    batch_by_part = p.cfg.extra.at("batch_by_part").b(false);
    if (lazy_batch &&
        (min_contact_faces != 3 || allow_endpoint_anchor || !p.cfg.extra.at("first_solution_only").b(true)))
        throw runtime_error("UNSUPPORTED: lazy search requires three-face first-solution search");
    if (lazy_batch && (fitted_contact_fallback_only || fixed_support_fallback))
        throw runtime_error("INVALID: lazy search uses direct contact generation and part priority");
    if (geometric_packing && (!layered || lazy_batch || fitted_contact_fallback_only ||
                              fixed_support_fallback || min_contact_faces != 3))
        throw runtime_error("INVALID: geometric packing requires layered batch search with direct contacts");
    if (nominal_three_contacts && (!geometric_packing || allow_endpoint_anchor))
        throw runtime_error(
            "INVALID: nominal_three_contacts requires geometric packing without endpoint anchors");
    if (local_rect_cover && !(nominal_three_contacts && rectangular_cavity_filter))
        throw runtime_error("INVALID: --local-rect-cover requires nominal three-face cavity screening");
    if (cavity_constraints && !(nominal_three_contacts && rectangular_cavity_filter))
        throw runtime_error("INVALID: --cavity-constraints requires nominal three-face cavity screening");
    if (improve_after_solution && !p.cfg.extra.at("first_solution_only").b(true))
        throw runtime_error("INVALID: improvement search requires the depth-first scheduler");
    if (batch_by_part && (!geometric_packing || !p.cfg.extra.at("first_solution_only").b(true)))
        throw runtime_error("INVALID: batch_by_part requires geometric depth-first search");
    if (!(min_down_area >= 0))
        throw runtime_error("INVALID: minimum down face area must be nonnegative");
    for (const auto& part : p.parts) {
        if (part.versions.size() != 1 || part.adjustable.present)
            throw runtime_error("UNSUPPORTED: face-tiling requires one fixed shape per type");
        const auto& shape = part.versions[0].shape;
        const Poly& poly = shape.base_poly;
        // A truncated list of tied anchors need not preserve the layout's symmetry.
        if (max_anchor_faces && build_side_faces(poly).size() > max_anchor_faces)
            symmetry = false;
        if (!layered && abs(shape.height - thickness) > geometric_epsilon)
            throw runtime_error("UNSUPPORTED: single-layer face-tiling needs equal heights");
        bool complex = !poly.holes.empty();
        for (size_t i = 0; i < poly.outer.size(); ++i) {
            Vec2 a = poly.outer[i], b = poly.outer[(i + 1) % poly.outer.size()],
                 c = poly.outer[(i + 2) % poly.outer.size()];
            complex |= cross2(b - a, c - b) < -geometric_epsilon;
        }
        general_outline.push_back(complex);
        shapes.emplace_back();
        auto& options = shapes.back();
        if (layered && shape.kind == ShapeDef::Kind::Box) {
            if (part.original_part.at("down_faces").s("all") != "all")
                throw runtime_error("UNSUPPORTED: layered face-tiling requires unrestricted box down faces");
            Vec3 size = shape.base_box_size;
            array<double, 3> dims{size.x, size.y, size.z};
            sort(dims.begin(), dims.end());
            do {
                double x = dims[0], y = dims[1], h = dims[2];
                if (x <= y && x * y > min_down_area && height_ok(h))
                    options.push_back({{{{0, 0}, {x, 0}, {x, y}, {0, y}}, {}}, h});
            } while (next_permutation(dims.begin(), dims.end()));
        } else {
            bool can_flip = part.original_part.at("allow_flip").b(p.cfg.extra.at("allow_flip").b(true));
            if (!can_flip)
                symmetry = false; // A mirror can change handedness.
            const bool rotational_circle =
                use_contour_features && shape.contour_features.present &&
                shape.contour_features.outer.size() == 1 &&
                shape.contour_features.outer.front().kind == ContourFeature::Kind::Circle &&
                shape.contour_features.holes.empty() && poly.holes.empty();
            if (poly_area_abs(poly) > min_down_area && height_ok(shape.height)) {
                options.push_back({poly, shape.height});
                if (use_contour_features && shape.contour_features.present)
                    options.back().contour_features =
                        make_shared<const ContourFeatureSet>(shape.contour_features);
                if (can_flip && !rotational_circle) {
                    Poly flipped;
                    if (poly.curve)
                        flipped = make_poly_from_curve(curve_geom::mirror_x_profile(*poly.curve),
                                                       g_curve_mesh_tolerance_mm);
                    else {
                        flipped = poly;
                        auto reflect = [](auto& ring) {
                            for (auto& q : ring)
                                q.x = -q.x;
                            reverse(ring.begin(), ring.end());
                        };
                        reflect(flipped.outer);
                        for (auto& hole : flipped.holes)
                            reflect(hole);
                    }
                    Form back{move(flipped), shape.height};
                    if (use_contour_features && shape.contour_features.present)
                        back.contour_features = make_shared<const ContourFeatureSet>(
                            mirrored_contour_features(shape.contour_features));
                    // Only add a second search form when it contributes a
                    // genuinely different fitted outline or contact geometry.
                    if (prepare_contact_groups && contact_groups::same_fitted_form(options.front(), back))
                        options.front().covers_equivalent_flip = true;
                    else
                        options.push_back(move(back));
                }
            }
        }
        // Contour features are generated from the authoritative curve profile
        // at the model layer. Source inputs may omit them entirely.
        for (auto& form : options)
            if (!form.contour_features && form.poly.curve)
                form.contour_features =
                    make_shared<const ContourFeatureSet>(contour_features_from_curve(*form.poly.curve));
        if (fitted_contact_bands)
            for (auto& form : options)
                form.fitted = anchor_faces(form.poly, true);
        for (auto& form : options)
            form.support_hull = convex_hull_vertices(form.poly.outer);
        // Keep an inner rectangle cover for every form. Candidate
        // generation uses it for the conservative rail collision prefilter;
        // the cavity screen also reuses it when enabled.
        for (auto& form : options)
            form.local_cover = cavity_filter::local_rectangles(form.poly, shape.kind == ShapeDef::Kind::Box);
        at_floor_only.push_back(!layered || part.original_part.at("floor_only").b(false));
        quantity += part.quantity;
    }
    part_volumes_mm3.resize(input.parts.size());
    for (size_t type = 0; type < shapes.size(); ++type)
        if (!shapes[type].empty())
            part_volumes_mm3[type] = poly_area_abs(shapes[type].front().poly) * shapes[type].front().height;
    if (lazy_batch || geometric_packing) {
        vector<double> volume;
        for (size_t i = 0; i < p.parts.size(); ++i) {
            lazy_type_order.push_back(i);
            const auto& shape = p.parts[i].versions.front().shape;
            volume.push_back(poly_area_abs(shape.base_poly) * shape.height);
        }
        map<string, size_t> preference;
        for (const auto& id :
             p.cfg.extra.at(geometric_packing ? "priority_types" : "lazy_priority_types").a())
            preference.try_emplace(id.s(), preference.size());
        auto rank = [&](size_t i) {
            auto found = preference.find(p.parts[i].id);
            return found == preference.end() ? preference.size() : found->second;
        };
        stable_sort(lazy_type_order.begin(), lazy_type_order.end(), [&](size_t a, size_t b) {
            return tuple{rank(a), -volume[a], shapes[a].size()} <
                   tuple{rank(b), -volume[b], shapes[b].size()};
        });
        part_priority.resize(p.parts.size());
        for (size_t i = 0; i < lazy_type_order.size(); ++i)
            part_priority[lazy_type_order[i]] = i;
    }
    if (prepare_contact_groups) {
        for (auto& forms : shapes)
            for (auto& form : forms) {
                auto lateral = local_lateral_contacts(form);
                auto ids = contact_groups::feature_ids(lateral);
                form.contact_faces.emplace(PreparedContactFaces{move(lateral), move(ids), layered});
            }
    }
    // The allowed lid allowance is part of the usable side-wall height:
    // a part may protrude above the inner rim while still receiving lateral
    // support from the box wall up to the absolute height limit.
    walls = {{{{1, 0}, {0, 0}, {0, depth}, 0}, 0, p.zmax, true},
             {{{-1, 0}, {width, depth}, {width, 0}, -width}, 0, p.zmax, true},
             {{{0, 1}, {width, 0}, {0, 0}, 0}, 0, p.zmax, true},
             {{{0, -1}, {0, depth}, {width, depth}, -depth}, 0, p.zmax, true}};
}

shared_ptr<const polynomial_fit::Profile> Model::build_polynomial_profile(const Poly& poly) const {
    auto profile = make_shared<polynomial_fit::Profile>(
        polynomial_fit::build(poly, polynomial_tolerance, polynomial_degree));
    polynomial_fit::prepare_derivative_bounds(*profile);
    polynomial_profile_builds.fetch_add(1, memory_order_relaxed);
    return profile;
}

optional<pair<shared_ptr<const polynomial_fit::Profile>, Vec2>>
Model::polynomial_profile_for(const Tile& tile) const {
    if (tile.has_profile_pose && tile.type < shapes.size() &&
        tile.profile_form_index < shapes[tile.type].size()) {
        const array<uint64_t, 4> key{static_cast<uint64_t>(tile.type),
                                     static_cast<uint64_t>(tile.profile_form_index),
                                     bit_cast<uint64_t>(tile.profile_c), bit_cast<uint64_t>(tile.profile_s)};
        {
            lock_guard lock(polynomial_cache_lock);
            if (auto found = polynomial_pose_profiles.find(key); found != polynomial_pose_profiles.end())
                return pair{found->second, tile.profile_origin};
        }
        const Poly rotated =
            rotate(shapes[tile.type][tile.profile_form_index].poly, tile.profile_c, tile.profile_s);
        auto profile = build_polynomial_profile(rotated);
        {
            lock_guard lock(polynomial_cache_lock);
            if (polynomial_pose_profiles.size() >= 2048)
                polynomial_pose_profiles.erase(polynomial_pose_profiles.begin());
            auto [found, fresh] = polynomial_pose_profiles.emplace(key, profile);
            if (!fresh)
                profile = found->second;
        }
        return pair{move(profile), tile.profile_origin};
    }

    {
        lock_guard lock(polynomial_cache_lock);
        if (auto found = polynomial_world_profiles.find(tile.geometry.get());
            found != polynomial_world_profiles.end())
            return pair{found->second.profile, Vec2{0, 0}};
    }
    auto profile = build_polynomial_profile(tile.poly());
    {
        lock_guard lock(polynomial_cache_lock);
        if (polynomial_world_profiles.size() >= 2048)
            polynomial_world_profiles.erase(polynomial_world_profiles.begin());
        auto [found, fresh] = polynomial_world_profiles.emplace(
            tile.geometry.get(), PolynomialProfileCacheEntry{tile.geometry, profile});
        if (!fresh)
            profile = found->second.profile;
    }
    return pair{move(profile), Vec2{0, 0}};
}

optional<bool> Model::polynomial_collision_check(const Tile& moving, const Tile& fixed) const {
    try {
        auto a = polynomial_profile_for(moving);
        auto b = polynomial_profile_for(fixed);
        if (a && b) {
            const auto verdict = polynomial_fit::overlap(*a->first, *b->first, a->second - b->second);
            polynomial_checks.fetch_add(1, memory_order_relaxed);
            if (verdict == polynomial_fit::pair_overlapping) {
                polynomial_overlapping.fetch_add(1, memory_order_relaxed);
                return true;
            }
            if (verdict == polynomial_fit::pair_separated) {
                polynomial_separated.fetch_add(1, memory_order_relaxed);
                return false;
            }
            polynomial_unresolved.fetch_add(1, memory_order_relaxed);
        }
    } catch (...) {
        // A fit that cannot satisfy the configured tolerance is not a
        // correctness problem: exact geometry remains authoritative.
    }
    return nullopt;
}

Json Model::polynomial_collision_stats() const {
    return Json::Object{
        {"enabled", polynomial_collision},
        {"tolerance_mm", polynomial_tolerance},
        {"maximum_degree", static_cast<int64_t>(polynomial_degree)},
        {"profile_builds", static_cast<int64_t>(polynomial_profile_builds.load(memory_order_relaxed))},
        {"checks", static_cast<int64_t>(polynomial_checks.load(memory_order_relaxed))},
        {"separated", static_cast<int64_t>(polynomial_separated.load(memory_order_relaxed))},
        {"overlapping", static_cast<int64_t>(polynomial_overlapping.load(memory_order_relaxed))},
        {"unresolved", static_cast<int64_t>(polynomial_unresolved.load(memory_order_relaxed))}};
}

size_t Model::largest_remaining_type(const Layout& layout) const {
    vector<int> remaining(input.parts.size());
    for (size_t type = 0; type < remaining.size(); ++type)
        remaining[type] = input.parts[type].quantity;
    for (const auto& tile : layout)
        if (tile.type < remaining.size())
            --remaining[tile.type];
    size_t best = input.parts.size();
    double best_volume = -1;
    for (size_t type = 0; type < remaining.size(); ++type) {
        if (remaining[type] <= 0)
            continue;
        const double volume = type < part_volumes_mm3.size() ? part_volumes_mm3[type] : 0;
        if (volume > best_volume) {
            best_volume = volume;
            best = type;
        }
    }
    return best;
}

void Model::enable_cavity_dimension_prune() {
    largest_remaining_cavity_prune = true;
    largest_remaining_cavity_shape_prune = true;
    for (auto& forms : shapes)
        for (auto& form : forms)
            form.cavity_dimensions = cavity_shape::dimensions(form.poly);
}

void Model::enable_cavity_exact_prune() {
    enable_cavity_dimension_prune();
    largest_remaining_cavity_exact_prune = true;
    for (auto& forms : shapes)
        for (auto& form : forms) {
            form.nofit_pieces = cavity_nofit::decompose(form.poly);
            if (form.nofit_pieces)
                form.nofit_inner_radius = cavity_nofit::inscribed_radius(*form.nofit_pieces);
        }
}

bool Model::box_fast_cavity_fits(size_t type, const Layout& prior) const {
    const auto start = chrono::steady_clock::now();
    cavity_box_fast_checks.fetch_add(1, memory_order_relaxed);
    const bool fits = box_type_has_aabb_placement(type, prior);
    if (fits)
        cavity_box_fast_possible.fetch_add(1, memory_order_relaxed);
    else
        cavity_box_fast_prunes.fetch_add(1, memory_order_relaxed);
    const auto elapsed =
        chrono::duration_cast<chrono::nanoseconds>(chrono::steady_clock::now() - start).count();
    cavity_box_fast_ns.fetch_add(static_cast<uint64_t>(max<int64_t>(0, elapsed)), memory_order_relaxed);
    return fits;
}

bool Model::has_geometric_cavity_room(size_t type, const Layout& prior,
                                      chrono::steady_clock::time_point search_deadline,
                                      const atomic<bool>* stop, const atomic<bool>* checkpoint_requested,
                                      cavity_nofit::Backend* backend, WorkerProfile* profile) const {
    if (type >= shapes.size() || shapes[type].empty())
        return true;
    cavity_probe_checks.fetch_add(1, memory_order_relaxed);
    double part_volume = numeric_limits<double>::infinity();
    for (const auto& form : shapes[type]) {
        if (form.height > input.zmax + geometric_epsilon)
            continue;
        part_volume = min(part_volume, poly_area_abs(form.poly) * form.height);
    }
    if (!isfinite(part_volume) || part_volume <= 0)
        return true;

    struct Component {
        vector<cavity_filter::Window> cells;
        cavity_filter::Window bbox{};
        long double area = 0;
    };
    auto overlap = [](cavity_filter::Window a, cavity_filter::Window b) {
        return min(a.hi.x, b.hi.x) > max(a.lo.x, b.lo.x) && min(a.hi.y, b.hi.y) > max(a.lo.y, b.lo.y);
    };
    auto bbox_of = [](const vector<cavity_filter::Window>& cells) {
        cavity_filter::Window box = cells.front();
        for (const auto& cell : cells) {
            box.lo = {min(box.lo.x, cell.lo.x), min(box.lo.y, cell.lo.y)};
            box.hi = {max(box.hi.x, cell.hi.x), max(box.hi.y, cell.hi.y)};
        }
        return box;
    };

    vector<double> events{0., input.zmax};
    for (const auto& tile : prior) {
        events.push_back(clamp(tile.z, 0., input.zmax));
        events.push_back(clamp(tile.top(), 0., input.zmax));
    }
    sort(events.begin(), events.end());
    events.erase(unique(events.begin(), events.end()), events.end());

    vector<vector<cavity_filter::Window>> covers;
    covers.reserve(prior.size());
    for (const auto& tile : prior) {
        auto& cover = covers.emplace_back(cavity_filter::inner_rectangles(tile.poly(), {tile.lo, tile.hi}));
        for (auto& rect : cover)
            rect = rect.intersect({{0., 0.}, {width, depth}});
        erase_if(cover, [](auto rect) { return rect.hi.x <= rect.lo.x || rect.hi.y <= rect.lo.y; });
    }

    struct Slice {
        cavity_filter::Window bounds;
        long double area;
        double bottom, top;
    };
    vector<Slice> slices;
    vector<long double> volumes;
    vector<int> parent, rank;
    auto add_node = [&](const Component& comp, double bottom, double top) {
        const int id = static_cast<int>(volumes.size());
        volumes.push_back(comp.area * (top - bottom));
        if (largest_remaining_cavity_shape_prune)
            slices.push_back({comp.bbox, comp.area, bottom, top});
        parent.push_back(id);
        rank.push_back(0);
        return id;
    };
    function<int(int)> find = [&](int x) {
        return parent[x] == x ? x : parent[x] = find(parent[x]);
    };
    auto unite = [&](int a, int b) {
        a = find(a);
        b = find(b);
        if (a == b)
            return;
        if (rank[a] < rank[b])
            swap(a, b);
        parent[b] = a;
        volumes[a] += volumes[b];
        if (rank[a] == rank[b])
            ++rank[a];
    };

    vector<Component> previous;
    vector<int> previous_nodes;
    for (size_t slab = 1; slab < events.size(); ++slab) {
        const double lo = events[slab - 1], hi = events[slab];
        vector<cavity_filter::Window> blockers;
        for (size_t i = 0; i < prior.size(); ++i)
            if (min(hi, prior[i].top()) > max(lo, prior[i].z))
                blockers.insert(blockers.end(), covers[i].begin(), covers[i].end());
        vector<double> xs{0., width}, ys{0., depth};
        for (const auto& blocker : blockers) {
            xs.push_back(blocker.lo.x);
            xs.push_back(blocker.hi.x);
            ys.push_back(blocker.lo.y);
            ys.push_back(blocker.hi.y);
        }
        sort(xs.begin(), xs.end());
        sort(ys.begin(), ys.end());
        xs.erase(unique(xs.begin(), xs.end()), xs.end());
        ys.erase(unique(ys.begin(), ys.end()), ys.end());
        const int nx = static_cast<int>(xs.size()) - 1, ny = static_cast<int>(ys.size()) - 1;
        if (nx <= 0 || ny <= 0)
            continue;
        vector<char> blocked(static_cast<size_t>(nx * ny), 0);
        for (const auto& blocker : blockers) {
            const int ix0 = static_cast<int>(lower_bound(xs.begin(), xs.end(), blocker.lo.x) - xs.begin());
            const int ix1 = static_cast<int>(lower_bound(xs.begin(), xs.end(), blocker.hi.x) - xs.begin());
            const int iy0 = static_cast<int>(lower_bound(ys.begin(), ys.end(), blocker.lo.y) - ys.begin());
            const int iy1 = static_cast<int>(lower_bound(ys.begin(), ys.end(), blocker.hi.y) - ys.begin());
            for (int iy = iy0; iy < iy1; ++iy)
                for (int ix = ix0; ix < ix1; ++ix)
                    if (ix >= 0 && ix < nx && iy >= 0 && iy < ny)
                        blocked[static_cast<size_t>(iy * nx + ix)] = 1;
        }
        vector<int> component(static_cast<size_t>(nx * ny), -1);
        vector<Component> current;
        vector<pair<int, int>> queue;
        const int dx[4] = {1, -1, 0, 0}, dy[4] = {0, 0, 1, -1};
        for (int iy = 0; iy < ny; ++iy)
            for (int ix = 0; ix < nx; ++ix) {
                const int start = iy * nx + ix;
                if (blocked[start] || component[start] >= 0)
                    continue;
                const int id = static_cast<int>(current.size());
                current.push_back({});
                queue.clear();
                queue.emplace_back(ix, iy);
                component[start] = id;
                for (size_t head = 0; head < queue.size(); ++head) {
                    const auto [x, y] = queue[head];
                    const cavity_filter::Window cell{{xs[x], ys[y]}, {xs[x + 1], ys[y + 1]}};
                    current.back().cells.push_back(cell);
                    current.back().area +=
                        static_cast<long double>(cell.hi.x - cell.lo.x) * (cell.hi.y - cell.lo.y);
                    for (int k = 0; k < 4; ++k) {
                        const int nxcell = x + dx[k], nycell = y + dy[k];
                        if (nxcell < 0 || nxcell >= nx || nycell < 0 || nycell >= ny)
                            continue;
                        const int next = nycell * nx + nxcell;
                        if (blocked[next] || component[next] >= 0)
                            continue;
                        component[next] = id;
                        queue.emplace_back(nxcell, nycell);
                    }
                }
                current.back().bbox = bbox_of(current.back().cells);
            }
        vector<int> nodes;
        for (const auto& comp : current)
            nodes.push_back(add_node(comp, lo, hi));
        for (size_t i = 0; i < previous.size(); ++i)
            for (size_t j = 0; j < current.size(); ++j) {
                if (!overlap(previous[i].bbox, current[j].bbox))
                    continue;
                bool touching = false;
                for (const auto& a : previous[i].cells) {
                    for (const auto& b : current[j].cells)
                        if (overlap(a, b)) {
                            touching = true;
                            break;
                        }
                    if (touching)
                        break;
                }
                if (touching)
                    unite(previous_nodes[i], nodes[j]);
            }
        previous = move(current);
        previous_nodes = move(nodes);
    }

    long double largest = 0;
    for (size_t i = 0; i < volumes.size(); ++i)
        if (parent[i] == static_cast<int>(i))
            largest = max(largest, volumes[i]);
    // The component volume is an upper bound under the inner-cover free
    // space model. If even that is smaller than the part, no placement can
    // exist in any cavity of this state.
    const double volume_guard = max(geometric_epsilon, 1e-12 * width * depth * input.zmax);
    if (largest + volume_guard < part_volume) {
        cavity_probe_volume_prunes.fetch_add(1, memory_order_relaxed);
        cavity_probe_prunes.fetch_add(1, memory_order_relaxed);
        return false;
    }
    if (largest_remaining_cavity_shape_prune) {
        const auto start = chrono::steady_clock::now();
        cavity_shape_checks.fetch_add(1, memory_order_relaxed);
        for (size_t i = 0; i < slices.size(); ++i)
            find(static_cast<int>(i));
        const bool fits = any_of(shapes[type].begin(), shapes[type].end(), [&](const Form& form) {
            constexpr double guard = cavity_filter::margin;
            const double volume = form.cavity_dimensions.area * form.height;
            struct HeightSpan {
                double bottom = 0, top = -numeric_limits<double>::infinity();
            };
            vector<HeightSpan> spans(slices.size());
            // A prismatic footprint has to fit within a cross section
            // at every height it occupies. Keep consecutive qualifying
            // slabs in the same cavity, ignoring XY shifts between them.
            for (size_t i = 0; i < slices.size(); ++i) {
                const auto& slice = slices[i];
                const int root = parent[i];
                if (volumes[root] + volume_guard < volume)
                    continue;
                if (slice.top - slice.bottom > 2 * guard &&
                    !cavity_shape::can_fit_section(form.cavity_dimensions, slice.bounds, slice.area))
                    continue;
                auto& span = spans[root];
                if (slice.bottom > span.top + guard)
                    span.bottom = slice.bottom;
                span.top = max(span.top, slice.top);
                if ((!at_floor_only[type] || span.bottom <= guard) &&
                    span.top - span.bottom + 2 * guard >= form.height)
                    return true;
            }
            return false;
        });
        cavity_shape_ns.fetch_add(
            chrono::duration_cast<chrono::nanoseconds>(chrono::steady_clock::now() - start).count(),
            memory_order_relaxed);
        if (!fits) {
            cavity_shape_prunes.fetch_add(1, memory_order_relaxed);
            cavity_probe_prunes.fetch_add(1, memory_order_relaxed);
            return false;
        }
    }
    if (largest_remaining_cavity_exact_prune && is_box_type(type)) {
        const bool fits = box_fast_cavity_fits(type, prior);
        if (fits) {
            cavity_probe_fits.fetch_add(1, memory_order_relaxed);
            return true;
        }
        cavity_probe_prunes.fetch_add(1, memory_order_relaxed);
        return false;
    }
    if (largest_remaining_cavity_exact_prune) {
        ProfileScope exact_prune_profile(profile, ProfilePhase::cavity_exact_proof);
        using cavity_nofit::Result;
        const auto start = chrono::steady_clock::now();
        vector<cavity_nofit::Obstacle> obstacles;
        obstacles.reserve(prior.size());
        for (const auto& tile : prior)
            obstacles.push_back({&tile.poly(), tile.z, tile.top()});
        auto run_exact_proof = [&](cavity_nofit::Budget& proof_budget) {
            Result combined = Result::excluded;
            for (const auto& form : shapes[type]) {
                const auto result =
                    form.nofit_pieces
                        ? cavity_nofit::check(form.poly, *form.nofit_pieces, form.height,
                                              {{0, 0}, {width, depth}}, input.zmax, obstacles,
                                              at_floor_only[type], proof_budget, form.nofit_inner_radius)
                        : Result::unresolved;
                if (result == Result::possible) {
                    combined = result;
                    break;
                }
                if (result == Result::unresolved)
                    combined = result;
                if (proof_budget.expired()) {
                    combined = Result::unresolved;
                    break;
                }
            }
            return combined;
        };

        cavity_exact_checks.fetch_add(1, memory_order_relaxed);
        record_exact_query_metric(type, prior);
        cavity_nofit::Budget budget{search_deadline};
        budget.stop = stop;
        budget.checkpoint_requested = checkpoint_requested;
        budget.backend = backend;
        budget.metrics_enabled = cavity_metrics;
        budget.line_localization_enabled = cavity_line_localization;
        budget.line_localization_cache_enabled = true;
        budget.source_prescreen_enabled = cavity_source_prescreen;
        budget.exact_cell_limit_exceeded = false;
        const Result combined = run_exact_proof(budget);
        cavity_exact_angles.fetch_add(budget.critical_angles, memory_order_relaxed);
        cavity_exact_projections.fetch_add(budget.projections, memory_order_relaxed);
        cavity_exact_core_exclusions.fetch_add(budget.core_exclusions, memory_order_relaxed);
        cavity_arrangements_started.fetch_add(budget.arrangements_started, memory_order_relaxed);
        cavity_arrangements_completed.fetch_add(budget.arrangements_completed, memory_order_relaxed);
        cavity_event_equations.fetch_add(budget.event_equations, memory_order_relaxed);
        const auto finish = chrono::steady_clock::now();
        const double duration_ms = chrono::duration<double, milli>(finish - start).count();
        cavity_exact_ns.fetch_add(chrono::duration_cast<chrono::nanoseconds>(finish - start).count(),
                                  memory_order_relaxed);
        const bool deadline_hit = finish >= search_deadline;
        record_exact_outcome_metric(combined, prior, duration_ms, deadline_hit, budget);
        if (combined == Result::unresolved) {
            cavity_exact_unresolved.fetch_add(1, memory_order_relaxed);
            if (deadline_hit)
                cavity_exact_timeouts.fetch_add(1, memory_order_relaxed);
        }
        if (combined == Result::excluded) {
            cavity_exact_prunes.fetch_add(1, memory_order_relaxed);
            cavity_probe_prunes.fetch_add(1, memory_order_relaxed);
            return false;
        }
    }
    cavity_probe_fits.fetch_add(1, memory_order_relaxed);
    return true;
}

Json Model::cavity_metrics_stats() const {
    CavityDiagnosticsData data;
    {
        lock_guard lock(cavity_diag_mutex);
        data = cavity_diag;
    }
    static constexpr array<const char*, 9> duration_labels{"lt_5_ms",       "5_to_20_ms",     "20_to_50_ms",
                                                           "50_to_100_ms",  "100_to_149_ms",  "149_to_200_ms",
                                                           "200_to_500_ms", "500_to_1000_ms", "ge_1000_ms"};
    static constexpr array<const char*, 8> count_labels{"0",        "1_to_4",   "5_to_9",   "10_to_19",
                                                        "20_to_29", "30_to_39", "40_to_49", "50_plus"};
    Json duration(Json::Object{});
    for (size_t i = 0; i < duration_labels.size(); ++i)
        duration[duration_labels[i]] = static_cast<int64_t>(data.exact_duration_histogram[i]);
    Json depth_hist(Json::Object{});
    Json remaining_hist(Json::Object{});
    Json active_hist(Json::Object{});
    for (size_t i = 0; i < count_labels.size(); ++i) {
        depth_hist[count_labels[i]] = static_cast<int64_t>(data.pruned_at_depth_histogram[i]);
        remaining_hist[count_labels[i]] = static_cast<int64_t>(data.pruned_remaining_part_count_histogram[i]);
        active_hist[count_labels[i]] = static_cast<int64_t>(data.active_solids_histogram[i]);
    }
    const double support_mean = data.support_line_samples
                                    ? static_cast<double>(data.support_lines_sum / data.support_line_samples)
                                    : 0.;
    const double active_mean = data.active_solids_samples
                                   ? static_cast<double>(data.active_solids_sum / data.active_solids_samples)
                                   : 0.;
    const double duplicate_rate = data.duplicate_stats_observed_queries
                                      ? static_cast<double>(data.exact_query_duplicates_approx) /
                                            static_cast<double>(data.duplicate_stats_observed_queries)
                                      : 0.;
    const double average_prior_size =
        data.cavity_pruned_states ? data.prior_size_sum / static_cast<double>(data.cavity_pruned_states) : 0.;
    Json outcomes(Json::Object{
        {"exact_check_calls", static_cast<int64_t>(data.exact_calls)},
        {"exact_check_excluded", static_cast<int64_t>(data.exact_excluded)},
        {"exact_check_possible", static_cast<int64_t>(data.exact_possible)},
        {"exact_check_unresolved", static_cast<int64_t>(data.exact_unresolved)},
        {"exact_check_timeouts", static_cast<int64_t>(data.exact_timeouts)},
        {"exact_check_deadline_exceeded", static_cast<int64_t>(data.exact_deadline_exceeded)},
        {"exact_check_incomplete_due_to_cell_limit", static_cast<int64_t>(data.exact_incomplete_cell_limit)},
        {"exact_check_worker_seconds", cavity_exact_ns.load(memory_order_relaxed) * 1e-9}});
    Json duplicates(Json::Object{
        {"exact_query_total", static_cast<int64_t>(data.exact_query_total)},
        {"exact_query_unique_approx", static_cast<int64_t>(data.exact_query_unique_approx)},
        {"exact_query_duplicates_approx", static_cast<int64_t>(data.exact_query_duplicates_approx)},
        {"exact_duplicate_rate", duplicate_rate},
        {"duplicate_stats_policy", "hash_approx_capped"},
        {"duplicate_stats_capacity", static_cast<int64_t>(cavity_duplicate_stats_capacity)},
        {"duplicate_stats_observed_queries", static_cast<int64_t>(data.duplicate_stats_observed_queries)},
        {"duplicate_stats_capped", data.duplicate_stats_capped},
        {"participates_in_correctness", false},
        {"approximation_note", "Canonical layout hash plus part type; hash collisions are possible. "
                               "Unique accounting stops at the fixed capacity and is diagnostic only."}});
    Json subtree(Json::Object{
        {"cavity_pruned_states", static_cast<int64_t>(data.cavity_pruned_states)},
        {"pruned_at_depth_histogram", move(depth_hist)},
        {"pruned_remaining_part_count_histogram", move(remaining_hist)},
        {"pruned_total_remaining_quantity", static_cast<int64_t>(data.pruned_total_remaining_quantity)},
        {"average_prior_size_at_prune", average_prior_size},
        {"proxy_semantics", "State-level proxy only: counts rejected parent states and their remaining "
                            "inventory. It is not the number of descendant search-tree nodes removed."}});
    Json support(Json::Object{
        {"support_lines_before_localization", static_cast<int64_t>(data.support_lines_before)},
        {"support_lines_after_localization", static_cast<int64_t>(data.support_lines_after)},
        {"support_localization_checks", static_cast<int64_t>(data.support_localization_checks)},
        {"support_localization_used", static_cast<int64_t>(data.support_localization_used)},
        {"support_localization_fallback", static_cast<int64_t>(data.support_localization_fallback)},
        {"support_lines_min", static_cast<int64_t>(data.support_line_samples ? data.support_lines_min : 0)},
        {"support_lines_mean", support_mean},
        {"support_lines_max", static_cast<int64_t>(data.support_lines_max)},
        {"active_solids_count_histogram", move(active_hist)},
        {"active_solids_count_min",
         static_cast<int64_t>(data.active_solids_samples ? data.active_solids_min : 0)},
        {"active_solids_count_mean", active_mean},
        {"active_solids_count_max", static_cast<int64_t>(data.active_solids_max)},
        {"yaw_projection_checks", static_cast<int64_t>(data.yaw_projection_checks)},
        {"support_localization_ms", data.support_localization_ms}});
    Json phases(Json::Object{{"exact_zero_angle_ms", data.exact_zero_angle_ms},
                             {"exact_free_space_ms", data.exact_free_space_ms},
                             {"support_line_generation_ms", data.support_line_generation_ms},
                             {"source_prescreen_ms", data.source_prescreen_ms},
                             {"critical_events_ms", data.critical_events_ms},
                             {"at_angle_verification_ms", data.at_angle_verification_ms},
                             {"core_exclusion_ms", data.core_exclusion_ms},
                             {"z_projection_setup_ms", data.z_projection_setup_ms}});
    const double skipped_ratio =
        data.source_solids_before
            ? static_cast<double>(data.source_solids_skipped) / static_cast<double>(data.source_solids_before)
            : 0.;
    const double center_cells_mean =
        data.source_center_cells_samples
            ? static_cast<double>(data.source_center_cells_sum /
                                  static_cast<long double>(data.source_center_cells_samples))
            : 0.;
    Json fallback_reasons(Json::Object{
        {"disabled", static_cast<int64_t>(data.source_prescreen_fallback_disabled)},
        {"no_center_domain", static_cast<int64_t>(data.source_prescreen_fallback_no_center_domain)},
        {"budget_expired", static_cast<int64_t>(data.source_prescreen_fallback_budget_expired)},
        {"radius_invalid", static_cast<int64_t>(data.source_prescreen_fallback_radius_invalid)},
        {"no_reduction", static_cast<int64_t>(data.source_prescreen_fallback_no_reduction)},
        {"all_solids_skipped", static_cast<int64_t>(data.source_prescreen_fallback_all_solids_skipped)},
        {"exception_or_failure", static_cast<int64_t>(data.source_prescreen_fallback_exception_or_failure)}});
    Json source_prescreen(Json::Object{
        {"enabled", cavity_source_prescreen},
        {"checks", static_cast<int64_t>(data.source_prescreen_checks)},
        {"used", static_cast<int64_t>(data.source_prescreen_used)},
        {"fallback", static_cast<int64_t>(data.source_prescreen_fallback)},
        {"center_domain_available", static_cast<int64_t>(data.source_center_domain_available)},
        {"center_domain_incomplete_cell_limit",
         static_cast<int64_t>(data.source_center_domain_incomplete_cell_limit)},
        {"center_domain_incomplete_budget",
         static_cast<int64_t>(data.source_center_domain_incomplete_budget)},
        {"center_cells_total", static_cast<int64_t>(data.source_center_cells_total)},
        {"center_cells_min",
         static_cast<int64_t>(data.source_center_cells_samples ? data.source_center_cells_min : 0)},
        {"center_cells_mean", center_cells_mean},
        {"center_cells_max", static_cast<int64_t>(data.source_center_cells_max)},
        {"solids_before", static_cast<int64_t>(data.source_solids_before)},
        {"solids_after", static_cast<int64_t>(data.source_solids_after)},
        {"solids_skipped", static_cast<int64_t>(data.source_solids_skipped)},
        {"support_line_generation_ms", data.support_line_generation_ms},
        {"source_prescreen_ms", data.source_prescreen_ms},
        {"prescreen_before_free_space", static_cast<int64_t>(data.source_prescreen_before_free_space)},
        {"skipped_ratio", skipped_ratio},
        {"fallback_reasons", move(fallback_reasons)}});
    return Json::Object{{"enabled", cavity_metrics},
                        {"exact_outcomes", move(outcomes)},
                        {"exact_duration_ms_histogram", move(duration)},
                        {"duplicate_queries", move(duplicates)},
                        {"subtree_proxy", move(subtree)},
                        {"support_lines", move(support)},
                        {"source_prescreen", move(source_prescreen)},
                        {"phase_timing_ms", move(phases)}};
}

Json Model::cavity_prune_stats() const {
    return Json::Object{
        {"enabled", largest_remaining_cavity_prune},
        {"shape_enabled", largest_remaining_cavity_shape_prune},
        {"shape_method", largest_remaining_cavity_shape_prune ? "section_dimensions" : "disabled"},
        {"exact_enabled", largest_remaining_cavity_exact_prune},
        {"checks", static_cast<int64_t>(cavity_probe_checks.load(memory_order_relaxed))},
        {"fits", static_cast<int64_t>(cavity_probe_fits.load(memory_order_relaxed))},
        {"prunes", static_cast<int64_t>(cavity_probe_prunes.load(memory_order_relaxed))},
        {"cavity_volume_prunes", static_cast<int64_t>(cavity_probe_volume_prunes.load(memory_order_relaxed))},
        {"cavity_shape_checks", static_cast<int64_t>(cavity_shape_checks.load(memory_order_relaxed))},
        {"cavity_shape_prunes", static_cast<int64_t>(cavity_shape_prunes.load(memory_order_relaxed))},
        {"cavity_shape_worker_seconds", cavity_shape_ns.load(memory_order_relaxed) * 1e-9},
        {"cavity_exact_checks", static_cast<int64_t>(cavity_exact_checks.load(memory_order_relaxed))},
        {"cavity_exact_prunes", static_cast<int64_t>(cavity_exact_prunes.load(memory_order_relaxed))},
        {"cavity_exact_unresolved", static_cast<int64_t>(cavity_exact_unresolved.load(memory_order_relaxed))},
        {"box_fast_checks", static_cast<int64_t>(cavity_box_fast_checks.load(memory_order_relaxed))},
        {"box_fast_prunes", static_cast<int64_t>(cavity_box_fast_prunes.load(memory_order_relaxed))},
        {"box_fast_possible", static_cast<int64_t>(cavity_box_fast_possible.load(memory_order_relaxed))},
        {"box_fast_worker_seconds", cavity_box_fast_ns.load(memory_order_relaxed) * 1e-9},
        {"cavity_exact_critical_angles",
         static_cast<int64_t>(cavity_exact_angles.load(memory_order_relaxed))},
        {"cavity_exact_projections",
         static_cast<int64_t>(cavity_exact_projections.load(memory_order_relaxed))},
        {"cavity_exact_core_exclusions",
         static_cast<int64_t>(cavity_exact_core_exclusions.load(memory_order_relaxed))},
        {"cavity_exact_arrangements_started",
         static_cast<int64_t>(cavity_arrangements_started.load(memory_order_relaxed))},
        {"cavity_exact_arrangements_completed",
         static_cast<int64_t>(cavity_arrangements_completed.load(memory_order_relaxed))},
        {"cavity_exact_event_equations",
         static_cast<int64_t>(cavity_event_equations.load(memory_order_relaxed))},
        {"cavity_exact_timeouts", static_cast<int64_t>(cavity_exact_timeouts.load(memory_order_relaxed))},
        {"cavity_exact_worker_seconds", cavity_exact_ns.load(memory_order_relaxed) * 1e-9},
        {"cavity_metrics", cavity_metrics_stats()}};
}

Json Model::box_aabb_lookahead_stats() const {
    const uint64_t checks = box_aabb_lookahead_checks.load(memory_order_relaxed);
    const uint64_t prunes = box_aabb_lookahead_prunes.load(memory_order_relaxed);
    return Json::Object{
        {"enabled", box_aabb_lookahead_prune},
        {"policy", "largest_remaining_box_by_total_volume_against_inner_rectangle_covers"},
        {"support_requirement", "ignored_by_lookahead"},
        {"horizon_remaining_units", static_cast<int64_t>(box_aabb_lookahead_horizon)},
        {"deferred_by_horizon", static_cast<int64_t>(box_aabb_lookahead_deferred.load(memory_order_relaxed))},
        {"checks", static_cast<int64_t>(checks)},
        {"type_checks", static_cast<int64_t>(box_aabb_lookahead_type_checks.load(memory_order_relaxed))},
        {"fits", static_cast<int64_t>(box_aabb_lookahead_fits.load(memory_order_relaxed))},
        {"prunes", static_cast<int64_t>(prunes)},
        {"worker_seconds", box_aabb_lookahead_ns.load(memory_order_relaxed) * 1e-9},
        {"fits_plus_prunes_match_checks",
         checks == box_aabb_lookahead_fits.load(memory_order_relaxed) + prunes}};
}

Json Model::candidate_reuse_stats() const {
    return Json::Object{
        {"enabled", candidate_reuse_probe},
        {"queries", static_cast<int64_t>(candidate_reuse_queries.load(memory_order_relaxed))},
        {"tested", static_cast<int64_t>(candidate_reuse_tested.load(memory_order_relaxed))},
        {"kept", static_cast<int64_t>(candidate_reuse_kept.load(memory_order_relaxed))},
        {"generation_skips", static_cast<int64_t>(candidate_reuse_skips.load(memory_order_relaxed))},
        {"cached_tiles", static_cast<int64_t>(candidate_reuse_cached.load(memory_order_relaxed))},
        {"bucket_hits", static_cast<int64_t>(candidate_reuse_bucket_hits.load(memory_order_relaxed))},
        {"near_rejects", static_cast<int64_t>(candidate_reuse_near_rejects.load(memory_order_relaxed))},
        {"dependency_rejects",
         static_cast<int64_t>(candidate_reuse_dependency_rejects.load(memory_order_relaxed))},
        {"fit_rejects", static_cast<int64_t>(candidate_reuse_fit_rejects.load(memory_order_relaxed))},
        {"add_calls", static_cast<int64_t>(candidate_reuse_add_calls.load(memory_order_relaxed))},
        {"add_stored", static_cast<int64_t>(candidate_reuse_add_stored.load(memory_order_relaxed))},
        {"add_no_deps", static_cast<int64_t>(candidate_reuse_add_no_deps.load(memory_order_relaxed))},
        {"bucket_lookups", static_cast<int64_t>(candidate_reuse_bucket_lookups.load(memory_order_relaxed))},
        {"worker_seconds", candidate_reuse_ns.load(memory_order_relaxed) * 1e-9}};
}

bool Model::cavity_allows_layout(const Layout& layout, chrono::steady_clock::time_point deadline,
                                 const atomic<bool>* stop, const atomic<bool>* checkpoint_requested,
                                 WorkerProfile* profile) const {
    ProfileScope gate_profile(profile, ProfilePhase::cavity_layout_gate);
    const size_t type = largest_remaining_type(layout);
    if (type >= shapes.size())
        return true;
    // The old target selection is by a single physical part volume. A
    // quantity-4 box can be the real binding constraint even when another
    // single box is individually larger, so preflight the largest remaining
    // box by total volume as well. This is a necessary condition and is
    // cheap for axis-aligned boxes.
    if (largest_remaining_cavity_exact_prune) {
        const size_t critical_box = largest_remaining_box_type(layout);
        if (critical_box < input.parts.size() && critical_box != type &&
            !box_fast_cavity_fits(critical_box, layout)) {
            cavity_probe_prunes.fetch_add(1, memory_order_relaxed);
            return false;
        }
    }
    return has_geometric_cavity_room(type, layout, deadline, stop, checkpoint_requested, nullptr, profile);
}

vector<array<double, 4>> Model::tile_lookahead_rectangles(const Tile& tile) const {
    // Use exact axis-aligned rectangles for boxes. For other prisms compute
    // an inner rectangle cover directly in world axes. Every cover rectangle
    // is contained in the real solid material (holes stay open), so the
    // resulting origin-space free set is an over-approximation of the true
    // free set. If even this relaxed test has no placement, the real
    // geometry cannot have one either.
    if (is_box_type(tile.type))
        return {{{tile.lo.x, tile.lo.y, tile.hi.x, tile.hi.y}}};
    const Poly* key = tile.geometry.get();
    {
        lock_guard lock(box_lookahead_cover_cache_mutex);
        auto found = box_lookahead_cover_cache.find(key);
        if (found != box_lookahead_cover_cache.end())
            return found->second.rectangles;
    }
    auto world = cavity_filter::inner_rectangles(tile.poly(), {tile.lo, tile.hi});
    vector<array<double, 4>> result;
    result.reserve(world.size());
    for (const auto& rect : world) {
        if (rect.hi.x - rect.lo.x <= 2 * cavity_filter::margin ||
            rect.hi.y - rect.lo.y <= 2 * cavity_filter::margin)
            continue;
        result.push_back({rect.lo.x, rect.lo.y, rect.hi.x, rect.hi.y});
    }
    {
        lock_guard lock(box_lookahead_cover_cache_mutex);
        if (box_lookahead_cover_cache.size() < box_lookahead_cover_cache_capacity)
            box_lookahead_cover_cache.emplace(key, BoxLookaheadCoverCacheEntry{tile.geometry, result});
    }
    return result;
}

bool Model::aabb_origin_is_free_for_box(const vector<AabbLookaheadObstacle>& obstacles, double z, double w,
                                        double d, double h) const {
    const double xmax = width - w, ymax = depth - d;
    if (xmax < -geometric_epsilon || ymax < -geometric_epsilon || !height_ok(z + h))
        return false;
    // A box origin (x,y) collides with an AABB obstacle [ax0,ax1]x[ay0,ay1]
    // exactly when x is in the open interval (ax0-w, ax1) and y is in the
    // open interval (ay0-d, ay1). Touching an obstacle boundary is allowed.
    vector<array<double, 4>> forbidden;
    forbidden.reserve(obstacles.size());
    for (const auto& obstacle : obstacles) {
        if (min(z + h, obstacle.top) - max(z, obstacle.z) <= geometric_epsilon)
            continue;
        const auto& cover = obstacle.rect;
        forbidden.push_back({cover[0] - w, cover[1] - d, cover[2], cover[3]});
    }
    if (forbidden.empty())
        return true;
    auto closed_y_interval_covered = [&](const vector<pair<double, double>>& intervals) {
        // True only when [0,ymax] is certainly contained in the union of
        // the open intervals. The strict comparisons keep this predicate
        // conservative: uncertainty falls through as "free".
        double reach = -numeric_limits<double>::infinity();
        for (const auto& [a, b] : intervals)
            if (a < -1e-12 && b > 1e-12)
                reach = max(reach, b);
        if (!isfinite(reach))
            return false;
        if (reach > ymax + 1e-12)
            return true;
        bool changed = true;
        while (changed) {
            changed = false;
            for (const auto& [a, b] : intervals) {
                if (a < reach - 1e-12 && b > reach + 1e-12) {
                    reach = max(reach, b);
                    changed = true;
                }
            }
            if (reach > ymax + 1e-12)
                return true;
        }
        return false;
    };
    auto x_has_free_y = [&](double x) {
        vector<pair<double, double>> intervals;
        intervals.reserve(forbidden.size());
        for (const auto& r : forbidden)
            if (x > r[0] + 1e-12 && x < r[2] - 1e-12)
                intervals.emplace_back(r[1], r[3]);
        return !closed_y_interval_covered(intervals);
    };
    vector<double> xs{0.0, xmax};
    for (const auto& r : forbidden) {
        if (r[0] > 0.0 && r[0] < xmax)
            xs.push_back(r[0]);
        if (r[2] > 0.0 && r[2] < xmax)
            xs.push_back(r[2]);
    }
    sort(xs.begin(), xs.end());
    xs.erase(unique(xs.begin(), xs.end(), [](double a, double b) { return abs(a - b) <= 1e-12; }), xs.end());
    for (size_t i = 0; i + 1 < xs.size(); ++i) {
        if (xs[i + 1] - xs[i] <= 1e-12)
            continue;
        if (x_has_free_y((xs[i] + xs[i + 1]) * 0.5))
            return true;
    }
    for (double x : xs)
        if (x_has_free_y(x))
            return true;
    return false;
}

bool Model::box_type_has_aabb_placement(size_t type, const Layout& prior) const {
    if (type >= shapes.size() || shapes[type].empty())
        return true;
    vector<double> levels{0.0};
    levels.reserve(prior.size() + 1);
    for (const auto& placed : prior)
        levels.push_back(placed.top());
    sort(levels.begin(), levels.end());
    levels.erase(unique(levels.begin(), levels.end(),
                        [](double a, double b) { return abs(a - b) <= geometric_epsilon; }),
                 levels.end());
    vector<AabbLookaheadObstacle> obstacles;
    obstacles.reserve(prior.size() * 4);
    for (const auto& placed : prior) {
        for (const auto& cover : tile_lookahead_rectangles(placed))
            obstacles.push_back({cover, placed.z, placed.top()});
    }
    for (const auto& form : shapes[type]) {
        if (!height_ok(form.height))
            continue;
        double lo_x = form.poly.outer.front().x, hi_x = lo_x;
        double lo_y = form.poly.outer.front().y, hi_y = lo_y;
        for (Vec2 q : form.poly.outer) {
            lo_x = min(lo_x, q.x);
            hi_x = max(hi_x, q.x);
            lo_y = min(lo_y, q.y);
            hi_y = max(hi_y, q.y);
        }
        const double w0 = hi_x - lo_x, d0 = hi_y - lo_y;
        if (!(w0 > geometric_epsilon) || !(d0 > geometric_epsilon))
            continue;
        for (int yaw = 0; yaw < 2; ++yaw) {
            const double w = yaw ? d0 : w0;
            const double d = yaw ? w0 : d0;
            for (double z : levels) {
                if (z < -geometric_epsilon || !height_ok(z + form.height))
                    continue;
                if (aabb_origin_is_free_for_box(obstacles, z, w, d, form.height))
                    return true;
            }
        }
    }
    return false;
}

vector<Tile> Model::box_type_aabb_placements(size_t type, const Layout& prior, size_t limit) const {
    vector<Tile> out;
    if (type >= shapes.size() || shapes[type].empty() || limit == 0)
        return out;
    struct Cover {
        array<double, 4> rect;
        double z, top;
    };
    vector<Cover> covers;
    for (const auto& tile : prior)
        for (const auto& rect : tile_lookahead_rectangles(tile))
            covers.push_back({rect, tile.z, tile.top()});
    for (size_t fi = 0; fi < shapes[type].size() && out.size() < limit; ++fi) {
        const auto& form = shapes[type][fi];
        if (!height_ok(form.height))
            continue;
        double lox = form.poly.outer.front().x, hix = lox;
        double loy = form.poly.outer.front().y, hiy = loy;
        for (const Vec2 p : form.poly.outer) {
            lox = min(lox, p.x);
            hix = max(hix, p.x);
            loy = min(loy, p.y);
            hiy = max(hiy, p.y);
        }
        const double base_w = hix - lox, base_d = hiy - loy;
        for (int yaw = 0; yaw < 2; ++yaw) {
            const double w = yaw ? base_d : base_w, d = yaw ? base_w : base_d;
            if (w <= geometric_epsilon || d <= geometric_epsilon || w > width + geometric_epsilon ||
                d > depth + geometric_epsilon)
                continue;
            const double c = yaw ? 0. : 1., s = yaw ? 1. : 0.;
            const Poly rotated = rotate(form.poly, c, s);
            double rlox = rotated.outer.front().x, rhix = rlox;
            double rloy = rotated.outer.front().y, rhiy = rloy;
            for (const Vec2 p : rotated.outer) {
                rlox = min(rlox, p.x);
                rhix = max(rhix, p.x);
                rloy = min(rloy, p.y);
                rhiy = max(rhiy, p.y);
            }
            vector<double> zs{0.};
            for (const auto& cover : covers)
                for (const double z : {cover.z, cover.top, cover.z - form.height, cover.top - form.height})
                    if (z >= -geometric_epsilon && z + form.height <= input.zmax + geometric_epsilon)
                        zs.push_back(clamp(z, 0., max(0., input.zmax - form.height)));
            sort(zs.begin(), zs.end());
            zs.erase(unique(zs.begin(), zs.end(),
                            [](double a, double b) { return abs(a - b) <= geometric_epsilon; }),
                     zs.end());
            for (const double z : zs) {
                vector<const Cover*> active;
                for (const auto& cover : covers)
                    if (min(z + form.height, cover.top) - max(z, cover.z) > geometric_epsilon)
                        active.push_back(&cover);
                set<double> xs{0., max(0., width - w)}, ys{0., max(0., depth - d)};
                for (const auto* cover : active) {
                    const auto& b = cover->rect;
                    for (const double v : {b[0] - w, b[2], b[0], b[2] - w})
                        if (v >= -geometric_epsilon && v <= width - w + geometric_epsilon)
                            xs.insert(clamp(v, 0., max(0., width - w)));
                    for (const double v : {b[1] - d, b[3], b[1], b[3] - d})
                        if (v >= -geometric_epsilon && v <= depth - d + geometric_epsilon)
                            ys.insert(clamp(v, 0., max(0., depth - d)));
                }
                // Exact obstacle bounding-box edges are a second candidate
                // source.  Inner rectangles are used for blocking so they
                // remain conservative; this source recovers positions that
                // were only exposed by a real contour boundary.
                for (const auto& placed : prior) {
                    for (const double v : {placed.lo.x - w, placed.hi.x, placed.lo.x, placed.hi.x - w})
                        if (v >= -geometric_epsilon && v <= width - w + geometric_epsilon)
                            xs.insert(clamp(v, 0., max(0., width - w)));
                    for (const double v : {placed.lo.y - d, placed.hi.y, placed.lo.y, placed.hi.y - d})
                        if (v >= -geometric_epsilon && v <= depth - d + geometric_epsilon)
                            ys.insert(clamp(v, 0., max(0., depth - d)));
                }
                for (const double x : xs)
                    for (const double y : ys) {
                        bool blocked = false;
                        for (const auto* cover : active) {
                            const auto& b = cover->rect;
                            if (min(x + w, b[2]) - max(x, b[0]) > geometric_epsilon &&
                                min(y + d, b[3]) - max(y, b[1]) > geometric_epsilon) {
                                blocked = true;
                                break;
                            }
                        }
                        if (blocked)
                            continue;
                        Poly world = translate_poly(rotated, {x - rlox, y - rloy});
                        const Vec2 origin{x - rlox, y - rloy};
                        Tile tile(type, move(world), z, form.height);
                        tile.exact_key = make_shared<const HashedTileKey>(tile_key(tile, tile.poly()));
                        tile.has_profile_pose = true;
                        tile.profile_form_index = fi;
                        tile.profile_c = c;
                        tile.profile_s = s;
                        tile.profile_origin = origin;
                        if (!fits(tile, prior, true, nullptr, nullptr, true))
                            continue;
                        out.push_back(move(tile));
                        if (out.size() >= limit)
                            return out;
                    }
            }
        }
    }
    stable_sort(out.begin(), out.end(), [](const Tile& a, const Tile& b) {
        if (abs(a.z - b.z) > geometric_epsilon)
            return a.z < b.z;
        if (abs(a.lo.y - b.lo.y) > geometric_epsilon)
            return a.lo.y < b.lo.y;
        if (abs(a.lo.x - b.lo.x) > geometric_epsilon)
            return a.lo.x < b.lo.x;
        return tile_pose_version(a) < tile_pose_version(b);
    });
    return out;
}

size_t Model::largest_remaining_box_type(const Layout& layout) const {
    vector<int> remaining(input.parts.size());
    for (size_t type = 0; type < remaining.size(); ++type)
        remaining[type] = input.parts[type].quantity;
    for (const auto& tile : layout)
        if (tile.type < remaining.size())
            --remaining[tile.type];
    size_t best = input.parts.size();
    double best_total_volume = -1.0;
    for (size_t type = 0; type < remaining.size(); ++type) {
        if (remaining[type] <= 0 || !is_box_type(type))
            continue;
        const double volume = type < part_volumes_mm3.size() ? part_volumes_mm3[type] : 0.0;
        const double total = volume * static_cast<double>(remaining[type]);
        if (total > best_total_volume) {
            best_total_volume = total;
            best = type;
        }
    }
    return best;
}

size_t Model::remaining_units_before_type(const Layout& layout, size_t target) const {
    vector<int> remaining(input.parts.size());
    for (size_t type = 0; type < remaining.size(); ++type)
        remaining[type] = input.parts[type].quantity;
    for (const auto& tile : layout)
        if (tile.type < remaining.size())
            --remaining[tile.type];
    size_t before = 0;
    for (size_t slot : lazy_type_order) {
        if (slot >= remaining.size())
            continue;
        if (slot == target)
            return before;
        if (remaining[slot] > 0)
            before += static_cast<size_t>(remaining[slot]);
    }
    return numeric_limits<size_t>::max();
}

bool Model::box_aabb_lookahead_allows_layout(const Layout& layout) const {
    if (!box_aabb_lookahead_prune)
        return true;
    const size_t type = largest_remaining_box_type(layout);
    if (type < input.parts.size() && !lazy_type_order.empty() &&
        remaining_units_before_type(layout, type) > box_aabb_lookahead_horizon) {
        box_aabb_lookahead_deferred.fetch_add(1, memory_order_relaxed);
        return true;
    }
    const auto start = chrono::steady_clock::now();
    box_aabb_lookahead_checks.fetch_add(1, memory_order_relaxed);
    bool fits = true;
    if (type < input.parts.size()) {
        box_aabb_lookahead_type_checks.fetch_add(1, memory_order_relaxed);
        fits = box_type_has_aabb_placement(type, layout);
    }
    if (fits)
        box_aabb_lookahead_fits.fetch_add(1, memory_order_relaxed);
    else
        box_aabb_lookahead_prunes.fetch_add(1, memory_order_relaxed);
    const auto elapsed =
        chrono::duration_cast<chrono::nanoseconds>(chrono::steady_clock::now() - start).count();
    box_aabb_lookahead_ns.fetch_add(static_cast<uint64_t>(max<int64_t>(0, elapsed)), memory_order_relaxed);
    return fits;
}

bool Model::height_ok(double top) const {
    return strict_limit ? top < input.zmax - geometric_epsilon : top <= input.zmax + geometric_epsilon;
}

Key Model::key(const Layout& boxes) const {
    return layout_key(boxes, width, depth, symmetry);
}

Json probe_tile_json(const Model& model, const Tile& tile) {
    Json out(Json::Object{});
    out["type_id"] = model.input.parts[tile.type].id;
    out["z_mm"] = tile.z;
    out["height_mm"] = tile.height;
    out["top_mm"] = tile.top();
    out["bbox_mm"] = Json::Array{tile.lo.x, tile.lo.y, tile.hi.x, tile.hi.y};
    if (tile.has_profile_pose) {
        out["form_index"] = static_cast<int64_t>(tile.profile_form_index);
        out["rotation_deg"] = atan2(tile.profile_s, tile.profile_c) * 180.0 / PI;
        out["position_mm"] = Json::Array{tile.profile_origin.x, tile.profile_origin.y, tile.z};
    }
    Json outer(Json::Array{});
    for (Vec2 point : tile.poly().outer)
        outer.push_back(Json::Array{point.x, point.y});
    out["outer_mm"] = move(outer);
    Json holes(Json::Array{});
    for (const auto& ring : tile.poly().holes) {
        Json h(Json::Array{});
        for (Vec2 point : ring)
            h.push_back(Json::Array{point.x, point.y});
        holes.push_back(move(h));
    }
    if (!holes.a().empty())
        out["holes_mm"] = move(holes);
    return out;
}

} // namespace face_tiling

#include "face/face_localization.hpp"
