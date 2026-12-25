// Out-of-line implementation of the layered/contact Model.
#include "face_tiling_internal.hpp"

namespace face_tiling {

vector<Tile> Model::placements(const Layout& prior, uint64_t& match_count,
                               chrono::steady_clock::time_point deadline, bool* interrupted,
                               const atomic<bool>* canceled, bool exact_only, PlacementCursor* cursor,
                               CavityMemo* cavity_memo, WorkerProfile* profile,
                               PlacementDiagnostics* diagnostics, bool force_support_candidates) const {
    if (use_contact_events && cursor && cursor->single_type)
        return placements_from_contact_events(prior, match_count, deadline, interrupted, canceled, *cursor,
                                              profile, diagnostics, force_support_candidates);
#ifdef PACKER_BENCH_CAPTURE_POLYNOMIAL_BRANCH
    PACKER_BENCH_CAPTURE_POLYNOMIAL_BRANCH(prior);
#endif
    ProfileScope preparation(profile, ProfilePhase::preparation);
    contour_placements_calls.fetch_add(1, memory_order_relaxed);
    const bool use_fitted = fitted_contact_bands && !exact_only;
    if (use_fitted && !cursor && fitted_contact_fallback_only) {
        bool exact_interrupted = false;
        auto exact = placements(prior, match_count, deadline, &exact_interrupted, canceled, true, nullptr,
                                nullptr, profile, diagnostics);
        if (exact_interrupted && interrupted)
            *interrupted = true;
        if (!exact.empty() || exact_interrupted)
            return exact;
    }
    const bool retain = cursor && lazy_reuse_workspace;
    PlacementWorkspace local;
    if (retain && !cursor->workspace)
        cursor->workspace = make_shared<PlacementWorkspace>();
    auto& workspace = retain ? *cursor->workspace : local;
    auto& [remaining, targets, typed_targets, levels, projection_cache, solid_projections, yaw_list_for,
           yaw_list, prepared_for, cached_yaw, visited_type, emitted] = workspace;
    if (targets.empty()) {
        for (const auto& part : input.parts)
            remaining.push_back(part.quantity);
        targets = walls;
        const size_t typed_uid_base = numeric_limits<size_t>::max() / 2;
        for (size_t prior_index = 0; prior_index < prior.size(); ++prior_index) {
            const auto& tile = prior[prior_index];
            --remaining[tile.type];
            auto sides = target_anchor_faces(tile, use_fitted);
            for (const auto& side : sides)
                targets.push_back({side, tile.z, tile.top(), false, std::nullopt, prior_index});
            if (use_contour_features) {
                for (auto& contact : target_contact_primitives(tile)) {
                    if (holds_alternative<LineContact>(contact))
                        continue;
                    auto bounds = contact_primitive_bounds(contact);
                    typed_targets.push_back({move(contact), tile.z, tile.top(),
                                             typed_uid_base + typed_targets.size(), bounds.first,
                                             bounds.second, prior_index});
                }
            }
            if (layered)
                levels.push_back(tile.top());
        }
        sort(levels.begin(), levels.end());
        levels.erase(unique(levels.begin(), levels.end()), levels.end());
        if (rectangular_cavity_filter)
            solid_projections.resize(prior.size());
    }
    int phase = 3;
    for (size_t type = 0; type < remaining.size(); ++type)
        if (remaining[type])
            phase = min(phase, input.parts[type].phase);
    vector<Tile> candidates;
    if (cursor && cursor->finished)
        return candidates;
    const auto from = cursor && cursor->positioned ? optional(cursor->after) : nullopt;
    const bool single_type = cursor && cursor->single_type;
    const size_t first_slot =
        cursor && (cursor->at_type_start || single_type) ? cursor->after[0] : (from ? (*from)[0] : 0);
    const size_t past_slot = single_type ? first_slot + 1 : shapes.size();
    bool paused = false;
    if (cursor) {
        cursor->started = true;
        cursor->at_type_start = false;
    }
    const bool cavity_first = geometric_packing && rectangular_cavity_filter;
    if (cavity_first && cavity_memo) {
        ProfileScope cache(profile, ProfilePhase::cavity_prefix_cache);
        cavity_memo->bind(prior);
    }
    const bool reuse_empty_yaws = cavity_first && cavity_memo && rank_wide_contacts && !allow_endpoint_anchor;
    if (reuse_empty_yaws)
        cavity_memo->limit_empty_cache();
    auto projections_for = [&](double z, double h) -> const cavity_filter::ActiveProjections& {
        ProfileScope cache(profile, ProfilePhase::cavity_projection_cache);
        auto [cached, added] = projection_cache.try_emplace(pair{z, h});
        auto& [blockers, supports, horizontal] = cached->second;
        if (added) {
            ProfileScope classify(profile, ProfilePhase::cavity_layer_decisions);
            for (size_t i = 0; i < prior.size(); ++i) {
                const Tile& p = prior[i];
                if (min(z + h, p.top()) - max(z, p.z) > geometric_epsilon)
                    blockers.push_back(i);
                if (z >= p.top() - geometric_epsilon && z - p.top() <= contact_tol + geometric_epsilon)
                    supports.push_back(i);
                if (nominal_three_contacts && touches_horizontal_plane(z, h, p))
                    horizontal.push_back(i);
            }
        }
        return cached->second;
    };
    auto solid_for = [&](size_t i) -> const vector<cavity_filter::Window>& {
        auto& cover = solid_projections[i];
        if (!cover) {
            ProfileScope rectangles(profile, ProfilePhase::cavity_fixed_cover);
            cover = cavity_filter::inner_rectangles(prior[i].poly(), {prior[i].lo, prior[i].hi});
        }
        return *cover;
    };
    auto screen_for = [&](double z, double h, cavity_filter::Window footprint, bool axis_aligned) {
        ProfileScope build(profile, ProfilePhase::cavity_screen_build);
        using cavity_filter::Window;
        const auto& projections = projections_for(z, h);
        const auto difference = [&](Window space, double padding) {
            return Window{space.lo - footprint.hi, space.hi - footprint.lo}.padded(padding);
        };
        cavity_filter::Screen screen;
        screen.box =
            Window{Vec2{} - footprint.lo, Vec2{width, depth} - footprint.hi}.padded(cavity_filter::margin);
        screen.floor = geometric_packing || abs(z) < geometric_epsilon;
        for (size_t i : projections.supporting)
            screen.support.push_back(difference({prior[i].lo, prior[i].hi}, cavity_filter::margin));
        if (axis_aligned)
            for (size_t i : projections.blocking) {
                for (Window cell : solid_for(i)) {
                    Window blocked = difference(cell, -cavity_filter::margin);
                    if (!blocked.intersect(screen.box).empty())
                        screen.forbidden.push_back(blocked);
                }
            }
        return screen;
    };
    auto moving_cover_for =
        [&](size_t type, size_t fi, double c, double s, const Poly& moving, cavity_filter::Window footprint,
            vector<cavity_filter::Window>& uncached) -> const vector<cavity_filter::Window>& {
        auto calculate_moving_cover = [&] {
            ProfileScope rectangles(profile, ProfilePhase::cavity_moving_cover);
#ifdef PACKER_BENCH_CAPTURE_MOVING_COVER
            PACKER_BENCH_CAPTURE_MOVING_COVER(shapes[type][fi].poly, moving, footprint, c, s);
#endif
            if (local_rect_cover)
                return cavity_filter::rotate_cover(shapes[type][fi].local_cover, c, s);
            return cavity_filter::inner_rectangles(moving, footprint);
        };
        if (cavity_memo)
            return cavity_memo->moving_cover(type, fi, c, s, calculate_moving_cover, profile);
        uncached = calculate_moving_cover();
        return uncached;
    };
    auto free_translations = [&](size_t type, size_t fi, double z, double c, double s, const Poly& moving,
                                 cavity_filter::Window footprint) {
        ProfileScope cavity_screen(profile, ProfilePhase::cavity);
        using namespace cavity_filter;
        const auto& blockers = projections_for(z, shapes[type][fi].height).blocking;
        FreeTranslations area(
            Window{Vec2{} - footprint.lo, Vec2{width, depth} - footprint.hi}.padded(margin));
        if (blockers.empty())
            return area;
        vector<Window> uncached;
        auto exclude = [&](size_t i, const vector<Window>& moving_cover) {
            const auto& fixed_cover = solid_for(i);
            ProfileScope subtract(profile, ProfilePhase::cavity_subtraction);
            area.exclude(fixed_cover, moving_cover);
        };
        const CavityMemo::Pose pose{type, fi, z, c, s};
        const bool last_blocks = cavity_memo && blockers.back() + 1 == prior.size();
        bool reused = false;
        if (cavity_memo) {
            ProfileScope cache(profile, ProfilePhase::cavity_prefix_cache);
            if (auto hit = cavity_memo->domains.find(pose); hit != cavity_memo->domains.end()) {
                ++cavity_memo->stats.prefix_hits;
                area = hit->second;
                reused = true;
            }
        }
        if (reused) {
            if (last_blocks && !area.empty())
                exclude(blockers.back(), moving_cover_for(type, fi, c, s, moving, footprint, uncached));
            return area;
        }
        const auto& moving_cover = moving_cover_for(type, fi, c, s, moving, footprint, uncached);
        const size_t prefix_count = blockers.size() - last_blocks;
        for (size_t i = 0; i < prefix_count && !area.empty(); ++i)
            exclude(blockers[i], moving_cover);
        // The last piece can only remove space from the shared prefix.
        if (cavity_memo) {
            ProfileScope cache(profile, ProfilePhase::cavity_prefix_cache);
            if (cavity_memo->domains.size() < 4096)
                cavity_memo->domains.emplace(pose, area);
        }
        if (last_blocks && !area.empty())
            exclude(blockers.back(), moving_cover);
        return area;
    };
    auto constraint_translations = [&](size_t type, size_t fi, double z, double c, double s,
                                       const Poly& moving, cavity_filter::Window footprint,
                                       const vector<cavity_filter::Window>* supports) {
        using namespace cavity_filter;
        ProfileScope construction(profile, ProfilePhase::cavity_constraint_build);
        ConstraintTranslations domain(
            Window{Vec2{} - footprint.lo, Vec2{width, depth} - footprint.hi}.padded(margin), supports);
        const auto& blockers = projections_for(z, shapes[type][fi].height).blocking;
        if (domain.empty() || blockers.empty())
            return domain;
        vector<Window> uncached;
        const auto& moving_cover = moving_cover_for(type, fi, c, s, moving, footprint, uncached);
        for (size_t item : blockers) {
            domain.exclude(solid_for(item), moving_cover);
            if (domain.empty())
                break;
        }
        return domain;
    };
    auto horizontal_windows = [&](double z, double height, const Poly& moving,
                                  cavity_filter::Window footprint) {
        ProfileScope horizontal(profile, ProfilePhase::cavity_horizontal_windows);
        using namespace cavity_filter;
        const auto& supports = projections_for(z, height).horizontal;
        vector<Window> windows;
        windows.reserve(supports.size());
        size_t vertices = moving.outer.size();
        for (const auto& hole : moving.holes)
            vertices += hole.size();
        const double x = max({width, abs(footprint.lo.x), abs(footprint.hi.x)});
        const double y = max({depth, abs(footprint.lo.y), abs(footprint.hi.y)});
        const double slack = geometric_epsilon + 16 * numeric_limits<double>::epsilon() * x * y * vertices;
        const double required = max(0., support_ratio * poly_area_abs(moving) - slack);
        for (size_t i : supports) {
            const auto& placed = prior[i];
            if (auto window = horizontal_support_window({placed.lo, placed.hi}, footprint, required))
                windows.push_back(*window);
        }
        return windows;
    };
    auto stop = [&] {
        if (cursor && lazy_batch && candidates.size() >= lazy_batch) {
            paused = true;
            return true;
        }
        const auto now = chrono::steady_clock::now();
        if ((!canceled || !canceled->load(memory_order_relaxed)) && now < deadline)
            return false;
        if (interrupted)
            *interrupted = true;
        paused = true;
        return true;
    };
    auto generate_phase = [&](int current_phase) {
        for (size_t slot = first_slot; slot < past_slot; ++slot) {
            if (batch_by_part && cursor && !candidates.empty()) {
                cursor->after = {slot, 0, 0, 0, 0, 0};
                cursor->positioned = false;
                cursor->at_type_start = true;
                paused = true;
                return;
            }
            const size_t type = cursor || geometric_packing ? lazy_type_order[slot] : slot;
            if (probe_target_type && type != *probe_target_type)
                continue;
            if (!remaining[type] || (current_phase >= 0 && input.parts[type].phase != current_phase))
                continue;
            if (diagnostics)
                diagnostics->ensure_forms(shapes[type].size());
            if (retain && visited_type != type) {
                visited_type = type;
                emitted.clear();
            }
            const bool filter = rectangular_cavity_filter && min_contact_faces == 3 &&
                                !allow_endpoint_anchor &&
                                input.parts[type].versions.front().shape.kind == ShapeDef::Kind::Box;
            map<vector<int64_t>, size_t> attempted;
            const bool same_slot = from && slot == (*from)[0];
            for (size_t fi = same_slot ? (*from)[1] : 0; fi < shapes[type].size(); ++fi) {
                if (diagnostics)
                    diagnostics->set_form(fi);
                const auto& form = shapes[type][fi];
                vector<double> clearance_levels;
                if (geometric_packing) {
                    clearance_levels = levels;
                    for (const auto& tile : prior) {
                        const double below = tile.z - form.height;
                        if (below >= 0 && height_ok(below + form.height))
                            clearance_levels.push_back(below);
                        if (critical_z_alignments) {
                            if (tile.z >= 0 && height_ok(tile.z + form.height))
                                clearance_levels.push_back(tile.z);
                            const double top_aligned = tile.top() - form.height;
                            if (top_aligned >= 0 && height_ok(top_aligned + form.height))
                                clearance_levels.push_back(top_aligned);
                        }
                    }
                    sort(clearance_levels.begin(), clearance_levels.end());
                    clearance_levels.erase(unique(clearance_levels.begin(), clearance_levels.end()),
                                           clearance_levels.end());
                }
                const auto& allowed_levels = geometric_packing ? clearance_levels : levels;
                for (size_t zi = same_slot && fi == (*from)[1] ? (*from)[2] : 0; zi < allowed_levels.size();
                     ++zi) {
                    if (stop())
                        return;
                    const double z = allowed_levels[zi];
                    const bool same_level = same_slot && fi == (*from)[1] && zi == (*from)[2];
                    if ((at_floor_only[type] && z != 0) || !height_ok(z + form.height))
                        continue;
                    const bool needs_horizontal = nominal_three_contacts &&
                                                  !probe_ignore_horizontal_support &&
                                                  abs(z) >= geometric_epsilon;
                    vector<const Surface*> anchors;
                    for (const auto& target : targets) {
                        if (!may_overlap_vertically(target, z, form.height))
                            continue;
                        if (target.owner != numeric_limits<size_t>::max() &&
                            !target_line_is_exposed(target.a, target.b, target.normal, target.owner, z,
                                                    form.height, prior)) {
                            contour_target_anchors_buried_filtered.fetch_add(1, memory_order_relaxed);
                            continue;
                        }
                        anchors.push_back(&target);
                    }
                    optional<size_t> slice;
                    bool slice_ready = false;
                    auto yaw_key_for = [&](double c, double s, bool plain) -> optional<CavityMemo::Yaw> {
                        if (!reuse_empty_yaws)
                            return nullopt;
                        if (!slice_ready) {
                            // With wide-contact ranking, vertical overlap changes
                            // scores. Feasibility depends on each piece's role.
                            CavityMemo::Slice environment;
                            for (size_t wall = 0; wall < walls.size(); ++wall)
                                if (may_overlap_vertically(walls[wall], z, form.height))
                                    environment.first |= 1U << wall;
                            if (nominal_three_contacts && !needs_horizontal)
                                environment.first |= 1U << walls.size();
                            for (const auto& piece : prior) {
                                const double overlap = min(z + form.height, piece.top()) - max(z, piece.z);
                                const unsigned side_contact = overlap > geometric_epsilon ? 1U : 0U;
                                const unsigned box_alignment =
                                    !nominal_three_contacts && overlap >= -geometric_epsilon ? 2U : 0U;
                                const unsigned horizontal =
                                    needs_horizontal && touches_horizontal_plane(z, form.height, piece) ? 4U
                                                                                                        : 0U;
                                if (const unsigned roles = side_contact | box_alignment | horizontal)
                                    environment.second.emplace_back(piece.geometry, roles);
                            }
                            slice = cavity_memo->slice_id(move(environment));
                            slice_ready = true;
                        }
                        if (!slice)
                            return nullopt;
                        return CavityMemo::Yaw{*slice, type, fi, c, s, plain};
                    };
                    vector<Surface> wall_support_alignments;
                    if (min_contact_faces == 2 && z > geometric_epsilon) {
                        for (const auto& wall : walls) {
                            if (!may_overlap_vertically(wall, z, form.height))
                                continue;
                            set<int64_t> seen_gaps;
                            for (const auto& stand : prior) {
                                if (abs(stand.top() - z) > geometric_epsilon)
                                    continue;
                                for (Vec2 q : stand.poly().outer) {
                                    double gap = dot2(wall.normal, q) - wall.offset;
                                    if (gap <= geometric_epsilon || gap > contact_tol + geometric_epsilon ||
                                        !seen_gaps.insert(mm2um(gap)).second)
                                        continue;
                                    Vec2 delta = wall.normal * gap;
                                    wall_support_alignments.push_back(
                                        {{wall.normal, wall.a + delta, wall.b + delta, wall.offset + gap},
                                         wall.z,
                                         wall.top,
                                         true,
                                         wall.offset});
                                }
                            }
                        }
                        for (const auto& wall : wall_support_alignments)
                            anchors.push_back(&wall);
                    }
                    vector<const WorldTypedContact*> accessible_typed_targets;
                    for (const auto& target : typed_targets) {
                        if (min(z + form.height, target.top) - max(z, target.z) <= geometric_epsilon)
                            continue;
                        if (target.owner != numeric_limits<size_t>::max() &&
                            !target_primitive_is_exposed(target.primitive, target.owner, z, form.height,
                                                         prior)) {
                            contour_typed_targets_buried_filtered.fetch_add(1, memory_order_relaxed);
                            continue;
                        }
                        accessible_typed_targets.push_back(&target);
                    }
                    auto target_line_equation = [&](const Surface& target) {
                        Vec2 normal = target.normal;
                        const double length = len2(normal);
                        if (length <= geometric_epsilon)
                            return pair<Vec2, double>{{0, 0}, 0};
                        normal = normal / length;
                        return pair<Vec2, double>{normal,
                                                  target.physical_wall_offset.value_or(target.offset)};
                    };
                    struct GroupedTargetLine {
                        Vec2 normal{};
                        double distance = 0;
                        vector<pair<Vec2, Vec2>> segments;
                        size_t uid = 0;
                        Vec2 lo{1e300, 1e300}, hi{-1e300, -1e300};
                        double tangent_lo = 1e300, tangent_hi = -1e300;
                    };
                    vector<GroupedTargetLine> grouped_target_lines;
                    if (use_contour_features) {
                        map<tuple<int64_t, int64_t, int64_t>, size_t> groups;
                        auto quantize_mm = [](double value) {
                            return static_cast<int64_t>(llround(value * 1e6));
                        };
                        const size_t group_uid_base = numeric_limits<size_t>::max() / 4;
                        for (const Surface* target : anchors) {
                            if (!target || len2(target->b - target->a) <= geometric_epsilon)
                                continue;
                            auto [normal, distance] = target_line_equation(*target);
                            if (len2(normal) <= geometric_epsilon)
                                continue;
                            const auto key =
                                tuple{quantize_mm(normal.x), quantize_mm(normal.y), quantize_mm(distance)};
                            auto [it, inserted] = groups.try_emplace(key, grouped_target_lines.size());
                            if (inserted) {
                                GroupedTargetLine group;
                                group.normal = normal;
                                group.distance = distance;
                                group.uid = group_uid_base + grouped_target_lines.size();
                                grouped_target_lines.push_back(move(group));
                            }
                            auto& group = grouped_target_lines[it->second];
                            group.segments.emplace_back(target->a, target->b);
                            group.lo.x = min({group.lo.x, target->a.x, target->b.x});
                            group.lo.y = min({group.lo.y, target->a.y, target->b.y});
                            group.hi.x = max({group.hi.x, target->a.x, target->b.x});
                            group.hi.y = max({group.hi.y, target->a.y, target->b.y});
                            const Vec2 tangent = perp_left(normal);
                            group.tangent_lo =
                                min({group.tangent_lo, dot2(tangent, target->a), dot2(tangent, target->b)});
                            group.tangent_hi =
                                max({group.tangent_hi, dot2(tangent, target->a), dot2(tangent, target->b)});
                        }
                    }
                    const auto base_sides = use_contour_features
                                                ? feature_anchor_faces(form, use_fitted)
                                                : (use_fitted ? form.fitted : anchor_faces(form.poly));
                    const auto moving_contacts = use_contour_features ? feature_contact_primitives(form)
                                                                      : shared_ptr<const FeatureContactSet>{};
                    const bool has_typed_moving_contacts =
                        moving_contacts &&
                        (moving_contacts->arc_count > 0 || moving_contacts->circle_count > 0);
                    const ContourFeature* moving_circle = whole_circle_feature(form);
                    const array level_key{slot, fi, zi};
                    if (yaw_list_for != level_key) {
                        yaw_list_for = level_key;
                        yaw_list.clear();
                        set<pair<int64_t, int64_t>> distinct;
                        size_t raw_normal_pairs = 0;
                        auto add_yaw_from_normals = [&](Vec2 moving, Vec2 target) {
                            const double ml = len2(moving), tl = len2(target);
                            if (ml <= geometric_epsilon || tl <= geometric_epsilon)
                                return;
                            moving = moving / ml;
                            target = target / tl;
                            const double c = -dot2(moving, target), s = -cross2(moving, target);
                            ++raw_normal_pairs;
                            const bool fresh = distinct.emplace(mm2um(c), mm2um(s)).second;
                            if (fresh)
                                yaw_list.emplace_back(c, s);
                        };
                        if (is_box_type(type)) {
                            for (const auto& heading : box_planar_headings) {
                                distinct.emplace(mm2um(heading.first), mm2um(heading.second));
                                yaw_list.push_back(heading);
                            }
                        } else if (moving_circle) {
                            // A full circle is rotationally symmetric.  Run its
                            // exact center-contact equations once; typed line/arc
                            // tangency equations replace the old tangent-face list.
                            yaw_list.emplace_back(1.0, 0.0);
                        } else {
                            if (geometric_packing && !nominal_three_contacts)
                                for (const auto& direction : array<pair<double, double>, 4>{
                                         pair{1., 0.}, pair{0., 1.}, pair{-1., 0.}, pair{0., -1.}}) {
                                    distinct.emplace(mm2um(direction.first), mm2um(direction.second));
                                    yaw_list.push_back(direction);
                                }
                            vector<Vec2> moving_yaw_normals;
                            moving_yaw_normals.reserve(base_sides.size() + 16);
                            for (const auto& moving : base_sides)
                                moving_yaw_normals.push_back(moving.normal);
                            if (moving_contacts)
                                for (const auto& contact : moving_contacts->primitives) {
                                    if (const auto* arc = std::get_if<ArcContact>(&contact)) {
                                        for (double t : {0.0, 0.5, 1.0}) {
                                            const double angle = arc->start_angle + arc->sweep * t;
                                            moving_yaw_normals.push_back(Vec2{cos(angle), sin(angle)} *
                                                                         static_cast<double>(arc->side));
                                        }
                                    }
                                }
                            vector<Vec2> target_yaw_normals;
                            target_yaw_normals.reserve(anchors.size() + typed_targets.size() * 3);
                            for (const auto* target : anchors)
                                target_yaw_normals.push_back(target->normal);
                            for (const auto* target_ptr : accessible_typed_targets) {
                                const auto& target = *target_ptr;
                                if (const auto* arc = std::get_if<ArcContact>(&target.primitive)) {
                                    for (double t : {0.0, 0.5, 1.0}) {
                                        const double angle = arc->start_angle + arc->sweep * t;
                                        target_yaw_normals.push_back(Vec2{cos(angle), sin(angle)} *
                                                                     static_cast<double>(arc->side));
                                    }
                                }
                            }
                            contour_yaw_moving_normals_total.fetch_add(moving_yaw_normals.size(),
                                                                       memory_order_relaxed);
                            contour_yaw_target_normals_total.fetch_add(target_yaw_normals.size(),
                                                                       memory_order_relaxed);
                            {
                                auto unique_dirs = [](const vector<Vec2>& normals) {
                                    set<pair<int64_t, int64_t>> unique;
                                    for (Vec2 normal : normals) {
                                        const double length = len2(normal);
                                        if (length <= geometric_epsilon)
                                            continue;
                                        normal = normal / length;
                                        unique.emplace(llround(normal.x * 1e3), llround(normal.y * 1e3));
                                    }
                                    return unique.size();
                                };
                                contour_yaw_moving_directions_unique_total.fetch_add(
                                    unique_dirs(moving_yaw_normals), memory_order_relaxed);
                                contour_yaw_target_directions_unique_total.fetch_add(
                                    unique_dirs(target_yaw_normals), memory_order_relaxed);
                            }
                            const size_t normal_count =
                                max(moving_yaw_normals.size(), target_yaw_normals.size());
                            uint64_t previous_normal_max =
                                contour_yaw_normal_count_max.load(memory_order_relaxed);
                            while (previous_normal_max < normal_count &&
                                   !contour_yaw_normal_count_max.compare_exchange_weak(
                                       previous_normal_max, normal_count, memory_order_relaxed)) {
                            }
                            for (const Vec2& moving : moving_yaw_normals)
                                for (const Vec2& target : target_yaw_normals)
                                    add_yaw_from_normals(moving, target);
                            if (yaw_list.empty())
                                yaw_list.emplace_back(1.0, 0.0);
                        }
                        contour_yaw_lists_built.fetch_add(1, memory_order_relaxed);
                        contour_yaw_entries_total.fetch_add(yaw_list.size(), memory_order_relaxed);
                        contour_yaw_normal_pairs_raw.fetch_add(raw_normal_pairs, memory_order_relaxed);
                        contour_yaw_quantized_unique_total.fetch_add(distinct.size(), memory_order_relaxed);
                        if (!moving_circle) {
                            // Filled below for this branch only on the next lines;
                            // recorded here to keep cache-build counters together.
                        }
                        uint64_t previous_max = contour_yaw_entries_max.load(memory_order_relaxed);
                        while (previous_max < yaw_list.size() &&
                               !contour_yaw_entries_max.compare_exchange_weak(previous_max, yaw_list.size(),
                                                                              memory_order_relaxed)) {
                        }
                    }
                    for (size_t yaw = same_level ? (*from)[3] : 0; yaw < yaw_list.size(); ++yaw) {
                        ProfileScope orientation(profile, ProfilePhase::orientation);
                        if (diagnostics)
                            diagnostics->bump(PlacementRejectReason::YawConsidered);
                        if (use_contour_features)
                            contour_yaw_candidates.fetch_add(1, memory_order_relaxed);
                        const bool same_yaw = same_level && yaw == (*from)[3];
                        // A pair is always i<j. (0,0) marks the start of the yaw.
                        const bool resume_pairs = same_yaw && ((*from)[4] || (*from)[5]);
                        if (single_type && !same_yaw) {
                            cursor->after = {slot, fi, zi, yaw, 0, 0};
                            cursor->positioned = true;
                        }
                        if (stop())
                            return;
                        const array yaw_key{slot, fi, zi, yaw};
                        const auto [c, s] = yaw_list[yaw];
                        optional<CavityMemo::Yaw> empty_key;
                        bool known_empty = false;
                        if (reuse_empty_yaws) {
                            ProfileScope cache(profile, ProfilePhase::empty_cache);
                            empty_key = yaw_key_for(c, s, !nominal_three_contacts && yaw < 4);
                            known_empty = empty_key && cavity_memo->empty_yaws.contains(*empty_key);
                        }
                        if (known_empty) {
                            ++cavity_memo->stats.equivalent_empty_yaws;
                            if (diagnostics)
                                diagnostics->bump(PlacementRejectReason::YawKnownEmpty);
                            continue;
                        }
                        auto remember_empty = [&] {
                            if (empty_key && cavity_memo->empty_yaws.size() < 65536) {
                                ProfileScope cache(profile, ProfilePhase::empty_cache);
                                cavity_memo->empty_yaws.insert(*empty_key);
                            }
                        };
                        if (prepared_for != yaw_key) {
                            prepared_for = yaw_key;
                            auto& [rotated, sides, matches, translation_lo, translation_hi, screen, cavity,
                                   constraints, pair_index, origins] = cached_yaw.emplace();
                            rotated = rotate(form.poly, c, s);
                            if (use_fitted || filter || geometric_packing) {
                                Vec2 lo = rotated.outer.front(), hi = lo;
                                for (Vec2 q : rotated.outer) {
                                    lo.x = min(lo.x, q.x);
                                    lo.y = min(lo.y, q.y);
                                    hi.x = max(hi.x, q.x);
                                    hi.y = max(hi.y, q.y);
                                }
                                translation_lo = {-lo.x, -lo.y};
                                translation_hi = {width - hi.x, depth - hi.y};
                                if (translation_lo.x > translation_hi.x + geometric_epsilon ||
                                    translation_lo.y > translation_hi.y + geometric_epsilon) {
                                    if (diagnostics)
                                        diagnostics->bump(PlacementRejectReason::YawTranslationNoFit);
                                    cached_yaw.reset();
                                    continue;
                                }
                                if (cavity_first) {
                                    vector<cavity_filter::Window> supports;
                                    if (needs_horizontal)
                                        supports = horizontal_windows(z, form.height, rotated, {lo, hi});
                                    bool horizontal_empty = needs_horizontal && supports.empty();
                                    if (!horizontal_empty && cavity_constraints) {
                                        constraints =
                                            constraint_translations(type, fi, z, c, s, rotated, {lo, hi},
                                                                    needs_horizontal ? &supports : nullptr);
                                    } else if (!horizontal_empty) {
                                        cavity = free_translations(type, fi, z, c, s, rotated, {lo, hi});
                                        if (needs_horizontal && !cavity->empty()) {
                                            ProfileScope horizontal(
                                                profile, ProfilePhase::cavity_horizontal_restriction);
                                            cavity->restrict_to(supports);
                                            horizontal_empty = cavity->empty();
                                        }
                                    }
                                    if (cavity_memo)
                                        ++cavity_memo->stats.yaws;
                                    if (horizontal_empty ||
                                        (constraints ? constraints->empty() : cavity->empty())) {
                                        if (diagnostics)
                                            diagnostics->bump(
                                                horizontal_empty
                                                    ? PlacementRejectReason::YawHorizontalSupportEmpty
                                                    : PlacementRejectReason::YawCavityEmpty);
                                        if (cavity_memo) {
                                            ++cavity_memo->stats.rejected_yaws;
                                            cavity_memo->stats.rejected_horizontal_yaws += horizontal_empty;
                                        }
                                        remember_empty();
                                        cached_yaw.reset();
                                        continue;
                                    }
                                }
                                if (filter)
                                    screen = screen_for(z, form.height, {lo, hi},
                                                        abs(c) < 1e-10 || abs(s) < 1e-10);
                            }
                            ProfileScope index(profile, ProfilePhase::contact_index);
                            sides = base_sides;
                            auto turn = [&](Vec2 q) {
                                return Vec2{c * q.x - s * q.y, s * q.x + c * q.y};
                            };
                            for (auto& side : sides) {
                                side.a = turn(side.a);
                                side.b = turn(side.b);
                                side.normal = turn(side.normal);
                                side.offset = dot2(side.normal, side.a);
                            }
                            for (size_t i = 0; i < sides.size(); ++i)
                                for (size_t j = 0; j < anchors.size(); ++j) {
                                    const auto& anchor = *anchors[j];
                                    const bool direction =
                                        use_fitted ? contact_bands::directions_match(sides[i], anchor)
                                                   : opposite(sides[i], anchor);
                                    if (!direction ||
                                        (!rank_wide_contacts &&
                                         len2(anchor.b - anchor.a) + geometric_epsilon <
                                             preferred_overlap(anchor) * len2(sides[i].b - sides[i].a)))
                                        continue;
                                    cavity_filter::Window window{};
                                    if (screen || cavity || constraints)
                                        window = cavity_filter::translation_window(
                                            sides[i], anchor,
                                            anchor.physical_wall_offset.value_or(anchor.offset), contact_tol);
                                    if (screen) {
                                        ProfileScope check(profile, ProfilePhase::cavity_screen_checks);
                                        window = window.intersect(screen->box);
                                        if (!screen->possible(window)) {
                                            if (diagnostics)
                                                diagnostics->bump(PlacementRejectReason::MatchScreenReject);
                                            continue;
                                        }
                                    }
                                    // Keep the legacy match indices for saved cursors.
                                    uint64_t membership = 0;
                                    if (cavity || constraints) {
                                        ProfileScope check(profile, ProfilePhase::cavity_cell_membership);
                                        membership = constraints ? constraints->intersecting_cells(window)
                                                                 : cavity->intersecting_cells(window);
                                    }
                                    matches.push_back({i, j, window, membership});
                                    if (diagnostics)
                                        diagnostics->bump(PlacementRejectReason::AnchorMatch);
                                }
                            if ((cavity || constraints) && matches.size() > 1)
                                pair_index.emplace(matches.size(),
                                                   [&](size_t i) { return matches[i].cavity_cells; });
                        }
                        if (!cached_yaw) {
                            if (diagnostics)
                                diagnostics->bump(PlacementRejectReason::YawCacheEmpty);
                            continue;
                        }
                        ProfileScope pairs(profile, ProfilePhase::contact_pairs);
                        auto& [rotated, sides, matches, translation_lo, translation_hi, screen, cavity,
                               constraints, pair_index, origins] = *cached_yaw;
                        constexpr size_t rejected = numeric_limits<size_t>::max();
                        map<pair<double, double>, size_t> tried_origins;
                        bool feasible_origin = false;
                        auto add_pose = [&](Vec2 origin, optional<double> third_gap, int preferred,
                                            double side_score) {
                            ProfileScope pose(profile, ProfilePhase::pose_validation);
                            if (diagnostics)
                                diagnostics->bump(PlacementRejectReason::PoseAttempt);
                            auto reuse = [&](size_t index) {
                                if (index == rejected)
                                    return false;
                                feasible_origin = true;
                                auto& previous = candidates[index];
                                if (third_gap && (!previous.third_gap || *third_gap < *previous.third_gap))
                                    previous.third_gap = third_gap;
                                if (tie(preferred, side_score) >
                                    tie(previous.preferred_side_contacts, previous.side_overlap_score)) {
                                    previous.preferred_side_contacts = preferred;
                                    previous.side_overlap_score = side_score;
                                }
                                return true;
                            };
                            size_t* remembered = nullptr;
                            bool* cached_valid = nullptr;
                            if (use_fitted || geometric_packing) {
                                if (origin.x < translation_lo.x - geometric_epsilon ||
                                    origin.x > translation_hi.x + geometric_epsilon ||
                                    origin.y < translation_lo.y - geometric_epsilon ||
                                    origin.y > translation_hi.y + geometric_epsilon) {
                                    if (diagnostics)
                                        diagnostics->bump(PlacementRejectReason::PoseOriginBounds);
                                    return false;
                                }
                            }
                            if (cavity || constraints) {
                                ProfileScope check(profile, ProfilePhase::cavity_origin_checks);
                                if (!(constraints ? constraints->possible(origin)
                                                  : cavity->possible(origin))) {
                                    if (diagnostics)
                                        diagnostics->bump(PlacementRejectReason::PoseCavityReject);
                                    if (cavity_memo)
                                        ++cavity_memo->stats.rejected_origins;
                                    return false;
                                }
                            }
                            if (retain) {
                                const pair position{origin.x, origin.y};
                                if (auto known = origins.find(position); known != origins.end()) {
                                    if (!known->second && diagnostics)
                                        diagnostics->bump(PlacementRejectReason::PoseDuplicateOrigin);
                                    feasible_origin |= known->second;
                                    return known->second;
                                }
                                if (origins.size() < 8192)
                                    cached_valid = &origins.try_emplace(position, false).first->second;
                            } else if (use_fitted) {
                                auto [seen, fresh] =
                                    tried_origins.try_emplace(pair{origin.x, origin.y}, rejected);
                                if (!fresh)
                                    return reuse(seen->second);
                                remembered = &seen->second;
                            }
                            Poly world = translate_poly(rotated, origin);
                            Tile tile{type, move(world), z, form.height, third_gap, preferred, side_score};
                            tile.has_profile_pose = true;
                            tile.profile_form_index = fi;
                            tile.profile_c = c;
                            tile.profile_s = s;
                            tile.profile_origin = origin;
#ifdef PACKER_BENCH_CAPTURE_POLYNOMIAL_POSE
                            PACKER_BENCH_CAPTURE_POLYNOMIAL_POSE(form.poly, origin, c, s);
#endif
                            if (use_fitted &&
                                !fits(tile, prior, nominal_three_contacts, profile, diagnostics)) {
                                if (diagnostics)
                                    diagnostics->bump(PlacementRejectReason::PoseFitReject);
                                return false;
                            }
                            if (retain) {
                                auto key = make_shared<const HashedTileKey>(tile_key(tile, tile.poly()));
                                if (emitted.contains(key)) {
                                    if (diagnostics)
                                        diagnostics->bump(PlacementRejectReason::PoseDuplicateGeometry);
                                    feasible_origin = true;
                                    if (cached_valid)
                                        *cached_valid = true;
                                    return true;
                                }
                                if (!use_fitted &&
                                    !fits(tile, prior, nominal_three_contacts, profile, diagnostics)) {
                                    if (diagnostics)
                                        diagnostics->bump(PlacementRejectReason::PoseFitReject);
                                    return false;
                                }
                                feasible_origin = true;
                                if (cached_valid)
                                    *cached_valid = true;
                                tile.exact_key = move(key);
                                if (emitted.size() < 16384)
                                    emitted.insert(tile.exact_key);
                                candidates.push_back(move(tile));
                                if (diagnostics)
                                    diagnostics->bump(PlacementRejectReason::CandidateAccepted);
                                return true;
                            }
                            auto [entry, inserted] =
                                attempted.try_emplace(tile_key(tile, tile.poly()), rejected);
                            if (!inserted) {
                                if (diagnostics)
                                    diagnostics->bump(PlacementRejectReason::PoseDuplicateGeometry);
                                if (remembered)
                                    *remembered = entry->second;
                                return reuse(entry->second);
                            }
                            if (!use_fitted &&
                                !fits(tile, prior, nominal_three_contacts, profile, diagnostics)) {
                                if (diagnostics)
                                    diagnostics->bump(PlacementRejectReason::PoseFitReject);
                                return false;
                            }
                            feasible_origin = true;
                            tile.exact_key = make_shared<const HashedTileKey>(entry->first);
                            entry->second = candidates.size();
                            if (remembered)
                                *remembered = entry->second;
                            candidates.push_back(move(tile));
                            if (diagnostics)
                                diagnostics->bump(PlacementRejectReason::CandidateAccepted);
                            return true;
                        };
                        auto try_pose = [&](const SideFace& u, const Surface& a, Vec2 origin,
                                            optional<double> third_gap = nullopt, double second_overlap = 0,
                                            const Surface* second = nullptr) {
                            const double overlap =
                                side_overlap_fraction(u, a, origin, z, form.height, use_fitted);
                            if (!usable_side_contact(overlap, a)) {
                                if (diagnostics)
                                    diagnostics->bump(PlacementRejectReason::PairPrimarySideOverlapFail);
                                return false;
                            }
                            int preferred = 0;
                            if (rank_wide_contacts) {
                                preferred = overlap + geometric_epsilon >= preferred_overlap(a);
                                if (second &&
                                    second_overlap + geometric_epsilon >= preferred_overlap(*second))
                                    ++preferred;
                            }
                            return add_pose(origin, third_gap, preferred,
                                            rank_wide_contacts ? overlap + second_overlap : 0);
                        };
                        if (geometric_packing && !nominal_three_contacts && yaw < 4 && !resume_pairs) {
                            const Vec2 lo = Vec2{} - translation_lo, hi = Vec2{width, depth} - translation_hi;
                            auto plain = [&](double x, double y) {
                                add_pose({x, y}, nullopt, 0, 0);
                            };
                            for (double x : {translation_lo.x, translation_hi.x})
                                for (double y : {translation_lo.y, translation_hi.y})
                                    plain(x, y);
                            for (const auto& placed : prior) {
                                if (stop())
                                    return;
                                if (min(z + form.height, placed.top()) - max(z, placed.z) <
                                    -geometric_epsilon)
                                    continue;
                                for (double x : {placed.lo.x - hi.x, placed.hi.x - lo.x})
                                    for (double y : {placed.lo.y - lo.y, placed.hi.y - hi.y})
                                        plain(x, y);
                                for (double y : {placed.lo.y - hi.y, placed.hi.y - lo.y})
                                    for (double x : {placed.lo.x - lo.x, placed.hi.x - hi.x})
                                        plain(x, y);
                            }
                        }
                        if (allow_endpoint_anchor) {
                            // Fix the coordinate along a wide contact by aligning an endpoint.
                            for (auto match : matches) {
                                if (stop())
                                    return;
                                const auto& side = sides[match.moving];
                                const auto& target = *anchors[match.target];
                                for (Vec2 a : {side.a, side.b})
                                    for (Vec2 b : {target.a, target.b}) {
                                        ++match_count;
                                        try_pose(side, target, b - a);
                                    }
                            }
                        }
                        vector<uint64_t> partners;
                        uint64_t previous_membership = 0;
                        for (size_t i = resume_pairs ? (*from)[4] : 0; i + 1 < matches.size(); ++i) {
                            const size_t first = resume_pairs && i == (*from)[4] ? (*from)[5] + 1 : i + 1;
                            if (first >= matches.size())
                                continue;
                            if (pair_index && (i & 31) == 0 && stop())
                                return;
                            const auto membership = matches[i].cavity_cells;
                            if (pair_index && membership && membership != previous_membership) {
                                pair_index->select(membership, partners);
                                previous_membership = membership;
                            }
                            auto next_partner = [&](size_t offset) {
                                if (!pair_index)
                                    return offset;
                                return membership ? pair_index->next(partners, offset) : matches.size();
                            };
                            size_t counted = first;
                            for (size_t j = next_partner(first); j < matches.size();
                                 j = next_partner(j + 1)) {
                                if (((j & 255) == 0 ||
                                     (cursor && lazy_batch && candidates.size() >= lazy_batch)) &&
                                    stop())
                                    return;
                                if (cavity_memo)
                                    cavity_memo->stats.rejected_pairs += j - counted;
                                counted = j + 1;
                                if (cavity_memo)
                                    ++cavity_memo->stats.visited_pairs;
                                if (cursor) {
                                    cursor->after = {slot, fi, zi, yaw, i, j};
                                    cursor->positioned = true;
                                }
                                const auto& u = sides[matches[i].moving];
                                const auto& v = sides[matches[j].moving];
                                if (diagnostics)
                                    diagnostics->bump(PlacementRejectReason::PairConsidered);
                                double det = cross2(u.normal, v.normal);
                                if (abs(det) < 1e-9) {
                                    if (diagnostics)
                                        diagnostics->bump(PlacementRejectReason::PairParallel);
                                    continue;
                                }
                                if (screen) {
                                    ProfileScope check(profile, ProfilePhase::cavity_screen_checks);
                                    if (!screen->possible(matches[i].window.intersect(matches[j].window))) {
                                        if (diagnostics)
                                            diagnostics->bump(PlacementRejectReason::PairScreenReject);
                                        continue;
                                    }
                                }
                                const auto& a = *anchors[matches[i].target];
                                const auto& b = *anchors[matches[j].target];
                                if (nominal_three_contacts) {
                                    auto face_rank = [&](const Match& match) {
                                        const auto& side = base_sides[match.moving];
                                        const auto& target = *anchors[match.target];
                                        const Vec2 moving_edge = side.b - side.a,
                                                   target_edge = target.b - target.a;
                                        return tuple{dot2(moving_edge, moving_edge),
                                                     dot2(target_edge, target_edge),
                                                     match.moving,
                                                     target.a.x,
                                                     target.a.y,
                                                     target.b.x,
                                                     target.b.y,
                                                     target.normal.x,
                                                     target.normal.y,
                                                     target.offset};
                                    };
                                    const auto& primary = face_rank(matches[i]) > face_rank(matches[j])
                                                              ? matches[i]
                                                              : matches[j];
                                    const auto& side = base_sides[primary.moving];
                                    const auto& target = *anchors[primary.target];
                                    const double yaw_epsilon = 5e-6;
                                    if (fabs(c + dot2(side.normal, target.normal)) > yaw_epsilon ||
                                        fabs(s + cross2(side.normal, target.normal)) > yaw_epsilon) {
                                        if (diagnostics)
                                            diagnostics->bump(PlacementRejectReason::PairYawFilter);
                                        continue;
                                    }
                                    const auto origin = [&] {
                                        ProfileScope solve(profile, ProfilePhase::equations);
                                        return contact_bands::nominal_origin(u, a, v, b);
                                    }();
                                    if (!origin) {
                                        if (diagnostics)
                                            diagnostics->bump(PlacementRejectReason::PairOriginSolveFail);
                                        continue;
                                    }
                                    ++match_count;
                                    const double overlap =
                                        side_overlap_fraction(v, b, *origin, z, form.height, use_fitted);
                                    if (usable_side_contact(overlap, b))
                                        try_pose(u, a, *origin, nullopt, overlap, &b);
                                    else if (diagnostics)
                                        diagnostics->bump(PlacementRejectReason::PairSecondSideOverlapFail);
                                    continue;
                                }
                                if (use_fitted && (!opposite(u, a) || !opposite(v, b) ||
                                                   u.fit_error + v.fit_error + a.fit_error + b.fit_error >
                                                       geometric_epsilon)) {
                                    if (abs(cross2(a.normal, b.normal)) < 1e-6) {
                                        if (diagnostics)
                                            diagnostics->bump(PlacementRejectReason::PairFaceNormalsParallel);
                                        continue;
                                    }
                                    auto first = contact_bands::offset_band(u, a, contact_tol);
                                    auto second = contact_bands::offset_band(v, b, contact_tol);
                                    if (!first || !second) {
                                        if (diagnostics)
                                            diagnostics->bump(PlacementRejectReason::PairContactBandFail);
                                        continue;
                                    }
                                    ++match_count;
                                    const auto domain = [&] {
                                        ProfileScope solve(profile, ProfilePhase::equations);
                                        return contact_bands::translation_domain(*first, *second, a.normal,
                                                                                 b.normal, translation_lo,
                                                                                 translation_hi);
                                    }();
                                    if (domain.empty() && diagnostics)
                                        diagnostics->bump(PlacementRejectReason::PairSolveDomainEmpty);
                                    bool any_secondary_overlap = false;
                                    for (Vec2 origin : domain) {
                                        const double overlap =
                                            side_overlap_fraction(v, b, origin, z, form.height, use_fitted);
                                        if (usable_side_contact(overlap, b)) {
                                            any_secondary_overlap = true;
                                            if (try_pose(u, a, origin, nullopt, overlap, &b))
                                                break;
                                        }
                                    }
                                    if (!any_secondary_overlap && diagnostics)
                                        diagnostics->bump(PlacementRejectReason::PairSecondSideOverlapFail);
                                    continue;
                                }
                                const Vec2 origin = [&] {
                                    ProfileScope solve(profile, ProfilePhase::equations);
                                    double rhs1 = dot2(u.normal, a.a - u.a), rhs2 = dot2(v.normal, b.a - v.a);
                                    return Vec2{(rhs1 * v.normal.y - rhs2 * u.normal.y) / det,
                                                (u.normal.x * rhs2 - v.normal.x * rhs1) / det};
                                }();
                                ++match_count;
                                double second_overlap = side_overlap_fraction(v, b, origin, z, form.height);
                                if (usable_side_contact(second_overlap, b)) {
                                    double plane_gap = max(abs(dot2(a.normal, u.a + origin) -
                                                               a.physical_wall_offset.value_or(a.offset)),
                                                           abs(dot2(b.normal, v.a + origin) -
                                                               b.physical_wall_offset.value_or(b.offset)));
                                    try_pose(u, a, origin,
                                             min_contact_faces == 2 ? optional<double>(plane_gap) : nullopt,
                                             second_overlap, &b);
                                } else if (diagnostics) {
                                    diagnostics->bump(PlacementRejectReason::PairSecondSideOverlapFail);
                                }
                            }
                            if (pair_index) {
                                if (cavity_memo)
                                    cavity_memo->stats.rejected_pairs += matches.size() - counted;
                                if (cursor) {
                                    cursor->after = {slot, fi, zi, yaw, i, matches.size() - 1};
                                    cursor->positioned = true;
                                }
                            }
                        }
                        if (min_contact_faces == 2 && !prior.empty()) {
                            for (auto match : matches) {
                                if (stop())
                                    return;
                                const auto& side = sides[match.moving];
                                const auto& target = *anchors[match.target];
                                auto slide = contact_slide(rotated, side, target, z, form.height);
                                if (!slide) {
                                    if (diagnostics)
                                        diagnostics->bump(PlacementRejectReason::PairContactBandFail);
                                    continue;
                                }
                                auto free = legal_ranges(rotated, *slide, z, form.height, prior);
                                for (const auto& other : sides) {
                                    if (abs(cross2(side.normal, other.normal)) < 1e-9)
                                        continue;
                                    for (const auto& third : targets) {
                                        if (!opposite(other, third))
                                            continue;
                                        double base =
                                            dot2(third.normal, other.a + slide->offset) - third.offset;
                                        double rate = dot2(third.normal, slide->direction);
                                        for (auto band : free) {
                                            if (!clip_overlap(band, other, third, *slide, z, form.height) ||
                                                !clip(band, base, rate, 0,
                                                      numeric_limits<double>::infinity()))
                                                continue;
                                            double u = rate >= 0 ? band.first : band.second;
                                            ++match_count;
                                            Vec2 origin = slide->offset + slide->direction * u;
                                            double overlap = rank_wide_contacts
                                                                 ? side_overlap_fraction(other, third, origin,
                                                                                         z, form.height)
                                                                 : 0;
                                            try_pose(side, target, origin, max(0.0, base + rate * u), overlap,
                                                     &third);
                                        }
                                    }
                                }
                            }
                        }
                        if (single_side_contact_fallback && candidates.empty() &&
                            prior.size() >= single_side_contact_fallback_min_depth) {
                            // Relaxed construction: a normal three-face pose was not
                            // found for this yaw.  Slide along each single lateral
                            // contact.  legal_ranges() already intersects collision-
                            // free intervals with exact coplanar support intervals.
                            // Interval endpoints are obstacle/contact boundaries, not
                            // fixed 1-degree/1-mm sampling.
                            size_t fallback_added = 0;
                            constexpr size_t max_fallback_per_yaw = 32;
                            for (auto match : matches) {
                                if (stop() || fallback_added >= max_fallback_per_yaw)
                                    break;
                                const auto& side = sides[match.moving];
                                const auto& target = *anchors[match.target];
                                auto slide = contact_slide(rotated, side, target, z, form.height);
                                if (!slide)
                                    continue;
                                auto free = legal_ranges(rotated, *slide, z, form.height, prior);
                                for (const auto& interval : free) {
                                    if (stop() || fallback_added >= max_fallback_per_yaw)
                                        break;
                                    const double lo = interval.first, hi = interval.second;
                                    if (hi < lo)
                                        continue;
                                    vector<double> samples{lo, hi};
                                    if (hi - lo > 1e-6)
                                        samples.push_back((lo + hi) * .5);
                                    for (double u : samples) {
                                        if (stop() || fallback_added >= max_fallback_per_yaw)
                                            break;
                                        Vec2 origin = slide->offset + slide->direction * u;
                                        if (try_pose(side, target, origin))
                                            ++fallback_added;
                                    }
                                }
                            }
                        }
                        // Typed line/arc/circle contact backend.  A single contact
                        // contributes one algebraic constraint on the translation;
                        // every pair of distinct target faces is solved with the
                        // common line-line / line-circle / circle-circle kernel.
                        // Arc span membership and finite-segment membership are
                        // checked directly on the primitives.  No arc is expanded
                        // into tangent SideFaces here.
                        const bool needs_typed_block = has_typed_moving_contacts || !typed_targets.empty();
                        if (use_contour_features && !needs_typed_block)
                            contour_typed_blocks_skipped_no_typed.fetch_add(1, memory_order_relaxed);
                        if (use_contour_features && needs_typed_block) {
                            contour_typed_blocks.fetch_add(1, memory_order_relaxed);
                            struct TypedConstraint {
                                ContactLocus locus;
                                size_t target_uid = 0;
                                int moving_type = 0; // 1 line, 2 arc, 3 circle
                                int target_type = 0;
                                Vec2 target_lo{}, target_hi{};
                                Vec2 origin_lo{}, origin_hi{};
                                std::function<bool(Vec2)> valid;
                            };
                            vector<TypedConstraint> typed_constraints;
                            Vec2 move_lo = rotated.outer.front(), move_hi = move_lo;
                            for (Vec2 point : rotated.outer) {
                                move_lo.x = min(move_lo.x, point.x);
                                move_lo.y = min(move_lo.y, point.y);
                                move_hi.x = max(move_hi.x, point.x);
                                move_hi.y = max(move_hi.y, point.y);
                            }
                            Vec2 reachable_lo{}, reachable_hi{};
                            bool have_reachable = false;
                            Vec2 cavity_lo{}, cavity_hi{};
                            if (cavity && cavity->bounding_box(cavity_lo, cavity_hi))
                                have_reachable = true;
                            else if (constraints && constraints->bounding_box(cavity_lo, cavity_hi))
                                have_reachable = true;
                            if (have_reachable) {
                                const double reach_margin = 20.0 + 2.0 * contact_tol;
                                reachable_lo = cavity_lo + move_lo - Vec2{reach_margin, reach_margin};
                                reachable_hi = cavity_hi + move_hi + Vec2{reach_margin, reach_margin};
                            }
                            auto box_overlap = [&](Vec2 alo, Vec2 ahi, Vec2 blo, Vec2 bhi) {
                                return alo.x <= bhi.x && alo.y <= bhi.y && blo.x <= ahi.x && blo.y <= ahi.y;
                            };
                            vector<const GroupedTargetLine*> local_grouped_target_lines;
                            if (have_reachable) {
                                for (const auto& group : grouped_target_lines)
                                    if (box_overlap(group.lo, group.hi, reachable_lo, reachable_hi))
                                        local_grouped_target_lines.push_back(&group);
                            } else {
                                for (const auto& group : grouped_target_lines)
                                    local_grouped_target_lines.push_back(&group);
                            }
                            vector<const WorldTypedContact*> local_typed_targets;
                            for (const auto* target_ptr : accessible_typed_targets) {
                                const auto& target = *target_ptr;
                                if (have_reachable && !box_overlap(target.bounds_lo, target.bounds_hi,
                                                                   reachable_lo, reachable_hi))
                                    continue;
                                local_typed_targets.push_back(&target);
                            }
                            auto segment_contains = [&](Vec2 point, Vec2 a, Vec2 b, double slack) {
                                const Vec2 edge = b - a;
                                const double edge2 = dot2(edge, edge);
                                if (edge2 <= geometric_epsilon * geometric_epsilon)
                                    return false;
                                const double t = dot2(point - a, edge) / edge2;
                                const double projection_slack = slack / max(sqrt(edge2), geometric_epsilon);
                                return t >= -projection_slack && t <= 1.0 + projection_slack;
                            };
                            auto primitive_slack = [](const ContactPrimitive& primitive) {
                                return visit(
                                    [](const auto& contact) { return max(1e-6, contact.max_error + 1e-6); },
                                    primitive);
                            };
                            auto add_constraint = [&](TypedConstraint constraint) {
                                contour_typed_contact_relations_examined.fetch_add(1, memory_order_relaxed);
                                if (constraint.moving_type == 2 && constraint.target_type == 1)
                                    contour_typed_match_arc_line.fetch_add(1, memory_order_relaxed);
                                else if (constraint.moving_type == 1 && constraint.target_type == 2)
                                    contour_typed_match_line_arc.fetch_add(1, memory_order_relaxed);
                                else if (constraint.moving_type == 2 && constraint.target_type == 2)
                                    contour_typed_match_arc_arc.fetch_add(1, memory_order_relaxed);
                                else if ((constraint.moving_type == 3 && constraint.target_type == 1) ||
                                         (constraint.moving_type == 1 && constraint.target_type == 3))
                                    contour_typed_match_circle_line.fetch_add(1, memory_order_relaxed);
                                else if ((constraint.moving_type == 3 && constraint.target_type == 2) ||
                                         (constraint.moving_type == 2 && constraint.target_type == 3))
                                    contour_typed_match_circle_arc.fetch_add(1, memory_order_relaxed);
                                else if (constraint.moving_type == 3 && constraint.target_type == 3)
                                    contour_typed_match_circle_circle.fetch_add(1, memory_order_relaxed);
                                constraint.origin_lo.x = max(constraint.origin_lo.x, translation_lo.x);
                                constraint.origin_lo.y = max(constraint.origin_lo.y, translation_lo.y);
                                constraint.origin_hi.x = min(constraint.origin_hi.x, translation_hi.x);
                                constraint.origin_hi.y = min(constraint.origin_hi.y, translation_hi.y);
                                if (constraint.origin_lo.x > constraint.origin_hi.x + geometric_epsilon ||
                                    constraint.origin_lo.y > constraint.origin_hi.y + geometric_epsilon) {
                                    contour_typed_origin_bounds_rejected.fetch_add(1, memory_order_relaxed);
                                    return;
                                }
                                if (cavity || constraints) {
                                    cavity_filter::Window window{constraint.origin_lo, constraint.origin_hi};
                                    const uint64_t cells = constraints
                                                               ? constraints->intersecting_cells(window)
                                                               : cavity->intersecting_cells(window);
                                    if (!cells) {
                                        contour_typed_matches_cavity_rejected.fetch_add(1,
                                                                                        memory_order_relaxed);
                                        return;
                                    }
                                }
                                contour_typed_matches_attempted.fetch_add(1, memory_order_relaxed);
                                contour_typed_matches_considered.fetch_add(1, memory_order_relaxed);
                                typed_constraints.push_back(move(constraint));
                            };
                            auto make_contact_locus = [&](Vec2 normal, double rhs) {
                                return ContactLocus::line(normal, rhs);
                            };
                            auto line_origin_bounds = [&](Vec2 normal, double rhs, double tangent_lo,
                                                          double tangent_hi, double slack) {
                                const Vec2 tangent = perp_left(normal);
                                const double normal_lo = rhs - slack, normal_hi = rhs + slack;
                                const double tangent_lo2 = tangent_lo - slack,
                                             tangent_hi2 = tangent_hi + slack;
                                Vec2 lo{1e300, 1e300}, hi{-1e300, -1e300};
                                for (double nv : {normal_lo, normal_hi})
                                    for (double tv : {tangent_lo2, tangent_hi2}) {
                                        const Vec2 origin = normal * nv + tangent * tv;
                                        lo.x = min(lo.x, origin.x);
                                        lo.y = min(lo.y, origin.y);
                                        hi.x = max(hi.x, origin.x);
                                        hi.y = max(hi.y, origin.y);
                                    }
                                return pair<Vec2, Vec2>{lo, hi};
                            };
                            // Moving arc/circle against a target line segment.
                            if (moving_contacts && !anchors.empty()) {
                                for (const auto& moving_contact : moving_contacts->primitives) {
                                    if (holds_alternative<LineContact>(moving_contact))
                                        continue;
                                    const ContactPrimitive moved =
                                        transform_contact(moving_contact, c, s, Vec2{});
                                    const double mslack = primitive_slack(moved);
                                    if (const auto* circle = std::get_if<CircleContact>(&moved)) {
                                        const int side = circle->side >= 0 ? 1 : -1;
                                        const double radius = circle->radius + mslack;
                                        for (const auto* group_ptr : local_grouped_target_lines) {
                                            const auto& group = *group_ptr;
                                            const Vec2 normal = group.normal;
                                            const double rhs =
                                                group.distance - dot2(normal, circle->center) + side * radius;
                                            ContactLocus locus = make_contact_locus(normal, rhs);
                                            auto segments = group.segments;
                                            const double slack = max(mslack, 1e-6);
                                            auto valid = [=](Vec2 origin) {
                                                const Vec2 point =
                                                    origin + circle->center - normal * (side * radius);
                                                for (const auto& [a, b] : segments)
                                                    if (segment_contains(point, a, b, slack))
                                                        return true;
                                                return false;
                                            };
                                            const Vec2 tangent = perp_left(normal);
                                            const auto [origin_lo, origin_hi] = line_origin_bounds(
                                                normal, rhs, group.tangent_lo - dot2(tangent, circle->center),
                                                group.tangent_hi - dot2(tangent, circle->center), slack);
                                            add_constraint({move(locus), group.uid, 3, 1, group.lo, group.hi,
                                                            origin_lo, origin_hi, move(valid)});
                                        }
                                    } else if (const auto* arc = std::get_if<ArcContact>(&moved)) {
                                        const int side = arc->side >= 0 ? 1 : -1;
                                        const double radius = arc->radius + mslack;
                                        const double angular_slack =
                                            max(1e-6, mslack / max(arc->radius, 1e-6));
                                        for (const auto* group_ptr : local_grouped_target_lines) {
                                            const auto& group = *group_ptr;
                                            const Vec2 normal = group.normal;
                                            const Vec2 local_radial =
                                                unrotate_vec2(normal * (-static_cast<double>(side)), c, s);
                                            const double local_angle = atan2(local_radial.y, local_radial.x);
                                            if (!angle_on_arc(local_angle, *arc, angular_slack))
                                                continue;
                                            const double rhs =
                                                group.distance - dot2(normal, arc->center) + side * radius;
                                            ContactLocus locus = make_contact_locus(normal, rhs);
                                            auto segments = group.segments;
                                            const double slack = max(mslack, 1e-6);
                                            auto valid = [=](Vec2 origin) {
                                                const Vec2 point =
                                                    origin + arc->center - normal * (side * radius);
                                                for (const auto& [a, b] : segments)
                                                    if (segment_contains(point, a, b, slack))
                                                        return true;
                                                return false;
                                            };
                                            const Vec2 tangent = perp_left(normal);
                                            const auto [origin_lo, origin_hi] = line_origin_bounds(
                                                normal, rhs, group.tangent_lo - dot2(tangent, arc->center),
                                                group.tangent_hi - dot2(tangent, arc->center), slack);
                                            add_constraint({move(locus), group.uid, 2, 1, group.lo, group.hi,
                                                            origin_lo, origin_hi, move(valid)});
                                        }
                                    }
                                }
                            }
                            // Moving line against a target arc/circle primitive.
                            for (const auto& side : sides) {
                                const Vec2 normal = side.normal;
                                for (const auto* target_ptr : local_typed_targets) {
                                    const auto& target = *target_ptr;
                                    if (const auto* arc = std::get_if<ArcContact>(&target.primitive)) {
                                        const int target_side = arc->side >= 0 ? 1 : -1;
                                        const double tslack = primitive_slack(target.primitive);
                                        const double radius = arc->radius + tslack;
                                        const Vec2 radial = normal * (-static_cast<double>(target_side));
                                        const double angle = atan2(radial.y, radial.x);
                                        const double angular_slack =
                                            max(1e-6, tslack / max(arc->radius, 1e-6));
                                        if (!angle_on_arc(angle, *arc, angular_slack))
                                            continue;
                                        const Vec2 point = arc->center + radial * radius;
                                        const double rhs = dot2(normal, point) - dot2(normal, side.a);
                                        ContactLocus locus = make_contact_locus(normal, rhs);
                                        Vec2 a = side.a, b = side.b;
                                        const double slack = max(tslack, 1e-6);
                                        auto valid = [=](Vec2 origin) {
                                            return segment_contains(point, a + origin, b + origin, slack);
                                        };
                                        const Vec2 tangent = perp_left(normal);
                                        const auto [origin_lo, origin_hi] = line_origin_bounds(
                                            normal, rhs,
                                            min(dot2(tangent, point - a), dot2(tangent, point - b)),
                                            max(dot2(tangent, point - a), dot2(tangent, point - b)), slack);
                                        add_constraint({move(locus), target.target_uid, 1, 2,
                                                        target.bounds_lo, target.bounds_hi, origin_lo,
                                                        origin_hi, move(valid)});
                                    } else if (const auto* circle =
                                                   std::get_if<CircleContact>(&target.primitive)) {
                                        const int target_side = circle->side >= 0 ? 1 : -1;
                                        const double tslack = primitive_slack(target.primitive);
                                        const double radius = circle->radius + tslack;
                                        const Vec2 radial = normal * (-static_cast<double>(target_side));
                                        const Vec2 point = circle->center + radial * radius;
                                        const double rhs = dot2(normal, point) - dot2(normal, side.a);
                                        ContactLocus locus = make_contact_locus(normal, rhs);
                                        Vec2 a = side.a, b = side.b;
                                        const double slack = max(tslack, 1e-6);
                                        auto valid = [=](Vec2 origin) {
                                            return segment_contains(point, a + origin, b + origin, slack);
                                        };
                                        const Vec2 tangent = perp_left(normal);
                                        const auto [origin_lo, origin_hi] = line_origin_bounds(
                                            normal, rhs,
                                            min(dot2(tangent, point - a), dot2(tangent, point - b)),
                                            max(dot2(tangent, point - a), dot2(tangent, point - b)), slack);
                                        add_constraint({move(locus), target.target_uid, 1, 3,
                                                        target.bounds_lo, target.bounds_hi, origin_lo,
                                                        origin_hi, move(valid)});
                                    }
                                }
                            }
                            // Moving arc/circle against target arc/circle.  The
                            // relative-centre distance is a circle locus for the
                            // translation origin; side signs select external versus
                            // internal tangency.
                            if (moving_contacts)
                                for (const auto& moving_contact : moving_contacts->primitives) {
                                    if (holds_alternative<LineContact>(moving_contact))
                                        continue;
                                    const ContactPrimitive moved =
                                        transform_contact(moving_contact, c, s, Vec2{});
                                    for (const auto* target_ptr : local_typed_targets) {
                                        const auto& target = *target_ptr;
                                        const int moving_type = holds_alternative<ArcContact>(moved) ? 2 : 3;
                                        const int target_type =
                                            holds_alternative<ArcContact>(target.primitive) ? 2 : 3;
                                        Vec2 moving_center{}, target_center{};
                                        double moving_radius = 0, target_radius = 0;
                                        int moving_side = 1, target_side = 1;
                                        const ArcContact* moving_arc = std::get_if<ArcContact>(&moved);
                                        const CircleContact* moving_circle =
                                            std::get_if<CircleContact>(&moved);
                                        const ArcContact* target_arc =
                                            std::get_if<ArcContact>(&target.primitive);
                                        const CircleContact* target_circle =
                                            std::get_if<CircleContact>(&target.primitive);
                                        if (moving_arc) {
                                            moving_center = moving_arc->center;
                                            moving_radius = moving_arc->radius;
                                            moving_side = moving_arc->side >= 0 ? 1 : -1;
                                        } else if (moving_circle) {
                                            moving_center = moving_circle->center;
                                            moving_radius = moving_circle->radius;
                                            moving_side = moving_circle->side >= 0 ? 1 : -1;
                                        } else
                                            continue;
                                        if (target_arc) {
                                            target_center = target_arc->center;
                                            target_radius = target_arc->radius;
                                            target_side = target_arc->side >= 0 ? 1 : -1;
                                        } else if (target_circle) {
                                            target_center = target_circle->center;
                                            target_radius = target_circle->radius;
                                            target_side = target_circle->side >= 0 ? 1 : -1;
                                        } else
                                            continue;
                                        const double mslack = primitive_slack(moved);
                                        const double tslack = primitive_slack(target.primitive);
                                        if (moving_arc && target_arc) {
                                            const double normal_angular_slack =
                                                max(1e-6, max(mslack / max(moving_arc->radius, 1e-6),
                                                              tslack / max(target_arc->radius, 1e-6)));
                                            if (!arc_normal_spans_can_oppose(*moving_arc, *target_arc,
                                                                             normal_angular_slack)) {
                                                contour_typed_arc_arc_normal_rejected.fetch_add(
                                                    1, memory_order_relaxed);
                                                continue;
                                            }
                                        }
                                        moving_radius += mslack;
                                        target_radius += tslack;
                                        const bool same_side = moving_side == target_side;
                                        const double signed_radius =
                                            moving_radius + (same_side ? target_radius : -target_radius);
                                        const double expected = fabs(signed_radius);
                                        if (expected <= geometric_epsilon)
                                            continue;
                                        ContactLocus locus =
                                            ContactLocus::circle(target_center - moving_center, expected);
                                        const double moving_angular_slack =
                                            max(1e-6, mslack / max(moving_radius, 1e-6));
                                        const double target_angular_slack =
                                            max(1e-6, tslack / max(target_radius, 1e-6));
                                        auto valid = [=](Vec2 origin) {
                                            const Vec2 cm = origin + moving_center;
                                            const Vec2 delta = cm - target_center;
                                            const double distance = len2(delta);
                                            if (fabs(distance - expected) >
                                                max(1e-5, 1e-7 * max(1.0, expected)))
                                                return false;
                                            const Vec2 moving_radial = (target_center - cm) / signed_radius;
                                            if (moving_arc) {
                                                const Vec2 local = unrotate_vec2(moving_radial, c, s);
                                                if (!angle_on_arc(atan2(local.y, local.x), *moving_arc,
                                                                  moving_angular_slack))
                                                    return false;
                                            }
                                            const Vec2 point = cm + moving_radial * moving_radius;
                                            const Vec2 target_radial = point - target_center;
                                            if (target_arc) {
                                                if (len2(target_radial) <= geometric_epsilon)
                                                    return false;
                                                if (!angle_on_arc(atan2(target_radial.y, target_radial.x),
                                                                  *target_arc, target_angular_slack))
                                                    return false;
                                            }
                                            return true;
                                        };
                                        const double origin_slack = expected + max(1e-5, contact_tol);
                                        const Vec2 origin_lo =
                                            locus.center - Vec2{origin_slack, origin_slack};
                                        const Vec2 origin_hi =
                                            locus.center + Vec2{origin_slack, origin_slack};
                                        add_constraint({move(locus), target.target_uid, moving_type,
                                                        target_type, target.bounds_lo, target.bounds_hi,
                                                        origin_lo, origin_hi, move(valid)});
                                    }
                                }
                            auto bump_typed_pair = [&](const TypedConstraint& first,
                                                       const TypedConstraint& second) {
                                auto has = [&](int moving_type, int target_type) {
                                    return (first.moving_type == moving_type &&
                                            first.target_type == target_type) ||
                                           (second.moving_type == moving_type &&
                                            second.target_type == target_type);
                                };
                                if (has(1, 2))
                                    contour_typed_line_arc.fetch_add(1, memory_order_relaxed);
                                else if (has(2, 1))
                                    contour_typed_arc_line.fetch_add(1, memory_order_relaxed);
                                else if (has(2, 2))
                                    contour_typed_arc_arc.fetch_add(1, memory_order_relaxed);
                                else if (has(3, 1) || has(1, 3))
                                    contour_typed_circle_line.fetch_add(1, memory_order_relaxed);
                                else if (has(3, 2) || has(2, 3))
                                    contour_typed_circle_arc.fetch_add(1, memory_order_relaxed);
                                else if (has(3, 3))
                                    contour_typed_circle_circle.fetch_add(1, memory_order_relaxed);
                            };
                            contour_typed_constraints_total.fetch_add(typed_constraints.size(),
                                                                      memory_order_relaxed);
                            if (!typed_constraints.empty()) {
                                contour_typed_yaws_with_constraints.fetch_add(1, memory_order_relaxed);
                                uint64_t previous_constraints_max =
                                    contour_typed_constraints_max.load(memory_order_relaxed);
                                while (previous_constraints_max < typed_constraints.size() &&
                                       !contour_typed_constraints_max.compare_exchange_weak(
                                           previous_constraints_max, typed_constraints.size(),
                                           memory_order_relaxed)) {
                                }
                            }
                            const double move_width = move_hi.x - move_lo.x;
                            const double move_height = move_hi.y - move_lo.y;
                            const double move_diagonal = hypot(move_width, move_height);
                            // Both target contact points must lie on the moving
                            // footprint, so their separation cannot exceed its
                            // diameter, and their axis differences cannot exceed
                            // the moved bounding box.  Fitted-feature error and
                            // contact tolerance only widen these necessary
                            // conditions; they never prune a geometrically possible
                            // two-contact pose.
                            const double contact_reach = move_diagonal + 2.0 * contact_tol + 20.0;
                            size_t typed_pairs_since_stop = 0;
                            uint64_t typed_pair_checks_this_yaw = 0;
                            for (size_t i = 0; i < typed_constraints.size(); ++i) {
                                for (size_t j = i + 1; j < typed_constraints.size(); ++j) {
                                    if (typed_constraints[i].target_uid == typed_constraints[j].target_uid)
                                        continue;
                                    if ((++typed_pairs_since_stop & 255) == 0 && stop())
                                        return;
                                    const auto& first = typed_constraints[i];
                                    const auto& second = typed_constraints[j];
                                    if (first.locus.kind == ContactLocus::Kind::Line &&
                                        second.locus.kind == ContactLocus::Kind::Line &&
                                        fabs(cross2(first.locus.normal, second.locus.normal)) < 1e-9)
                                        continue;
                                    if (first.locus.kind == ContactLocus::Kind::Circle &&
                                        second.locus.kind == ContactLocus::Kind::Circle &&
                                        dist2(first.locus.center, second.locus.center) <= 1e-9 &&
                                        fabs(first.locus.radius - second.locus.radius) <= 1e-9)
                                        continue;
                                    const double dx = max({0.0, first.target_lo.x - second.target_hi.x,
                                                           second.target_lo.x - first.target_hi.x});
                                    const double dy = max({0.0, first.target_lo.y - second.target_hi.y,
                                                           second.target_lo.y - first.target_hi.y});
                                    if (hypot(dx, dy) > contact_reach ||
                                        dx > move_width + 2.0 * contact_tol + 20.0 ||
                                        dy > move_height + 2.0 * contact_tol + 20.0 ||
                                        first.origin_lo.x > second.origin_hi.x + 1e-6 ||
                                        second.origin_lo.x > first.origin_hi.x + 1e-6 ||
                                        first.origin_lo.y > second.origin_hi.y + 1e-6 ||
                                        second.origin_lo.y > first.origin_hi.y + 1e-6) {
                                        contour_typed_pairs_spatially_rejected.fetch_add(
                                            1, memory_order_relaxed);
                                        continue;
                                    }
                                    contour_typed_pairs_considered.fetch_add(1, memory_order_relaxed);
                                    ++typed_pair_checks_this_yaw;
                                    contour_typed_pair_checks_total.fetch_add(1, memory_order_relaxed);
                                    ++match_count;
                                    bump_typed_pair(typed_constraints[i], typed_constraints[j]);
                                    auto origins = solve_contact_loci(typed_constraints[i].locus,
                                                                      typed_constraints[j].locus);
                                    for (Vec2 origin : origins) {
                                        if (!isfinite(origin.x) || !isfinite(origin.y))
                                            continue;
                                        if (!typed_constraints[i].valid(origin) ||
                                            !typed_constraints[j].valid(origin))
                                            continue;
                                        contour_typed_origins_emitted.fetch_add(1, memory_order_relaxed);
                                        add_pose(origin, nullopt, 0, 0);
                                    }
                                }
                            }
                            if (typed_pair_checks_this_yaw) {
                                uint64_t previous_pairs_max =
                                    contour_typed_pair_checks_max.load(memory_order_relaxed);
                                while (previous_pairs_max < typed_pair_checks_this_yaw &&
                                       !contour_typed_pair_checks_max.compare_exchange_weak(
                                           previous_pairs_max, typed_pair_checks_this_yaw,
                                           memory_order_relaxed)) {
                                }
                            }
                        }
                        if (!resume_pairs && !feasible_origin) {
                            if (diagnostics)
                                diagnostics->bump(PlacementRejectReason::YawNoFeasibleOrigin);
                            remember_empty();
                        }
                    }
                }
            }
        }
    };
    generate_phase(cursor || geometric_packing ? -1 : phase);
    if (cursor)
        cursor->finished = !paused;
    if (!cursor && !exact_only && fixed_support_fallback && phase == 0 && candidates.empty() && !stop())
        generate_phase(1);
    return candidates;
}

Json Model::encode(const Layout& layout) const {
    Json items(Json::Array{});
    for (const auto& t : layout) {
        Json points(Json::Array{});
        for (Vec2 q : t.poly().outer)
            points.push_back(Json::Array{q.x, q.y});
        Json entry = Json::Object{{"type_id", input.parts[t.type].id},
                                  {"outer_mm", move(points)},
                                  {"z_mm", t.z},
                                  {"height_mm", t.height}};
        if (t.poly().curve)
            entry["curve_profile"] = curve_profile_to_json(*t.poly().curve);
        if (!t.poly().holes.empty()) {
            Json holes(Json::Array{});
            for (const auto& ring : t.poly().holes) {
                Json vertices(Json::Array{});
                for (Vec2 q : ring)
                    vertices.a().emplace_back(Json::Array{q.x, q.y});
                holes.push_back(move(vertices));
            }
            entry["holes_mm"] = move(holes);
        }
        if (t.third_gap)
            entry["third_face_gap_mm"] = *t.third_gap;
        if (t.has_profile_pose) {
            entry["form_index"] = static_cast<int64_t>(t.profile_form_index);
            entry["rotation_deg"] = atan2(t.profile_s, t.profile_c) * 180.0 / PI;
            entry["position_mm"] = Json::Array{t.profile_origin.x, t.profile_origin.y, t.z};
        }
        if (rank_wide_contacts) {
            entry["preferred_side_contacts"] = t.preferred_side_contacts;
            entry["side_overlap_score"] = t.side_overlap_score;
        }
        items.push_back(move(entry));
    }
    return items;
}

Tile Model::decode_tile(const Json& item) const {
    auto type = find_if(input.parts.begin(), input.parts.end(),
                        [&](const PartType& p) { return p.id == item.at("type_id").s(); });
    if (type == input.parts.end())
        throw runtime_error("CHECKPOINT: unknown face-tiling type");
    Poly poly;
    if (item.at("curve_profile").is_obj()) {
        curve_geom::Profile profile;
        string why;
        if (!curve_profile_from_json(item.at("curve_profile"), profile, why))
            throw runtime_error("CHECKPOINT: invalid curve profile: " + why);
        poly = make_poly_from_curve(profile, g_curve_mesh_tolerance_mm);
    } else {
        // Legacy checkpoints stored only a derived point outline. Rebuild
        // the curve model as explicit line edges.
        vector<Vec2> outer = read_points(item.at("outer_mm"), "checkpoint outline");
        ensure_winding(outer, true);
        vector<vector<Vec2>> holes;
        for (const auto& ring : item.at("holes_mm").a()) {
            auto hole = read_points(ring, "checkpoint hole");
            ensure_winding(hole, false);
            holes.push_back(move(hole));
        }
        auto profile = curve_geom::profile_from_point_rings(outer, holes);
        curve_geom::normalize_profile_winding(profile);
        poly = make_poly_from_curve(profile, g_curve_mesh_tolerance_mm);
    }
    Tile tile{static_cast<size_t>(type - input.parts.begin()),
              move(poly),
              item.at("z_mm").n(0),
              item.at("height_mm").n(layered ? -1 : thickness),
              item.at("third_face_gap_mm").is_num() ? optional<double>(item.at("third_face_gap_mm").n())
                                                    : nullopt,
              static_cast<int>(item.at("preferred_side_contacts").n(0)),
              item.at("side_overlap_score").n(0)};
    tile.exact_key = make_shared<const HashedTileKey>(tile_key(tile, tile.poly()));
    return tile;
}

Layout Model::decode(const Json& j) const {
    if (!j.is_arr())
        throw runtime_error("CHECKPOINT: invalid face-tiling layout");
    Layout layout;
    for (const auto& item : j.a()) {
        Tile tile = decode_tile(item);
        if (tile.height <= 0 || !fits(tile, layout))
            throw runtime_error("CHECKPOINT: invalid face-tiling placement");
        layout.push_back(move(tile));
    }
    return layout;
}

} // namespace face_tiling

#include "face/face_localization.hpp"
