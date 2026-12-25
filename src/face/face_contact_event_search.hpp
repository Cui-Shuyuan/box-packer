#pragma once

// Included inside Model. Only the nominal single-type cursor uses this backend.
vector<Tile> face_first_floor_placements(size_t type, WorkerProfile* profile,
                                         PlacementDiagnostics* diagnostics) const {
    // The minimum caliper width gives a necessary condition for occupying
    // the narrow strip as a whole. This is a representative policy for the
    // empty search floor, not an exclusion proof for poses that straddle it.
    const auto strip_wide_enough = [&](double gap) {
        if (gap <= geometric_epsilon)
            return false;
        for (size_t other = 0; other < shapes.size(); ++other) {
            if (other == type && input.parts[other].quantity == 1)
                continue;
            for (const auto& form : shapes[other]) {
                if (!height_ok(form.height))
                    continue;
                if (any_of(form.local_cover.begin(), form.local_cover.end(), [&](const auto& box) {
                        return min(box.hi.x - box.lo.x, box.hi.y - box.lo.y) >
                               gap + 2 * cavity_filter::margin;
                    }))
                    continue;
                const auto& hull = form.support_hull;
                for (size_t i = 0; i < hull.size(); ++i) {
                    const Vec2 edge = hull[(i + 1) % hull.size()] - hull[i];
                    const double length = len2(edge);
                    if (length <= geometric_epsilon)
                        continue;
                    const Vec2 normal = perp_left(edge) / length;
                    double lo = numeric_limits<double>::infinity(), hi = -lo;
                    for (const auto point : hull) {
                        const double projection = dot2(normal, point);
                        lo = min(lo, projection);
                        hi = max(hi, projection);
                        if (hi - lo > gap)
                            break;
                    }
                    if (hi - lo <= gap)
                        return true;
                }
            }
        }
        return false;
    };

    vector<Tile> candidates;
    for (size_t fi = 0; fi < shapes[type].size(); ++fi) {
        const auto& form = shapes[type][fi];
        if (!height_ok(form.height))
            continue;
        if (!form.contact_faces || !form.contour_features)
            return {};
        const LineContact* primary = nullptr;
        double longest = 0.;
        for (const auto& primitive : form.contact_faces->lateral) {
            if (const auto* line = get_if<LineContact>(&primitive)) {
                const double length = len2(line->p1 - line->p0);
                if (length > longest) {
                    primary = line;
                    longest = length;
                }
            }
        }
        if (!primary)
            return {};
        const size_t before = candidates.size();
        // The endpoints along a wall leave room at opposite ends of the box.
        // On a fixed floor, the half-turn about Z changes the area supported
        // by the fitted outline below, so check the opposite wall as well.
        for (const Vec2 normal : {Vec2{0, 1}, Vec2{1, 0}, Vec2{0, -1}, Vec2{-1, 0}}) {
            if (fixed_floor_support.empty() && normal.x + normal.y < 0.)
                continue;
            const Vec2 tangent = perp_right(normal);
            const double span = normal.y ? depth : width;
            const double wall_position = normal.x + normal.y > 0. ? span : 0.;
            const double wall_start = min(0., dot2(tangent, {width, depth}));
            const double wall_end = max(0., dot2(tangent, {width, depth}));
            const auto turn = contact_events::align(primary->normal, normal);
            const Poly rotated = rotate(form.poly, turn.c, turn.s);
            double n_lo = numeric_limits<double>::infinity(), n_hi = -n_lo;
            double t_lo = n_lo, t_hi = n_hi;
            for (const auto point : rotated.outer) {
                const double n = dot2(normal, point), t = dot2(tangent, point);
                n_lo = min(n_lo, n);
                n_hi = max(n_hi, n);
                t_lo = min(t_lo, t);
                t_hi = max(t_hi, t);
            }
            if (abs(n_hi - dot2(normal, turn.apply(primary->p0))) > geometric_epsilon)
                continue;
            const double narrow_gap = span - (n_hi - n_lo);
            const double low = wall_start - t_lo, high = wall_end - t_hi;
            if (narrow_gap < -geometric_epsilon || strip_wide_enough(narrow_gap + geometric_epsilon) ||
                !strip_wide_enough(high - low))
                continue;
            for (const double endpoint : {low, high}) {
                const Vec2 origin = normal * (wall_position - n_hi) + tangent * endpoint;
                Poly placed = translate_poly(rotated, origin);
                Tile tile(type, move(placed), 0., form.height);
                tile.has_profile_pose = true;
                tile.profile_form_index = fi;
                tile.profile_c = turn.c;
                tile.profile_s = turn.s;
                tile.profile_origin = origin;
                tile.preferred_side_contacts = 2;
                if (!fits(tile, {}, true, profile, diagnostics))
                    return {};
                candidates.push_back(move(tile));
            }
        }
        if (candidates.size() == before)
            return {};
    }
    return candidates;
}

static void catalog_key_mix(vector<uint64_t>& key, uint64_t value) {
    key.push_back(value);
}
static void catalog_key_double(vector<uint64_t>& key, double value) {
    key.push_back(bit_cast<uint64_t>(value));
}
static void catalog_key_primitive(vector<uint64_t>& key, const ContactPrimitive& primitive) {
    visit(
        [&](const auto& contact) {
            using T = decay_t<decltype(contact)>;
            if constexpr (is_same_v<T, LineContact>) {
                key.push_back(1);
                catalog_key_double(key, contact.p0.x);
                catalog_key_double(key, contact.p0.y);
                catalog_key_double(key, contact.p1.x);
                catalog_key_double(key, contact.p1.y);
                catalog_key_double(key, contact.normal.x);
                catalog_key_double(key, contact.normal.y);
                catalog_key_double(key, contact.offset);
                catalog_key_double(key, contact.max_error);
            } else if constexpr (is_same_v<T, ArcContact>) {
                key.push_back(2);
                catalog_key_double(key, contact.center.x);
                catalog_key_double(key, contact.center.y);
                catalog_key_double(key, contact.radius);
                catalog_key_double(key, contact.start_angle);
                catalog_key_double(key, contact.end_angle);
                catalog_key_double(key, contact.sweep);
                catalog_key_double(key, contact.max_error);
                key.push_back(contact.ccw ? 1u : 0u);
                key.push_back(static_cast<uint64_t>(static_cast<int64_t>(contact.side)));
            } else {
                key.push_back(3);
                catalog_key_double(key, contact.center.x);
                catalog_key_double(key, contact.center.y);
                catalog_key_double(key, contact.radius);
                catalog_key_double(key, contact.max_error);
                key.push_back(static_cast<uint64_t>(static_cast<int64_t>(contact.side)));
            }
        },
        primitive);
}
static vector<uint64_t> contact_catalog_key(const vector<ContactPrimitive>& moving,
                                            const vector<ContactPrimitive>& fixed, bool axis_aligned_box) {
    vector<uint64_t> key;
    key.reserve(2 + (moving.size() + fixed.size()) * 10 + 1);
    key.push_back(moving.size());
    key.push_back(fixed.size());
    key.push_back(axis_aligned_box ? 1u : 0u);
    for (const auto& primitive : moving)
        catalog_key_primitive(key, primitive);
    for (const auto& primitive : fixed)
        catalog_key_primitive(key, primitive);
    return key;
}

vector<Tile> placements_from_contact_events(const Layout& prior, uint64_t& equations,
                                            chrono::steady_clock::time_point deadline, bool* interrupted,
                                            const atomic<bool>* canceled, PlacementCursor& cursor,
                                            WorkerProfile* profile, PlacementDiagnostics* diagnostics,
                                            bool force_support_candidates = false) const {
    const bool floating_mode = floating_candidates && !force_support_candidates;
    vector<Tile> candidates;
    unordered_set<uint64_t> accepted_pose_keys;
    if (cursor.finished)
        return candidates;
    ProfileScope candidate_generation_scope(profile, ProfilePhase::candidate_generation);
    if (cursor.started)
        floating_catalog_resumes.fetch_add(1, memory_order_relaxed);
    // Snapshot the restart position before advancing the live cursor.
    const bool has_resume = cursor.positioned;
    const auto resume_after = cursor.after;
    const size_t slot = cursor.after[0];
    const size_t type = lazy_type_order[slot];
    const bool axis_aligned_box = is_box_type(type);
    if (use_contact_groups && root_face_first && prior.empty() && !cursor.started && !axis_aligned_box &&
        !(canceled && canceled->load(memory_order_relaxed)) && chrono::steady_clock::now() < deadline) {
        candidates = face_first_floor_placements(type, profile, diagnostics);
        if (!candidates.empty()) {
            cursor.started = true;
            cursor.finished = true;
            root_face_first_poses.fetch_add(candidates.size(), memory_order_relaxed);
            contact_event_candidates.fetch_add(candidates.size(), memory_order_relaxed);
            if (diagnostics)
                for (const auto& tile : candidates) {
                    diagnostics->set_form(tile.profile_form_index);
                    diagnostics->bump(PlacementRejectReason::CandidateAccepted);
                }
            return candidates;
        }
    }
    cursor.started = true;
    cursor.at_type_start = false;
    if (use_contact_groups && !cursor.contact_group_workspace)
        cursor.contact_group_workspace = make_shared<contact_groups::Workspace>();
    auto* groups = cursor.contact_group_workspace.get();
    struct ContactWork {
        const Model& model;
        uint64_t proposals = 0, blocked = 0, fit_checks = 0, fit_reuses = 0, paths_blocked = 0;
        ~ContactWork() {
            model.contact_pose_proposals.fetch_add(proposals, memory_order_relaxed);
            model.contact_pose_screened.fetch_add(blocked, memory_order_relaxed);
            model.contact_pose_fits.fetch_add(fit_checks, memory_order_relaxed);
            model.contact_pose_fit_reuses.fetch_add(fit_reuses, memory_order_relaxed);
            model.contact_path_collision_prunes.fetch_add(paths_blocked, memory_order_relaxed);
        }
    } work{*this};
    set<TileKey> emitted;
    const auto stop = [&] {
        const bool canceled_now = canceled && canceled->load(memory_order_relaxed);
        const bool deadline_now = chrono::steady_clock::now() >= deadline;
        if (canceled_now || deadline_now || (lazy_batch && candidates.size() >= lazy_batch)) {
            if (interrupted)
                *interrupted = true;
            return true;
        }
        return false;
    };

    // A fixed feature is identified by its instance and primitive ordinal in
    // this ordered list, including the individual container walls.
    vector<WorldTypedContact> fixed_features;
    vector<size_t> fixed_feature_ids;
    vector<vector<contact_paths::Window>> occupied;
    {
        ProfileScope exposure_scope(profile, ProfilePhase::feature_exposure);
        for (const auto& wall : walls) {
            fixed_feature_ids.push_back(fixed_features.size());
            fixed_features.push_back({LineContact{wall.a, wall.b, wall.normal,
                                                  wall.physical_wall_offset.value_or(wall.offset), 0.},
                                      wall.z, wall.top});
        }
        for (size_t index = 0; index < prior.size(); ++index) {
            const auto& tile = prior[index];
            auto contacts = target_contact_primitives(tile);
            if (contacts.empty()) {
                for (const auto& side : target_anchor_faces(tile, false))
                    contacts.emplace_back(LineContact{side.a, side.b, side.normal, side.offset, 0.});
            }
            // Placement transforms can make two fitted centers coincide in
            // world coordinates. Group the receiver IDs in that frame.
            for (const auto id : contact_groups::feature_ids(contacts))
                fixed_feature_ids.push_back(fixed_features.size() + id);
            for (auto& contact : contacts) {
                const auto [lo, hi] = contact_primitive_bounds(contact);
                fixed_features.push_back(
                    {move(contact), tile.z, tile.top(), fixed_features.size(), lo, hi, index});
            }
        }
        if (groups)
            for (const auto& placed : prior) {
                auto rectangles = cavity_filter::local_rectangles(placed.poly(), false);
                for (auto& box : rectangles)
                    box = box.padded(-cavity_filter::margin);
                erase_if(rectangles, [](const auto& box) { return box.empty(); });
                occupied.push_back(move(rectangles));
            }
    }

    // Conservative rail prefilter.  Inner rectangles are wholly contained in
    // each real polygon, so an interval proved blocked with them is certainly
    // blocked for the exact polygons.  The test never skips a possibly free
    // translation; it only avoids exact span construction when every point on
    // the requested rail is covered.
    const auto rect_blocked_interval = [](const cavity_filter::Window& forbidden,
                                          const Slide& slide) -> optional<Interval> {
        constexpr double guard = 2e-6;
        Interval range{slide.range.first, slide.range.second};
        const auto clip_axis = [&](double low, double high, double start, double rate) {
            if (rate == 0.)
                return start > low && start < high;
            double lo = (low - start) / rate, hi = (high - start) / rate;
            if (lo > hi)
                swap(lo, hi);
            range.first = max(range.first, lo + guard);
            range.second = min(range.second, hi - guard);
            return range.first <= range.second;
        };
        if (!clip_axis(forbidden.lo.x, forbidden.hi.x, slide.offset.x, slide.direction.x) ||
            !clip_axis(forbidden.lo.y, forbidden.hi.y, slide.offset.y, slide.direction.y))
            return nullopt;
        return range;
    };
    const auto inner_cover_proves_blocked = [&](const vector<cavity_filter::Window>& moving_cover,
                                                const Slide& slide, double z, double height) {
        if (prior.empty() || moving_cover.empty())
            return false;
        inner_cover_slide_checks.fetch_add(1, memory_order_relaxed);
        vector<Interval> blocked;
        blocked.reserve(32);
        for (size_t q = 0; q < prior.size(); ++q) {
            if (min(z + height, prior[q].top()) - max(z, prior[q].z) <= geometric_epsilon)
                continue;
            bool covers_rail = false;
            cavity_filter::visit_forbidden(occupied[q], moving_cover, [&](auto window) {
                const auto banned = rect_blocked_interval(window, slide);
                if (!banned)
                    return false;
                covers_rail = banned->first <= slide.range.first && banned->second >= slide.range.second;
                if (covers_rail)
                    return true;
                blocked.push_back(*banned);
                return false;
            });
            if (covers_rail) {
                inner_cover_slide_prunes.fetch_add(1, memory_order_relaxed);
                return true;
            }
        }
        if (blocked.empty())
            return false;
        auto merged = sweep::merge(move(blocked), true);
        for (const auto& [lo, hi] : merged)
            if (lo <= slide.range.first && hi >= slide.range.second) {
                inner_cover_slide_prunes.fetch_add(1, memory_order_relaxed);
                return true;
            }
        return false;
    };

    const auto publish_finished = [&](auto ready) {
        for (auto it = groups->fallbacks.begin(); it != groups->fallbacks.end();) {
            const auto surface = it->first;
            if (!ready(surface.first, surface.second)) {
                ++it;
                continue;
            }
            auto& [key, entry] = it->second;
            if (!groups->resolved_supports.contains(surface)) {
                const auto previous = groups->groups.find(key);
                if (previous == groups->groups.end() || entry.score < previous->second.score)
                    groups->groups.insert_or_assign(move(key), move(entry));
            }
            it = groups->fallbacks.erase(it);
        }
        const size_t emission_cap = floating_mode
                                        ? max<size_t>(1, lazy_batch ? min<size_t>(lazy_batch, 16) : 8)
                                        : numeric_limits<size_t>::max();
        size_t emitted_now = 0;
        while (!groups->groups.empty() && emitted_now < emission_cap) {
            auto best = groups->groups.end();
            for (auto it = groups->groups.begin(); it != groups->groups.end(); ++it) {
                if (!ready(get<0>(it->first), get<1>(it->first)))
                    continue;
                if (best == groups->groups.end()) {
                    best = it;
                    continue;
                }
                if (floating_mode) {
                    if (it->second.tile.z < best->second.tile.z - geometric_epsilon ||
                        (abs(it->second.tile.z - best->second.tile.z) <= geometric_epsilon &&
                         it->second.score < best->second.score))
                        best = it;
                } else if (it->second.score < best->second.score) {
                    best = it;
                }
            }
            if (best == groups->groups.end())
                break;
            auto entry = move(best->second);
            groups->groups.erase(best);
            TileKey key;
            {
                ProfileScope dedup_scope(profile, ProfilePhase::candidate_dedup);
                key = tile_key(entry.tile, entry.tile.poly());
                if (groups->emitted.contains(key))
                    continue;
                groups->emitted.insert(key);
            }
            entry.tile.exact_key = make_shared<const HashedTileKey>(move(key));
            if (get<0>(entry.score) == -1)
                contact_group_fallbacks.fetch_add(1, memory_order_relaxed);
            candidates.push_back(move(entry.tile));
            contact_event_candidates.fetch_add(1, memory_order_relaxed);
            ++emitted_now;
            if (diagnostics) {
                diagnostics->set_form(candidates.back().profile_form_index);
                diagnostics->bump(PlacementRejectReason::CandidateAccepted);
            }
        }
        contact_group_count.fetch_add(emitted_now, memory_order_relaxed);
    };

    // Coarse exclusive attribution for the contact-event backend. Nested
    // equation/pose scopes below carve out their own time from this phase.
    ProfileScope contact_work_scope(profile, ProfilePhase::contact_pairs);
    for (size_t fi = has_resume ? resume_after[1] : 0; fi < shapes[type].size(); ++fi) {
        const auto& form = shapes[type][fi];
        if (groups && form.covers_equivalent_flip)
            continue;
        const auto unprepared_cover = groups && form.local_cover.empty()
                                          ? cavity_filter::local_rectangles(form.poly, false)
                                          : vector<cavity_filter::Window>{};
        const auto& local_cover = form.local_cover.empty() ? unprepared_cover : form.local_cover;
        const auto fallback_hull =
            groups && form.support_hull.empty() ? convex_hull_vertices(form.poly.outer) : vector<Vec2>{};
        const auto& support_vertices = form.support_hull.empty() ? fallback_hull : form.support_hull;
        map<pair<double, double>, vector<cavity_filter::Window>> rotated_covers;
        const auto cover_at = [&](contact_events::Rotation turn) -> const vector<cavity_filter::Window>& {
            auto [entry, fresh] = rotated_covers.try_emplace({turn.c, turn.s});
            if (fresh)
                entry->second = cavity_filter::rotate_cover(local_cover, turn.c, turn.s);
            return entry->second;
        };
        if (diagnostics)
            diagnostics->set_form(fi);
        auto typed = feature_contact_primitives(form);
        vector<ContactPrimitive> rebuilt;
        if (form.contact_faces)
            rebuilt = form.contact_faces->lateral;
        else if (typed)
            rebuilt = typed->primitives;
        else
            for (const auto& side : anchor_faces(form.poly, false))
                rebuilt.emplace_back(LineContact{side.a, side.b, side.normal, side.offset, 0.});
        const auto& moving = rebuilt;
        const auto moving_ids = form.contact_faces
                                    ? form.contact_faces->lateral_ids
                                    : (groups ? contact_groups::feature_ids(moving) : vector<size_t>{});
        vector<Vec2> witnesses, interior_points;
        if (groups)
            for (const auto& box : local_cover) {
                const auto inner = box.padded(-2 * cavity_filter::margin);
                if (inner.empty())
                    continue;
                const Vec2 center = (inner.lo + inner.hi) * .5;
                if (witnesses.size() < 3)
                    witnesses.push_back(center);
                interior_points.push_back(center);
                // Large panels can cross an obstacle far from their centre.
                const Vec2 quarter = (inner.hi - inner.lo) * .25;
                if (interior_points.size() <= 16) {
                    interior_points.push_back(center - quarter);
                    interior_points.push_back(center + quarter);
                    interior_points.push_back(center + Vec2{quarter.x, -quarter.y});
                    interior_points.push_back(center + Vec2{-quarter.x, quarter.y});
                }
            }
        vector<double> levels{0.};
        if (floating_mode) {
            const double max_z = input.zmax - form.height;
            if (max_z >= -geometric_epsilon) {
                levels.clear();
                vector<pair<double, double>> supported_heights;
                for (const auto& tile : prior) {
                    const double top = tile.top();
                    if (top < -geometric_epsilon || top > max_z + geometric_epsilon)
                        continue;
                    const double area = (tile.hi.x - tile.lo.x) * (tile.hi.y - tile.lo.y);
                    auto found =
                        find_if(supported_heights.begin(), supported_heights.end(), [&](const auto& entry) {
                            return abs(entry.first - top) <= geometric_epsilon;
                        });
                    if (found == supported_heights.end())
                        supported_heights.emplace_back(top, area);
                    else
                        found->second += area;
                }
                stable_sort(supported_heights.begin(), supported_heights.end(),
                            [](const auto& a, const auto& b) {
                                if (abs(a.second - b.second) > geometric_epsilon)
                                    return a.second > b.second;
                                return a.first < b.first;
                            });
                // Bounded contact-feature probes: the densest support tops are
                // most useful; exact collision-free Z intervals are still
                // solved per accepted footprint below, so floating heights are
                // not restricted to this shortlist.
                levels.push_back(0.);
                for (const auto& [top, area] : supported_heights)
                    levels.push_back(clamp(top, 0., max(0., max_z)));
                levels.push_back(max(0., max_z));
            }
        } else {
            for (const auto& tile : prior) {
                if (accepts_top_contact(tile))
                    levels.push_back(tile.top());
                if (!groups && tile.z >= form.height)
                    levels.push_back(tile.z - form.height);
            }
        }
        if (!floating_mode) {
            sort(levels.begin(), levels.end());
            levels.erase(unique(levels.begin(), levels.end()), levels.end());
        } else {
            vector<double> ordered;
            for (double level : levels) {
                if (find_if(ordered.begin(), ordered.end(), [&](double other) {
                        return abs(level - other) <= geometric_epsilon;
                    }) == ordered.end())
                    ordered.push_back(level);
            }
            levels = move(ordered);
        }
        for (size_t zi = has_resume && resume_after[1] == fi ? resume_after[2] : 0; zi < levels.size();
             ++zi) {
            const double z = levels[zi];
            auto start = has_resume && resume_after[1] == fi && resume_after[2] == zi
                             ? array{resume_after[3], resume_after[4], resume_after[5]}
                             : array<size_t, 3>{};
            cursor.positioned = true;
            cursor.after = {slot, fi, zi, start[0], start[1], start[2]};
            if (groups && floating_mode) {
                // Floating generation may have accumulated representatives
                // from the previous z probe. Publish one bounded producer
                // batch and keep the remaining workspace for the continuation.
                publish_finished([](size_t, size_t) { return true; });
                if (!candidates.empty())
                    return candidates;
            }
            if (groups && !floating_mode) {
                // A support face can no longer acquire new representatives
                // once the cursor has moved past all heights that touch it.
                publish_finished([&](size_t form, size_t support) {
                    const double bottom = support ? prior[support - 1].top() : 0.;
                    return form < fi || (form == fi && bottom + 2 * geometric_epsilon < z);
                });
                if (!candidates.empty())
                    return candidates;
                if (diagnostics)
                    diagnostics->set_form(fi);
            }
            if ((at_floor_only[type] && z != 0.) || !height_ok(z + form.height))
                continue;
            vector<contact_paths::Window> support_bounds;
            const double minimum_support =
                groups && !floating_mode ? support_ratio * poly_area_abs(form.poly) : 0.;
            if (groups && z != 0. && !floating_mode) {
                for (const auto& lower : prior)
                    if (abs(z - lower.top()) <= geometric_epsilon &&
                        poly_area_abs(lower.poly()) + geometric_epsilon >= minimum_support)
                        support_bounds.push_back({lower.lo, lower.hi});
                if (support_bounds.empty())
                    continue;
            }
            if (stop())
                return candidates;

            vector<ContactPrimitive> fixed;
            vector<size_t> fixed_ids;
            vector<uint16_t> fixed_owners;
            {
                ProfileScope exposure_scope(profile, ProfilePhase::feature_exposure);
                for (size_t i = 0; i < fixed_features.size(); ++i) {
                    const auto& feature = fixed_features[i];
                    if (min(z + form.height, feature.top) - max(z, feature.z) <= geometric_epsilon)
                        continue;
                    if (feature.owner != numeric_limits<size_t>::max() &&
                        !target_primitive_is_exposed(feature.primitive, feature.owner, z, form.height, prior))
                        continue;
                    fixed.push_back(feature.primitive);
                    fixed_ids.push_back(fixed_feature_ids[i]);
                    fixed_owners.push_back(feature.owner == numeric_limits<size_t>::max()
                                               ? numeric_limits<uint16_t>::max()
                                               : static_cast<uint16_t>(feature.owner));
                }
            }
            // Catalog object reuse is keyed by the exact moving form and
            // ordered fixed-feature-id signature.  It never stands in for
            // executing the current (form,height) segment: collision
            // obstacles, support bounds and the branch cursor remain local to
            // that segment.  A cache hit therefore only avoids rebuilding the
            // immutable contact index.
            shared_ptr<const contact_events::Catalog> catalog_holder;
            if (floating_mode) {
                const auto catalog_key = contact_catalog_key(moving, fixed, axis_aligned_box);
                {
                    lock_guard lock(floating_catalog_cache_mutex);
                    auto found = floating_catalog_cache.find(catalog_key);
                    if (found != floating_catalog_cache.end()) {
                        catalog_holder = found->second;
                        floating_catalog_reuses.fetch_add(1, memory_order_relaxed);
                    }
                }
                if (!catalog_holder) {
                    const auto catalog_started = chrono::steady_clock::now();
                    auto built = make_shared<contact_events::Catalog>([&] {
                        ProfileScope catalog_scope(profile, ProfilePhase::contact_index);
                        return contact_events::Catalog(moving, fixed, axis_aligned_box);
                    }());
                    {
                        lock_guard lock(floating_catalog_cache_mutex);
                        if (floating_catalog_cache.size() >= floating_catalog_cache_capacity)
                            floating_catalog_cache.erase(floating_catalog_cache.begin());
                        auto [entry, fresh] = floating_catalog_cache.emplace(catalog_key, built);
                        catalog_holder = fresh ? built : entry->second;
                    }
                    floating_catalog_builds.fetch_add(1, memory_order_relaxed);
                    floating_catalog_ns.fetch_add(
                        static_cast<uint64_t>(chrono::duration_cast<chrono::nanoseconds>(
                                                  chrono::steady_clock::now() - catalog_started)
                                                  .count()),
                        memory_order_relaxed);
                }
            } else {
                catalog_holder = make_shared<contact_events::Catalog>([&] {
                    ProfileScope catalog_scope(profile, ProfilePhase::contact_index);
                    return contact_events::Catalog(moving, fixed, axis_aligned_box);
                }());
            }
            const auto& catalog = *catalog_holder;
            const auto& relations = catalog.relations;
            const size_t n = relations.size();
            vector<contact_paths::Window> blockers;
            if (groups)
                for (size_t i = 0; i < prior.size(); ++i)
                    if (min(z + form.height, prior[i].top()) - max(z, prior[i].z) > geometric_epsilon)
                        blockers.insert(blockers.end(), occupied[i].begin(), occupied[i].end());
            const contact_paths::InteriorBlockers interior(blockers, {width, depth});
            // Cache geometry only. The same pose can come from different
            // numbered contact pairs, which still need independent scoring.
            constexpr size_t fit_cache_limit = 4096;
            map<array<double, 4>, bool> fit_cache;
            const auto number = [&](const contact_events::Relation& r) -> contact_groups::Number {
                return {moving_ids[r.moving], fixed_ids[r.fixed], catalog.moving[r.moving].side,
                        catalog.fixed[r.fixed].side};
            };
            const auto gap = [&](const contact_events::Relation& r, contact_events::Rotation turn,
                                 Vec2 origin) {
                return contact_groups::gap(r, catalog.moving[r.moving], catalog.fixed[r.fixed], turn, origin);
            };
            array<const contact_events::Relation*, 3> active{};
            size_t active_count = 0;
            optional<size_t> expected_support;
            bool sliding = false;
            bool feasible_pose = false;
            const auto visit_support = [&](const Tile& tile, auto visit) {
                if (floating_mode) {
                    visit(0, 0.);
                    return;
                }
                if (z == 0.) {
                    visit(0, floor_support_area(tile.poly()));
                    return;
                }
                const double required = support_ratio * poly_area_abs(tile.poly());
                for (size_t i = 0; i < prior.size(); ++i) {
                    const auto& lower = prior[i];
                    if (abs(z - lower.top()) > geometric_epsilon ||
                        (expected_support && *expected_support != i + 1))
                        continue;
                    const double dx = min(tile.hi.x, lower.hi.x) - max(tile.lo.x, lower.lo.x);
                    const double dy = min(tile.hi.y, lower.hi.y) - max(tile.lo.y, lower.lo.y);
                    if (dx <= 0. || dy <= 0. || dx * dy + geometric_epsilon < required)
                        continue;
                    const bool complex = general_outline[type] || general_outline[lower.type];
                    const double area = complex ? sweep::shared_area(tile.poly(), lower.poly())
                                                : shared_area(tile.poly(), lower.poly());
                    if (area > geometric_epsilon && area + geometric_epsilon >= required)
                        visit(i + 1, area);
                }
            };
            const auto floating_height_reps = [&](const Poly& footprint, double height) -> vector<double> {
                const double max_z = input.zmax - height;
                if (max_z < -geometric_epsilon)
                    return {};
                vector<FloatingOpenInterval> blocked;
                for (const auto& obstacle : prior) {
                    if (!sweep::overlap(footprint, obstacle.poly()))
                        continue;
                    blocked.push_back({obstacle.z - height, obstacle.top()});
                }
                return floating_representative_heights(0., max_z, blocked);
            };

            const auto accept = [&](contact_events::Rotation turn, Vec2 origin) {
                ProfileScope pose(profile, ProfilePhase::pose_validation);
                ++work.proposals;
                if (!isfinite(origin.x) || !isfinite(origin.y) || !isfinite(turn.c) || !isfinite(turn.s))
                    return;
                if (diagnostics)
                    diagnostics->bump(PlacementRejectReason::PoseAttempt);
                if (groups && interior.blocks_pose(turn, origin, interior_points)) {
                    if (diagnostics)
                        diagnostics->bump(PlacementRejectReason::PoseCavityReject);
                    ++work.blocked;
                    return;
                }
                using contact_groups::contact_epsilon;
                map<contact_groups::Number, double> constraints;
                const auto add_contact = [&](const auto& r, double distance) {
                    auto [entry, fresh] = constraints.try_emplace(number(r), distance);
                    if (!fresh)
                        entry->second = min(entry->second, distance);
                };
                if (groups)
                    for (size_t i = 0; i < active_count; ++i) {
                        const auto& r = *active[i];
                        const auto distance = gap(r, turn, origin);
                        if (!distance || *distance < -contact_epsilon)
                            return;
                        add_contact(r, max(0., *distance));
                    }
                if (groups) {
                    // Different contact pairs routinely reconstruct the same
                    // physical pose. Active-contact validation is pair-local,
                    // but everything after this point is a pure function of the
                    // physical pose, so one processed copy is enough.
                    auto mix = [&](uint64_t h, uint64_t v) {
                        h ^= v + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
                        h *= 1099511628211ULL;
                        return h ^ (h >> 29);
                    };
                    uint64_t pose_key = 1469598103934665603ULL;
                    auto add = [&](int64_t v) {
                        pose_key = mix(pose_key, static_cast<uint64_t>(v));
                    };
                    add(static_cast<int64_t>(type));
                    add(static_cast<int64_t>(fi));
                    add(static_cast<int64_t>(llround(z * 1e6)));
                    add(static_cast<int64_t>(llround(turn.c * 1e12)));
                    add(static_cast<int64_t>(llround(turn.s * 1e12)));
                    add(static_cast<int64_t>(llround(origin.x * 1e6)));
                    add(static_cast<int64_t>(llround(origin.y * 1e6)));
                    {
                        ProfileScope dedup_scope(profile, ProfilePhase::candidate_dedup);
                        if (!accepted_pose_keys.insert(pose_key).second)
                            return;
                    }
                }
                Poly poly = translate_poly(rotate(form.poly, turn.c, turn.s), origin);
                Tile tile(type, move(poly), z, form.height);
                tile.has_profile_pose = true;
                tile.profile_form_index = fi;
                tile.profile_c = turn.c;
                tile.profile_s = turn.s;
                tile.profile_origin = origin;
                if (tile.lo.x < -geometric_epsilon || tile.lo.y < -geometric_epsilon ||
                    tile.hi.x > width + geometric_epsilon || tile.hi.y > depth + geometric_epsilon)
                    return;
                if (groups && floating_mode) {
                    // The seed z may be inside an obstacle, but the same legal
                    // XY/orientation can still have usable heights.  Do not
                    // reject the planar pose before solving its real Z intervals.
                    vector<pair<size_t, double>> open_faces;
                    for (const auto& r : relations) {
                        const auto distance = gap(r, turn, origin);
                        if (!distance || *distance < -contact_epsilon)
                            continue;
                        if (*distance <= contact_epsilon)
                            add_contact(r, 0.);
                        else
                            open_faces.emplace_back(fixed_ids[r.fixed], *distance);
                    }
                    shared_ptr<CandidateDependencies> floating_dependencies;
                    if (contact_provenance) {
                        floating_dependencies = make_shared<CandidateDependencies>();
                        for (const auto& r : relations) {
                            const auto distance = gap(r, turn, origin);
                            if (!distance || *distance < -contact_epsilon)
                                continue;
                            if (floating_dependencies->pending_edges.size() >= 64)
                                break;
                            ContactEdgeProvenance edge;
                            edge.owner = fixed_owners[r.fixed];
                            edge.feature_id = static_cast<uint32_t>(fixed_ids[r.fixed]);
                            edge.gap_um = static_cast<int64_t>(llround(max(0.0, *distance) * 1e6));
                            edge.kind = *distance <= contact_epsilon ? 0 : 1;
                            add_pending_contact_edge(*floating_dependencies, edge);
                        }
                    }
                    vector<contact_groups::Number> signature;
                    set<size_t> touching_faces;
                    double largest = 0., total = 0.;
                    for (const auto& [id, distance] : constraints) {
                        signature.push_back(id);
                        if (distance <= contact_epsilon)
                            touching_faces.insert(get<1>(id));
                        else {
                            largest = max(largest, distance);
                            total += distance;
                        }
                    }
                    const auto touching = static_cast<int>(touching_faces.size());
                    if (!touching)
                        return;
                    if (!largest && touching < 3) {
                        largest = numeric_limits<double>::infinity();
                        for (const auto& [face, distance] : open_faces)
                            if (!touching_faces.contains(face))
                                largest = min(largest, distance);
                    }
                    uint64_t planar_key = 1469598103934665603ULL;
                    auto planar_mix = [&](uint64_t value) {
                        planar_key = (planar_key ^ value) * 1099511628211ULL;
                        planar_key ^= planar_key >> 29;
                    };
                    planar_mix(static_cast<uint64_t>(type));
                    planar_mix(static_cast<uint64_t>(fi));
                    planar_mix(static_cast<uint64_t>(llround(turn.c * 1e12)));
                    planar_mix(static_cast<uint64_t>(llround(turn.s * 1e12)));
                    planar_mix(static_cast<uint64_t>(llround(origin.x * 1e6)));
                    planar_mix(static_cast<uint64_t>(llround(origin.y * 1e6)));
                    vector<double> zs;
                    floating_z_interval_queries.fetch_add(1, memory_order_relaxed);
                    auto cached_z = cursor.floating_height_cache.find(planar_key);
                    if (cached_z != cursor.floating_height_cache.end()) {
                        floating_z_interval_cache_hits.fetch_add(1, memory_order_relaxed);
                        zs = cached_z->second;
                    } else {
                        ProfileScope vertical_scope(profile, ProfilePhase::vertical_intervals);
                        const auto z_started = chrono::steady_clock::now();
                        zs = floating_height_reps(poly, form.height);
                        floating_z_interval_ns.fetch_add(
                            static_cast<uint64_t>(chrono::duration_cast<chrono::nanoseconds>(
                                                      chrono::steady_clock::now() - z_started)
                                                      .count()),
                            memory_order_relaxed);
                        const double max_z = input.zmax - form.height;
                        if (z >= 0. && z <= max_z + geometric_epsilon) {
                            vector<FloatingOpenInterval> blocked;
                            for (const auto& obstacle : prior) {
                                if (!sweep::overlap(poly, obstacle.poly()))
                                    continue;
                                blocked.push_back({obstacle.z - form.height, obstacle.top()});
                            }
                            if (!floating_height_is_blocked(clamp(z, 0., max(0., max_z)), blocked))
                                zs.push_back(clamp(z, 0., max(0., max_z)));
                        }
                        sort(zs.begin(), zs.end());
                        zs.erase(unique(zs.begin(), zs.end(),
                                        [](double a, double b) { return abs(a - b) <= geometric_epsilon; }),
                                 zs.end());
                        if (zs.size() > 16) {
                            vector<double> sampled;
                            for (size_t i = 0; i < 16; ++i)
                                sampled.push_back(zs[(i * (zs.size() - 1)) / 15]);
                            zs = move(sampled);
                        }
                        if (cursor.floating_height_cache.size() < 8192)
                            cursor.floating_height_cache.emplace(planar_key, zs);
                    }
                    for (double chosen_z : zs) {
                        if (at_floor_only[type] && chosen_z != 0.)
                            continue;
                        if (!height_ok(chosen_z + form.height))
                            continue;
                        Tile stored_tile = tile;
                        stored_tile.z = chosen_z;
                        if (isfinite(largest))
                            stored_tile.third_gap = largest;
                        stored_tile.preferred_side_contacts = touching;
                        if (floating_dependencies) {
                            auto stored_dependencies =
                                make_shared<CandidateDependencies>(*floating_dependencies);
                            if (chosen_z <= geometric_epsilon) {
                                ContactEdgeProvenance edge;
                                edge.owner = numeric_limits<uint16_t>::max();
                                edge.feature_id = 0;
                                edge.gap_um = 0;
                                edge.kind = 3;
                                add_pending_contact_edge(*stored_dependencies, edge);
                            }
                            stored_tile.dependencies = move(stored_dependencies);
                        }
                        const auto validation_started = chrono::steady_clock::now();
                        const bool valid = fits(stored_tile, prior, true, profile, diagnostics, true);
                        floating_validation_checks.fetch_add(1, memory_order_relaxed);
                        floating_validation_ns.fetch_add(
                            static_cast<uint64_t>(chrono::duration_cast<chrono::nanoseconds>(
                                                      chrono::steady_clock::now() - validation_started)
                                                      .count()),
                            memory_order_relaxed);
                        if (!valid)
                            continue;
                        feasible_pose = true;
                        const size_t z_slot =
                            static_cast<size_t>(max<int64_t>(0, llround(chosen_z * 1e6))) + 1;
                        const contact_groups::GroupKey key{fi, z_slot, signature};
                        const contact_groups::Score score{-touching, largest, total,
                                                          -poly_area_abs(stored_tile.poly())};
                        {
                            ProfileScope dedup_scope(profile, ProfilePhase::candidate_dedup);
                            const auto old = groups->groups.find(key);
                            if (old == groups->groups.end() || score < old->second.score)
                                groups->groups.insert_or_assign(
                                    key, contact_groups::Representative{score, move(stored_tile)});
                        }
                    }
                    return;
                }
                if (groups) {
                    const array fit_key{origin.x, origin.y, turn.c, turn.s};
                    const auto known = fit_cache.find(fit_key);
                    bool fits_here;
                    if (known != fit_cache.end()) {
                        ++work.fit_reuses;
                        fits_here = known->second;
                    } else {
                        ++work.fit_checks;
                        fits_here = fits(tile, prior, true, profile, diagnostics);
                        if (fit_cache.size() < fit_cache_limit)
                            fit_cache.emplace(fit_key, fits_here);
                    }
                    if (!fits_here)
                        return;
                    shared_ptr<CandidateDependencies> dependencies;
                    if (candidate_reuse_probe || contact_provenance)
                        dependencies = make_shared<CandidateDependencies>();
                    auto add_evidence = [&](const contact_events::Relation& r, double distance) {
                        if (!dependencies)
                            return;
                        if (dependencies->pending_edges.size() >= 64)
                            return;
                        ContactEdgeProvenance edge;
                        edge.owner = fixed_owners[r.fixed];
                        edge.feature_id = static_cast<uint32_t>(fixed_ids[r.fixed]);
                        edge.gap_um = static_cast<int64_t>(llround(max(0.0, distance) * 1e6));
                        edge.kind = distance <= contact_epsilon ? 0 : 1;
                        add_pending_contact_edge(*dependencies, edge);
                    };
                    // Use every real physical touch, independent of which
                    // two or three equations happened to construct the pose.
                    vector<pair<size_t, double>> open_faces;
                    for (const auto& r : relations) {
                        const auto distance = gap(r, turn, origin);
                        if (!distance || *distance < -contact_epsilon)
                            continue;
                        add_evidence(r, *distance);
                        if (*distance <= contact_epsilon)
                            add_contact(r, 0.);
                        else
                            open_faces.emplace_back(fixed_ids[r.fixed], *distance);
                    }
                    vector<contact_groups::Number> signature;
                    set<size_t> touching_faces;
                    double largest = 0., total = 0.;
                    for (const auto& [id, distance] : constraints) {
                        signature.push_back(id);
                        if (distance <= contact_epsilon)
                            touching_faces.insert(get<1>(id));
                        else {
                            largest = max(largest, distance);
                            total += distance;
                        }
                    }
                    const auto touching = static_cast<int>(touching_faces.size());
                    if (!touching)
                        return;
                    if (!largest && touching < 3) {
                        largest = numeric_limits<double>::infinity();
                        for (const auto& [face, distance] : open_faces)
                            if (!touching_faces.contains(face))
                                largest = min(largest, distance);
                    }
                    if (isfinite(largest))
                        tile.third_gap = largest;
                    tile.preferred_side_contacts = touching;
                    if (candidate_reuse_probe) {
                        auto add_contact_owner = [&](size_t owner) {
                            if (owner < prior.size())
                                dependencies->contact_owners.push_back(static_cast<uint16_t>(owner));
                        };
                        for (size_t i = 0; i < active_count; ++i)
                            add_contact_owner(fixed_owners[active[i]->fixed]);
                        for (const auto& r : relations) {
                            const auto distance = gap(r, turn, origin);
                            if (distance && *distance <= contact_epsilon)
                                add_contact_owner(fixed_owners[r.fixed]);
                        }
                        sort(dependencies->contact_owners.begin(), dependencies->contact_owners.end());
                        dependencies->contact_owners.erase(
                            unique(dependencies->contact_owners.begin(), dependencies->contact_owners.end()),
                            dependencies->contact_owners.end());
                        for (uint16_t owner : dependencies->contact_owners) {
                            if (owner >= prior.size())
                                continue;
                            dependencies->dep_versions.push_back({owner, tile_pose_version(prior[owner])});
                        }
                        sort(dependencies->dep_versions.begin(), dependencies->dep_versions.end());
                    }
                    visit_support(tile, [&](size_t support, double area) {
                        feasible_pose = true;
                        Tile stored_tile = tile;
                        if (dependencies) {
                            auto stored_dependencies = make_shared<CandidateDependencies>(*dependencies);
                            if (support > 0) {
                                const uint16_t owner = static_cast<uint16_t>(support - 1);
                                stored_dependencies->support_owners.push_back(owner);
                                if (candidate_reuse_probe && owner < prior.size())
                                    stored_dependencies->dep_versions.push_back(
                                        {owner, tile_pose_version(prior[owner])});
                                sort(stored_dependencies->dep_versions.begin(),
                                     stored_dependencies->dep_versions.end());
                                stored_dependencies->dep_versions.erase(
                                    unique(stored_dependencies->dep_versions.begin(),
                                           stored_dependencies->dep_versions.end()),
                                    stored_dependencies->dep_versions.end());
                                if (contact_provenance) {
                                    ContactEdgeProvenance edge;
                                    edge.owner = owner;
                                    edge.feature_id = 0;
                                    edge.gap_um = 0;
                                    edge.kind = 2;
                                    add_pending_contact_edge(*stored_dependencies, edge);
                                }
                            } else if (contact_provenance) {
                                ContactEdgeProvenance edge;
                                edge.owner = numeric_limits<uint16_t>::max();
                                edge.feature_id = 0;
                                edge.gap_um = 0;
                                edge.kind = 3;
                                add_pending_contact_edge(*stored_dependencies, edge);
                            }
                            stored_tile.dependencies = move(stored_dependencies);
                        }
                        const contact_groups::Support surface{fi, support};
                        const contact_groups::GroupKey key{fi, support, signature};
                        const contact_groups::Score score{-touching, largest, total, -area};
                        if (sliding) {
                            const auto previous = groups->fallbacks.find(surface);
                            if (previous == groups->fallbacks.end() || score < previous->second.second.score)
                                groups->fallbacks.insert_or_assign(
                                    surface,
                                    pair{key, contact_groups::Representative{score, move(stored_tile)}});
                            return;
                        }
                        {
                            ProfileScope dedup_scope(profile, ProfilePhase::candidate_dedup);
                            const auto old = groups->groups.find(key);
                            if (old == groups->groups.end() || score < old->second.score)
                                groups->groups.insert_or_assign(
                                    key, contact_groups::Representative{score, move(stored_tile)});
                            if (touching >= 2)
                                groups->resolved_supports.insert(surface);
                        }
                    });
                    return;
                }
                TileKey key;
                {
                    ProfileScope dedup_scope(profile, ProfilePhase::candidate_dedup);
                    key = tile_key(tile, tile.poly());
                    if (emitted.contains(key))
                        return;
                }
                if (!fits(tile, prior, true, profile, diagnostics))
                    return;
                {
                    ProfileScope dedup_scope(profile, ProfilePhase::candidate_dedup);
                    emitted.insert(key);
                }
                tile.exact_key = make_shared<const HashedTileKey>(move(key));
                candidates.push_back(move(tile));
                contact_event_candidates.fetch_add(1, memory_order_relaxed);
                if (diagnostics)
                    diagnostics->bump(PlacementRejectReason::CandidateAccepted);
            };
            auto timed_planar = [&](auto&& action) {
                if (!floating_mode) {
                    action();
                    return;
                }
                const auto started = chrono::steady_clock::now();
                action();
                floating_planar_solves.fetch_add(1, memory_order_relaxed);
                floating_planar_ns.fetch_add(static_cast<uint64_t>(chrono::duration_cast<chrono::nanoseconds>(
                                                                       chrono::steady_clock::now() - started)
                                                                       .count()),
                                             memory_order_relaxed);
            };
            const bool circle = whole_circle_feature(form) != nullptr;
            if (start[0] == 0) {
                struct AngleScreen {
                    vector<bool> possible;
                    vector<bool> locking;
                    Vec2 origin_lo, origin_hi;
                    optional<Poly> rotated;
                };
                map<pair<double, double>, AngleScreen> screens;
                const auto screen_at = [&](contact_events::Rotation turn) -> AngleScreen& {
                    auto [entry, fresh] = screens.try_emplace({turn.c, turn.s});
                    auto& screen = entry->second;
                    if (!fresh)
                        return screen;
                    screen.possible.resize(n);
                    screen.locking.resize(n);
                    if (circle)
                        fill(screen.locking.begin(), screen.locking.end(), true);
                    else
                        for (const auto& lock : catalog.locks)
                            if (lock.turn.c == turn.c && lock.turn.s == turn.s)
                                screen.locking[lock.relation] = true;
                    Vec2 lo = turn.apply(form.poly.outer.front()), hi = lo;
                    for (const auto point : form.poly.outer) {
                        const auto p = turn.apply(point);
                        lo = {min(lo.x, p.x), min(lo.y, p.y)};
                        hi = {max(hi.x, p.x), max(hi.y, p.y)};
                    }
                    lo = lo * -1.;
                    hi = Vec2{width, depth} - hi;
                    screen.origin_lo = lo;
                    screen.origin_hi = hi;
                    if (lo.x > hi.x + geometric_epsilon || lo.y > hi.y + geometric_epsilon)
                        return screen;
                    for (size_t k = 0; k < n; ++k) {
                        if (axis_aligned_box && !screen.locking[k])
                            continue;
                        const auto& r = relations[k];
                        const auto q =
                            contact_events::locus(r, catalog.moving[r.moving], catalog.fixed[r.fixed], turn);
                        const array<Vec2, 4> corners{lo, Vec2{lo.x, hi.y}, Vec2{hi.x, lo.y}, hi};
                        if (q.kind == ContactLocus::Kind::Line) {
                            auto minimum = numeric_limits<double>::infinity(), maximum = -minimum;
                            for (const auto corner : corners) {
                                const double v = dot2(q.normal, corner);
                                minimum = min(minimum, v);
                                maximum = max(maximum, v);
                            }
                            screen.possible[k] = q.offset >= minimum - 2e-6 && q.offset <= maximum + 2e-6;
                        } else {
                            const Vec2 closest{clamp(q.center.x, lo.x, max(lo.x, hi.x)),
                                               clamp(q.center.y, lo.y, max(lo.y, hi.y))};
                            double farthest = 0.;
                            for (const auto corner : corners)
                                farthest = max(farthest, len2(corner - q.center));
                            screen.possible[k] =
                                len2(closest - q.center) <= q.radius + 2e-6 && farthest + 2e-6 >= q.radius;
                        }
                    }
                    return screen;
                };
                const auto localize_slide = [&](const auto& lock, const AngleScreen& screen,
                                                const ContactLocus& primary) {
                    using contact_paths::margin;
                    const double inf = numeric_limits<double>::infinity();
                    Slide slide{primary.normal * primary.offset, perp_left(primary.normal), {-inf, inf}};
                    if (!clip(slide.range, slide.offset.x, slide.direction.x, screen.origin_lo.x - margin,
                              screen.origin_hi.x + margin) ||
                        !clip(slide.range, slide.offset.y, slide.direction.y, screen.origin_lo.y - margin,
                              screen.origin_hi.y + margin) ||
                        slide.range.first > slide.range.second)
                        return pair{slide, vector<Interval>{}};
                    const auto& r = relations[lock.relation];
                    vector<double> cuts{slide.range.first, slide.range.second};
                    contact_groups::slide_events(r, catalog.moving[r.moving], catalog.fixed[r.fixed],
                                                 lock.turn, slide.offset, slide.direction, cuts);
                    erase_if(cuts, [&](double t) { return t < slide.range.first || t > slide.range.second; });
                    sort(cuts.begin(), cuts.end());
                    cuts.erase(unique(cuts.begin(), cuts.end()), cuts.end());
                    vector<Interval> on_face;
                    const auto touching = [&](double t) {
                        const auto distance = gap(r, lock.turn, slide.offset + slide.direction * t);
                        return distance && abs(*distance) <= contact_groups::contact_epsilon;
                    };
                    for (size_t k = 0; k < cuts.size(); ++k) {
                        const double t = cuts[k];
                        if (touching(t))
                            on_face.emplace_back(t, t);
                        if (k + 1 < cuts.size() && touching((t + cuts[k + 1]) * .5))
                            on_face.emplace_back(t, cuts[k + 1]);
                    }
                    if (on_face.empty())
                        return pair{slide, move(on_face)};
                    on_face = sweep::merge(move(on_face), true);
                    if (!support_bounds.empty()) {
                        vector<Interval> possible;
                        const Vec2 shape_lo = screen.origin_lo * -1.,
                                   shape_hi = Vec2{width, depth} - screen.origin_hi;
                        const Vec2 extent = shape_hi - shape_lo;
                        for (const auto& base : support_bounds) {
                            const Vec2 max_cover{min(extent.x, base.hi.x - base.lo.x),
                                                 min(extent.y, base.hi.y - base.lo.y)};
                            if (max_cover.x * max_cover.y + margin < minimum_support || max_cover.x <= 0. ||
                                max_cover.y <= 0.)
                                continue;
                            const Vec2 required{minimum_support / max_cover.y, minimum_support / max_cover.x};
                            for (auto range : on_face)
                                if (clip(range, slide.offset.x, slide.direction.x,
                                         base.lo.x - shape_hi.x + required.x - margin,
                                         base.hi.x - shape_lo.x - required.x + margin) &&
                                    clip(range, slide.offset.y, slide.direction.y,
                                         base.lo.y - shape_hi.y + required.y - margin,
                                         base.hi.y - shape_lo.y - required.y + margin) &&
                                    range.first <= range.second)
                                    possible.push_back(range);
                        }
                        on_face = sweep::merge(move(possible), true);
                    }
                    if (on_face.empty())
                        return pair{slide, move(on_face)};
                    vector<Interval> blocked;
                    for (const auto witness : witnesses) {
                        const Vec2 point = slide.offset + lock.turn.apply(witness);
                        for (const auto& wall : blockers) {
                            Interval range = slide.range;
                            if (clip(range, point.x, slide.direction.x, wall.lo.x, wall.hi.x) &&
                                clip(range, point.y, slide.direction.y, wall.lo.y, wall.hi.y) &&
                                range.first < range.second)
                                blocked.push_back(range);
                        }
                    }
                    blocked = sweep::merge(move(blocked), false);
                    vector<Interval> free;
                    for (auto [lo, hi] : on_face) {
                        for (const auto& [a, b] : blocked) {
                            if (b <= lo || a >= hi)
                                continue;
                            if (a >= lo)
                                free.emplace_back(lo, a);
                            lo = max(lo, b);
                        }
                        if (lo <= hi)
                            free.emplace_back(lo, hi);
                    }
                    return pair{slide, move(free)};
                };
                const auto intersect_ranges = [](const vector<Interval>& a, const vector<Interval>& b) {
                    vector<Interval> out;
                    size_t i = 0, j = 0;
                    while (i < a.size() && j < b.size()) {
                        const double lo = max(a[i].first, b[j].first), hi = min(a[i].second, b[j].second);
                        if (lo <= hi)
                            out.emplace_back(lo, hi);
                        if (a[i].second < b[j].second)
                            ++i;
                        else
                            ++j;
                    }
                    return out;
                };
                const auto sweep_slide = [&](AngleScreen& screen, contact_events::Rotation turn, Slide slide,
                                             const vector<Interval>& coarse) {
                    using contact_paths::margin;
                    if (!screen.rotated)
                        screen.rotated = rotate(form.poly, turn.c, turn.s);
                    const auto& shape = *screen.rotated;
                    slide.range = {coarse.front().first - margin, coarse.back().second + margin};
                    exact_contact_slides.fetch_add(1, memory_order_relaxed);
                    if (inner_cover_proves_blocked(cover_at(turn), slide, z, form.height))
                        return vector<Interval>{};
                    auto free = intersect_ranges(
                        coarse, collision_free_ranges(shape, slide, z, form.height, prior, margin));
                    if (!free.empty() && z != 0. && !floating_mode) {
                        vector<Interval> supported;
                        slide.range = {free.front().first - margin, free.back().second + margin};
                        const double required = max(0., minimum_support - margin);
                        for (const auto& lower : prior) {
                            if (abs(z - lower.top()) > geometric_epsilon ||
                                poly_area_abs(lower.poly()) + geometric_epsilon < required)
                                continue;
                            auto ranges = curve_geom::supported_intervals_along(
                                effective_curve(shape), effective_curve(lower.poly()), slide.direction,
                                slide.offset, slide.range.first, slide.range.second, required);
                            for (const auto& range : ranges)
                                supported.emplace_back(range.lo - margin, range.hi + margin);
                        }
                        free = intersect_ranges(free, sweep::merge(move(supported), true));
                    }
                    if (!free.empty())
                        surviving_contact_slides.fetch_add(1, memory_order_relaxed);
                    return free;
                };
                const size_t lock_count = circle ? n : catalog.locks.size();
                for (size_t i = start[1]; i < lock_count; ++i) {
                    const auto lock = circle ? contact_events::Catalog::Lock{i, {}} : catalog.locks[i];
                    cursor.after = {slot, fi, zi, 0, i, i == start[1] ? start[2] : 0};
                    if (stop())
                        return candidates;
                    auto& screen = screen_at(lock.turn);
                    if (!screen.possible[lock.relation])
                        continue;
                    optional<pair<Slide, vector<Interval>>> localized;
                    ContactLocus primary;
                    if (groups) {
                        const auto& r = relations[lock.relation];
                        primary = contact_events::locus(r, catalog.moving[r.moving], catalog.fixed[r.fixed],
                                                        lock.turn);
                        if (primary.kind == ContactLocus::Kind::Line) {
                            ProfileScope slide_scope(profile, ProfilePhase::slide_collision_sweep);
                            localized = localize_slide(lock, screen, primary);
                            if (localized->second.empty())
                                continue;
                        }
                    }
                    const size_t first = i == start[1] ? start[2] : (circle ? i + 1 : 0);
                    optional<vector<Interval>> swept;
                    for (size_t j = first; j < n; ++j) {
                        cursor.after = {slot, fi, zi, 0, i, j};
                        if (stop())
                            return candidates;
                        if (!screen.possible[j] || (j < lock.relation && screen.locking[j]) ||
                            !catalog.compatible(lock.relation, j))
                            continue;
                        active = {&relations[lock.relation], &relations[j], nullptr};
                        active_count = 2;
                        if (!localized) {
                            ProfileScope solve_scope(profile, ProfilePhase::equations);
                            ++equations;
                            contact_event_pairs.fetch_add(1, memory_order_relaxed);
                            timed_planar(
                                [&] { catalog.at_rotation(active, active_count, lock.turn, accept); });
                            continue;
                        }
                        const auto& second = relations[j];
                        const auto& moving_second = catalog.moving[second.moving];
                        const auto& fixed_second = catalog.fixed[second.fixed];
                        const auto& [slide, coarse] = *localized;
                        Interval finite{coarse.front().first, coarse.back().second};
                        if (!contact_paths::finite_slide(finite, second, moving_second, fixed_second,
                                                         lock.turn, slide.offset, slide.direction))
                            continue;
                        const auto q = contact_events::locus(second, moving_second, fixed_second, lock.turn);
                        if (q.kind == ContactLocus::Kind::Line &&
                            abs(cross2(primary.normal, q.normal)) < 1e-10)
                            continue;
                        const auto point_on_slide = [&](const Interval& range) {
                            const double left = max(range.first, finite.first),
                                         right = min(range.second, finite.second);
                            if (left > right)
                                return false;
                            if (q.kind == ContactLocus::Kind::Line) {
                                const double base = dot2(q.normal, slide.offset) - q.offset;
                                const double rate = dot2(q.normal, slide.direction);
                                const auto [lo, hi] = minmax({base + rate * left, base + rate * right});
                                return lo <= contact_paths::margin && hi >= -contact_paths::margin;
                            }
                            const Vec2 delta = q.center - slide.offset;
                            const double closest = clamp(dot2(delta, slide.direction), left, right);
                            const double low = len2(delta - slide.direction * closest);
                            const double high = max(len2(delta - slide.direction * left),
                                                    len2(delta - slide.direction * right));
                            return low <= q.radius + contact_paths::margin &&
                                   high >= q.radius - contact_paths::margin;
                        };
                        if (!swept) {
                            if (none_of(coarse.begin(), coarse.end(), point_on_slide))
                                continue;
                            ProfileScope slide_scope(profile, ProfilePhase::slide_collision_sweep);
                            swept = sweep_slide(screen, lock.turn, slide, coarse);
                            if (swept->empty())
                                break;
                        }
                        const auto& free = *swept;
                        if (none_of(free.begin(), free.end(), point_on_slide))
                            continue;
                        ProfileScope solve_scope(profile, ProfilePhase::equations);
                        ++equations;
                        contact_event_pairs.fetch_add(1, memory_order_relaxed);
                        vector<Vec2> planar_origins;
                        timed_planar([&] { planar_origins = solve_contact_loci(primary, q); });
                        for (const auto origin : planar_origins) {
                            const double t = dot2(origin - slide.offset, slide.direction);
                            if (none_of(free.begin(), free.end(), [&](const Interval& range) {
                                    return t >= range.first - contact_paths::margin &&
                                           t <= range.second + contact_paths::margin;
                                }))
                                continue;
                            if (all_of(active.begin(), active.begin() + 2, [&](const auto* r) {
                                    return contact_events::valid_contact(*r, catalog.moving[r->moving],
                                                                         catalog.fixed[r->fixed], lock.turn,
                                                                         origin);
                                }))
                                accept(lock.turn, origin);
                        }
                    }
                }
            }
            if (circle && !groups)
                continue;
            const auto& curved = catalog.curved;
            const size_t m = curved.size();
            optional<contact_paths::Reachable> reachable;
            if (groups && !circle && m >= 2 && start[0] <= 2)
                reachable.emplace(catalog, support_vertices, Vec2{width, depth}, witnesses, interior,
                                  support_bounds, minimum_support);
            if (reachable && start[0] <= 1) {
                vector<vector<size_t>> same_center(catalog.moving.size());
                for (size_t k = 0; k < m; ++k) {
                    const auto& local = catalog.moving[relations[curved[k]].moving];
                    if (local.line)
                        continue;
                    for (size_t i = 0; i < catalog.moving.size(); ++i) {
                        const auto& source = catalog.moving[i];
                        if (!source.line && len2(source.center - local.center) < 1e-9)
                            same_center[i].push_back(k);
                    }
                }
                vector<optional<contact_paths::CenterRegion>> bounds(m);
                const auto region = [&](size_t i) -> const contact_paths::CenterRegion& {
                    auto& cached = bounds[i];
                    if (!cached)
                        cached = reachable->center_region(curved[i]);
                    return *cached;
                };
                for (size_t i = start[0] == 1 ? start[1] : 0; i + 1 < m; ++i) {
                    const size_t a = curved[i];
                    const auto& partners = same_center[relations[a].moving];
                    const size_t j0 = start[0] == 1 && i == start[1] ? start[2] : i + 1;
                    auto next = lower_bound(partners.begin(), partners.end(), j0);
                    for (; next != partners.end(); ++next) {
                        const size_t j = *next, b = curved[j];
                        cursor.after = {slot, fi, zi, 1, i, j};
                        if (stop())
                            return candidates;
                        if (!catalog.compatible(a, b))
                            continue;
                        const auto overlap = reachable->shared_centers(a, b, region(i), region(j));
                        if (overlap.empty())
                            continue;
                        ProfileScope solve_scope(profile, ProfilePhase::equations);
                        ++equations;
                        contact_event_circle_pairs.fetch_add(1, memory_order_relaxed);
                        active = {&relations[a], &relations[b], nullptr};
                        active_count = 2;
                        const auto& local = catalog.moving[relations[a].moving];
                        timed_planar([&] {
                            catalog.center_boundary_events(
                                a, b,
                                [&](auto turn, Vec2 origin) {
                                    const double angle = wrap_angle_0_2pi(atan2(turn.s, turn.c));
                                    if (contact_paths::Reachable::center_possible(
                                            overlap, origin + turn.apply(local.center), angle))
                                        accept(turn, origin);
                                },
                                [&](Vec2 center) {
                                    return contact_paths::Reachable::center_possible(overlap, center);
                                });
                        });
                    }
                }
            } else if (!circle && start[0] <= 1) {
                for (size_t i = start[0] == 1 ? start[1] : 0; i + 1 < m; ++i) {
                    const size_t j0 = start[0] == 1 && i == start[1] ? start[2] : i + 1;
                    for (size_t j = j0; j < m; ++j) {
                        cursor.after = {slot, fi, zi, 1, i, j};
                        if (stop())
                            return candidates;
                        if (!catalog.shares_moving_center(curved[i], curved[j]) ||
                            !catalog.compatible(curved[i], curved[j]))
                            continue;
                        ProfileScope solve_scope(profile, ProfilePhase::equations);
                        ++equations;
                        contact_event_circle_pairs.fetch_add(1, memory_order_relaxed);
                        active = {&relations[curved[i]], &relations[curved[j]], nullptr};
                        active_count = 2;
                        timed_planar([&] { catalog.center_boundary_events(curved[i], curved[j], accept); });
                    }
                }
            }

            // On curves without an angle lock, choose a third physical
            // contact. Solve its isolated angular roots exactly once.
            if (groups && !circle && m >= 2 && start[0] <= 2) {
                using namespace contact_paths;
                const Vec2 room{width, depth};
                const auto moving_feature = [&](size_t id) -> const Feature& {
                    return catalog.moving[relations[id].moving];
                };
                const auto fixed_feature = [&](size_t id) -> const Feature& {
                    return catalog.fixed[relations[id].fixed];
                };
                vector<Angles> domains;
                vector<size_t> curved_index(n, m);
                for (const size_t id : curved) {
                    curved_index[id] = domains.size();
                    domains.push_back(first_contact(relations[id], moving_feature(id), fixed_feature(id),
                                                    support_vertices, room));
                }
                const auto direct_pair = [&](size_t i, size_t j) {
                    return fixes_translation(catalog, curved[i], curved[j]);
                };
                const auto solve_local_triple = [&](const Angles& domain) {
                    ProfileScope solve_scope(profile, ProfilePhase::equations);
                    ++equations;
                    contact_event_triples.fetch_add(1, memory_order_relaxed);
                    for (const auto turn :
                         contact_events::triple_rotations(active, catalog.moving, catalog.fixed))
                        if (contains_angle(domain, atan2(turn.s, turn.c)))
                            timed_planar([&] { catalog.at_rotation(active, 3, turn, accept); });
                };
                const size_t pair_start = start[0] == 2 ? start[1] : 0;
                for (size_t i = pair_start / m; i + 1 < m; ++i) {
                    const size_t j0 = i == pair_start / m ? max(i + 1, pair_start % m) : i + 1;
                    for (size_t j = j0; j < m; ++j) {
                        cursor.after = {slot, fi, zi, 2, i * m + j, 0};
                        if (stop())
                            return candidates;
                        const size_t a = curved[i], b = curved[j];
                        if (!catalog.compatible(a, b))
                            continue;
                        const bool direct = direct_pair(i, j);
                        const auto common = direct ? 0 : reachable->common_bins(a, b);
                        if (!direct && !common)
                            continue;
                        auto domain = intersection(domains[i], domains[j]);
                        intersect_loci(domain, catalog, a, b);
                        if (domain.empty())
                            continue;
                        if (!direct) {
                            // Construct the feasible enclosure of the first
                            // two contacts once, independent of the third.
                            if (j + 1 >= m)
                                continue;
                            const bool shared = catalog.shares_moving_center(a, b);
                            mixed_paths_started.fetch_add(1, memory_order_relaxed);
                            const auto region = reachable->pair_regions(a, b, domain, common);
                            if (region.empty())
                                continue;
                            mixed_paths_survived.fetch_add(1, memory_order_relaxed);
                            for (const auto& [c, nearby] : reachable->neighbors(region, b)) {
                                const size_t k = curved_index[c];
                                if (direct_pair(i, k) || direct_pair(j, k) ||
                                    (shared && catalog.shares_moving_center(a, c)) ||
                                    !catalog.compatible(a, c) || !catalog.compatible(b, c))
                                    continue;
                                // Three parallel line loci cannot determine
                                // a translation at any heading.
                                if (relations[a].kind == Kind::arc_line &&
                                    relations[b].kind == Kind::arc_line &&
                                    relations[c].kind == Kind::arc_line &&
                                    !fixes_translation(catalog, a, b, 1e-9) &&
                                    !fixes_translation(catalog, a, c, 1e-9) &&
                                    !fixes_translation(catalog, b, c, 1e-9))
                                    continue;
                                auto common = intersection(intersection(domain, domains[k]), nearby);
                                intersect_loci(common, catalog, a, c);
                                intersect_loci(common, catalog, b, c);
                                if (common.empty())
                                    continue;
                                active = {&relations[a], &relations[b], &relations[c]};
                                active_count = 3;
                                solve_local_triple(common);
                            }
                            continue;
                        }
                        contact_paths_started.fetch_add(1, memory_order_relaxed);
                        const Path path = between(catalog, a, b);
                        finite_span(domain, path, moving_feature(a), fixed_feature(a));
                        finite_span(domain, path, moving_feature(b), fixed_feature(b));
                        clip_path(domain, path, support_vertices, room, witnesses, blockers, support_bounds,
                                  minimum_support);
                        if (domain.empty())
                            continue;
                        const auto possible = interior.possible_angles(domain, path, interior_points);
                        if (possible.empty()) {
                            ++work.paths_blocked;
                            continue;
                        }
                        contact_paths_survived.fetch_add(1, memory_order_relaxed);
                        feasible_pose = false;
                        const auto emit_on_path = [&](double angle) {
                            const contact_events::Rotation turn{cos(angle), sin(angle)};
                            const auto origin = path.at(angle);
                            for (size_t q = 0; q < active_count; ++q) {
                                const auto& r = *active[q];
                                if (!contact_events::valid_contact(r, catalog.moving[r.moving],
                                                                   catalog.fixed[r.fixed], turn, origin))
                                    return;
                            }
                            timed_planar([&] { accept(turn, origin); });
                        };
                        vector<double> nearest;
                        optional<vector<Region>> mixed;
                        for (const auto& range : domain) {
                            nearest.push_back(range.first);
                            nearest.push_back(range.second);
                        }
                        for (size_t k = 0; k < m; ++k) {
                            if (k == i || k == j || (k < j && direct_pair(i, k)) ||
                                (k < i && direct_pair(j, k)))
                                continue;
                            const size_t c = curved[k];
                            if (!catalog.compatible(a, c) || !catalog.compatible(b, c) ||
                                (catalog.shares_moving_center(a, b) && catalog.shares_moving_center(a, c)))
                                continue;
                            auto local_domain = intersection(domain, domains[k]);
                            intersect_loci(local_domain, catalog, a, c);
                            intersect_loci(local_domain, catalog, b, c);
                            if (local_domain.empty())
                                continue;
                            active = {&relations[a], &relations[b], &relations[c]};
                            active_count = 3;
                            if (relations[c].kind != Kind::arc_line) {
                                if (!mixed) {
                                    mixed_paths_started.fetch_add(1, memory_order_relaxed);
                                    mixed = reachable->pair_regions(a, b, domain);
                                    if (!mixed->empty())
                                        mixed_paths_survived.fetch_add(1, memory_order_relaxed);
                                }
                                local_domain = reachable->next(c, *mixed, local_domain);
                                if (!local_domain.empty())
                                    solve_local_triple(local_domain);
                                continue;
                            }
                            finite_span(local_domain, path, moving_feature(c), fixed_feature(c));
                            if (local_domain.empty())
                                continue;
                            const auto wave =
                                arc_clearance(path, relations[c], moving_feature(c), fixed_feature(c));
                            vector<double> roots;
                            const bool crosses =
                                any_of(local_domain.begin(), local_domain.end(), [&](Range range) {
                                    const auto [lo, hi] = wave.extent(range);
                                    return lo <= margin && hi >= -margin;
                                });
                            if (crosses) {
                                ProfileScope solve_scope(profile, ProfilePhase::equations);
                                ++equations;
                                wave.roots(0., roots);
                            }
                            for (double angle : roots)
                                if (contains_angle(local_domain, angle)) {
                                    contact_path_roots.fetch_add(1, memory_order_relaxed);
                                    emit_on_path(angle);
                                }
                            for (auto [lo, hi] : local_domain) {
                                nearest.push_back(lo);
                                nearest.push_back(hi);
                                const double minimum = wrap_angle_0_2pi(atan2(wave.s, wave.c) + PI);
                                if (minimum > lo && minimum < hi && wave.at(minimum) >= 0.)
                                    nearest.push_back(minimum);
                            }
                        }
                        if (!feasible_pose) {
                            // Keep two exact contacts when a third cannot be
                            // made. Endpoints and stationary gaps are events
                            // on the path, not angular step samples.
                            active = {&relations[a], &relations[b], nullptr};
                            active_count = 2;
                            sort(nearest.begin(), nearest.end());
                            nearest.erase(unique(nearest.begin(), nearest.end()), nearest.end());
                            for (double angle : nearest)
                                emit_on_path(angle);
                        }
                    }
                }
            } else if (!circle && m >= 3 && start[0] <= 2) {
                const size_t attempt_pair = start[0] == 2 ? start[1] : 0;
                for (size_t i = attempt_pair / m; i + 2 < m; ++i) {
                    const size_t j0 = i == attempt_pair / m ? max(i + 1, attempt_pair % m) : i + 1;
                    for (size_t j = j0; j + 1 < m; ++j) {
                        const size_t pair = i * m + j;
                        const size_t k0 = start[0] == 2 && attempt_pair == pair ? start[2] : j + 1;
                        cursor.after = {slot, fi, zi, 2, pair, k0};
                        if (stop())
                            return candidates;
                        if (!catalog.compatible(curved[i], curved[j]))
                            continue;
                        const bool shared_center = catalog.shares_moving_center(curved[i], curved[j]);
                        for (size_t k = k0; k < m; ++k) {
                            cursor.after = {slot, fi, zi, 2, pair, k};
                            if (stop())
                                return candidates;
                            // A third contact on the same circle does not fix yaw.
                            if (shared_center && catalog.shares_moving_center(curved[i], curved[k]))
                                continue;
                            if (!catalog.compatible(curved[i], curved[k]) ||
                                !catalog.compatible(curved[j], curved[k]))
                                continue;
                            ProfileScope solve_scope(profile, ProfilePhase::equations);
                            ++equations;
                            contact_event_triples.fetch_add(1, memory_order_relaxed);
                            active = {&relations[curved[i]], &relations[curved[j]], &relations[curved[k]]};
                            active_count = 3;
                            const auto roots =
                                contact_events::triple_rotations(active, catalog.moving, catalog.fixed);
                            for (const auto rotation : roots)
                                timed_planar(
                                    [&] { catalog.at_rotation(active, active_count, rotation, accept); });
                        }
                    }
                }
            }
            if (!groups)
                continue;

            // At a locked heading, keep the primary contact and slide over
            // the feasible intervals. Reserve the one-side fallback for
            // supporting faces with no feasible two-side pose.
            sliding = true;
            vector<size_t> unresolved_supports;
            if (!floating_mode) {
                if (z == 0. && !groups->resolved_supports.contains({fi, 0}))
                    unresolved_supports.push_back(0);
                if (z != 0.) {
                    const double required = support_ratio * poly_area_abs(form.poly);
                    for (size_t i = 0; i < prior.size(); ++i)
                        if (abs(prior[i].top() - z) <= geometric_epsilon &&
                            !groups->resolved_supports.contains({fi, i + 1}) &&
                            poly_area_abs(prior[i].poly()) + geometric_epsilon >= required)
                            unresolved_supports.push_back(i + 1);
                }
            }
            if (unresolved_supports.empty())
                continue;
            const size_t lock_count = circle ? n : catalog.locks.size();
            const size_t first_lock = start[0] == 3 ? start[1] : 0;
            for (size_t i = first_lock; i < lock_count; ++i) {
                const auto lock = circle ? contact_events::Catalog::Lock{i, {}} : catalog.locks[i];
                const size_t first_support = start[0] == 3 && i == first_lock ? start[2] : 0;
                cursor.after = {slot, fi, zi, 3, i, first_support};
                if (stop())
                    return candidates;
                const auto& primary = relations[lock.relation];
                const auto& local = catalog.moving[primary.moving];
                const auto& world = catalog.fixed[primary.fixed];
                const auto q = contact_events::locus(primary, local, world, lock.turn);
                using contact_groups::contact_epsilon;
                if (q.kind != ContactLocus::Kind::Line)
                    continue;
                const double infinity = numeric_limits<double>::infinity();
                Slide slide{q.normal * q.offset, perp_left(q.normal), {-infinity, infinity}};
                const Poly shape = rotate(form.poly, lock.turn.c, lock.turn.s);
                bool inside = true;
                for (const Vec2 local : support_vertices) {
                    const Vec2 p{lock.turn.c * local.x - lock.turn.s * local.y,
                                 lock.turn.s * local.x + lock.turn.c * local.y};
                    const Vec2 base = p + slide.offset;
                    if (!clip(slide.range, base.x, slide.direction.x, 0., width) ||
                        !clip(slide.range, base.y, slide.direction.y, 0., depth)) {
                        inside = false;
                        break;
                    }
                }
                if (!inside || slide.range.first > slide.range.second)
                    continue;
                optional<vector<Interval>> free;
                vector<double> finite_ends;
                contact_groups::slide_events(primary, local, world, lock.turn, slide.offset, slide.direction,
                                             finite_ends);
                for (const size_t support : unresolved_supports) {
                    if (support < first_support)
                        continue;
                    cursor.after = {slot, fi, zi, 3, i, support};
                    if (stop())
                        return candidates;
                    const double required = support_ratio * poly_area_abs(shape);
                    if (!free) {
                        if (inner_cover_proves_blocked(cover_at(lock.turn), slide, z, form.height))
                            break;
                        free = collision_free_ranges(shape, slide, z, form.height, prior);
                    }
                    if (free->empty())
                        break;
                    vector<Interval> supported;
                    if (support) {
                        auto ranges = curve_geom::supported_intervals_along(
                            effective_curve(shape), effective_curve(prior[support - 1].poly()),
                            slide.direction, slide.offset, slide.range.first, slide.range.second, required);
                        for (const auto& range : ranges)
                            supported.emplace_back(range.lo, range.hi);
                    } else {
                        supported.push_back(slide.range);
                    }
                    expected_support = support;
                    for (const auto& [a, b] : *free)
                        for (const auto& [c, d] : supported) {
                            const double lo = max(a, c), hi = min(b, d);
                            if (lo > hi)
                                continue;
                            vector<double> endpoints{lo, hi};
                            for (const double t : finite_ends)
                                if (t >= lo && t <= hi)
                                    endpoints.push_back(t);
                            sort(endpoints.begin(), endpoints.end());
                            endpoints.erase(unique(endpoints.begin(), endpoints.end()), endpoints.end());
                            // Partition by the primary finite span. Gap events
                            // outside these intervals cannot preserve the anchor.
                            vector<Interval> primary_ranges;
                            const auto preserves_primary = [&](double t) {
                                const auto p = gap(primary, lock.turn, slide.offset + slide.direction * t);
                                return p && abs(*p) <= contact_epsilon;
                            };
                            for (size_t j = 0; j < endpoints.size(); ++j) {
                                const double t = endpoints[j];
                                if (preserves_primary(t))
                                    primary_ranges.emplace_back(t, t);
                                if (j + 1 < endpoints.size() &&
                                    preserves_primary((t + endpoints[j + 1]) / 2.))
                                    primary_ranges.emplace_back(t, endpoints[j + 1]);
                            }
                            if (primary_ranges.empty())
                                continue;
                            struct Trial {
                                double distance, t;
                                const contact_events::Relation* second;
                            };
                            vector<Trial> trials;
                            for (const auto& r : relations) {
                                if (fixed_ids[r.fixed] == fixed_ids[primary.fixed])
                                    continue;
                                vector<double> events;
                                contact_groups::slide_events(r, catalog.moving[r.moving],
                                                             catalog.fixed[r.fixed], lock.turn, slide.offset,
                                                             slide.direction, events);
                                for (const auto& [left, right] : primary_ranges) {
                                    events.push_back(left);
                                    events.push_back(right);
                                }
                                for (const double t : events) {
                                    if (!isfinite(t) || none_of(primary_ranges.begin(), primary_ranges.end(),
                                                                [&](const auto& interval) {
                                                                    return t >= interval.first &&
                                                                           t <= interval.second;
                                                                }))
                                        continue;
                                    const auto distance =
                                        gap(r, lock.turn, slide.offset + slide.direction * t);
                                    if (distance && *distance >= -contact_epsilon)
                                        trials.push_back({max(0., *distance), t, &r});
                                }
                            }
                            stable_sort(trials.begin(), trials.end(), [](const Trial& a, const Trial& b) {
                                return a.distance < b.distance;
                            });
                            const contact_groups::Support surface{fi, support};
                            for (const auto& trial : trials) {
                                const auto current = groups->fallbacks.find(surface);
                                if (current != groups->fallbacks.end() &&
                                    get<0>(current->second.second.score) == -1 &&
                                    trial.distance > get<1>(current->second.second.score) + contact_epsilon)
                                    break;
                                active = {&primary, trial.second, nullptr};
                                active_count = 2;
                                accept(lock.turn, slide.offset + slide.direction * trial.t);
                            }
                            if (groups->fallbacks.contains(surface))
                                continue;
                            active = {&primary, nullptr, nullptr};
                            active_count = 1;
                            for (const auto& [left, right] : primary_ranges)
                                for (const double t : {left, right, (left + right) / 2.})
                                    accept(lock.turn, slide.offset + slide.direction * t);
                        }
                }
            }
        }
    }
    if (groups) {
        publish_finished([](size_t, size_t) { return true; });
        cursor.contact_group_workspace.reset();
    }
    cursor.finished = true;
    return candidates;
}
