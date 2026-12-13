// Split from face_tiling.cpp; included inside face_tiling::run.
// Remaining diagnostics, result write and console summary.
    if (first_only) {
        result["unique_states"]=discovered.size();
        if (model.use_contact_events)
            result["contact_events"]=Json::Object{
                {"fixed_angle_pairs",model.contact_event_pairs.load(memory_order_relaxed)},
                {"exact_slide_sweeps",model.exact_contact_slides.load(memory_order_relaxed)},
                {"surviving_exact_slides",model.surviving_contact_slides.load(memory_order_relaxed)},
                {"inner_cover_slide_checks",static_cast<int64_t>(model.inner_cover_slide_checks.load(memory_order_relaxed))},
                {"inner_cover_slide_prunes",static_cast<int64_t>(model.inner_cover_slide_prunes.load(memory_order_relaxed))},
                {"circle_center_pairs",model.contact_event_circle_pairs.load(memory_order_relaxed)},
                {"angular_triples",model.contact_event_triples.load(memory_order_relaxed)},
                {"accepted_poses",model.contact_event_candidates.load(memory_order_relaxed)}};
        if (model.use_contact_groups) {
            Json::Array difficulty_order;
            for (size_t type : model.lazy_type_order)
                difficulty_order.emplace_back(Json::Object{
                    {"type_id",pb.parts[type].id},{"score",contact_group_difficulty[type].score},
                    {"area_ratio",contact_group_difficulty[type].area_ratio},
                    {"volume_ratio",contact_group_difficulty[type].volume_ratio},
                    {"slenderness",contact_group_difficulty[type].slenderness},
                    {"deferred",deferred.contains(type)}});
            result["part_difficulty_score"]=part_difficulty_metric;
            result["part_difficulty_order"]=move(difficulty_order);
            result["contact_face_roles"]=model.contact_face_roles();
            Json::Array equivalent_flip_types;
            for (size_t type=0;type<model.shapes.size();++type)
                if (any_of(model.shapes[type].begin(),model.shapes[type].end(),
                           [](const Form& form){return form.covers_equivalent_flip;}))
                    equivalent_flip_types.emplace_back(pb.parts[type].id);
            result["contact_groups"]=Json::Object{
                {"physical_groups",model.contact_group_count.load(memory_order_relaxed)},
                {"pose_proposals",model.contact_pose_proposals.load(memory_order_relaxed)},
                {"poses_proved_blocked",model.contact_pose_screened.load(memory_order_relaxed)},
                {"full_fit_checks",model.contact_pose_fits.load(memory_order_relaxed)},
                {"exact_pose_fit_reuses",model.contact_pose_fit_reuses.load(memory_order_relaxed)},
                {"paths_proved_blocked",model.contact_path_collision_prunes.load(memory_order_relaxed)},
                {"fallback_poses",model.contact_group_fallbacks.load(memory_order_relaxed)},
                {"two_contact_paths",model.contact_paths_started.load(memory_order_relaxed)},
                {"surviving_two_contact_paths",model.contact_paths_survived.load(memory_order_relaxed)},
                {"path_scalar_roots",model.contact_path_roots.load(memory_order_relaxed)},
                {"mixed_paths",model.mixed_paths_started.load(memory_order_relaxed)},
                {"surviving_mixed_paths",model.mixed_paths_survived.load(memory_order_relaxed)},
                {"equivalent_flip_types",move(equivalent_flip_types)}};
        }
        if (!graph_search_result) result["peak_active_workers"]=dfs.peak_active;
        if (opts.debug_profile) {
            result["debug_profile"]=debug_report(dfs,runtime-prior_seconds);
            cout<<"debug_profile_final "<<json_dump(result.at("debug_profile"),0)<<endl;
        }
        if (deferred.quantity) {
            Json ids(Json::Array{});
            for (size_t type=0;type<pb.parts.size();++type)
                if (deferred.contains(type)) ids.push_back(pb.parts[type].id);
            result["deferred_types"]=move(ids);
            result["non_deferred_total"]=model.quantity-deferred.quantity;
            size_t max_non_deferred=dfs.max_non_deferred;
            if (found) max_non_deferred=model.quantity-deferred.quantity;
            result["max_non_deferred_placed"]=max(max_non_deferred,deepest_partial.size()-deferred.count(deepest_partial));
        }
        vector<uint64_t> part_batches(model.shapes.size());
        CavityStats cavity;
        Json workers(Json::Array{});
        for (const auto& w : dfs.workers) {
            workers.push_back(Json::Object{{"expanded",static_cast<int64_t>(w.expanded)},
                {"registered",static_cast<int64_t>(w.registered)},{"duplicates",static_cast<int64_t>(w.duplicates)},
                {"batches",static_cast<int64_t>(w.batches)},{"backtracks",static_cast<int64_t>(w.backtracks)},
                {"same_depth_switches",static_cast<int64_t>(w.same_depth_switches)},
                {"yielded_batches",static_cast<int64_t>(w.yielded_batches)}});
            for (size_t type=0;type<w.part_batches.size();++type) part_batches[type]+=w.part_batches[type];
            cavity.yaws+=w.cavity.yaws;
            cavity.rejected_yaws+=w.cavity.rejected_yaws;
            cavity.rejected_horizontal_yaws+=w.cavity.rejected_horizontal_yaws;
            cavity.rejected_pairs+=w.cavity.rejected_pairs;
            cavity.visited_pairs+=w.cavity.visited_pairs;
            cavity.rejected_origins+=w.cavity.rejected_origins;
            cavity.prefix_hits+=w.cavity.prefix_hits;
            cavity.equivalent_empty_yaws+=w.cavity.equivalent_empty_yaws;
            cavity.moving_cover_cache_hits+=w.cavity.moving_cover_cache_hits;
            cavity.moving_cover_cache_misses+=w.cavity.moving_cover_cache_misses;
        }
        if (!graph_search_result) result["worker_stats"]=move(workers);
        if (model.geometric_packing && model.rectangular_cavity_filter)
            result["cavity_screen"]=Json::Object{
                {"yaw_checks",static_cast<int64_t>(cavity.yaws)},
                {"rejected_yaw_checks",static_cast<int64_t>(cavity.rejected_yaws)},
                {"rejected_horizontal_checks",static_cast<int64_t>(cavity.rejected_horizontal_yaws)},
                {"rejected_contact_pairs",static_cast<int64_t>(cavity.rejected_pairs)},
                {"visited_contact_pairs",static_cast<int64_t>(cavity.visited_pairs)},
                {"rejected_origins",static_cast<int64_t>(cavity.rejected_origins)},
                {"prefix_cache_hits",static_cast<int64_t>(cavity.prefix_hits)},
                {"equivalent_empty_yaws",static_cast<int64_t>(cavity.equivalent_empty_yaws)},
                {"moving_cover_cache_hits",static_cast<int64_t>(cavity.moving_cover_cache_hits)},
                {"moving_cover_cache_misses",static_cast<int64_t>(cavity.moving_cover_cache_misses)}};
        if (model.batch_by_part && !graph_search_result) {
            Json counts(Json::Object{});
            for (size_t type=0;type<part_batches.size();++type)
                if (part_batches[type]) counts[pb.parts[type].id]=static_cast<int64_t>(part_batches[type]);
            result["part_batches"]=move(counts);
        }
    }
    result["contact_tolerance_mm"]=model.contact_tol;
    if (found) {
        // Coordinates stored in placements use the solver's local Z frame.
        // Report the world-frame result explicitly as well: fixed floor
        // assemblies shift the entire layout by fixed_floor_z.
        const double world_height=model.fixed_floor_z+lowest_top;
        const double world_box_height=model.fixed_floor_z+pb.boxH;
        result["local_height_mm"]=lowest_top;
        result["height_mm"]=lowest_top;
        result["world_height_mm"]=world_height;
        result["world_box_height_mm"]=world_box_height;
        const double lid_lift=graph_search_result && graph_search_result->zero_lid_reached
            ? 0. : max(0.,lowest_top-pb.boxH);
        result["lid_lift_mm"]=lid_lift;
        result["world_lid_lift_mm"]=lid_lift;
        Json world_heights(Json::Array{});
        for (const auto& row : result.at("solution_heights_mm").a())
            world_heights.push_back(model.fixed_floor_z+row.n());
        result["solution_world_heights_mm"]=move(world_heights);
    }
    result["stop_reason"]=status;
    if (!found && !deepest_partial.empty()) result["deepest_partial"]=model.encode(deepest_partial);
    write_text_atomic((fs::path(opts.output)/"result.json").string(),json_dump(result,2));
    if (!opts.no_scad && pb.cfg.produce_scad)
        write_text_atomic((fs::path(opts.output)/"preview.scad").string(),preview.str());
    cout<<"status="<<status<<"\nlayouts="<<found<<"\nface_equation_checks="<<match_count<<"\nruntime_sec="<<runtime<<"\n";
    return 0;
