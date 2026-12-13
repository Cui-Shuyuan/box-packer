// Split from face_tiling.cpp; included inside face_tiling::run.
// Layout-graph diagnostics and rearrangement reporting.
    if (graph_search_result) {
        auto remaining_json=[&](const Layout& layout) {
            Json out(Json::Object{});
            vector<int> counts(pb.parts.size());
            for (size_t t=0;t<counts.size();++t) counts[t]=pb.parts[t].quantity;
            for (const auto& tile : layout)
                if (tile.type<counts.size()) --counts[tile.type];
            for (size_t t=0;t<counts.size();++t)
                if (counts[t]>0) out[pb.parts[t].id]=static_cast<int64_t>(counts[t]);
            return out;
        };
        Json graphics_events(Json::Array{});
        size_t accepted_layouts_shown=0;
        for (size_t ei=0;ei<graph_search_result->arrangement_audits.size();++ei) {
            const auto& audit=graph_search_result->arrangement_audits[ei];
            Json event(Json::Object{});
            event["kind"]=audit.kind;
            event["new_layout"]=audit.new_layout;
            event["elapsed_sec"]=audit.elapsed_sec;
            event["before_parts"]=static_cast<int64_t>(audit.before.size());
            event["after_parts"]=static_cast<int64_t>(audit.after.size());
            event["preserved_unrelated_parts"]=static_cast<int64_t>(audit.preserved);
            event["target_added_count"]=static_cast<int64_t>(audit.target_added);
            event["changed_pose_part_count"]=static_cast<int64_t>(audit.changed_from.size());
            event["requested_release_count"]=static_cast<int64_t>(audit.requested_release.size());
            event["release_closure_count"]=static_cast<int64_t>(audit.release_closure.size());
            event["support_closure_added"]=static_cast<int64_t>(
                audit.release_closure.size()>audit.requested_release.size() ?
                audit.release_closure.size()-audit.requested_release.size() : 0);
            Json requested(Json::Array{}),closure(Json::Array{}),sequence(Json::Array{});
            for (size_t index : audit.requested_release)
                if (index<audit.before.size()) requested.push_back(pb.parts[audit.before[index].type].id);
            for (size_t index : audit.release_closure)
                if (index<audit.before.size()) closure.push_back(pb.parts[audit.before[index].type].id);
            for (size_t type : audit.release_sequence_types)
                if (type<pb.parts.size()) sequence.push_back(pb.parts[type].id);
            event["requested_release_parts"]=move(requested);
            event["release_closure_parts"]=move(closure);
            event["release_sequence_types"]=move(sequence);
            if (audit.target_type<pb.parts.size())
                event["target_type_id"]=pb.parts[audit.target_type].id;
            Json changed(Json::Array{});
            map<size_t,deque<size_t>> available_after;
            for (size_t idx : audit.changed_to)
                if (idx<audit.after.size()) available_after[audit.after[idx].type].push_back(idx);
            for (size_t from_idx : audit.changed_from) {
                if (from_idx>=audit.before.size()) continue;
                Json row(Json::Object{});
                row["before_index"]=static_cast<int64_t>(from_idx);
                row["before"]=probe_tile_json(model,audit.before[from_idx]);
                auto found=available_after.find(audit.before[from_idx].type);
                if (found!=available_after.end() && !found->second.empty()) {
                    const size_t to_idx=found->second.front();
                    found->second.pop_front();
                    row["after_index"]=static_cast<int64_t>(to_idx);
                    row["after"]=probe_tile_json(model,audit.after[to_idx]);
                }
                changed.push_back(move(row));
            }
            event["changed_pose_parts"]=move(changed);
            const bool show_layout=ei<4 ||
                (audit.new_layout && accepted_layouts_shown<12);
            if (show_layout) {
                Json before(Json::Array{}),after(Json::Array{});
                for (const auto& tile : audit.before) before.push_back(probe_tile_json(model,tile));
                for (const auto& tile : audit.after) after.push_back(probe_tile_json(model,tile));
                event["before_layout"]=move(before);
                event["after_layout"]=move(after);
                if (audit.new_layout) ++accepted_layouts_shown;
            }
            graphics_events.push_back(move(event));
        }
        Json batches(Json::Object{});
        for (size_t t=0;t<graph_search_result->type_batches.size();++t)
            if (graph_search_result->type_batches[t])
                batches[pb.parts[t].id]=static_cast<int64_t>(graph_search_result->type_batches[t]);
        auto node_event_json=[&](const LayoutGraphNodeEvent& event) {
            Json row(Json::Object{});
            row["node_id"]=static_cast<int64_t>(event.id);
            row["parent_id"]=event.parent_id==numeric_limits<size_t>::max() ?
                Json(nullptr) : Json(static_cast<int64_t>(event.parent_id));
            row["operation"]=event.operation;
            if (event.target_type<pb.parts.size())
                row["target_type_id"]=pb.parts[event.target_type].id;
            row["parts"]=static_cast<int64_t>(event.parts);
            row["elapsed_sec"]=event.elapsed_sec;
            Json placements(Json::Array{});
            for (const auto& tile : event.layout) placements.push_back(probe_tile_json(model,tile));
            row["layout"]=move(placements);
            return row;
        };
        Json example_chain(Json::Array{});
        for (const auto& event : graph_search_result->example_chain)
            example_chain.push_back(node_event_json(event));
        Json graph(Json::Object{});
        graph["schema"]="face-layout-graph-search/v1";
        graph["mode"]="single_step_floating_layout_graph";
        graph["start"]=graph_search_result->seed_parts==0
            ? (graph_search_result->explicit_seed ? "explicit_empty_layout" : "empty_box")
            : "layout_seed";
        graph["start_parts"]=static_cast<int64_t>(graph_search_result->seed_parts);
        graph["explicit_seed"]=graph_search_result->explicit_seed;
        if (!graph_search_result->seed_file.empty())
            graph["seed_file"]=graph_search_result->seed_file;
        graph["node"]="valid_partial_box_layout";
        graph["edges"]=Json(Json::Array{"add_one_part","remove_one_part","change_one_part_pose"});
        graph["queue_policy"]="depth_ranked_round_robin_with_freed_space_boost_and_blocker_scan_share";
        graph["node_ownership"]="single_shared_layout_graph";
        graph["producer_state"]="one_shared_producer_per_node_operation";
        graph["candidate_staging"]="bounded_immediate_graph_insertion";
        graph["queue_capacity"]=static_cast<int64_t>(graph_search_result->queue_capacity);
        graph["memory_guard_mb"]=graph_search_result->memory_guard_mb;
        graph["memory_guard_hit"]=graph_search_result->memory_guard_hit;
        graph["graph_diagnostics"]=graph_search_result->graph_diagnostics;
        if(graph_search_result->internal_lns_enabled)
            graph["internal_lns"]=graph_search_result->internal_lns_diagnostics;
        graph["found"]=graph_search_result->found;
        graph["zero_lid_reached"]=graph_search_result->zero_lid_reached;
        graph["timed_out"]=graph_search_result->timed_out;
        graph["exhausted"]=graph_search_result->exhausted;
        graph["interrupted_generations"]=graph_search_result->interrupted_generations;
        graph["max_placed"]=static_cast<int64_t>(graph_search_result->max_placed);
        graph["max_placed_remaining"]=remaining_json(
            graph_search_result->max_placed_layout);
        graph["best_partial_parts"]=static_cast<int64_t>(graph_search_result->best_layout.size());
        graph["best_partial_remaining"]=remaining_json(graph_search_result->best_layout);
        graph["first_advance_sec"]=graph_search_result->first_advance_sec;
        graph["unique_layouts"]=static_cast<int64_t>(graph_search_result->unique_layouts);
        graph["expanded_tasks"]=static_cast<int64_t>(graph_search_result->expanded);
        graph["generated_children"]=static_cast<int64_t>(graph_search_result->generated);
        graph["add_edges"]=static_cast<int64_t>(graph_search_result->add_edges);
        graph["single_release_add_edges"]=static_cast<int64_t>(graph_search_result->single_release_edges);
        graph["joint_release_add_edges"]=static_cast<int64_t>(graph_search_result->joint_release_edges);
        graph["validated_rearrangements"]=static_cast<int64_t>(graph_search_result->validated_rearrangements);
        graph["accepted_rearrangement_layouts"]=static_cast<int64_t>(graph_search_result->accepted_rearrangements);
        graph["duplicate_edges"]=static_cast<int64_t>(graph_search_result->duplicate_edges);
        graph["unfinished_candidate_generations"]=static_cast<int64_t>(graph_search_result->unfinished_candidate_generations);
        graph["unfinished_rearrangements"]=static_cast<int64_t>(graph_search_result->unfinished_rearrangements);
        graph["candidate_cache_hits"]=static_cast<int64_t>(graph_search_result->candidate_cache_hits);
        graph["candidate_cache_misses"]=static_cast<int64_t>(graph_search_result->candidate_cache_misses);
        graph["recovery_trials"]=static_cast<int64_t>(graph_search_result->recovery_trials);
        graph["pending_tasks_at_exit"]=static_cast<int64_t>(graph_search_result->pending_tasks);
        graph["queue_dropped_tasks"]=static_cast<int64_t>(graph_search_result->queue_dropped);
        graph["equations_auxiliary"]=static_cast<int64_t>(graph_search_result->equations);
        graph["target_cavity_probe_calls"]=static_cast<int64_t>(graph_search_result->target_probe_calls);
        graph["target_cavity_probe_hits"]=static_cast<int64_t>(graph_search_result->target_probe_hits);
        graph["target_cavity_probe_interrupted"]=static_cast<int64_t>(graph_search_result->target_probe_interrupted);
        graph["support_closure_additions"]=static_cast<int64_t>(graph_search_result->support_closure_additions);
        {
            graph["floating_search_nodes"]=true;
            graph["support_required_during_search"]=false;
            graph["auto_drop_during_search"]=false;
            graph["gravity_drop_after_complete"]=true;
            Json progress(Json::Array{});
            for (const auto& [parts,seconds] : graph_search_result->first_part_count_sec)
                progress.push_back(Json::Object{
                    {"parts",static_cast<int64_t>(parts)},{"first_seen_sec",seconds}});
            graph["progress_by_part_count"]=move(progress);
            if (model.improve_after_solution) {
                Json::Array improvements;
                for (const auto& improvement : graph_search_result->improvements) {
                    improvements.push_back(Json::Object{
                        {"elapsed_sec",improvement.elapsed_sec},
                        {"lid_lift_mm",improvement.lid_lift_mm},
                        {"world_height_mm",model.fixed_floor_z+layout_height(improvement.layout)}
                    });
                }
                graph["lid_improvements"]=move(improvements);
            }
            graph["single_step_add_edges"]=static_cast<int64_t>(graph_search_result->single_step_add_edges);
            graph["single_step_remove_edges"]=static_cast<int64_t>(graph_search_result->single_step_remove_edges);
            graph["single_step_move_edges"]=static_cast<int64_t>(graph_search_result->single_step_move_edges);
            graph["executed_move_edges"]=static_cast<int64_t>(graph_search_result->executed_move_edges);
            graph["move_tasks_scheduled"]=static_cast<int64_t>(graph_search_result->move_tasks);
            graph["neighbor_scans"]=static_cast<int64_t>(graph_search_result->neighbor_scans);
            graph["neighbor_pages_read"]=static_cast<int64_t>(graph_search_result->neighbor_pages);
            graph["neighbor_target_tasks"]=static_cast<int64_t>(graph_search_result->neighbor_target_tasks);
            graph["neighbor_continuation_started"]=static_cast<int64_t>(graph_search_result->neighbor_continuation_started);
            graph["neighbor_continuation_children"]=static_cast<int64_t>(graph_search_result->neighbor_continuation_children);
            graph["neighbor_continuation_enabled"]=graph_search_result->neighbor_continuation_enabled;
            graph["neighbor_continuation_mode"]=graph_search_result->neighbor_continuation_enabled
                ? "link_and_add_continuation" : "link_only";
            graph["neighbor_matches"]=static_cast<int64_t>(graph_search_result->neighbor_matches);
            graph["neighbor_new_links"]=static_cast<int64_t>(graph_search_result->neighbor_new_links);
            graph["candidate_order_randomized"]=graph_search_result->candidate_order_randomized;
            graph["candidate_random_seed"]=static_cast<int64_t>(graph_search_result->candidate_random_seed);
            graph["hard_height_prune"]=Json(Json::Object{
                {"enabled",graph_search_result->hard_height_prune_enabled},
                {"policy","reject_new_nodes_above_live_incumbent_and_skip_obsolete_queued_nodes"},
                {"final_height_limit_mm",graph_search_result->final_height_limit_mm},
                {"pruned_children",static_cast<int64_t>(graph_search_result->height_pruned_children)},
                {"complete_candidates_rejected_at_threshold",static_cast<int64_t>(
                    graph_search_result->complete_layouts_rejected_at_threshold)},
                {"incumbent_rediscoveries",static_cast<int64_t>(
                    graph_search_result->incumbent_rediscoveries)},
                {"skipped_obsolete_tasks",static_cast<int64_t>(graph_search_result->obsolete_tasks_skipped)},
                {"purged_obsolete_tasks",static_cast<int64_t>(graph_search_result->obsolete_tasks_purged)},
                {"final_active_nodes",static_cast<int64_t>(graph_search_result->final_active_nodes)},
                {"final_obsolete_nodes",static_cast<int64_t>(graph_search_result->final_obsolete_nodes)},
                {"incumbent_files_written",static_cast<int64_t>(graph_search_result->incumbent_files_written)}});
            graph["wall_escape"]=Json(Json::Object{
                {"enabled",graph_search_result->wall_escape_enabled},
                {"policy","stagnation_triggered_macro_remove_and_focused_readd"},
                {"completeness","heuristic_not_global_proof"},
                {"stagnation_expansions",static_cast<int64_t>(graph_search_result->wall_stagnation_expansions)},
                {"wall_events",static_cast<int64_t>(graph_search_result->wall_events)},
                {"escape_trials",static_cast<int64_t>(graph_search_result->escape_trials)},
                {"removed_parts",static_cast<int64_t>(graph_search_result->escape_removed_parts)},
                {"focused_add_tasks",static_cast<int64_t>(graph_search_result->escape_add_tasks)},
                {"escape_improvements",static_cast<int64_t>(graph_search_result->escape_improvements)},
                {"max_escape_level",static_cast<int64_t>(graph_search_result->wall_max_escape_level)},
                {"full_restarts",static_cast<int64_t>(graph_search_result->wall_full_restarts)},
                {"repair_lateral_limit",static_cast<int64_t>(graph_search_result->repair_lateral_limit)},
                {"repair_lateral_rejections",static_cast<int64_t>(graph_search_result->repair_lateral_rejections)}});
            graph["graph_node_limit_hit"]=graph_search_result->resource_limit_hit;
            graph["validated_single_step_adjustments"]=static_cast<int64_t>(
                graph_search_result->single_step_add_edges+
                graph_search_result->single_step_remove_edges+
                graph_search_result->executed_move_edges);
            graph["blocker_scans"]=static_cast<int64_t>(graph_search_result->blocker_scans);
            graph["index_full_lookups"]=static_cast<int64_t>(graph_search_result->index_full_lookups);
            graph["index_drop_lookups"]=static_cast<int64_t>(graph_search_result->index_drop_lookups);
            graph["index_full_hits"]=static_cast<int64_t>(graph_search_result->index_full_hits);
            graph["index_drop_hits"]=static_cast<int64_t>(graph_search_result->index_drop_hits);
            graph["index_bucket_nodes_visited"]=static_cast<int64_t>(graph_search_result->index_bucket_nodes_visited);
            graph["index_neighbor_queries"]=static_cast<int64_t>(graph_search_result->index_neighbor_queries);
            graph["index_explicit_edges"]=static_cast<int64_t>(graph_search_result->index_explicit_edges);
            graph["index_peak_drop_bucket"]=static_cast<int64_t>(graph_search_result->index_peak_bucket);
            graph["candidate_generation_sec"]=graph_search_result->candidate_generation_sec;
            const auto& phase_totals=graph_search_result->candidate_phase_totals;
            const auto phase_ns=[&](ProfilePhase phase) {
                return phase_totals.ns[static_cast<size_t>(phase)];
            };
            const uint64_t feature_exposure_ns=phase_ns(ProfilePhase::feature_exposure);
            const uint64_t catalog_index_ns=phase_ns(ProfilePhase::contact_index);
            const uint64_t contact_pair_scan_ns=phase_ns(ProfilePhase::contact_pairs);
            const uint64_t slide_collision_ns=phase_ns(ProfilePhase::slide_collision_sweep);
            const uint64_t equation_solve_ns=phase_ns(ProfilePhase::equations);
            const uint64_t vertical_interval_ns=phase_ns(ProfilePhase::vertical_intervals);
            const uint64_t pose_validation_ns=phase_ns(ProfilePhase::pose_validation)+
                phase_ns(ProfilePhase::fit_bounds)+phase_ns(ProfilePhase::polygon_collision)+
                phase_ns(ProfilePhase::horizontal_overlap);
            const uint64_t candidate_dedup_ns=phase_ns(ProfilePhase::candidate_dedup);
            const uint64_t attributed_ns=feature_exposure_ns+catalog_index_ns+
                contact_pair_scan_ns+slide_collision_ns+equation_solve_ns+
                vertical_interval_ns+pose_validation_ns+candidate_dedup_ns;
            uint64_t profiled_total_ns=0;
            for (const auto ns : phase_totals.ns) profiled_total_ns+=ns;
            const uint64_t measured_total_ns=static_cast<uint64_t>(
                max(0.,graph_search_result->candidate_generation_sec)*1e9);
            const uint64_t unattributed_ns=measured_total_ns>attributed_ns
                ? measured_total_ns-attributed_ns : 0;
            Json exclusive_phases(Json::Object{});
            exclusive_phases["feature_exposure_checks"]=feature_exposure_ns/1e9;
            exclusive_phases["catalog_index"]=catalog_index_ns/1e9;
            exclusive_phases["contact_pair_scan"]=contact_pair_scan_ns/1e9;
            exclusive_phases["slide_trim_and_collision_sweep"]=slide_collision_ns/1e9;
            exclusive_phases["equation_solving"]=equation_solve_ns/1e9;
            exclusive_phases["vertical_interval_solving"]=vertical_interval_ns/1e9;
            exclusive_phases["pose_validation"]=pose_validation_ns/1e9;
            exclusive_phases["candidate_dedup"]=candidate_dedup_ns/1e9;
            exclusive_phases["attributed_sum"]=attributed_ns/1e9;
            exclusive_phases["unattributed"]=unattributed_ns/1e9;
            exclusive_phases["attributed_plus_unattributed"]=
                (attributed_ns+unattributed_ns)/1e9;
            exclusive_phases["profiled_total"]=profiled_total_ns/1e9;
            exclusive_phases["profiler_measurement_gap"]=
                max(0.,graph_search_result->candidate_generation_sec-
                    profiled_total_ns/1e9);
            exclusive_phases["measured_candidate_generation"]=
                graph_search_result->candidate_generation_sec;
            Json candidate_timing(Json::Object{});
            candidate_timing["catalog_builds"]=static_cast<int64_t>(graph_search_result->catalog_builds);
            candidate_timing["catalog_reuses"]=static_cast<int64_t>(graph_search_result->catalog_reuses);
            candidate_timing["catalog_build_sec"]=graph_search_result->catalog_build_sec;
            candidate_timing["planar_solves"]=static_cast<int64_t>(graph_search_result->planar_solves);
            candidate_timing["planar_solve_sec"]=graph_search_result->planar_solve_sec;
            candidate_timing["z_interval_queries"]=static_cast<int64_t>(graph_search_result->z_interval_queries);
            candidate_timing["z_interval_cache_hits"]=static_cast<int64_t>(graph_search_result->z_interval_cache_hits);
            candidate_timing["z_interval_sec"]=graph_search_result->z_interval_sec;
            candidate_timing["candidate_validation_checks"]=static_cast<int64_t>(graph_search_result->validation_checks);
            candidate_timing["candidate_validation_sec"]=graph_search_result->validation_sec;
            candidate_timing["catalog_resumes"]=static_cast<int64_t>(graph_search_result->catalog_resumes);
            candidate_timing["completed_segment_skips"]=static_cast<int64_t>(graph_search_result->completed_segment_skips);
            candidate_timing["dropped_tasks"]=static_cast<int64_t>(graph_search_result->dropped_tasks);
            candidate_timing["exclusive_phase_seconds"]=move(exclusive_phases);
            graph["candidate_timing_breakdown"]=move(candidate_timing);
            graph["beam_search"]=Json(Json::Object{
                {"enabled",graph_search_result->beam_enabled},
                {"mode",graph_search_result->beam_mode},
                {"policy",graph_search_result->strict_layer_barrier
                    ? "strict_add_only_layer_barrier_iterative_widening"
                    : "per_depth_online_beam_iterative_widening"},
                {"start_width",static_cast<int64_t>(graph_search_result->beam_width_start)},
                {"final_width",static_cast<int64_t>(graph_search_result->beam_width_final)},
                {"passes",static_cast<int64_t>(graph_search_result->beam_passes)},
                {"deferred_nodes",static_cast<int64_t>(graph_search_result->beam_deferred_nodes)},
                {"promoted_nodes",static_cast<int64_t>(graph_search_result->beam_promoted_nodes)},
                {"frontier_exhausted",graph_search_result->beam_frontier_exhausted},
                {"width_cap_hit",graph_search_result->beam_width_cap_hit},
                {"strict_layer_barrier",graph_search_result->strict_layer_barrier},
                {"strict_layers_processed",static_cast<int64_t>(graph_search_result->strict_layers_processed)},
                {"strict_new_nodes_expanded",static_cast<int64_t>(graph_search_result->strict_new_nodes_expanded)},
                {"strict_suppressed_local_tasks",static_cast<int64_t>(graph_search_result->strict_suppressed_local_tasks)},
                {"strict_height_pruned_nodes",static_cast<int64_t>(graph_search_result->strict_height_pruned_nodes)},
                {"post_beam_repair_ran",graph_search_result->post_beam_repair_ran},
                {"post_beam_repair_seeded_tasks",static_cast<int64_t>(graph_search_result->post_beam_repair_seeded_tasks)},
                {"post_beam_repair_expanded_tasks",static_cast<int64_t>(graph_search_result->post_beam_repair_expanded_tasks)}});
            graph["height_repair"]=Json(Json::Object{
                {"enabled",graph_search_result->height_repair_enabled},
                {"policy","after_incumbent_over_limit_moves_only_non_increasing_top"},
                {"completeness","heuristic_not_global_proof"},
                {"nodes_started",static_cast<int64_t>(graph_search_result->height_repair_nodes_started)},
                {"moves_scheduled",static_cast<int64_t>(graph_search_result->height_repair_moves_scheduled)},
                {"children_kept",static_cast<int64_t>(graph_search_result->height_repair_children)},
                {"lateral_children",static_cast<int64_t>(graph_search_result->height_repair_lateral_children)},
                {"lateral_rejections",static_cast<int64_t>(graph_search_result->repair_lateral_rejections)},
                {"lateral_limit",static_cast<int64_t>(graph_search_result->repair_lateral_limit)},
                {"down_children",static_cast<int64_t>(graph_search_result->height_repair_down_children)},
                {"upward_rejections",static_cast<int64_t>(graph_search_result->height_repair_upward_rejections)},
                {"failed_nodes",static_cast<int64_t>(graph_search_result->height_repair_failed_nodes)},
                {"limit_updates",static_cast<int64_t>(graph_search_result->height_limit_updates)},
                {"final_height_limit_mm",graph_search_result->final_height_limit_mm}});
            Json axis_box_routing=Json(Json::Object{
                {"precheck_calls",static_cast<int64_t>(graph_search_result->axis_box_precheck_calls)},
                {"precheck_rejections",static_cast<int64_t>(graph_search_result->axis_box_precheck_rejections)},
                {"precheck_accepts",static_cast<int64_t>(graph_search_result->axis_box_precheck_accepts)},
                {"exact_aabb_fallback_calls",static_cast<int64_t>(graph_search_result->axis_box_fallback_calls)},
                {"exact_aabb_fallback_poses",static_cast<int64_t>(graph_search_result->axis_box_fallback_poses)},
                {"blocker_single_removal_checks",static_cast<int64_t>(graph_search_result->axis_box_blocker_checks)},
                {"single_removal_openers",static_cast<int64_t>(graph_search_result->axis_box_single_opening_blockers)},
                {"unique_opening_layouts",static_cast<int64_t>(graph_search_result->axis_box_opening_layouts)},
                {"pair_release_scans",static_cast<int64_t>(graph_search_result->axis_box_pair_release_scans)},
                {"pair_release_nodes",static_cast<int64_t>(graph_search_result->axis_box_pair_release_nodes)},
                {"targeted_pair_attempts",static_cast<int64_t>(graph_search_result->axis_box_targeted_pair_attempts)},
                {"targeted_pair_success",static_cast<int64_t>(graph_search_result->axis_box_targeted_pair_success)}});
            Json axis_box_openers(Json::Array{});
            for (const size_t type : graph_search_result->axis_box_single_opener_types)
                if (type<pb.parts.size()) axis_box_openers.push_back(pb.parts[type].id);
            axis_box_routing["single_removal_opener_type_ids"]=move(axis_box_openers);
            graph["axis_box_target_routing"]=move(axis_box_routing);
            // Backward-compatible alias for the previous technology-only run.
            graph["technology_target_routing"]=graph["axis_box_target_routing"];
            graph["queue_peak"]=static_cast<int64_t>(graph_search_result->queue_peak);
            graph["queue_dropped_tasks"]=static_cast<int64_t>(graph_search_result->dropped_tasks);
            graph["truncated_tasks"]=static_cast<int64_t>(graph_search_result->truncated_tasks);
            graph["failure_reason"]=graph_search_result->failure_reason;
            graph["root_first_candidates"]=static_cast<int64_t>(graph_search_result->root_first_candidates);
            graph["root_first_contact_equations"]=static_cast<int64_t>(graph_search_result->root_first_equations);
            graph["node_events_recorded"]=static_cast<int64_t>(graph_search_result->node_events.size());
            graph["example_node_chain"]=move(example_chain);
            Json move_chain(Json::Array{});
            for (const auto& event : graph_search_result->move_then_add_chain)
                move_chain.push_back(node_event_json(event));
            graph["move_then_add_chain"]=move(move_chain);
            Json move_examples(Json::Array{});
            for (const auto& audit : graph_search_result->move_examples) {
                Json row(Json::Object{});
                row["kind"]=audit.kind;
                row["moved_type_id"]=audit.target_type<pb.parts.size() ?
                    Json(pb.parts[audit.target_type].id) : Json(nullptr);
                row["before_parts"]=static_cast<int64_t>(audit.before.size());
                row["after_parts"]=static_cast<int64_t>(audit.after.size());
                row["preserved_unrelated_parts"]=static_cast<int64_t>(audit.preserved);
                row["changed_pose_part_count"]=static_cast<int64_t>(audit.changed_from.size());
                row["elapsed_sec"]=audit.elapsed_sec;
                Json changed(Json::Array{});
                map<size_t,deque<size_t>> available_after;
                for (size_t index : audit.changed_to)
                    if (index<audit.after.size())
                        available_after[audit.after[index].type].push_back(index);
                for (size_t from_index : audit.changed_from) {
                    if (from_index>=audit.before.size()) continue;
                    Json item(Json::Object{});
                    item["before_index"]=static_cast<int64_t>(from_index);
                    item["before"]=probe_tile_json(model,audit.before[from_index]);
                    auto found=available_after.find(audit.before[from_index].type);
                    if (found!=available_after.end() && !found->second.empty()) {
                        const size_t to_index=found->second.front();
                        found->second.pop_front();
                        item["after_index"]=static_cast<int64_t>(to_index);
                        item["after"]=probe_tile_json(model,audit.after[to_index]);
                    }
                    changed.push_back(move(item));
                }
                row["changed_pose_parts"]=move(changed);
                Json before(Json::Array{}),after(Json::Array{});
                for (const auto& tile : audit.before) before.push_back(probe_tile_json(model,tile));
                for (const auto& tile : audit.after) after.push_back(probe_tile_json(model,tile));
                row["before_layout"]=move(before);
                row["after_layout"]=move(after);
                move_examples.push_back(move(row));
            }
            graph["move_examples"]=move(move_examples);
            Json neighbor_resume(Json::Array{});
            for (const auto& example : graph_search_result->neighbor_resume_examples) {
                Json row(Json::Object{});
                row["source_node_id"]=static_cast<int64_t>(example.source_node_id);
                row["neighbor_node_id"]=static_cast<int64_t>(example.neighbor_node_id);
                if (example.target_type<pb.parts.size())
                    row["target_type_id"]=pb.parts[example.target_type].id;
                row["drop_bucket_offset"]=static_cast<int64_t>(example.bucket_offset);
                row["reused_existing_progress"]=example.reused_existing_progress;
                row["neighbor_parts"]=static_cast<int64_t>(example.parts);
                row["elapsed_sec"]=example.elapsed_sec;
                neighbor_resume.push_back(move(row));
            }
            graph["neighbor_resume_examples"]=move(neighbor_resume);
            Json floating_examples(Json::Array{});
            for (const auto& event : graph_search_result->floating_node_examples)
                floating_examples.push_back(node_event_json(event));
            graph["floating_node_examples"]=move(floating_examples);
            Json remove_examples(Json::Array{});
            for (const auto& audit : graph_search_result->remove_preservation_examples) {
                Json row(Json::Object{});
                row["kind"]=audit.kind;
                row["removed_type_id"]=audit.target_type<pb.parts.size() ?
                    Json(pb.parts[audit.target_type].id) : Json(nullptr);
                row["before_parts"]=static_cast<int64_t>(audit.before.size());
                row["after_parts"]=static_cast<int64_t>(audit.after.size());
                row["preserved_unrelated_parts"]=static_cast<int64_t>(audit.preserved);
                row["elapsed_sec"]=audit.elapsed_sec;
                Json before(Json::Array{}), after(Json::Array{});
                for (const auto& tile : audit.before) before.push_back(probe_tile_json(model,tile));
                for (const auto& tile : audit.after) after.push_back(probe_tile_json(model,tile));
                row["before_layout"]=move(before);
                row["after_layout"]=move(after);
                remove_examples.push_back(move(row));
            }
            graph["remove_preservation_examples"]=move(remove_examples);
            if (graph_search_result->found) {
                Json floating(Json::Array{});
                for (const auto& tile : graph_search_result->floating_solution)
                    floating.push_back(probe_tile_json(model,tile));
                graph["floating_solution_before_gravity_drop"]=move(floating);
            }
        }
        graph["type_candidate_child_counts"]=move(batches);
        Json attempts(Json::Object{});
        for (size_t t=0;t<graph_search_result->type_attempts.size();++t)
            if (graph_search_result->type_attempts[t])
                attempts[pb.parts[t].id]=static_cast<int64_t>(graph_search_result->type_attempts[t]);
        graph["type_candidate_generation_attempts"]=move(attempts);
        graph["rearrangement_events"]=move(graphics_events);
        result["layout_graph_search"]=move(graph);
        result["search_start"]=Json::Object{
            {"mode",graph_search_result->seed_parts==0
                ? (graph_search_result->explicit_seed ? "explicit_empty_layout" : "empty_box")
                : "layout_seed"},
            {"parts",static_cast<int64_t>(graph_search_result->seed_parts)},
            {"seed_file",graph_search_result->explicit_seed
                ? Json(graph_search_result->seed_file) : Json(nullptr)}};
        result["result_record_policy"]=
            "first complete solution, then only complete layouts with strictly lower gravity-dropped top height";
        result["max_placed"]=static_cast<int64_t>(max_placed);
        result["max_placed_layout"]=model.encode(
            graph_search_result->max_placed_layout);
        result["max_placed_remaining"]=remaining_json(
            graph_search_result->max_placed_layout);
        result["best_partial_parts"]=static_cast<int64_t>(graph_search_result->best_layout.size());
        result["best_partial_remaining"]=remaining_json(graph_search_result->best_layout);
        result["first_advance_sec"]=graph_search_result->first_advance_sec;
        if (!graph_search_result->type_attempts.empty()) {
            Json batches_alias(Json::Object{});
            for (size_t t=0;t<graph_search_result->type_attempts.size();++t)
                if (graph_search_result->type_attempts[t])
                    batches_alias[pb.parts[t].id]=static_cast<int64_t>(graph_search_result->type_attempts[t]);
            result["part_batches"]=move(batches_alias);
        }
        Json workers(Json::Array{});
        workers.push_back(Json::Object{{"expanded",static_cast<int64_t>(graph_search_result->expanded)},
            {"registered",static_cast<int64_t>(graph_search_result->generated)},
            {"duplicates",static_cast<int64_t>(graph_search_result->duplicate_edges)},
            {"batches",static_cast<int64_t>(graph_search_result->expanded)},
            {"backtracks",0},{"same_depth_switches",0},{"yielded_batches",0}});
        result["worker_stats"]=move(workers);
        result["peak_active_workers"]=static_cast<int64_t>(threads);
    }
