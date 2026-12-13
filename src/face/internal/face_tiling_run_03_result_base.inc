// Split from face_tiling.cpp; included inside face_tiling::run.
// Solution collection, status and base result fields.
    const bool complete=model.layout_graph_search
        ? (graph_search_result && graph_search_result->exhausted)
        : pending.empty();
    Json solutions(Json::Array{});
    ostringstream preview;
    preview<<"Show = 1;\n";
    preview<<"color([.6,.7,.85,.35]) translate([0,0,-.4]) cube(["
           <<model.width<<","<<model.depth<<",.4]);\n";
    const array<const char*,7> colors={"#ca5c45","#326da2","#db9c30","#459984","#805cb1","#e1af62","#79ab49"};
    double lowest_top=numeric_limits<double>::infinity();
    size_t closed_count=0;
    Json layout_heights(Json::Array{});
    const auto emit_solution=[&](const Layout& layout) {
        if (layout.size()!=model.quantity) return;
        double top=0;
        for (const auto& tile : layout) top=max(top,tile.top());
        lowest_top=min(lowest_top,top);
        if (top<=pb.boxH+geometric_epsilon) ++closed_count;
        layout_heights.push_back(top);
        solutions.push_back(model.encode(layout));
        if (opts.no_scad || !pb.cfg.produce_scad) return;
        preview<<"if (Show == "<<solutions.a().size()<<") {\n";
        for (size_t i=0; i<layout.size(); ++i) {
            const auto& tile=layout[i];
            Json vertices(Json::Array{}), paths(Json::Array{});
            auto add_ring=[&](const vector<Vec2>& ring) {
                Json indices(Json::Array{});
                for (Vec2 q : ring) {
                    indices.push_back(vertices.a().size());
                    vertices.push_back(Json::Array{q.x,q.y});
                }
                paths.push_back(move(indices));
            };
            add_ring(tile.poly().outer);
            for (const auto& hole : tile.poly().holes) add_ring(hole);
            preview<<"  color(\""<<colors[i%colors.size()]<<"\") translate([0,0,"<<tile.z
                   <<"]) linear_extrude("<<tile.height<<") polygon("<<json_dump(vertices,0)
                   <<","<<json_dump(paths,0)<<");\n";
        }
        preview<<"}\n";
    };
    if (model.layout_graph_search && model.improve_after_solution && graph_search_result) {
        for (const auto& improvement : graph_search_result->improvements)
            emit_solution(improvement.layout);
    } else {
        for (const auto& [key,layout] : next) emit_solution(layout);
    }
    const string status=[&] {
        if (graph_search_result) {
            const auto& graph=*graph_search_result;
            if (graph.found && !model.improve_after_solution) return "solution_limit_reached";
            if (graph.zero_lid_reached) return "zero_lid_reached";
            if (graph.exhausted) return "contact_groups_exhausted";
            if (graph.resource_limit_hit) return "resource_limit_reached";
            if (graph.timed_out) return "time_limit_reached";
            if (graph.dropped_tasks) return "resource_limit_reached";
            return "frontier_incomplete";
        }
        if (lowest_top <= pb.boxH+geometric_epsilon) return "zero_lid_reached";
        if (first_only && !model.improve_after_solution && !solutions.a().empty()) return "solution_limit_reached";
        if (!complete) return "time_limit_reached";
        if (model.use_contact_events) return "contact_events_exhausted";
        if (model.min_contact_faces==2 || model.fitted_contact_bands ||
            model.fixed_support_fallback || model.geometric_packing) return "representatives_exhausted";
        return solutions.a().empty() ? "exhausted_no_solution" : "exhausted";
    }();
    const size_t found=solutions.a().size();
    Json result=Json::Object{{"schema","face-tiling/v1"},{"status",status},
        {"first_solution_only",first_only},
        {"complete_under_contact_model",complete && model.min_contact_faces==3 && !model.max_anchor_faces
            && !model.fitted_contact_bands && !model.fixed_support_fallback && !model.geometric_packing},
        {"representative_search_exhausted",complete && !model.use_contact_events},{"min_contact_faces",model.min_contact_faces},
        {"fitted_contact_bands",model.fitted_contact_bands},
        {"fitted_contact_fallback_only",model.fitted_contact_fallback_only},
        {"fixed_support_fallback",model.fixed_support_fallback},
        {"rectangular_cavity_filter",model.rectangular_cavity_filter},
        {"moving_cover_method",model.local_rect_cover ? "precomputed_local_rectangles" : "rotated_outline_sweep"},
        {"cavity_method",model.cavity_constraints ? "forbidden_region_queries" : "subtract_rectangles"},
        {"lazy_candidate_batch",model.lazy_batch},
        {"lazy_reuse_workspace",model.lazy_batch!=0 && model.lazy_reuse_workspace},
        {"geometric_packing",model.geometric_packing},{"improve_after_solution",model.improve_after_solution},
        {"nominal_three_contacts",model.nominal_three_contacts},
        {"batch_by_part",model.batch_by_part},
        {"phase_order",model.use_contact_groups ? "strict_difficulty_order" :
            model.batch_by_part ? "rotating_types" :
            model.lazy_batch || model.geometric_packing ? "part_priority" : "staged"},
        {"prefer_nearest_third_face",model.min_contact_faces==2},
        {"scope",model.use_contact_groups ? "One representative per physical contact group with bottom support. Clip fixed-heading slides and analytic two-contact paths before testing further contacts."
                : model.nominal_three_contacts ? "One nominal pose per horizontal anchor and pair of nonparallel side anchors. Contact tolerances validate, and do not generate poses."
            : model.geometric_packing ? "Nonoverlapping input solids at representative geometry-derived poses. Contacts rank candidates."
            : model.min_contact_faces==2
            ? "Three faces determine a pose. With two, solve the continuous collision and support intervals and minimize distance to a real third face."
            : model.layered
            ? "Polygonal prisms with bottom support at floor or a prior top face and two nonparallel lateral face contacts."
            : (model.allow_endpoint_anchor
               ? "Pieces on the floor with one lateral contact plus an endpoint or second edge."
               : "Pieces on the floor with two nonparallel finite edge contacts per insertion.")},
        {"allow_endpoint_anchor",model.allow_endpoint_anchor},{"max_placed",max_placed},
        {"rank_wide_side_contacts",model.rank_wide_contacts},
        {"preferred_side_overlap_ratio",model.ratio},
        {"min_side_overlap_ratio",model.rank_wide_contacts ? 0.0 : model.ratio},
        {"min_support_overlap_ratio",model.support_ratio},
        {"max_anchor_faces_per_part",model.max_anchor_faces},
        {"use_contour_features",model.use_contour_features},
        {"contour_anchor_min_length_mm",model.contour_anchor_min_length_mm},
        {"contour_arc_candidate_min_length_mm",model.contour_arc_candidate_min_length_mm},
        {"contour_arc_candidate_min_radius_mm",model.contour_arc_candidate_min_radius_mm},
        {"contour_arc_tangent_samples",static_cast<int64_t>(model.contour_arc_tangent_samples)},
        {"contour_circle_tangent_samples",static_cast<int64_t>(model.contour_circle_tangent_samples)},
        {"contour_circle_contact_equations",model.contour_circle_contacts},
        {"curve_geometry",curve_geometry_stats(model.input)},
        {"contour_feature_metrics",model.contour_feature_stats()},
        {"collision_geometry_source","authoritative line/arc CurveProfile; derived point rings are acceleration only"},
        {"exact_concave_and_hole_geometry",true},
        {"polynomial_collision",model.polynomial_collision_stats()},
        {"cavity_metrics",model.cavity_metrics_stats()},
        {"largest_remaining_cavity_prune",model.cavity_prune_stats()},
        {"box_aabb_lookahead_prune",model.box_aabb_lookahead_stats()},
        {"candidate_reuse_probe",model.candidate_reuse_stats()},
        {"nearest_third_position_samples",0},
        {"layout_symmetry_dedup",model.symmetry},
        {"face_equation_checks",static_cast<int64_t>(match_count)},
        {"coordinate_grid_samples",0},{"angle_grid_samples",0},{"threads",threads},
        {"time_budget_sec",seconds},{"elapsed_sec",runtime},{"expanded_states",static_cast<int64_t>(expanded)},
        {"duplicates",static_cast<int64_t>(duplicate)},{"distinct_layouts",found},
        {"allow_layers",model.layered},{"room_inner_mm",Json::Array{pb.boxL,pb.boxW,pb.boxH}},
        {"absolute_max_height_mm",pb.zmax},{"closed_lid_layout_count",closed_count},
        {"solution_heights_mm",move(layout_heights)},{"solutions",move(solutions)}};
    if (!model.fixed_floor_support.empty()) {
        result["fixed_floor_frame"]=Json::Object{
            {"world_z_offset_mm",model.fixed_floor_z},
            {"world_box_height_mm",model.fixed_floor_z+pb.boxH},
            {"world_max_height_mm",model.fixed_floor_z+pb.zmax}
        };
    }
    if (model.root_face_first)
        result["root_face_first_poses"]=static_cast<int64_t>(model.root_face_first_poses.load(memory_order_relaxed));
