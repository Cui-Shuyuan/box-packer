// Split from face_tiling.cpp; included inside face_tiling::run.
// Input validation, model/checkpoint setup and search callbacks.
    if (!opts.ignore_types.empty())
        throw runtime_error("UNSUPPORTED: face-tiling requires the same complete input");
    Model model(pb,opts.local_rect_cover,opts.cavity_constraints,false);
    bool has_arc_profiles=false;
    for (const auto& forms : model.shapes)
        for (const auto& form : forms)
            if (form.poly.curve && form.poly.curve->has_arcs()) has_arc_profiles=true;
    if (has_arc_profiles) {
        // These optional backends still use monotone polygon sections. Reject
        // them for arc profiles rather than silently mixing representations.
        if (opts.largest_remaining_cavity_exact_prune)
            throw runtime_error("UNSUPPORTED: exact no-fit cavity pruning has not yet been ported to circular-arc profiles; disable --largest-remaining-cavity-exact-prune");
        if (opts.box_aabb_lookahead_prune)
            throw runtime_error("UNSUPPORTED: box AABB lookahead pruning is line-only; disable --box-aabb-lookahead-prune for circular-arc profiles");
        // Polynomial collision profiles are polygon-based acceleration. Exact
        // curve collision remains active, so simply disable the redundant path.
        model.polynomial_collision=false;
    }
    vector<StaticTypeInfo> contact_group_difficulty;
    if (model.use_contact_groups)
        contact_group_difficulty=score_part_difficulty(pb,model.width*model.depth);
    if (opts.hardest_first) {
        if (opts.hardest_first_context_switch)
            return hardest_first_context_switch_search(model,pb,opts);
        return opts.hardest_first_mrv
            ? hardest_first_search(model,pb,opts)
            : hardest_first_branching_search(model,pb,opts);
    }
    if (!opts.backtrack_seed.empty()) return backtrack_seed_search(model,opts);
    if (!opts.probe_seed.empty())
        return opts.probe_release ? probe_repair(model,opts) : probe_seed(model,opts);
    model.cavity_metrics=opts.cavity_metrics;
    model.cavity_line_localization=opts.cavity_line_localization;
    model.cavity_source_prescreen=opts.cavity_source_prescreen;
    if (opts.largest_remaining_cavity_prune) model.largest_remaining_cavity_prune=true;
    if (opts.largest_remaining_cavity_exact_prune) {
        model.enable_cavity_exact_prune();
    }
    else if (opts.largest_remaining_cavity_shape_prune) model.enable_cavity_dimension_prune();
    DeferredParts deferred;
    if (!opts.defer_types.empty()) {
        if (!model.batch_by_part || opts.convert_checkpoint)
            throw runtime_error("INVALID: --defer-type requires a geometric batch-by-part search");
        deferred.types.resize(pb.parts.size());
        for (const string& id : opts.defer_types) {
            const auto part=find_if(pb.parts.begin(),pb.parts.end(),[&](const auto& type) {return type.id==id;});
            if (part==pb.parts.end()) throw runtime_error("INVALID: unknown deferred type "+id);
            const size_t type=static_cast<size_t>(part-pb.parts.begin());
            if (deferred.types[type]) continue;
            deferred.types[type]=true;
            deferred.quantity+=part->quantity;
        }
    }
    if (model.use_contact_groups && deferred.quantity) {
        // An explicit deferral is part of the order for all branches.
        stable_partition(model.lazy_type_order.begin(),model.lazy_type_order.end(),
                         [&](size_t type) {return !deferred.contains(type);});
        for (size_t slot=0;slot<model.lazy_type_order.size();++slot)
            model.part_priority[model.lazy_type_order[slot]]=slot;
    }
    const bool first_only=pb.cfg.extra.at("first_solution_only").b(true);
    if (opts.debug_profile && (!first_only || opts.convert_checkpoint))
        throw runtime_error("INVALID: --debug-profile requires face-tiling depth-first search");
    using Clock=chrono::steady_clock;
    double checkpoint_read_seconds=0, checkpoint_write_seconds=0;
    size_t checkpoint_write_count=0;
    face_checkpoint::State state;
    auto& [pending,next,deepest_partial,discovered,expanded,duplicate,match_count,max_placed,prior_seconds,cursors]=state;
    DfsResult dfs;
    optional<LayoutGraphSearchResult> graph_search_result;
    if (!opts.resume.empty()) {
        if (opts.convert_checkpoint) {
            error_code error;
            if (fs::equivalent(opts.resume,checkpoint,error))
                throw runtime_error("CHECKPOINT: conversion requires a separate output path");
        }
        const auto read_started=Clock::now();
        face_checkpoint::read(opts.resume,model,state);
        if (opts.debug_profile) checkpoint_read_seconds=chrono::duration<double>(Clock::now()-read_started).count();
        cout<<"checkpoint_restored pending="<<pending.size()<<" visited="<<discovered.size()
            <<" max_placed="<<max_placed<<" next="<<next.size()
            <<" expanded="<<expanded<<" duplicates="<<duplicate
            <<" equations="<<match_count<<" elapsed="<<setprecision(15)<<prior_seconds;
        if (model.uses_cursor()) cout<<" cursors="<<cursors.size();
        cout<<endl;
    } else if (first_only) {
        discovered.insert(model.key({}));
    }
    if (opts.convert_checkpoint) {
        write_file_atomic(checkpoint,[&](ostream& out) {
            face_checkpoint::write(out,pb.full_hash,state,prior_seconds,model.uses_cursor(),model.batch_by_part);
        });
        const auto [frontier_digest,visited_digest]=face_checkpoint::fingerprint(state);
        cout<<"checkpoint_digest frontier="<<frontier_digest<<" visited="<<visited_digest<<endl;
        cout<<"checkpoint_converted="<<checkpoint<<endl;
        return 0;
    }
    const double seconds=opts.time_sec.value_or(pb.cfg.time_budget_sec);
    const int threads=max(1,opts.threads.value_or(pb.cfg.threads));
    const auto start=Clock::now();
    const auto deadline=search_deadline_after(start,seconds);
    const double checkpoint_seconds=checkpoint.empty() ? 0.0 : opts.checkpoint_every_sec.value_or(300.0);
    const auto checkpoint_interval=chrono::duration_cast<Clock::duration>(chrono::duration<double>(checkpoint_seconds));
    auto elapsed=[&] { return prior_seconds+chrono::duration<double>(Clock::now()-start).count(); };
    auto debug_report=[&](const DfsResult& search,double search_seconds) {
        auto report=collect_profiles(search).report();
        report["search_wall_seconds"]=search_seconds;
        report["checkpoint_read_wall_seconds"]=checkpoint_read_seconds;
        report["checkpoint_write_wall_seconds"]=checkpoint_write_seconds;
        report["checkpoint_write_count"]=checkpoint_write_count;
        return report;
    };
    if (opts.debug_profile) cout<<"debug_profile_enabled exclusive_worker_timings=1"<<endl;
    auto save=[&](const face_checkpoint::LiveFrontier* live=nullptr) {
        if (checkpoint.empty()) return;
        const double spent=elapsed();
        const auto write_started=Clock::now();
        write_file_atomic(checkpoint,[&](ostream& out) {
            face_checkpoint::write(out,pb.full_hash,state,spent,model.uses_cursor(),model.batch_by_part,live);
        });
        if (opts.debug_profile) {
            checkpoint_write_seconds+=chrono::duration<double>(Clock::now()-write_started).count();
            ++checkpoint_write_count;
        }
        if (live) cout<<"checkpoint_autosaved elapsed="<<spent<<endl;
    };
