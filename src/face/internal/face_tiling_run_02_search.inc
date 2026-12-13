// Split from face_tiling.cpp; included inside face_tiling::run.
// Boundary scoring and the DFS/layer search phase.
    auto boundary_score=[&](const Tile& tile) {
        bool near=tile.third_gap && *tile.third_gap<=model.contact_tol+geometric_epsilon;
        double near_gap=near ? 0 : tile.third_gap.value_or(0);
        const auto type_rank=model.geometric_packing && !model.batch_by_part
            ? -static_cast<int64_t>(model.part_priority[tile.type]) : 0;
        const auto group_contacts=model.use_contact_groups ? tile.preferred_side_contacts : 0;
        const auto group_gap=model.use_contact_groups
            ? tile.third_gap.value_or(numeric_limits<double>::infinity()) : 0.;
        return tuple{group_contacts,-group_gap,type_rank,near,-near_gap,tile.preferred_side_contacts,-tile.z,
                     poly_area_abs(tile.poly()),tile.side_overlap_score};
    };
    if (model.layout_graph_search) {
        // The contact-group main search is a layout graph. It starts from the
        // empty box, keeps generator cursors for unfinished nodes, and can
        // re-open any placed part (including the first one).
        graph_search_result=layout_graph_search(model,discovered,deadline,threads,
            max_placed,deepest_partial,Clock::now(),nullptr,opts.output);
        expanded+=graph_search_result->expanded;
        duplicate+=graph_search_result->duplicate_edges;
        match_count+=graph_search_result->equations;
        max_placed=max(max_placed,graph_search_result->max_placed);
        if (graph_search_result->best_layout.size()>deepest_partial.size())
            deepest_partial=graph_search_result->best_layout;
        if (graph_search_result->found) {
            Key key=model.key(graph_search_result->solution);
            next.emplace(move(key),graph_search_result->solution);
        }
    } else if (first_only && (next.empty() || model.improve_after_solution) && !pending.empty()) {
        double incumbent=numeric_limits<double>::infinity();
        if (model.improve_after_solution)
            for (const auto& [key,layout] : next) incumbent=min(incumbent,layout_height(layout));
        if(model.improve_after_solution && pb.cfg.extra.has("incumbent_lid_mm")){
            const double lid=pb.cfg.extra.at("incumbent_lid_mm")
                .n(numeric_limits<double>::quiet_NaN());
            if(isfinite(lid)) incumbent=min(incumbent,pb.boxH+lid);
        }
        auto save_progress=[&](const PendingTasks& queue,const DfsResult& progress) {
            const face_checkpoint::LiveFrontier live{queue,progress.workers};
            save(&live);
            if (opts.debug_profile)
                cout<<"debug_profile_checkpoint "<<json_dump(debug_report(progress,elapsed()-prior_seconds),0)<<endl;
        };
        dfs=search_first(model,discovered,pending,cursors,max_placed,threads,deadline,boundary_score,incumbent,
                         checkpoint_interval,deferred,opts.debug_profile,save_progress);
        for (auto& worker : dfs.workers) {
            expanded+=worker.expanded;
            duplicate+=worker.duplicates;
            match_count+=worker.equations;
            max_placed=max(max_placed,worker.deepest.size());
            if (worker.deepest.size()>deepest_partial.size()) deepest_partial=move(worker.deepest);
            if (worker.solution) {
                Key key=model.key(*worker.solution);
                next.emplace(move(key),move(*worker.solution));
            }
        }
    }
    if (!first_only && !model.layout_graph_search) while (!pending.empty() && Clock::now()<deadline) {
        const auto checkpoint_at=checkpoint_interval==Clock::duration::zero()
            ? Clock::time_point::max() : Clock::now()+checkpoint_interval;
        atomic<size_t> work{0};
        vector<unsigned char> finished(pending.size(),0);
        mutex output;
        auto worker=[&] {
            uint64_t matches=0;
            while (Clock::now()<deadline && Clock::now()<checkpoint_at) {
                size_t i=work.fetch_add(1);
                if (i>=pending.size()) break;
                const auto& parent=pending[i];
                if (model.largest_remaining_cavity_prune && !model.cavity_allows_layout(parent,deadline)) {
                    finished[i]=1;
                    continue;
                }
                if (Clock::now()>=deadline) break;
                bool interrupted=false;
                auto placements=model.placements(parent,matches,deadline,&interrupted);
                vector<pair<Key,Layout>> children;
                for (auto& tile : placements) {
                    Layout layout=parent;
                    layout.push_back(move(tile));
                    children.emplace_back(model.key(layout),move(layout));
                }
                lock_guard lock(output);
                for (auto& [key,layout] : children)
                    if (!next.try_emplace(move(key),move(layout)).second) ++duplicate;
                finished[i]=!interrupted;
            }
            lock_guard lock(output);
            match_count+=matches;
        };
        vector<jthread> pool;
        for (size_t i=1; i<min(static_cast<size_t>(threads),pending.size()); ++i) pool.emplace_back(worker);
        worker();
        pool.clear();
        size_t remaining=0;
        for (size_t i=0;i<pending.size();++i) {
            if (finished[i]) { ++expanded; continue; }
            if (remaining!=i) pending[remaining]=move(pending[i]);
            ++remaining;
        }
        pending.resize(remaining);
        if (!next.empty()) max_placed=max(max_placed,next.begin()->second.size());
        if (pending.empty() && !next.empty() && next.begin()->second.size()<model.quantity) {
            pending.reserve(next.size());
            for (auto& [key,layout] : next) pending.push_back(move(layout));
            next.clear();
            if (model.rank_wide_contacts)
                stable_sort(pending.begin(),pending.end(),[&](const Layout& a,const Layout& b) {
                    return boundary_score(a.back())>boundary_score(b.back());
                });
        }
        cout<<"max_placed="<<max_placed<<" pending="<<pending.size()<<" expanded="<<expanded<<"\n"<<flush;
        try {
            save();
        } catch (const exception& error) {
            cerr<<"checkpoint_autosave_failed: "<<error.what()<<endl;
        }
    }
    if (pending.empty() && !next.empty() && next.begin()->second.size()<model.quantity)
        throw runtime_error("CHECKPOINT: an unfinished layer is missing its pending states");
    double runtime=elapsed();
    save();
