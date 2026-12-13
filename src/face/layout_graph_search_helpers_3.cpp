#include "face/layout_graph_search_common.hpp"

namespace face_tiling {
namespace layout_graph_detail {
PlacementCursor LayoutGraphSearchState::make_cursor(size_t type) {

        PlacementCursor cursor;
        cursor.single_type=true;
        cursor.after[0]=type_slot(model,type);
        return cursor;

}

bool LayoutGraphSearchState::rebuild_clearance_context(const Layout& layout,
                                       const shared_ptr<const ContactGraphOverlay>& graph,
                                       ClearancePruneContext& context) {

        if(!model.clearance_prune || !graph) return false;
        context.index.build(layout,graph,
            model.width*model.depth*model.input.boxH,
            model.width,model.depth);
        context.stats=&clearance_prune_stats;
        clearance_prune_stats.record_index(
            context.index.interfaces.size(),
            context.index.open_interface_count,
            context.index.zero_gap_interface_count,
            context.index.closed_interface_probes.size(),
            static_cast<uint64_t>(llround(
                max(0.,context.index.max_open_gap_mm)*1e6)));
        return true;

}

void LayoutGraphSearchState::mark_add_target_dead(const shared_ptr<Node>& node,
                                    size_t target,
                                    AddDeadReason reason) {

        if(!node) return;
        bool newly_marked=false;
        {
            lock_guard lock(node->mu);
            if(!node->add_dead_reason.contains(target)) {
                node->add_dead_reason[target]=
                    static_cast<uint8_t>(reason);
                newly_marked=true;
            }
            node->add_state[target]=4;
            node->producers.erase(ProducerKey{TaskKind::AddNext,
                static_cast<uint64_t>(target),0,0});
        }
        if(newly_marked) {
            dead_add_targets_marked.fetch_add(1,memory_order_relaxed);
            if(reason==AddDeadReason::NoCandidates)
                dead_add_no_candidates.fetch_add(1,memory_order_relaxed);
            else if(reason==AddDeadReason::HeightBlocked)
                dead_add_height_blocked.fetch_add(1,memory_order_relaxed);
            else
                dead_add_fit_or_duplicate.fetch_add(1,memory_order_relaxed);
        }

}

bool LayoutGraphSearchState::close_add_frontier(const shared_ptr<Node>& node) {

        if(!node) return false;
        bool newly_closed=false;
        {
            lock_guard lock(node->mu);
            if(!node->add_frontier_closed) {
                node->add_frontier_closed=true;
                newly_closed=true;
            }
            node->add_state.clear();
            node->add_boost_requested.clear();
            node->beam_pending_add_targets.clear();
            for(auto it=node->producers.begin();it!=node->producers.end();) {
                if(it->first.kind==TaskKind::AddNext)
                    it=node->producers.erase(it);
                else
                    ++it;
            }
        }
        if(newly_closed)
            add_frontier_closed_nodes.fetch_add(1,memory_order_relaxed);
        return newly_closed;

}

bool LayoutGraphSearchState::node_has_live_add_target(const shared_ptr<Node>& node) {

        if(!node) return false;
        const auto remaining=remaining_counts(model,node->layout());
        lock_guard lock(node->mu);
        for(size_t target=0;target<remaining.size();++target) {
            if(remaining[target]<=0) continue;
            if(node->add_dead_reason.contains(target)) continue;
            auto found=node->add_state.find(target);
            if(found==node->add_state.end() || found->second!=2) return true;
        }
        return false;

}

size_t LayoutGraphSearchState::schedule_dead_target_blockers(const shared_ptr<Node>& node,
                                            size_t preferred_target) {

        if(!node || graph_blocker_max_targets_per_node==0) return 0;
        const auto remaining=remaining_counts(model,node->layout());
        struct BlockerCandidate {
            int rank=3;
            size_t target=0;
        };
        vector<BlockerCandidate> candidates;
        size_t already_queued=0;
        {
            lock_guard lock(node->mu);
            already_queued=node->blocker_queued_by_type.size()+
                node->blocker_unfinished_by_type.size();
            if(node->blocker_scan_attempts>=graph_blocker_max_targets_per_node)
                return 0;
            for(size_t target=0;target<remaining.size();++target) {
                if(remaining[target]<=0) continue;
                auto dead=node->add_dead_reason.find(target);
                if(dead==node->add_dead_reason.end()) continue;
                // Removing a blocker changes XY occupancy, not the hard height
                // threshold that caused this dead state.
                if(dead->second==static_cast<uint8_t>(
                       AddDeadReason::HeightBlocked))
                    continue;
                if(node->blocker_queued_by_type.contains(target) ||
                   node->blocker_complete_by_type.contains(target) ||
                   node->blocker_unfinished_by_type.contains(target))
                    continue;
                int rank=2;
                if(dead->second==static_cast<uint8_t>(
                       AddDeadReason::FitOrDuplicateOnly))
                    rank=0;
                else if(dead->second==static_cast<uint8_t>(
                            AddDeadReason::NoCandidates))
                    rank=1;
                if(target==preferred_target) rank-=3;
                candidates.push_back({rank,target});
            }
        }
        sort(candidates.begin(),candidates.end(),
            [](const BlockerCandidate& a,const BlockerCandidate& b) {
                if(a.rank!=b.rank) return a.rank<b.rank;
                return a.target<b.target;
            });
        const size_t cap_remaining=
            graph_blocker_max_targets_per_node>already_queued ?
            graph_blocker_max_targets_per_node-already_queued : 0;
        const size_t limit=min(candidates.size(),cap_remaining);
        size_t scheduled=0;
        for(size_t i=0;i<limit;++i) {
            schedule_blocker_scan(node,candidates[i].target);
            ++scheduled;
        }
        return scheduled;

}

void LayoutGraphSearchState::maybe_mark_search_exhausted(const shared_ptr<Node>& node) {

        if(!node || node->search_exhausted.load(memory_order_relaxed))
            return;
        // remaining is derived from the immutable layout, so compute it before
        // taking node.mu and avoid materializing while holding locks.
        const auto remaining=remaining_counts(model,node->layout());
        bool exhausted=true;
        {
            lock_guard lock(node->mu);
            if(node->search_exhausted.load(memory_order_relaxed)) return;
            if(node->obsolete.load(memory_order_relaxed) ||
               node->frontier_queued.load(memory_order_relaxed) ||
               node->frontier_claimed.load(memory_order_relaxed) ||
               !node->producers.empty() ||
               !node->retry_ops.empty() ||
               !node->beam_pending_add_targets.empty() ||
               !node->neighbor_target_pending.empty() ||
               !node->blocker_queued_by_type.empty() ||
               !node->blocker_unfinished_by_type.empty()) {
                exhausted=false;
            }
            if(exhausted) {
                for(const auto& [target,state] : node->add_state)
                    if(state==1 || state==3) { exhausted=false; break; }
            }
            if(exhausted) {
                for(const auto& [key,state] : node->move_state)
                    if(state==1 || state==3) { exhausted=false; break; }
            }
            if(exhausted) {
                for(const auto& [key,state] : node->neighbor_state)
                    if(state==1 || state==3) { exhausted=false; break; }
            }
            if(exhausted && !node->add_frontier_closed) {
                for(size_t target=0;target<remaining.size();++target) {
                    if(remaining[target]<=0) continue;
                    if(node->add_dead_reason.contains(target)) continue;
                    auto found=node->add_state.find(target);
                    if(found==node->add_state.end() || found->second!=2) {
                        exhausted=false;
                        break;
                    }
                }
            }
            if(!exhausted) return;
            // Search-state tombstone.  The node and its layout/key/contact
            // graph stay in the graph, but it will no longer receive tasks or
            // retry entries.  Operation state can be released safely now.
            node->search_exhausted.store(true,memory_order_relaxed);
            node->producers.clear();
            node->retry_ops.clear();
            node->add_state.clear();
            node->add_boost_requested.clear();
            node->add_children_by_type.clear();
            node->move_state.clear();
            node->neighbor_state.clear();
            node->neighbor_target_pending.clear();
            node->neighbor_target_counted.clear();
            node->blocker_queued_by_type.clear();
            node->blocker_complete_by_type.clear();
            node->blocker_unfinished_by_type.clear();
            node->beam_pending_add_targets.clear();
            node->emitted_add_poses.clear();
            node->readd_queue.clear();
            node->recovery_targets.clear();
        }
        search_exhausted_nodes_marked.fetch_add(1,memory_order_relaxed);

}

void LayoutGraphSearchState::process_add(Task task) {

        auto node=task.node;
        const Layout node_layout=node->layout();
        const size_t target=task.target_type;
        auto producer=task.producer;
        if (!producer) throw runtime_error("layout graph add task lost its producer state");
        const ProducerKey producer_key{TaskKind::AddNext,
            static_cast<uint64_t>(target),0,0};
        if(node_over_height_limit(node)) {
            // A solution lowered the incumbent after this add task was queued.
            // Stop increasing this over-height partial and hand it to repair.
            {
                lock_guard lock(node->mu);
                node->add_state[target]=3;
                node->producers.erase(producer_key);
            }
            request_height_repair(node);
            return;
        }
        {
            lock_guard lock(node->mu);
            auto boosted=node->add_boost_requested.find(target);
            if (boosted!=node->add_boost_requested.end() && boosted->second)
                task.force_boost=true;
        }
        auto set_producer_state=[&](uint8_t state) {
            lock_guard lock(node->mu);
            node->add_state[target]=state;
            if (state!=1) node->producers.erase(producer_key);
        };
        {
            lock_guard lock(node->mu);
            if (node->neighbor_target_pending.contains(target) &&
                !node->neighbor_target_counted.contains(target)) {
                node->neighbor_target_counted.insert(target);
                neighbor_continuation_started.fetch_add(1,memory_order_relaxed);
            }
        }
        const auto remaining=remaining_counts(model,node_layout);
        if (target>=remaining.size() || remaining[target]<=0) {
            set_producer_state(2);
            return;
        }
        ClearancePruneContext clearance_context;
        const bool clearance_enabled=
            model.clearance_prune &&
            node->contact_graph_state==ContactGraphState::Exact &&
            static_cast<bool>(node->contact_graph) &&
            rebuild_clearance_context(node_layout,node->contact_graph,
                                      clearance_context);
        if(clearance_enabled && model.clearance_target_prune &&
           !producer->cursor_initialized) {
            clearance_prune_stats.target_checks.fetch_add(
                1,memory_order_relaxed);
            const double target_volume=target<model.part_volumes_mm3.size()?
                model.part_volumes_mm3[target]:numeric_limits<double>::infinity();
            if(clearance_context.index.target_volume_conservatively_impossible(
                   target_volume)) {
                clearance_prune_stats.target_volume_prunes.fetch_add(
                    1,memory_order_relaxed);
                clearance_prune_stats.record_target_prune(target);
                set_producer_state(2);
                schedule_blocker_scan(node,target);
                return;
            }
            if(target<model.shapes.size() && model.is_box_type(target)) {
                clearance_prune_stats.target_aabb_lookahead_checks.fetch_add(
                    1,memory_order_relaxed);
                if(!model.box_type_has_aabb_placement(target,node_layout)) {
                    bool validation_failure=false;
                    if(getenv("PACKER_CLEARANCE_VALIDATE_PRUNE")) {
                        auto exact_poses=model.box_type_aabb_placements(
                            target,node_layout,1);
                        if(!exact_poses.empty()) {
                            clearance_prune_stats
                                .target_aabb_lookahead_soundness_failures
                                .fetch_add(1,memory_order_relaxed);
                            validation_failure=true;
                        }
                    }
                    if(!validation_failure) {
                        clearance_prune_stats.target_aabb_lookahead_prunes.fetch_add(
                            1,memory_order_relaxed);
                        clearance_prune_stats.record_target_prune(target);
                        set_producer_state(2);
                        schedule_blocker_scan(node,target);
                        return;
                    }
                }
            }
            const bool all_prior_axis_boxes=all_of(
                node_layout.begin(),node_layout.end(),
                [&](const Tile& placed){return model.is_box_type(placed.type);});
            if(target<model.shapes.size() && model.is_box_type(target) &&
               all_prior_axis_boxes) {
                clearance_prune_stats.target_box_free_space_checks.fetch_add(
                    1,memory_order_relaxed);
                bool rectangle_possible=false;
                for(const auto& form : model.shapes[target]) {
                    if(form.poly.outer.empty()) continue;
                    double lo_x=numeric_limits<double>::infinity(),hi_x=-lo_x;
                    double lo_y=lo_x,hi_y=hi_x;
                    for(const Vec2 point : form.poly.outer) {
                        lo_x=min(lo_x,point.x); hi_x=max(hi_x,point.x);
                        lo_y=min(lo_y,point.y); hi_y=max(hi_y,point.y);
                    }
                    const double width=hi_x-lo_x;
                    const double depth=hi_y-lo_y;
                    if(clearance_context.index.free_axis_aligned_box_possible(
                           width,depth,form.height) ||
                       clearance_context.index.free_axis_aligned_box_possible(
                           depth,width,form.height)) {
                        rectangle_possible=true;
                        break;
                    }
                }
                if(!rectangle_possible &&
                   getenv("PACKER_CLEARANCE_VALIDATE_PRUNE") &&
                   model.box_type_has_aabb_placement(target,node_layout)) {
                    // Independent conservative AABB-placement check found a
                    // place.  Treat this as a soundness alarm and do not prune.
                    clearance_prune_stats.target_prune_soundness_failures.fetch_add(
                        1,memory_order_relaxed);
                    rectangle_possible=true;
                }
                if(!rectangle_possible) {
                    clearance_prune_stats.target_box_free_space_prunes.fetch_add(
                        1,memory_order_relaxed);
                    clearance_prune_stats.record_target_prune(target);
                    set_producer_state(2);
                    schedule_blocker_scan(node,target);
                    return;
                }
            }
        }
        if (!producer->cursor_initialized) {
            producer->cursor=make_cursor(target);
            producer->cursor_initialized=true;
        }
        const bool recovery_box_target=target<model.input.parts.size() &&
            (box_recovery_enabled(target,node->part_count()) ||
             node->recovery_targets.contains(target));
        if (target<model.input.parts.size() && model.is_box_type(target) &&
            recovery_box_target) {
            axis_box_precheck_calls.fetch_add(1,memory_order_relaxed);
            if (!model.box_type_has_aabb_placement(target,node_layout)) {
                axis_box_precheck_rejections.fetch_add(1,memory_order_relaxed);
                set_producer_state(2);
                schedule_blocker_scan(node,target);
                return;
            }
            axis_box_precheck_accepts.fetch_add(1,memory_order_relaxed);
        }
        if(!producer->box_fallback_generated && target<model.input.parts.size() &&
           model.is_box_type(target) && recovery_box_target && aabb_fallback_enabled(target)) {
            producer->box_fallback_generated=true;
            axis_box_fallback_calls.fetch_add(1,memory_order_relaxed);
            auto box_poses=model.box_type_aabb_placements(target,node_layout,512);
            axis_box_fallback_poses.fetch_add(box_poses.size(),memory_order_relaxed);
            if(producer->pending_candidates_compact_active)
                throw runtime_error(
                    "candidate append while compact pending batch is active");
            producer->pending_candidates.insert(producer->pending_candidates.end(),
                make_move_iterator(box_poses.begin()),make_move_iterator(box_poses.end()));
        }
        auto process_candidate=[&](Tile tile)->bool {
            ++producer->target_candidates_seen;
            if (tile.type!=target) return false;
            if(clearance_enabled && clearance_context.reject(tile)) {
                ++producer->target_candidates_rejected;
                return false;
            }
            if (hard_height_prune) {
                const double candidate_top=max(node->top_mm,tile.top());
                if (mm2um(candidate_top)>=
                    height_limit_um.load(memory_order_relaxed)) {
                    ++producer->target_candidates_height_pruned;
                    ++producer->target_candidates_rejected;
                    height_pruned_child_count.fetch_add(1,memory_order_relaxed);
                    if (node->part_count()+1==model.quantity)
                        complete_threshold_rejection_count.fetch_add(
                            1,memory_order_relaxed);
                    return false;
                }
            }
            if (!model.fits(tile,node_layout,true,nullptr,nullptr,true)) {
                ++producer->target_candidates_rejected;
                return false;
            }
            const uint64_t pose=tile_pose_version(tile);
            {
                lock_guard lock(node->mu);
                if (!node->emitted_add_poses.insert(pose).second) {
                    ++producer->target_candidates_rejected;
                    return false;
                }
            }
            Layout child=node_layout;
            child.push_back(move(tile));
            auto [child_node,inserted]=register_node(move(child),"add",node,target,
                numeric_limits<size_t>::max(),numeric_limits<size_t>::max(),true,nullptr);
            if (inserted) {
                ++producer->target_children_accepted;
                {
                    lock_guard lock(node->mu);
                    ++node->add_children_by_type[target];
                    generated.fetch_add(1,memory_order_relaxed);
                    if (node->neighbor_target_pending.contains(target))
                        neighbor_continuation_children.fetch_add(1,memory_order_relaxed);
                    lock_guard result_lock(result_mu);
                    if (target<result.type_batches.size()) ++result.type_batches[target];
                }
                for(const size_t readd_type : node->readd_queue) {
                    {
                        lock_guard lock(child_node->mu);
                        child_node->recovery_targets.insert(readd_type);
                    }
                    schedule_add_type(child_node,readd_type,true);
                }
                if (node->removed_type!=numeric_limits<size_t>::max() &&
                    find(node->readd_queue.begin(),node->readd_queue.end(),
                         node->removed_type)==node->readd_queue.end())
                    schedule_add_type(child_node,node->removed_type,true);
                return true;
            }
            ++producer->target_candidates_rejected;
            if (!child_node) duplicate_edges.fetch_add(1,memory_order_relaxed);
            return false;
        };
        const size_t max_children_per_batch=queue->pressure_high() ? 1 : 4;
        size_t processed_children=0;
        while (producer->pending_next<pending_candidate_count(*producer) &&
               processed_children<max_children_per_batch) {
            Tile tile=take_pending_candidate_checked(*producer);
            if (process_candidate(move(tile))) ++processed_children;
        }
        if (producer->pending_next<pending_candidate_count(*producer)) {
            maybe_compact_pending_suffix(*producer);
            trim_producer_caches(*producer);
            if (!submit_task(move(task),true)) {
                set_producer_state(3);
                unfinished_generations.fetch_add(1,memory_order_relaxed);
            }
            return;
        }
        clear_pending_candidates(*producer);
        if (producer->cursor.finished) {
            const bool no_children=producer->target_children_accepted==0;
            {
                lock_guard lock(node->mu);
                node->add_state[target]=2;
                node->producers.erase(producer_key);
            }
            if (no_children) {
                const AddDeadReason reason=
                    producer->target_candidates_seen==0 ?
                        AddDeadReason::NoCandidates :
                    producer->target_candidates_height_pruned>0 ?
                        AddDeadReason::HeightBlocked :
                        AddDeadReason::FitOrDuplicateOnly;
                mark_add_target_dead(node,target,reason);
                // This node has a remaining part that cannot produce any
                // feasible add child.  More add-only descendants cannot
                // improve that; close AddNext and keep only remove/blocker
                // recovery as a way to open a different child state.
                close_add_frontier(node);
                schedule_dead_target_blockers(node,target);
                maybe_mark_search_exhausted(node);
            } else {
                maybe_mark_search_exhausted(node);
            }
            return;
        }
        uint64_t local_equations=0;
        bool interrupted=false;
        const auto generation_started=Clock::now();
        const auto generation_deadline=graph_candidate_slice_ms>0.0 ?
            min(deadline,Clock::now()+chrono::milliseconds(
                static_cast<long long>(llround(graph_candidate_slice_ms)))) :
            deadline;
        WorkerProfile generation_profile;
        auto candidates=model.placements(node_layout,local_equations,
            generation_deadline,&interrupted,&stop,false,&producer->cursor,
            nullptr,&generation_profile,nullptr);
        const size_t add_generated=candidates.size();
        candidate_generation_ns.fetch_add(
            static_cast<uint64_t>(chrono::duration_cast<chrono::nanoseconds>(
                Clock::now()-generation_started).count()),memory_order_relaxed);
        {
            lock_guard result_lock(result_mu);
            result.candidate_phase_totals.merge(generation_profile.totals);
        }
        equations.fetch_add(local_equations,memory_order_relaxed);
        if (node->layout_empty() && !candidates.empty()) {
            lock_guard lock(result_mu);
            result.root_first_candidates=candidates.size();
            result.root_first_equations=local_equations;
        }
        producer->pending_candidates=move(candidates);
        if(candidate_order_randomized) {
            mt19937_64 order_rng(candidate_random_seed ^
                (static_cast<uint64_t>(node->id)*0x9e3779b97f4a7c15ULL) ^
                (static_cast<uint64_t>(target)*0xbf58476d1ce4e5b9ULL));
            shuffle(producer->pending_candidates.begin(),producer->pending_candidates.end(),
                    order_rng);
        } else {
            stable_sort(producer->pending_candidates.begin(),producer->pending_candidates.end(),
                [](const Tile& a,const Tile& b) {
                    if (abs(a.z-b.z)>graph_epsilon) return a.z<b.z;
                    return a.footprint_area>b.footprint_area;
                });
        }
        producer->pending_next=0;
        if(event_log.enabled) {
            ostringstream j;
            j<<"{\"t\":"<<fixed<<setprecision(6)<<elapsed_seconds()
             <<",\"event\":\"add_batch\""
             <<",\"node_id\":"<<node->id
             <<",\"target_type\":"<<graph_type_json(target)
             <<",\"target_type_index\":"<<static_cast<long long>(target)
             <<",\"generated\":"<<add_generated
             <<",\"pending_total\":"<<pending_candidate_count(*producer)
             <<",\"pending_compact\":"
             <<(producer->pending_candidates_compact_active?"true":"false")
             <<",\"interrupted\":"<<(interrupted?"true":"false")
             <<",\"cursor_finished\":"<<(producer->cursor.finished?"true":"false")
             <<",\"equations\":"<<local_equations
             <<"}";
            event_log.log(j.str());
        }
        while (producer->pending_next<pending_candidate_count(*producer) &&
               processed_children<max_children_per_batch) {
            Tile tile=take_pending_candidate_checked(*producer);
            if (process_candidate(move(tile))) ++processed_children;
        }
        // Do not open blocker recovery while the current add cursor still
        // has candidate batches left.  The cursor completion path below will
        // schedule blockers exactly once if no child was accepted.
        const bool cursor_finished=producer->cursor.finished;
        if (producer->pending_next<pending_candidate_count(*producer)) {
            maybe_compact_pending_suffix(*producer);
            trim_producer_caches(*producer);
            if (!submit_task(move(task),true)) {
                set_producer_state(3);
                unfinished_generations.fetch_add(1,memory_order_relaxed);
            } else {
                truncated_tasks.fetch_add(1,memory_order_relaxed);
            }
            return;
        }
        if (Clock::now()>=deadline || stop.load(memory_order_relaxed)) {
            if (!cursor_finished) {
                set_producer_state(3);
                unfinished_generations.fetch_add(1,memory_order_relaxed);
            }
            return;
        }
        if (!cursor_finished) {
            ++producer->attempts;
            trim_producer_caches(*producer);
            if (!submit_task(move(task),true)) {
                set_producer_state(3);
                unfinished_generations.fetch_add(1,memory_order_relaxed);
            } else {
                truncated_tasks.fetch_add(1,memory_order_relaxed);
            }
            return;
        }
        const bool no_children=producer->target_children_accepted==0;
        {
            lock_guard lock(node->mu);
            node->add_state[target]=2;
            node->producers.erase(producer_key);
        }
        if (no_children) {
            const AddDeadReason reason=
                producer->target_candidates_seen==0 ?
                    AddDeadReason::NoCandidates :
                producer->target_candidates_height_pruned>0 ?
                    AddDeadReason::HeightBlocked :
                    AddDeadReason::FitOrDuplicateOnly;
            mark_add_target_dead(node,target,reason);
            close_add_frontier(node);
            schedule_dead_target_blockers(node,target);
            maybe_mark_search_exhausted(node);
        } else {
            maybe_mark_search_exhausted(node);
        }

}

void LayoutGraphSearchState::process_move(Task task) {

        auto node=task.node;
        const Layout node_layout=node->layout();
        auto producer=task.producer;
        if (!producer) throw runtime_error("layout graph move task lost its producer state");
        if (task.move_index>=node->part_count()) return;
        const Tile original=node_layout[task.move_index];
        const size_t moved_type=original.type;
        uint64_t key=1469598103934665603ULL;
        auto mix=[&](uint64_t value){key=(key^value)*1099511628211ULL;key^=key>>29;};
        mix(static_cast<uint64_t>(task.move_index));
        mix(static_cast<uint64_t>(moved_type));
        mix(task.continuation_target==numeric_limits<size_t>::max()?0:
            task.continuation_target+1);
        const ProducerKey producer_key{TaskKind::MoveOne,key,0,0};
        auto set_state=[&](uint8_t state) {
            lock_guard lock(node->mu);
            node->move_state[key]=state;
            if (state!=1) node->producers.erase(producer_key);
        };
        auto finish_height_repair_task=[&]() {
            if(!task.repair_move || !producer) return;
            bool exhausted=false;
            {
                lock_guard lock(node->mu);
                if(producer->cursor.finished) {
                    ++node->height_repair_moves_completed;
                    if(!node->height_repair_exhausted &&
                       node->height_repair_moves_completed>=node->height_repair_moves_expected &&
                       node->height_repair_children==0) {
                        node->height_repair_exhausted=true;
                        exhausted=true;
                    }
                }
            }
            if(exhausted) height_repair_failed_nodes.fetch_add(1,memory_order_relaxed);
        };
        Layout reduced=node_layout;
        reduced.erase(reduced.begin()+static_cast<ptrdiff_t>(task.move_index));
        ClearancePruneContext clearance_context;
        const bool clearance_enabled=
            model.clearance_prune &&
            node->contact_graph_state==ContactGraphState::Exact &&
            static_cast<bool>(node->contact_graph) &&
            rebuild_clearance_context(reduced,node->contact_graph,
                                      clearance_context);
        if(clearance_enabled && model.clearance_target_prune &&
           !producer->cursor_initialized) {
            clearance_prune_stats.target_checks.fetch_add(
                1,memory_order_relaxed);
            const double target_volume=
                moved_type<model.part_volumes_mm3.size()?
                    model.part_volumes_mm3[moved_type]:
                    numeric_limits<double>::infinity();
            if(clearance_context.index.target_volume_conservatively_impossible(
                   target_volume)) {
                clearance_prune_stats.target_volume_prunes.fetch_add(
                    1,memory_order_relaxed);
                clearance_prune_stats.record_target_prune(moved_type);
                set_state(2);
                return;
            }
            if(moved_type<model.shapes.size() &&
               model.is_box_type(moved_type)) {
                clearance_prune_stats.target_aabb_lookahead_checks.fetch_add(
                    1,memory_order_relaxed);
                if(!model.box_type_has_aabb_placement(moved_type,reduced)) {
                    clearance_prune_stats.target_aabb_lookahead_prunes.fetch_add(
                        1,memory_order_relaxed);
                    clearance_prune_stats.record_target_prune(moved_type);
                    set_state(2);
                    return;
                }
            }
        }
        if (!producer->cursor_initialized) {
            if (task.continuation_target==numeric_limits<size_t>::max() &&
                node->part_count()==model.quantity) {
                auto released=register_node(reduced,"remove",node,moved_type,
                    moved_type,numeric_limits<size_t>::max(),true,nullptr).first;
                if (released) schedule_blocker_scan(released,moved_type);
            }
            producer->cursor=make_cursor(moved_type);
            producer->cursor_initialized=true;
        }
        const size_t max_move_children=queue->pressure_high() ? 1 : 4;
        size_t accepted=0;
        auto process_candidate=[&](Tile tile)->bool {
            if (tile.type!=moved_type) return false;
            if (tile_pose_version(tile)==tile_pose_version(original)) return false;
            if(clearance_enabled && clearance_context.reject(tile)) return false;
            if (hard_height_prune) {
                const double candidate_top=max(layout_height(reduced),tile.top());
                if (mm2um(candidate_top)>=
                    height_limit_um.load(memory_order_relaxed)) {
                    height_pruned_child_count.fetch_add(1,memory_order_relaxed);
                    if (node->part_count()==model.quantity)
                        complete_threshold_rejection_count.fetch_add(
                            1,memory_order_relaxed);
                    return false;
                }
            }
            if (!model.fits(tile,reduced,true,nullptr,nullptr,true)) return false;
            Layout child=reduced;
            child.push_back(move(tile));
            if (child.size()!=node->part_count()) return false;
            bool lateral_repair=false;
            if (task.repair_move) {
                const double parent_top=node->top_mm;
                const double child_top=layout_height(child);
                if (child_top>parent_top+graph_epsilon) {
                    height_repair_upward_rejections.fetch_add(1,memory_order_relaxed);
                    return false;
                }
                lateral_repair=child_top>=parent_top-graph_epsilon;
                if (lateral_repair && repair_lateral_limit>0) {
                    lock_guard lock(node->mu);
                    if (node->lateral_repair_children>=repair_lateral_limit) {
                        repair_lateral_rejection_count.fetch_add(1,memory_order_relaxed);
                        return false;
                    }
                }
            }
            auto [child_node,inserted]=register_node(move(child),"move",node,
                moved_type,moved_type,task.continuation_target,true,nullptr);
            if (inserted) {
                if (task.repair_move) {
                    height_repair_children.fetch_add(1,memory_order_relaxed);
                    lock_guard lock(node->mu);
                    ++node->height_repair_children;
                    if (lateral_repair) {
                        ++node->lateral_repair_children;
                        height_repair_lateral_children.fetch_add(1,memory_order_relaxed);
                    } else {
                        height_repair_down_children.fetch_add(1,memory_order_relaxed);
                    }
                }
                executed_moves.fetch_add(1,memory_order_relaxed);
                if (task.continuation_target<model.input.parts.size())
                    schedule_add_type(child_node,task.continuation_target,true);
                return true;
            }
            if (task.repair_move && child_node && node_over_height_limit(child_node))
                request_height_repair(child_node);
            if (!child_node) duplicate_edges.fetch_add(1,memory_order_relaxed);
            return false;
        };
        while (producer->pending_next<pending_candidate_count(*producer) &&
               accepted<max_move_children) {
            Tile tile=take_pending_candidate_checked(*producer);
            if (process_candidate(move(tile))) ++accepted;
        }
        if (producer->pending_next<pending_candidate_count(*producer)) {
            maybe_compact_pending_suffix(*producer);
            trim_producer_caches(*producer);
            if (!submit_task(move(task),true)) {
                set_state(3);
                unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
            } else {
                truncated_tasks.fetch_add(1,memory_order_relaxed);
            }
            return;
        }
        clear_pending_candidates(*producer);
        if (producer->cursor.finished) {
            finish_height_repair_task();
            set_state(2);
            return;
        }
        uint64_t local_equations=0;
        bool interrupted=false;
        const auto generation_started=Clock::now();
        const auto generation_deadline=graph_candidate_slice_ms>0.0 ?
            min(deadline,Clock::now()+chrono::milliseconds(
                static_cast<long long>(llround(graph_candidate_slice_ms)))) :
            deadline;
        WorkerProfile generation_profile;
        auto candidates=model.placements(reduced,local_equations,
            generation_deadline,&interrupted,&stop,false,&producer->cursor,
            nullptr,&generation_profile,nullptr);
        const size_t move_generated=candidates.size();
        candidate_generation_ns.fetch_add(
            static_cast<uint64_t>(chrono::duration_cast<chrono::nanoseconds>(
                Clock::now()-generation_started).count()),memory_order_relaxed);
        {
            lock_guard result_lock(result_mu);
            result.candidate_phase_totals.merge(generation_profile.totals);
        }
        equations.fetch_add(local_equations,memory_order_relaxed);
        producer->pending_candidates=move(candidates);
        if(candidate_order_randomized) {
            mt19937_64 order_rng(candidate_random_seed ^
                (static_cast<uint64_t>(node->id)*0xd6e8feb86659fd93ULL) ^
                (static_cast<uint64_t>(moved_type)*0x94d049bb133111ebULL) ^
                static_cast<uint64_t>(task.move_index));
            shuffle(producer->pending_candidates.begin(),producer->pending_candidates.end(),
                    order_rng);
        } else {
            stable_sort(producer->pending_candidates.begin(),producer->pending_candidates.end(),
                [](const Tile& a,const Tile& b) {
                    if (abs(a.z-b.z)>graph_epsilon) return a.z<b.z;
                    return a.footprint_area>b.footprint_area;
                });
        }
        producer->pending_next=0;
        if(event_log.enabled) {
            ostringstream j;
            j<<"{\"t\":"<<fixed<<setprecision(6)<<elapsed_seconds()
             <<",\"event\":\"move_batch\""
             <<",\"node_id\":"<<node->id
             <<",\"moved_type\":"<<graph_type_json(moved_type)
             <<",\"moved_type_index\":"<<static_cast<long long>(moved_type)
             <<",\"generated\":"<<move_generated
             <<",\"pending_total\":"<<pending_candidate_count(*producer)
             <<",\"pending_compact\":"
             <<(producer->pending_candidates_compact_active?"true":"false")
             <<",\"interrupted\":"<<(interrupted?"true":"false")
             <<",\"cursor_finished\":"<<(producer->cursor.finished?"true":"false")
             <<",\"equations\":"<<local_equations
             <<",\"repair_move\":"<<(task.repair_move?"true":"false")
             <<"}";
            event_log.log(j.str());
        }
        while (producer->pending_next<pending_candidate_count(*producer) &&
               accepted<max_move_children) {
            Tile tile=take_pending_candidate_checked(*producer);
            if (process_candidate(move(tile))) ++accepted;
        }
        if (producer->pending_next<pending_candidate_count(*producer)) {
            maybe_compact_pending_suffix(*producer);
            trim_producer_caches(*producer);
            if (!submit_task(move(task),true)) {
                set_state(3);
                unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
            } else {
                truncated_tasks.fetch_add(1,memory_order_relaxed);
            }
            return;
        }
        if (producer->cursor.finished) {
            finish_height_repair_task();
            set_state(2);
            return;
        }
        if (Clock::now()>=deadline || stop.load(memory_order_relaxed)) {
            set_state(3);
            unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
            return;
        }
        ++producer->attempts;
        trim_producer_caches(*producer);
        if (!submit_task(move(task),true)) {
            set_state(3);
            unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
        } else {
            truncated_tasks.fetch_add(1,memory_order_relaxed);
        }

}

void LayoutGraphSearchState::process_neighbor_scan(Task task) {

        auto node=task.node;
        const Layout node_layout=node->layout();
        auto producer=task.producer;
        if (!producer) throw runtime_error("layout graph neighbor task lost its producer state");
        neighbor_scan_count.fetch_add(1,memory_order_relaxed);
        constexpr size_t page_size=4;
        bool has_more=false;
        vector<shared_ptr<Node>> page;
        {
            lock_guard lock(index_mu);
            page=index->lookup_drop_page(producer->neighbor_remaining,
                producer->neighbor_part_type,producer->neighbor_offset,page_size,has_more);
        }
        neighbor_page_count.fetch_add(1,memory_order_relaxed);
        producer->neighbor_offset+=page.size();
        for (const auto& neighbor : page) {
            if (!neighbor || neighbor.get()==node.get()) continue;
            if (hard_height_prune && neighbor->obsolete.load(memory_order_relaxed))
                continue;
            neighbor_match_count.fetch_add(1,memory_order_relaxed);
            if (!neighbor_continuation_enabled) {
                // Link-only Drop-one handling: the matching nodes already
                // carry their own frontier/producer state.  Do not schedule a
                // new AddNext task merely because the drop bucket matched.
                lock_guard lock(index_mu);
                if (index->link_existing(node,neighbor))
                    neighbor_new_link_count.fetch_add(1,memory_order_relaxed);
                continue;
            }
            const auto remaining=remaining_counts(model,neighbor->layout());
            if (task.target_type>=remaining.size() || remaining[task.target_type]<=0)
                continue;
            bool reused=false;
            {
                lock_guard lock(neighbor->mu);
                auto found=neighbor->add_state.find(task.target_type);
                reused=found!=neighbor->add_state.end() && found->second==1;
            }
            {
                lock_guard lock(neighbor->mu);
                neighbor->neighbor_target_pending.insert(task.target_type);
            }
            schedule_add_type(neighbor,task.target_type,true);
            neighbor_target_tasks.fetch_add(1,memory_order_relaxed);
            {
                lock_guard lock(event_mu);
                if (result.neighbor_resume_examples.size()<8) {
                    LayoutGraphNeighborResume example;
                    example.source_node_id=node->id;
                    example.neighbor_node_id=neighbor->id;
                    example.target_type=task.target_type;
                    example.bucket_offset=producer->neighbor_offset;
                    example.reused_existing_progress=reused;
                    example.parts=neighbor->part_count();
                    example.elapsed_sec=elapsed_seconds();
                    result.neighbor_resume_examples.push_back(example);
                }
            }
        }
        uint64_t key=producer->neighbor_remaining.hash;
        auto mix=[&](uint64_t value){key=(key^value)*1099511628211ULL;key^=key>>29;};
        mix(static_cast<uint64_t>(producer->neighbor_part_type));
        mix(static_cast<uint64_t>(task.target_type));
        const ProducerKey producer_key{TaskKind::NeighborScan,key,0,0};
        auto set_state=[&](uint8_t state) {
            lock_guard lock(node->mu);
            node->neighbor_state[key]=state;
            if (state!=1) node->producers.erase(producer_key);
        };
        if (has_more) {
            if (Clock::now()>=deadline || stop.load(memory_order_relaxed)) {
                set_state(3);
                unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
                return;
            }
            if (!submit_task(move(task),false)) {
                set_state(3);
                unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
            } else {
                truncated_tasks.fetch_add(1,memory_order_relaxed);
            }
            return;
        }
        set_state(2);

}
} // namespace layout_graph_detail
} // namespace face_tiling
