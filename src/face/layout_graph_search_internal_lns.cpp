#include "face/layout_graph_search_common.hpp"

namespace face_tiling {
namespace layout_graph_detail {
void LayoutGraphSearchState::run_internal_lns() {

        // ------------------------------------------------------------------
        // Persistent single-graph direction scheduler.
        //
        // The worker pool below is started once and lives until the global
        // deadline.  Each direction injects one macro-perturbed partial seed
        // into the same index, purges stale queued work, and then lets the same
        // workers continue.  No process restart, visited reset, or threshold
        // relaxation occurs between directions.
        // ------------------------------------------------------------------
        struct InternalDirectionRecord {
            uint64_t epoch=0;
            string direction;
            string trigger;
            size_t source_parts=0;
            size_t seed_parts=0;
            size_t requested_remove=0;
            size_t removed_parts=0;
            size_t focused_types=0;
            uint64_t expanded_start=0,expanded_end=0;
            uint64_t nodes_before=0,nodes_after=0;
            uint64_t queue_purged=0;
            uint64_t queue_suspended=0;
            uint64_t queue_resumed=0;
            uint64_t queue_dropped_before=0,queue_dropped_after=0;
            uint64_t node_budget_checkpoints=0;
            uint64_t node_budget_extensions=0;
            uint64_t node_budget_add_yield_extensions=0;
            uint64_t direction_added_nodes=0;
            uint64_t direction_add_children=0;
            uint64_t direction_complete_candidates=0;
            uint64_t direction_complete_threshold_rejections=0;
            size_t direction_best_partial_parts=0;
            double direction_best_partial_hardness_mm3=0.0;
            double direction_best_partial_top_mm=numeric_limits<double>::infinity();
            uint64_t direction_last_progress_expanded=0;
            double direction_last_progress_sec=0.0;
            uint64_t direction_last_deep_progress_expanded=0;
            uint64_t direction_last_deep_progress_nodes=0;
            double direction_last_deep_progress_sec=0.0;
            uint64_t direction_deep_progress_events=0;
            uint64_t direction_churn_progress_events=0;
            uint64_t recent_window_expanded=0;
            uint64_t recent_window_complete_candidates=0;
            double recent_add_child_yield=0.0;
            string direction_switch_reason;
            size_t resume_attempts=0;
            bool resumed_from_suspension=false;
            double start_sec=0.0,end_sec=0.0;
            double best_lid_before=numeric_limits<double>::infinity();
            double best_lid_after=numeric_limits<double>::infinity();
            bool inserted=false;
            bool improved=false;
            bool quiet_exit=false;
            bool node_budget_hit=false;
            bool bootstrap_mode=false;
            vector<string> removed_type_ids;
        };
        struct SuspendedFrontier {
            InternalDirectionRecord record;
            vector<Task> tasks;
            vector<shared_ptr<Node>> nodes;
            uint64_t suspended_sec=0;
            size_t resume_attempts=0;
        };
        struct InternalStatusSample {
            double sec=0.0;
            double episode_sec=0.0;
            uint64_t epoch=0;
            string direction;
            bool resumed_from_suspension=false;
            uint64_t expanded_total=0;
            uint64_t expanded_direction=0;
            uint64_t nodes_total=0;
            uint64_t nodes_direction=0;
            size_t queue_pending=0;
            size_t queue_deferred=0;
            size_t queue_total=0;
            size_t queue_active=0;
            size_t suspended_tasks=0;
            size_t suspended_frontiers=0;
            double best_lid_mm=numeric_limits<double>::infinity();
            size_t best_partial_parts=0;
            double best_partial_hardness_mm3=0.0;
            double best_partial_top_mm=numeric_limits<double>::infinity();
            uint64_t since_progress_exp=0;
            double since_progress_sec=0.0;
            uint64_t since_deep_progress_exp=0;
            uint64_t since_deep_progress_nodes=0;
            uint64_t deep_progress_events=0;
            uint64_t churn_progress_events=0;
            uint64_t recent_window_expanded=0;
            double recent_add_child_yield=0.0;
            uint64_t recent_complete_candidates=0;
            uint64_t complete_candidates_direction=0;
            uint64_t complete_threshold_rejections_direction=0;
            uint64_t node_budget_checkpoints=0;
            uint64_t node_budget_extensions=0;
            uint64_t next_node_budget=0;
            double expanded_per_sec=0.0;
            uint64_t queue_dropped_total=0;
            size_t rss_kb=0;
        };
        vector<InternalDirectionRecord> direction_history;
        vector<InternalStatusSample> status_history;
        // A small elite pool of deep partial seeds produced by earlier macro
        // perturbations.  Failure rounds can destroy from one of these instead
        // of always re-perturbing the complete incumbent.
        vector<pair<Layout,shared_ptr<Node>>> elite_partial_layouts;
        const vector<string> direction_order{
            "top","support","region","layer","type","random","empty"};
        uint64_t next_direction_epoch=1;
        size_t direction_index=0;
        size_t failure_streak=0;
        bool force_top_destroy=false;
        bool initial_completion_attempted=false;
        double last_wall_detection_sec=-numeric_limits<double>::infinity();
        uint64_t wall_detection_cooldown_blocks=0;
        mt19937_64 direction_rng(
            static_cast<uint64_t>(model.input.cfg.seed)^0x6a09e667f3bcc909ULL);

        auto best_lid_now=[&]()->double {
            lock_guard lock(state_mu);
            if(!result.found) return numeric_limits<double>::infinity();
            return layout_height(result.solution)-model.input.boxH;
        };
        auto best_source_layout=[&]()->Layout {
            lock_guard lock(state_mu);
            if(result.found) return result.solution;
            if(deepest_partial_node) return deepest_partial_node->layout();
            if(best_node) return best_node->layout();
            return result.best_layout;
        };
        auto select_remove_indices=[&](const Layout& layout,const string& direction,
                                       size_t requested,
                                       mt19937_64& rng)->vector<size_t> {
            const size_t n=layout.size();
            vector<size_t> selected;
            if(n==0) return selected;
            const size_t k=min(n,max<size_t>(1,requested));
            if(direction=="empty" || k>=n) {
                selected.resize(n);
                iota(selected.begin(),selected.end(),size_t{0});
                return selected;
            }
            auto append_unique=[&](size_t index) {
                if(index<n && find(selected.begin(),selected.end(),index)==selected.end())
                    selected.push_back(index);
            };
            auto fill_random=[&]() {
                vector<size_t> rest;
                rest.reserve(n);
                for(size_t i=0;i<n;++i)
                    if(find(selected.begin(),selected.end(),i)==selected.end())
                        rest.push_back(i);
                shuffle(rest.begin(),rest.end(),rng);
                for(size_t index : rest) {
                    if(selected.size()>=k) break;
                    selected.push_back(index);
                }
            };
            if(direction=="random") {
                vector<size_t> all(n);
                iota(all.begin(),all.end(),size_t{0});
                shuffle(all.begin(),all.end(),rng);
                all.resize(k);
                return all;
            }
            if(direction=="top") {
                vector<size_t> order(n);
                iota(order.begin(),order.end(),size_t{0});
                stable_sort(order.begin(),order.end(),[&](size_t a,size_t b) {
                    if(abs(layout[a].top()-layout[b].top())>graph_epsilon)
                        return layout[a].top()>layout[b].top();
                    return layout[a].type<layout[b].type;
                });
                const double top_max=layout[order.front()].top();
                const double band=max(2.0,0.05*max(1.0,model.input.boxH));
                for(size_t index : order) {
                    if(selected.size()>=k) break;
                    if(layout[index].top()<top_max-band-graph_epsilon) break;
                    append_unique(index);
                }
                fill_random();
                return selected;
            }
            auto center_of=[](const Tile& tile) {
                return Vec2{(tile.lo.x+tile.hi.x)*0.5,
                            (tile.lo.y+tile.hi.y)*0.5};
            };
            const double diagonal=max(1.0,sqrt(model.width*model.width+
                                                model.depth*model.depth));
            if(direction=="support") {
                size_t anchor=0;
                for(size_t i=1;i<n;++i)
                    if(layout[i].top()>layout[anchor].top()+graph_epsilon)
                        anchor=i;
                const Vec2 anchor_center=center_of(layout[anchor]);
                const double top_max=max(graph_epsilon,layout[anchor].top());
                vector<pair<double,size_t>> scores;
                scores.reserve(n);
                for(size_t i=0;i<n;++i) {
                    if(i==anchor) {
                        scores.push_back({numeric_limits<double>::infinity(),i});
                        continue;
                    }
                    const double distance=dist2(center_of(layout[i]),anchor_center);
                    const double proximity=1.0/(1.0+distance/diagonal);
                    const double vertical=1.0/(1.0+
                        abs(layout[i].z-layout[anchor].z)/
                        max(1.0,model.input.boxH));
                    const double score=0.55*layout[i].top()/top_max+
                        0.30*proximity+0.15*vertical+
                        1e-6*static_cast<double>(rng()&0xffffULL);
                    scores.push_back({score,i});
                }
                sort(scores.begin(),scores.end(),[](const auto& a,const auto& b) {
                    return a.first>b.first;
                });
                for(const auto& [score,index] : scores) {
                    (void)score;
                    if(selected.size()>=k) break;
                    append_unique(index);
                }
                fill_random();
                return selected;
            }
            if(direction=="region") {
                const array<Vec2,5> anchors{{
                    {0.25*model.width,0.25*model.depth},
                    {0.75*model.width,0.25*model.depth},
                    {0.25*model.width,0.75*model.depth},
                    {0.75*model.width,0.75*model.depth},
                    {0.50*model.width,0.50*model.depth}}};
                const Vec2 anchor=anchors[static_cast<size_t>(rng()%anchors.size())];
                vector<pair<double,size_t>> candidates;
                candidates.reserve(n);
                for(size_t i=0;i<n;++i) {
                    const double score=dist2(center_of(layout[i]),anchor)+
                        static_cast<double>(rng()%1000000ULL)*1e-9*diagonal;
                    candidates.push_back({score,i});
                }
                sort(candidates.begin(),candidates.end());
                for(const auto& [score,index] : candidates) {
                    (void)score;
                    if(selected.size()>=k) break;
                    selected.push_back(index);
                }
                fill_random();
                return selected;
            }
            if(direction=="layer") {
                double zlo=numeric_limits<double>::infinity();
                double zhi=-numeric_limits<double>::infinity();
                for(const auto& tile : layout) {
                    zlo=min(zlo,tile.z);
                    zhi=max(zhi,tile.top());
                }
                uniform_real_distribution<double> z_dist(zlo,zhi);
                const double target=z_dist(rng);
                vector<pair<double,size_t>> candidates;
                candidates.reserve(n);
                for(size_t i=0;i<n;++i) {
                    const double score=abs(layout[i].z-target)+
                        static_cast<double>(rng()%1000000ULL)*1e-9*
                        max(0.5,zhi-zlo);
                    candidates.push_back({score,i});
                }
                sort(candidates.begin(),candidates.end());
                for(const auto& [score,index] : candidates) {
                    (void)score;
                    if(selected.size()>=k) break;
                    selected.push_back(index);
                }
                fill_random();
                return selected;
            }
            // direction == "type": release one frequent type first, then fill.
            map<size_t,size_t> counts;
            for(const auto& tile : layout) ++counts[tile.type];
            vector<pair<size_t,size_t>> type_counts;
            for(const auto& [type,count] : counts)
                type_counts.push_back({count,type});
            sort(type_counts.begin(),type_counts.end(),[](const auto& a,const auto& b) {
                if(a.first!=b.first) return a.first>b.first;
                return a.second<b.second;
            });
            if(!type_counts.empty()) {
                const size_t choice_count=min<size_t>(3,type_counts.size());
                const size_t chosen=type_counts[static_cast<size_t>(rng()%choice_count)].second;
                for(size_t i=0;i<n && selected.size()<k;++i)
                    if(layout[i].type==chosen) selected.push_back(i);
            }
            fill_random();
            return selected;
        };

        struct PartialSnapshot {
            bool has=false;
            size_t parts=0;
            double hardness_mm3=0.0;
            double top_mm=numeric_limits<double>::infinity();
        };
        auto partial_snapshot=[&]()->PartialSnapshot {
            lock_guard lock(state_mu);
            PartialSnapshot snapshot;
            snapshot.has=best_partial_parts>0;
            snapshot.parts=best_partial_parts;
            snapshot.hardness_mm3=best_partial_hardness_mm3;
            snapshot.top_mm=best_partial_top_mm;
            return snapshot;
        };
        auto snapshot_is_better=[](const PartialSnapshot& now,
                                   const PartialSnapshot& before)->bool {
            if(!now.has) return false;
            if(!before.has) return true;
            // Part count dominates: a 37/39 partial is a stronger completion
            // signal than a harder 34/39 subset.  Hardness and top break ties.
            if(now.parts>before.parts) return true;
            if(now.parts<before.parts) return false;
            if(now.hardness_mm3>before.hardness_mm3+1e-6) return true;
            if(abs(now.hardness_mm3-before.hardness_mm3)<=1e-6 &&
               now.top_mm<before.top_mm-graph_epsilon) return true;
            return false;
        };

        const int worker_count=max(1,threads);
        vector<jthread> persistent_workers;
        persistent_workers.reserve(static_cast<size_t>(worker_count));
        for(int i=0;i<worker_count;++i)
            persistent_workers.emplace_back([&]{worker(0);});
        cout<<"internal_lns_start threads="<<worker_count
            <<" scheduler_mode="<<internal_scheduler_mode
            <<" direction_mode=local_progress_stagnation"
            <<" absolute_cap_sec="<<internal_direction_absolute_cap_sec
            <<" min_direction_expansions="<<internal_min_direction_expansions
            <<" stagnation_expansions="<<internal_stagnation_expansions
            <<" progress_grace_expansions="<<internal_progress_grace_expansions
            <<" add_child_yield_threshold="<<internal_add_child_yield_threshold
            <<" checkpoint_allow_add_yield_extension="
            <<(internal_checkpoint_allow_add_yield_extension?"yes":"no")
            <<" checkpoint_add_yield_threshold="
            <<internal_checkpoint_add_yield_threshold
            <<" max_node_budget_extensions="<<internal_max_node_budget_extensions
            <<" no_deep_progress_expansions="<<internal_no_deep_progress_expansions
            <<" no_deep_progress_nodes="<<internal_no_deep_progress_nodes
            <<" bootstrap_enabled="<<(internal_bootstrap_enabled?"yes":"no")
            <<" bootstrap_direction_max_nodes="
            <<internal_bootstrap_direction_max_nodes
            <<" bootstrap_node_budget_extension="
            <<internal_bootstrap_node_budget_extension
            <<" bootstrap_max_node_budget_extensions="
            <<internal_bootstrap_max_node_budget_extensions
            <<" bootstrap_stagnation_expansions="
            <<internal_bootstrap_stagnation_expansions
            <<" bootstrap_no_deep_progress_expansions="
            <<internal_bootstrap_no_deep_progress_expansions
            <<" bootstrap_no_deep_progress_nodes="
            <<internal_bootstrap_no_deep_progress_nodes
            <<" worker_local_task_budget="<<graph_worker_local_task_budget
            <<" retry_node_task_budget="<<graph_retry_node_task_budget
            <<" queue_retry_nodes_enabled="
            <<(graph_queue_retry_nodes_enabled?"yes":"no")
            <<" node_frontier_enabled="
            <<(internal_node_frontier_enabled?"yes":"no")
            <<" node_frontier_width="<<internal_node_frontier_width
            <<" depth_priority_enabled="
            <<(internal_depth_priority_enabled?"yes":"no")
            <<" depth_window="<<internal_depth_window
            <<" pressure_high="<<internal_depth_pressure_high
            <<" pressure_low="<<internal_depth_pressure_low
            <<" deferred_task_cap="<<internal_deferred_task_cap
            <<" status_every_sec="<<internal_status_every_sec
            <<" destroy_base="<<internal_destroy_base
            <<" destroy_growth="<<internal_destroy_growth<<endl;

        vector<SuspendedFrontier> suspended_frontiers;
        uint64_t direction_purged_total=0;
        uint64_t suspended_tasks_at_exit=0;
        uint64_t most_recent_epoch=0;
        bool allow_resume_next=false;

        auto task_is_obsolete=[&](const Task& task)->bool {
            if(!task.node) return true;
            if(task.node->search_exhausted.load(memory_order_relaxed)) return true;
            if(task.node->obsolete.load(memory_order_relaxed)) return true;
            if(hard_height_prune &&
               mm2um(task.node->top_mm)>=height_limit_um.load(memory_order_relaxed))
                return true;
            return false;
        };
        auto node_is_obsolete=[&](const shared_ptr<Node>& node)->bool {
            if(!node) return true;
            if(node->search_exhausted.load(memory_order_relaxed)) return true;
            if(node->obsolete.load(memory_order_relaxed)) return true;
            if(hard_height_prune &&
               mm2um(node->top_mm)>=height_limit_um.load(memory_order_relaxed))
                return true;
            return false;
        };
        auto frontier_size=[&](const SuspendedFrontier& frontier)->size_t {
            return frontier.tasks.size()+frontier.nodes.size();
        };
        auto purge_suspended_frontier=[&](size_t index,const char* reason) {
            auto& frontier=suspended_frontiers[index];
            const size_t purged=frontier_size(frontier);
            for(const auto& task : frontier.tasks)
                queue->discard_task(task,reason);
            for(auto& node : frontier.nodes) {
                lock_guard lock(node->mu);
                node->retry_ops.clear();
            }
            direction_purged_total+=purged;
            internal_direction_purged_tasks.fetch_add(purged,memory_order_relaxed);
            cout<<"internal_lns_suspended_purge epoch="<<frontier.record.epoch
                <<" direction="<<frontier.record.direction
                <<" reason="<<reason
                <<" items="<<purged
                <<" nodes="<<frontier.nodes.size()
                <<" tasks="<<frontier.tasks.size()<<endl;
            suspended_frontiers.erase(suspended_frontiers.begin()+
                static_cast<ptrdiff_t>(index));
        };
        auto suspended_task_count=[&]()->size_t {
            size_t total=0;
            for(const auto& frontier : suspended_frontiers)
                total+=frontier_size(frontier);
            return total;
        };

        while(!stop.load(memory_order_relaxed) && Clock::now()<deadline) {
            maybe_cold_state_sweep();
            internal_direction_paused.store(true,memory_order_relaxed);
            frontier_notify_all();

            // Re-evaluate deferred frontiers against the latest incumbent
            // threshold.  Obsolete tasks are genuinely valueless and can be
            // discarded; everything else remains suspended and resumable.
            uint64_t deferred_live_tasks=0;
            for(size_t i=0;i<suspended_frontiers.size();) {
                auto& frontier=suspended_frontiers[i];
                size_t purged=0;
                if(use_node_frontier) {
                    size_t write=0;
                    for(size_t node_index=0;node_index<frontier.nodes.size();
                        ++node_index) {
                        auto& node=frontier.nodes[node_index];
                        if(node_is_obsolete(node)) {
                            lock_guard lock(node->mu);
                            node->retry_ops.clear();
                            ++purged;
                        } else {
                            if(write!=node_index)
                                frontier.nodes[write]=move(node);
                            ++write;
                        }
                    }
                    frontier.nodes.resize(write);
                } else {
                    size_t write=0;
                    for(size_t task_index=0;task_index<frontier.tasks.size();
                        ++task_index) {
                        auto& task=frontier.tasks[task_index];
                        if(task_is_obsolete(task)) {
                            queue->discard_task(task,"suspended_obsolete");
                            ++purged;
                        } else {
                            if(write!=task_index)
                                frontier.tasks[write]=move(task);
                            ++write;
                        }
                    }
                    frontier.tasks.resize(write);
                }
                if(purged) {
                    direction_purged_total+=purged;
                    internal_direction_purged_tasks.fetch_add(
                        purged,memory_order_relaxed);
                }
                if(frontier_size(frontier)==0) {
                    suspended_frontiers.erase(
                        suspended_frontiers.begin()+static_cast<ptrdiff_t>(i));
                } else {
                    deferred_live_tasks+=frontier_size(frontier);
                    ++i;
                }
            }
            // Resource cap for preserved frontiers.  This is a resource-limit
            // purge only; the default cap is much larger than one queue.
            while(internal_suspended_task_cap>0 &&
                  deferred_live_tasks>internal_suspended_task_cap &&
                  !suspended_frontiers.empty()) {
                size_t worst=0;
                double worst_score=numeric_limits<double>::infinity();
                for(size_t i=0;i<suspended_frontiers.size();++i) {
                    const auto& record=suspended_frontiers[i].record;
                    const double score=static_cast<double>(record.direction_best_partial_parts)*
                            1e9+record.direction_best_partial_hardness_mm3+
                            (record.improved?1e15:0.0);
                    if(score<worst_score) {
                        worst_score=score;
                        worst=i;
                    }
                }
                const size_t purged=frontier_size(suspended_frontiers[worst]);
                deferred_live_tasks-=purged;
                purge_suspended_frontier(worst,"suspended_resource_cap");
            }
            if(internal_suspended_task_cap==0 && !suspended_frontiers.empty()) {
                while(!suspended_frontiers.empty())
                    purge_suspended_frontier(
                        suspended_frontiers.size()-1,"suspended_resource_cap");
                deferred_live_tasks=0;
            }

            SuspendedFrontier resumed_frontier;
            bool resume_this_episode=false;
            if(allow_resume_next) {
                size_t best_index=numeric_limits<size_t>::max();
                double best_score=-numeric_limits<double>::infinity();
                for(size_t i=0;i<suspended_frontiers.size();++i) {
                    const auto& frontier=suspended_frontiers[i];
                    if(frontier.resume_attempts>=internal_max_resume_attempts)
                        continue;
                    // Give a fresh direction at least one full episode before
                    // resuming the frontier it just produced.
                    if(frontier.record.epoch==most_recent_epoch) continue;
                    const auto& record=frontier.record;
                    const double score=static_cast<double>(record.direction_best_partial_parts)*
                            1e9+record.direction_best_partial_hardness_mm3+
                            static_cast<double>(frontier_size(frontier))*1e3+
                            (record.improved?1e15:0.0);
                    if(score>best_score) {
                        best_score=score;
                        best_index=i;
                    }
                }
                if(best_index!=numeric_limits<size_t>::max()) {
                    resumed_frontier=move(suspended_frontiers[best_index]);
                    suspended_frontiers.erase(suspended_frontiers.begin()+
                        static_cast<ptrdiff_t>(best_index));
                    deferred_live_tasks-=frontier_size(resumed_frontier);
                    resume_this_episode=true;
                }
            }

            InternalDirectionRecord record;
            const uint64_t expanded_before=expanded.load(memory_order_relaxed);
            const uint64_t nodes_before=registered_nodes.load(memory_order_relaxed);
            const uint64_t add_children_before=add_edges.load(memory_order_relaxed);
            const uint64_t complete_candidates_before=
                complete_candidates_validated_count.load(memory_order_relaxed);
            const uint64_t complete_threshold_before=
                complete_threshold_rejection_count.load(memory_order_relaxed);
            const uint64_t dropped_before=frontier_dropped();
            const double start_sec=elapsed_seconds();
            const double best_before=best_lid_now();
            const PartialSnapshot start_partial=partial_snapshot();
            // Bootstrap budgets are for true empty-box exploration.  A
            // caller-supplied partial seed already has structure; using the
            // 50k-node bootstrap budget for every repair direction causes
            // massive node churn without completion progress.  Seeded runs
            // use the normal bounded direction budget instead.
            const bool seeded_nonempty =
                initial_placed>0 || (seed_layout && !seed_layout->empty());
            const bool bootstrap_episode=
                internal_bootstrap_enabled && !isfinite(best_before) &&
                !seeded_nonempty;
            const size_t episode_direction_max_nodes=bootstrap_episode ?
                internal_bootstrap_direction_max_nodes :
                internal_direction_max_nodes;
            const size_t episode_node_budget_extension=bootstrap_episode ?
                internal_bootstrap_node_budget_extension :
                internal_node_budget_extension;
            const size_t episode_max_node_budget_extensions=bootstrap_episode ?
                internal_bootstrap_max_node_budget_extensions :
                internal_max_node_budget_extensions;
            const size_t episode_stagnation_expansions=bootstrap_episode ?
                internal_bootstrap_stagnation_expansions :
                internal_stagnation_expansions;
            const size_t episode_no_deep_progress_expansions=bootstrap_episode ?
                internal_bootstrap_no_deep_progress_expansions :
                internal_no_deep_progress_expansions;
            const size_t episode_no_deep_progress_nodes=bootstrap_episode ?
                internal_bootstrap_no_deep_progress_nodes :
                internal_no_deep_progress_nodes;

            if(resume_this_episode) {
                record=move(resumed_frontier.record);
                record.epoch=next_direction_epoch++;
                record.trigger="resume_suspended_frontier";
                record.resumed_from_suspension=true;
                record.bootstrap_mode=bootstrap_episode;
                record.expanded_start=expanded_before;
                record.nodes_before=nodes_before;
                record.queue_purged=0;
                record.queue_suspended=0;
                record.queue_resumed=0;
                record.queue_dropped_before=dropped_before;
                record.start_sec=start_sec;
                record.best_lid_before=best_before;
                record.improved=false;
                record.quiet_exit=false;
                record.node_budget_hit=false;
                record.node_budget_checkpoints=0;
                record.node_budget_extensions=0;
                record.node_budget_add_yield_extensions=0;
                record.direction_added_nodes=0;
                record.direction_add_children=0;
                record.direction_complete_candidates=0;
                record.direction_complete_threshold_rejections=0;
                record.direction_best_partial_parts=start_partial.parts;
                record.direction_best_partial_hardness_mm3=start_partial.hardness_mm3;
                record.direction_best_partial_top_mm=start_partial.top_mm;
                record.direction_last_progress_expanded=expanded_before;
                record.direction_last_progress_sec=start_sec;
                record.direction_last_deep_progress_expanded=expanded_before;
                record.direction_last_deep_progress_nodes=nodes_before;
                record.direction_last_deep_progress_sec=start_sec;
                record.direction_deep_progress_events=0;
                record.direction_churn_progress_events=0;
                record.direction_switch_reason.clear();
                record.recent_window_expanded=0;
                record.recent_window_complete_candidates=0;
                record.recent_add_child_yield=0.0;
                record.resume_attempts=resumed_frontier.resume_attempts+1;

                size_t resumed_count=0;
                size_t rejected_count=0;
                if(use_node_frontier) {
                    for(auto& node : resumed_frontier.nodes) {
                        node_frontier->push(node);
                        ++resumed_count;
                    }
                } else {
                    for(auto& task : resumed_frontier.tasks) {
                        if(submit_task(move(task),true)) ++resumed_count;
                        else ++rejected_count;
                    }
                }
                record.queue_resumed=resumed_count;
                record.queue_purged+=rejected_count;
                direction_purged_total+=rejected_count;
                internal_direction_resumed_tasks.fetch_add(
                    resumed_count,memory_order_relaxed);
                internal_direction_purged_tasks.fetch_add(
                    rejected_count,memory_order_relaxed);
                cout<<"internal_lns_resume epoch="<<record.epoch
                    <<" direction="<<record.direction
                    <<" source_epoch="<<resumed_frontier.record.epoch
                    <<" resumed_tasks="<<resumed_count
                    <<" rejected_tasks="<<rejected_count
                    <<" seed_parts="<<record.seed_parts
                    <<" best_lid_before="<<fixed<<setprecision(3)
                    <<(isfinite(best_before)?best_before:-1.0)
                    <<" elapsed_sec="<<start_sec<<endl;
                if(event_log.enabled) {
                    ostringstream j;
                    j<<"{\"t\":"<<fixed<<setprecision(6)<<start_sec
                     <<",\"event\":\"internal_lns_resume\""
                     <<",\"epoch\":"<<record.epoch
                     <<",\"source_epoch\":"<<resumed_frontier.record.epoch
                     <<",\"direction\":\""<<graph_log_json_string(record.direction)<<"\""
                     <<",\"resumed_tasks\":"<<resumed_count
                     <<",\"rejected_tasks\":"<<rejected_count
                     <<"}";
                    event_log.log(j.str(),true);
                }
            } else {
                string direction;
                const bool have_complete_before=isfinite(best_before);
                if(!initial_completion_attempted && seeded_nonempty &&
                   !have_complete_before) {
                    // Before macro perturbing a caller-supplied seed, spend
                    // one bounded direction trying to complete it in place.
                    // This prevents every iteration from destroying a good
                    // partial before asking whether its missing parts fit.
                    direction="complete";
                    initial_completion_attempted=true;
                } else if(force_top_destroy) {
                    direction="top";
                    force_top_destroy=false;
                } else {
                    direction=direction_order[
                        direction_index%direction_order.size()];
                }
                Layout source=best_source_layout();
                shared_ptr<Node> source_node;
                if(direction!="empty" && failure_streak>0 &&
                   !elite_partial_layouts.empty() &&
                   internal_elite_source_percent>0 &&
                   (direction_rng()%100ULL)<internal_elite_source_percent) {
                    auto& elite=elite_partial_layouts[
                        static_cast<size_t>(direction_rng()%elite_partial_layouts.size())];
                    // Never replace a deeper source with a smaller seed merely
                    // for diversity; the destroy operation already supplies
                    // the perturbation.
                    if(elite.first.size()>=source.size()) {
                        source=elite.first;
                        source_node=elite.second;
                    }
                }
                if(!source_node) {
                    const Key source_key=model.key(source);
                    lock_guard lock(index_mu);
                    auto candidates=index->lookup_layout(source_key);
                    for(const auto& candidate : candidates) {
                        if(candidate->contact_graph_state==
                           ContactGraphState::Exact) {
                            source_node=candidate;
                            break;
                        }
                    }
                }
                const size_t source_n=source.size();
                const double raw_k=static_cast<double>(internal_destroy_base)*
                    pow(internal_destroy_growth,
                        static_cast<double>(min<size_t>(failure_streak,64)));
                size_t requested_k=source_n==0 ? 0 :
                    min<size_t>(source_n,max<size_t>(1,
                        static_cast<size_t>(llround(raw_k))));
                requested_k=min<size_t>(requested_k,
                    internal_destroy_max_parts);
                if(direction=="empty") requested_k=source_n;
                else if(direction=="complete") requested_k=0;
                else if(source_n>0) requested_k=min<size_t>(source_n-1,requested_k);
                if(source_n<=1 && direction!="empty" &&
                   direction!="complete") direction="empty";
                const uint64_t epoch=next_direction_epoch++;
                const size_t source_parts=source.size();

                vector<size_t> selected;
                if(direction!="complete")
                    selected=select_remove_indices(
                        source,direction,requested_k,direction_rng);
                sort(selected.begin(),selected.end(),greater<size_t>());
                Layout partial=source;
                vector<size_t> removed_types;
                for(size_t index : selected) {
                    if(index>=partial.size()) continue;
                    removed_types.push_back(partial[index].type);
                    partial.erase(partial.begin()+static_cast<ptrdiff_t>(index));
                }
                while(!partial.empty() &&
                      mm2um(layout_height(partial))>=
                          height_limit_um.load(memory_order_relaxed)) {
                    size_t top_index=0;
                    for(size_t i=1;i<partial.size();++i)
                        if(partial[i].top()>partial[top_index].top()+graph_epsilon)
                            top_index=i;
                    removed_types.push_back(partial[top_index].type);
                    partial.erase(partial.begin()+static_cast<ptrdiff_t>(top_index));
                }
                vector<size_t> unique_types;
                for(size_t type : removed_types)
                    if(find(unique_types.begin(),unique_types.end(),type)==
                       unique_types.end())
                        unique_types.push_back(type);

                record.epoch=epoch;
                record.direction=direction;
                record.trigger=direction=="complete" ?
                    "seed_completion" : "local_lns_perturbation";
                record.bootstrap_mode=bootstrap_episode;
                record.source_parts=source_parts;
                record.requested_remove=requested_k;
                record.removed_parts=removed_types.size();
                record.seed_parts=partial.size();
                record.focused_types=unique_types.size();
                record.expanded_start=expanded_before;
                record.nodes_before=nodes_before;
                record.queue_dropped_before=dropped_before;
                record.start_sec=start_sec;
                record.best_lid_before=best_before;
                record.direction_best_partial_parts=start_partial.parts;
                record.direction_best_partial_hardness_mm3=start_partial.hardness_mm3;
                record.direction_best_partial_top_mm=start_partial.top_mm;
                record.direction_last_progress_expanded=expanded_before;
                record.direction_last_progress_sec=start_sec;
                record.direction_last_deep_progress_expanded=expanded_before;
                record.direction_last_deep_progress_nodes=nodes_before;
                record.direction_last_deep_progress_sec=start_sec;
                record.direction_deep_progress_events=0;
                record.direction_churn_progress_events=0;
                for(size_t type : unique_types)
                    record.removed_type_ids.push_back(graph_type_id(type));

                auto [seed_node,inserted]=register_node(move(partial),"lns_seed",nullptr,
                    numeric_limits<size_t>::max(),numeric_limits<size_t>::max(),
                    numeric_limits<size_t>::max(),true,source_node);
                if(!seed_node) {
                    record.inserted=false;
                } else {
                    {
                        lock_guard lock(seed_node->mu);
                        seed_node->direction_epoch=epoch;
                        seed_node->freed_space=true;
                        seed_node->readd_queue=unique_types;
                        for(size_t type : unique_types)
                            seed_node->recovery_targets.insert(type);
                    }
                    record.inserted=true;
                    internal_perturbation_count.fetch_add(1,memory_order_relaxed);
                    if(inserted) {
                        internal_seed_nodes.fetch_add(1,memory_order_relaxed);
                        if(seed_node->part_count()>=2) {
                            elite_partial_layouts.push_back(
                                {seed_node->layout(),seed_node});
                            if(elite_partial_layouts.size()>12) {
                                sort(elite_partial_layouts.begin(),
                                     elite_partial_layouts.end(),
                                    [&](const auto& a,const auto& b) {
                                        if(a.first.size()!=b.first.size())
                                            return a.first.size()>b.first.size();
                                        return layout_height(a.first)<layout_height(b.first);
                                    });
                                elite_partial_layouts.resize(12);
                            }
                        }
                    } else {
                        internal_duplicate_seeds.fetch_add(1,memory_order_relaxed);
                    }
                    schedule_add(seed_node);
                    size_t focused=0;
                    for(size_t type : unique_types) {
                        schedule_add_type(seed_node,type,true);
                        ++focused;
                    }
                    record.focused_types=focused;
                    cout<<"internal_lns_direction epoch="<<epoch
                        <<" direction="<<direction
                        <<" bootstrap="<<(bootstrap_episode?"yes":"no")
                        <<" node_limit="<<episode_direction_max_nodes
                        <<" source_parts="<<source_parts
                        <<" remove_k="<<record.removed_parts
                        <<" seed_parts="<<record.seed_parts
                        <<" focused_types="<<focused
                        <<" inserted="<<(inserted?"yes":"duplicate")
                        <<" best_lid_before="<<fixed<<setprecision(3)
                        <<(isfinite(best_before)?best_before:-1.0)
                        <<" elapsed_sec="<<start_sec<<endl;
                    if(event_log.enabled) {
                        ostringstream j;
                        j<<"{\"t\":"<<fixed<<setprecision(6)<<start_sec
                         <<",\"event\":\"internal_direction\""
                         <<",\"epoch\":"<<epoch
                         <<",\"direction\":\""<<graph_log_json_string(direction)<<"\""
                         <<",\"bootstrap\":"<<(bootstrap_episode?"true":"false")
                         <<",\"node_limit\":"<<episode_direction_max_nodes
                         <<",\"source_parts\":"<<source_parts
                         <<",\"remove_parts\":"<<record.removed_parts
                         <<",\"seed_parts\":"<<record.seed_parts
                         <<",\"focused_types\":"<<record.focused_types
                         <<",\"inserted\":"<<(inserted?"true":"false")
                         <<",\"best_lid_before_mm\":"<<best_before
                         <<"}";
                        event_log.log(j.str(),true);
                    }
                }
            }

            // Release the workers into this direction/frontier.
            internal_direction_paused.store(false,memory_order_relaxed);
            frontier_notify_all();

            const auto episode_started=Clock::now();
            uint64_t window_start_expanded=expanded_before;
            uint64_t window_start_add_children=add_children_before;
            uint64_t window_start_complete=complete_candidates_before;
            uint64_t last_deep_progress_expanded=expanded_before;
            uint64_t last_deep_progress_nodes=nodes_before;
            size_t last_deep_partial_parts=start_partial.parts;
            double last_deep_partial_hardness=start_partial.hardness_mm3;
            double last_deep_partial_top=start_partial.top_mm;
            uint64_t last_deep_complete=complete_candidates_before;
            uint64_t last_churn_add_children=add_children_before;
            uint64_t wall_window_start_expanded=expanded_before;
            uint64_t wall_window_start_children=add_children_before;
            uint64_t wall_window_start_height_pruned=
                height_pruned_child_count.load(memory_order_relaxed);
            uint64_t deep_progress_events=0;
            uint64_t churn_progress_events=0;
            double last_deep_progress_sec=start_sec;
            uint64_t next_node_budget=nodes_before+episode_direction_max_nodes;
            uint64_t checkpoint_expanded=expanded_before;
            uint64_t checkpoint_add_children=add_children_before;
            uint64_t checkpoint_complete=complete_candidates_before;
            size_t checkpoint_partial_parts=start_partial.parts;
            double checkpoint_partial_hardness=start_partial.hardness_mm3;
            double checkpoint_partial_top=start_partial.top_mm;
            double checkpoint_best_lid=best_before;
            uint64_t checkpoint_nodes=nodes_before;
            bool queue_was_quiet=false;
            string switch_reason;
            uint64_t last_status_expanded=expanded_before;
            double last_status_sec=elapsed_seconds();
            double next_status_sec=last_status_sec+internal_status_every_sec;

            while(!stop.load(memory_order_relaxed) && Clock::now()<deadline) {
                this_thread::sleep_for(chrono::milliseconds(100));
                maybe_cold_state_sweep();
                const double episode_elapsed=
                    chrono::duration<double>(Clock::now()-episode_started).count();
                const uint64_t expanded_now=expanded.load(memory_order_relaxed);
                const uint64_t nodes_now=registered_nodes.load(memory_order_relaxed);
                const uint64_t add_children_now=add_edges.load(memory_order_relaxed);
                const uint64_t complete_now=
                    complete_candidates_validated_count.load(memory_order_relaxed);
                const uint64_t threshold_now=
                    complete_threshold_rejection_count.load(memory_order_relaxed);
                const double best_now=best_lid_now();
                const PartialSnapshot partial_now=partial_snapshot();
                const bool quiet_now=frontier_is_quiet();

                const uint64_t local_expanded=expanded_now-record.expanded_start;
                record.direction_add_children=
                    add_children_now-add_children_before;
                record.direction_complete_candidates=
                    complete_now-complete_candidates_before;
                record.direction_complete_threshold_rejections=
                    threshold_now-complete_threshold_before;
                record.direction_best_partial_parts=partial_now.parts;
                record.direction_best_partial_hardness_mm3=partial_now.hardness_mm3;
                record.direction_best_partial_top_mm=partial_now.top_mm;

                const uint64_t wall_window_expanded=
                    expanded_now-wall_window_start_expanded;
                const uint64_t wall_window_children=
                    add_children_now-wall_window_start_children;
                const uint64_t wall_window_height_pruned=
                    height_pruned_child_count.load(memory_order_relaxed)-
                    wall_window_start_height_pruned;
                if(wall_window_expanded>=
                       internal_wall_yield_window_expansions) {
                    const bool wall_candidate=
                        wall_window_children==0 &&
                        wall_window_height_pruned>0;
                    wall_window_start_expanded=expanded_now;
                    wall_window_start_children=add_children_now;
                    wall_window_start_height_pruned=
                        height_pruned_child_count.load(memory_order_relaxed);
                    if(wall_candidate) {
                        const double now_sec=elapsed_seconds();
                        const bool enough_direction_work=
                            local_expanded>=
                                internal_wall_min_direction_expansions;
                        const bool cooldown_elapsed=
                            now_sec-last_wall_detection_sec>=
                                internal_wall_cooldown_sec;
                        if(enough_direction_work && cooldown_elapsed) {
                            internal_wall_detections.fetch_add(
                                1,memory_order_relaxed);
                            last_wall_detection_sec=now_sec;
                            ++failure_streak;
                            force_top_destroy=true;
                            switch_reason="wall_detected_add_dead_end";
                            break;
                        }
                        if(!enough_direction_work || !cooldown_elapsed)
                            wall_detection_cooldown_blocks++;
                    }
                }

                const uint64_t window_expanded=
                    expanded_now-window_start_expanded;
                const uint64_t window_add_children=
                    add_children_now-window_start_add_children;
                const uint64_t window_complete=
                    complete_now-window_start_complete;
                const double recent_yield=window_expanded>0 ?
                    static_cast<double>(window_add_children)/
                        static_cast<double>(window_expanded) : 0.0;
                record.recent_window_expanded=window_expanded;
                record.recent_window_complete_candidates=window_complete;
                record.recent_add_child_yield=recent_yield;
                if(window_expanded>=internal_progress_window_expansions) {
                    window_start_expanded=expanded_now;
                    window_start_add_children=add_children_now;
                    window_start_complete=complete_now;
                }

                bool deep_progress=false;
                if(isfinite(best_now) &&
                   (!isfinite(record.best_lid_before) ||
                    best_now<record.best_lid_before-1e-6))
                    deep_progress=true;
                if(snapshot_is_better(partial_now, PartialSnapshot{
                        .has=last_deep_partial_parts>0,
                        .parts=last_deep_partial_parts,
                        .hardness_mm3=last_deep_partial_hardness,
                        .top_mm=last_deep_partial_top}))
                    deep_progress=true;
                if(complete_now>last_deep_complete)
                    deep_progress=true;
                const bool add_child_churn=
                    add_children_now>last_churn_add_children &&
                    recent_yield>=internal_add_child_yield_threshold;
                const bool queue_churn=!quiet_now && queue_was_quiet;
                queue_was_quiet=quiet_now;

                if(deep_progress) {
                    ++deep_progress_events;
                    last_deep_progress_expanded=expanded_now;
                    last_deep_progress_nodes=nodes_now;
                    last_deep_partial_parts=partial_now.parts;
                    last_deep_partial_hardness=partial_now.hardness_mm3;
                    last_deep_partial_top=partial_now.top_mm;
                    last_deep_complete=complete_now;
                    last_deep_progress_sec=elapsed_seconds();
                    record.direction_last_deep_progress_expanded=expanded_now;
                    record.direction_last_deep_progress_nodes=nodes_now;
                    record.direction_last_deep_progress_sec=last_deep_progress_sec;
                    record.direction_last_progress_expanded=expanded_now;
                    record.direction_last_progress_sec=last_deep_progress_sec;
                }
                if(add_child_churn || queue_churn) {
                    ++churn_progress_events;
                    last_churn_add_children=add_children_now;
                    record.direction_churn_progress_events=churn_progress_events;
                }
                record.direction_deep_progress_events=deep_progress_events;

                const double status_now_sec=elapsed_seconds();
                if(status_now_sec>=next_status_sec) {
                    const size_t queue_pending=frontier_pending_count();
                    const size_t queue_deferred=frontier_deferred_size();
                    const size_t queue_total=queue_pending+queue_deferred;
                    const size_t queue_active=frontier_active_count();
                    const size_t suspended_now=suspended_task_count();
                    const uint64_t dropped_now=frontier_dropped();
                    const double status_dt=max(1e-9,status_now_sec-last_status_sec);
                    const double expanded_per_sec=
                        static_cast<double>(expanded_now-last_status_expanded)/
                            status_dt;
                    const size_t rss_kb=process_resident_kb();

                    InternalStatusSample sample;
                    sample.sec=status_now_sec;
                    sample.episode_sec=episode_elapsed;
                    sample.epoch=record.epoch;
                    sample.direction=record.direction;
                    sample.resumed_from_suspension=record.resumed_from_suspension;
                    sample.expanded_total=expanded_now;
                    sample.expanded_direction=local_expanded;
                    sample.nodes_total=nodes_now;
                    sample.nodes_direction=nodes_now-record.nodes_before;
                    sample.queue_pending=queue_pending;
                    sample.queue_deferred=queue_deferred;
                    sample.queue_total=queue_total;
                    sample.queue_active=queue_active;
                    sample.suspended_tasks=suspended_now;
                    sample.suspended_frontiers=suspended_frontiers.size();
                    sample.best_lid_mm=best_now;
                    sample.best_partial_parts=partial_now.parts;
                    sample.best_partial_hardness_mm3=partial_now.hardness_mm3;
                    sample.best_partial_top_mm=partial_now.top_mm;
                    sample.since_progress_exp=expanded_now-last_deep_progress_expanded;
                    sample.since_progress_sec=
                        status_now_sec-last_deep_progress_sec;
                    sample.since_deep_progress_exp=
                        expanded_now-last_deep_progress_expanded;
                    sample.since_deep_progress_nodes=
                        nodes_now-last_deep_progress_nodes;
                    sample.deep_progress_events=deep_progress_events;
                    sample.churn_progress_events=churn_progress_events;
                    sample.recent_window_expanded=record.recent_window_expanded;
                    sample.recent_add_child_yield=record.recent_add_child_yield;
                    sample.recent_complete_candidates=
                        record.recent_window_complete_candidates;
                    sample.complete_candidates_direction=
                        complete_now-complete_candidates_before;
                    sample.complete_threshold_rejections_direction=
                        threshold_now-complete_threshold_before;
                    sample.node_budget_checkpoints=
                        record.node_budget_checkpoints;
                    sample.node_budget_extensions=
                        record.node_budget_extensions;
                    sample.next_node_budget=next_node_budget;
                    sample.expanded_per_sec=expanded_per_sec;
                    sample.queue_dropped_total=dropped_now;
                    sample.rss_kb=rss_kb;
                    status_history.push_back(sample);

                    ostringstream line;
                    line<<fixed<<setprecision(3)
                        <<"internal_lns_status t="<<status_now_sec
                        <<" epoch="<<record.epoch
                        <<" dir="<<record.direction
                        <<" resumed="<<(record.resumed_from_suspension?"yes":"no")
                        <<" episode_sec="<<episode_elapsed
                        <<" expanded_total="<<expanded_now
                        <<" expanded_dir="<<local_expanded
                        <<" expanded_per_sec="<<expanded_per_sec
                        <<" nodes_total="<<nodes_now
                        <<" nodes_dir="<<(nodes_now-record.nodes_before)
                        <<" queue_pending="<<queue_pending
                        <<" queue_deferred="<<queue_deferred
                        <<" queue_total="<<queue_total
                        <<" queue_active="<<queue_active
                        <<" suspended_tasks="<<suspended_now
                        <<" suspended_frontiers="<<suspended_frontiers.size()
                        <<" best_lid_mm="
                        <<(isfinite(best_now)?to_string(best_now):string("inf"))
                        <<" best_partial="<<partial_now.parts
                        <<" best_partial_hardness_mm3="
                        <<partial_now.hardness_mm3
                        <<" best_partial_top_mm="<<partial_now.top_mm
                        <<" since_deep_progress_exp="
                        <<(expanded_now-last_deep_progress_expanded)
                        <<" since_deep_progress_nodes="
                        <<(nodes_now-last_deep_progress_nodes)
                        <<" since_deep_progress_sec="
                        <<(status_now_sec-last_deep_progress_sec)
                        <<" deep_progress_events="<<deep_progress_events
                        <<" churn_progress_events="<<churn_progress_events
                        <<" recent_window_expanded="<<record.recent_window_expanded
                        <<" recent_add_yield="<<record.recent_add_child_yield
                        <<" recent_complete="
                        <<record.recent_window_complete_candidates
                        <<" complete_candidates_dir="
                        <<(complete_now-complete_candidates_before)
                        <<" threshold_rejects_dir="
                        <<(threshold_now-complete_threshold_before)
                        <<" checkpoints="<<record.node_budget_checkpoints
                        <<" extensions="<<record.node_budget_extensions
                        <<" next_node_budget="<<next_node_budget
                        <<" queue_dropped_total="<<dropped_now
                        <<" rss_mb="
                        <<(rss_kb>0?static_cast<double>(rss_kb)/1024.0:0.0);
                    cout<<line.str()<<endl;

                    if(event_log.enabled) {
                        ostringstream j;
                        j<<"{\"t\":"<<fixed<<setprecision(6)<<status_now_sec
                         <<",\"event\":\"internal_lns_status\""
                         <<",\"epoch\":"<<record.epoch
                         <<",\"direction\":\""<<graph_log_json_string(record.direction)<<"\""
                         <<",\"resumed\":"<<(record.resumed_from_suspension?"true":"false")
                         <<",\"episode_sec\":"<<episode_elapsed
                         <<",\"expanded_total\":"<<expanded_now
                         <<",\"expanded_dir\":"<<local_expanded
                         <<",\"expanded_per_sec\":"<<expanded_per_sec
                         <<",\"nodes_total\":"<<nodes_now
                         <<",\"queue_pending\":"<<queue_pending
                         <<",\"queue_deferred\":"<<queue_deferred
                         <<",\"queue_total\":"<<queue_total
                         <<",\"queue_active\":"<<queue_active
                         <<",\"suspended_tasks\":"<<suspended_now
                         <<",\"best_partial_parts\":"<<partial_now.parts
                         <<",\"since_deep_progress_exp\":"
                         <<(expanded_now-last_deep_progress_expanded)
                         <<",\"since_deep_progress_nodes\":"
                         <<(nodes_now-last_deep_progress_nodes)
                         <<",\"deep_progress_events\":"<<deep_progress_events
                         <<",\"recent_add_yield\":"<<record.recent_add_child_yield
                         <<",\"recent_complete\":"<<record.recent_window_complete_candidates
                         <<",\"rss_kb\":"<<rss_kb
                         <<"}";
                        event_log.log(j.str());
                    }

                    last_status_expanded=expanded_now;
                    last_status_sec=status_now_sec;
                    next_status_sec=status_now_sec+internal_status_every_sec;
                    if(memory_accounting_every_sec>0.0 &&
                       status_now_sec>=next_memory_accounting_sec) {
                        Json account=collect_memory_accounting();
                        account["event"]="memory_accounting";
                        account["sec"]=status_now_sec;
                        if(memory_accounting_log) {
                            memory_accounting_log<<json_dump(account,0)<<'\n';
                            memory_accounting_log.flush();
                        }
                        cout<<"memory_accounting "<<json_dump(account,0)<<endl;
                        next_memory_accounting_sec=
                            status_now_sec+memory_accounting_every_sec;
                    }
                }

                if(isfinite(best_now) &&
                   (!isfinite(record.best_lid_before) ||
                    best_now<record.best_lid_before-1e-6)) {
                    switch_reason="incumbent_improved";
                    break;
                }

                if(nodes_now>=next_node_budget) {
                    record.node_budget_hit=true;
                    ++record.node_budget_checkpoints;
                    internal_node_budget_hits.fetch_add(1,memory_order_relaxed);
                    // Resource checkpoint: stop taking new work, let active
                    // tasks finish, then decide extend-vs-rotate.  This is not
                    // a time window and must not park workers indefinitely.
                    internal_direction_paused.store(true,memory_order_relaxed);
                    frontier_notify_all();
                    const bool drained=frontier_wait_active_zero_until(deadline);
                    if(stop.load(memory_order_relaxed) ||
                       Clock::now()>=deadline) {
                        switch_reason="global_stop";
                        break;
                    }
                    if(!drained) {
                        switch_reason="global_deadline_waiting_for_active";
                        break;
                    }
                    const uint64_t drain_expanded=
                        expanded.load(memory_order_relaxed);
                    const uint64_t drain_nodes=
                        registered_nodes.load(memory_order_relaxed);
                    const uint64_t drain_add_children=
                        add_edges.load(memory_order_relaxed);
                    const uint64_t drain_complete=
                        complete_candidates_validated_count.load(memory_order_relaxed);
                    const double drain_best=best_lid_now();
                    const PartialSnapshot drain_partial=partial_snapshot();
                    const uint64_t checkpoint_expanded_delta=
                        drain_expanded-checkpoint_expanded;
                    const uint64_t checkpoint_add_delta=
                        drain_add_children-checkpoint_add_children;
                    const double checkpoint_yield=checkpoint_expanded_delta>0 ?
                        static_cast<double>(checkpoint_add_delta)/
                            static_cast<double>(checkpoint_expanded_delta) : 0.0;
                    bool checkpoint_deep_progress=false;
                    if(isfinite(drain_best) &&
                       (!isfinite(checkpoint_best_lid) ||
                        drain_best<checkpoint_best_lid-1e-6))
                        checkpoint_deep_progress=true;
                    if(snapshot_is_better(drain_partial, PartialSnapshot{
                            .has=checkpoint_partial_parts>0,
                            .parts=checkpoint_partial_parts,
                            .hardness_mm3=checkpoint_partial_hardness,
                            .top_mm=checkpoint_partial_top}))
                        checkpoint_deep_progress=true;
                    if(drain_complete>checkpoint_complete)
                        checkpoint_deep_progress=true;
                    const bool checkpoint_add_yield_progress=
                        internal_checkpoint_allow_add_yield_extension &&
                        checkpoint_add_delta>0 &&
                        checkpoint_yield>=
                            internal_checkpoint_add_yield_threshold;
                    const bool completion_mode=
                        !isfinite(record.best_lid_before);
                    const bool partial_add_yield_cap_reached=
                        completion_mode &&
                        record.node_budget_add_yield_extensions>=
                            internal_partial_add_yield_extension_limit;
                    const bool checkpoint_add_yield_allowed=
                        checkpoint_add_yield_progress &&
                        !partial_add_yield_cap_reached;
                    const bool checkpoint_progress=
                        checkpoint_deep_progress ||
                        checkpoint_add_yield_allowed;
                    const string checkpoint_progress_kind=
                        checkpoint_deep_progress &&
                            checkpoint_add_yield_allowed ? "deep+add_yield" :
                        checkpoint_deep_progress ? "deep" :
                        checkpoint_add_yield_allowed ? "add_yield" :
                        checkpoint_add_yield_progress ? "add_yield_capped" :
                        "none";
                    const bool extension_cap_reached=
                        record.node_budget_extensions>=
                            episode_max_node_budget_extensions;
                    const bool will_extend=
                        checkpoint_progress && !extension_cap_reached;
                    const string checkpoint_action=will_extend ?
                        (checkpoint_deep_progress ?
                            string("extend") : string("extend_add_yield")) :
                        (checkpoint_progress ? string("rotate_extension_cap") :
                         checkpoint_add_yield_progress ?
                            string("rotate_add_yield_limit") :
                            string("rotate_no_deep_progress"));

                    const size_t checkpoint_queue_pending=
                        frontier_pending_count();
                    const size_t checkpoint_queue_active=
                        frontier_active_count();
                    const size_t checkpoint_suspended_tasks=
                        suspended_task_count();
                    const uint64_t checkpoint_nodes_delta=
                        drain_nodes-checkpoint_nodes;
                    const size_t checkpoint_rss_kb=process_resident_kb();
                    cout<<"internal_lns_checkpoint t="<<fixed<<setprecision(3)
                        <<elapsed_seconds()
                        <<" epoch="<<record.epoch
                        <<" dir="<<record.direction
                        <<" checkpoint="<<record.node_budget_checkpoints
                        <<" nodes_total="<<drain_nodes
                        <<" nodes_dir="<<(drain_nodes-record.nodes_before)
                        <<" nodes_since_checkpoint="<<checkpoint_nodes_delta
                        <<" next_node_budget="<<next_node_budget
                        <<" expanded_delta="<<checkpoint_expanded_delta
                        <<" add_children_delta="<<checkpoint_add_delta
                        <<" add_yield="<<checkpoint_yield
                        <<" complete_candidates_delta="
                        <<(drain_complete-checkpoint_complete)
                        <<" deep_progress="
                        <<(checkpoint_deep_progress?"yes":"no")
                        <<" add_yield_progress="
                        <<(checkpoint_add_yield_progress?"yes":"no")
                        <<" checkpoint_progress="<<checkpoint_progress_kind
                        <<" extensions_used="<<record.node_budget_extensions
                        <<" extensions_max="<<episode_max_node_budget_extensions
                        <<" bootstrap="<<(bootstrap_episode?"yes":"no")
                        <<" best_partial="<<drain_partial.parts
                        <<" best_partial_hardness_mm3="
                        <<drain_partial.hardness_mm3
                        <<" since_deep_progress_exp="
                        <<(drain_expanded-last_deep_progress_expanded)
                        <<" since_deep_progress_nodes="
                        <<(drain_nodes-last_deep_progress_nodes)
                        <<" queue_pending="<<checkpoint_queue_pending
                        <<" queue_active="<<checkpoint_queue_active
                        <<" suspended_tasks="<<checkpoint_suspended_tasks
                        <<" queue_dropped_total="<<frontier_dropped()
                        <<" rss_mb="
                        <<(checkpoint_rss_kb>0 ?
                            static_cast<double>(checkpoint_rss_kb)/1024.0:0.0)
                        <<" action="<<checkpoint_action
                        <<endl;
                    if(event_log.enabled) {
                        ostringstream j;
                        j<<"{\"t\":"<<fixed<<setprecision(6)<<elapsed_seconds()
                         <<",\"event\":\"internal_lns_checkpoint\""
                         <<",\"epoch\":"<<record.epoch
                         <<",\"direction\":\""<<graph_log_json_string(record.direction)<<"\""
                         <<",\"checkpoint\":"<<record.node_budget_checkpoints
                         <<",\"nodes_total\":"<<drain_nodes
                         <<",\"nodes_since_checkpoint\":"<<checkpoint_nodes_delta
                         <<",\"expanded_delta\":"<<checkpoint_expanded_delta
                         <<",\"add_children_delta\":"<<checkpoint_add_delta
                         <<",\"add_yield\":"<<checkpoint_yield
                         <<",\"complete_candidates_delta\":"
                         <<(drain_complete-checkpoint_complete)
                         <<",\"best_partial_parts\":"<<drain_partial.parts
                         <<",\"deep_progress\":"
                         <<(checkpoint_deep_progress?"true":"false")
                         <<",\"add_yield_progress\":"
                         <<(checkpoint_add_yield_progress?"true":"false")
                         <<",\"checkpoint_progress\":\""
                         <<checkpoint_progress_kind<<"\""
                         <<",\"extensions_used\":"<<record.node_budget_extensions
                         <<",\"queue_pending\":"<<checkpoint_queue_pending
                         <<",\"suspended_tasks\":"<<checkpoint_suspended_tasks
                         <<",\"rss_kb\":"<<checkpoint_rss_kb
                         <<",\"action\":\""<<checkpoint_action<<"\""
                         <<"}";
                        event_log.log(j.str(),true);
                    }

                    if(will_extend) {
                        ++record.node_budget_extensions;
                        internal_node_budget_extensions.fetch_add(
                            1,memory_order_relaxed);
                        if(checkpoint_add_yield_allowed &&
                           !checkpoint_deep_progress) {
                            ++record.node_budget_add_yield_extensions;
                            internal_node_budget_add_yield_extensions.fetch_add(
                                1,memory_order_relaxed);
                        }
                        next_node_budget=drain_nodes+
                            episode_node_budget_extension;
                        checkpoint_expanded=drain_expanded;
                        checkpoint_add_children=drain_add_children;
                        checkpoint_complete=drain_complete;
                        checkpoint_partial_parts=drain_partial.parts;
                        checkpoint_partial_hardness=drain_partial.hardness_mm3;
                        checkpoint_partial_top=drain_partial.top_mm;
                        checkpoint_best_lid=drain_best;
                        checkpoint_nodes=drain_nodes;
                        if(checkpoint_deep_progress) {
                            ++deep_progress_events;
                            last_deep_progress_expanded=drain_expanded;
                            last_deep_progress_nodes=drain_nodes;
                            last_deep_partial_parts=drain_partial.parts;
                            last_deep_partial_hardness=drain_partial.hardness_mm3;
                            last_deep_partial_top=drain_partial.top_mm;
                            last_deep_complete=drain_complete;
                            last_deep_progress_sec=elapsed_seconds();
                            record.direction_deep_progress_events=
                                deep_progress_events;
                            record.direction_last_deep_progress_expanded=
                                drain_expanded;
                            record.direction_last_deep_progress_nodes=
                                drain_nodes;
                            record.direction_last_deep_progress_sec=
                                last_deep_progress_sec;
                            record.direction_last_progress_expanded=
                                drain_expanded;
                            record.direction_last_progress_sec=
                                last_deep_progress_sec;
                        }
                        internal_direction_paused.store(false,memory_order_relaxed);
                        frontier_notify_all();
                        continue;
                    }
                    switch_reason=checkpoint_progress ?
                        "node_budget_extension_cap" :
                        checkpoint_add_yield_progress ?
                            "add_yield_extension_limit" :
                            "node_budget_checkpoint_no_deep_progress";
                    break;
                }

                if(episode_elapsed>=0.25 && quiet_now) {
                    switch_reason="frontier_quiet";
                    break;
                }
                if(internal_direction_absolute_cap_sec>0.0 &&
                   episode_elapsed>=internal_direction_absolute_cap_sec) {
                    switch_reason="absolute_cap";
                    break;
                }
                if(episode_elapsed<internal_direction_min_sec) continue;

                const uint64_t since_deep_progress_exp=
                    expanded_now-last_deep_progress_expanded;
                const uint64_t since_deep_progress_nodes=
                    nodes_now-last_deep_progress_nodes;
                const bool local_ready=
                    local_expanded>=internal_min_direction_expansions;
                const bool partial_seeded_no_deep=
                    seeded_nonempty && !isfinite(record.best_lid_before) &&
                    since_deep_progress_exp>=
                        internal_partial_no_deep_progress_expansions;
                if(local_ready && partial_seeded_no_deep) {
                    switch_reason="partial_seeded_no_deep_progress";
                    break;
                }
                const bool hard_no_deep_progress=
                    since_deep_progress_exp>=
                        episode_no_deep_progress_expansions ||
                    since_deep_progress_nodes>=
                        episode_no_deep_progress_nodes;
                const bool stagnation_done=
                    since_deep_progress_exp>=episode_stagnation_expansions &&
                    since_deep_progress_exp>=
                        internal_progress_grace_expansions;
                const bool window_ready=
                    record.recent_window_expanded>=
                        internal_progress_window_expansions;
                const bool low_yield=window_ready &&
                    record.recent_add_child_yield<
                        internal_add_child_yield_threshold;
                const bool no_recent_complete=window_ready &&
                    record.recent_window_complete_candidates==0;
                if(local_ready && hard_no_deep_progress) {
                    switch_reason=since_deep_progress_exp>=
                            episode_no_deep_progress_expansions ?
                        "no_deep_progress_expansions" :
                        "no_deep_progress_nodes";
                    break;
                }
                if(local_ready && stagnation_done && low_yield &&
                   no_recent_complete) {
                    bool promising_pending=false;
                    if(!quiet_now) {
                        const size_t seed_parts=record.seed_parts;
                        if(use_node_frontier) {
                            promising_pending=node_frontier->any_node_deeper_than(
                                seed_parts);
                        } else {
                            promising_pending=queue->any_if([&](const Task& task) {
                                if(task_is_obsolete(task)) return false;
                                return task.node &&
                                    task.node->part_count()>seed_parts;
                            });
                        }
                    }
                    if(quiet_now || !promising_pending) {
                        switch_reason="local_stagnation";
                        break;
                    }
                }
            }

            // Quiesce once more so the recorded end state and the suspended
            // frontier are stable.  Active tasks may still enqueue until they
            // finish, so suspension happens only after active() reaches zero.
            internal_direction_paused.store(true,memory_order_relaxed);
            frontier_notify_all();
            const bool drained=frontier_wait_active_zero_until(deadline);
            if(!drained && Clock::now()<deadline && !stop.load(memory_order_relaxed))
                switch_reason="active_drain_timeout";
            if(switch_reason.empty()) {
                if(stop.load(memory_order_relaxed)) switch_reason="global_stop";
                else if(Clock::now()>=deadline) switch_reason="global_deadline";
                else switch_reason="scheduler_loop_exit";
            }

            record.end_sec=elapsed_seconds();
            record.expanded_end=expanded.load(memory_order_relaxed);
            record.nodes_after=registered_nodes.load(memory_order_relaxed);
            record.queue_dropped_after=frontier_dropped();
            record.best_lid_after=best_lid_now();
            record.improved=isfinite(record.best_lid_after) &&
                (!isfinite(record.best_lid_before) ||
                 record.best_lid_after<record.best_lid_before-1e-6);
            record.quiet_exit=switch_reason=="frontier_quiet";
            record.direction_switch_reason=switch_reason;
            record.direction_added_nodes=
                record.nodes_after-record.nodes_before;
            const PartialSnapshot end_partial=partial_snapshot();
            record.direction_best_partial_parts=end_partial.parts;
            record.direction_best_partial_hardness_mm3=
                end_partial.hardness_mm3;
            record.direction_best_partial_top_mm=end_partial.top_mm;

            vector<Task> live_pending;
            vector<shared_ptr<Node>> live_nodes;
            size_t purged_pending=0;
            if(use_node_frontier) {
                vector<shared_ptr<Node>> pending_nodes;
                node_frontier->extract_all(pending_nodes);
                for(auto& node : pending_nodes) {
                    if(node_is_obsolete(node)) {
                        lock_guard lock(node->mu);
                        node->retry_ops.clear();
                        ++purged_pending;
                    } else {
                        live_nodes.push_back(move(node));
                    }
                }
            } else {
                vector<Task> pending;
                queue->extract_if([](const Task&) { return true; },pending);
                for(auto& task : pending) {
                    if(task_is_obsolete(task)) {
                        queue->discard_task(task,"direction_switch_obsolete");
                        ++purged_pending;
                    } else {
                        live_pending.push_back(move(task));
                    }
                }
            }
            record.queue_purged+=purged_pending;
            direction_purged_total+=purged_pending;
            internal_direction_purged_tasks.fetch_add(
                purged_pending,memory_order_relaxed);
            const bool wall_dead_direction=
                switch_reason=="wall_detected_add_dead_end";
            if(wall_dead_direction) {
                // The whole direction was classified as an add-dead-end.  Do
                // not suspend its remaining frontier and replay the same work
                // after a later rotate.  Leave each operation reschedulable
                // (state=3) but discard the queued task objects.
                if(use_node_frontier) {
                    for(auto& node : live_nodes) {
                        if(!node) continue;
                        lock_guard lock(node->mu);
                        node->retry_ops.clear();
                    }
                } else {
                    for(auto& pending_task : live_pending) {
                        if(!pending_task.node) continue;
                        lock_guard lock(pending_task.node->mu);
                        if(pending_task.kind==TaskKind::AddNext) {
                            auto found=pending_task.node->add_state.find(
                                pending_task.target_type);
                            if(found!=pending_task.node->add_state.end() &&
                               found->second==1)
                                found->second=3;
                            pending_task.node->producers.erase(
                                ProducerKey{TaskKind::AddNext,
                                    static_cast<uint64_t>(
                                        pending_task.target_type),0,0});
                        } else if(pending_task.kind==
                                  TaskKind::BlockerScan) {
                            pending_task.node->blocker_queued_by_type.erase(
                                pending_task.target_type);
                            pending_task.node->blocker_unfinished_by_type.insert(
                                pending_task.target_type);
                            pending_task.node->producers.erase(
                                ProducerKey{TaskKind::BlockerScan,
                                    static_cast<uint64_t>(
                                        pending_task.target_type),0,0});
                        } else if(pending_task.kind==
                                  TaskKind::MoveOne) {
                            uint64_t key=1469598103934665603ULL;
                            auto mix=[&](uint64_t value){
                                key=(key^value)*1099511628211ULL;
                                key^=key>>29;};
                            mix(static_cast<uint64_t>(
                                pending_task.move_index));
                            mix(static_cast<uint64_t>(
                                pending_task.target_type));
                            mix(pending_task.continuation_target==
                                    numeric_limits<size_t>::max()?0:
                                    pending_task.continuation_target+1);
                            pending_task.node->move_state[key]=3;
                            pending_task.node->producers.erase(
                                ProducerKey{TaskKind::MoveOne,key,0,0});
                        } else if(pending_task.kind==
                                  TaskKind::NeighborScan &&
                                  pending_task.producer) {
                            uint64_t key=
                                pending_task.producer->neighbor_remaining.hash;
                            auto mix=[&](uint64_t value){
                                key=(key^value)*1099511628211ULL;
                                key^=key>>29;};
                            mix(static_cast<uint64_t>(
                                pending_task.producer->
                                    neighbor_part_type));
                            mix(static_cast<uint64_t>(
                                pending_task.target_type));
                            pending_task.node->neighbor_state[key]=3;
                            pending_task.node->producers.erase(
                                ProducerKey{TaskKind::NeighborScan,
                                    key,0,0});
                        }
                    }
                }
                const size_t wall_purged=use_node_frontier?
                    live_nodes.size():live_pending.size();
                record.queue_purged+=wall_purged;
                direction_purged_total+=wall_purged;
                internal_direction_purged_tasks.fetch_add(
                    wall_purged,memory_order_relaxed);
                live_nodes.clear();
                live_pending.clear();
            }
            const size_t live_suspended_count=use_node_frontier ?
                live_nodes.size() : live_pending.size();
            record.queue_suspended=live_suspended_count;
            record.queue_dropped_after=frontier_dropped();
            internal_direction_suspended_tasks.fetch_add(
                live_suspended_count,memory_order_relaxed);

            direction_history.push_back(record);
            internal_direction_episodes.fetch_add(1,memory_order_relaxed);
            internal_direction_switches.fetch_add(1,memory_order_relaxed);
            most_recent_epoch=record.epoch;

            if(record.improved) failure_streak=0;

            if(record.resumed_from_suspension) {
                allow_resume_next=false;
            } else if(record.improved) {
                // Keep the same direction index for a fresh exploitation
                // episode from the improved incumbent.
                allow_resume_next=false;
            } else if(switch_reason=="wall_detected_add_dead_end") {
                allow_resume_next=false;
            } else {
                if(record.direction=="empty") {
                    failure_streak=0;
                    direction_index=0;
                } else {
                    ++failure_streak;
                    ++direction_index;
                }
                allow_resume_next=true;
            }

            if(!live_pending.empty() || !live_nodes.empty()) {
                SuspendedFrontier frontier;
                frontier.record=record;
                frontier.tasks=move(live_pending);
                frontier.nodes=move(live_nodes);
                frontier.suspended_sec=elapsed_seconds();
                frontier.resume_attempts=record.resume_attempts;
                suspended_frontiers.push_back(move(frontier));
            }

            const size_t direction_end_rss_kb=process_resident_kb();
            const size_t suspended_after_direction=suspended_task_count();
            const uint64_t direction_dropped_delta=
                record.queue_dropped_after-record.queue_dropped_before;
            const uint64_t direction_since_deep_progress_exp=
                record.expanded_end>record.direction_last_deep_progress_expanded ?
                    record.expanded_end-record.direction_last_deep_progress_expanded : 0;
            const uint64_t direction_since_deep_progress_nodes=
                record.nodes_after>record.direction_last_deep_progress_nodes ?
                    record.nodes_after-record.direction_last_deep_progress_nodes : 0;
            cout<<"internal_lns_direction_end"
                <<" t="<<fixed<<setprecision(3)<<record.end_sec
                <<" epoch="<<record.epoch
                <<" direction="<<record.direction
                <<" trigger="<<record.trigger
                <<" bootstrap="<<(record.bootstrap_mode?"yes":"no")
                <<" reason="<<record.direction_switch_reason
                <<" resumed="<<(record.resumed_from_suspension?"yes":"no")
                <<" improved="<<(record.improved?"yes":"no")
                <<" best_lid_before="<<fixed<<setprecision(3)
                <<(isfinite(record.best_lid_before)?record.best_lid_before:-1.0)
                <<" best_lid_after="<<fixed<<setprecision(3)
                <<(isfinite(record.best_lid_after)?record.best_lid_after:-1.0)
                <<" seconds="<<fixed<<setprecision(3)
                <<(record.end_sec-record.start_sec)
                <<" expanded_delta="<<(record.expanded_end-record.expanded_start)
                <<" nodes_added="<<record.direction_added_nodes
                <<" add_children="<<record.direction_add_children
                <<" complete_candidates="<<record.direction_complete_candidates
                <<" threshold_rejects="
                <<record.direction_complete_threshold_rejections
                <<" best_partial_parts="<<record.direction_best_partial_parts
                <<" best_partial_hardness_mm3="
                <<record.direction_best_partial_hardness_mm3
                <<" deep_progress_events="
                <<record.direction_deep_progress_events
                <<" churn_progress_events="
                <<record.direction_churn_progress_events
                <<" last_deep_progress_expanded="
                <<record.direction_last_deep_progress_expanded
                <<" since_deep_progress_exp="
                <<direction_since_deep_progress_exp
                <<" since_deep_progress_nodes="
                <<direction_since_deep_progress_nodes
                <<" last_deep_progress_sec="
                <<record.direction_last_deep_progress_sec
                <<" recent_window_expanded="<<record.recent_window_expanded
                <<" recent_add_yield="<<record.recent_add_child_yield
                <<" recent_complete="
                <<record.recent_window_complete_candidates
                <<" checkpoints="<<record.node_budget_checkpoints
                <<" extensions="<<record.node_budget_extensions
                <<" suspended="<<record.queue_suspended
                <<" resumed_tasks="<<record.queue_resumed
                <<" purged="<<record.queue_purged
                <<" dropped="<<direction_dropped_delta
                <<" suspended_after_direction="<<suspended_after_direction
                <<" queue_dropped_total="<<record.queue_dropped_after
                <<" rss_mb="
                <<(direction_end_rss_kb>0 ?
                    static_cast<double>(direction_end_rss_kb)/1024.0:0.0)
                <<endl;
            if(event_log.enabled) {
                ostringstream j;
                j<<"{\"t\":"<<fixed<<setprecision(6)<<record.end_sec
                 <<",\"event\":\"internal_lns_direction_end\""
                 <<",\"epoch\":"<<record.epoch
                 <<",\"direction\":\""<<graph_log_json_string(record.direction)<<"\""
                 <<",\"trigger\":\""<<graph_log_json_string(record.trigger)<<"\""
                 <<",\"reason\":\""<<graph_log_json_string(record.direction_switch_reason)<<"\""
                 <<",\"resumed\":"<<(record.resumed_from_suspension?"true":"false")
                 <<",\"improved\":"<<(record.improved?"true":"false")
                 <<",\"expanded_delta\":"
                 <<(record.expanded_end-record.expanded_start)
                 <<",\"nodes_added\":"<<record.direction_added_nodes
                 <<",\"add_children\":"<<record.direction_add_children
                 <<",\"complete_candidates\":"
                 <<record.direction_complete_candidates
                 <<",\"threshold_rejects\":"
                 <<record.direction_complete_threshold_rejections
                 <<",\"best_partial_parts\":"
                 <<record.direction_best_partial_parts
                 <<",\"deep_progress_events\":"
                 <<record.direction_deep_progress_events
                 <<",\"churn_progress_events\":"
                 <<record.direction_churn_progress_events
                 <<",\"since_deep_progress_exp\":"
                 <<direction_since_deep_progress_exp
                 <<",\"since_deep_progress_nodes\":"
                 <<direction_since_deep_progress_nodes
                 <<",\"recent_add_yield\":"
                 <<record.recent_add_child_yield
                 <<",\"checkpoints\":"<<record.node_budget_checkpoints
                 <<",\"extensions\":"<<record.node_budget_extensions
                 <<",\"suspended\":"<<record.queue_suspended
                 <<",\"resumed_tasks\":"<<record.queue_resumed
                 <<",\"purged\":"<<record.queue_purged
                 <<",\"dropped\":"<<direction_dropped_delta
                 <<",\"queue_dropped_total\":"<<record.queue_dropped_after
                 <<",\"rss_kb\":"<<direction_end_rss_kb
                 <<"}";
                event_log.log(j.str(),true);
            }
        }

        stop.store(true,memory_order_relaxed);
        frontier_notify_all();
        for(auto& thread : persistent_workers) thread.join();
        if(worker_error) rethrow_exception(worker_error);
        for(const auto& frontier : suspended_frontiers)
            suspended_tasks_at_exit+=frontier_size(frontier);
        const size_t end_rss_kb=process_resident_kb();
        cout<<"internal_lns_end"
            <<" elapsed_sec="<<fixed<<setprecision(3)<<elapsed_seconds()
            <<" expanded_total="<<expanded.load(memory_order_relaxed)
            <<" nodes_total="<<registered_nodes.load(memory_order_relaxed)
            <<" queue_peak="
            <<(use_node_frontier?node_frontier->peak():queue->peak())
            <<" queue_deferred_peak="
            <<(use_node_frontier?0:queue->deferred_peak())
            <<" queue_deferred_at_exit="
            <<(use_node_frontier?0:queue->deferred_size())
            <<" queue_promoted_deferred="
            <<(use_node_frontier?0:queue->promoted_deferred())
            <<" queue_deferred_dropped="
            <<(use_node_frontier?0:queue->deferred_dropped())
            <<" node_frontier_pending_at_exit="
            <<(use_node_frontier?node_frontier->size():0)
            <<" node_frontier_deferred_at_exit="
            <<(use_node_frontier?node_frontier->deferred_size():0)
            <<" node_frontier_deferred_peak="
            <<(use_node_frontier?node_frontier->deferred_peak():0)
            <<" node_frontier_width="<<internal_node_frontier_width
            <<" node_frontier_claims="
            <<node_frontier_claims.load(memory_order_relaxed)
            <<" node_frontier_ops_processed="
            <<node_frontier_ops_processed.load(memory_order_relaxed)
            <<" node_frontier_requeues="
            <<node_frontier_requeues.load(memory_order_relaxed)
            <<" queue_retry_nodes_peak="<<queue->retry_node_peak()
            <<" queue_retry_nodes_at_exit="<<queue->retry_node_size()
            <<" queue_retry_nodes_enqueued="<<queue->retry_node_enqueued()
            <<" retry_node_batches="
            <<retry_node_batches.load(memory_order_relaxed)
            <<" retry_node_ops_rescheduled="
            <<retry_node_ops_rescheduled.load(memory_order_relaxed)
            <<" drop_callback_calls="
            <<drop_callback_calls.load(memory_order_relaxed)
            <<" drop_retry_skipped_obsolete="
            <<drop_retry_skipped_obsolete.load(memory_order_relaxed)
            <<" retry_node_enqueue_attempts="
            <<retry_node_enqueue_attempts.load(memory_order_relaxed)
            <<" queue_callback_attempts="<<queue->callback_attempts()
            <<" queue_has_drop_callback="
            <<(queue->has_drop_callback()?"yes":"no")
            <<" queue_dropped_total="<<frontier_dropped()
            <<" suspended_tasks_at_exit="<<suspended_tasks_at_exit
            <<" suspended_frontiers_at_exit="<<suspended_frontiers.size()
            <<" status_samples="<<status_history.size()
            <<" complete_candidates_validated="
            <<complete_candidates_validated_count.load(memory_order_relaxed)
            <<" complete_rejected_at_threshold="
            <<complete_threshold_rejection_count.load(memory_order_relaxed)
            <<" incumbent_rediscoveries="
            <<incumbent_rediscovery_count.load(memory_order_relaxed)
            <<" worker_local_batches="
            <<worker_local_batches.load(memory_order_relaxed)
            <<" worker_local_tasks_processed="
            <<worker_local_tasks_processed.load(memory_order_relaxed)
            <<" worker_local_tasks_flushed="
            <<worker_local_tasks_flushed.load(memory_order_relaxed)
            <<" worker_local_tasks_flush_failed="
            <<worker_local_tasks_flush_failed.load(memory_order_relaxed)
            <<" worker_local_budget_exhausted="
            <<worker_local_budget_exhausted.load(memory_order_relaxed)
            <<" addnext_executed="
            <<addnext_task_executions.load(memory_order_relaxed)
            <<" blocker_executed="
            <<blocker_task_executions.load(memory_order_relaxed)
            <<" move_executed="
            <<move_task_executions.load(memory_order_relaxed)
            <<" neighbor_executed="
            <<neighbor_task_executions.load(memory_order_relaxed)
            <<" rss_mb="
            <<(end_rss_kb>0?static_cast<double>(end_rss_kb)/1024.0:0.0)
            <<endl;

        // Attach direction history and bounded periodic telemetry to the
        // diagnostics JSON.
        Json history_json(Json::Array{});
        for(const auto& row : direction_history) {
            Json removed(Json::Array{});
            for(const auto& id : row.removed_type_ids) removed.push_back(id);
            history_json.push_back(Json::Object{
                {"epoch",static_cast<int64_t>(row.epoch)},
                {"direction",row.direction},
                {"trigger",row.trigger},
                {"bootstrap_mode",row.bootstrap_mode},
                {"source_parts",static_cast<int64_t>(row.source_parts)},
                {"requested_remove",static_cast<int64_t>(row.requested_remove)},
                {"removed_parts",static_cast<int64_t>(row.removed_parts)},
                {"seed_parts",static_cast<int64_t>(row.seed_parts)},
                {"removed_type_ids",move(removed)},
                {"focused_types",static_cast<int64_t>(row.focused_types)},
                {"nodes_before",static_cast<int64_t>(row.nodes_before)},
                {"nodes_after",static_cast<int64_t>(row.nodes_after)},
                {"nodes_added",static_cast<int64_t>(row.direction_added_nodes)},
                {"expanded_delta",static_cast<int64_t>(
                    row.expanded_end-row.expanded_start)},
                {"add_children",static_cast<int64_t>(row.direction_add_children)},
                {"complete_candidates",static_cast<int64_t>(
                    row.direction_complete_candidates)},
                {"complete_candidates_rejected_at_threshold",static_cast<int64_t>(
                    row.direction_complete_threshold_rejections)},
                {"best_partial_parts",static_cast<int64_t>(
                    row.direction_best_partial_parts)},
                {"best_partial_hardness_mm3",row.direction_best_partial_hardness_mm3},
                {"last_progress_expanded",static_cast<int64_t>(
                    row.direction_last_progress_expanded)},
                {"last_progress_sec",row.direction_last_progress_sec},
                {"last_deep_progress_expanded",static_cast<int64_t>(
                    row.direction_last_deep_progress_expanded)},
                {"last_deep_progress_nodes",static_cast<int64_t>(
                    row.direction_last_deep_progress_nodes)},
                {"last_deep_progress_sec",row.direction_last_deep_progress_sec},
                {"since_deep_progress_exp",static_cast<int64_t>(
                    row.expanded_end>row.direction_last_deep_progress_expanded ?
                        row.expanded_end-row.direction_last_deep_progress_expanded : 0)},
                {"since_deep_progress_nodes",static_cast<int64_t>(
                    row.nodes_after>row.direction_last_deep_progress_nodes ?
                        row.nodes_after-row.direction_last_deep_progress_nodes : 0)},
                {"deep_progress_events",static_cast<int64_t>(
                    row.direction_deep_progress_events)},
                {"churn_progress_events",static_cast<int64_t>(
                    row.direction_churn_progress_events)},
                {"recent_window_expanded",static_cast<int64_t>(
                    row.recent_window_expanded)},
                {"recent_window_complete_candidates",static_cast<int64_t>(
                    row.recent_window_complete_candidates)},
                {"recent_add_child_yield",row.recent_add_child_yield},
                {"switch_reason",row.direction_switch_reason},
                {"queue_purged",static_cast<int64_t>(row.queue_purged)},
                {"queue_suspended",static_cast<int64_t>(row.queue_suspended)},
                {"queue_resumed",static_cast<int64_t>(row.queue_resumed)},
                {"queue_dropped_delta",static_cast<int64_t>(
                    row.queue_dropped_after-row.queue_dropped_before)},
                {"node_budget_hit",row.node_budget_hit},
                {"node_budget_checkpoints",static_cast<int64_t>(
                    row.node_budget_checkpoints)},
                {"node_budget_extensions",static_cast<int64_t>(
                    row.node_budget_extensions)},
                {"node_budget_add_yield_extensions",static_cast<int64_t>(
                    row.node_budget_add_yield_extensions)},
                {"resume_attempts",static_cast<int64_t>(row.resume_attempts)},
                {"resumed_from_suspension",row.resumed_from_suspension},
                {"start_sec",row.start_sec},
                {"end_sec",row.end_sec},
                {"best_lid_before_mm",isfinite(row.best_lid_before)?
                    Json(row.best_lid_before):Json(nullptr)},
                {"best_lid_after_mm",isfinite(row.best_lid_after)?
                    Json(row.best_lid_after):Json(nullptr)},
                {"inserted",row.inserted},
                {"improved",row.improved},
                {"quiet_exit",row.quiet_exit}});
        }
        Json status_json(Json::Array{});
        for(const auto& sample : status_history) {
            status_json.push_back(Json::Object{
                {"sec",sample.sec},
                {"episode_sec",sample.episode_sec},
                {"epoch",static_cast<int64_t>(sample.epoch)},
                {"direction",sample.direction},
                {"resumed_from_suspension",sample.resumed_from_suspension},
                {"expanded_total",static_cast<int64_t>(sample.expanded_total)},
                {"expanded_direction",static_cast<int64_t>(
                    sample.expanded_direction)},
                {"nodes_total",static_cast<int64_t>(sample.nodes_total)},
                {"nodes_direction",static_cast<int64_t>(
                    sample.nodes_direction)},
                {"queue_pending",static_cast<int64_t>(sample.queue_pending)},
                {"queue_deferred",static_cast<int64_t>(sample.queue_deferred)},
                {"queue_total",static_cast<int64_t>(sample.queue_total)},
                {"queue_active",static_cast<int64_t>(sample.queue_active)},
                {"suspended_tasks",static_cast<int64_t>(
                    sample.suspended_tasks)},
                {"suspended_frontiers",static_cast<int64_t>(
                    sample.suspended_frontiers)},
                {"best_lid_mm",isfinite(sample.best_lid_mm)?
                    Json(sample.best_lid_mm):Json(nullptr)},
                {"best_partial_parts",static_cast<int64_t>(
                    sample.best_partial_parts)},
                {"best_partial_hardness_mm3",
                    sample.best_partial_hardness_mm3},
                {"best_partial_top_mm",isfinite(sample.best_partial_top_mm)?
                    Json(sample.best_partial_top_mm):Json(nullptr)},
                {"since_progress_exp",static_cast<int64_t>(
                    sample.since_progress_exp)},
                {"since_progress_sec",sample.since_progress_sec},
                {"since_deep_progress_exp",static_cast<int64_t>(
                    sample.since_deep_progress_exp)},
                {"since_deep_progress_nodes",static_cast<int64_t>(
                    sample.since_deep_progress_nodes)},
                {"deep_progress_events",static_cast<int64_t>(
                    sample.deep_progress_events)},
                {"churn_progress_events",static_cast<int64_t>(
                    sample.churn_progress_events)},
                {"recent_window_expanded",static_cast<int64_t>(
                    sample.recent_window_expanded)},
                {"recent_add_child_yield",sample.recent_add_child_yield},
                {"recent_complete_candidates",static_cast<int64_t>(
                    sample.recent_complete_candidates)},
                {"complete_candidates_direction",static_cast<int64_t>(
                    sample.complete_candidates_direction)},
                {"complete_threshold_rejections_direction",static_cast<int64_t>(
                    sample.complete_threshold_rejections_direction)},
                {"node_budget_checkpoints",static_cast<int64_t>(
                    sample.node_budget_checkpoints)},
                {"node_budget_extensions",static_cast<int64_t>(
                    sample.node_budget_extensions)},
                {"next_node_budget",static_cast<int64_t>(
                    sample.next_node_budget)},
                {"expanded_per_sec",sample.expanded_per_sec},
                {"queue_dropped_total",static_cast<int64_t>(
                    sample.queue_dropped_total)},
                {"rss_kb",static_cast<int64_t>(sample.rss_kb)}});
        }
        result.internal_lns_diagnostics=Json(Json::Object{
            {"enabled",true},
            {"mode","persistent_single_graph_direction_scheduler"},
            {"scheduler_mode",internal_scheduler_mode},
            {"solver_quality",internal_solver_quality},
            {"scheduler_policy","local_progress_stagnation_not_fixed_window"},
            {"checkpoint_allow_add_yield_extension",
                internal_checkpoint_allow_add_yield_extension},
            {"checkpoint_add_yield_threshold",
                internal_checkpoint_add_yield_threshold},
            {"partial_add_yield_extension_limit",static_cast<int64_t>(
                internal_partial_add_yield_extension_limit)},
            {"worker_pool","single_persistent_pool"},
            {"visited_policy","shared_never_cleared_across_directions"},
            {"threshold_policy","incumbent_fixed_strict_monotone"},
            {"direction_window_sec",internal_legacy_direction_sec},
            {"absolute_cap_sec",internal_direction_absolute_cap_sec},
            {"min_direction_sec",internal_direction_min_sec},
            {"min_direction_expansions",static_cast<int64_t>(
                internal_min_direction_expansions)},
            {"stagnation_expansions",static_cast<int64_t>(
                internal_stagnation_expansions)},
            {"progress_grace_expansions",static_cast<int64_t>(
                internal_progress_grace_expansions)},
            {"progress_window_expansions",static_cast<int64_t>(
                internal_progress_window_expansions)},
            {"add_child_yield_threshold",internal_add_child_yield_threshold},
            {"elite_source_percent",static_cast<int64_t>(
                internal_elite_source_percent)},
            {"protected_priority_prefix",static_cast<int64_t>(
                internal_protected_priority_prefix)},
            {"destroy_base",static_cast<int64_t>(internal_destroy_base)},
            {"destroy_growth",internal_destroy_growth},
            {"destroy_max_parts",static_cast<int64_t>(
                internal_destroy_max_parts)},
            {"direction_max_nodes",static_cast<int64_t>(
                internal_direction_max_nodes)},
            {"node_budget_extension",static_cast<int64_t>(
                internal_node_budget_extension)},
            {"suspended_task_cap",static_cast<int64_t>(
                internal_suspended_task_cap)},
            {"max_resume_attempts",static_cast<int64_t>(
                internal_max_resume_attempts)},
            {"max_node_budget_extensions",static_cast<int64_t>(
                internal_max_node_budget_extensions)},
            {"no_deep_progress_expansions",static_cast<int64_t>(
                internal_no_deep_progress_expansions)},
            {"no_deep_progress_nodes",static_cast<int64_t>(
                internal_no_deep_progress_nodes)},
            {"wall_yield_window_expansions",static_cast<int64_t>(
                internal_wall_yield_window_expansions)},
            {"wall_min_direction_expansions",static_cast<int64_t>(
                internal_wall_min_direction_expansions)},
            {"wall_cooldown_sec",internal_wall_cooldown_sec},
            {"wall_detection_cooldown_blocks",static_cast<int64_t>(
                wall_detection_cooldown_blocks)},
            {"partial_no_deep_progress_expansions",static_cast<int64_t>(
                internal_partial_no_deep_progress_expansions)},
            {"wall_detections",static_cast<int64_t>(
                internal_wall_detections.load(memory_order_relaxed))},
            {"dead_add_no_candidates",static_cast<int64_t>(
                dead_add_no_candidates.load(memory_order_relaxed))},
            {"dead_add_height_blocked",static_cast<int64_t>(
                dead_add_height_blocked.load(memory_order_relaxed))},
            {"dead_add_fit_or_duplicate",static_cast<int64_t>(
                dead_add_fit_or_duplicate.load(memory_order_relaxed))},
            {"add_dead_next_target_schedules",static_cast<int64_t>(
                add_dead_next_target_schedules.load(memory_order_relaxed))},
            {"add_type_order_holds",static_cast<int64_t>(
                add_type_order_holds.load(memory_order_relaxed))},
            {"add_frontier_closed_nodes",static_cast<int64_t>(
                add_frontier_closed_nodes.load(memory_order_relaxed))},
            {"add_tasks_skipped_closed",static_cast<int64_t>(
                add_tasks_skipped_closed.load(memory_order_relaxed))},
            {"blocker_scan_schedules",static_cast<int64_t>(
                blocker_scan_schedules.load(memory_order_relaxed))},
            {"blocker_children_created",static_cast<int64_t>(
                blocker_children_created.load(memory_order_relaxed))},
            {"blocker_scans_no_children",static_cast<int64_t>(
                blocker_scans_no_children.load(memory_order_relaxed))},
            {"blocker_max_targets_per_node",static_cast<int64_t>(
                graph_blocker_max_targets_per_node)},
            {"bootstrap_enabled",internal_bootstrap_enabled},
            {"bootstrap_direction_max_nodes",static_cast<int64_t>(
                internal_bootstrap_direction_max_nodes)},
            {"bootstrap_node_budget_extension",static_cast<int64_t>(
                internal_bootstrap_node_budget_extension)},
            {"bootstrap_max_node_budget_extensions",static_cast<int64_t>(
                internal_bootstrap_max_node_budget_extensions)},
            {"bootstrap_stagnation_expansions",static_cast<int64_t>(
                internal_bootstrap_stagnation_expansions)},
            {"bootstrap_no_deep_progress_expansions",static_cast<int64_t>(
                internal_bootstrap_no_deep_progress_expansions)},
            {"bootstrap_no_deep_progress_nodes",static_cast<int64_t>(
                internal_bootstrap_no_deep_progress_nodes)},
            {"worker_local_task_budget",static_cast<int64_t>(
                graph_worker_local_task_budget)},
            {"worker_retry_node_task_budget",static_cast<int64_t>(
                graph_retry_node_task_budget)},
            {"queue_retry_nodes_enabled",graph_queue_retry_nodes_enabled},
            {"worker_local_batches",static_cast<int64_t>(
                worker_local_batches.load())},
            {"worker_local_tasks_processed",static_cast<int64_t>(
                worker_local_tasks_processed.load())},
            {"worker_local_tasks_flushed",static_cast<int64_t>(
                worker_local_tasks_flushed.load())},
            {"worker_local_tasks_flush_failed",static_cast<int64_t>(
                worker_local_tasks_flush_failed.load())},
            {"worker_local_budget_exhausted",static_cast<int64_t>(
                worker_local_budget_exhausted.load())},
            {"addnext_task_executions",static_cast<int64_t>(
                addnext_task_executions.load())},
            {"blocker_task_executions",static_cast<int64_t>(
                blocker_task_executions.load())},
            {"move_task_executions",static_cast<int64_t>(
                move_task_executions.load())},
            {"neighbor_task_executions",static_cast<int64_t>(
                neighbor_task_executions.load())},
            {"depth_priority_enabled",internal_depth_priority_enabled},
            {"depth_window",static_cast<int64_t>(internal_depth_window)},
            {"depth_pressure_high",static_cast<int64_t>(
                internal_depth_pressure_high)},
            {"depth_pressure_low",static_cast<int64_t>(
                internal_depth_pressure_low)},
            {"deferred_task_cap",static_cast<int64_t>(
                internal_deferred_task_cap)},
            {"queue_active_peak",static_cast<int64_t>(
                use_node_frontier?node_frontier->peak():queue->peak())},
            {"queue_deferred_peak",static_cast<int64_t>(
                use_node_frontier?0:queue->deferred_peak())},
            {"queue_deferred_at_exit",static_cast<int64_t>(
                use_node_frontier?0:queue->deferred_size())},
            {"queue_promoted_deferred",static_cast<int64_t>(
                use_node_frontier?0:queue->promoted_deferred())},
            {"queue_deferred_dropped",static_cast<int64_t>(
                use_node_frontier?0:queue->deferred_dropped())},
            {"node_frontier_enabled",use_node_frontier},
            {"node_frontier_claims",static_cast<int64_t>(
                node_frontier_claims.load())},
            {"node_frontier_ops_processed",static_cast<int64_t>(
                node_frontier_ops_processed.load())},
            {"node_frontier_requeues",static_cast<int64_t>(
                node_frontier_requeues.load())},
            {"node_frontier_pending_at_exit",static_cast<int64_t>(
                use_node_frontier?node_frontier->size():0)},
            {"node_frontier_deferred_at_exit",static_cast<int64_t>(
                use_node_frontier?node_frontier->deferred_size():0)},
            {"node_frontier_peak",static_cast<int64_t>(
                use_node_frontier?node_frontier->peak():0)},
            {"node_frontier_deferred_peak",static_cast<int64_t>(
                use_node_frontier?node_frontier->deferred_peak():0)},
            {"node_frontier_width",static_cast<int64_t>(
                internal_node_frontier_width)},
            {"queue_retry_nodes_peak",static_cast<int64_t>(
                queue->retry_node_peak())},
            {"queue_retry_nodes_at_exit",static_cast<int64_t>(
                queue->retry_node_size())},
            {"queue_retry_nodes_enqueued",static_cast<int64_t>(
                queue->retry_node_enqueued())},
            {"retry_node_batches",static_cast<int64_t>(
                retry_node_batches.load())},
            {"retry_node_ops_rescheduled",static_cast<int64_t>(
                retry_node_ops_rescheduled.load())},
            {"drop_callback_calls",static_cast<int64_t>(
                drop_callback_calls.load())},
            {"drop_retry_skipped_obsolete",static_cast<int64_t>(
                drop_retry_skipped_obsolete.load())},
            {"retry_node_enqueue_attempts",static_cast<int64_t>(
                retry_node_enqueue_attempts.load())},
            {"status_every_sec",internal_status_every_sec},
            {"status_sample_count",static_cast<int64_t>(
                status_history.size())},
            {"node_budget_hits",static_cast<int64_t>(
                internal_node_budget_hits.load())},
            {"node_budget_checkpoints",static_cast<int64_t>(
                internal_node_budget_hits.load())},
            {"node_budget_extensions",static_cast<int64_t>(
                internal_node_budget_extensions.load())},
            {"node_budget_add_yield_extensions",static_cast<int64_t>(
                internal_node_budget_add_yield_extensions.load())},
            {"episodes",static_cast<int64_t>(
                internal_direction_episodes.load())},
            {"switches",static_cast<int64_t>(
                internal_direction_switches.load())},
            {"perturbations",static_cast<int64_t>(
                internal_perturbation_count.load())},
            {"seed_nodes_registered",static_cast<int64_t>(
                internal_seed_nodes.load())},
            {"duplicate_seeds",static_cast<int64_t>(
                internal_duplicate_seeds.load())},
            {"suspended_tasks_total",static_cast<int64_t>(
                internal_direction_suspended_tasks.load())},
            {"resumed_tasks_total",static_cast<int64_t>(
                internal_direction_resumed_tasks.load())},
            {"purged_tasks_total",static_cast<int64_t>(
                internal_direction_purged_tasks.load())},
            {"purged_tasks_on_switch",static_cast<int64_t>(
                direction_purged_total)},
            {"suspended_tasks_at_exit",static_cast<int64_t>(
                suspended_tasks_at_exit)},
            {"suspended_frontiers_at_exit",static_cast<int64_t>(
                suspended_frontiers.size())},
            {"complete_candidates_validated",static_cast<int64_t>(
                complete_candidates_validated_count.load())},
            {"directions",move(history_json)},
            {"status_samples",move(status_json)}});

}

} // namespace layout_graph_detail
} // namespace face_tiling
