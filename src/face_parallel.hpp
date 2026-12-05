// Included inside namespace face_tiling.
class GlobalVisited {
    struct Hash {
        size_t operator()(const Key& key) const { return static_cast<size_t>(key.hash); }
    };
    struct Shard {
        mutex lock;
        unordered_set<Key,Hash> values;
    };
    static constexpr size_t shard_count=64;
    array<Shard,shard_count> shards;

public:
    bool insert(Key key) {
        auto& shard=shards[static_cast<size_t>(key.hash>>32)%shard_count];
        lock_guard lock(shard.lock);
        return shard.values.insert(move(key)).second;
    }

    // Readers hold the search at a safe point with no workers writing.
    size_t size() const {
        size_t count=0;
        for (const auto& shard : shards) count+=shard.values.size();
        return count;
    }
    template<class Visit>
    void visit(Visit action) const {
        for (const auto& shard : shards)
            for (const auto& key : shard.values) action(key);
    }
};

struct SearchState {
    Layout layout;
    once_flag cavity_checked;
    bool cavity_possible=true;

    explicit SearchState(Layout placed) : layout(move(placed)) {}
};

struct SearchTask {
    shared_ptr<SearchState> state;
    PlacementCursor cursor;
};

struct DeferredParts {
    vector<bool> types;
    size_t quantity=0;

    bool contains(size_t type) const { return quantity && types[type]; }

    size_t count(const Layout& layout) const {
        if (!quantity) return 0;
        return static_cast<size_t>(count_if(layout.begin(),layout.end(),[&](const Tile& tile) {
            return types[tile.type];
        }));
    }
};

class PendingTasks {
    using Priority=tuple<unsigned,size_t,size_t>;
    map<Priority,deque<SearchTask>> bins;
    const Model& model;
    const DeferredParts& deferred;
    bool deepest_first;
    size_t count=0;

public:
    PendingTasks(const Model& model,const DeferredParts& deferred,bool deepest_first)
        : model(model), deferred(deferred), deepest_first(deepest_first) {}

    size_t size() const { return count; }
    bool empty() const { return count==0; }

    void push(SearchTask task) {
        Priority priority{};
        if (deepest_first) {
            const auto paper_count=deferred.count(task.state->layout);
            const auto rigid=task.state->layout.size()-paper_count;
            const bool only_deferred_left=rigid==model.quantity-deferred.quantity;
            const bool deferred_job=task.cursor.single_type &&
                deferred.contains(model.lazy_type_order[task.cursor.after[0]]);
            const unsigned tier=only_deferred_left ? 2 : deferred_job ? 0 : 1;
            priority={tier,rigid,
                      only_deferred_left ? paper_count : deferred.quantity-paper_count};
        }
        bins[priority].push_back(move(task));
        ++count;
    }

    SearchTask take() {
        auto highest=prev(bins.end());
        auto& bin=highest->second;
        SearchTask task=move(deepest_first ? bin.front() : bin.back());
        if (deepest_first) bin.pop_front();
        else bin.pop_back();
        if (bin.empty()) bins.erase(highest);
        --count;
        return task;
    }

    template<class Visit>
    void visit(Visit action) const {
        for (const auto& [priority,bin] : bins)
            for (const auto& task : bin) action(task);
    }
};

struct DfsWorker {
    vector<SearchTask> local;
    Layout deepest;
    optional<Layout> solution;
    uint64_t expanded=0, duplicates=0, equations=0, registered=0, batches=0, backtracks=0;
    uint64_t same_depth_switches=0, yielded_batches=0;
    vector<uint64_t> part_batches;
    CavityStats cavity;
    WorkerProfile profile;
};

struct DfsResult {
    vector<DfsWorker> workers;
    size_t peak_active=0;
    size_t max_non_deferred=0;
};

static PhaseTotals collect_profiles(const DfsResult& result) {
    PhaseTotals totals;
    for (const auto& worker : result.workers) totals.merge(worker.profile.totals);
    return totals;
}

static double layout_height(const Layout& placed) {
    double height=0;
    for (const auto& tile : placed) height=max(height,tile.top());
    return height;
}

static void put_distinct_placements_first(vector<Tile>& sorted, const Model& model) {
    // The worker pops from the back. Give different insertion types and
    // locations the head of the queue, then leave the remaining work intact.
    set<tuple<size_t,int,int,int,int>> seen;
    vector<size_t> heads;
    vector<bool> is_head(sorted.size());
    for (size_t i=sorted.size(); i>0; --i) {
        const Tile& tile=sorted[i-1];
        const Vec2 center=(tile.lo+tile.hi)*.5;
        auto bucket=tuple{tile.type,int(3*center.x/model.width),int(3*center.y/model.depth),
                          int(4*tile.z/model.input.zmax),int(tile.hi.x-tile.lo.x>=tile.hi.y-tile.lo.y)};
        if (seen.insert(bucket).second) {
            heads.push_back(i-1);
            is_head[i-1]=true;
        }
    }
    vector<Tile> ordered;
    ordered.reserve(sorted.size());
    for (size_t i=0; i<sorted.size(); ++i)
        if (!is_head[i]) ordered.push_back(move(sorted[i]));
    for (auto i=heads.rbegin(); i!=heads.rend(); ++i) ordered.push_back(move(sorted[*i]));
    sorted=move(ordered);
}

template<class Score,class SaveProgress>
static DfsResult search_first(const Model& model,GlobalVisited& visited,vector<Layout>& pending,
                              vector<PlacementCursor>& cursors,size_t prior_depth,
                              int threads,chrono::steady_clock::time_point deadline,Score score,double incumbent,
                              chrono::steady_clock::duration checkpoint_interval,const DeferredParts& deferred_parts,
                              bool debug_profile,SaveProgress save_progress) {
    using Clock=chrono::steady_clock;
    DfsResult result;
    result.workers.resize(threads);
    const bool rotate_parts=model.batch_by_part;
    PendingTasks queue(model,deferred_parts,rotate_parts);
    atomic<size_t> max_non_deferred{0};
    if (!cursors.empty() && cursors.size()!=pending.size())
        throw runtime_error("CHECKPOINT: pending cursors do not match layouts");
    for (size_t i=0;i<pending.size();++i) {
        if (deferred_parts.quantity)
            max_non_deferred.store(max(max_non_deferred.load(),pending[i].size()-deferred_parts.count(pending[i])));
        queue.push({make_shared<SearchState>(move(pending[i])),
                    cursors.empty() ? PlacementCursor{} : move(cursors[i])});
    }
    pending.clear();
    cursors.clear();
    mutex frontier_lock;
    condition_variable ready;
    atomic<bool> stop{false};
    atomic<bool> checkpoint_requested{false};
    atomic<size_t> waiting{0};
    atomic<uint64_t> expanded{0}, registered{0}, duplicates{0};
    atomic<size_t> deepest{prior_depth};
    atomic<double> best_height{incumbent};
    atomic<uint64_t> batches{0}, backtracks{0}, same_depth_switches{0}, yielded_batches{0};
    atomic<size_t> next_part_offset{0};
    auto depths=make_unique<atomic<int>[]>(threads);
    for (int i=0;i<threads;++i) depths[i].store(-1,memory_order_relaxed);
    size_t active=0, parked=0, finished=0;
    exception_ptr failure;
    auto park_for_checkpoint=[&](unique_lock<mutex>& lock,WorkerProfile* profile) {
        ProfileScope pause(profile,ProfilePhase::checkpoint_pause);
        ++parked;
        ready.notify_all();
        ready.wait(lock,[&] { return !checkpoint_requested.load(memory_order_relaxed); });
        --parked;
    };
    auto record_solution=[&](DfsWorker& worker,Layout& layout) {
        if (!model.improve_after_solution) {
            if (!stop.exchange(true)) {
                worker.solution=move(layout);
                ready.notify_all();
            }
            return;
        }
        const double candidate=layout_height(layout);
        double old=best_height.load(memory_order_relaxed);
        while (candidate<old-geometric_epsilon) {
            if (best_height.compare_exchange_weak(old,candidate,memory_order_relaxed)) {
                worker.solution=move(layout);
                return;
            }
        }
    };

    auto lend_work=[&](vector<SearchTask>& local) {
        if (local.size()<2 || !waiting.load(memory_order_relaxed)) return;
        {
            lock_guard lock(frontier_lock);
            size_t idle=waiting.load(memory_order_relaxed);
            if (queue.size()>=idle) return;
            size_t count=min(local.size()-1,idle-queue.size());
            auto last=prev(local.end());
            auto first=last-static_cast<ptrdiff_t>(count);
            for (auto i=first;i!=last;++i) queue.push(move(*i));
            local.erase(first,last);
        }
        ready.notify_all();
    };

    auto work=[&](size_t slot) {
        auto& worker=result.workers[slot];
        auto* profile=debug_profile ? &worker.profile : nullptr;
        bool owns_work=false;
        shared_ptr<SearchState> last_parent;
        CavityMemo cavity_memo;
        try {
            ProfileScope lifetime(profile,ProfilePhase::worker);
            if (rotate_parts) worker.part_batches.resize(model.shapes.size());
            while (!stop.load(memory_order_relaxed) && chrono::steady_clock::now()<deadline) {
                {
                    ProfileScope wait(profile,ProfilePhase::queue_wait);
                    unique_lock lock(frontier_lock);
                    ++waiting;
                    ready.wait_until(lock,deadline,[&] {
                        return stop.load(memory_order_relaxed) || checkpoint_requested.load(memory_order_relaxed)
                            || !queue.empty() || active==0;
                    });
                    --waiting;
                    if (checkpoint_requested.load(memory_order_relaxed)) {
                        park_for_checkpoint(lock,profile);
                        continue;
                    }
                    if (stop.load(memory_order_relaxed) || chrono::steady_clock::now()>=deadline ||
                        queue.empty()) break;
                    worker.local.push_back(queue.take());
                    owns_work=true;
                    result.peak_active=max(result.peak_active,++active);
                }
                size_t local_batches=0;
                while (!worker.local.empty()) {
                    if (checkpoint_requested.load(memory_order_relaxed)) {
                        unique_lock lock(frontier_lock);
                        if (checkpoint_requested.load(memory_order_relaxed)) park_for_checkpoint(lock,profile);
                    }
                    if (stop.load(memory_order_relaxed) || Clock::now()>=deadline) break;
                    SearchTask task=move(worker.local.back());
                    worker.local.pop_back();
                    const Layout& parent=task.state->layout;
                    depths[slot].store(static_cast<int>(parent.size()),memory_order_relaxed);
                    if (last_parent && parent.size()<last_parent->layout.size()) {
                        ++worker.backtracks;
                        backtracks.fetch_add(1,memory_order_relaxed);
                    } else if (last_parent && parent.size()==last_parent->layout.size() &&
                               task.state!=last_parent &&
                               !equal(parent.begin(),parent.end(),last_parent->layout.begin(),[](const Tile& a,const Tile& b) {
                                   return a.geometry==b.geometry && a.type==b.type && a.z==b.z && a.height==b.height;
                               })) {
                        ++worker.same_depth_switches;
                        same_depth_switches.fetch_add(1,memory_order_relaxed);
                    }
                    last_parent=task.state;
                    if (parent.size()==model.quantity) {
                        Layout completed=parent;
                        record_solution(worker,completed);
                        if (model.improve_after_solution) continue;
                        break;
                    }
                    if (model.largest_remaining_cavity_prune) {
                        call_once(task.state->cavity_checked,[&] {
                            task.state->cavity_possible=model.cavity_allows_layout(parent,deadline,&stop,&checkpoint_requested,profile);
                        });
                        if (!task.state->cavity_possible) continue;
                        if (stop.load(memory_order_relaxed) || Clock::now()>=deadline) {
                            worker.local.push_back(move(task));
                            break;
                        }
                        if (checkpoint_requested.load(memory_order_relaxed)) {
                            worker.local.push_back(move(task));
                            continue;
                        }
                    }
                    if (model.improve_after_solution &&
                        layout_height(parent)>=best_height.load(memory_order_relaxed)-geometric_epsilon) continue;
                    const bool new_node=!model.uses_cursor() || (!task.cursor.started && !task.cursor.single_type);
                    const auto parent_non_deferred=deferred_parts.quantity
                        ? parent.size()-deferred_parts.count(parent) : 0;
                    const bool final_deferred=parent_non_deferred==model.quantity-deferred_parts.quantity;
                    vector<SearchTask> deferred;
                    if (rotate_parts && !task.cursor.single_type) {
                        // Old checkpoints have one cursor over a priority-ordered list.
                        // Keep its progress and split the remaining types into separate jobs.
                        const bool has_position=task.cursor.positioned || task.cursor.at_type_start;
                        const size_t first_slot=has_position ? task.cursor.after[0] : 0;
                        vector<int> remaining;
                        for (const auto& part : model.input.parts) remaining.push_back(part.quantity);
                        for (const auto& tile : parent) --remaining[tile.type];
                        for (size_t type=0;type<remaining.size();++type) {
                            const size_t type_slot=model.part_priority[type];
                            if (!remaining[type] || type_slot<first_slot) continue;
                            auto& cursor=deferred.emplace_back(SearchTask{task.state,{}}).cursor;
                            if (has_position && type_slot==first_slot) cursor=move(task.cursor);
                            cursor.after[0]=type_slot;
                            cursor.single_type=true;
                        }
                        if (deferred.empty()) continue;
                        auto pivot=stable_partition(deferred.begin(),deferred.end(),[&](const SearchTask& item) {
                            return !deferred_parts.contains(model.lazy_type_order[item.cursor.after[0]]);
                        });
                        if (pivot==deferred.begin() && !final_deferred) {
                            worker.expanded+=new_node;
                            if (threads>1) expanded.fetch_add(new_node,memory_order_relaxed);
                            {
                                lock_guard lock(frontier_lock);
                                for (auto& item : deferred) queue.push(move(item));
                            }
                            ready.notify_all();
                            continue;
                        }
                        if (pivot==deferred.begin()) pivot=deferred.end();
                        const size_t offset=next_part_offset.fetch_add(1,memory_order_relaxed)%
                            static_cast<size_t>(pivot-deferred.begin());
                        rotate(deferred.begin(),deferred.begin()+offset,pivot);
                        task.cursor=move(deferred.front().cursor);
                        deferred.erase(deferred.begin());
                    }
                    worker.expanded+=new_node;
                    ++worker.batches;
                    ++local_batches;
                    const bool deferred_job=rotate_parts &&
                        deferred_parts.contains(model.lazy_type_order[task.cursor.after[0]]);
                    if (rotate_parts) ++worker.part_batches[model.lazy_type_order[task.cursor.after[0]]];
                    bool interrupted=false;
                    // Contact-event generation rebuilds a path/catalog workspace
                    // at each resume. Let it run to a natural candidate batch
                    // boundary instead of slicing every two seconds.
                    const auto slice_end=rotate_parts && !model.use_contact_events
                        ? Clock::now()+chrono::seconds(2) : Clock::time_point::max();
                    auto children=model.placements(parent,worker.equations,deadline,&interrupted,&stop,
                                                  false,model.uses_cursor() ? &task.cursor : nullptr,slice_end,
                                                  &cavity_memo,profile);
                    if (interrupted || (model.uses_cursor() && !task.cursor.finished)) {
                        if (rotate_parts) {
                            if (Clock::now()>=slice_end) {
                                ++worker.yielded_batches;
                                yielded_batches.fetch_add(1,memory_order_relaxed);
                            }
                            // Only the cursor survives in the shared queue.
                            // Large per-call geometry caches need not wait there.
                            task.cursor.workspace.reset();
                            deferred.push_back(move(task));
                        } else worker.local.push_back(move(task));
                    }
                    uint64_t new_states=0, repeated=0;
                    {
                        ProfileScope registration(profile,ProfilePhase::register_children);
                        stable_sort(children.begin(),children.end(),[&](const Tile& a,const Tile& b) {
                            return score(a)<score(b);
                        });
                        if (model.fitted_contact_bands) put_distinct_placements_first(children,model);
                        for (auto& tile : children) {
                            if (model.improve_after_solution &&
                                tile.top()>=best_height.load(memory_order_relaxed)-geometric_epsilon) continue;
                            Layout child=parent;
                            child.push_back(move(tile));
                            if (visited.insert(model.key(child))) {
                                ++new_states;
                                if (child.size()>worker.deepest.size()) worker.deepest=child;
                                if ((model.uses_cursor() || model.improve_after_solution) && child.size()==model.quantity) {
                                    record_solution(worker,child);
                                } else {
                                    worker.local.push_back({make_shared<SearchState>(move(child)),{}});
                                }
                            } else ++repeated;
                        }
                    }
                    worker.registered+=new_states;
                    worker.duplicates+=repeated;
                    if (deferred_parts.quantity && new_states && !deferred_job) {
                        const auto depth=parent_non_deferred+1;
                        size_t old=max_non_deferred.load(memory_order_relaxed);
                        while (old<depth &&
                               !max_non_deferred.compare_exchange_weak(old,depth,memory_order_relaxed)) {}
                    }
                    if (rotate_parts) {
                        // Follow one child locally for a limited run and offer
                        // remaining jobs to the shared frontier immediately.
                        const size_t keep=!worker.local.empty() && local_batches<8 &&
                            (!deferred_job || final_deferred) ? 1 : 0;
                        const auto split=worker.local.end()-static_cast<ptrdiff_t>(keep);
                        deferred.insert(deferred.end(),make_move_iterator(worker.local.begin()),
                                        make_move_iterator(split));
                        worker.local.erase(worker.local.begin(),split);
                        if (!deferred.empty()) {
                            {
                                lock_guard lock(frontier_lock);
                                for (auto& item : deferred) queue.push(move(item));
                            }
                            ready.notify_all();
                        }
                    }
                    if (threads>1) {
                        expanded.fetch_add(new_node,memory_order_relaxed);
                        batches.fetch_add(1,memory_order_relaxed);
                        registered.fetch_add(new_states,memory_order_relaxed);
                        duplicates.fetch_add(repeated,memory_order_relaxed);
                        size_t old_depth=deepest.load(memory_order_relaxed);
                        while (old_depth<worker.deepest.size() &&
                               !deepest.compare_exchange_weak(old_depth,worker.deepest.size(),memory_order_relaxed)) {}
                        if (!rotate_parts) lend_work(worker.local);
                    }
                }
                {
                    lock_guard lock(frontier_lock);
                    --active;
                    owns_work=false;
                    depths[slot].store(-1,memory_order_relaxed);
                }
                ready.notify_all();
            }
        } catch (...) {
            {
                lock_guard lock(frontier_lock);
                if (owns_work) --active;
                if (!failure) failure=current_exception();
                stop.store(true,memory_order_relaxed);
            }
        }
        worker.cavity=cavity_memo.stats;
        {
            lock_guard lock(frontier_lock);
            ++finished;
        }
        ready.notify_all();
    };

    if (threads==1 && checkpoint_interval==Clock::duration::zero()) {
        work(0);
    } else {
        vector<jthread> pool;
        pool.reserve(threads);
        try {
            for (size_t slot=0;slot<result.workers.size();++slot)
                pool.emplace_back([&work,slot] { work(slot); });
        } catch (...) {
            stop.store(true,memory_order_relaxed);
            ready.notify_all();
            throw;
        }
        const auto started=Clock::now();
        auto report=started+chrono::seconds(15);
        auto last_report=started;
        uint64_t last_expanded=0, last_registered=0, last_duplicates=0;
        uint64_t last_batches=0, last_backtracks=0, last_same_depth_switches=0, last_yielded_batches=0;
        uint64_t last_cavity_checks=0, last_cavity_prunes=0, last_exact_checks=0;
        uint64_t last_exact_prunes=0, last_exact_unresolved=0, last_exact_timeouts=0, last_exact_ns=0;
        size_t last_max_placed=prior_depth;
        auto checkpoint_at=checkpoint_interval==Clock::duration::zero()
            ? Clock::time_point::max() : started+checkpoint_interval;
        while (true) {
            unique_lock lock(frontier_lock);
            if (ready.wait_until(lock,min({deadline,report,checkpoint_at}),[&] {
                return stop.load(memory_order_relaxed) || finished==result.workers.size();
            }) || Clock::now()>=deadline) break;
            if (Clock::now()>=checkpoint_at) {
                checkpoint_requested.store(true,memory_order_relaxed);
                ready.notify_all();
                ready.wait(lock,[&] { return parked+finished==result.workers.size(); });
                // No candidate batch is in flight. The frontier and global
                // visited table now describe the same point in the search.
                if (!stop.load(memory_order_relaxed) && finished!=result.workers.size()) {
                    try {
                        save_progress(queue,result);
                    } catch (const exception& error) {
                        cerr<<"checkpoint_autosave_failed: "<<error.what()<<endl;
                    }
                }
                checkpoint_requested.store(false,memory_order_relaxed);
                checkpoint_at=Clock::now()+checkpoint_interval;
                ready.notify_all();
            }
            const auto now=Clock::now();
            if (now<report) continue;
            const double interval_sec=max(1e-9,chrono::duration<double>(now-last_report).count());
            const uint64_t cur_expanded=expanded.load(memory_order_relaxed);
            const uint64_t cur_registered=registered.load(memory_order_relaxed);
            const uint64_t cur_duplicates=duplicates.load(memory_order_relaxed);
            const uint64_t cur_batches=batches.load(memory_order_relaxed);
            const uint64_t cur_backtracks=backtracks.load(memory_order_relaxed);
            const uint64_t cur_same_depth_switches=same_depth_switches.load(memory_order_relaxed);
            const uint64_t cur_yielded_batches=yielded_batches.load(memory_order_relaxed);
            const size_t cur_max_placed=deepest.load(memory_order_relaxed);
            const uint64_t cur_cavity_checks=model.cavity_probe_checks.load(memory_order_relaxed);
            const uint64_t cur_cavity_prunes=model.cavity_probe_prunes.load(memory_order_relaxed);
            const uint64_t cur_exact_checks=model.cavity_exact_checks.load(memory_order_relaxed);
            const uint64_t cur_exact_prunes=model.cavity_exact_prunes.load(memory_order_relaxed);
            const uint64_t cur_exact_unresolved=model.cavity_exact_unresolved.load(memory_order_relaxed);
            const uint64_t cur_exact_timeouts=model.cavity_exact_timeouts.load(memory_order_relaxed);
            const uint64_t cur_exact_ns=model.cavity_exact_ns.load(memory_order_relaxed);
            const uint64_t d_expanded=cur_expanded-last_expanded;
            const uint64_t d_registered=cur_registered-last_registered;
            const uint64_t d_duplicates=cur_duplicates-last_duplicates;
            const uint64_t d_batches=cur_batches-last_batches;
            const uint64_t d_backtracks=cur_backtracks-last_backtracks;
            const uint64_t d_same_depth_switches=cur_same_depth_switches-last_same_depth_switches;
            const uint64_t d_yielded_batches=cur_yielded_batches-last_yielded_batches;
            const int d_max_placed=static_cast<int>(cur_max_placed)-static_cast<int>(last_max_placed);
            const uint64_t d_cavity_checks=cur_cavity_checks-last_cavity_checks;
            const uint64_t d_cavity_prunes=cur_cavity_prunes-last_cavity_prunes;
            const uint64_t d_exact_checks=cur_exact_checks-last_exact_checks;
            const uint64_t d_exact_prunes=cur_exact_prunes-last_exact_prunes;
            const uint64_t d_exact_unresolved=cur_exact_unresolved-last_exact_unresolved;
            const uint64_t d_exact_timeouts=cur_exact_timeouts-last_exact_timeouts;
            const uint64_t d_exact_ns=cur_exact_ns-last_exact_ns;
            const double d_exact_worker_sec=double(d_exact_ns)*1e-9;
            const double exact_worker_share_pct=100.0*d_exact_worker_sec/(interval_sec*threads);
            last_report=now;
            last_expanded=cur_expanded; last_registered=cur_registered; last_duplicates=cur_duplicates;
            last_batches=cur_batches; last_backtracks=cur_backtracks;
            last_same_depth_switches=cur_same_depth_switches; last_yielded_batches=cur_yielded_batches;
            last_cavity_checks=cur_cavity_checks; last_cavity_prunes=cur_cavity_prunes;
            last_exact_checks=cur_exact_checks; last_exact_prunes=cur_exact_prunes;
            last_exact_unresolved=cur_exact_unresolved; last_exact_timeouts=cur_exact_timeouts;
            last_exact_ns=cur_exact_ns;
            last_max_placed=cur_max_placed;
            report=now+chrono::seconds(15);
            if (threads==1) continue;
            const size_t live_workers=active, available=queue.size();
            lock.unlock();
            cout<<"progress seconds="<<chrono::duration<double>(now-started).count()
                <<" workers="<<live_workers<<"/"<<threads<<" max_placed="<<cur_max_placed
                <<" expanded="<<cur_expanded<<" registered="<<cur_registered
                <<" duplicates="<<cur_duplicates<<(rotate_parts ? " queued_jobs=" : " queued=")<<available
                <<" interval_sec="<<interval_sec
                <<" d_max_placed="<<d_max_placed
                <<" d_expanded="<<d_expanded<<" d_registered="<<d_registered
                <<" d_duplicates="<<d_duplicates
                <<" expanded_per_sec="<<(double(d_expanded)/interval_sec)
                <<" registered_per_sec="<<(double(d_registered)/interval_sec)
                <<" duplicates_per_sec="<<(double(d_duplicates)/interval_sec)
                <<" cavity_checks="<<cur_cavity_checks<<" d_cavity_checks="<<d_cavity_checks
                <<" cavity_checks_per_sec="<<(double(d_cavity_checks)/interval_sec)
                <<" cavity_prunes="<<cur_cavity_prunes<<" d_cavity_prunes="<<d_cavity_prunes
                <<" cavity_prunes_per_sec="<<(double(d_cavity_prunes)/interval_sec)
                <<" exact_checks="<<cur_exact_checks<<" d_exact_checks="<<d_exact_checks
                <<" exact_checks_per_sec="<<(double(d_exact_checks)/interval_sec)
                <<" exact_prunes="<<cur_exact_prunes<<" d_exact_prunes="<<d_exact_prunes
                <<" exact_unresolved="<<cur_exact_unresolved
                <<" exact_in_flight_est="<<(cur_exact_checks>=cur_exact_prunes+cur_exact_unresolved?cur_exact_checks-cur_exact_prunes-cur_exact_unresolved:0)
                <<" exact_timeouts="<<cur_exact_timeouts
                <<" exact_worker_sec="<<(double(cur_exact_ns)*1e-9)
                <<" d_exact_worker_sec="<<d_exact_worker_sec
                <<" exact_worker_share_pct="<<exact_worker_share_pct;
            if (deferred_parts.quantity) cout<<" max_non_deferred="<<max_non_deferred.load();
            const double best=best_height.load(memory_order_relaxed);
            if (isfinite(best)) cout<<" best_height_mm="<<best;
            if (model.uses_cursor()) {
                cout<<" batches="<<cur_batches<<" d_batches="<<d_batches
                    <<" backtracks="<<cur_backtracks<<" d_backtracks="<<d_backtracks
                    <<" same_depth_switches="<<cur_same_depth_switches
                    <<" d_same_depth_switches="<<d_same_depth_switches
                    <<" yielded_batches="<<cur_yielded_batches
                    <<" d_yielded_batches="<<d_yielded_batches<<" worker_depths=";
                for (int i=0;i<threads;++i) {
                    if (i) cout<<',';
                    cout<<depths[i].load(memory_order_relaxed);
                }
            }
            cout<<"\n"<<flush;
        }
        pool.clear();
    }
    if (failure) rethrow_exception(failure);
    auto defer=[&](const SearchTask& task) {
        pending.push_back(task.state.use_count()==1 ? move(task.state->layout) : task.state->layout);
        if (model.uses_cursor()) cursors.push_back(task.cursor);
    };
    queue.visit(defer);
    for (auto& worker : result.workers) {
        for (const auto& task : worker.local) defer(task);
        worker.local.clear();
    }
    result.max_non_deferred=max_non_deferred.load();
    return result;
}
