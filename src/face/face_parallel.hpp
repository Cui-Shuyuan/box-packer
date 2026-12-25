#pragma once

// Included inside namespace face_tiling.
class GlobalVisited {
    struct Hash {
        size_t operator()(const Key& key) const {
            return static_cast<size_t>(key.hash);
        }
    };
    struct Shard {
        mutex lock;
        unordered_set<Key, Hash> values;
    };
    static constexpr size_t shard_count = 64;
    array<Shard, shard_count> shards;

public:
    bool insert(Key key) {
        auto& shard = shards[static_cast<size_t>(key.hash >> 32) % shard_count];
        lock_guard lock(shard.lock);
        return shard.values.insert(move(key)).second;
    }

    // Readers hold the search at a safe point with no workers writing.
    size_t size() const {
        size_t count = 0;
        for (const auto& shard : shards)
            count += shard.values.size();
        return count;
    }
    template <class Visit> void visit(Visit action) const {
        for (const auto& shard : shards)
            for (const auto& key : shard.values)
                action(key);
    }
};

struct SearchState {
    Layout layout;
    once_flag cavity_checked;
    bool cavity_possible = true;

    explicit SearchState(Layout placed) : layout(move(placed)) {}
};

struct SearchTask {
    shared_ptr<SearchState> state;
    PlacementCursor cursor;
};

struct DeferredParts {
    vector<bool> types;
    size_t quantity = 0;

    bool contains(size_t type) const {
        return quantity && types[type];
    }

    size_t count(const Layout& layout) const {
        if (!quantity)
            return 0;
        return static_cast<size_t>(
            count_if(layout.begin(), layout.end(), [&](const Tile& tile) { return types[tile.type]; }));
    }
};

struct CandidateReuseSample {
    shared_ptr<const Tile> candidate;
};

struct CandidateReuseKey {
    size_t depth = 0;
    size_t child_type = 0;
    size_t form_index = 0;
    int64_t z_um = 0;
    uint32_t support_owner = numeric_limits<uint32_t>::max();
    uint64_t support_hash = 0;
    bool operator==(const CandidateReuseKey& other) const {
        return depth == other.depth && child_type == other.child_type && form_index == other.form_index &&
               z_um == other.z_um && support_owner == other.support_owner &&
               support_hash == other.support_hash;
    }
};

struct CandidateReuseKeyHash {
    size_t operator()(const CandidateReuseKey& key) const {
        uint64_t h = 1469598103934665603ULL;
        auto mix = [&](uint64_t v) {
            h = (h ^ v) * 1099511628211ULL;
        };
        mix(static_cast<uint64_t>(key.depth));
        mix(static_cast<uint64_t>(key.child_type));
        mix(static_cast<uint64_t>(key.form_index));
        mix(static_cast<uint64_t>(key.z_um));
        mix(static_cast<uint64_t>(key.support_owner));
        mix(key.support_hash);
        h ^= h >> 33;
        h *= 0xff51afd7ed558ccdULL;
        h ^= h >> 33;
        return static_cast<size_t>(h);
    }
};

struct CandidateReuseCache {
    static constexpr size_t max_samples = 200000;
    static constexpr size_t max_per_bin = 256;
    unordered_map<CandidateReuseKey, vector<CandidateReuseSample>, CandidateReuseKeyHash> bins;
    size_t stored = 0;

    static uint64_t dependency_version(const CandidateDependencies& dependencies, uint16_t owner,
                                       bool& found) {
        for (const auto& version : dependencies.dep_versions) {
            if (version.owner == owner) {
                found = true;
                return version.pose_hash;
            }
        }
        found = false;
        return 0;
    }

    void add(const Model& model, const Layout& parent, size_t child_type, const vector<Tile>& candidates) {
        if (parent.empty() || candidates.empty() || child_type >= model.shapes.size())
            return;
        model.candidate_reuse_add_calls.fetch_add(1, memory_order_relaxed);
        const size_t form_count = model.shapes[child_type].size();
        for (const auto& candidate : candidates) {
            if (candidate.type != child_type || !candidate.has_profile_pose ||
                candidate.profile_form_index >= form_count)
                continue;
            if (!candidate.dependencies) {
                model.candidate_reuse_add_no_deps.fetch_add(1, memory_order_relaxed);
                continue;
            }
            auto tile = make_shared<const Tile>(candidate);
            const int64_t z_um = static_cast<int64_t>(mm2um(candidate.z));
            auto add_bucket = [&](uint32_t support_owner, uint64_t support_hash) {
                CandidateReuseKey key{parent.size(), child_type,    candidate.profile_form_index,
                                      z_um,          support_owner, support_hash};
                auto& bin = bins[key];
                if (bin.size() < max_per_bin && stored < max_samples)
                    bin.push_back(CandidateReuseSample{tile});
            };
            if (candidate.dependencies->support_owners.empty()) {
                add_bucket(numeric_limits<uint32_t>::max(), 0);
            } else {
                for (uint16_t owner : candidate.dependencies->support_owners) {
                    bool found = false;
                    const uint64_t hash = dependency_version(*candidate.dependencies, owner, found);
                    if (found)
                        add_bucket(owner, hash);
                }
            }
            ++stored;
            model.candidate_reuse_add_stored.fetch_add(1, memory_order_relaxed);
        }
        if (stored >= max_samples) {
            bins.clear();
            stored = 0;
        }
    }

    vector<Tile> take_valid(const Model& model, const Layout& parent, size_t child_type) {
        if (parent.empty() || child_type >= model.shapes.size())
            return {};
        vector<uint64_t> current_versions(parent.size());
        for (size_t i = 0; i < parent.size(); ++i)
            current_versions[i] = tile_pose_version(parent[i]);
        vector<double> levels{0.0};
        levels.reserve(parent.size() + 1);
        for (const auto& tile : parent)
            levels.push_back(tile.top());
        sort(levels.begin(), levels.end());
        levels.erase(unique(levels.begin(), levels.end(),
                            [](double a, double b) { return abs(a - b) <= geometric_epsilon; }),
                     levels.end());
        vector<Tile> result;
        unordered_set<uint64_t> emitted;
        const size_t form_count = model.shapes[child_type].size();
        for (size_t fi = 0; fi < form_count; ++fi) {
            for (double z : levels) {
                vector<pair<uint32_t, uint64_t>> supports;
                if (z <= geometric_epsilon)
                    supports.emplace_back(numeric_limits<uint32_t>::max(), 0);
                for (size_t i = 0; i < parent.size(); ++i)
                    if (abs(parent[i].top() - z) <= geometric_epsilon)
                        supports.emplace_back(static_cast<uint32_t>(i), current_versions[i]);
                sort(supports.begin(), supports.end());
                supports.erase(unique(supports.begin(), supports.end()), supports.end());
                for (const auto& [support_owner, support_hash] : supports) {
                    CandidateReuseKey key{parent.size(), child_type,  fi, static_cast<int64_t>(mm2um(z)),
                                          support_owner, support_hash};
                    model.candidate_reuse_bucket_lookups.fetch_add(1, memory_order_relaxed);
                    auto found = bins.find(key);
                    if (found == bins.end())
                        continue;
                    model.candidate_reuse_bucket_hits.fetch_add(1, memory_order_relaxed);
                    for (const auto& sample : found->second) {
                        const Tile& cached = *sample.candidate;
                        if (!cached.dependencies)
                            continue;
                        bool dependencies_unchanged = true;
                        for (const auto& dep : cached.dependencies->dep_versions) {
                            if (dep.owner >= parent.size() || current_versions[dep.owner] != dep.pose_hash) {
                                dependencies_unchanged = false;
                                break;
                            }
                        }
                        if (!dependencies_unchanged) {
                            model.candidate_reuse_dependency_rejects.fetch_add(1, memory_order_relaxed);
                            continue;
                        }
                        if (cached.exact_key && !emitted.insert(cached.exact_key->hash).second)
                            continue;
                        model.candidate_reuse_tested.fetch_add(1, memory_order_relaxed);
                        Tile candidate = cached;
                        if (!model.fits(candidate, parent, true)) {
                            model.candidate_reuse_fit_rejects.fetch_add(1, memory_order_relaxed);
                            continue;
                        }
                        model.candidate_reuse_kept.fetch_add(1, memory_order_relaxed);
                        result.push_back(move(candidate));
                        if (result.size() >= 16)
                            return result;
                    }
                }
            }
        }
        return result;
    }
};

class PendingTasks {
    using Priority = tuple<unsigned, size_t, size_t, size_t>;
    map<Priority, deque<SearchTask>> bins;
    const Model& model;
    const DeferredParts& deferred;
    bool deepest_first;
    size_t count = 0;

public:
    PendingTasks(const Model& model, const DeferredParts& deferred, bool deepest_first)
        : model(model), deferred(deferred), deepest_first(deepest_first) {}

    size_t size() const {
        return count;
    }
    bool empty() const {
        return count == 0;
    }

    void push(SearchTask task) {
        Priority priority{};
        if (deepest_first) {
            const auto paper_count = deferred.count(task.state->layout);
            const auto rigid = task.state->layout.size() - paper_count;
            const bool only_deferred_left = rigid == model.quantity - deferred.quantity;
            const bool deferred_job =
                task.cursor.single_type && deferred.contains(model.lazy_type_order[task.cursor.after[0]]);
            const unsigned tier = only_deferred_left ? 2 : deferred_job ? 0 : 1;
            const size_t type_priority =
                model.use_contact_groups
                    ? model.lazy_type_order.size() - (task.cursor.single_type ? task.cursor.after[0] : 0)
                    : 0;
            priority = {tier, rigid, only_deferred_left ? paper_count : deferred.quantity - paper_count,
                        type_priority};
        }
        bins[priority].push_back(move(task));
        ++count;
    }

    SearchTask take() {
        auto highest = prev(bins.end());
        auto& bin = highest->second;
        SearchTask task = move(deepest_first ? bin.front() : bin.back());
        if (deepest_first)
            bin.pop_front();
        else
            bin.pop_back();
        if (bin.empty())
            bins.erase(highest);
        --count;
        return task;
    }

    template <class Visit> void visit(Visit action) const {
        for (const auto& [priority, bin] : bins)
            for (const auto& task : bin)
                action(task);
    }
};

struct DfsWorker {
    vector<SearchTask> local;
    Layout deepest;
    optional<Layout> solution;
    optional<chrono::steady_clock::time_point> first_solution_at;
    uint64_t expanded = 0, duplicates = 0, equations = 0, registered = 0, batches = 0, backtracks = 0;
    uint64_t same_depth_switches = 0, yielded_batches = 0;
    vector<uint64_t> part_batches;
    CavityStats cavity;
    WorkerProfile profile;
};

struct DfsResult {
    vector<DfsWorker> workers;
    size_t peak_active = 0;
    size_t max_non_deferred = 0;
};

static PhaseTotals collect_profiles(const DfsResult& result) {
    PhaseTotals totals;
    for (const auto& worker : result.workers)
        totals.merge(worker.profile.totals);
    return totals;
}

static double layout_height(const Layout& placed) {
    double height = 0;
    for (const auto& tile : placed)
        height = max(height, tile.top());
    return height;
}

static void put_distinct_placements_first(vector<Tile>& sorted, const Model& model) {
    // The worker pops from the back. Give different insertion types and
    // locations the head of the queue, then leave the remaining work intact.
    set<tuple<size_t, int, int, int, int>> seen;
    vector<size_t> heads;
    vector<bool> is_head(sorted.size());
    for (size_t i = sorted.size(); i > 0; --i) {
        const Tile& tile = sorted[i - 1];
        const Vec2 center = (tile.lo + tile.hi) * .5;
        auto bucket =
            tuple{tile.type, int(3 * center.x / model.width), int(3 * center.y / model.depth),
                  int(4 * tile.z / model.input.zmax), int(tile.hi.x - tile.lo.x >= tile.hi.y - tile.lo.y)};
        if (seen.insert(bucket).second) {
            heads.push_back(i - 1);
            is_head[i - 1] = true;
        }
    }
    vector<Tile> ordered;
    ordered.reserve(sorted.size());
    for (size_t i = 0; i < sorted.size(); ++i)
        if (!is_head[i])
            ordered.push_back(move(sorted[i]));
    for (auto i = heads.rbegin(); i != heads.rend(); ++i)
        ordered.push_back(move(sorted[*i]));
    sorted = move(ordered);
}

template <class Score, class SaveProgress>
static DfsResult search_first(const Model& model, GlobalVisited& visited, vector<Layout>& pending,
                              vector<PlacementCursor>& cursors, size_t prior_depth, int threads,
                              chrono::steady_clock::time_point deadline, Score score, double incumbent,
                              chrono::steady_clock::duration checkpoint_interval,
                              const DeferredParts& deferred_parts, bool debug_profile,
                              SaveProgress save_progress) {
    using Clock = chrono::steady_clock;
    DfsResult result;
    result.workers.resize(threads);
    const bool rotate_parts = model.batch_by_part;
    PendingTasks queue(model, deferred_parts, rotate_parts);
    atomic<size_t> max_non_deferred{0};
    if (!cursors.empty() && cursors.size() != pending.size())
        throw runtime_error("CHECKPOINT: pending cursors do not match layouts");
    for (size_t i = 0; i < pending.size(); ++i) {
        if (deferred_parts.quantity)
            max_non_deferred.store(
                max(max_non_deferred.load(), pending[i].size() - deferred_parts.count(pending[i])));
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
    auto depths = make_unique<atomic<int>[]>(threads);
    for (int i = 0; i < threads; ++i)
        depths[i].store(-1, memory_order_relaxed);
    size_t active = 0, parked = 0, finished = 0;
    exception_ptr failure;
    auto park_for_checkpoint = [&](unique_lock<mutex>& lock, WorkerProfile* profile) {
        ProfileScope pause(profile, ProfilePhase::checkpoint_pause);
        ++parked;
        ready.notify_all();
        ready.wait(lock, [&] { return !checkpoint_requested.load(memory_order_relaxed); });
        --parked;
    };
    auto record_solution = [&](DfsWorker& worker, Layout& layout) {
        if (!worker.first_solution_at)
            worker.first_solution_at = Clock::now();
        if (!model.improve_after_solution) {
            if (!stop.exchange(true)) {
                worker.solution = move(layout);
                ready.notify_all();
            }
            return;
        }
        const double candidate = layout_height(layout);
        double old = best_height.load(memory_order_relaxed);
        while (candidate < old - geometric_epsilon) {
            if (best_height.compare_exchange_weak(old, candidate, memory_order_relaxed)) {
                worker.solution = move(layout);
                if (candidate <= model.input.boxH + geometric_epsilon) {
                    stop.store(true, memory_order_relaxed);
                    ready.notify_all();
                }
                return;
            }
        }
    };

    auto lend_work = [&](vector<SearchTask>& local) {
        if (local.size() < 2 || !waiting.load(memory_order_relaxed))
            return;
        {
            lock_guard lock(frontier_lock);
            size_t idle = waiting.load(memory_order_relaxed);
            if (queue.size() >= idle)
                return;
            size_t count = min(local.size() - 1, idle - queue.size());
            auto last = prev(local.end());
            auto first = last - static_cast<ptrdiff_t>(count);
            for (auto i = first; i != last; ++i)
                queue.push(move(*i));
            local.erase(first, last);
        }
        ready.notify_all();
    };

    CandidateReuseCache candidate_reuse_cache;
    mutex candidate_reuse_mutex;
    auto work = [&](size_t slot) {
        auto& worker = result.workers[slot];
        auto* profile = debug_profile ? &worker.profile : nullptr;
        bool owns_work = false;
        shared_ptr<SearchState> last_parent;
        CavityMemo cavity_memo;
        try {
            ProfileScope lifetime(profile, ProfilePhase::worker);
            if (rotate_parts)
                worker.part_batches.resize(model.shapes.size());
            while (!stop.load(memory_order_relaxed) && chrono::steady_clock::now() < deadline) {
                {
                    ProfileScope wait(profile, ProfilePhase::queue_wait);
                    unique_lock lock(frontier_lock);
                    ++waiting;
                    ready.wait_until(lock, deadline, [&] {
                        return stop.load(memory_order_relaxed) ||
                               checkpoint_requested.load(memory_order_relaxed) || !queue.empty() ||
                               active == 0;
                    });
                    --waiting;
                    if (checkpoint_requested.load(memory_order_relaxed)) {
                        park_for_checkpoint(lock, profile);
                        continue;
                    }
                    if (stop.load(memory_order_relaxed) || chrono::steady_clock::now() >= deadline ||
                        queue.empty())
                        break;
                    worker.local.push_back(queue.take());
                    owns_work = true;
                    result.peak_active = max(result.peak_active, ++active);
                }
                size_t local_batches = 0;
                while (!worker.local.empty()) {
                    if (checkpoint_requested.load(memory_order_relaxed)) {
                        unique_lock lock(frontier_lock);
                        if (checkpoint_requested.load(memory_order_relaxed))
                            park_for_checkpoint(lock, profile);
                    }
                    if (stop.load(memory_order_relaxed) || Clock::now() >= deadline)
                        break;
                    SearchTask task = move(worker.local.back());
                    worker.local.pop_back();
                    const Layout& parent = task.state->layout;
                    depths[slot].store(static_cast<int>(parent.size()), memory_order_relaxed);
                    if (last_parent && parent.size() < last_parent->layout.size()) {
                        ++worker.backtracks;
                        backtracks.fetch_add(1, memory_order_relaxed);
                    } else if (last_parent && parent.size() == last_parent->layout.size() &&
                               task.state != last_parent &&
                               !equal(parent.begin(), parent.end(), last_parent->layout.begin(),
                                      [](const Tile& a, const Tile& b) {
                                          return tile_identity_equal(a, b) && a.type == b.type &&
                                                 a.z == b.z && a.height == b.height;
                                      })) {
                        ++worker.same_depth_switches;
                        same_depth_switches.fetch_add(1, memory_order_relaxed);
                    }
                    last_parent = task.state;
                    if (parent.size() == model.quantity) {
                        Layout completed = parent;
                        record_solution(worker, completed);
                        if (model.improve_after_solution)
                            continue;
                        break;
                    }
                    if (model.largest_remaining_cavity_prune) {
                        call_once(task.state->cavity_checked, [&] {
                            task.state->cavity_possible = model.cavity_allows_layout(
                                parent, deadline, &stop, &checkpoint_requested, profile);
                        });
                        if (!task.state->cavity_possible)
                            continue;
                        if (stop.load(memory_order_relaxed) || Clock::now() >= deadline) {
                            worker.local.push_back(move(task));
                            break;
                        }
                        if (checkpoint_requested.load(memory_order_relaxed)) {
                            worker.local.push_back(move(task));
                            continue;
                        }
                    }
                    if (model.improve_after_solution &&
                        layout_height(parent) >= best_height.load(memory_order_relaxed) - geometric_epsilon)
                        continue;
                    const bool new_node =
                        !model.uses_cursor() || (!task.cursor.started && !task.cursor.single_type);
                    const auto parent_non_deferred =
                        deferred_parts.quantity ? parent.size() - deferred_parts.count(parent) : 0;
                    const bool final_deferred =
                        parent_non_deferred == model.quantity - deferred_parts.quantity;
                    vector<SearchTask> deferred;
                    if (rotate_parts && !task.cursor.single_type) {
                        // Old checkpoints have one cursor over a priority-ordered list.
                        // Keep its progress and split the remaining types into separate jobs.
                        const bool has_position = task.cursor.positioned || task.cursor.at_type_start;
                        const size_t first_slot = has_position ? task.cursor.after[0] : 0;
                        vector<int> remaining;
                        for (const auto& part : model.input.parts)
                            remaining.push_back(part.quantity);
                        for (const auto& tile : parent)
                            --remaining[tile.type];
                        for (size_t i = 0; i < remaining.size(); ++i) {
                            const size_t type = model.use_contact_groups ? model.lazy_type_order[i] : i;
                            const size_t type_slot = model.part_priority[type];
                            if (!remaining[type] || type_slot < first_slot)
                                continue;
                            auto& cursor = deferred.emplace_back(SearchTask{task.state, {}}).cursor;
                            if (has_position && type_slot == first_slot)
                                cursor = move(task.cursor);
                            cursor.after[0] = type_slot;
                            cursor.single_type = true;
                            // A contact-group branch advances only after placing the
                            // next ranked part. The queue retains other poses, not
                            // alternate part orders for this same parent.
                            if (model.use_contact_groups)
                                break;
                        }
                        if (deferred.empty())
                            continue;
                        auto pivot =
                            stable_partition(deferred.begin(), deferred.end(), [&](const SearchTask& item) {
                                return !deferred_parts.contains(model.lazy_type_order[item.cursor.after[0]]);
                            });
                        if (pivot == deferred.begin() && !final_deferred) {
                            worker.expanded += new_node;
                            if (threads > 1)
                                expanded.fetch_add(new_node, memory_order_relaxed);
                            {
                                lock_guard lock(frontier_lock);
                                for (auto& item : deferred)
                                    queue.push(move(item));
                            }
                            ready.notify_all();
                            continue;
                        }
                        if (!model.use_contact_groups) {
                            if (pivot == deferred.begin())
                                pivot = deferred.end();
                            const size_t offset = next_part_offset.fetch_add(1, memory_order_relaxed) %
                                                  static_cast<size_t>(pivot - deferred.begin());
                            rotate(deferred.begin(), deferred.begin() + offset, pivot);
                        }
                        task.cursor = move(deferred.front().cursor);
                        deferred.erase(deferred.begin());
                    }
                    worker.expanded += new_node;
                    ++worker.batches;
                    ++local_batches;
                    const bool deferred_job =
                        rotate_parts && deferred_parts.contains(model.lazy_type_order[task.cursor.after[0]]);
                    if (rotate_parts)
                        ++worker.part_batches[model.lazy_type_order[task.cursor.after[0]]];
                    bool interrupted = false;
                    vector<Tile> children;
                    bool reused_candidates = false;
                    size_t reuse_child_type = model.input.parts.size();
                    if (model.candidate_reuse_probe && task.cursor.single_type &&
                        task.cursor.after[0] < model.lazy_type_order.size())
                        reuse_child_type = model.lazy_type_order[task.cursor.after[0]];
                    if (model.candidate_reuse_probe && task.cursor.single_type && !task.cursor.started &&
                        parent.size() >= 2 && reuse_child_type < model.input.parts.size()) {
                        model.candidate_reuse_queries.fetch_add(1, memory_order_relaxed);
                        const auto reuse_started = Clock::now();
                        {
                            lock_guard reuse_lock(candidate_reuse_mutex);
                            children = candidate_reuse_cache.take_valid(model, parent, reuse_child_type);
                        }
                        model.candidate_reuse_ns.fetch_add(
                            static_cast<uint64_t>(
                                chrono::duration_cast<chrono::nanoseconds>(Clock::now() - reuse_started)
                                    .count()),
                            memory_order_relaxed);
                        if (!children.empty()) {
                            task.cursor.finished = true;
                            reused_candidates = true;
                            model.candidate_reuse_skips.fetch_add(1, memory_order_relaxed);
                        }
                    }
                    if (!reused_candidates) {
                        children = model.placements(parent, worker.equations, deadline, &interrupted, &stop,
                                                    false, model.uses_cursor() ? &task.cursor : nullptr,
                                                    &cavity_memo, profile);
                        if (model.candidate_reuse_probe && parent.size() >= 1 &&
                            reuse_child_type < model.input.parts.size() && !children.empty()) {
                            {
                                lock_guard reuse_lock(candidate_reuse_mutex);
                                candidate_reuse_cache.add(model, parent, reuse_child_type, children);
                            }
                            model.candidate_reuse_cached.fetch_add(static_cast<uint64_t>(children.size()),
                                                                   memory_order_relaxed);
                        }
                    }
                    if (interrupted || (model.uses_cursor() && !task.cursor.finished)) {
                        if (rotate_parts) {
                            ++worker.yielded_batches;
                            yielded_batches.fetch_add(1, memory_order_relaxed);
                            // Only the cursor survives in the shared queue.
                            // Large per-call geometry caches need not wait there.
                            task.cursor.workspace.reset();
                            deferred.push_back(move(task));
                        } else
                            worker.local.push_back(move(task));
                    }
                    uint64_t new_states = 0, repeated = 0;
                    {
                        ProfileScope registration(profile, ProfilePhase::register_children);
                        stable_sort(children.begin(), children.end(),
                                    [&](const Tile& a, const Tile& b) { return score(a) < score(b); });
                        if (model.fitted_contact_bands)
                            put_distinct_placements_first(children, model);
                        for (auto& tile : children) {
                            if (model.improve_after_solution &&
                                tile.top() >= best_height.load(memory_order_relaxed) - geometric_epsilon)
                                continue;
                            Layout child = parent;
                            child.push_back(move(tile));
                            if (visited.insert(model.key(child))) {
                                // Keep the deepest valid partial even when a
                                // lookahead proof rejects the branch. This makes
                                // the reported depth distinguish "generated but
                                // proved dead" from "never generated".
                                if (child.size() > worker.deepest.size())
                                    worker.deepest = child;
                                if (model.box_aabb_lookahead_prune &&
                                    !model.box_aabb_lookahead_allows_layout(child))
                                    continue;
                                ++new_states;
                                if ((model.uses_cursor() || model.improve_after_solution) &&
                                    child.size() == model.quantity) {
                                    record_solution(worker, child);
                                } else {
                                    worker.local.push_back({make_shared<SearchState>(move(child)), {}});
                                }
                            } else
                                ++repeated;
                        }
                    }
                    worker.registered += new_states;
                    worker.duplicates += repeated;
                    if (deferred_parts.quantity && new_states && !deferred_job) {
                        const auto depth = parent_non_deferred + 1;
                        size_t old = max_non_deferred.load(memory_order_relaxed);
                        while (old < depth &&
                               !max_non_deferred.compare_exchange_weak(old, depth, memory_order_relaxed)) {
                        }
                    }
                    if (rotate_parts) {
                        // Follow one child locally for a limited run and offer
                        // remaining jobs to the shared frontier immediately.
                        const size_t keep =
                            !worker.local.empty() && local_batches < 8 && (!deferred_job || final_deferred)
                                ? 1
                                : 0;
                        const auto split = worker.local.end() - static_cast<ptrdiff_t>(keep);
                        deferred.insert(deferred.end(), make_move_iterator(worker.local.begin()),
                                        make_move_iterator(split));
                        worker.local.erase(worker.local.begin(), split);
                        if (!deferred.empty()) {
                            {
                                lock_guard lock(frontier_lock);
                                for (auto& item : deferred)
                                    queue.push(move(item));
                            }
                            ready.notify_all();
                        }
                    }
                    if (threads > 1) {
                        expanded.fetch_add(new_node, memory_order_relaxed);
                        batches.fetch_add(1, memory_order_relaxed);
                        registered.fetch_add(new_states, memory_order_relaxed);
                        duplicates.fetch_add(repeated, memory_order_relaxed);
                        size_t old_depth = deepest.load(memory_order_relaxed);
                        while (old_depth < worker.deepest.size() &&
                               !deepest.compare_exchange_weak(old_depth, worker.deepest.size(),
                                                              memory_order_relaxed)) {
                        }
                        if (!rotate_parts)
                            lend_work(worker.local);
                    }
                }
                {
                    lock_guard lock(frontier_lock);
                    --active;
                    owns_work = false;
                    depths[slot].store(-1, memory_order_relaxed);
                }
                ready.notify_all();
            }
        } catch (...) {
            {
                lock_guard lock(frontier_lock);
                if (owns_work)
                    --active;
                if (!failure)
                    failure = current_exception();
                stop.store(true, memory_order_relaxed);
            }
        }
        worker.cavity = cavity_memo.stats;
        {
            lock_guard lock(frontier_lock);
            ++finished;
        }
        ready.notify_all();
    };

    if (threads == 1 && checkpoint_interval == Clock::duration::zero()) {
        work(0);
    } else {
        vector<jthread> pool;
        pool.reserve(threads);
        try {
            for (size_t slot = 0; slot < result.workers.size(); ++slot)
                pool.emplace_back([&work, slot] { work(slot); });
        } catch (...) {
            stop.store(true, memory_order_relaxed);
            ready.notify_all();
            throw;
        }
        const auto started = Clock::now();
        auto report = started + chrono::seconds(15);
        auto last_report = started;
        uint64_t last_expanded = 0, last_registered = 0, last_duplicates = 0;
        uint64_t last_batches = 0, last_backtracks = 0, last_same_depth_switches = 0,
                 last_yielded_batches = 0;
        uint64_t last_cavity_checks = 0, last_cavity_prunes = 0, last_exact_checks = 0;
        uint64_t last_exact_prunes = 0, last_exact_unresolved = 0, last_exact_timeouts = 0, last_exact_ns = 0;
        size_t last_max_placed = prior_depth;
        auto checkpoint_at = checkpoint_interval == Clock::duration::zero() ? Clock::time_point::max()
                                                                            : started + checkpoint_interval;
        while (true) {
            unique_lock lock(frontier_lock);
            if (ready.wait_until(
                    lock, min({deadline, report, checkpoint_at}),
                    [&] { return stop.load(memory_order_relaxed) || finished == result.workers.size(); }) ||
                Clock::now() >= deadline)
                break;
            if (Clock::now() >= checkpoint_at) {
                checkpoint_requested.store(true, memory_order_relaxed);
                ready.notify_all();
                ready.wait(lock, [&] { return parked + finished == result.workers.size(); });
                // No candidate batch is in flight. The frontier and global
                // visited table now describe the same point in the search.
                if (!stop.load(memory_order_relaxed) && finished != result.workers.size()) {
                    try {
                        save_progress(queue, result);
                    } catch (const exception& error) {
                        cerr << "checkpoint_autosave_failed: " << error.what() << endl;
                    }
                }
                checkpoint_requested.store(false, memory_order_relaxed);
                checkpoint_at = Clock::now() + checkpoint_interval;
                ready.notify_all();
            }
            const auto now = Clock::now();
            if (now < report)
                continue;
            const double interval_sec = max(1e-9, chrono::duration<double>(now - last_report).count());
            const uint64_t cur_expanded = expanded.load(memory_order_relaxed);
            const uint64_t cur_registered = registered.load(memory_order_relaxed);
            const uint64_t cur_duplicates = duplicates.load(memory_order_relaxed);
            const uint64_t cur_batches = batches.load(memory_order_relaxed);
            const uint64_t cur_backtracks = backtracks.load(memory_order_relaxed);
            const uint64_t cur_same_depth_switches = same_depth_switches.load(memory_order_relaxed);
            const uint64_t cur_yielded_batches = yielded_batches.load(memory_order_relaxed);
            const size_t cur_max_placed = deepest.load(memory_order_relaxed);
            const uint64_t cur_cavity_checks = model.cavity_probe_checks.load(memory_order_relaxed);
            const uint64_t cur_cavity_prunes = model.cavity_probe_prunes.load(memory_order_relaxed);
            const uint64_t cur_exact_checks = model.cavity_exact_checks.load(memory_order_relaxed);
            const uint64_t cur_exact_prunes = model.cavity_exact_prunes.load(memory_order_relaxed);
            const uint64_t cur_exact_unresolved = model.cavity_exact_unresolved.load(memory_order_relaxed);
            const uint64_t cur_exact_timeouts = model.cavity_exact_timeouts.load(memory_order_relaxed);
            const uint64_t cur_exact_ns = model.cavity_exact_ns.load(memory_order_relaxed);
            const uint64_t d_expanded = cur_expanded - last_expanded;
            const uint64_t d_registered = cur_registered - last_registered;
            const uint64_t d_duplicates = cur_duplicates - last_duplicates;
            const uint64_t d_batches = cur_batches - last_batches;
            const uint64_t d_backtracks = cur_backtracks - last_backtracks;
            const uint64_t d_same_depth_switches = cur_same_depth_switches - last_same_depth_switches;
            const uint64_t d_yielded_batches = cur_yielded_batches - last_yielded_batches;
            const int d_max_placed = static_cast<int>(cur_max_placed) - static_cast<int>(last_max_placed);
            const uint64_t d_cavity_checks = cur_cavity_checks - last_cavity_checks;
            const uint64_t d_cavity_prunes = cur_cavity_prunes - last_cavity_prunes;
            const uint64_t d_exact_checks = cur_exact_checks - last_exact_checks;
            const uint64_t d_exact_prunes = cur_exact_prunes - last_exact_prunes;
            const uint64_t d_exact_unresolved = cur_exact_unresolved - last_exact_unresolved;
            const uint64_t d_exact_timeouts = cur_exact_timeouts - last_exact_timeouts;
            const uint64_t d_exact_ns = cur_exact_ns - last_exact_ns;
            const double d_exact_worker_sec = double(d_exact_ns) * 1e-9;
            const double exact_worker_share_pct = 100.0 * d_exact_worker_sec / (interval_sec * threads);
            last_report = now;
            last_expanded = cur_expanded;
            last_registered = cur_registered;
            last_duplicates = cur_duplicates;
            last_batches = cur_batches;
            last_backtracks = cur_backtracks;
            last_same_depth_switches = cur_same_depth_switches;
            last_yielded_batches = cur_yielded_batches;
            last_cavity_checks = cur_cavity_checks;
            last_cavity_prunes = cur_cavity_prunes;
            last_exact_checks = cur_exact_checks;
            last_exact_prunes = cur_exact_prunes;
            last_exact_unresolved = cur_exact_unresolved;
            last_exact_timeouts = cur_exact_timeouts;
            last_exact_ns = cur_exact_ns;
            last_max_placed = cur_max_placed;
            report = now + chrono::seconds(15);
            if (threads == 1)
                continue;
            const size_t live_workers = active, available = queue.size();
            lock.unlock();
            cout << "progress seconds=" << chrono::duration<double>(now - started).count()
                 << " workers=" << live_workers << "/" << threads << " max_placed=" << cur_max_placed
                 << " expanded=" << cur_expanded << " registered=" << cur_registered
                 << " duplicates=" << cur_duplicates << (rotate_parts ? " queued_jobs=" : " queued=")
                 << available << " interval_sec=" << interval_sec << " d_max_placed=" << d_max_placed
                 << " d_expanded=" << d_expanded << " d_registered=" << d_registered
                 << " d_duplicates=" << d_duplicates
                 << " expanded_per_sec=" << (double(d_expanded) / interval_sec)
                 << " registered_per_sec=" << (double(d_registered) / interval_sec)
                 << " duplicates_per_sec=" << (double(d_duplicates) / interval_sec)
                 << " cavity_checks=" << cur_cavity_checks << " d_cavity_checks=" << d_cavity_checks
                 << " cavity_checks_per_sec=" << (double(d_cavity_checks) / interval_sec)
                 << " cavity_prunes=" << cur_cavity_prunes << " d_cavity_prunes=" << d_cavity_prunes
                 << " cavity_prunes_per_sec=" << (double(d_cavity_prunes) / interval_sec)
                 << " exact_checks=" << cur_exact_checks << " d_exact_checks=" << d_exact_checks
                 << " exact_checks_per_sec=" << (double(d_exact_checks) / interval_sec)
                 << " exact_prunes=" << cur_exact_prunes << " d_exact_prunes=" << d_exact_prunes
                 << " exact_unresolved=" << cur_exact_unresolved << " exact_in_flight_est="
                 << (cur_exact_checks >= cur_exact_prunes + cur_exact_unresolved
                         ? cur_exact_checks - cur_exact_prunes - cur_exact_unresolved
                         : 0)
                 << " exact_timeouts=" << cur_exact_timeouts
                 << " exact_worker_sec=" << (double(cur_exact_ns) * 1e-9)
                 << " d_exact_worker_sec=" << d_exact_worker_sec
                 << " exact_worker_share_pct=" << exact_worker_share_pct;
            if (deferred_parts.quantity)
                cout << " max_non_deferred=" << max_non_deferred.load();
            const double best = best_height.load(memory_order_relaxed);
            if (isfinite(best))
                cout << " best_height_mm=" << best;
            if (model.uses_cursor()) {
                cout << " batches=" << cur_batches << " d_batches=" << d_batches
                     << " backtracks=" << cur_backtracks << " d_backtracks=" << d_backtracks
                     << " same_depth_switches=" << cur_same_depth_switches
                     << " d_same_depth_switches=" << d_same_depth_switches
                     << " yielded_batches=" << cur_yielded_batches
                     << " d_yielded_batches=" << d_yielded_batches << " worker_depths=";
                for (int i = 0; i < threads; ++i) {
                    if (i)
                        cout << ',';
                    cout << depths[i].load(memory_order_relaxed);
                }
            }
            cout << "\n" << flush;
        }
        pool.clear();
    }
    if (failure)
        rethrow_exception(failure);
    auto defer = [&](const SearchTask& task) {
        pending.push_back(task.state.use_count() == 1 ? move(task.state->layout) : task.state->layout);
        if (model.uses_cursor())
            cursors.push_back(task.cursor);
    };
    queue.visit(defer);
    for (auto& worker : result.workers) {
        for (const auto& task : worker.local)
            defer(task);
        worker.local.clear();
    }
    result.max_non_deferred = max_non_deferred.load();
    return result;
}

// ---------------------------------------------------------------------------
// Layout-graph search for the contact-group backend.
//
// A graph node is one complete, valid partial box layout.  Unlike the legacy
// depth-first generator, child states are not restricted to "append one more
// part": when the next required part has no candidate, the search may take one
// or several placed parts out, regenerate their poses, and commit only the
// resulting complete valid layout.  Candidate generation, exact collision and
// support checks, and the global visited key are the same as the legacy path.
// ---------------------------------------------------------------------------
enum class LayoutGraphTaskKind { AddNext, Recover };

struct LayoutGraphCandidateCache {
    vector<Tile> candidates;
    bool complete = false;
};

struct LayoutGraphNode {
    Layout layout;
    Key key;
    mutex mu;
    bool add_queued = false;
    bool add_complete = false;
    bool add_unfinished = false;
    bool recovery_scheduled = false;
    size_t add_children = 0;
    unordered_set<uint64_t> emitted_add_poses;

    LayoutGraphNode(Layout placed, Key state_key) : layout(move(placed)), key(move(state_key)) {}
};

struct LayoutGraphTask {
    shared_ptr<LayoutGraphNode> node;
    LayoutGraphTaskKind kind = LayoutGraphTaskKind::AddNext;
    PlacementCursor cursor;
    bool cursor_initialized = false;
    vector<size_t> release;
    bool add_target = false;
    size_t target_type = 0;
    size_t target_slot = 0;
    int attempt = 0;
};

struct LayoutGraphAudit {
    string kind;
    size_t target_type = numeric_limits<size_t>::max();
    Layout before, after;
    vector<size_t> changed_from, changed_to;
    vector<size_t> requested_release;
    vector<size_t> release_closure;
    vector<size_t> release_sequence_types;
    size_t preserved = 0;
    size_t target_added = 0;
    bool new_layout = false;
    double elapsed_sec = 0;
};

struct LayoutGraphNodeEvent {
    size_t id = 0;
    size_t parent_id = numeric_limits<size_t>::max();
    string operation;
    size_t target_type = numeric_limits<size_t>::max();
    size_t parts = 0;
    double elapsed_sec = 0;
    Layout layout;
};

struct LayoutGraphNeighborResume {
    size_t source_node_id = 0;
    size_t neighbor_node_id = 0;
    size_t target_type = numeric_limits<size_t>::max();
    size_t bucket_offset = 0;
    bool reused_existing_progress = false;
    size_t parts = 0;
    double elapsed_sec = 0;
};

struct LayoutGraphSearchResult {
    bool found = false;
    double first_solution_sec = -1;
    bool zero_lid_reached = false;
    bool timed_out = false;
    bool exhausted = false;
    bool interrupted_generations = false;
    double elapsed_sec = 0;
    double first_advance_sec = -1;
    size_t max_placed = 0;
    size_t initial_placed = 0;
    size_t unique_layouts = 0;
    uint64_t expanded = 0;
    uint64_t generated = 0;
    uint64_t duplicate_edges = 0;
    uint64_t add_edges = 0;
    uint64_t single_release_edges = 0;
    uint64_t joint_release_edges = 0;
    uint64_t validated_rearrangements = 0;
    uint64_t accepted_rearrangements = 0;
    uint64_t unfinished_candidate_generations = 0;
    uint64_t unfinished_rearrangements = 0;
    uint64_t candidate_cache_hits = 0;
    uint64_t candidate_cache_misses = 0;
    uint64_t recovery_trials = 0;
    uint64_t queue_dropped = 0;
    size_t pending_tasks = 0;
    uint64_t equations = 0;
    Layout best_layout;
    // Largest partial layout ever observed, independent of the hardness-first
    // best-partial ordering.  Kept for diagnostics and follow-up LNS seeds.
    Layout max_placed_layout;
    Layout solution;
    Layout floating_solution;
    struct Improvement {
        double elapsed_sec;
        double lid_lift_mm;
        Layout layout;
    };
    vector<Improvement> improvements;
    // Generic search-start provenance.  An explicit empty seed must behave
    // exactly like the default empty box; the metadata only records which
    // equivalent entry point was used.
    bool explicit_seed = false;
    string seed_file;
    size_t seed_parts = 0;
    // First wall-clock second at which a node with each configured part count
    // was observed.  Progress milestones are data-driven, never part names.
    map<size_t, double> first_part_count_sec;
    uint64_t index_full_lookups = 0;
    uint64_t index_drop_lookups = 0;
    uint64_t index_full_hits = 0;
    uint64_t index_drop_hits = 0;
    uint64_t index_bucket_nodes_visited = 0;
    uint64_t index_neighbor_queries = 0;
    uint64_t index_explicit_edges = 0;
    size_t index_peak_bucket = 0;
    double candidate_generation_sec = 0;
    size_t queue_peak = 0;
    size_t queue_capacity = 0;
    double memory_guard_mb = 0;
    bool memory_guard_hit = false;
    uint64_t single_step_add_edges = 0;
    uint64_t single_step_remove_edges = 0;
    uint64_t single_step_move_edges = 0;
    uint64_t executed_move_edges = 0;
    uint64_t move_tasks = 0;
    uint64_t neighbor_scans = 0;
    uint64_t neighbor_pages = 0;
    uint64_t neighbor_target_tasks = 0;
    uint64_t neighbor_continuation_started = 0;
    uint64_t neighbor_continuation_children = 0;
    uint64_t neighbor_matches = 0;
    uint64_t neighbor_new_links = 0;
    bool neighbor_continuation_enabled = false;
    uint64_t wall_events = 0;
    uint64_t escape_trials = 0;
    uint64_t escape_removed_parts = 0;
    uint64_t escape_add_tasks = 0;
    uint64_t escape_improvements = 0;
    uint64_t wall_max_escape_level = 0;
    uint64_t wall_full_restarts = 0;
    uint64_t repair_lateral_rejections = 0;
    bool wall_escape_enabled = false;
    size_t wall_stagnation_expansions = 0;
    size_t repair_lateral_limit = 0;
    bool candidate_order_randomized = false;
    uint64_t candidate_random_seed = 0;
    bool hard_height_prune_enabled = false;
    uint64_t height_pruned_children = 0;
    uint64_t obsolete_tasks_skipped = 0;
    uint64_t obsolete_tasks_purged = 0;
    uint64_t incumbent_files_written = 0;
    // Internal persistent-graph LNS diagnostics.
    bool internal_lns_enabled = false;
    uint64_t internal_direction_episodes = 0;
    uint64_t internal_direction_switches = 0;
    uint64_t internal_perturbations = 0;
    uint64_t internal_seed_nodes_registered = 0;
    uint64_t internal_duplicate_seeds = 0;
    uint64_t complete_layouts_rejected_at_threshold = 0;
    uint64_t incumbent_rediscoveries = 0;
    size_t final_active_nodes = 0;
    size_t final_obsolete_nodes = 0;
    Json internal_lns_diagnostics = Json(Json::Object{});
    bool resource_limit_hit = false;
    uint64_t blocker_scans = 0;
    uint64_t dropped_tasks = 0;
    size_t root_first_candidates = 0;
    uint64_t root_first_equations = 0;
    uint64_t truncated_tasks = 0;
    string failure_reason;
    vector<uint64_t> type_batches;
    vector<uint64_t> type_attempts;
    vector<LayoutGraphAudit> arrangement_audits;
    vector<LayoutGraphNodeEvent> node_events;
    vector<LayoutGraphNodeEvent> example_chain;
    vector<LayoutGraphNodeEvent> floating_node_examples;
    vector<LayoutGraphAudit> remove_preservation_examples;
    vector<LayoutGraphAudit> move_examples;
    vector<LayoutGraphNodeEvent> move_then_add_chain;
    vector<LayoutGraphNeighborResume> neighbor_resume_examples;
    uint64_t catalog_builds = 0, catalog_reuses = 0;
    double catalog_build_sec = 0;
    uint64_t planar_solves = 0;
    double planar_solve_sec = 0;
    uint64_t z_interval_queries = 0, z_interval_cache_hits = 0;
    double z_interval_sec = 0;
    uint64_t validation_checks = 0;
    double validation_sec = 0;
    uint64_t target_probe_calls = 0;
    uint64_t target_probe_hits = 0;
    uint64_t target_probe_interrupted = 0;
    uint64_t support_closure_additions = 0;
    // Incumbent-height repair policy diagnostics.
    bool height_repair_enabled = false;
    uint64_t height_repair_nodes_started = 0;
    uint64_t height_repair_moves_scheduled = 0;
    uint64_t height_repair_children = 0;
    uint64_t height_repair_lateral_children = 0;
    uint64_t height_repair_down_children = 0;
    uint64_t height_repair_upward_rejections = 0;
    uint64_t height_repair_failed_nodes = 0;
    uint64_t height_limit_updates = 0;
    double final_height_limit_mm = 0.0;
    // Optional per-depth beam frontier with iterative K doubling.
    bool beam_enabled = false;
    size_t beam_width_start = 0;
    size_t beam_width_final = 0;
    uint64_t beam_passes = 0;
    uint64_t beam_deferred_nodes = 0;
    uint64_t beam_promoted_nodes = 0;
    bool beam_frontier_exhausted = false;
    bool beam_width_cap_hit = false;
    std::string beam_mode = "off";
    bool strict_layer_barrier = false;
    uint64_t strict_new_nodes_expanded = 0;
    uint64_t strict_suppressed_local_tasks = 0;
    uint64_t strict_height_pruned_nodes = 0;
    uint64_t strict_layers_processed = 0;
    bool post_beam_repair_ran = false;
    uint64_t post_beam_repair_seeded_tasks = 0;
    uint64_t post_beam_repair_expanded_tasks = 0;
    // Mutually exclusive candidate-generation phase totals, merged from a
    // per-call WorkerProfile.  The parent candidate_generation phase remains
    // as unattributed time.
    PhaseTotals candidate_phase_totals;
    uint64_t catalog_resumes = 0;
    uint64_t completed_segment_skips = 0;
    // Axis-aligned box-target feasibility routing.  The relaxed
    // inner-rectangle AABB test is a necessary condition; when it fails,
    // candidate generation is skipped and the blocker scan is prioritised.
    uint64_t axis_box_precheck_calls = 0;
    uint64_t axis_box_precheck_rejections = 0;
    uint64_t axis_box_precheck_accepts = 0;
    uint64_t axis_box_fallback_calls = 0;
    uint64_t axis_box_fallback_poses = 0;
    uint64_t axis_box_blocker_checks = 0;
    uint64_t axis_box_single_opening_blockers = 0;
    uint64_t axis_box_opening_layouts = 0;
    uint64_t axis_box_pair_release_scans = 0;
    uint64_t axis_box_pair_release_nodes = 0;
    uint64_t axis_box_targeted_pair_attempts = 0;
    uint64_t axis_box_targeted_pair_success = 0;
    vector<size_t> axis_box_single_opener_types;
    Json graph_diagnostics = Json(Json::Object{});
};

class LayoutGraphTaskQueue {
    struct Slot {
        mutex mu;
        condition_variable cv;
        // Exact depth is the primary add-task priority.  A small amount of
        // service is still given to shallower depths so this does not become
        // an unbounded depth-first search and so recovery/move tasks are not
        // starved.
        // Add tasks are grouped by exact layout size.  A weighted rank
        // schedule serves the deepest group most often while still admitting
        // shallower groups and all recovery/move work.
        map<size_t, deque<LayoutGraphTask>> add_bins;
        array<deque<LayoutGraphTask>, 3> recovery_bins;
        size_t count = 0;
        size_t active = 0;
        size_t dropped = 0;
        size_t take_cursor = 0;
        static constexpr size_t capacity = 50000;
    };
    shared_ptr<Slot> slot = make_shared<Slot>();

    // Tokens 0..3 mean "take from add depth rank 0=deepest, 1=second, ...".
    // Tokens 4..6 are single-release, joint-release and same-count move tasks.
    static constexpr array<unsigned, 20> schedule{0, 0, 0, 0, 0, 0, 0, 4, 1, 0, 0, 0, 0, 0, 5, 2, 0, 0, 0, 6};

    optional<LayoutGraphTask> take_add_rank_locked(unsigned rank) {
        if (slot->add_bins.empty())
            return nullopt;
        auto selected = prev(slot->add_bins.end());
        const size_t wanted = min<size_t>(rank, slot->add_bins.size() - 1);
        for (size_t i = 0; i < wanted; ++i)
            --selected;
        auto& bin = selected->second;
        LayoutGraphTask task = move(bin.back());
        bin.pop_back();
        --slot->count;
        if (bin.empty())
            slot->add_bins.erase(selected);
        return task;
    }

    optional<LayoutGraphTask> take_locked() {
        for (unsigned trial = 0; trial < schedule.size(); ++trial) {
            const unsigned token = schedule[(slot->take_cursor + trial) % schedule.size()];
            if (token < 4) {
                if (auto task = take_add_rank_locked(token)) {
                    slot->take_cursor = (slot->take_cursor + trial + 1) % schedule.size();
                    return task;
                }
            } else {
                auto& bin = slot->recovery_bins[token - 4];
                if (!bin.empty()) {
                    LayoutGraphTask task = move(bin.back());
                    bin.pop_back();
                    --slot->count;
                    slot->take_cursor = (slot->take_cursor + trial + 1) % schedule.size();
                    return task;
                }
            }
        }
        return nullopt;
    }

public:
    bool push(LayoutGraphTask task, bool critical) {
        lock_guard lock(slot->mu);
        if (slot->count >= Slot::capacity) {
            bool removed = false;
            for (int bin = 2; bin >= 0 && !removed; --bin) {
                if (!slot->recovery_bins[bin].empty()) {
                    slot->recovery_bins[bin].pop_back();
                    --slot->count;
                    ++slot->dropped;
                    removed = true;
                }
            }
            // If critical add tasks themselves fill the queue, evict the
            // shallowest add node rather than the deepest frontier.
            if (!removed && !slot->add_bins.empty()) {
                auto shallow = slot->add_bins.begin();
                shallow->second.pop_front();
                --slot->count;
                ++slot->dropped;
                if (shallow->second.empty())
                    slot->add_bins.erase(shallow);
                removed = true;
            }
            if (!removed) {
                ++slot->dropped;
                return false;
            }
        }
        if (task.kind == LayoutGraphTaskKind::AddNext) {
            slot->add_bins[task.node->layout.size()].push_back(move(task));
        } else {
            const size_t priority = task.add_target ? (task.release.size() <= 1 ? 0 : 1) : 2;
            slot->recovery_bins[priority].push_back(move(task));
        }
        ++slot->count;
        slot->cv.notify_one();
        return true;
    }

    unique_lock<mutex> lock() {
        return unique_lock<mutex>(slot->mu);
    }
    bool empty() const {
        return slot->count == 0;
    }
    size_t size() const {
        return slot->count;
    }
    size_t active() const {
        return slot->active;
    }
    size_t dropped() const {
        return slot->dropped;
    }
    size_t capacity() const {
        return Slot::capacity;
    }
    void notify_all() {
        slot->cv.notify_all();
    }

    template <class Predicate> void wait(unique_lock<mutex>& lock, Predicate predicate) {
        slot->cv.wait(lock, predicate);
    }
    template <class Clock, class Duration, class Predicate>
    bool wait_until(unique_lock<mutex>& lock, const chrono::time_point<Clock, Duration>& deadline,
                    Predicate predicate) {
        return slot->cv.wait_until(lock, deadline, predicate);
    }

    optional<LayoutGraphTask> take() {
        return take_locked();
    }
    void finish_task() {
        lock_guard lock(slot->mu);
        if (slot->active)
            --slot->active;
        slot->cv.notify_all();
    }
    // Caller already holds lock() while taking a task.
    void start_task_locked() {
        ++slot->active;
    }
};

static vector<int> layout_graph_remaining(const Model& model, const Layout& layout) {
    vector<int> remaining(model.input.parts.size());
    for (size_t t = 0; t < remaining.size(); ++t)
        remaining[t] = model.input.parts[t].quantity;
    for (const auto& tile : layout) {
        if (tile.type < remaining.size())
            --remaining[tile.type];
    }
    return remaining;
}

static optional<size_t> layout_graph_next_type(const Model& model, const Layout& layout) {
    const auto remaining = layout_graph_remaining(model, layout);
    auto consider = [&](size_t type) -> optional<size_t> {
        return type < remaining.size() && remaining[type] > 0 ? optional<size_t>(type) : nullopt;
    };
    if (!model.lazy_type_order.empty()) {
        for (size_t type : model.lazy_type_order)
            if (auto found = consider(type))
                return found;
    }
    for (size_t type = 0; type < remaining.size(); ++type)
        if (auto found = consider(type))
            return found;
    return nullopt;
}

static size_t layout_graph_type_slot(const Model& model, size_t type) {
    if (type < model.part_priority.size()) {
        const size_t slot = model.part_priority[type];
        if (slot < model.lazy_type_order.size() && model.lazy_type_order[slot] == type)
            return slot;
    }
    const auto found = find(model.lazy_type_order.begin(), model.lazy_type_order.end(), type);
    if (found != model.lazy_type_order.end())
        return static_cast<size_t>(found - model.lazy_type_order.begin());
    return type;
}

static bool layout_graph_validate_prefix(const Model& model, const Layout& layout, bool require_complete) {
    vector<int> remaining(model.input.parts.size());
    for (size_t t = 0; t < remaining.size(); ++t)
        remaining[t] = model.input.parts[t].quantity;
    Layout prior;
    prior.reserve(layout.size());
    for (const auto& tile : layout) {
        if (tile.type >= remaining.size() || --remaining[tile.type] < 0)
            return false;
        if (!model.fits(tile, prior, true))
            return false;
        prior.push_back(tile);
    }
    if (require_complete)
        return all_of(remaining.begin(), remaining.end(), [](int count) { return count == 0; });
    return true;
}

static vector<size_t> layout_graph_support_closure(const Model& model, const Layout& layout,
                                                   vector<size_t> released) {
    vector<char> removed(layout.size(), 0);
    for (size_t index : released)
        if (index < layout.size())
            removed[index] = 1;
    for (;;) {
        bool changed = false;
        Layout prior;
        for (size_t i = 0; i < layout.size(); ++i) {
            if (removed[i])
                continue;
            if (!model.fits(layout[i], prior, true)) {
                removed[i] = 1;
                changed = true;
                break;
            }
            prior.push_back(layout[i]);
        }
        if (!changed)
            break;
    }
    vector<size_t> closure;
    for (size_t i = 0; i < layout.size(); ++i)
        if (removed[i])
            closure.push_back(i);
    return closure;
}

static bool layout_graph_same_pose(const Tile& a, const Tile& b) {
    return a.type == b.type && tile_pose_version(a) == tile_pose_version(b);
}

static LayoutGraphAudit layout_graph_make_audit(const string& kind, size_t target_type, const Layout& before,
                                                const Layout& after, double elapsed_sec, bool new_layout) {
    LayoutGraphAudit audit;
    audit.kind = kind;
    audit.target_type = target_type;
    audit.before = before;
    audit.after = after;
    audit.new_layout = new_layout;
    audit.elapsed_sec = elapsed_sec;
    audit.target_added = after.size() > before.size() ? after.size() - before.size() : 0;
    map<pair<size_t, uint64_t>, deque<size_t>> buckets;
    for (size_t i = 0; i < after.size(); ++i)
        buckets[{after[i].type, tile_pose_version(after[i])}].push_back(i);
    vector<char> used(after.size(), 0);
    for (size_t i = 0; i < before.size(); ++i) {
        auto found = buckets.find({before[i].type, tile_pose_version(before[i])});
        if (found != buckets.end() && !found->second.empty()) {
            used[found->second.front()] = 1;
            found->second.pop_front();
            ++audit.preserved;
        } else if (find_if(after.begin(), after.end(), [&](const Tile& tile) {
                       return layout_graph_same_pose(before[i], tile);
                   }) != after.end()) {
            ++audit.preserved;
        } else {
            audit.changed_from.push_back(i);
        }
    }
    for (size_t i = 0; i < after.size(); ++i)
        if (!used[i])
            audit.changed_to.push_back(i);
    return audit;
}

static void layout_graph_apply_profile(const vector<Tile>& ignored) {
    (void)ignored;
}
