// Standard beam expansion, solution verification and search driver.
#include "beam_search.hpp"

#include "core/format.hpp"
#include "core/hash.hpp"
#include "solver/candidates.hpp"
#include "solver/serialization.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

using namespace std;

static size_t state_memory_bytes(const State& s) {
    return s.key.size() + s.placements.size() * 40 + s.witness.size() * 40 + s.remaining.size() * 4 + 64;
}
static size_t vector_states_bytes(const vector<State>& v) {
    size_t n = 0;
    for (auto& s : v)
        n += state_memory_bytes(s);
    return n;
}

bool verify_solution(const Problem& pb, const vector<Placement>& witness, const SearchConfig& cfg,
                     Solution& sol, string& why) {
    if (witness.empty()) {
        why = "empty solution";
        return false;
    }
    sol.witness = witness;
    double maxTop = 0;
    unordered_map<int, vector<Placement>> prior;
    for (size_t i = 0; i < witness.size(); ++i) {
        const auto& p = witness[i];
        const auto& o = oriented_of(pb, p);
        if (!placement_in_bounds(pb, p, 1e-6)) {
            why = "placement " + to_string(i) + " is out of bounds";
            return false;
        }
        double top = um2mm(p.z_um) + o.height;
        maxTop = max(maxTop, top);
        if (top > pb.zmax + 1e-9) {
            why = "placement " + to_string(i) + " exceeds hard top limit";
            return false;
        }
        for (size_t j = 0; j < i; ++j)
            if (placements_collide(pb, p, witness[j], cfg.collision_eps_mm)) {
                why = "placement " + to_string(i) + " collides with earlier placement";
                return false;
            }
        vector<Placement> earlier(witness.begin(), witness.begin() + i);
        auto cr = evaluate_contacts(pb, p, earlier, cfg);
        if (!cr.satisfied) {
            why = "placement " + to_string(i) +
                  " does not have two distinct valid contact faces/points at insertion time";
            return false;
        }
    }
    // Completeness and capacity checks are separate.
    vector<int> used(pb.parts.size(), 0);
    unordered_map<int, int> usedVersion;
    for (auto& p : witness) {
        used[p.type]++;
        usedVersion[p.type] = p.version;
        if (!pb.parts[p.type].versions[p.version].capacity_valid) {
            why = "selected adjustable version fails capacity constraints";
            return false;
        }
    }
    for (size_t i = 0; i < pb.parts.size(); ++i)
        if (used[i] != pb.parts[i].quantity) {
            why = "not all parts of type " + pb.parts[i].id + " are present";
            return false;
        }
    sol.total_height = maxTop;
    sol.lid_height = maxTop - pb.boxH;
    if (sol.lid_height > pb.max_lid_mm + 1e-9) {
        why = "lid height exceeds the input max_lid_mm limit";
        return false;
    }
    sol.geometric_fit = true;
    sol.content_fit = true;
    sol.contacts_valid = true;
    Json v(Json::Object{});
    v["passed"] = true;
    v["bounds_ok"] = true;
    v["no_collisions"] = true;
    v["contact_rule_at_insertion"] = true;
    v["all_parts_present"] = true;
    v["hard_lid_limit_mm"] = pb.max_lid_mm;
    v["lid_height_within_limit"] = sol.lid_height <= pb.max_lid_mm + 1e-9;
    sol.validation = v;
    Json ver(Json::Object{});
    for (size_t i = 0; i < pb.parts.size(); ++i) {
        if (pb.parts[i].adjustable.present) {
            const auto& verdef = pb.parts[i].versions[usedVersion[i]];
            Vec3 outer = verdef.shape.base_box_size;
            double ix = 0, iy = 0, iz = 0, cap = 0;
            effective_version_inner_capacity(pb.parts[i], verdef, ix, iy, iz, cap);
            Json j(Json::Object{});
            j["version_id"] = verdef.shape.version_id;
            j["outer_size_mm"] = Json(Json::Array{outer.x, outer.y, outer.z});
            j["inner_size_mm"] = Json(Json::Array{ix, iy, iz});
            j["inner_capacity_ml"] = cap;
            j["required_volume_ml"] = pb.parts[i].adjustable.required_volume_ml;
            j["capacity_is_declared"] = verdef.declared_capacity_ml >= 0;
            j["inner_size_is_declared"] = verdef.has_declared_inner;
            if (!verdef.capacity_source.empty())
                j["capacity_source"] = verdef.capacity_source;
            ver[pb.parts[i].id] = j;
        }
    }
    sol.selected_versions = ver;
    return true;
}

// ---------------------------------------------------------------------------
// Beam selection, parallel layer expansion
// ---------------------------------------------------------------------------
static vector<State> select_states_diverse(vector<State> in, size_t width, size_t maxPerBucket) {
    if (in.empty() || width == 0)
        return {};
    sort(in.begin(), in.end(), [](const State& a, const State& b) {
        if (fabs(a.score - b.score) > 1e-9)
            return a.score > b.score;
        return a.key < b.key;
    });
    vector<State> out;
    out.reserve(min(width, in.size()));
    unordered_map<string, size_t> bucketCount;
    auto bucket = [&](const State& s) {
        ostringstream o;
        o << s.phase << ":" << (int)floor(s.max_top + 1e-9);
        return o.str();
    };
    for (auto& s : in) {
        auto& c = bucketCount[bucket(s)];
        if (c < maxPerBucket) {
            out.push_back(s);
            ++c;
            if (out.size() >= width)
                return out;
        }
    }
    for (auto& s : in) {
        bool contains = false;
        for (auto& o : out)
            if (o.key == s.key) {
                contains = true;
                break;
            }
        if (!contains) {
            out.push_back(s);
            if (out.size() >= width)
                break;
        }
    }
    return out;
}

struct LayerResult {
    vector<State> children;
    vector<State> pending;
    bool all_completed = true;
};
ExpansionResult expand_one_state(const Problem& pb, const State& parent, const SearchConfig& cfg,
                                 const SearchBudget& budget, VisitedRegistry& registry, Stats& stats) {
    ExpansionResult r;
    stats.expansionCalls.fetch_add(1, memory_order_relaxed);
    if (budget.expired()) {
        r.completed = false;
        return r;
    }
    TypeChoice tc = choose_type_heuristic(pb, parent, cfg, budget, stats);
    if (tc.branches.empty()) {
        record_failure_state(pb, parent, tc, budget, stats);
        if (tc.canceled)
            r.completed = false;
        return r;
    }
    if (tc.canceled)
        r.completed = false;
    stats.typeBranchesSelected.fetch_add(tc.branches.size(), memory_order_relaxed);
    size_t branchCount = tc.branches.size();
    size_t branchTarget = max<size_t>(1, cfg.max_candidates_per_state / branchCount);
    for (auto& br : tc.branches) {
        stats.recordExpansion(parent.placements.size(), parent.phase, br.type);
        if (!br.gen.context) {
            r.completed = false;
            continue;
        }
        size_t probeAttempts = br.gen.context->cnt.attempts;
        size_t probeCandidates = br.gen.context->candidates.size();
        stats.reusedProbeAttempts.fetch_add(probeAttempts, memory_order_relaxed);
        stats.reusedProbeCandidates.fetch_add(probeCandidates, memory_order_relaxed);
        {
            ScopedNsTimer timer(stats.continuationGenNs);
            continue_selected_context(*br.gen.context, pb, parent, pb.parts[(size_t)br.type], branchTarget,
                                      cfg, budget, stats);
        }
        if (br.gen.context->canceled)
            r.completed = false;
    }
    if (tc.canceled)
        r.completed = false;
    // Shared node candidate budget: round-robin branch candidate pools.
    vector<size_t> poolIndex(branchCount, 0);
    size_t childrenCandidates = 0;
    bool progress = true;
    while (childrenCandidates < cfg.max_candidates_per_state && progress) {
        progress = false;
        for (size_t bi = 0; bi < branchCount && childrenCandidates < cfg.max_candidates_per_state; ++bi) {
            auto& ctx = tc.branches[bi].gen.context;
            if (!ctx)
                continue;
            if (poolIndex[bi] >= ctx->candidates.size())
                continue;
            if (budget.expired()) {
                r.completed = false;
                break;
            }
            Placement p = ctx->candidates[poolIndex[bi]++];
            ++childrenCandidates;
            progress = true;
            State child;
            {
                ScopedNsTimer timer(stats.stateKeyNs);
                child = make_child_state(pb, parent, p);
            }
            bool inserted = false;
            {
                ScopedNsTimer timer(stats.dedupNs);
                inserted = registry.try_register(child.key, child.hash);
            }
            if (inserted) {
                stats.uniqueStates.fetch_add(1, memory_order_relaxed);
                stats.generatedChildren.fetch_add(1, memory_order_relaxed);
                stats.bumpMaxPlaced(child.placements.size());
                r.children.push_back(move(child));
            } else
                stats.duplicateHits.fetch_add(1, memory_order_relaxed);
        }
        if (budget.expired()) {
            r.completed = false;
            break;
        }
    }
    if (r.completed)
        stats.nodesExpanded.fetch_add(1, memory_order_relaxed);
    return r;
}
static LayerResult expand_layer(const Problem& pb, const vector<State>& parents, const SearchConfig& cfg,
                                SearchBudget& budget, VisitedRegistry& registry, Stats& stats) {
    LayerResult out;
    out.pending.reserve(parents.size());
    if (parents.empty())
        return out;
    size_t nt = min<size_t>((size_t)max(1, cfg.threads), parents.size());
    vector<char> started(parents.size(), 0);
    atomic<size_t> next{0};
    mutex resultMutex;
    auto worker = [&]() {
        vector<State> local;
        vector<size_t> localPending;
        while (true) {
            size_t i = next.fetch_add(1, memory_order_relaxed);
            if (i >= parents.size())
                break;
            if (budget.expired())
                break;
            if (!budget.acquire_expansion_slot())
                break;
            started[i] = 1;
            auto r = expand_one_state(pb, parents[i], cfg, budget, registry, stats);
            // Keep every child that was already atomically registered, even when the
            // parent expansion was canceled.  Dropping them here would make them
            // permanently unreachable because the visited registry would suppress
            // them on the retry of this parent.
            for (auto& s : r.children)
                local.push_back(move(s));
            if (!r.completed)
                localPending.push_back(i);
        }
        lock_guard<mutex> lk(resultMutex);
        for (auto& s : local)
            out.children.push_back(move(s));
        for (size_t i : localPending)
            out.pending.push_back(parents[i]);
    };
    vector<thread> th;
    for (size_t i = 1; i < nt; ++i)
        th.emplace_back(worker);
    worker();
    for (auto& t : th)
        t.join();
    for (size_t i = 0; i < parents.size(); ++i)
        if (!started[i])
            out.pending.push_back(parents[i]);
    out.all_completed = out.pending.empty();
    return out;
}

// ---------------------------------------------------------------------------
// Checkpoint / result serialization helpers
// ---------------------------------------------------------------------------
static bool same_phase(const vector<State>& v, int& phase) {
    if (v.empty())
        return false;
    phase = v[0].phase;
    for (auto& s : v)
        if (s.phase != phase)
            return false;
    return true;
}
static size_t estimate_run_memory(const SearchRunState& run, const VisitedRegistry& reg) {
    size_t n = reg.memory_bytes();
    n += vector_states_bytes(run.frontier) + vector_states_bytes(run.local_states);
    if (run.open_active)
        n += vector_states_bytes(run.open_parents) + vector_states_bytes(run.open_children);
    for (auto& v : run.phase_boundaries)
        n += vector_states_bytes(v);
    for (auto& s : run.solutions)
        n += s.witness.size() * 40 + s.key.size() + 128;
    return n;
}
static string stop_status_for_budget(const SearchBudget& budget) {
    if (budget.max_expansions > 0 && budget.expansion_slots.load() >= budget.max_expansions)
        return "max_expansions_reached";
    if (budget.time_expired())
        return "time_limit_reached";
    return "canceled";
}
static bool run_coverage_incomplete(const Stats& stats) {
    return stats.beamDiscards.load(memory_order_relaxed) > 0 ||
           stats.candidateTruncations.load(memory_order_relaxed) > 0 ||
           stats.coverageIncompleteFailures.load(memory_order_relaxed) > 0 ||
           stats.canceledExpansions.load(memory_order_relaxed) > 0;
}
static void finish_empty_frontier(SearchRunState& run, const Stats& stats) {
    run.frontier_exhausted = true;
    run.coverage_incomplete = run_coverage_incomplete(stats);
    if (run.solutions.empty()) {
        run.status = run.coverage_incomplete ? "heuristic_frontier_exhausted_incomplete_coverage"
                                             : "heuristic_exhausted_no_solution";
    } else {
        run.status = run.coverage_incomplete
                         ? "solutions_found_heuristic_frontier_exhausted_incomplete_coverage"
                         : "solutions_found_heuristic_exhausted";
    }
    // A beam-limited frontier becoming empty is not global completeness when
    // states were discarded or candidate/probe budgets were truncated.
    run.search_complete = !run.coverage_incomplete;
    run.frontier.clear();
}
void run_search(Problem& pb, SearchConfig& cfg, SearchBudget& budget, VisitedRegistry& visited, Stats& stats,
                SearchRunState& run, const string& checkpointPath, bool checkpointEnabled) {
    unordered_set<string> solutionSeen;
    for (auto& s : run.solutions)
        solutionSeen.insert(s.key);
    double best_lid_height = numeric_limits<double>::infinity();
    for (const auto& s : run.solutions)
        best_lid_height = min(best_lid_height, s.lid_height);
    vector<State> front = run.open_active ? run.open_parents : run.frontier;
    vector<State> carry = run.open_active ? run.open_children : vector<State>{};
    run.open_active = false;
    run.open_parents.clear();
    run.open_children.clear();
    auto node_can_improve = [&](const State& s) {
        // Before the first complete solution, only the configured hard lid
        // limit applies.  Afterwards the current best lid height is an
        // incumbent bound: a node already at or above it cannot produce a
        // strictly better complete layout.
        if (!isfinite(best_lid_height))
            return s.max_top <= pb.zmax + 1e-9;
        return (s.max_top - pb.boxH) < best_lid_height - 1e-9;
    };
    auto prune_obsolete = [&](vector<State>& states) {
        states.erase(
            remove_if(states.begin(), states.end(), [&](const State& s) { return !node_can_improve(s); }),
            states.end());
    };
    auto save_state = [&](bool open) {
        if (!checkpointEnabled)
            return;
        run.open_active = open;
        ScopedNsTimer timer(stats.checkpointIoNs);
        save_checkpoint_file(checkpointPath, pb, cfg, stats, visited, run, budget.elapsed());
    };
    auto update_peak = [&]() {
        size_t m = estimate_run_memory(run, visited);
        size_t prev = stats.peakMemoryBytes.load(memory_order_relaxed);
        while (m > prev && !stats.peakMemoryBytes.compare_exchange_weak(prev, m, memory_order_relaxed)) {
        }
        return m;
    };
    auto update_local = [&](vector<State>& nonComplete) {
        vector<State> all;
        all.reserve(run.local_states.size() + nonComplete.size());
        for (auto& s : run.local_states)
            if (!state_complete(s))
                all.push_back(s);
        for (auto& s : nonComplete)
            if (!state_complete(s))
                all.push_back(s);
        run.local_states = select_states_diverse(move(all), cfg.max_local_states,
                                                 max((size_t)1, cfg.max_states_per_height_bucket));
    };
    auto add_solution = [&](const State& s) {
        if (!state_complete(s))
            return;
        if (solutionSeen.count(s.key))
            return;
        Solution sol;
        string why;
        if (!verify_solution(pb, s.witness, cfg, sol, why)) {
            stats.solutionVerificationFailures.fetch_add(1, memory_order_relaxed);
            return;
        }
        // Accept the first solution, then only strict lid-height improvements.
        // This is automatic and uses the same lid objective as the node bound.
        if (isfinite(best_lid_height) && !(sol.lid_height + 1e-9 < best_lid_height))
            return;
        best_lid_height = sol.lid_height;
        if (run.solutions.empty())
            run.first_solution_sec = run.accumulated_time_sec + budget.elapsed();
        sol.key = s.key;
        solutionSeen.insert(s.key);
        run.solutions.push_back(move(sol));
        stats.solutionCandidates.fetch_add(1, memory_order_relaxed);
    };
    // A closed-lid checkpoint intentionally has no remaining frontier.
    // Keep its stopping reason when exporting or resuming it.
    if (best_lid_height <= 1e-9) {
        run.status = "zero_lid_solution_reached";
        run.frontier.clear();
        run.search_complete = false;
        save_state(false);
        return;
    }
    prune_obsolete(front);
    prune_obsolete(carry);
    if (front.empty()) {
        if (carry.empty()) {
            finish_empty_frontier(run, stats);
            if (checkpointEnabled)
                save_state(false);
            return;
        }
        front = move(carry);
        carry.clear();
    }
    int phase = front[0].phase;
    if (run.phase_boundaries[(size_t)phase].empty() && carry.empty())
        run.phase_boundaries[(size_t)phase] = front;
    size_t layers = 0;
    size_t layerCounter = 0;
    {
        lock_guard<mutex> lk(stats.detailMutex);
        layerCounter = stats.layerStats.size();
    }
    while (!front.empty()) {
        if (budget.expired()) {
            run.status = stop_status_for_budget(budget);
            run.search_complete = false;
            if (!carry.empty()) {
                run.open_parents = front;
                run.open_children = carry;
                save_state(true);
            } else {
                run.frontier = front;
                save_state(false);
            }
            update_peak();
            return;
        }
        prune_obsolete(front);
        if (front.empty()) {
            finish_empty_frontier(run, stats);
            save_state(false);
            update_peak();
            return;
        }
        int currentPhase = 0;
        bool uniform = same_phase(front, currentPhase);
        if (!uniform) {
            // This should be unreachable under depth-synchronous expansion; keep the
            // most advanced group rather than silently mixing incomparable phases.
            sort(front.begin(), front.end(),
                 [](const State& a, const State& b) { return a.phase > b.phase; });
            int top = front[0].phase;
            vector<State> keep;
            for (auto& s : front)
                if (s.phase == top)
                    keep.push_back(move(s));
            front = move(keep);
            currentPhase = top;
        }
        if (run.phase_boundaries[(size_t)currentPhase].empty() && carry.empty())
            run.phase_boundaries[(size_t)currentPhase] = front;
        const size_t layerParentCount = front.size();
        const int layerParentDepth = front.empty() ? -1 : (int)front[0].placements.size();
        const size_t layerExpandedBefore = stats.nodesExpanded.load(memory_order_relaxed);
        const size_t layerCarryCount = carry.size();
        const double layerStartElapsed = budget.elapsed();
        auto layerStart = chrono::steady_clock::now();
        LayerResult lr = expand_layer(pb, front, cfg, budget, visited, stats);
        vector<State> all;
        all.reserve(carry.size() + lr.children.size() + front.size());
        for (auto& s : carry)
            all.push_back(move(s));
        carry.clear();
        for (auto& s : lr.children)
            all.push_back(move(s));
        vector<State> nonComplete;
        vector<State> complete;
        for (auto& s : all) {
            if (state_complete(s))
                complete.push_back(move(s));
            else
                nonComplete.push_back(move(s));
        }
        for (auto& s : complete)
            add_solution(s);
        prune_obsolete(nonComplete);
        update_local(nonComplete);
        auto recordLayer = [&](size_t beamInput, size_t beamKept, size_t beamDiscarded,
                               size_t openChildrenCount) {
            LayerRunStat ls;
            ls.layer_index = ++layerCounter;
            ls.parent_depth = layerParentDepth;
            ls.phase = currentPhase;
            ls.parents = layerParentCount;
            ls.children_generated = layerCarryCount + lr.children.size();
            ls.pending_parents = lr.pending.size();
            ls.open_children = openChildrenCount;
            ls.expanded_nodes_delta = stats.nodesExpanded.load(memory_order_relaxed) - layerExpandedBefore;
            ls.beam_input = beamInput;
            ls.beam_kept = beamKept;
            ls.beam_discards = beamDiscarded;
            ls.layer_completed = lr.all_completed;
            ls.start_elapsed_sec = layerStartElapsed;
            ls.wall_sec = chrono::duration<double>(chrono::steady_clock::now() - layerStart).count();
            stats.recordLayerStat(ls);
        };
        if (best_lid_height <= 1e-9) {
            run.status = "zero_lid_solution_reached";
            run.search_complete = false;
            run.frontier.clear();
            run.open_parents.clear();
            run.open_children.clear();
            recordLayer(nonComplete.size(), 0, 0, nonComplete.size());
            save_state(false);
            update_peak();
            return;
        }
        if (!lr.all_completed) {
            recordLayer(nonComplete.size(), 0, 0, nonComplete.size());
            run.open_parents = lr.pending;
            run.open_children = nonComplete;
            run.status = stop_status_for_budget(budget);
            run.search_complete = false;
            save_state(true);
            update_peak();
            return;
        }
        size_t beamInputCount = nonComplete.size();
        size_t openChildrenCount = nonComplete.size();
        vector<State> beam;
        {
            ScopedNsTimer timer(stats.beamSelectionNs);
            beam = select_states_diverse(move(nonComplete), cfg.beam_width,
                                         max((size_t)1, cfg.max_states_per_height_bucket));
        }
        size_t layerBeamDiscarded = beamInputCount > beam.size() ? beamInputCount - beam.size() : 0;
        if (layerBeamDiscarded)
            stats.beamDiscards.fetch_add(layerBeamDiscarded);
        recordLayer(beamInputCount, beam.size(), layerBeamDiscarded, openChildrenCount);
        {
            size_t pf = stats.peakFrontier.load(memory_order_relaxed);
            while (beam.size() > pf &&
                   !stats.peakFrontier.compare_exchange_weak(pf, beam.size(), memory_order_relaxed)) {
            }
        }
        int nextPhase = 0;
        bool nextUniform = same_phase(beam, nextPhase);
        if (nextUniform && !beam.empty() && nextPhase > currentPhase)
            run.phase_boundaries[(size_t)nextPhase] = beam;
        run.frontier = beam;
        run.open_active = false;
        run.open_parents.clear();
        run.open_children.clear();
        ++layers;
        size_t mem = update_peak();
        if (checkpointEnabled && (layers % cfg.checkpoint_every_layers == 0))
            save_state(false);
        if (mem > cfg.memory_budget_mb * 1024ULL * 1024ULL) {
            run.frontier = beam;
            save_state(false);
            run.status = "memory_limit_checkpoint_saved";
            run.search_complete = false;
            update_peak();
            return;
        }
        if (budget.expired()) {
            run.frontier = beam;
            save_state(false);
            run.status = stop_status_for_budget(budget);
            run.search_complete = false;
            update_peak();
            return;
        }
        if (beam.empty()) {
            if (cfg.retry_on_exhaustion && run.solutions.empty() && !budget.expired() &&
                run.retry_rounds < cfg.retry_limit && run_coverage_incomplete(stats) && !front.empty()) {
                ++run.retry_rounds;
                auto grow = [&](size_t v, size_t cap) -> size_t {
                    double scaled = (double)v * cfg.retry_scale;
                    size_t n = (size_t)max<long long>(1, (long long)llround(scaled));
                    if (n < v + 1)
                        n = v + 1;
                    return min(cap, n);
                };
                cfg.beam_width = grow(cfg.beam_width, 512);
                cfg.max_candidates_per_state = grow(cfg.max_candidates_per_state, 1024);
                cfg.probe_candidates = grow(cfg.probe_candidates, 512);
                cfg.probe_attempt_budget = grow(cfg.probe_attempt_budget, 4000000);
                cfg.expansion_attempt_budget = grow(cfg.expansion_attempt_budget, 8000000);
                cfg.max_local_states = grow(cfg.max_local_states, 256);
                cfg.max_states_per_height_bucket = grow(cfg.max_states_per_height_bucket, 16);
                // After the first rescue, stop starving later types from the
                // shortlist and allow a bounded multi-type branch to test
                // different contact/type orders under the shared budget.
                cfg.probe_shortlist = 0;
                if (run.retry_rounds >= 2) {
                    cfg.multi_type_branch = true;
                    cfg.max_type_branches = max<size_t>(2, cfg.max_type_branches);
                }
                if (cfg.retry_restart_from_root) {
                    // A new larger-beam pass can reach states that were pruned
                    // in the previous pass; the visited registry is pass-local.
                    visited.clear();
                    State start = make_start_state(pb);
                    visited.try_register(start.key, start.hash);
                    front.clear();
                    front.push_back(start);
                    carry.clear();
                    run.open_active = false;
                    run.open_parents.clear();
                    run.open_children.clear();
                    run.frontier = front;
                    for (auto& v : run.phase_boundaries)
                        v.clear();
                    run.phase_boundaries[(size_t)start.phase].push_back(start);
                    run.frontier_exhausted = false;
                    run.coverage_incomplete = false;
                    run.status = "restarting_search_with_larger_budget";
                    if (checkpointEnabled)
                        save_state(false);
                } else {
                    run.status = "retrying_frontier_exhaustion";
                    // Checkpoint the parent states that will be retried, so an
                    // interrupted rescue can resume the same work.
                    if (checkpointEnabled) {
                        run.frontier = front;
                        save_state(false);
                    }
                }
                continue;
            }
            finish_empty_frontier(run, stats);
            save_state(false);
            update_peak();
            return;
        }
        front = move(beam);
        int ph = front[0].phase;
        if (run.phase_boundaries[(size_t)ph].empty())
            run.phase_boundaries[(size_t)ph] = front;
    }
    finish_empty_frontier(run, stats);
    save_state(false);
    update_peak();
}

void update_final_peak(SearchRunState& run, const VisitedRegistry& visited, Stats& stats) {
    size_t m = estimate_run_memory(run, visited);
    size_t prev = stats.peakMemoryBytes.load(memory_order_relaxed);
    while (m > prev && !stats.peakMemoryBytes.compare_exchange_weak(prev, m, memory_order_relaxed)) {
    }
    size_t pf = stats.peakFrontier.load(memory_order_relaxed);
    size_t now = max(
        {run.frontier.size(), run.open_parents.size(), run.open_children.size(), run.local_states.size()});
    while (now > pf && !stats.peakFrontier.compare_exchange_weak(pf, now, memory_order_relaxed)) {
    }
}
