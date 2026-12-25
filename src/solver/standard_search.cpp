// Top-level orchestration for the standard finite-candidate search mode.
#include "standard_search.hpp"

#include "core/format.hpp"
#include "solver/beam_search.hpp"
#include "solver/result_output.hpp"
#include "solver/runtime_config.hpp"
#include "solver/visited_registry.hpp"
#include "core/geometry_ops.hpp"
#include "core/hash.hpp"
#include "core/json.hpp"
#include "input/contact_model.hpp"
#include "input/model.hpp"
#include "solver/state.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <queue>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

using namespace std;

static void require_checkpoint_schema(const Json& cj) {
    if (cj.at("schema").s() != "cavity-packer-checkpoint/v1")
        throw runtime_error("CHECKPOINT: unsupported or missing checkpoint schema");
    if (cj.at("candidate_policy_version").s() != CANDIDATE_POLICY_VERSION)
        throw runtime_error(
            "CHECKPOINT_STRATEGY_MISMATCH: candidate generation policy changed; this checkpoint must not be resumed under the new policy. Restart from root or use a checkpoint produced by the current policy.");
}
static void parse_phase_boundaries(const Problem& pb, const Json& arr, array<vector<State>, 3>& out,
                                   string& why) {
    if (!arr.is_arr())
        return;
    for (auto& e : arr.a()) {
        int p = (int)llround(e.at("phase").n(-1));
        if (p < 0 || p >= 3)
            continue;
        auto states = parse_state_array(pb, e.at("states"), why);
        if (!why.empty())
            return;
        out[(size_t)p] = move(states);
    }
}
static SearchConfig restore_full_checkpoint(const Json& cj, const Problem& pb, const CliOptions& opts,
                                            VisitedRegistry& visited, Stats& stats, SearchRunState& run,
                                            Json& info) {
    require_checkpoint_schema(cj);
    SearchConfig cfg = parse_search_config(cj.at("config"));
    apply_runtime_overrides(cfg, opts);
    load_stats(cj.at("statistics"), stats);
    run.accumulated_time_sec = cj.at("search_time_sec").n(0);
    run.first_solution_sec = cj.at("first_solution_sec").n(-1);
    run.status = cj.at("search_status").s("running");
    run.search_complete = cj.at("search_complete").b(false);
    run.frontier_exhausted = cj.at("frontier_exhausted").b(false);
    run.coverage_incomplete = cj.at("coverage_incomplete").b(false);
    run.retry_rounds = (size_t)max(0.0, cj.has("retry_rounds") ? cj.at("retry_rounds").n(0) : 0.0);
    string why;
    if (cj.at("solutions").is_arr()) {
        for (auto& sj : cj.at("solutions").a()) {
            Solution sol;
            if (!solution_from_json(pb, sj, cfg, sol, why))
                throw runtime_error("CHECKPOINT: stored solution failed validation: " + why);
            run.solutions.push_back(move(sol));
        }
    }
    run.local_states = parse_state_array(pb, cj.at("local_states"), why);
    if (!why.empty())
        throw runtime_error("CHECKPOINT: " + why);
    parse_phase_boundaries(pb, cj.at("phase_boundaries"), run.phase_boundaries, why);
    if (!why.empty())
        throw runtime_error("CHECKPOINT: " + why);
    vector<string> keys;
    if (!cj.at("visited_keys_base64").s().empty()) {
        if (!decode_visited_bytes(cj.at("visited_keys_base64").s(), keys, why))
            throw runtime_error("CHECKPOINT: " + why);
        for (auto& k : keys)
            visited.insert_raw(k);
    }
    run.open_active = cj.at("open_layer_active").b(false);
    if (run.open_active) {
        run.open_parents = parse_state_array(pb, cj.at("open_parents"), why);
        if (!why.empty())
            throw runtime_error("CHECKPOINT: " + why);
        run.open_children = parse_state_array(pb, cj.at("open_children"), why);
        if (!why.empty())
            throw runtime_error("CHECKPOINT: " + why);
    } else {
        run.frontier = parse_state_array(pb, cj.at("frontier"), why);
        if (!why.empty())
            throw runtime_error("CHECKPOINT: " + why);
    }
    // Ensure all restored frontier nodes are in the visited registry.
    auto ensure = [&](const vector<State>& v) {
        for (auto& s : v)
            visited.insert_raw(s.key);
    };
    ensure(run.frontier);
    ensure(run.open_parents);
    ensure(run.open_children);
    for (auto& v : run.phase_boundaries)
        ensure(v);
    info = Json(Json::Object{});
    info["mode"] = "resume_same_input";
    info["checkpoint_status"] = run.status;
    info["restored_solution_count"] = (int64_t)run.solutions.size();
    info["restored_visited_key_count"] = (int64_t)keys.size();
    info["restored_phase_boundary_states"] = Json(Json::Array{});
    for (int p = 0; p < 3; ++p)
        info["restored_phase_boundary_states"].push_back((int64_t)run.phase_boundaries[p].size());
    return cfg;
}
// Standard finite-candidate beam-search mode. The CLI runner has already
// parsed the input and checked cross-mode option compatibility.
int run_standard_search(Problem& pb, const CliOptions& opts, const std::string& checkpointPath) {
    const std::string outdir = opts.output;
    SearchConfig cfg = pb.cfg;
    apply_runtime_overrides(cfg, opts);
    Stats stats;
    VisitedRegistry visited;
    SearchRunState run;
    Json resumeInfo(Json::Object{});
    bool runSearch = true;
    if (!opts.resume.empty()) {
        Json cj = parse_json_file(opts.resume);
        require_checkpoint_schema(cj);
        string fullHash = cj.at("full_input_hash").s();
        string fixedHash = cj.at("fixed_input_hash").s();
        bool fullMatch = fullHash == pb.full_hash;
        bool fixedMatch = fixedHash == pb.fixed_hash;
        if (fullMatch) {
            cfg = restore_full_checkpoint(cj, pb, opts, visited, stats, run, resumeInfo);
            bool completeAtLoad = run.search_complete && run.frontier.empty() && !run.open_active;
            bool exhaustedAtLoad = run.frontier_exhausted && run.frontier.empty() && !run.open_active;
            runSearch = !(completeAtLoad || exhaustedAtLoad);
            if (!runSearch)
                resumeInfo["note"] =
                    completeAtLoad
                        ? "Checkpoint frontier was already exhausted; no re-expansion was performed."
                        : "Checkpoint beam/probe frontier was already exhausted with incomplete coverage; no re-expansion was performed.";
        } else {
            string why;
            if (!fixedMatch)
                why =
                    "fixed/public-phase input hash differs; a checkpoint cannot be reused after geometry or fixed-constraint changes";
            else
                why = "full input hash differs; start a new search for changed input";
            throw runtime_error("CHECKPOINT_INPUT_MISMATCH: " + why);
        }
    } else {
        State st = make_start_state(pb);
        if (!visited.try_register(st.key, st.hash))
            throw runtime_error("INTERNAL: start state not unique");
        stats.uniqueStates.store(1);
        run.accumulated_time_sec = 0;
        run.frontier.push_back(st);
        if (st.phase >= 0 && st.phase < 3)
            run.phase_boundaries[(size_t)st.phase].push_back(st);
        resumeInfo["mode"] = "fresh";
        resumeInfo["note"] = "No checkpoint loaded; a new state graph search was started.";
    }
    if (runSearch) {
        SearchBudget budget(cfg.time_budget_sec, cfg.max_expansions);
        run_search(pb, cfg, budget, visited, stats, run, checkpointPath, !opts.no_checkpoint);
        run.accumulated_time_sec += budget.elapsed();
    }
    update_final_peak(run, visited, stats);
    Json result = make_result_json(pb, cfg, stats, run, run.accumulated_time_sec, checkpointPath, resumeInfo);
    write_text_atomic((fs::path(outdir) / "result.json").string(), json_dump(result, 2));
    Json loc(Json::Object{});
    loc["schema"] = "cavity-packer-local-states/v1";
    loc["local_states"] = result["local_states"];
    loc["statistics"] = result["statistics"];
    write_text_atomic((fs::path(outdir) / "local_states.json").string(), json_dump(loc, 2));
    write_human_summary(pb, cfg, stats, run, run.accumulated_time_sec, outdir, checkpointPath, resumeInfo);
    if (cfg.produce_scad)
        write_scad_outputs(pb, run, outdir);
    else
        publish_scad(outdir, {});
    cout << "status=" << run.status << "\n";
    cout << "complete_schemes_found=" << run.solutions.size() << "\n";
    cout << "unique_states=" << stats.uniqueStates.load() << " duplicate_hits=" << stats.duplicateHits.load()
         << "\n";
    cout << "runtime_sec=" << fixed << setprecision(3) << run.accumulated_time_sec << "\n";
    cout << "result=" << (fs::path(outdir) / "result.json").string() << "\n";
    cout << "summary=" << (fs::path(outdir) / "summary.txt").string() << "\n";
    if (!checkpointPath.empty())
        cout << "checkpoint=" << checkpointPath << "\n";
    if (cfg.produce_scad)
        cout << "preview=" << (fs::path(outdir) / "preview.scad").string() << "\n";
    return 0;
}
