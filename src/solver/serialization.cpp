// JSON result, state and checkpoint serialization.
#include "serialization.hpp"

#include "core/hash.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

using namespace std;

bool verify_solution(const Problem& problem, const vector<Placement>& witness, const SearchConfig& config,
                     Solution& solution, string& why);

static Json placement_to_json(const Problem& pb, const Placement& p, bool detailed) {
    Json j(Json::Object{});
    j["type_id"] = pb.parts[p.type].id;
    j["version_id"] = pb.parts[p.type].versions[p.version].shape.version_id;
    j["orientation_index"] = p.orient;
    if (detailed) {
        const auto& o = oriented_of(pb, p);
        j["position_mm"] = Json(Json::Array{um2mm(p.x_um), um2mm(p.y_um), um2mm(p.z_um)});
        j["oriented_bbox_mm"] = Json(Json::Array{o.bboxW, o.bboxD, o.height});
        Json m(Json::Array{});
        for (double v : o.transform)
            m.push_back(v);
        j["local_to_oriented_affine_row_major"] = m;
        Json g(Json::Array{});
        for (auto& q : o.footprint.outer)
            g.push_back(Json(Json::Array{q.x, q.y}));
        j["oriented_outer_polygon"] = g;
        if (!o.footprint.holes.empty()) {
            Json hs(Json::Array{});
            for (auto& h : o.footprint.holes) {
                Json hh(Json::Array{});
                for (auto& q : h)
                    hh.push_back(Json(Json::Array{q.x, q.y}));
                hs.push_back(hh);
            }
            j["oriented_holes"] = hs;
        }
    } else {
        j["x_um"] = (int64_t)p.x_um;
        j["y_um"] = (int64_t)p.y_um;
        j["z_um"] = (int64_t)p.z_um;
    }
    return j;
}
static bool placement_from_json(const Problem& pb, const Json& j, Placement& p, string& why) {
    string tid = j.at("type_id").s();
    if (tid.empty()) {
        why = "placement missing type_id";
        return false;
    }
    int ti = -1;
    for (size_t i = 0; i < pb.parts.size(); ++i)
        if (pb.parts[i].id == tid) {
            ti = (int)i;
            break;
        }
    if (ti < 0) {
        why = "unknown type_id in checkpoint/result: " + tid;
        return false;
    }
    string vid = j.at("version_id").s();
    int vi = -1;
    for (size_t i = 0; i < pb.parts[ti].versions.size(); ++i)
        if (pb.parts[ti].versions[i].shape.version_id == vid) {
            vi = (int)i;
            break;
        }
    if (vi < 0) {
        why = "unknown version_id '" + vid + "' for part " + tid;
        return false;
    }
    int oi = (int)llround(j.at("orientation_index").n(-1));
    if (oi < 0 || oi >= (int)pb.parts[ti].versions[vi].orientations.size()) {
        why = "invalid orientation_index";
        return false;
    }
    int64_t xu = 0, yu = 0, zu = 0;
    if (j.has("x_um")) {
        xu = (int64_t)llround(j.at("x_um").n());
        yu = (int64_t)llround(j.at("y_um").n());
        zu = (int64_t)llround(j.at("z_um").n());
    } else if (j.at("position_mm").is_arr() && j.at("position_mm").a().size() == 3) {
        xu = mm2um(j.at("position_mm")[0].n());
        yu = mm2um(j.at("position_mm")[1].n());
        zu = mm2um(j.at("position_mm")[2].n());
    } else {
        why = "placement missing position";
        return false;
    }
    p = {ti, vi, oi, xu, yu, zu};
    return true;
}
vector<Placement> parse_placements(const Problem& pb, const Json& arr, string& why) {
    vector<Placement> out;
    if (!arr.is_arr()) {
        why = "expected placement array";
        return out;
    }
    for (auto& j : arr.a()) {
        Placement p;
        if (!placement_from_json(pb, j, p, why))
            return {};
        out.push_back(p);
    }
    return out;
}

Json state_to_json(const Problem& pb, const State& s, bool detailed) {
    Json j(Json::Object{});
    j["phase"] = s.phase;
    j["placed_count"] = (int64_t)s.placements.size();
    j["max_top_mm"] = s.max_top;
    j["placed_volume_mm3"] = s.placed_volume;
    Json ps(Json::Array{});
    for (auto& p : s.placements)
        ps.push_back(placement_to_json(pb, p, detailed));
    j["placements"] = ps;
    Json ws(Json::Array{});
    for (auto& p : s.witness)
        ws.push_back(placement_to_json(pb, p, detailed));
    j["witness"] = ws;
    return j;
}
bool state_from_json(const Problem& pb, const Json& j, State& s, string& why) {
    if (!j.at("placements").is_arr()) {
        why = "state missing placements";
        return false;
    }
    string e;
    auto placements = parse_placements(pb, j.at("placements"), e);
    if (!e.empty()) {
        why = e;
        return false;
    }
    vector<Placement> witness;
    if (j.at("witness").is_arr()) {
        witness = parse_placements(pb, j.at("witness"), e);
        if (!e.empty()) {
            why = e;
            return false;
        }
    }
    if (witness.size() != placements.size()) {
        why = "state witness and placements have different sizes";
        return false;
    }
    s = state_from_witness(pb, placements);
    // Reorder state.witness to match the stored insertion order.
    vector<char> used(placements.size(), 0);
    vector<Placement> w2;
    for (auto& w : witness) {
        bool found = false;
        for (size_t i = 0; i < s.placements.size(); ++i)
            if (!used[i] && s.placements[i] == w) {
                used[i] = 1;
                w2.push_back(s.placements[i]);
                found = true;
                break;
            }
        if (!found) {
            why = "witness placement not found in canonical placement set";
            return false;
        }
    }
    s.witness = move(w2);
    return true;
}
Json solution_to_json(const Problem& pb, const Solution& sol, int index) {
    Json j(Json::Object{});
    j["solution_id"] = index;
    j["total_height_mm"] = sol.total_height;
    j["lid_height_mm"] = sol.lid_height;
    j["validation"] = sol.validation;
    j["selected_adjustable_versions"] = sol.selected_versions;
    Json ps(Json::Array{});
    for (auto& p : sol.witness)
        ps.push_back(placement_to_json(pb, p, true));
    j["placements_in_valid_insertion_order"] = ps;
    return j;
}
bool solution_from_json(const Problem& pb, const Json& j, const SearchConfig& cfg, Solution& sol,
                        string& why) {
    if (!j.at("placements_in_valid_insertion_order").is_arr()) {
        why = "solution missing placement order";
        return false;
    }
    vector<Placement> w = parse_placements(pb, j.at("placements_in_valid_insertion_order"), why);
    if (!why.empty())
        return false;
    Solution s;
    if (!verify_solution(pb, w, cfg, s, why))
        return false;
    State st = state_from_witness(pb, w);
    s.key = st.key;
    sol = move(s);
    return true;
}
Json config_to_json(const SearchConfig& c) {
    Json j = c.extra;
    j["threads"] = c.threads;
    j["time_budget_sec"] = c.time_budget_sec;
    j["beam_width"] = (int64_t)c.beam_width;
    j["max_candidates_per_state"] = (int64_t)c.max_candidates_per_state;
    j["probe_candidates"] = (int64_t)c.probe_candidates;
    j["probe_shortlist"] = (int64_t)c.probe_shortlist;
    j["probe_attempt_budget"] = (int64_t)c.probe_attempt_budget;
    j["expansion_attempt_budget"] = (int64_t)c.expansion_attempt_budget;
    j["multi_type_branch"] = c.multi_type_branch;
    j["max_type_branches"] = (int64_t)c.max_type_branches;
    j["max_expansions"] = (int64_t)c.max_expansions;
    j["max_local_states"] = (int64_t)c.max_local_states;
    j["sample_step_mm"] = c.sample_step_mm;
    j["contact_tol_mm"] = c.contact_tol_mm;
    j["collision_eps_mm"] = c.collision_eps_mm;
    j["point_distinct_eps_mm"] = c.point_distinct_eps_mm;
    j["memory_budget_mb"] = (int64_t)c.memory_budget_mb;
    j["checkpoint_every_layers"] = (int64_t)c.checkpoint_every_layers;
    j["max_states_per_height_bucket"] = (int64_t)c.max_states_per_height_bucket;
    j["produce_scad"] = c.produce_scad;
    j["seed"] = (int64_t)c.seed;
    j["retry_on_exhaustion"] = c.retry_on_exhaustion;
    j["retry_restart_from_root"] = c.retry_restart_from_root;
    j["retry_limit"] = (int64_t)c.retry_limit;
    j["retry_scale"] = c.retry_scale;
    return j;
}
Json dead_end_to_json(const DeadEndRecord& r) {
    Json j(Json::Object{});
    j["depth"] = (int64_t)r.depth;
    j["phase"] = r.phase;
    j["state_key_base64"] = r.state_key_b64;
    j["reason"] = r.reason;
    Json ps(Json::Array{});
    for (auto& x : r.placements)
        ps.push_back(x);
    j["placements"] = ps;
    Json ts(Json::Array{});
    for (auto& x : r.remaining_types) {
        Json t(Json::Object{});
        t["type_id"] = x.type_id;
        t["remaining"] = x.remaining;
        t["static_fit_orientation_count"] = (int64_t)x.static_fit_orientation_count;
        t["placeable_version_count"] = (int64_t)x.placeable_version_count;
        t["probed"] = x.probed;
        t["static_unfit"] = x.static_unfit;
        t["attempts"] = (int64_t)x.attempts;
        t["accepted"] = (int64_t)x.accepted;
        t["generated_candidates"] = (int64_t)x.generated_candidates;
        t["bounds_rejects"] = (int64_t)x.bounds_rejects;
        t["height_rejects"] = (int64_t)x.height_rejects;
        t["collision_rejects"] = (int64_t)x.collision_rejects;
        t["contact_rejects"] = (int64_t)x.contact_rejects;
        t["groups"] = (int64_t)x.groups;
        t["groups_attempted"] = (int64_t)x.groups_attempted;
        t["groups_exhausted"] = (int64_t)x.groups_exhausted;
        t["groups_no_accept"] = (int64_t)x.groups_no_accept;
        t["groups_budget_uncovered"] = (int64_t)x.groups_budget_uncovered;
        t["groups_plan_empty"] = (int64_t)x.groups_plan_empty;
        t["canceled"] = x.canceled;
        t["truncated"] = x.truncated;
        t["target_reached"] = x.target_reached;
        t["all_exhausted"] = x.all_exhausted;
        Json gs(Json::Array{});
        for (auto& g : x.group_details) {
            Json q(Json::Object{});
            q["version_index"] = g.version;
            q["orientation_index"] = g.orient;
            q["attempts"] = (int64_t)g.attempts;
            q["accepted"] = (int64_t)g.accepted;
            q["z_exact_generated"] = (int64_t)g.z_exact_generated;
            q["z_sample_generated"] = (int64_t)g.z_sample_generated;
            q["xy_generated"] = (int64_t)g.xy_generated;
            q["bounds_rejects"] = (int64_t)g.bounds_rejects;
            q["height_rejects"] = (int64_t)g.height_rejects;
            q["collision_rejects"] = (int64_t)g.collision_rejects;
            q["contact_rejects"] = (int64_t)g.contact_rejects;
            q["initialized"] = g.initialized;
            q["exhausted"] = g.exhausted;
            q["plan_empty"] = g.plan_empty;
            q["no_accept"] = g.no_accept;
            q["truncated"] = g.truncated;
            q["budget_uncovered"] = g.budget_uncovered;
            gs.push_back(move(q));
        }
        t["group_details"] = gs;
        ts.push_back(move(t));
    }
    j["remaining_types"] = ts;
    return j;
}
static DeadEndRecord dead_end_from_json(const Json& j) {
    auto getnum = [](const Json& o, const char* key) -> double {
        return o.has(key) ? o.at(key).n(0) : 0.0;
    };
    auto getbool = [](const Json& o, const char* key) -> bool {
        return o.has(key) && o.at(key).b(false);
    };
    DeadEndRecord r;
    r.depth = (size_t)max(0.0, getnum(j, "depth"));
    r.phase = (int)llround(getnum(j, "phase"));
    r.state_key_b64 = j.at("state_key_base64").s();
    r.reason = j.at("reason").s();
    if (j.at("placements").is_arr())
        for (auto& x : j.at("placements").a())
            if (x.is_str())
                r.placements.push_back(x.s());
    if (j.at("remaining_types").is_arr())
        for (auto& x : j.at("remaining_types").a()) {
            DeadEndTypeInfo t;
            t.type_id = x.at("type_id").s();
            t.remaining = (int)llround(getnum(x, "remaining"));
            t.static_fit_orientation_count = (size_t)max(0.0, getnum(x, "static_fit_orientation_count"));
            t.placeable_version_count = (size_t)max(0.0, getnum(x, "placeable_version_count"));
            t.probed = getbool(x, "probed");
            t.static_unfit = getbool(x, "static_unfit");
            t.attempts = (size_t)max(0.0, getnum(x, "attempts"));
            t.accepted = (size_t)max(0.0, getnum(x, "accepted"));
            t.generated_candidates = (size_t)max(0.0, getnum(x, "generated_candidates"));
            t.bounds_rejects = (size_t)max(0.0, getnum(x, "bounds_rejects"));
            t.height_rejects = (size_t)max(0.0, getnum(x, "height_rejects"));
            t.collision_rejects = (size_t)max(0.0, getnum(x, "collision_rejects"));
            t.contact_rejects = (size_t)max(0.0, getnum(x, "contact_rejects"));
            t.groups = (size_t)max(0.0, getnum(x, "groups"));
            t.groups_attempted = (size_t)max(0.0, getnum(x, "groups_attempted"));
            t.groups_exhausted = (size_t)max(0.0, getnum(x, "groups_exhausted"));
            t.groups_no_accept = (size_t)max(0.0, getnum(x, "groups_no_accept"));
            t.groups_budget_uncovered = (size_t)max(0.0, getnum(x, "groups_budget_uncovered"));
            t.groups_plan_empty = (size_t)max(0.0, getnum(x, "groups_plan_empty"));
            t.canceled = getbool(x, "canceled");
            t.truncated = getbool(x, "truncated");
            t.target_reached = getbool(x, "target_reached");
            t.all_exhausted = getbool(x, "all_exhausted");
            if (x.has("group_details") && x.at("group_details").is_arr())
                for (auto& q : x.at("group_details").a()) {
                    DeadEndGroupInfo g;
                    g.version = (int)llround(getnum(q, "version_index"));
                    g.orient = (int)llround(getnum(q, "orientation_index"));
                    g.attempts = (size_t)max(0.0, getnum(q, "attempts"));
                    g.accepted = (size_t)max(0.0, getnum(q, "accepted"));
                    g.z_exact_generated = (size_t)max(0.0, getnum(q, "z_exact_generated"));
                    g.z_sample_generated = (size_t)max(0.0, getnum(q, "z_sample_generated"));
                    g.xy_generated = (size_t)max(0.0, getnum(q, "xy_generated"));
                    g.bounds_rejects = (size_t)max(0.0, getnum(q, "bounds_rejects"));
                    g.height_rejects = (size_t)max(0.0, getnum(q, "height_rejects"));
                    g.collision_rejects = (size_t)max(0.0, getnum(q, "collision_rejects"));
                    g.contact_rejects = (size_t)max(0.0, getnum(q, "contact_rejects"));
                    g.initialized = getbool(q, "initialized");
                    g.exhausted = getbool(q, "exhausted");
                    g.plan_empty = getbool(q, "plan_empty");
                    g.no_accept = getbool(q, "no_accept");
                    g.truncated = getbool(q, "truncated");
                    g.budget_uncovered = getbool(q, "budget_uncovered");
                    t.group_details.push_back(move(g));
                }
            r.remaining_types.push_back(move(t));
        }
    return r;
}
Json stats_to_json(const Stats& s) {
    Json j(Json::Object{});
    j["nodes_expanded"] = (int64_t)s.nodesExpanded.load();
    j["expansion_calls"] = (int64_t)s.expansionCalls.load();
    j["unique_states"] = (int64_t)s.uniqueStates.load();
    j["duplicate_hits"] = (int64_t)s.duplicateHits.load();
    j["collision_rejects"] = (int64_t)s.collisionRejects.load();
    j["contact_rejects"] = (int64_t)s.contactRejects.load();
    j["bounds_rejects"] = (int64_t)s.boundsRejects.load();
    j["height_rejects"] = (int64_t)s.heightRejects.load();
    j["candidate_attempts"] = (int64_t)s.candidateAttempts.load();
    j["candidates_accepted"] = (int64_t)s.candidatesAccepted.load();
    j["candidate_truncations"] = (int64_t)s.candidateTruncations.load();
    j["beam_discards"] = (int64_t)s.beamDiscards.load();
    j["probe_attempts"] = (int64_t)s.probeAttempts.load();
    j["probe_accepted"] = (int64_t)s.probeAccepted.load();
    j["probe_generation_calls"] = (int64_t)s.probeGenerationCalls.load();
    j["full_generation_calls"] = (int64_t)s.fullGenerationCalls.load();
    j["generated_children"] = (int64_t)s.generatedChildren.load();
    j["probe_shortlist_calls"] = (int64_t)s.probeShortlistCalls.load();
    j["probe_types_skipped_by_shortlist"] = (int64_t)s.probeTypesSkippedByShortlist.load();
    j["probe_types_static_unfit"] = (int64_t)s.probeTypesStaticUnfit.load();
    j["reused_probe_attempts_for_expansion"] = (int64_t)s.reusedProbeAttempts.load();
    j["reused_probe_candidates_for_expansion"] = (int64_t)s.reusedProbeCandidates.load();
    j["continuation_attempts_for_expansion"] = (int64_t)s.continuationAttempts.load();
    j["continuation_accepted_for_expansion"] = (int64_t)s.continuationAccepted.load();
    j["type_branches_selected"] = (int64_t)s.typeBranchesSelected.load();
    j["solution_candidates"] = (int64_t)s.solutionCandidates.load();
    j["solution_verification_failures"] = (int64_t)s.solutionVerificationFailures.load();
    j["total_candidate_attempts_including_probe"] =
        (int64_t)(s.candidateAttempts.load() + s.probeAttempts.load() + s.continuationAttempts.load());
    j["total_accepted_candidates_including_probe"] =
        (int64_t)(s.candidatesAccepted.load() + s.probeAccepted.load() + s.continuationAccepted.load());
    j["peak_frontier"] = (int64_t)s.peakFrontier.load();
    j["peak_memory_bytes"] = (int64_t)s.peakMemoryBytes.load();
    j["canceled_expansions"] = (int64_t)s.canceledExpansions.load();
    j["coverage_incomplete_failures"] = (int64_t)s.coverageIncompleteFailures.load();
    j["max_placed_count"] = (int64_t)s.maxPlacedCount.load();
    {
        lock_guard<mutex> lk(s.detailMutex);
        auto toJsonMap = [&](const auto& m) {
            Json o(Json::Object{});
            for (auto& [k, v] : m)
                o[to_string(k)] = (int64_t)v;
            return o;
        };
        j["expanded_by_depth"] = toJsonMap(s.expandedByDepth);
        j["expanded_by_phase"] = toJsonMap(s.expandedByPhase);
        j["expanded_by_type_index"] = toJsonMap(s.expandedByType);
        j["candidate_truncations_by_type_index"] = toJsonMap(s.truncationsByType);
        j["probe_truncations_by_type_index"] = toJsonMap(s.probeTruncationsByType);
        j["candidate_attempts_by_type_index"] = toJsonMap(s.attemptsByType);
        j["candidate_accepts_by_type_index"] = toJsonMap(s.acceptedByType);
        auto toJsonStringMap = [&](const auto& m) {
            Json o(Json::Object{});
            for (auto& [k, v] : m)
                o[k] = (int64_t)v;
            return o;
        };
        j["candidate_attempts_by_version_orientation"] = toJsonStringMap(s.orientationAttempts);
        j["candidate_accepts_by_version_orientation"] = toJsonStringMap(s.orientationAccepted);
        j["candidate_truncations_by_version_orientation"] = toJsonStringMap(s.orientationTruncations);
        j["orientation_budget_uncovered"] = toJsonStringMap(s.orientationBudgetUncovered);
        j["orientation_exhausted_no_accept"] = toJsonStringMap(s.orientationExhaustedNoAccept);
        j["xy_source_attempts"] = toJsonStringMap(s.xySourceAttempts);
        j["xy_source_generated"] = toJsonStringMap(s.xySourceGenerated);
        j["xy_source_truncated"] = toJsonStringMap(s.xySourceTruncated);
        Json de(Json::Array{});
        for (auto& r : s.deadEnds)
            de.push_back(dead_end_to_json(r));
        j["dead_ends"] = de;
        Json ls(Json::Array{});
        for (auto& x : s.layerStats) {
            Json q(Json::Object{});
            q["layer_index"] = (int64_t)x.layer_index;
            q["parent_depth"] = x.parent_depth;
            q["phase"] = x.phase;
            q["parents"] = (int64_t)x.parents;
            q["children_generated"] = (int64_t)x.children_generated;
            q["pending_parents"] = (int64_t)x.pending_parents;
            q["open_children"] = (int64_t)x.open_children;
            q["expanded_nodes_delta"] = (int64_t)x.expanded_nodes_delta;
            q["beam_input"] = (int64_t)x.beam_input;
            q["beam_kept"] = (int64_t)x.beam_kept;
            q["beam_discards"] = (int64_t)x.beam_discards;
            q["layer_completed"] = x.layer_completed;
            q["start_elapsed_sec"] = x.start_elapsed_sec;
            q["wall_sec"] = x.wall_sec;
            ls.push_back(move(q));
        }
        j["layer_stats"] = ls;
    }
    j["contact_fast_calls"] = (int64_t)s.contactFastCalls.load();
    j["contact_fast_early_success"] = (int64_t)s.contactFastEarlySuccess.load();
    j["contact_fast_fallbacks"] = (int64_t)s.contactFastFallbacks.load();
    j["z_exact_attempts"] = (int64_t)s.zExactAttempts.load();
    j["z_sample_attempts"] = (int64_t)s.zSampleAttempts.load();
    j["z_exact_generated"] = (int64_t)s.zExactGenerated.load();
    j["z_sample_generated"] = (int64_t)s.zSampleGenerated.load();
    Json tb(Json::Object{});
    auto ns2s = [](uint64_t ns) {
        return (double)ns / 1e9;
    };
    tb["candidate_generation_full_sec"] = ns2s(s.candidateGenNs.load());
    tb["candidate_generation_probe_sec"] = ns2s(s.probeGenNs.load());
    tb["candidate_generation_continuation_sec"] = ns2s(s.continuationGenNs.load());
    tb["collision_subset_sec"] = ns2s(s.collisionNs.load());
    tb["contact_subset_sec"] = ns2s(s.contactNs.load());
    tb["state_key_sec"] = ns2s(s.stateKeyNs.load());
    tb["dedup_registry_sec"] = ns2s(s.dedupNs.load());
    tb["beam_selection_sec"] = ns2s(s.beamSelectionNs.load());
    tb["checkpoint_io_sec"] = ns2s(s.checkpointIoNs.load());
    tb["note"] =
        "Values are aggregate worker work time summed across threads; they may exceed wall runtime (statistics.runtime_sec). candidate_generation_full/probe/continuation are separate generation phases. collision_subset_sec and contact_subset_sec are already included inside those phase times and must not be added again.";
    j["time_breakdown_sec"] = tb;
    return j;
}
void load_stats(const Json& j, Stats& s) {
    auto g = [&](const char* k) {
        return (size_t)max(0.0, (j.has(k) ? j.at(k).n(0) : 0.0));
    };
    s.nodesExpanded.store(g("nodes_expanded"));
    s.expansionCalls.store(g("expansion_calls"));
    s.uniqueStates.store(g("unique_states"));
    s.duplicateHits.store(g("duplicate_hits"));
    s.collisionRejects.store(g("collision_rejects"));
    s.contactRejects.store(g("contact_rejects"));
    s.boundsRejects.store(g("bounds_rejects"));
    s.heightRejects.store(g("height_rejects"));
    s.candidateAttempts.store(g("candidate_attempts"));
    s.candidatesAccepted.store(g("candidates_accepted"));
    s.candidateTruncations.store(g("candidate_truncations"));
    s.beamDiscards.store(g("beam_discards"));
    s.probeAttempts.store(g("probe_attempts"));
    s.probeAccepted.store(g("probe_accepted"));
    s.probeGenerationCalls.store(g("probe_generation_calls"));
    s.fullGenerationCalls.store(g("full_generation_calls"));
    s.generatedChildren.store(g("generated_children"));
    s.probeShortlistCalls.store(g("probe_shortlist_calls"));
    s.probeTypesSkippedByShortlist.store(g("probe_types_skipped_by_shortlist"));
    s.probeTypesStaticUnfit.store(g("probe_types_static_unfit"));
    s.reusedProbeAttempts.store(g("reused_probe_attempts_for_expansion"));
    s.reusedProbeCandidates.store(g("reused_probe_candidates_for_expansion"));
    s.continuationAttempts.store(g("continuation_attempts_for_expansion"));
    s.continuationAccepted.store(g("continuation_accepted_for_expansion"));
    s.typeBranchesSelected.store(g("type_branches_selected"));
    s.solutionCandidates.store(g("solution_candidates"));
    s.solutionVerificationFailures.store(g("solution_verification_failures"));
    s.peakFrontier.store(g("peak_frontier"));
    s.peakMemoryBytes.store(g("peak_memory_bytes"));
    s.canceledExpansions.store(g("canceled_expansions"));
    s.coverageIncompleteFailures.store(g("coverage_incomplete_failures"));
    s.maxPlacedCount.store(g("max_placed_count"));
    auto loadMap = [&](const char* k, auto& m) {
        m.clear();
        if (j.at(k).is_obj())
            for (auto& [kk, v] : j.at(k).o())
                m[(long long)stoll(kk)] = (size_t)max(0.0, v.n(0));
    };
    {
        lock_guard<mutex> lk(s.detailMutex);
        loadMap("expanded_by_depth", s.expandedByDepth);
        loadMap("expanded_by_phase", s.expandedByPhase);
        loadMap("expanded_by_type_index", s.expandedByType);
        loadMap("candidate_truncations_by_type_index", s.truncationsByType);
        loadMap("probe_truncations_by_type_index", s.probeTruncationsByType);
        loadMap("candidate_attempts_by_type_index", s.attemptsByType);
        loadMap("candidate_accepts_by_type_index", s.acceptedByType);
        auto loadStringMap = [&](const char* k, auto& m) {
            m.clear();
            if (j.at(k).is_obj())
                for (auto& [kk, v] : j.at(k).o())
                    m[kk] = (size_t)max(0.0, v.n(0));
        };
        loadStringMap("candidate_attempts_by_version_orientation", s.orientationAttempts);
        loadStringMap("candidate_accepts_by_version_orientation", s.orientationAccepted);
        loadStringMap("candidate_truncations_by_version_orientation", s.orientationTruncations);
        loadStringMap("orientation_budget_uncovered", s.orientationBudgetUncovered);
        loadStringMap("orientation_exhausted_no_accept", s.orientationExhaustedNoAccept);
        loadStringMap("xy_source_attempts", s.xySourceAttempts);
        loadStringMap("xy_source_generated", s.xySourceGenerated);
        loadStringMap("xy_source_truncated", s.xySourceTruncated);
        s.deadEnds.clear();
        if (j.at("dead_ends").is_arr())
            for (auto& x : j.at("dead_ends").a())
                s.deadEnds.push_back(dead_end_from_json(x));
        s.layerStats.clear();
        if (j.has("layer_stats") && j.at("layer_stats").is_arr())
            for (auto& x : j.at("layer_stats").a()) {
                LayerRunStat q;
                q.layer_index = (size_t)max(0.0, x.at("layer_index").n(0));
                q.parent_depth = (int)llround(x.at("parent_depth").n(0));
                q.phase = (int)llround(x.at("phase").n(0));
                q.parents = (size_t)max(0.0, x.at("parents").n(0));
                q.children_generated = (size_t)max(0.0, x.at("children_generated").n(0));
                q.pending_parents = (size_t)max(0.0, x.at("pending_parents").n(0));
                q.open_children = (size_t)max(0.0, x.at("open_children").n(0));
                q.expanded_nodes_delta = (size_t)max(0.0, x.at("expanded_nodes_delta").n(0));
                q.beam_input = (size_t)max(0.0, x.at("beam_input").n(0));
                q.beam_kept = (size_t)max(0.0, x.at("beam_kept").n(0));
                q.beam_discards = (size_t)max(0.0, x.at("beam_discards").n(0));
                q.layer_completed = x.at("layer_completed").b(false);
                q.start_elapsed_sec = x.at("start_elapsed_sec").n(0);
                q.wall_sec = x.at("wall_sec").n(0);
                s.layerStats.push_back(move(q));
            }
    }
    s.contactFastCalls.store(g("contact_fast_calls"));
    s.contactFastEarlySuccess.store(g("contact_fast_early_success"));
    s.contactFastFallbacks.store(g("contact_fast_fallbacks"));
    s.zExactAttempts.store(g("z_exact_attempts"));
    s.zSampleAttempts.store(g("z_sample_attempts"));
    s.zExactGenerated.store(g("z_exact_generated"));
    s.zSampleGenerated.store(g("z_sample_generated"));
    if (j.at("time_breakdown_sec").is_obj()) {
        auto& tb = j.at("time_breakdown_sec");
        auto sec = [&](const char* k) {
            return (uint64_t)max(0.0, tb.at(k).n(0) * 1e9);
        };
        s.candidateGenNs.store(sec("candidate_generation_full_sec"));
        s.probeGenNs.store(sec("candidate_generation_probe_sec"));
        s.continuationGenNs.store(sec("candidate_generation_continuation_sec"));
        s.collisionNs.store(sec("collision_subset_sec"));
        s.contactNs.store(sec("contact_subset_sec"));
        s.stateKeyNs.store(sec("state_key_sec"));
        s.dedupNs.store(sec("dedup_registry_sec"));
        s.beamSelectionNs.store(sec("beam_selection_sec"));
        s.checkpointIoNs.store(sec("checkpoint_io_sec"));
    }
}

static string encode_visited_bytes(VisitedRegistry& reg) {
    auto keys = reg.all_keys();
    string blob;
    for (auto& k : keys) {
        uint32_t n = (uint32_t)k.size();
        blob += pack_i32((int32_t)n);
        blob += k;
    }
    return base64_encode(blob);
}
bool decode_visited_bytes(const string& b64, vector<string>& keys, string& why) {
    string blob = base64_decode(b64);
    keys.clear();
    size_t p = 0;
    while (p < blob.size()) {
        if (p + 4 > blob.size()) {
            why = "truncated visited-key blob";
            return false;
        }
        uint32_t n = 0;
        for (int i = 0; i < 4; ++i)
            n |= (uint32_t)(unsigned char)blob[p + i] << (8 * i);
        p += 4;
        if (p + n > blob.size()) {
            why = "truncated visited-key payload";
            return false;
        }
        keys.push_back(blob.substr(p, n));
        p += n;
    }
    return true;
}

void save_checkpoint_file(const string& fn, const Problem& pb, const SearchConfig& cfg, const Stats& stats,
                          VisitedRegistry& registry, const SearchRunState& run, double run_elapsed_sec) {
    if (fn.empty())
        return;
    Json j(Json::Object{});
    j["schema"] = "cavity-packer-checkpoint/v1";
    j["candidate_policy_version"] = CANDIDATE_POLICY_VERSION;
    j["input_version"] = pb.input_version;
    j["constraints_version"] = pb.full_hash;
    j["full_input_hash"] = pb.full_hash;
    j["fixed_input_hash"] = pb.fixed_hash;
    j["input_path"] = pb.source_path;
    j["saved_unix_time"] =
        (double)chrono::duration<double>(chrono::system_clock::now().time_since_epoch()).count();
    j["search_time_sec"] = run.accumulated_time_sec + run_elapsed_sec;
    if (run.first_solution_sec >= 0)
        j["first_solution_sec"] = run.first_solution_sec;
    j["search_status"] = run.status;
    j["search_complete"] = run.search_complete;
    j["frontier_exhausted"] = run.frontier_exhausted;
    j["coverage_incomplete"] = run.coverage_incomplete;
    j["retry_rounds"] = (int64_t)run.retry_rounds;
    j["config"] = config_to_json(cfg);
    j["statistics"] = stats_to_json(stats);
    j["seed"] = (int64_t)cfg.seed;
    Json sols(Json::Array{});
    int idx = 1;
    for (auto& s : run.solutions)
        sols.push_back(solution_to_json(pb, s, idx++));
    j["solutions"] = sols;
    Json loc(Json::Array{});
    for (auto& s : run.local_states)
        loc.push_back(state_to_json(pb, s, false));
    j["local_states"] = loc;
    Json pbs(Json::Array{});
    for (int p = 0; p < 3; ++p) {
        if (run.phase_boundaries[p].empty())
            continue;
        Json e(Json::Object{});
        e["phase"] = p;
        Json ss(Json::Array{});
        for (auto& s : run.phase_boundaries[p])
            ss.push_back(state_to_json(pb, s, false));
        e["states"] = ss;
        pbs.push_back(e);
    }
    j["phase_boundaries"] = pbs;
    j["open_layer_active"] = run.open_active;
    if (run.open_active) {
        Json ps(Json::Array{});
        for (auto& s : run.open_parents)
            ps.push_back(state_to_json(pb, s, false));
        j["open_parents"] = ps;
        Json cs(Json::Array{});
        for (auto& s : run.open_children)
            cs.push_back(state_to_json(pb, s, false));
        j["open_children"] = cs;
    } else {
        Json fs(Json::Array{});
        for (auto& s : run.frontier)
            fs.push_back(state_to_json(pb, s, false));
        j["frontier"] = fs;
    }
    vector<string> keys = registry.all_keys();
    j["visited_key_count"] = (int64_t)keys.size();
    j["visited_keys_base64"] = encode_visited_bytes(registry);
    j["notes"] =
        "A checkpoint uses full canonical visited keys, phase-boundary state snapshots, and open-layer parents/children. No completed work is intentionally discarded.";
    write_text_atomic(fn, json_dump(j, 1));
}
vector<State> parse_state_array(const Problem& pb, const Json& arr, string& why) {
    vector<State> out;
    if (!arr.is_arr())
        return out;
    for (auto& j : arr.a()) {
        State s;
        if (!state_from_json(pb, j, s, why))
            return {};
        out.push_back(move(s));
    }
    return out;
}
