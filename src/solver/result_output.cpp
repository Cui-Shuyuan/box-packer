// Human-readable summaries, result JSON and OpenSCAD output.
#include "result_output.hpp"

#include "core/format.hpp"
#include "core/json.hpp"
#include "solver/runtime_config.hpp"
#include "solver/serialization.hpp"
#include "solver/state.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#if defined(__linux__)
#include <sys/resource.h>
#elif defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <psapi.h>
#endif

using namespace std;

static Json peak_memory_mib() {
#if defined(__linux__)
    rusage usage{};
    if (getrusage(RUSAGE_SELF, &usage) == 0)
        return usage.ru_maxrss / 1024.0;
#elif defined(_WIN32)
    PROCESS_MEMORY_COUNTERS counters{};
    if (GetProcessMemoryInfo(GetCurrentProcess(), &counters, sizeof(counters)))
        return counters.PeakWorkingSetSize / (1024.0 * 1024.0);
#endif
    return nullptr;
}

Json make_run_summary(const string& engine, const string& status, double elapsed, double first_solution,
                      size_t max_placed, size_t solutions, size_t best_id, double height, double lift) {
    return Json::Object{
        {"engine", engine},
        {"status", status},
        {"elapsed_sec", elapsed},
        {"first_solution_sec", solutions && first_solution >= 0 ? Json(first_solution) : Json(nullptr)},
        {"peak_memory_mib", peak_memory_mib()},
        {"max_placed", max_placed},
        {"solution_count", solutions},
        {"best_solution_id", solutions ? Json(best_id) : Json(nullptr)},
        {"height_mm", solutions ? Json(height) : Json(nullptr)},
        {"lid_lift_mm", solutions ? Json(max(0., lift)) : Json(nullptr)}};
}

void publish_scad(const string& dir, const string& scene) {
    const auto result = fs::path(dir) / "result.scad";
    const auto preview = fs::path(dir) / "preview.scad";
    if (scene.empty()) {
        for (const auto& path : {preview, result}) {
            if (!fs::is_regular_file(path))
                continue;
            ifstream input(path);
            string header, second;
            getline(input, header);
            getline(input, second);
            input.close();
            if (header.starts_with("// Direct-open cavity-packer layout preview.") ||
                (header.starts_with("Show = ") &&
                 second.starts_with("color([.6,.7,.85,.35]) translate([0,0,-.4]) cube(")))
                fs::remove(path);
        }
        return;
    }
    write_text_atomic(preview.string(), scene);
    write_text_atomic(result.string(), scene);
    cout << "scad=" << result.string() << "\n";
}

static size_t best_solution_index(const SearchRunState& run) {
    size_t best = 0;
    for (size_t i = 1; i < run.solutions.size(); ++i)
        if (run.solutions[i].total_height + 1e-9 < run.solutions[best].total_height)
            best = i;
    return best;
}

static string state_status_statement(const string& status, bool searchComplete, size_t nsol) {
    if (nsol > 0)
        return "Complete schemes were found by a heuristic search. They are geometrically validated candidates, not a global-optimality proof.";
    if (status == "heuristic_frontier_exhausted_incomplete_coverage")
        return "The configured beam/probe survivor frontier became empty after discarding or truncating states. Candidate coverage is incomplete; this is not a proof that no continuous 3D packing exists.";
    if (searchComplete)
        return "The configured finite search space/frontier was exhausted without finding a complete scheme. This is not a proof that no continuous 3D packing exists.";
    return "No complete scheme was found within this run's budget. This is not a statement that no solution exists.";
}
static string result_class_for(const string& status, bool searchComplete, size_t nsol) {
    if (nsol > 0)
        return "complete_schemes_found_heuristic";
    if (status == "heuristic_frontier_exhausted_incomplete_coverage")
        return "finite_frontier_exhausted_with_incomplete_coverage";
    if (searchComplete)
        return "finite_frontier_exhausted_no_complete_scheme";
    return "heuristic_incomplete";
}
Json make_result_json(const Problem& pb, const SearchConfig& cfg, const Stats& stats,
                      const SearchRunState& run, double runtime, const string& checkpointPath,
                      const Json& resumeInfo) {
    Json j(Json::Object{});
    j["schema"] = "cavity-packer-result/v1";
    j["candidate_policy_version"] = CANDIDATE_POLICY_VERSION;
    j["input_version"] = pb.input_version;
    j["input_path"] = pb.source_path;
    if (pb.raw_input.has("source"))
        j["source"] = pb.raw_input.at("source");
    j["ignored_types"] = Json(Json::Array{});
    for (auto& id : pb.ignored_type_ids)
        j["ignored_types"].push_back(id);
    if (pb.raw_input.has("inventory_coverage"))
        j["inventory_coverage"] = pb.raw_input.at("inventory_coverage");
    if (pb.raw_input.has("inventory_summary"))
        j["inventory_summary"] = pb.raw_input.at("inventory_summary");
    j["result_class"] = result_class_for(run.status, run.search_complete, run.solutions.size());
    j["search_status"] = run.status;
    j["search_complete_for_this_frontier"] = run.search_complete;
    j["frontier_exhausted_for_configured_beam"] = run.frontier_exhausted;
    j["coverage_incomplete"] = run.coverage_incomplete;
    j["disclaimer"] = state_status_statement(run.status, run.search_complete, run.solutions.size());
    j["box"] = Json(Json::Object{});
    j["box"]["inner_size_mm"] = Json(Json::Array{pb.boxL, pb.boxW, pb.boxH});
    j["box"]["top_allowance_mm"] = pb.max_lid_mm;
    j["box"]["absolute_top_z_mm"] = pb.zmax;
    j["box"]["lid_height_definition"] =
        "max(top Z over all placed parts) - box inner height; negative is allowed";
    j["contact_rule"] =
        "Each newly added part must have at least two distinguishable contact points on at least two distinct target boundary faces (box floor/walls or already placed parts). Box wall targets extend from the floor through the configured lid allowance. Same target face twice fails; the part's own face is not counted as a second target face. No virtual top face and no gravity.";
    j["candidate_generation"] =
        "Primary candidates are exact wall/face/edge alignments and finite 1 mm (configurable) samples for remaining free directions with a hard candidate cap. No whole-box 1 mm 3D voxel sweep.";
    j["curve_geometry"] = curve_geometry_stats(pb);
    j["down_face_area_policy"] =
        "Every non-degenerate logical down face is allowed by default. Optional search.min_down_face_area_mm2 > 0 requires a strictly larger face area. Polygon hole area is subtracted. A version with no qualifying orientation gets an explicit limitation record.";
    j["search_config"] = config_to_json(cfg);
    j["statistics"] = stats_to_json(stats);
    double unique = stats.uniqueStates.load(), dup = stats.duplicateHits.load();
    j["statistics"]["threads_used"] = cfg.threads;
    j["statistics"]["runtime_sec"] = runtime;
    j["statistics"]["duplicate_rate"] = (unique + dup > 0 ? dup / (unique + dup) : 0.0);
    j["statistics"]["effective_unique_states_per_sec"] = (runtime > 1e-9 ? unique / runtime : 0.0);
    j["statistics"]["peak_frontier"] = (int64_t)max(stats.peakFrontier.load(), run.frontier.size());
    j["statistics"]["peak_memory_mb"] = stats.peakMemoryBytes.load() / (1024.0 * 1024.0);
    j["limitations"] = Json(Json::Array{});
    for (auto& s : pb.limitations) {
        j["limitations"].push_back(s);
    }
    j["limitations"].push_back(
        "The search uses one heuristic type-selection order per state (fewest probe candidates, then larger volume). It does not exhaust all type-order permutations; this is a documented heuristic limit.");
    j["limitations"].push_back(
        "Authoritative geometry is a line/circular-arc profile. The outer/holes point ring is a derived, error-bounded acceleration cache and is not used as the final collision/support representation. General triangular meshes and polygonal side-face-down orientations are not implemented.");
    j["limitations"].push_back(
        "A timeout, candidate truncation, beam truncation, memory stop or empty finite frontier is not proof of infeasibility.");
    j["limitations"].push_back(
        "memory_budget_mb is an estimated state/key memory budget, not a strict process RSS cap; candidates and checkpoint serialization can temporarily exceed it, and memory stops are checkpointed at the next safe layer boundary.");
    j["geometry_versions"] = Json(Json::Array{});
    j["unplaceable_versions"] = Json(Json::Array{});
    j["required_types_without_placeable_version"] = Json(Json::Array{});
    for (size_t ti = 0; ti < pb.parts.size(); ++ti) {
        size_t placeableVersions = 0;
        for (size_t vi = 0; vi < pb.parts[ti].versions.size(); ++vi) {
            const auto& v = pb.parts[ti].versions[vi];
            Json gv(Json::Object{});
            bool placeable = v.capacity_valid && !v.orientations.empty();
            if (placeable)
                ++placeableVersions;
            gv["type_id"] = pb.parts[ti].id;
            gv["version_id"] = v.shape.version_id;
            gv["phase_index"] = pb.parts[ti].phase;
            gv["geometry_kind"] = (v.shape.kind == ShapeDef::Kind::Box ? "box" : "polygon_extrusion");
            gv["orientation_count"] = (int64_t)v.orientations.size();
            gv["capacity_valid"] = v.capacity_valid;
            if (!v.capacity_valid)
                gv["capacity_reason"] = v.capacity_reason;
            gv["placeable"] = placeable;
            if (v.shape.kind == ShapeDef::Kind::Box)
                gv["outer_size_mm"] = Json(
                    Json::Array{v.shape.base_box_size.x, v.shape.base_box_size.y, v.shape.base_box_size.z});
            j["geometry_versions"].push_back(gv);
            if (!placeable) {
                Json uv(Json::Object{});
                uv["type_id"] = pb.parts[ti].id;
                uv["version_id"] = v.shape.version_id;
                string why;
                if (!v.capacity_valid)
                    why = ("capacity: " + v.capacity_reason);
                if (v.orientations.empty())
                    why += (why.empty() ? "" : "; ") +
                           string("no logical down face passed the configured min_down_face_area_mm2 policy");
                uv["reason"] = why;
                j["unplaceable_versions"].push_back(uv);
            }
        }
        if (placeableVersions == 0)
            j["required_types_without_placeable_version"].push_back(pb.parts[ti].id);
    }
    j["adjustable_box_candidates"] = Json(Json::Array{});
    for (size_t ti = 0; ti < pb.parts.size(); ++ti) {
        if (!pb.parts[ti].adjustable.present)
            continue;
        const auto& A = pb.parts[ti].adjustable;
        for (size_t vi = 0; vi < pb.parts[ti].versions.size(); ++vi) {
            const auto& v = pb.parts[ti].versions[vi];
            Json ac(Json::Object{});
            ac["type_id"] = pb.parts[ti].id;
            ac["version_id"] = v.shape.version_id;
            ac["capacity_valid"] = v.capacity_valid;
            ac["capacity_reason"] = v.capacity_reason;
            if (v.shape.kind == ShapeDef::Kind::Box) {
                Vec3 o = v.shape.base_box_size;
                double ix = 0, iy = 0, iz = 0, cap = 0;
                effective_version_inner_capacity(pb.parts[ti], v, ix, iy, iz, cap);
                ac["outer_size_mm"] = Json(Json::Array{o.x, o.y, o.z});
                ac["inner_size_mm"] = Json(Json::Array{ix, iy, iz});
                ac["inner_capacity_ml"] = cap;
                ac["required_volume_ml"] = A.required_volume_ml;
                ac["minimum_inner_mm"] = Json(Json::Array{A.min_inner.x, A.min_inner.y, A.min_inner.z});
                ac["wall_mm"] = A.wall_mm;
                ac["bottom_mm"] = A.bottom_mm;
                ac["lid_mm"] = A.lid_mm;
                ac["capacity_is_declared"] = v.declared_capacity_ml >= 0;
                ac["inner_size_is_declared"] = v.has_declared_inner;
                if (!v.capacity_source.empty())
                    ac["capacity_source"] = v.capacity_source;
            }
            Json obs(Json::Array{});
            for (size_t si = 0; si < run.solutions.size(); ++si)
                for (auto& pl : run.solutions[si].witness)
                    if (pl.type == (int)ti && pl.version == (int)vi) {
                        Json o;
                        o["source"] = "solution";
                        o["solution_id"] = (int64_t)(si + 1);
                        o["position_mm"] = Json(Json::Array{um2mm(pl.x_um), um2mm(pl.y_um), um2mm(pl.z_um)});
                        obs.push_back(o);
                    }
            for (size_t li = 0; li < run.local_states.size(); ++li)
                for (auto& pl : run.local_states[li].witness)
                    if (pl.type == (int)ti && pl.version == (int)vi) {
                        Json o;
                        o["source"] = "local_state";
                        o["local_state_id"] = (int64_t)(li + 1);
                        o["position_mm"] = Json(Json::Array{um2mm(pl.x_um), um2mm(pl.y_um), um2mm(pl.z_um)});
                        obs.push_back(o);
                    }
            ac["observed_cavity_positions"] = obs;
            ac["note"] =
                "Only size versions passing the declared inner-capacity/min-inner checks enter the search. Positions are actual placements, not arbitrary cavity guesses.";
            j["adjustable_box_candidates"].push_back(ac);
        }
    }
    j["search_diagnostics"] = Json(Json::Object{});
    {
        Json d(Json::Object{});
        size_t totalPhysical = 0;
        for (auto& p : pb.parts)
            totalPhysical += (size_t)p.quantity;
        d["total_inventory_classes"] = (int64_t)pb.parts.size();
        d["total_physical_parts_required"] = (int64_t)totalPhysical;
        d["ignored_types"] = Json(Json::Array{});
        for (auto& id : pb.ignored_type_ids)
            d["ignored_types"].push_back(id);
        d["depth_definition"] =
            "placed physical parts; identical quantity is counted as separate physical pieces even though represented by one interchangeable type";
        size_t maxDepth = stats.maxPlacedCount.load();
        for (auto& s : run.frontier)
            maxDepth = max(maxDepth, s.placements.size());
        for (auto& s : run.open_parents)
            maxDepth = max(maxDepth, s.placements.size());
        for (auto& s : run.open_children)
            maxDepth = max(maxDepth, s.placements.size());
        for (auto& s : run.local_states)
            maxDepth = max(maxDepth, s.placements.size());
        for (auto& s : run.solutions)
            maxDepth = max(maxDepth, s.witness.size());
        d["max_placed_count"] = (int64_t)maxDepth;
        d["max_placed_fraction"] = totalPhysical ? (double)maxDepth / (double)totalPhysical : 0.0;
        auto mapJson = [&](const auto& m) {
            Json o(Json::Object{});
            for (auto& [k, v] : m)
                o[to_string(k)] = (int64_t)v;
            return o;
        };
        map<int, size_t> tries, accepts, trunc, probeTrunc, expByType;
        map<size_t, size_t> expDepth, expPhase;
        {
            lock_guard<mutex> lk(stats.detailMutex);
            tries = stats.attemptsByType;
            accepts = stats.acceptedByType;
            trunc = stats.truncationsByType;
            probeTrunc = stats.probeTruncationsByType;
            expByType = stats.expandedByType;
            expDepth = stats.expandedByDepth;
            expPhase = stats.expandedByPhase;
        }
        auto byType = [&](const map<int, size_t>& m) {
            Json o(Json::Object{});
            for (auto& [idx, v] : m)
                if (idx >= 0 && idx < (int)pb.parts.size())
                    o[pb.parts[(size_t)idx].id] = (int64_t)v;
            return o;
        };
        d["expanded_states_by_depth"] = mapJson(expDepth);
        d["expanded_states_by_phase"] = mapJson(expPhase);
        d["expanded_states_by_type"] = byType(expByType);
        d["candidate_attempts_by_type"] = byType(tries);
        d["candidate_accepts_by_type"] = byType(accepts);
        d["candidate_truncations_by_type"] = byType(trunc);
        d["probe_truncations_by_type"] = byType(probeTrunc);
        map<string, size_t> oa, oacc, otr, obu, oena;
        map<string, size_t> xa, xg, xt;
        vector<DeadEndRecord> des;
        size_t zea, zsa, zeg, zsg;
        {
            lock_guard<mutex> lk(stats.detailMutex);
            oa = stats.orientationAttempts;
            oacc = stats.orientationAccepted;
            otr = stats.orientationTruncations;
            obu = stats.orientationBudgetUncovered;
            oena = stats.orientationExhaustedNoAccept;
            xa = stats.xySourceAttempts;
            xg = stats.xySourceGenerated;
            xt = stats.xySourceTruncated;
            des = stats.deadEnds;
        }
        zea = stats.zExactAttempts.load();
        zsa = stats.zSampleAttempts.load();
        zeg = stats.zExactGenerated.load();
        zsg = stats.zSampleGenerated.load();
        auto orientJson = [&](const map<string, size_t>& m) {
            Json o(Json::Object{});
            for (auto& [k, v] : m) {
                auto p = k.find('|');
                string label = k;
                if (p != string::npos) {
                    int ti = stoi(k.substr(0, p));
                    if (ti >= 0 && ti < (int)pb.parts.size())
                        label = pb.parts[(size_t)ti].id + k.substr(p);
                }
                o[label] = (int64_t)v;
            }
            return o;
        };
        auto stringMapJson = [&](const map<string, size_t>& m) {
            Json o(Json::Object{});
            for (auto& [k, v] : m)
                o[k] = (int64_t)v;
            return o;
        };
        d["candidate_attempts_by_version_orientation"] = orientJson(oa);
        d["candidate_accepts_by_version_orientation"] = orientJson(oacc);
        d["candidate_truncations_by_version_orientation"] = orientJson(otr);
        d["orientation_budget_uncovered"] = orientJson(obu);
        d["orientation_exhausted_no_accept"] = orientJson(oena);
        d["xy_source_attempts"] = stringMapJson(xa);
        d["xy_source_generated"] = stringMapJson(xg);
        d["xy_source_truncated"] = stringMapJson(xt);
        d["z_exact_attempts"] = (int64_t)zea;
        d["z_sample_attempts"] = (int64_t)zsa;
        d["z_exact_generated"] = (int64_t)zeg;
        d["z_sample_generated"] = (int64_t)zsg;
        Json desj(Json::Array{});
        for (auto& r : des)
            desj.push_back(dead_end_to_json(r));
        d["dead_end_failures"] = desj;
        d["continuation_attempts_for_expansion"] = (int64_t)stats.continuationAttempts.load();
        d["continuation_accepted_for_expansion"] = (int64_t)stats.continuationAccepted.load();
        d["type_branches_selected"] = (int64_t)stats.typeBranchesSelected.load();
        d["multi_type_branch_config"] = cfg.multi_type_branch;
        d["max_type_branches_config"] = (int64_t)cfg.max_type_branches;
        d["probe_generation_calls"] = (int64_t)stats.probeGenerationCalls.load();
        d["full_generation_calls"] = (int64_t)stats.fullGenerationCalls.load();
        d["probe_calls_per_shortlist_call"] =
            (stats.probeShortlistCalls.load()
                 ? (double)stats.probeGenerationCalls.load() / (double)stats.probeShortlistCalls.load()
                 : 0.0);
        d["selected_probe_attempt_reuse_ratio"] =
            (stats.probeAttempts.load()
                 ? (double)stats.reusedProbeAttempts.load() / (double)stats.probeAttempts.load()
                 : 0.0);
        d["probe_shortlist_calls"] = (int64_t)stats.probeShortlistCalls.load();
        d["probe_types_skipped_by_shortlist"] = (int64_t)stats.probeTypesSkippedByShortlist.load();
        d["probe_types_static_unfit"] = (int64_t)stats.probeTypesStaticUnfit.load();
        d["reused_probe_attempts_for_expansion"] = (int64_t)stats.reusedProbeAttempts.load();
        d["reused_probe_candidates_for_expansion"] = (int64_t)stats.reusedProbeCandidates.load();
        map<int, size_t> fDepth, fPhase;
        auto addFrontier = [&](const vector<State>& v) {
            for (auto& s : v) {
                ++fDepth[s.placements.size()];
                ++fPhase[(size_t)s.phase];
            }
        };
        if (run.open_active) {
            addFrontier(run.open_parents);
            addFrontier(run.open_children);
        } else
            addFrontier(run.frontier);
        d["final_frontier_size"] =
            (int64_t)(run.open_active ? run.open_parents.size() + run.open_children.size()
                                      : run.frontier.size());
        d["final_pending_parents"] = (int64_t)run.open_parents.size();
        d["final_open_children"] = (int64_t)run.open_children.size();
        d["open_layer_active"] = run.open_active;
        d["frontier_exhausted_for_configured_beam"] = run.frontier_exhausted;
        d["coverage_incomplete"] = run.coverage_incomplete;
        d["coverage_incomplete_failures"] = (int64_t)stats.coverageIncompleteFailures.load();
        d["retry_rounds"] = (int64_t)run.retry_rounds;
        d["final_frontier_by_depth"] = mapJson(fDepth);
        d["final_frontier_by_phase"] = mapJson(fPhase);
        d["layer_progress"] = j["statistics"]["layer_stats"];
        d["wall_runtime_sec"] = runtime;
        d["time_breakdown_sec"] = j["statistics"]["time_breakdown_sec"];
        d["note"] =
            "Depth is the number of placed physical parts. Candidate truncation counts generation calls whose accepted-candidate cap or internal alignment/sample cap was hit; it is a heuristic discard signal, not a proof of infeasibility. Time breakdown values are aggregate worker work time summed across threads, not wall-clock time.";
        j["search_diagnostics"] = d;
    }
    j["resume_info"] = resumeInfo;
    j["solution_policy"] =
        "retain the first complete layout, then only strictly lower total-height improvements while pruning nodes at or above the current best lid height";
    j["solutions"] = Json(Json::Array{});
    int idx = 1;
    for (auto& s : run.solutions)
        j["solutions"].push_back(solution_to_json(pb, s, idx++));
    if (!run.solutions.empty()) {
        const size_t best = best_solution_index(run);
        j["best_solution_id"] = (int64_t)(best + 1);
        j["best_total_height_mm"] = run.solutions[best].total_height;
        j["best_lid_height_mm"] = run.solutions[best].lid_height;
    }
    j["summary"] = make_run_summary(
        "beam", run.status, runtime, run.first_solution_sec,
        static_cast<size_t>(j.at("search_diagnostics").at("max_placed_count").n()), run.solutions.size(),
        best_solution_index(run) + 1, j.at("best_total_height_mm").n(), j.at("best_lid_height_mm").n());
    j["local_states"] = Json(Json::Array{});
    for (auto& s : run.local_states) {
        Json ls = state_to_json(pb, s, true);
        ls["normalized_key"] = base64_encode(s.key);
        j["local_states"].push_back(ls);
    }
    j["checkpoint_path"] = checkpointPath;
    return j;
}
void write_scad_outputs(const Problem& pb, const SearchRunState& run, const string& dir) {
    fs::create_directories(dir);
    ostringstream lib;
    lib << "// Auto-generated geometry modules. One module per part version.\n";
    lib << "$fn=48;\n\n";
    for (size_t ti = 0; ti < pb.parts.size(); ++ti) {
        for (size_t vi = 0; vi < pb.parts[ti].versions.size(); ++vi) {
            const auto& v = pb.parts[ti].versions[vi];
            const auto& sh = v.shape;
            lib << "module geo_t" << ti << "_v" << vi << "(){\n";
            if (sh.kind == ShapeDef::Kind::Box) {
                lib << "  cube([" << fmt_num(sh.base_box_size.x) << "," << fmt_num(sh.base_box_size.y) << ","
                    << fmt_num(sh.base_box_size.z) << "], center=false);\n";
            } else {
                vector<Vec2> pts = sh.base_poly.outer;
                vector<vector<int>> paths;
                vector<int> outer;
                for (size_t i = 0; i < pts.size(); ++i)
                    outer.push_back((int)i);
                paths.push_back(outer);
                for (auto& h : sh.base_poly.holes) {
                    vector<int> path;
                    for (auto& q : h) {
                        path.push_back((int)pts.size());
                        pts.push_back(q);
                    }
                    paths.push_back(path);
                }
                lib << "  linear_extrude(height=" << fmt_num(sh.height) << ", convexity=10) polygon(points=[";
                for (size_t i = 0; i < pts.size(); ++i) {
                    if (i)
                        lib << ",";
                    lib << "[" << fmt_num(pts[i].x) << "," << fmt_num(pts[i].y) << "]";
                }
                lib << "], paths=[";
                for (size_t pi = 0; pi < paths.size(); ++pi) {
                    if (pi)
                        lib << ",";
                    lib << "[";
                    for (size_t k = 0; k < paths[pi].size(); ++k) {
                        if (k)
                            lib << ",";
                        lib << paths[pi][k];
                    }
                    lib << "]";
                }
                lib << "]);\n";
            }
            lib << "}\n\n";
        }
    }
    ostringstream o;
    o << "// Direct-open cavity-packer layout preview.\n";
    o << "// This file is self-contained: geometry modules and placements are inlined.\n";
    o << "// Change SHOW_SOLUTION / SHOW_LOCAL_STATE to inspect a specific result.\n\n";
    o << lib.str() << "\n";
    auto emit = [&](const vector<Placement>& placements, const string& name, int colorIndex) {
        o << "module " << name << "(){\n";
        for (size_t i = 0; i < placements.size(); ++i) {
            const auto& p = placements[i];
            const auto& oriented = oriented_of(pb, p);
            auto m = oriented.transform;
            m[3] += um2mm(p.x_um);
            m[7] += um2mm(p.y_um);
            m[11] += um2mm(p.z_um);
            o << "  color([" << (0.25 + 0.13 * (colorIndex % 6)) << "," << (0.45 + 0.11 * (i % 4)) << ","
              << (0.7 - 0.09 * (i % 5)) << ",0.82]) multmatrix([";
            for (int r = 0; r < 4; ++r) {
                if (r)
                    o << ",";
                o << "[";
                for (int c = 0; c < 4; ++c) {
                    if (c)
                        o << ",";
                    o << fmt_num(m[r * 4 + c]);
                }
                o << "]";
            }
            o << "]) geo_t" << p.type << "_v" << p.version << "();\n";
        }
        o << "}\n\n";
    };
    for (size_t i = 0; i < run.solutions.size(); ++i)
        emit(run.solutions[i].witness, "solution_" + to_string(i + 1) + "_preview", (int)i);
    for (size_t i = 0; i < run.local_states.size(); ++i)
        emit(run.local_states[i].witness, "local_state_" + to_string(i + 1) + "_preview", (int)(i + 3));
    if (!run.solutions.empty()) {
        o << "SHOW_SOLUTION = " << best_solution_index(run) + 1 << "; // 1-based solution id, or 0 to hide\n";
        o << "if (SHOW_SOLUTION > 0) {\n";
        for (size_t i = 0; i < run.solutions.size(); ++i)
            o << "  if (SHOW_SOLUTION == " << (i + 1) << ") solution_" << (i + 1) << "_preview();\n";
        o << "}\n";
    } else if (!run.local_states.empty()) {
        o << "SHOW_LOCAL_STATE = 1;\nif (SHOW_LOCAL_STATE > 0) local_state_1_preview();\n";
    } else {
        o << "// No complete or local state available to preview.\n";
    }
    publish_scad(dir, o.str());
}
void write_human_summary(const Problem& pb, const SearchConfig& cfg, const Stats& stats,
                         const SearchRunState& run, double runtime, const string& dir,
                         const string& checkpointPath, const Json& resumeInfo) {
    ostringstream o;
    o << "cavity-packer run summary\n";
    o << "========================\n";
    o << "input: " << pb.source_path << "\n";
    if (!pb.ignored_type_ids.empty()) {
        o << "ignored types (diagnostic):";
        for (auto& id : pb.ignored_type_ids)
            o << " " << id;
        o << "\n";
    }
    o << "box inner: " << fmt_num(pb.boxL) << " x " << fmt_num(pb.boxW) << " x " << fmt_num(pb.boxH)
      << " mm\n";
    o << "hard lid allowance: " << fmt_num(pb.max_lid_mm) << " mm; absolute top: " << fmt_num(pb.zmax)
      << " mm\n";
    o << "status: " << run.status << "\n";
    o << "result class: " << result_class_for(run.status, run.search_complete, run.solutions.size()) << "\n";
    o << "complete schemes found: " << run.solutions.size() << "\n";
    o << "frontier exhausted under configured beam/probe policy: " << (run.frontier_exhausted ? "yes" : "no")
      << "\n";
    o << "global candidate coverage complete: " << (run.search_complete ? "yes" : "no") << "\n";
    if (run.frontier_exhausted && run.coverage_incomplete)
        o << "coverage-incomplete failures saved: " << stats.coverageIncompleteFailures.load() << "\n";
    o << "runtime: " << fixed << setprecision(3) << runtime << " s\n";
    o << "threads: " << cfg.threads << "\n";
    o << "nodes expanded: " << stats.nodesExpanded.load() << "\n";
    o << "unique states: " << stats.uniqueStates.load() << "\n";
    o << "duplicate hits: " << stats.duplicateHits.load() << "\n";
    o << "candidate attempts (expansion): " << stats.candidateAttempts.load()
      << ", accepted: " << stats.candidatesAccepted.load() << "\n";
    o << "probe attempts: " << stats.probeAttempts.load()
      << ", total attempts including probe: " << (stats.candidateAttempts.load() + stats.probeAttempts.load())
      << "\n";
    o << "probe generation calls: " << stats.probeGenerationCalls.load()
      << ", full generation calls: " << stats.fullGenerationCalls.load() << "\n";
    o << "probe shortlist calls: " << stats.probeShortlistCalls.load()
      << ", skipped by shortlist: " << stats.probeTypesSkippedByShortlist.load()
      << ", static-unfit type checks: " << stats.probeTypesStaticUnfit.load() << "\n";
    o << "reused selected probe attempts for expansion: " << stats.reusedProbeAttempts.load()
      << ", reused candidates: " << stats.reusedProbeCandidates.load() << "\n";
    o << "rejections: collision=" << stats.collisionRejects.load()
      << ", contact=" << stats.contactRejects.load() << ", bounds=" << stats.boundsRejects.load()
      << ", height=" << stats.heightRejects.load() << "\n";
    o << "candidate truncations: " << stats.candidateTruncations.load() << "\n";
    o << "beam-discarded states: " << stats.beamDiscards.load() << "\n";
    o << "peak frontier: " << stats.peakFrontier.load() << "\n";
    o << "peak estimated memory: " << fixed << setprecision(2)
      << stats.peakMemoryBytes.load() / (1024.0 * 1024.0) << " MiB\n";
    o << "checkpoint: " << checkpointPath << "\n";
    o << "\n" << state_status_statement(run.status, run.search_complete, run.solutions.size()) << "\n\n";
    if (!run.solutions.empty()) {
        const size_t best = best_solution_index(run);
        o << "best solution: #" << (best + 1) << " total height=" << fixed << setprecision(3)
          << run.solutions[best].total_height << " mm, lid height=" << run.solutions[best].lid_height
          << " mm\n";
        o << "Validated complete schemes (first solution followed by improvements):\n";
        for (size_t i = 0; i < run.solutions.size(); ++i) {
            auto& s = run.solutions[i];
            o << "  #" << (i + 1) << ": total height=" << fixed << setprecision(3) << s.total_height
              << " mm, lid height=" << s.lid_height << " mm, validation=passed\n";
        }
        o << "\n";
    }
    o << "Explicit limitations:\n";
    for (auto& s : pb.limitations)
        o << "  - " << s << "\n";
    o << "  - Heuristic type order, beam width, candidate cap, and time limit mean this is not a global optimality or infeasibility proof.\n";
    o << "  - General triangular meshes and polygonal side-face-down orientations are rejected/not generated rather than silently boxed.\n";
    o << "\nResume info: " << json_dump(resumeInfo, 0) << "\n";
    write_text_atomic((fs::path(dir) / "summary.txt").string(), o.str());
}
