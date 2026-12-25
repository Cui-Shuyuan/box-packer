// CLI entry and orchestration for the layered/contact face-tiling engine.
#include "face_tiling_internal.hpp"
#include "solver/result_output.hpp"

namespace face_tiling {
// The implementation headers below are written for inclusion inside this
// namespace so their types keep internal linkage in the face_tiling engine.
#include "face/face_parallel.hpp"
#include "face/single_step_layout_index.hpp"
#include "face/face_layout_graph.hpp"
#include "face/face_checkpoint.hpp"
#include "face/graph_checkpoint.hpp"

namespace {

static PhaseTotals collect_profiles(const DfsResult& result) {
    PhaseTotals totals;
    for (const auto& worker : result.workers)
        totals.merge(worker.profile.totals);
    return totals;
}

class FaceTilingRunner {
public:
    FaceTilingRunner(const Problem& problem, const CliOptions& options, const string& checkpoint_path)
        : pb(problem), opts(options), checkpoint(checkpoint_path),
          layout_graph_mode(search_requests_layout_graph(problem.cfg.extra)),
          model(problem, false, false, layout_graph_mode) {}

    int run() {
        setup();
        search();
        build_result();
        append_graph_result();
        return finalize();
    }

private:
    using Clock = chrono::steady_clock;

    const Problem& pb;
    const CliOptions& opts;
    const string& checkpoint;
    const bool layout_graph_mode;
    Model model;

    vector<StaticTypeInfo> contact_group_difficulty;
    DeferredParts deferred;
    bool first_only = true;
    face_checkpoint::State state;
    DfsResult dfs;
    optional<LayoutGraphSearchResult> graph_search_result;
    double checkpoint_read_seconds = 0, checkpoint_write_seconds = 0;
    size_t checkpoint_write_count = 0;
    double seconds = 0;
    int threads = 1;
    Clock::time_point start{};
    Clock::time_point deadline{};
    Clock::duration checkpoint_interval{};
    double runtime = 0;
    double first_solution_sec = -1;
    size_t best_solution_id = 0;

    ostringstream preview;
    double lowest_top = numeric_limits<double>::infinity();
    string status;
    size_t found = 0;
    Json result{Json::Object{}};

    double elapsed() const {
        return state.elapsed + chrono::duration<double>(Clock::now() - start).count();
    }

    Json debug_report(const DfsResult& search_result, double search_seconds) const {
        auto report = collect_profiles(search_result).report();
        report["search_wall_seconds"] = search_seconds;
        report["checkpoint_read_wall_seconds"] = checkpoint_read_seconds;
        report["checkpoint_write_wall_seconds"] = checkpoint_write_seconds;
        report["checkpoint_write_count"] = checkpoint_write_count;
        return report;
    }

    void save(const face_checkpoint::LiveFrontier* live = nullptr) {
        if (checkpoint.empty())
            return;
        const double spent = elapsed();
        const auto write_started = Clock::now();
        write_file_atomic(checkpoint, [&](ostream& out) {
            face_checkpoint::write(out, pb.full_hash, state, spent, model.uses_cursor(), model.batch_by_part,
                                   live);
        });
        if (opts.debug_profile) {
            checkpoint_write_seconds += chrono::duration<double>(Clock::now() - write_started).count();
            ++checkpoint_write_count;
        }
        if (live)
            cout << "checkpoint_autosaved elapsed=" << spent << endl;
    }

    void setup() {
        if (layout_graph_mode) {
            if (!model.nominal_three_contacts || !model.batch_by_part)
                throw runtime_error(
                    "INVALID: layout_graph_* search options require geometric_packing, nominal_three_contacts, and batch_by_part");
            for (size_t type = 0; type < pb.parts.size(); ++type) {
                if (pb.parts[type].versions.empty() ||
                    pb.parts[type].versions.front().shape.kind == ShapeDef::Kind::Box)
                    continue;
                if (any_of(model.shapes[type].begin(), model.shapes[type].end(),
                           [](const Form& form) { return !form.contour_features; }))
                    throw runtime_error(
                        "INVALID: layout_graph_* search options require fitted contour features for " +
                        pb.parts[type].id);
            }
            model.use_contact_events = true;
            model.use_contact_groups = true;
            model.layout_graph_search = true;
            model.floating_candidates = true;
            model.lazy_batch = model.lazy_batch ? min<size_t>(model.lazy_batch, 8) : 8;
            if (pb.cfg.extra.at("layout_graph_internal_lns").b(false))
                model.improve_after_solution = true;
        }
        bool has_arc_profiles = false;
        for (const auto& forms : model.shapes)
            for (const auto& form : forms)
                if (form.poly.curve && form.poly.curve->has_arcs())
                    has_arc_profiles = true;
        const bool cavity_exact_prune = pb.cfg.extra.at("largest_remaining_cavity_exact_prune").b(false);
        const bool box_aabb_lookahead = pb.cfg.extra.at("box_aabb_lookahead_prune").b(false);
        if (has_arc_profiles) {
            // These optional backends still use monotone polygon sections. Reject
            // them for arc profiles rather than silently mixing representations.
            if (cavity_exact_prune)
                throw runtime_error(
                    "UNSUPPORTED: exact no-fit cavity pruning has not yet been ported to circular-arc profiles; disable largest_remaining_cavity_exact_prune for circular-arc profiles");
            if (box_aabb_lookahead)
                throw runtime_error(
                    "UNSUPPORTED: box AABB lookahead pruning is line-only; disable box_aabb_lookahead_prune for circular-arc profiles");
            // Polynomial collision profiles are polygon-based acceleration. Exact
            // curve collision remains active, so simply disable the redundant path.
            model.polynomial_collision = false;
        }
        if (model.use_contact_groups) {
            contact_group_difficulty = score_part_difficulty(pb, model.width * model.depth);
            map<string, size_t> preferred;
            for (const auto& id : pb.cfg.extra.at("priority_types").a())
                preferred.try_emplace(id.s(), preferred.size());
            const auto preference = [&](size_t type) {
                const auto found = preferred.find(pb.parts[type].id);
                return found == preferred.end() ? preferred.size() : found->second;
            };
            stable_sort(model.lazy_type_order.begin(), model.lazy_type_order.end(), [&](size_t a, size_t b) {
                const auto rank_a = preference(a), rank_b = preference(b);
                if (rank_a != rank_b)
                    return rank_a < rank_b;
                return more_difficult(contact_group_difficulty, pb, a, b);
            });
            for (size_t slot = 0; slot < model.lazy_type_order.size(); ++slot)
                model.part_priority[model.lazy_type_order[slot]] = slot;
        }
        if (cavity_exact_prune) {
            model.enable_cavity_exact_prune();
        } else if (pb.cfg.extra.at("largest_remaining_cavity_shape_prune").b(false)) {
            model.enable_cavity_dimension_prune();
        }
        first_only = pb.cfg.extra.at("first_solution_only").b(true);
        if (opts.debug_profile && !first_only)
            throw runtime_error("INVALID: --debug-profile requires face-tiling depth-first search");
        auto& [pending, next, deepest_partial, discovered, expanded, duplicate, match_count, max_placed,
               prior_seconds, cursors] = state;
        if (layout_graph_mode) {
            pending.clear();
            if (!opts.resume.empty()) {
                deepest_partial =
                    graph_checkpoint::read(opts.resume, model, prior_seconds, first_solution_sec);
                max_placed = deepest_partial.size();
                cout << "checkpoint_restored graph_seed_parts=" << max_placed << endl;
            }
        } else if (!opts.resume.empty()) {
            const auto read_started = Clock::now();
            face_checkpoint::read(opts.resume, model, state);
            if (opts.debug_profile)
                checkpoint_read_seconds = chrono::duration<double>(Clock::now() - read_started).count();
            cout << "checkpoint_restored pending=" << pending.size() << " visited=" << discovered.size()
                 << " max_placed=" << max_placed << " next=" << next.size() << " expanded=" << expanded
                 << " duplicates=" << duplicate << " equations=" << match_count
                 << " elapsed=" << setprecision(15) << prior_seconds;
            if (model.uses_cursor())
                cout << " cursors=" << cursors.size();
            cout << endl;
        } else if (first_only) {
            discovered.insert(model.key({}));
        }
        seconds = opts.time_sec.value_or(pb.cfg.time_budget_sec);
        threads = max(1, opts.threads.value_or(pb.cfg.threads));
        start = Clock::now();
        deadline = search_deadline_after(start, seconds);
        const double checkpoint_seconds =
            checkpoint.empty() ? 0.0 : opts.checkpoint_every_sec.value_or(300.0);
        checkpoint_interval =
            chrono::duration_cast<Clock::duration>(chrono::duration<double>(checkpoint_seconds));
        if (opts.debug_profile)
            cout << "debug_profile_enabled exclusive_worker_timings=1" << endl;
    }

    void search_graph() {
        auto next_save = start + checkpoint_interval;
        auto snapshot = [&](const LayoutGraphSearchResult& graph) {
            if (graph.found && first_solution_sec < 0)
                first_solution_sec = state.elapsed + graph.first_solution_sec;
            graph_checkpoint::write(checkpoint, model, graph, elapsed(), first_solution_sec);
            ++checkpoint_write_count;
        };
        GraphProgress progress;
        if (!checkpoint.empty() && checkpoint_interval > Clock::duration::zero()) {
            // Graph progress callbacks are serialized by the graph state mutex.
            progress = [&](const LayoutGraphSearchResult& graph) {
                if (Clock::now() < next_save)
                    return;
                try {
                    snapshot(graph);
                } catch (const exception& error) {
                    cerr << "checkpoint_autosave_failed: " << error.what() << endl;
                }
                next_save = Clock::now() + checkpoint_interval;
            };
        }
        const Layout* seed = opts.resume.empty() ? nullptr : &state.deepest;
        graph_search_result =
            layout_graph_search(model, state.discovered, deadline, threads, state.max_placed, state.deepest,
                                start, seed, opts.output, move(progress));
        auto& graph = *graph_search_result;
        graph.seed_file = opts.resume;
        if (graph.found && first_solution_sec < 0)
            first_solution_sec = state.elapsed + graph.first_solution_sec;
        state.expanded = graph.expanded;
        state.duplicates = graph.duplicate_edges;
        state.equations = graph.equations;
        state.max_placed = graph.max_placed;
        state.deepest = graph.best_layout;
        if (graph.found && !model.improve_after_solution)
            state.next.emplace(model.key(graph.solution), graph.solution);
        runtime = elapsed();
        if (!checkpoint.empty())
            snapshot(graph);
    }

    void search() {
        if (layout_graph_mode)
            return search_graph();
        auto& [pending, next, deepest_partial, discovered, expanded, duplicate, match_count, max_placed,
               prior_seconds, cursors] = state;
        auto boundary_score = [&](const Tile& tile) {
            bool near = tile.third_gap && *tile.third_gap <= model.contact_tol + geometric_epsilon;
            double near_gap = near ? 0 : tile.third_gap.value_or(0);
            const auto type_rank = model.geometric_packing && !model.batch_by_part
                                       ? -static_cast<int64_t>(model.part_priority[tile.type])
                                       : 0;
            const auto group_contacts = model.use_contact_groups ? tile.preferred_side_contacts : 0;
            const auto group_gap =
                model.use_contact_groups ? tile.third_gap.value_or(numeric_limits<double>::infinity()) : 0.;
            return tuple{group_contacts,
                         -group_gap,
                         type_rank,
                         near,
                         -near_gap,
                         tile.preferred_side_contacts,
                         -tile.z,
                         poly_area_abs(tile.poly()),
                         tile.side_overlap_score};
        };
        if (first_only && (next.empty() || model.improve_after_solution) && !pending.empty()) {
            double incumbent = numeric_limits<double>::infinity();
            if (model.improve_after_solution)
                for (const auto& [key, layout] : next)
                    incumbent = min(incumbent, layout_height(layout));
            if (model.improve_after_solution && pb.cfg.extra.has("incumbent_lid_mm")) {
                const double lid = pb.cfg.extra.at("incumbent_lid_mm").n(numeric_limits<double>::quiet_NaN());
                if (isfinite(lid))
                    incumbent = min(incumbent, pb.boxH + lid);
            }
            auto save_progress = [&](const PendingTasks& queue, const DfsResult& progress) {
                const face_checkpoint::LiveFrontier live{queue, progress.workers};
                save(&live);
                if (opts.debug_profile)
                    cout << "debug_profile_checkpoint "
                         << json_dump(debug_report(progress, elapsed() - prior_seconds), 0) << endl;
            };
            dfs = search_first(model, discovered, pending, cursors, max_placed, threads, deadline,
                               boundary_score, incumbent, checkpoint_interval, deferred, opts.debug_profile,
                               save_progress);
            for (auto& worker : dfs.workers) {
                if (worker.first_solution_at) {
                    const double seconds =
                        prior_seconds + chrono::duration<double>(*worker.first_solution_at - start).count();
                    if (first_solution_sec < 0 || seconds < first_solution_sec)
                        first_solution_sec = seconds;
                }
                expanded += worker.expanded;
                duplicate += worker.duplicates;
                match_count += worker.equations;
                max_placed = max(max_placed, worker.deepest.size());
                if (worker.deepest.size() > deepest_partial.size())
                    deepest_partial = move(worker.deepest);
                if (worker.solution) {
                    Key key = model.key(*worker.solution);
                    next.emplace(move(key), move(*worker.solution));
                }
            }
        }
        if (!first_only)
            while (!pending.empty() && Clock::now() < deadline) {
                const auto checkpoint_at = checkpoint_interval == Clock::duration::zero()
                                               ? Clock::time_point::max()
                                               : Clock::now() + checkpoint_interval;
                atomic<size_t> work{0};
                vector<unsigned char> finished(pending.size(), 0);
                mutex output;
                auto worker = [&] {
                    uint64_t matches = 0;
                    while (Clock::now() < deadline && Clock::now() < checkpoint_at) {
                        size_t i = work.fetch_add(1);
                        if (i >= pending.size())
                            break;
                        const auto& parent = pending[i];
                        if (model.largest_remaining_cavity_prune &&
                            !model.cavity_allows_layout(parent, deadline)) {
                            finished[i] = 1;
                            continue;
                        }
                        if (Clock::now() >= deadline)
                            break;
                        bool interrupted = false;
                        auto placements = model.placements(parent, matches, deadline, &interrupted);
                        vector<pair<Key, Layout>> children;
                        for (auto& tile : placements) {
                            Layout layout = parent;
                            layout.push_back(move(tile));
                            children.emplace_back(model.key(layout), move(layout));
                        }
                        lock_guard lock(output);
                        if (first_solution_sec < 0 && !children.empty() &&
                            children.front().second.size() == model.quantity)
                            first_solution_sec = elapsed();
                        for (auto& [key, layout] : children)
                            if (!next.try_emplace(move(key), move(layout)).second)
                                ++duplicate;
                        finished[i] = !interrupted;
                    }
                    lock_guard lock(output);
                    match_count += matches;
                };
                vector<jthread> pool;
                for (size_t i = 1; i < min(static_cast<size_t>(threads), pending.size()); ++i)
                    pool.emplace_back(worker);
                worker();
                pool.clear();
                size_t remaining = 0;
                for (size_t i = 0; i < pending.size(); ++i) {
                    if (finished[i]) {
                        ++expanded;
                        continue;
                    }
                    if (remaining != i)
                        pending[remaining] = move(pending[i]);
                    ++remaining;
                }
                pending.resize(remaining);
                if (!next.empty())
                    max_placed = max(max_placed, next.begin()->second.size());
                if (pending.empty() && !next.empty() && next.begin()->second.size() < model.quantity) {
                    pending.reserve(next.size());
                    for (auto& [key, layout] : next)
                        pending.push_back(move(layout));
                    next.clear();
                    if (model.rank_wide_contacts)
                        stable_sort(pending.begin(), pending.end(), [&](const Layout& a, const Layout& b) {
                            return boundary_score(a.back()) > boundary_score(b.back());
                        });
                }
                cout << "max_placed=" << max_placed << " pending=" << pending.size()
                     << " expanded=" << expanded << "\n"
                     << flush;
                try {
                    save();
                } catch (const exception& error) {
                    cerr << "checkpoint_autosave_failed: " << error.what() << endl;
                }
            }
        if (pending.empty() && !next.empty() && next.begin()->second.size() < model.quantity)
            throw runtime_error("CHECKPOINT: an unfinished layer is missing its pending states");
        runtime = elapsed();
        save();
    }

    void build_result() {
        auto& [pending, next, deepest_partial, discovered, expanded, duplicate, match_count, max_placed,
               prior_seconds, cursors] = state;
        const bool complete = model.layout_graph_search
                                  ? (graph_search_result && graph_search_result->exhausted)
                                  : pending.empty();
        Json solutions(Json::Array{});
        preview.str("");
        preview.clear();
        preview << "color([.6,.7,.85,.35]) translate([0,0,-.4]) cube([" << model.width << "," << model.depth
                << ",.4]);\n";
        const array<const char*, 7> colors = {"#ca5c45", "#326da2", "#db9c30", "#459984",
                                              "#805cb1", "#e1af62", "#79ab49"};
        lowest_top = numeric_limits<double>::infinity();
        size_t closed_count = 0;
        Json layout_heights(Json::Array{});
        const auto emit_solution = [&](const Layout& layout) {
            if (layout.size() != model.quantity)
                return;
            double top = 0;
            for (const auto& tile : layout)
                top = max(top, tile.top());
            if (top < lowest_top) {
                lowest_top = top;
                best_solution_id = solutions.a().size() + 1;
            }
            if (top <= pb.boxH + geometric_epsilon)
                ++closed_count;
            layout_heights.push_back(top);
            solutions.push_back(model.encode(layout));
            if (opts.no_scad || !pb.cfg.produce_scad)
                return;
            preview << "if (Show == " << solutions.a().size() << ") {\n";
            for (size_t i = 0; i < layout.size(); ++i) {
                const auto& tile = layout[i];
                Json vertices(Json::Array{}), paths(Json::Array{});
                auto add_ring = [&](const vector<Vec2>& ring) {
                    Json indices(Json::Array{});
                    for (Vec2 q : ring) {
                        indices.push_back(vertices.a().size());
                        vertices.push_back(Json::Array{q.x, q.y});
                    }
                    paths.push_back(move(indices));
                };
                add_ring(tile.poly().outer);
                for (const auto& hole : tile.poly().holes)
                    add_ring(hole);
                preview << "  color(\"" << colors[i % colors.size()] << "\") translate([0,0," << tile.z
                        << "]) linear_extrude(" << tile.height << ") polygon(" << json_dump(vertices, 0)
                        << "," << json_dump(paths, 0) << ");\n";
            }
            preview << "}\n";
        };
        if (model.layout_graph_search && model.improve_after_solution && graph_search_result) {
            for (const auto& improvement : graph_search_result->improvements)
                emit_solution(improvement.layout);
        } else {
            for (const auto& [key, layout] : next)
                emit_solution(layout);
        }
        status = [&] {
            if (graph_search_result) {
                const auto& graph = *graph_search_result;
                if (graph.found && !model.improve_after_solution)
                    return "solution_limit_reached";
                if (graph.zero_lid_reached)
                    return "zero_lid_reached";
                if (graph.exhausted)
                    return "contact_groups_exhausted";
                if (graph.resource_limit_hit)
                    return "resource_limit_reached";
                if (graph.timed_out)
                    return "time_limit_reached";
                if (graph.dropped_tasks)
                    return "resource_limit_reached";
                return "frontier_incomplete";
            }
            if (lowest_top <= pb.boxH + geometric_epsilon)
                return "zero_lid_reached";
            if (first_only && !model.improve_after_solution && !solutions.a().empty())
                return "solution_limit_reached";
            if (!complete)
                return "time_limit_reached";
            if (model.use_contact_events)
                return "contact_events_exhausted";
            if (model.min_contact_faces == 2 || model.fitted_contact_bands || model.fixed_support_fallback ||
                model.geometric_packing)
                return "representatives_exhausted";
            return solutions.a().empty() ? "exhausted_no_solution" : "exhausted";
        }();
        found = solutions.a().size();
        result = Json::Object{
            {"schema", "face-tiling/v1"},
            {"status", status},
            {"first_solution_only", first_only},
            {"complete_under_contact_model", complete && model.min_contact_faces == 3 &&
                                                 !model.max_anchor_faces && !model.fitted_contact_bands &&
                                                 !model.fixed_support_fallback && !model.geometric_packing},
            {"representative_search_exhausted", complete && !model.use_contact_events},
            {"min_contact_faces", model.min_contact_faces},
            {"fitted_contact_bands", model.fitted_contact_bands},
            {"fitted_contact_fallback_only", model.fitted_contact_fallback_only},
            {"fixed_support_fallback", model.fixed_support_fallback},
            {"rectangular_cavity_filter", model.rectangular_cavity_filter},
            {"moving_cover_method",
             model.local_rect_cover ? "precomputed_local_rectangles" : "rotated_outline_sweep"},
            {"cavity_method", model.cavity_constraints ? "forbidden_region_queries" : "subtract_rectangles"},
            {"lazy_candidate_batch", model.lazy_batch},
            {"lazy_reuse_workspace", model.lazy_batch != 0 && model.lazy_reuse_workspace},
            {"geometric_packing", model.geometric_packing},
            {"improve_after_solution", model.improve_after_solution},
            {"nominal_three_contacts", model.nominal_three_contacts},
            {"batch_by_part", model.batch_by_part},
            {"phase_order", model.use_contact_groups                      ? "strict_difficulty_order"
                            : model.batch_by_part                         ? "rotating_types"
                            : model.lazy_batch || model.geometric_packing ? "part_priority"
                                                                          : "staged"},
            {"prefer_nearest_third_face", model.min_contact_faces == 2},
            {"scope",
             model.use_contact_groups
                 ? "One representative per physical contact group with bottom support. Clip fixed-heading slides and analytic two-contact paths before testing further contacts."
             : model.nominal_three_contacts
                 ? "One nominal pose per horizontal anchor and pair of nonparallel side anchors. Contact tolerances validate, and do not generate poses."
             : model.geometric_packing
                 ? "Nonoverlapping input solids at representative geometry-derived poses. Contacts rank candidates."
             : model.min_contact_faces == 2
                 ? "Three faces determine a pose. With two, solve the continuous collision and support intervals and minimize distance to a real third face."
             : model.layered
                 ? "Polygonal prisms with bottom support at floor or a prior top face and two nonparallel lateral face contacts."
                 : (model.allow_endpoint_anchor
                        ? "Pieces on the floor with one lateral contact plus an endpoint or second edge."
                        : "Pieces on the floor with two nonparallel finite edge contacts per insertion.")},
            {"allow_endpoint_anchor", model.allow_endpoint_anchor},
            {"max_placed", max_placed},
            {"rank_wide_side_contacts", model.rank_wide_contacts},
            {"preferred_side_overlap_ratio", model.ratio},
            {"min_side_overlap_ratio", model.rank_wide_contacts ? 0.0 : model.ratio},
            {"min_support_overlap_ratio", model.support_ratio},
            {"max_anchor_faces_per_part", model.max_anchor_faces},
            {"use_contour_features", model.use_contour_features},
            {"contour_anchor_min_length_mm", model.contour_anchor_min_length_mm},
            {"contour_arc_candidate_min_length_mm", model.contour_arc_candidate_min_length_mm},
            {"contour_arc_candidate_min_radius_mm", model.contour_arc_candidate_min_radius_mm},
            {"contour_arc_tangent_samples", static_cast<int64_t>(model.contour_arc_tangent_samples)},
            {"contour_circle_tangent_samples", static_cast<int64_t>(model.contour_circle_tangent_samples)},
            {"contour_circle_contact_equations", model.contour_circle_contacts},
            {"curve_geometry", curve_geometry_stats(model.input)},
            {"contour_feature_metrics", model.contour_feature_stats()},
            {"collision_geometry_source",
             "authoritative line/arc CurveProfile; derived point rings are acceleration only"},
            {"exact_concave_and_hole_geometry", true},
            {"polynomial_collision", model.polynomial_collision_stats()},
            {"cavity_metrics", model.cavity_metrics_stats()},
            {"largest_remaining_cavity_prune", model.cavity_prune_stats()},
            {"box_aabb_lookahead_prune", model.box_aabb_lookahead_stats()},
            {"candidate_reuse_probe", model.candidate_reuse_stats()},
            {"nearest_third_position_samples", 0},
            {"layout_symmetry_dedup", model.symmetry},
            {"face_equation_checks", static_cast<int64_t>(match_count)},
            {"coordinate_grid_samples", 0},
            {"angle_grid_samples", 0},
            {"threads", threads},
            {"time_budget_sec", seconds},
            {"elapsed_sec", runtime},
            {"expanded_states", static_cast<int64_t>(expanded)},
            {"duplicates", static_cast<int64_t>(duplicate)},
            {"distinct_layouts", found},
            {"allow_layers", model.layered},
            {"room_inner_mm", Json::Array{pb.boxL, pb.boxW, pb.boxH}},
            {"absolute_max_height_mm", pb.zmax},
            {"closed_lid_layout_count", closed_count},
            {"solution_heights_mm", move(layout_heights)},
            {"solutions", move(solutions)}};
        if (!model.fixed_floor_support.empty()) {
            result["fixed_floor_frame"] =
                Json::Object{{"world_z_offset_mm", model.fixed_floor_z},
                             {"world_box_height_mm", model.fixed_floor_z + pb.boxH},
                             {"world_max_height_mm", model.fixed_floor_z + pb.zmax}};
        }
        if (model.root_face_first)
            result["root_face_first_poses"] =
                static_cast<int64_t>(model.root_face_first_poses.load(memory_order_relaxed));
    }

    void append_graph_result() {
        if (graph_search_result) {
            auto remaining_json = [&](const Layout& layout) {
                Json out(Json::Object{});
                vector<int> counts(pb.parts.size());
                for (size_t t = 0; t < counts.size(); ++t)
                    counts[t] = pb.parts[t].quantity;
                for (const auto& tile : layout)
                    if (tile.type < counts.size())
                        --counts[tile.type];
                for (size_t t = 0; t < counts.size(); ++t)
                    if (counts[t] > 0)
                        out[pb.parts[t].id] = static_cast<int64_t>(counts[t]);
                return out;
            };
            Json graphics_events(Json::Array{});
            size_t accepted_layouts_shown = 0;
            for (size_t ei = 0; ei < graph_search_result->arrangement_audits.size(); ++ei) {
                const auto& audit = graph_search_result->arrangement_audits[ei];
                Json event(Json::Object{});
                event["kind"] = audit.kind;
                event["new_layout"] = audit.new_layout;
                event["elapsed_sec"] = audit.elapsed_sec;
                event["before_parts"] = static_cast<int64_t>(audit.before.size());
                event["after_parts"] = static_cast<int64_t>(audit.after.size());
                event["preserved_unrelated_parts"] = static_cast<int64_t>(audit.preserved);
                event["target_added_count"] = static_cast<int64_t>(audit.target_added);
                event["changed_pose_part_count"] = static_cast<int64_t>(audit.changed_from.size());
                event["requested_release_count"] = static_cast<int64_t>(audit.requested_release.size());
                event["release_closure_count"] = static_cast<int64_t>(audit.release_closure.size());
                event["support_closure_added"] =
                    static_cast<int64_t>(audit.release_closure.size() > audit.requested_release.size()
                                             ? audit.release_closure.size() - audit.requested_release.size()
                                             : 0);
                Json requested(Json::Array{}), closure(Json::Array{}), sequence(Json::Array{});
                for (size_t index : audit.requested_release)
                    if (index < audit.before.size())
                        requested.push_back(pb.parts[audit.before[index].type].id);
                for (size_t index : audit.release_closure)
                    if (index < audit.before.size())
                        closure.push_back(pb.parts[audit.before[index].type].id);
                for (size_t type : audit.release_sequence_types)
                    if (type < pb.parts.size())
                        sequence.push_back(pb.parts[type].id);
                event["requested_release_parts"] = move(requested);
                event["release_closure_parts"] = move(closure);
                event["release_sequence_types"] = move(sequence);
                if (audit.target_type < pb.parts.size())
                    event["target_type_id"] = pb.parts[audit.target_type].id;
                Json changed(Json::Array{});
                map<size_t, deque<size_t>> available_after;
                for (size_t idx : audit.changed_to)
                    if (idx < audit.after.size())
                        available_after[audit.after[idx].type].push_back(idx);
                for (size_t from_idx : audit.changed_from) {
                    if (from_idx >= audit.before.size())
                        continue;
                    Json row(Json::Object{});
                    row["before_index"] = static_cast<int64_t>(from_idx);
                    row["before"] = probe_tile_json(model, audit.before[from_idx]);
                    auto found = available_after.find(audit.before[from_idx].type);
                    if (found != available_after.end() && !found->second.empty()) {
                        const size_t to_idx = found->second.front();
                        found->second.pop_front();
                        row["after_index"] = static_cast<int64_t>(to_idx);
                        row["after"] = probe_tile_json(model, audit.after[to_idx]);
                    }
                    changed.push_back(move(row));
                }
                event["changed_pose_parts"] = move(changed);
                const bool show_layout = ei < 4 || (audit.new_layout && accepted_layouts_shown < 12);
                if (show_layout) {
                    Json before(Json::Array{}), after(Json::Array{});
                    for (const auto& tile : audit.before)
                        before.push_back(probe_tile_json(model, tile));
                    for (const auto& tile : audit.after)
                        after.push_back(probe_tile_json(model, tile));
                    event["before_layout"] = move(before);
                    event["after_layout"] = move(after);
                    if (audit.new_layout)
                        ++accepted_layouts_shown;
                }
                graphics_events.push_back(move(event));
            }
            Json batches(Json::Object{});
            for (size_t t = 0; t < graph_search_result->type_batches.size(); ++t)
                if (graph_search_result->type_batches[t])
                    batches[pb.parts[t].id] = static_cast<int64_t>(graph_search_result->type_batches[t]);
            auto node_event_json = [&](const LayoutGraphNodeEvent& event) {
                Json row(Json::Object{});
                row["node_id"] = static_cast<int64_t>(event.id);
                row["parent_id"] = event.parent_id == numeric_limits<size_t>::max()
                                       ? Json(nullptr)
                                       : Json(static_cast<int64_t>(event.parent_id));
                row["operation"] = event.operation;
                if (event.target_type < pb.parts.size())
                    row["target_type_id"] = pb.parts[event.target_type].id;
                row["parts"] = static_cast<int64_t>(event.parts);
                row["elapsed_sec"] = event.elapsed_sec;
                Json placements(Json::Array{});
                for (const auto& tile : event.layout)
                    placements.push_back(probe_tile_json(model, tile));
                row["layout"] = move(placements);
                return row;
            };
            Json example_chain(Json::Array{});
            for (const auto& event : graph_search_result->example_chain)
                example_chain.push_back(node_event_json(event));
            Json graph(Json::Object{});
            graph["schema"] = "face-layout-graph-search/v1";
            graph["mode"] = "single_step_floating_layout_graph";
            graph["start"] =
                graph_search_result->seed_parts == 0
                    ? (graph_search_result->explicit_seed ? "explicit_empty_layout" : "empty_box")
                    : "layout_seed";
            graph["start_parts"] = static_cast<int64_t>(graph_search_result->seed_parts);
            graph["explicit_seed"] = graph_search_result->explicit_seed;
            if (!graph_search_result->seed_file.empty())
                graph["seed_file"] = graph_search_result->seed_file;
            graph["node"] = "valid_partial_box_layout";
            graph["edges"] = Json(Json::Array{"add_one_part", "remove_one_part", "change_one_part_pose"});
            graph["queue_policy"] = "depth_ranked_round_robin_with_freed_space_boost_and_blocker_scan_share";
            graph["node_ownership"] = "single_shared_layout_graph";
            graph["producer_state"] = "one_shared_producer_per_node_operation";
            graph["candidate_staging"] = "bounded_immediate_graph_insertion";
            graph["queue_capacity"] = static_cast<int64_t>(graph_search_result->queue_capacity);
            graph["memory_guard_mb"] = graph_search_result->memory_guard_mb;
            graph["memory_guard_hit"] = graph_search_result->memory_guard_hit;
            graph["graph_diagnostics"] = graph_search_result->graph_diagnostics;
            if (graph_search_result->internal_lns_enabled)
                graph["internal_lns"] = graph_search_result->internal_lns_diagnostics;
            graph["found"] = graph_search_result->found;
            graph["zero_lid_reached"] = graph_search_result->zero_lid_reached;
            graph["timed_out"] = graph_search_result->timed_out;
            graph["exhausted"] = graph_search_result->exhausted;
            graph["interrupted_generations"] = graph_search_result->interrupted_generations;
            graph["max_placed"] = static_cast<int64_t>(graph_search_result->max_placed);
            graph["max_placed_remaining"] = remaining_json(graph_search_result->max_placed_layout);
            graph["best_partial_parts"] = static_cast<int64_t>(graph_search_result->best_layout.size());
            graph["best_partial_remaining"] = remaining_json(graph_search_result->best_layout);
            graph["first_advance_sec"] = graph_search_result->first_advance_sec;
            graph["unique_layouts"] = static_cast<int64_t>(graph_search_result->unique_layouts);
            graph["expanded_tasks"] = static_cast<int64_t>(graph_search_result->expanded);
            graph["generated_children"] = static_cast<int64_t>(graph_search_result->generated);
            graph["add_edges"] = static_cast<int64_t>(graph_search_result->add_edges);
            graph["single_release_add_edges"] =
                static_cast<int64_t>(graph_search_result->single_release_edges);
            graph["joint_release_add_edges"] = static_cast<int64_t>(graph_search_result->joint_release_edges);
            graph["validated_rearrangements"] =
                static_cast<int64_t>(graph_search_result->validated_rearrangements);
            graph["accepted_rearrangement_layouts"] =
                static_cast<int64_t>(graph_search_result->accepted_rearrangements);
            graph["duplicate_edges"] = static_cast<int64_t>(graph_search_result->duplicate_edges);
            graph["unfinished_candidate_generations"] =
                static_cast<int64_t>(graph_search_result->unfinished_candidate_generations);
            graph["unfinished_rearrangements"] =
                static_cast<int64_t>(graph_search_result->unfinished_rearrangements);
            graph["candidate_cache_hits"] = static_cast<int64_t>(graph_search_result->candidate_cache_hits);
            graph["candidate_cache_misses"] =
                static_cast<int64_t>(graph_search_result->candidate_cache_misses);
            graph["recovery_trials"] = static_cast<int64_t>(graph_search_result->recovery_trials);
            graph["pending_tasks_at_exit"] = static_cast<int64_t>(graph_search_result->pending_tasks);
            graph["queue_dropped_tasks"] = static_cast<int64_t>(graph_search_result->queue_dropped);
            graph["equations_auxiliary"] = static_cast<int64_t>(graph_search_result->equations);
            graph["target_cavity_probe_calls"] =
                static_cast<int64_t>(graph_search_result->target_probe_calls);
            graph["target_cavity_probe_hits"] = static_cast<int64_t>(graph_search_result->target_probe_hits);
            graph["target_cavity_probe_interrupted"] =
                static_cast<int64_t>(graph_search_result->target_probe_interrupted);
            graph["support_closure_additions"] =
                static_cast<int64_t>(graph_search_result->support_closure_additions);
            {
                graph["floating_search_nodes"] = true;
                graph["support_required_during_search"] = false;
                graph["auto_drop_during_search"] = false;
                graph["gravity_drop_after_complete"] = true;
                Json progress(Json::Array{});
                for (const auto& [parts, seconds] : graph_search_result->first_part_count_sec)
                    progress.push_back(
                        Json::Object{{"parts", static_cast<int64_t>(parts)}, {"first_seen_sec", seconds}});
                graph["progress_by_part_count"] = move(progress);
                if (model.improve_after_solution) {
                    Json::Array improvements;
                    for (const auto& improvement : graph_search_result->improvements) {
                        improvements.push_back(Json::Object{
                            {"elapsed_sec", improvement.elapsed_sec},
                            {"lid_lift_mm", improvement.lid_lift_mm},
                            {"world_height_mm", model.fixed_floor_z + layout_height(improvement.layout)}});
                    }
                    graph["lid_improvements"] = move(improvements);
                }
                graph["single_step_add_edges"] =
                    static_cast<int64_t>(graph_search_result->single_step_add_edges);
                graph["single_step_remove_edges"] =
                    static_cast<int64_t>(graph_search_result->single_step_remove_edges);
                graph["single_step_move_edges"] =
                    static_cast<int64_t>(graph_search_result->single_step_move_edges);
                graph["executed_move_edges"] = static_cast<int64_t>(graph_search_result->executed_move_edges);
                graph["move_tasks_scheduled"] = static_cast<int64_t>(graph_search_result->move_tasks);
                graph["neighbor_scans"] = static_cast<int64_t>(graph_search_result->neighbor_scans);
                graph["neighbor_pages_read"] = static_cast<int64_t>(graph_search_result->neighbor_pages);
                graph["neighbor_target_tasks"] =
                    static_cast<int64_t>(graph_search_result->neighbor_target_tasks);
                graph["neighbor_continuation_started"] =
                    static_cast<int64_t>(graph_search_result->neighbor_continuation_started);
                graph["neighbor_continuation_children"] =
                    static_cast<int64_t>(graph_search_result->neighbor_continuation_children);
                graph["neighbor_continuation_enabled"] = graph_search_result->neighbor_continuation_enabled;
                graph["neighbor_continuation_mode"] = graph_search_result->neighbor_continuation_enabled
                                                          ? "link_and_add_continuation"
                                                          : "link_only";
                graph["neighbor_matches"] = static_cast<int64_t>(graph_search_result->neighbor_matches);
                graph["neighbor_new_links"] = static_cast<int64_t>(graph_search_result->neighbor_new_links);
                graph["candidate_order_randomized"] = graph_search_result->candidate_order_randomized;
                graph["candidate_random_seed"] =
                    static_cast<int64_t>(graph_search_result->candidate_random_seed);
                graph["hard_height_prune"] = Json(Json::Object{
                    {"enabled", graph_search_result->hard_height_prune_enabled},
                    {"policy", "reject_new_nodes_above_live_incumbent_and_skip_obsolete_queued_nodes"},
                    {"final_height_limit_mm", graph_search_result->final_height_limit_mm},
                    {"pruned_children", static_cast<int64_t>(graph_search_result->height_pruned_children)},
                    {"complete_candidates_rejected_at_threshold",
                     static_cast<int64_t>(graph_search_result->complete_layouts_rejected_at_threshold)},
                    {"incumbent_rediscoveries",
                     static_cast<int64_t>(graph_search_result->incumbent_rediscoveries)},
                    {"skipped_obsolete_tasks",
                     static_cast<int64_t>(graph_search_result->obsolete_tasks_skipped)},
                    {"purged_obsolete_tasks",
                     static_cast<int64_t>(graph_search_result->obsolete_tasks_purged)},
                    {"final_active_nodes", static_cast<int64_t>(graph_search_result->final_active_nodes)},
                    {"final_obsolete_nodes", static_cast<int64_t>(graph_search_result->final_obsolete_nodes)},
                    {"incumbent_files_written",
                     static_cast<int64_t>(graph_search_result->incumbent_files_written)}});
                graph["wall_escape"] = Json(Json::Object{
                    {"enabled", graph_search_result->wall_escape_enabled},
                    {"policy", "stagnation_triggered_macro_remove_and_focused_readd"},
                    {"completeness", "heuristic_not_global_proof"},
                    {"stagnation_expansions",
                     static_cast<int64_t>(graph_search_result->wall_stagnation_expansions)},
                    {"wall_events", static_cast<int64_t>(graph_search_result->wall_events)},
                    {"escape_trials", static_cast<int64_t>(graph_search_result->escape_trials)},
                    {"removed_parts", static_cast<int64_t>(graph_search_result->escape_removed_parts)},
                    {"focused_add_tasks", static_cast<int64_t>(graph_search_result->escape_add_tasks)},
                    {"escape_improvements", static_cast<int64_t>(graph_search_result->escape_improvements)},
                    {"max_escape_level", static_cast<int64_t>(graph_search_result->wall_max_escape_level)},
                    {"full_restarts", static_cast<int64_t>(graph_search_result->wall_full_restarts)},
                    {"repair_lateral_limit", static_cast<int64_t>(graph_search_result->repair_lateral_limit)},
                    {"repair_lateral_rejections",
                     static_cast<int64_t>(graph_search_result->repair_lateral_rejections)}});
                graph["graph_node_limit_hit"] = graph_search_result->resource_limit_hit;
                graph["validated_single_step_adjustments"] = static_cast<int64_t>(
                    graph_search_result->single_step_add_edges +
                    graph_search_result->single_step_remove_edges + graph_search_result->executed_move_edges);
                graph["blocker_scans"] = static_cast<int64_t>(graph_search_result->blocker_scans);
                graph["index_full_lookups"] = static_cast<int64_t>(graph_search_result->index_full_lookups);
                graph["index_drop_lookups"] = static_cast<int64_t>(graph_search_result->index_drop_lookups);
                graph["index_full_hits"] = static_cast<int64_t>(graph_search_result->index_full_hits);
                graph["index_drop_hits"] = static_cast<int64_t>(graph_search_result->index_drop_hits);
                graph["index_bucket_nodes_visited"] =
                    static_cast<int64_t>(graph_search_result->index_bucket_nodes_visited);
                graph["index_neighbor_queries"] =
                    static_cast<int64_t>(graph_search_result->index_neighbor_queries);
                graph["index_explicit_edges"] =
                    static_cast<int64_t>(graph_search_result->index_explicit_edges);
                graph["index_peak_drop_bucket"] =
                    static_cast<int64_t>(graph_search_result->index_peak_bucket);
                graph["candidate_generation_sec"] = graph_search_result->candidate_generation_sec;
                const auto& phase_totals = graph_search_result->candidate_phase_totals;
                const auto phase_ns = [&](ProfilePhase phase) {
                    return phase_totals.ns[static_cast<size_t>(phase)];
                };
                const uint64_t feature_exposure_ns = phase_ns(ProfilePhase::feature_exposure);
                const uint64_t catalog_index_ns = phase_ns(ProfilePhase::contact_index);
                const uint64_t contact_pair_scan_ns = phase_ns(ProfilePhase::contact_pairs);
                const uint64_t slide_collision_ns = phase_ns(ProfilePhase::slide_collision_sweep);
                const uint64_t equation_solve_ns = phase_ns(ProfilePhase::equations);
                const uint64_t vertical_interval_ns = phase_ns(ProfilePhase::vertical_intervals);
                const uint64_t pose_validation_ns =
                    phase_ns(ProfilePhase::pose_validation) + phase_ns(ProfilePhase::fit_bounds) +
                    phase_ns(ProfilePhase::polygon_collision) + phase_ns(ProfilePhase::horizontal_overlap);
                const uint64_t candidate_dedup_ns = phase_ns(ProfilePhase::candidate_dedup);
                const uint64_t attributed_ns = feature_exposure_ns + catalog_index_ns + contact_pair_scan_ns +
                                               slide_collision_ns + equation_solve_ns + vertical_interval_ns +
                                               pose_validation_ns + candidate_dedup_ns;
                uint64_t profiled_total_ns = 0;
                for (const auto ns : phase_totals.ns)
                    profiled_total_ns += ns;
                const uint64_t measured_total_ns =
                    static_cast<uint64_t>(max(0., graph_search_result->candidate_generation_sec) * 1e9);
                const uint64_t unattributed_ns =
                    measured_total_ns > attributed_ns ? measured_total_ns - attributed_ns : 0;
                Json exclusive_phases(Json::Object{});
                exclusive_phases["feature_exposure_checks"] = feature_exposure_ns / 1e9;
                exclusive_phases["catalog_index"] = catalog_index_ns / 1e9;
                exclusive_phases["contact_pair_scan"] = contact_pair_scan_ns / 1e9;
                exclusive_phases["slide_trim_and_collision_sweep"] = slide_collision_ns / 1e9;
                exclusive_phases["equation_solving"] = equation_solve_ns / 1e9;
                exclusive_phases["vertical_interval_solving"] = vertical_interval_ns / 1e9;
                exclusive_phases["pose_validation"] = pose_validation_ns / 1e9;
                exclusive_phases["candidate_dedup"] = candidate_dedup_ns / 1e9;
                exclusive_phases["attributed_sum"] = attributed_ns / 1e9;
                exclusive_phases["unattributed"] = unattributed_ns / 1e9;
                exclusive_phases["attributed_plus_unattributed"] = (attributed_ns + unattributed_ns) / 1e9;
                exclusive_phases["profiled_total"] = profiled_total_ns / 1e9;
                exclusive_phases["profiler_measurement_gap"] =
                    max(0., graph_search_result->candidate_generation_sec - profiled_total_ns / 1e9);
                exclusive_phases["measured_candidate_generation"] =
                    graph_search_result->candidate_generation_sec;
                Json candidate_timing(Json::Object{});
                candidate_timing["catalog_builds"] =
                    static_cast<int64_t>(graph_search_result->catalog_builds);
                candidate_timing["catalog_reuses"] =
                    static_cast<int64_t>(graph_search_result->catalog_reuses);
                candidate_timing["catalog_build_sec"] = graph_search_result->catalog_build_sec;
                candidate_timing["planar_solves"] = static_cast<int64_t>(graph_search_result->planar_solves);
                candidate_timing["planar_solve_sec"] = graph_search_result->planar_solve_sec;
                candidate_timing["z_interval_queries"] =
                    static_cast<int64_t>(graph_search_result->z_interval_queries);
                candidate_timing["z_interval_cache_hits"] =
                    static_cast<int64_t>(graph_search_result->z_interval_cache_hits);
                candidate_timing["z_interval_sec"] = graph_search_result->z_interval_sec;
                candidate_timing["candidate_validation_checks"] =
                    static_cast<int64_t>(graph_search_result->validation_checks);
                candidate_timing["candidate_validation_sec"] = graph_search_result->validation_sec;
                candidate_timing["catalog_resumes"] =
                    static_cast<int64_t>(graph_search_result->catalog_resumes);
                candidate_timing["completed_segment_skips"] =
                    static_cast<int64_t>(graph_search_result->completed_segment_skips);
                candidate_timing["dropped_tasks"] = static_cast<int64_t>(graph_search_result->dropped_tasks);
                candidate_timing["exclusive_phase_seconds"] = move(exclusive_phases);
                graph["candidate_timing_breakdown"] = move(candidate_timing);
                graph["beam_search"] = Json(Json::Object{
                    {"enabled", graph_search_result->beam_enabled},
                    {"mode", graph_search_result->beam_mode},
                    {"policy", graph_search_result->strict_layer_barrier
                                   ? "strict_add_only_layer_barrier_iterative_widening"
                                   : "per_depth_online_beam_iterative_widening"},
                    {"start_width", static_cast<int64_t>(graph_search_result->beam_width_start)},
                    {"final_width", static_cast<int64_t>(graph_search_result->beam_width_final)},
                    {"passes", static_cast<int64_t>(graph_search_result->beam_passes)},
                    {"deferred_nodes", static_cast<int64_t>(graph_search_result->beam_deferred_nodes)},
                    {"promoted_nodes", static_cast<int64_t>(graph_search_result->beam_promoted_nodes)},
                    {"frontier_exhausted", graph_search_result->beam_frontier_exhausted},
                    {"width_cap_hit", graph_search_result->beam_width_cap_hit},
                    {"strict_layer_barrier", graph_search_result->strict_layer_barrier},
                    {"strict_layers_processed",
                     static_cast<int64_t>(graph_search_result->strict_layers_processed)},
                    {"strict_new_nodes_expanded",
                     static_cast<int64_t>(graph_search_result->strict_new_nodes_expanded)},
                    {"strict_suppressed_local_tasks",
                     static_cast<int64_t>(graph_search_result->strict_suppressed_local_tasks)},
                    {"strict_height_pruned_nodes",
                     static_cast<int64_t>(graph_search_result->strict_height_pruned_nodes)},
                    {"post_beam_repair_ran", graph_search_result->post_beam_repair_ran},
                    {"post_beam_repair_seeded_tasks",
                     static_cast<int64_t>(graph_search_result->post_beam_repair_seeded_tasks)},
                    {"post_beam_repair_expanded_tasks",
                     static_cast<int64_t>(graph_search_result->post_beam_repair_expanded_tasks)}});
                graph["height_repair"] = Json(Json::Object{
                    {"enabled", graph_search_result->height_repair_enabled},
                    {"policy", "after_incumbent_over_limit_moves_only_non_increasing_top"},
                    {"completeness", "heuristic_not_global_proof"},
                    {"nodes_started", static_cast<int64_t>(graph_search_result->height_repair_nodes_started)},
                    {"moves_scheduled",
                     static_cast<int64_t>(graph_search_result->height_repair_moves_scheduled)},
                    {"children_kept", static_cast<int64_t>(graph_search_result->height_repair_children)},
                    {"lateral_children",
                     static_cast<int64_t>(graph_search_result->height_repair_lateral_children)},
                    {"lateral_rejections",
                     static_cast<int64_t>(graph_search_result->repair_lateral_rejections)},
                    {"lateral_limit", static_cast<int64_t>(graph_search_result->repair_lateral_limit)},
                    {"down_children", static_cast<int64_t>(graph_search_result->height_repair_down_children)},
                    {"upward_rejections",
                     static_cast<int64_t>(graph_search_result->height_repair_upward_rejections)},
                    {"failed_nodes", static_cast<int64_t>(graph_search_result->height_repair_failed_nodes)},
                    {"limit_updates", static_cast<int64_t>(graph_search_result->height_limit_updates)},
                    {"final_height_limit_mm", graph_search_result->final_height_limit_mm}});
                Json axis_box_routing = Json(Json::Object{
                    {"precheck_calls", static_cast<int64_t>(graph_search_result->axis_box_precheck_calls)},
                    {"precheck_rejections",
                     static_cast<int64_t>(graph_search_result->axis_box_precheck_rejections)},
                    {"precheck_accepts",
                     static_cast<int64_t>(graph_search_result->axis_box_precheck_accepts)},
                    {"exact_aabb_fallback_calls",
                     static_cast<int64_t>(graph_search_result->axis_box_fallback_calls)},
                    {"exact_aabb_fallback_poses",
                     static_cast<int64_t>(graph_search_result->axis_box_fallback_poses)},
                    {"blocker_single_removal_checks",
                     static_cast<int64_t>(graph_search_result->axis_box_blocker_checks)},
                    {"single_removal_openers",
                     static_cast<int64_t>(graph_search_result->axis_box_single_opening_blockers)},
                    {"unique_opening_layouts",
                     static_cast<int64_t>(graph_search_result->axis_box_opening_layouts)},
                    {"pair_release_scans",
                     static_cast<int64_t>(graph_search_result->axis_box_pair_release_scans)},
                    {"pair_release_nodes",
                     static_cast<int64_t>(graph_search_result->axis_box_pair_release_nodes)},
                    {"targeted_pair_attempts",
                     static_cast<int64_t>(graph_search_result->axis_box_targeted_pair_attempts)},
                    {"targeted_pair_success",
                     static_cast<int64_t>(graph_search_result->axis_box_targeted_pair_success)}});
                Json axis_box_openers(Json::Array{});
                for (const size_t type : graph_search_result->axis_box_single_opener_types)
                    if (type < pb.parts.size())
                        axis_box_openers.push_back(pb.parts[type].id);
                axis_box_routing["single_removal_opener_type_ids"] = move(axis_box_openers);
                graph["axis_box_target_routing"] = move(axis_box_routing);
                // Backward-compatible alias for the previous technology-only run.
                graph["technology_target_routing"] = graph["axis_box_target_routing"];
                graph["queue_peak"] = static_cast<int64_t>(graph_search_result->queue_peak);
                graph["queue_dropped_tasks"] = static_cast<int64_t>(graph_search_result->dropped_tasks);
                graph["truncated_tasks"] = static_cast<int64_t>(graph_search_result->truncated_tasks);
                graph["failure_reason"] = graph_search_result->failure_reason;
                graph["root_first_candidates"] =
                    static_cast<int64_t>(graph_search_result->root_first_candidates);
                graph["root_first_contact_equations"] =
                    static_cast<int64_t>(graph_search_result->root_first_equations);
                graph["node_events_recorded"] = static_cast<int64_t>(graph_search_result->node_events.size());
                graph["example_node_chain"] = move(example_chain);
                Json move_chain(Json::Array{});
                for (const auto& event : graph_search_result->move_then_add_chain)
                    move_chain.push_back(node_event_json(event));
                graph["move_then_add_chain"] = move(move_chain);
                Json move_examples(Json::Array{});
                for (const auto& audit : graph_search_result->move_examples) {
                    Json row(Json::Object{});
                    row["kind"] = audit.kind;
                    row["moved_type_id"] = audit.target_type < pb.parts.size()
                                               ? Json(pb.parts[audit.target_type].id)
                                               : Json(nullptr);
                    row["before_parts"] = static_cast<int64_t>(audit.before.size());
                    row["after_parts"] = static_cast<int64_t>(audit.after.size());
                    row["preserved_unrelated_parts"] = static_cast<int64_t>(audit.preserved);
                    row["changed_pose_part_count"] = static_cast<int64_t>(audit.changed_from.size());
                    row["elapsed_sec"] = audit.elapsed_sec;
                    Json changed(Json::Array{});
                    map<size_t, deque<size_t>> available_after;
                    for (size_t index : audit.changed_to)
                        if (index < audit.after.size())
                            available_after[audit.after[index].type].push_back(index);
                    for (size_t from_index : audit.changed_from) {
                        if (from_index >= audit.before.size())
                            continue;
                        Json item(Json::Object{});
                        item["before_index"] = static_cast<int64_t>(from_index);
                        item["before"] = probe_tile_json(model, audit.before[from_index]);
                        auto found = available_after.find(audit.before[from_index].type);
                        if (found != available_after.end() && !found->second.empty()) {
                            const size_t to_index = found->second.front();
                            found->second.pop_front();
                            item["after_index"] = static_cast<int64_t>(to_index);
                            item["after"] = probe_tile_json(model, audit.after[to_index]);
                        }
                        changed.push_back(move(item));
                    }
                    row["changed_pose_parts"] = move(changed);
                    Json before(Json::Array{}), after(Json::Array{});
                    for (const auto& tile : audit.before)
                        before.push_back(probe_tile_json(model, tile));
                    for (const auto& tile : audit.after)
                        after.push_back(probe_tile_json(model, tile));
                    row["before_layout"] = move(before);
                    row["after_layout"] = move(after);
                    move_examples.push_back(move(row));
                }
                graph["move_examples"] = move(move_examples);
                Json neighbor_resume(Json::Array{});
                for (const auto& example : graph_search_result->neighbor_resume_examples) {
                    Json row(Json::Object{});
                    row["source_node_id"] = static_cast<int64_t>(example.source_node_id);
                    row["neighbor_node_id"] = static_cast<int64_t>(example.neighbor_node_id);
                    if (example.target_type < pb.parts.size())
                        row["target_type_id"] = pb.parts[example.target_type].id;
                    row["drop_bucket_offset"] = static_cast<int64_t>(example.bucket_offset);
                    row["reused_existing_progress"] = example.reused_existing_progress;
                    row["neighbor_parts"] = static_cast<int64_t>(example.parts);
                    row["elapsed_sec"] = example.elapsed_sec;
                    neighbor_resume.push_back(move(row));
                }
                graph["neighbor_resume_examples"] = move(neighbor_resume);
                Json floating_examples(Json::Array{});
                for (const auto& event : graph_search_result->floating_node_examples)
                    floating_examples.push_back(node_event_json(event));
                graph["floating_node_examples"] = move(floating_examples);
                Json remove_examples(Json::Array{});
                for (const auto& audit : graph_search_result->remove_preservation_examples) {
                    Json row(Json::Object{});
                    row["kind"] = audit.kind;
                    row["removed_type_id"] = audit.target_type < pb.parts.size()
                                                 ? Json(pb.parts[audit.target_type].id)
                                                 : Json(nullptr);
                    row["before_parts"] = static_cast<int64_t>(audit.before.size());
                    row["after_parts"] = static_cast<int64_t>(audit.after.size());
                    row["preserved_unrelated_parts"] = static_cast<int64_t>(audit.preserved);
                    row["elapsed_sec"] = audit.elapsed_sec;
                    Json before(Json::Array{}), after(Json::Array{});
                    for (const auto& tile : audit.before)
                        before.push_back(probe_tile_json(model, tile));
                    for (const auto& tile : audit.after)
                        after.push_back(probe_tile_json(model, tile));
                    row["before_layout"] = move(before);
                    row["after_layout"] = move(after);
                    remove_examples.push_back(move(row));
                }
                graph["remove_preservation_examples"] = move(remove_examples);
                if (graph_search_result->found) {
                    Json floating(Json::Array{});
                    for (const auto& tile : graph_search_result->floating_solution)
                        floating.push_back(probe_tile_json(model, tile));
                    graph["floating_solution_before_gravity_drop"] = move(floating);
                }
            }
            graph["type_candidate_child_counts"] = move(batches);
            Json attempts(Json::Object{});
            for (size_t t = 0; t < graph_search_result->type_attempts.size(); ++t)
                if (graph_search_result->type_attempts[t])
                    attempts[pb.parts[t].id] = static_cast<int64_t>(graph_search_result->type_attempts[t]);
            graph["type_candidate_generation_attempts"] = move(attempts);
            graph["rearrangement_events"] = move(graphics_events);
            result["layout_graph_search"] = move(graph);
            result["search_start"] = Json::Object{
                {"mode", graph_search_result->seed_parts == 0
                             ? (graph_search_result->explicit_seed ? "explicit_empty_layout" : "empty_box")
                             : "layout_seed"},
                {"parts", static_cast<int64_t>(graph_search_result->seed_parts)},
                {"seed_file",
                 graph_search_result->explicit_seed ? Json(graph_search_result->seed_file) : Json(nullptr)}};
            result["result_record_policy"] =
                "first complete solution, then only complete layouts with strictly lower gravity-dropped top height";
            result["max_placed"] = static_cast<int64_t>(state.max_placed);
            result["max_placed_layout"] = model.encode(graph_search_result->max_placed_layout);
            result["max_placed_remaining"] = remaining_json(graph_search_result->max_placed_layout);
            result["best_partial_parts"] = static_cast<int64_t>(graph_search_result->best_layout.size());
            result["best_partial_remaining"] = remaining_json(graph_search_result->best_layout);
            result["first_advance_sec"] = graph_search_result->first_advance_sec;
            if (!graph_search_result->type_attempts.empty()) {
                Json batches_alias(Json::Object{});
                for (size_t t = 0; t < graph_search_result->type_attempts.size(); ++t)
                    if (graph_search_result->type_attempts[t])
                        batches_alias[pb.parts[t].id] =
                            static_cast<int64_t>(graph_search_result->type_attempts[t]);
                result["part_batches"] = move(batches_alias);
            }
            Json workers(Json::Array{});
            workers.push_back(
                Json::Object{{"expanded", static_cast<int64_t>(graph_search_result->expanded)},
                             {"registered", static_cast<int64_t>(graph_search_result->generated)},
                             {"duplicates", static_cast<int64_t>(graph_search_result->duplicate_edges)},
                             {"batches", static_cast<int64_t>(graph_search_result->expanded)},
                             {"backtracks", 0},
                             {"same_depth_switches", 0},
                             {"yielded_batches", 0}});
            result["worker_stats"] = move(workers);
            result["peak_active_workers"] = static_cast<int64_t>(threads);
        }
    }

    int finalize() {
        auto& [pending, next, deepest_partial, discovered, expanded, duplicate, match_count, max_placed,
               prior_seconds, cursors] = state;
        if (first_only) {
            result["unique_states"] = discovered.size();
            if (model.use_contact_events)
                result["contact_events"] = Json::Object{
                    {"fixed_angle_pairs", model.contact_event_pairs.load(memory_order_relaxed)},
                    {"exact_slide_sweeps", model.exact_contact_slides.load(memory_order_relaxed)},
                    {"surviving_exact_slides", model.surviving_contact_slides.load(memory_order_relaxed)},
                    {"inner_cover_slide_checks",
                     static_cast<int64_t>(model.inner_cover_slide_checks.load(memory_order_relaxed))},
                    {"inner_cover_slide_prunes",
                     static_cast<int64_t>(model.inner_cover_slide_prunes.load(memory_order_relaxed))},
                    {"circle_center_pairs", model.contact_event_circle_pairs.load(memory_order_relaxed)},
                    {"angular_triples", model.contact_event_triples.load(memory_order_relaxed)},
                    {"accepted_poses", model.contact_event_candidates.load(memory_order_relaxed)}};
            if (model.use_contact_groups) {
                Json::Array difficulty_order;
                for (size_t type : model.lazy_type_order)
                    difficulty_order.emplace_back(
                        Json::Object{{"type_id", pb.parts[type].id},
                                     {"score", contact_group_difficulty[type].score},
                                     {"area_ratio", contact_group_difficulty[type].area_ratio},
                                     {"volume_ratio", contact_group_difficulty[type].volume_ratio},
                                     {"slenderness", contact_group_difficulty[type].slenderness},
                                     {"deferred", deferred.contains(type)}});
                result["part_difficulty_score"] = part_difficulty_metric;
                result["part_difficulty_order"] = move(difficulty_order);
                result["contact_face_roles"] = model.contact_face_roles();
                Json::Array equivalent_flip_types;
                for (size_t type = 0; type < model.shapes.size(); ++type)
                    if (any_of(model.shapes[type].begin(), model.shapes[type].end(),
                               [](const Form& form) { return form.covers_equivalent_flip; }))
                        equivalent_flip_types.emplace_back(pb.parts[type].id);
                result["contact_groups"] = Json::Object{
                    {"physical_groups", model.contact_group_count.load(memory_order_relaxed)},
                    {"pose_proposals", model.contact_pose_proposals.load(memory_order_relaxed)},
                    {"poses_proved_blocked", model.contact_pose_screened.load(memory_order_relaxed)},
                    {"full_fit_checks", model.contact_pose_fits.load(memory_order_relaxed)},
                    {"exact_pose_fit_reuses", model.contact_pose_fit_reuses.load(memory_order_relaxed)},
                    {"paths_proved_blocked", model.contact_path_collision_prunes.load(memory_order_relaxed)},
                    {"fallback_poses", model.contact_group_fallbacks.load(memory_order_relaxed)},
                    {"two_contact_paths", model.contact_paths_started.load(memory_order_relaxed)},
                    {"surviving_two_contact_paths", model.contact_paths_survived.load(memory_order_relaxed)},
                    {"path_scalar_roots", model.contact_path_roots.load(memory_order_relaxed)},
                    {"mixed_paths", model.mixed_paths_started.load(memory_order_relaxed)},
                    {"surviving_mixed_paths", model.mixed_paths_survived.load(memory_order_relaxed)},
                    {"equivalent_flip_types", move(equivalent_flip_types)}};
            }
            if (!graph_search_result)
                result["peak_active_workers"] = dfs.peak_active;
            if (opts.debug_profile) {
                result["debug_profile"] = debug_report(dfs, runtime - prior_seconds);
                cout << "debug_profile_final " << json_dump(result.at("debug_profile"), 0) << endl;
            }
            if (deferred.quantity) {
                Json ids(Json::Array{});
                for (size_t type = 0; type < pb.parts.size(); ++type)
                    if (deferred.contains(type))
                        ids.push_back(pb.parts[type].id);
                result["deferred_types"] = move(ids);
                result["non_deferred_total"] = model.quantity - deferred.quantity;
                size_t max_non_deferred = dfs.max_non_deferred;
                if (found)
                    max_non_deferred = model.quantity - deferred.quantity;
                result["max_non_deferred_placed"] =
                    max(max_non_deferred, deepest_partial.size() - deferred.count(deepest_partial));
            }
            vector<uint64_t> part_batches(model.shapes.size());
            CavityStats cavity;
            Json workers(Json::Array{});
            for (const auto& w : dfs.workers) {
                workers.push_back(
                    Json::Object{{"expanded", static_cast<int64_t>(w.expanded)},
                                 {"registered", static_cast<int64_t>(w.registered)},
                                 {"duplicates", static_cast<int64_t>(w.duplicates)},
                                 {"batches", static_cast<int64_t>(w.batches)},
                                 {"backtracks", static_cast<int64_t>(w.backtracks)},
                                 {"same_depth_switches", static_cast<int64_t>(w.same_depth_switches)},
                                 {"yielded_batches", static_cast<int64_t>(w.yielded_batches)}});
                for (size_t type = 0; type < w.part_batches.size(); ++type)
                    part_batches[type] += w.part_batches[type];
                cavity.yaws += w.cavity.yaws;
                cavity.rejected_yaws += w.cavity.rejected_yaws;
                cavity.rejected_horizontal_yaws += w.cavity.rejected_horizontal_yaws;
                cavity.rejected_pairs += w.cavity.rejected_pairs;
                cavity.visited_pairs += w.cavity.visited_pairs;
                cavity.rejected_origins += w.cavity.rejected_origins;
                cavity.prefix_hits += w.cavity.prefix_hits;
                cavity.equivalent_empty_yaws += w.cavity.equivalent_empty_yaws;
                cavity.moving_cover_cache_hits += w.cavity.moving_cover_cache_hits;
                cavity.moving_cover_cache_misses += w.cavity.moving_cover_cache_misses;
            }
            if (!graph_search_result)
                result["worker_stats"] = move(workers);
            if (model.geometric_packing && model.rectangular_cavity_filter)
                result["cavity_screen"] = Json::Object{
                    {"yaw_checks", static_cast<int64_t>(cavity.yaws)},
                    {"rejected_yaw_checks", static_cast<int64_t>(cavity.rejected_yaws)},
                    {"rejected_horizontal_checks", static_cast<int64_t>(cavity.rejected_horizontal_yaws)},
                    {"rejected_contact_pairs", static_cast<int64_t>(cavity.rejected_pairs)},
                    {"visited_contact_pairs", static_cast<int64_t>(cavity.visited_pairs)},
                    {"rejected_origins", static_cast<int64_t>(cavity.rejected_origins)},
                    {"prefix_cache_hits", static_cast<int64_t>(cavity.prefix_hits)},
                    {"equivalent_empty_yaws", static_cast<int64_t>(cavity.equivalent_empty_yaws)},
                    {"moving_cover_cache_hits", static_cast<int64_t>(cavity.moving_cover_cache_hits)},
                    {"moving_cover_cache_misses", static_cast<int64_t>(cavity.moving_cover_cache_misses)}};
            if (model.batch_by_part && !graph_search_result) {
                Json counts(Json::Object{});
                for (size_t type = 0; type < part_batches.size(); ++type)
                    if (part_batches[type])
                        counts[pb.parts[type].id] = static_cast<int64_t>(part_batches[type]);
                result["part_batches"] = move(counts);
            }
        }
        result["contact_tolerance_mm"] = model.contact_tol;
        if (found) {
            // Coordinates stored in placements use the solver's local Z frame.
            // Report the world-frame result explicitly as well: fixed floor
            // assemblies shift the entire layout by fixed_floor_z.
            const double world_height = model.fixed_floor_z + lowest_top;
            const double world_box_height = model.fixed_floor_z + pb.boxH;
            result["local_height_mm"] = lowest_top;
            result["height_mm"] = lowest_top;
            result["world_height_mm"] = world_height;
            result["world_box_height_mm"] = world_box_height;
            const double lid_lift = graph_search_result && graph_search_result->zero_lid_reached
                                        ? 0.
                                        : max(0., lowest_top - pb.boxH);
            result["lid_lift_mm"] = lid_lift;
            result["world_lid_lift_mm"] = lid_lift;
            Json world_heights(Json::Array{});
            for (const auto& row : result.at("solution_heights_mm").a())
                world_heights.push_back(model.fixed_floor_z + row.n());
            result["solution_world_heights_mm"] = move(world_heights);
        }
        result["stop_reason"] = status;
        result["summary"] = make_run_summary(layout_graph_mode ? "layout_graph" : "face_tiling", status,
                                             runtime, first_solution_sec, state.max_placed, found,
                                             best_solution_id, lowest_top, result.at("lid_lift_mm").n());
        if (!found && !deepest_partial.empty())
            result["deepest_partial"] = model.encode(deepest_partial);
        write_text_atomic((fs::path(opts.output) / "result.json").string(), json_dump(result, 2));
        if (!opts.no_scad && pb.cfg.produce_scad)
            publish_scad(opts.output, "Show = " + to_string(best_solution_id) + ";\n" + preview.str());
        else
            publish_scad(opts.output, {});
        cout << "status=" << status << "\nlayouts=" << found << "\nface_equation_checks=" << match_count
             << "\nruntime_sec=" << runtime << "\n";
        return 0;
    }
};

} // namespace

int run(const Problem& pb, const CliOptions& opts, const string& checkpoint) {
    FaceTilingRunner runner(pb, opts, checkpoint);
    return runner.run();
}

} // namespace face_tiling

#include "face/face_localization.hpp"
