// Shared runtime configuration and geometry diagnostics for mode engines.
#include "runtime_config.hpp"

#include "core/format.hpp"
#include "core/geometry_model.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

using namespace std;

Json curve_geometry_stats(const Problem& pb) {
    size_t profiles = 0, arc_profiles = 0, lines = 0, arcs = 0, forms = 0;
    double max_fit_error = 0.0;
    for (const auto& part : pb.parts) {
        for (const auto& version : part.versions) {
            if (version.shape.base_poly.curve) {
                ++profiles;
                if (version.shape.base_poly.curve->has_arcs())
                    ++arc_profiles;
                for (const auto& e : version.shape.base_poly.curve->outer.edges) {
                    if (e.is_line())
                        ++lines;
                    else
                        ++arcs;
                }
                for (const auto& h : version.shape.base_poly.curve->holes)
                    for (const auto& e : h.edges) {
                        if (e.is_line())
                            ++lines;
                        else
                            ++arcs;
                    }
                max_fit_error = max(max_fit_error, version.shape.base_poly.curve->max_error_mm);
            }
            for (const auto& o : version.orientations) {
                if (!o.footprint.curve)
                    continue;
                ++forms;
                if (o.footprint.curve->has_arcs())
                    ++arc_profiles;
                for (const auto& e : o.footprint.curve->outer.edges) {
                    if (e.is_line())
                        ++lines;
                    else
                        ++arcs;
                }
                for (const auto& h : o.footprint.curve->holes)
                    for (const auto& e : h.edges) {
                        if (e.is_line())
                            ++lines;
                        else
                            ++arcs;
                    }
                max_fit_error = max(max_fit_error, o.footprint.curve->max_error_mm);
            }
        }
    }
    return Json(Json::Object{
        {"authoritative_representation", "line_and_circular_arc_profile/v1"},
        {"profile_forms", static_cast<int64_t>(forms)},
        {"source_profiles", static_cast<int64_t>(profiles)},
        {"profiles_with_arcs", static_cast<int64_t>(arc_profiles)},
        {"line_edges", static_cast<int64_t>(lines)},
        {"arc_edges", static_cast<int64_t>(arcs)},
        {"derived_mesh_tolerance_mm", g_curve_mesh_tolerance_mm},
        {"max_fit_error_mm", max_fit_error},
        {"derived_point_cache_authoritative", false},
    });
}

void apply_runtime_overrides(SearchConfig& cfg, const CliOptions& o) {
    if (o.threads)
        cfg.threads = max(1, *o.threads);
    if (o.time_sec)
        cfg.time_budget_sec = *o.time_sec;
    if (o.beam_width)
        cfg.beam_width = *o.beam_width;
    if (o.max_candidates)
        cfg.max_candidates_per_state = *o.max_candidates;
    if (o.memory_mb)
        cfg.memory_budget_mb = *o.memory_mb;
    if (o.seed)
        cfg.seed = *o.seed;
    if (o.no_scad)
        cfg.produce_scad = false;
    if (!isfinite(cfg.time_budget_sec) || cfg.time_budget_sec < 0)
        throw runtime_error("INVALID: time budget must be finite and nonnegative (0 is unlimited)");
    if (!(cfg.sample_step_mm > 0))
        throw runtime_error("INVALID: sample step must be >0");
}
