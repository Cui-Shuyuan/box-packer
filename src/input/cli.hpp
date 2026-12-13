// Command-line options shared by the CLI and search frontends.
#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

struct CliOptions {
    std::string input, output, resume, checkpoint;
    std::string probe_seed, probe_type;
    std::optional<size_t> probe_release;
    std::string backtrack_seed;
    std::vector<std::string> backtrack_targets, backtrack_release;
    std::optional<size_t> backtrack_max_candidates;

    // Empty-box dynamic hardest-first DFS prototype.
    bool hardest_first = false;
    bool hardest_first_mrv = false;
    bool hardest_first_context_switch = false;
    std::string hardest_first_seed;
    std::optional<size_t> hardest_first_top_k;
    std::optional<size_t> hardest_first_probe_candidates;
    std::optional<size_t> hardest_first_batch;
    std::optional<double> hardest_first_progress_every_sec;
    std::optional<size_t> hardest_first_max_trials_per_frame;
    bool hardest_first_honor_phases = false;
    bool hardest_first_dynamic_branch_order = false;

    std::vector<std::string> ignore_types;
    std::vector<std::string> defer_types;
    std::optional<int> threads;
    std::optional<double> time_sec, checkpoint_every_sec;
    std::optional<size_t> beam_width, max_candidates, probe_candidates, probe_shortlist,
        max_expansions, max_local_states, memory_mb, checkpoint_every;
    std::optional<size_t> max_type_branches, probe_attempt_budget, expansion_attempt_budget;
    std::optional<size_t> retry_limit;
    std::optional<double> sample_step, contact_tol, collision_eps, point_distinct_eps, retry_scale;
    std::optional<double> contour_anchor_min_length;
    std::optional<double> contour_arc_candidate_min_length;
    std::optional<double> contour_arc_candidate_min_radius;
    bool no_contour_circle_contacts = false;
    bool retry_on_exhaustion = false;
    bool retry_restart_from_root = false;
    std::optional<unsigned> seed;
    bool no_checkpoint = false;
    bool debug_profile = false;
    bool local_rect_cover = false;
    bool cavity_constraints = false;
    bool largest_remaining_cavity_prune = false;
    bool largest_remaining_cavity_shape_prune = false;
    bool largest_remaining_cavity_exact_prune = false;
    bool box_aabb_lookahead_prune = false;
    bool cavity_metrics = false;
    bool cavity_line_localization = false;
    bool cavity_source_prescreen = false;
    bool convert_checkpoint = false;
    bool no_scad = false;
    bool multi_type_branch = false;
    bool help = false;
};

CliOptions parse_cli(int argc, char** argv);
void print_help();
