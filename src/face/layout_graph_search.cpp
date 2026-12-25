#include "face/layout_graph_search_common.hpp"

namespace face_tiling {
namespace layout_graph_detail {
LayoutGraphSearchState::LayoutGraphSearchState(const Model& model_, GlobalVisited& visited_,
                                               Clock::time_point deadline_, int threads_,
                                               size_t initial_placed_, const Layout& initial_best_,
                                               Clock::time_point started_, const Layout* seed_layout_,
                                               const string& output_dir_)
    : model(model_), visited(visited_), deadline(deadline_), threads(threads_),
      initial_placed(initial_placed_), initial_best(initial_best_), started(started_),
      seed_layout(seed_layout_), output_dir(output_dir_), graph_config(model.input.cfg.extra),
      policy(model.input.cfg.extra) {}

LayoutGraphSearchResult LayoutGraphSearchState::run(GraphProgress on_progress) {
    HydrationCache cache;
    report_progress = move(on_progress);
    initialize();
    if (internal_lns_enabled)
        run_internal_lns();
    else if (strict_layer_barrier)
        run_strict_layer_barrier();
    else
        run_default_search();
    finalize();
    return result;
}

void LayoutGraphSearchState::initialize() {
    result.initial_placed = initial_placed;
    result.explicit_seed = seed_layout != nullptr;
    result.seed_parts = seed_layout ? seed_layout->size() : 0;
    result.best_layout = initial_best;
    result.max_placed = initial_best.size();
    result.type_batches.assign(model.shapes.size(), 0);
    result.type_attempts.assign(model.shapes.size(), 0);
    // Protect the largest/hardest slice of Model::lazy_type_order from being
    // skipped by easier inserts.  The explicit priority_types sit at the front
    // of this order; a volumetric prefix also catches large grouped boards
    // that are not named by the input's priority list.
    internal_protected_priority_prefix = static_cast<size_t>(
        clamp<int64_t>(static_cast<int64_t>(
                           llround(graph_config.at("layout_graph_internal_protected_priority_prefix").n(6))),
                       0, static_cast<int64_t>(model.input.parts.size())));
    graph_hard_protected_type_mask = vector<char>(model.input.parts.size(), 0);
    for (size_t slot = 0; slot < min(internal_protected_priority_prefix, model.lazy_type_order.size());
         ++slot) {
        const size_t type = model.lazy_type_order[slot];
        if (type < graph_hard_protected_type_mask.size())
            graph_hard_protected_type_mask[type] = 1;
    }
    cold_state_enabled = graph_config.at("layout_graph_cold_state").b(false);
    cold_state_start_nodes = static_cast<size_t>(max<int64_t>(
        1, static_cast<int64_t>(llround(graph_config.at("layout_graph_cold_state_start_nodes").n(50000)))));
    cold_state_interval_nodes = static_cast<size_t>(max<int64_t>(
        1,
        static_cast<int64_t>(llround(graph_config.at("layout_graph_cold_state_interval_nodes").n(25000)))));
    internal_lns_requested = graph_config.at("layout_graph_internal_lns").b(false);
    graph_queue_capacity = static_cast<size_t>(max<int64_t>(
        1, static_cast<int64_t>(llround(
               graph_config.at("layout_graph_queue_capacity").n(internal_lns_requested ? 30000 : 20000)))));
    // Persistent LNS keeps the whole iteration history by design.  Raise the
    // default node budget for this mode, while the existing RSS guard still
    // protects the process.  Explicit input/CLI settings always win.
    configured_max_graph_nodes = static_cast<size_t>(max<int64_t>(
        1, static_cast<int64_t>(llround(
               graph_config.at("layout_graph_max_nodes").n(internal_lns_requested ? 1000000 : 40000)))));
    memory_guard_mb =
        graph_config.at("layout_graph_memory_guard_mb").n(internal_lns_requested ? 12000.0 : 0.0);
    // Incumbent-height repair is a heuristic repair policy for partial
    // layouts.  It is enabled by default; existing candidate generation and
    // exact validation semantics are unchanged.
    height_repair_enabled = graph_config.at("layout_graph_height_repair").b(true);
    height_repair_max_moves = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_height_repair_max_moves").n(8))), 1, 64));
    graph_type_branch_limit = static_cast<size_t>(
        clamp<int64_t>(static_cast<int64_t>(llround(graph_config.at("layout_graph_type_branch_limit").n(1))),
                       1, static_cast<int64_t>(max<size_t>(1, model.input.parts.size()))));
    // Blocker recovery is only attempted after every direct add target on an
    // immutable node has been enumerated.  Cap the number of dead targets that
    // may open blocker scans from one node so a node with many impossible
    // types cannot monopolise the queue with speculative remove work.
    graph_blocker_max_targets_per_node = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_blocker_max_targets_per_node").n(4))), 0,
        static_cast<int64_t>(max<size_t>(1, model.input.parts.size()))));
    // Drop-one matches are always linked as graph neighbours.  The historical
    // neighbour-continuation heuristic additionally schedules AddNext work on
    // every matched larger node, which can create additional search nodes.
    // Default to link-only: a Drop-one lookup must not itself spawn nodes.
    neighbor_continuation_enabled = graph_config.at("layout_graph_neighbor_continuation").b(false);
    // Wall-break macro perturbation.  Disabled by default so existing search
    // policies are unchanged; enable it for seeded local-improvement runs.
    // Wall detection is always active.  The legacy input switch is
    // intentionally ignored: a search must never silently disable its
    // dead-end recovery path.
    wall_escape_enabled = true;
    wall_stagnation_expansions = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_wall_stagnation_expansions").n(4000))), 1,
        1000000000));
    wall_escape_cooldown_sec =
        max<double>(0.0, graph_config.at("layout_graph_wall_escape_cooldown_sec").n(20.0));
    wall_remove_count = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_wall_remove_count").n(4))), 2, 64));
    wall_remove_growth_factor =
        clamp<double>(graph_config.at("layout_graph_wall_remove_growth_factor").n(1.75), 1.0, 4.0);
    wall_max_trials = static_cast<size_t>(
        max<int64_t>(0, static_cast<int64_t>(llround(graph_config.at("layout_graph_wall_max_trials").n(0)))));
    // 0 disables the per-node lateral-move cap.
    repair_lateral_limit = static_cast<size_t>(max<int64_t>(
        0, static_cast<int64_t>(llround(graph_config.at("layout_graph_repair_lateral_limit").n(0)))));
    // Internal persistent-graph LNS scheduler.  When enabled, one worker pool
    // and one SingleStepLayoutIndex live for the complete wall-clock budget.
    // Direction changes only inject a macro-perturbed partial seed and reprioritise
    // the active queue; visited state, tombstones, and the incumbent threshold
    // are never rebuilt.
    internal_lns_enabled = internal_lns_requested;
    // Search-quality mode is the default because the historical solver_quality
    // trajectory must not be silently replaced by the newer memory experiment.
    // The node-frontier/depth-priority/batching path remains available and is
    // selected explicitly with "memory_experiment".
    internal_scheduler_mode = graph_config.at("layout_graph_internal_scheduler_mode").s("solver_quality");
    if (graph_config.at("layout_graph_internal_solver_quality").is_bool()) {
        internal_scheduler_mode = graph_config.at("layout_graph_internal_solver_quality").b(true)
                                      ? "solver_quality"
                                      : "memory_experiment";
    }
    if (internal_scheduler_mode != "solver_quality" && internal_scheduler_mode != "memory_experiment")
        throw runtime_error("INVALID: layout_graph_internal_scheduler_mode must be "
                            "'solver_quality' or 'memory_experiment'");
    internal_solver_quality = internal_scheduler_mode == "solver_quality";
    internal_node_frontier_enabled = graph_config.at("layout_graph_internal_node_frontier")
                                         .b(internal_lns_requested && !internal_solver_quality);
    internal_node_frontier_width = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_node_frontier_width").n(64))), 1,
        1000000));
    // `direction_sec` is retained only as a backwards-compatible absolute cap
    // spelling.  The scheduler's primary switch signal is local progress
    // stagnation, never a fixed 30-second window.  A value <= 0 disables the
    // legacy cap and uses the explicit absolute cap instead.
    internal_legacy_direction_sec =
        clamp<double>(graph_config.at("layout_graph_internal_direction_sec").n(0.0), 0.0, 86400.0);
    internal_direction_absolute_cap_sec =
        clamp<double>(graph_config.at("layout_graph_internal_direction_absolute_cap_sec")
                          .n(internal_legacy_direction_sec > 0.0 ? internal_legacy_direction_sec : 600.0),
                      0.0, 86400.0);
    internal_direction_min_sec = clamp<double>(
        graph_config.at("layout_graph_internal_min_direction_sec").n(0.0), 0.0,
        internal_direction_absolute_cap_sec > 0.0 ? internal_direction_absolute_cap_sec : 86400.0);
    internal_min_direction_expansions = static_cast<size_t>(
        clamp<int64_t>(static_cast<int64_t>(llround(
                           graph_config.at("layout_graph_internal_min_direction_expansions").n(1000))),
                       0, 1000000000));
    internal_stagnation_expansions = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_internal_stagnation_expansions")
                                         .n(internal_solver_quality ? 60000 : 8000))),
        1, 1000000000));
    // Extra expansion grace after the last observed local progress before a
    // direction is declared locally stalled.
    internal_progress_grace_expansions = static_cast<size_t>(
        clamp<int64_t>(static_cast<int64_t>(llround(
                           graph_config.at("layout_graph_internal_progress_grace_expansions").n(1000))),
                       0, 1000000000));
    // Bound the number of graph nodes a single direction may add before a
    // resource checkpoint.  A productive direction may extend its budget;
    // an unproductive one switches immediately after its active tasks drain.
    internal_direction_max_nodes = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_internal_direction_max_nodes").n(6000))),
        1, 1000000000));
    internal_node_budget_extension = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_internal_node_budget_extension").n(4000))),
        1, 1000000000));
    internal_progress_window_expansions = static_cast<size_t>(
        clamp<int64_t>(static_cast<int64_t>(llround(
                           graph_config.at("layout_graph_internal_progress_window_expansions").n(1024))),
                       1, 1000000000));
    // Unified wall detector window.  A direction that expands many tasks but
    // produces zero unique children while hard-height pruning is active is in
    // an add-dead-end; rotate immediately to a top-destroy seed instead of
    // waiting for the much larger no_deep_progress_expansions threshold.
    internal_wall_yield_window_expansions = static_cast<size_t>(
        clamp<int64_t>(static_cast<int64_t>(llround(
                           graph_config.at("layout_graph_internal_wall_yield_window_expansions").n(2048))),
                       1, 1000000000));
    // A wall seed is only useful after the current direction has had enough
    // time to produce real add children.  Very early detection mostly creates
    // fresh frontiers and inflates memory without improving the partial.
    internal_wall_min_direction_expansions = static_cast<size_t>(
        clamp<int64_t>(static_cast<int64_t>(llround(
                           graph_config.at("layout_graph_internal_wall_min_direction_expansions").n(8192))),
                       0, 1000000000));
    internal_wall_cooldown_sec =
        clamp<double>(graph_config.at("layout_graph_internal_wall_cooldown_sec").n(10.0), 0.0, 3600.0);
    // Seeded partial-completion runs need faster direction turnover than
    // empty-box bootstrap.  A repair direction can generate huge numbers of
    // same-depth add children without ever increasing the partial part count;
    // rotate after this many expansions without a deep-progress event.
    internal_partial_no_deep_progress_expansions = static_cast<size_t>(
        clamp<int64_t>(static_cast<int64_t>(llround(
                           graph_config.at("layout_graph_internal_partial_no_deep_progress_expansions")
                               .n(internal_solver_quality ? 12000 : 1000000000))),
                       1, 1000000000));
    internal_add_child_yield_threshold =
        clamp<double>(graph_config.at("layout_graph_internal_add_child_yield_threshold").n(0.02), 0.0, 1.0);
    // Resource checkpoints may renew a direction when it is still producing
    // add children at a useful rate, even when no "deep" milestone changed.
    // The old winning support direction had add_yield around 0.2-0.6 while
    // running for ~50k nodes, so this signal is essential in solver_quality.
    internal_checkpoint_allow_add_yield_extension =
        graph_config.at("layout_graph_internal_checkpoint_allow_add_yield_extension")
            .b(internal_solver_quality);
    internal_checkpoint_add_yield_threshold =
        clamp<double>(graph_config.at("layout_graph_internal_checkpoint_add_yield_threshold")
                          .n(internal_solver_quality ? 0.10 : 1.0),
                      0.0, 1.0);
    // In partial-completion mode there is no complete incumbent yet.  A
    // direction can produce many add children while never increasing the
    // deepest part count; cap those same-depth add-yield renewals so the
    // scheduler rotates without waiting for the much larger no-deep limit.
    internal_partial_add_yield_extension_limit = static_cast<size_t>(
        clamp<int64_t>(static_cast<int64_t>(
                           llround(graph_config.at("layout_graph_internal_partial_add_yield_extension_limit")
                                       .n(internal_solver_quality ? 2 : 1000000))),
                       0, 1000000));
    internal_suspended_task_cap = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_internal_suspended_task_cap").n(60000))),
        0, 1000000000));
    internal_max_resume_attempts = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_internal_max_resume_attempts").n(1))), 0,
        64));
    // Periodic scheduler telemetry.  This is deliberately bounded and goes to
    // stdout plus the result JSON, so long runs can be analysed without an
    // enormous event log.
    internal_status_every_sec =
        clamp<double>(graph_config.at("layout_graph_internal_status_every_sec").n(15.0), 1.0, 3600.0);
    // A direction may extend its node budget only when it makes "deep"
    // progress (deeper/harder partial, complete candidate, or incumbent).
    // Raw add-child generation is logged as churn, not progress.
    internal_max_node_budget_extensions = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_internal_max_node_budget_extensions")
                                         .n(internal_solver_quality ? 16 : 3))),
        0, 1000000));
    internal_no_deep_progress_expansions = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_internal_no_deep_progress_expansions")
                                         .n(internal_solver_quality ? 200000 : 30000))),
        1, 1000000000));
    internal_no_deep_progress_nodes = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_internal_no_deep_progress_nodes")
                                         .n(internal_solver_quality ? 70000 : 12000))),
        1, 1000000000));
    // Before the first complete layout exists, LNS rotation is actively
    // harmful: there is no incumbent threshold to prune against, and a short
    // 6k-node probe rarely reaches a full 39-part layout.  Bootstrap mode gives
    // one direction a much larger, still bounded graph budget.
    internal_bootstrap_enabled = graph_config.at("layout_graph_internal_bootstrap_enabled").b(true);
    internal_bootstrap_direction_max_nodes = static_cast<size_t>(
        clamp<int64_t>(static_cast<int64_t>(llround(
                           graph_config.at("layout_graph_internal_bootstrap_direction_max_nodes").n(50000))),
                       1, 1000000000));
    internal_bootstrap_node_budget_extension = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(
            llround(graph_config.at("layout_graph_internal_bootstrap_node_budget_extension").n(25000))),
        1, 1000000000));
    internal_bootstrap_max_node_budget_extensions = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(
            llround(graph_config.at("layout_graph_internal_bootstrap_max_node_budget_extensions").n(4))),
        0, 1000000));
    internal_bootstrap_stagnation_expansions = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(
            llround(graph_config.at("layout_graph_internal_bootstrap_stagnation_expansions").n(60000))),
        1, 1000000000));
    internal_bootstrap_no_deep_progress_expansions = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_internal_bootstrap_no_deep_progress_expansions").n(120000))),
        1, 1000000000));
    internal_bootstrap_no_deep_progress_nodes = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(
            llround(graph_config.at("layout_graph_internal_bootstrap_no_deep_progress_nodes").n(60000))),
        1, 1000000000));
    // Worker-local batch queue.  A worker takes one global task, then keeps
    // draining tasks generated while exploring that frontier locally before
    // flushing the remainder back to the shared queue.  This reduces global
    // queue churn without changing producer cursor semantics.
    graph_worker_local_task_budget = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_worker_local_task_budget")
                                         .n(internal_lns_requested && !internal_solver_quality ? 64 : 0))),
        0, 1000000));
    // Retry nodes are a bundle of already-discovered work.  Processing only a
    // single task from such a bundle while the shared queue is full causes the
    // remaining tasks to be flushed back through the drop callback, which
    // re-enqueues the same node and repeats indefinitely.  Give retry-node
    // bundles their own bounded local budget independent of the normal
    // worker-local batch policy.
    graph_retry_node_task_budget = static_cast<size_t>(
        clamp<int64_t>(static_cast<int64_t>(
                           llround(graph_config.at("layout_graph_retry_node_task_budget")
                                       .n(internal_lns_requested ? (internal_solver_quality ? 8 : 64) : 1))),
                       1, 1000000));
    // The legacy solver_quality path uses operation-task drops directly.  The
    // retry-node frontier is part of the newer persistent-memory experiment
    // and causes large stale-task churn when enabled by default on partial
    // completion searches.
    graph_queue_retry_nodes_enabled =
        graph_config.at("layout_graph_queue_retry_nodes").b(internal_lns_requested);
    // Cooperative candidate-generation slices.  The archived empty-box solver
    // yielded an add producer after 350 ms and a move producer after 300 ms so
    // one expensive cursor could not monopolise the frontier.  Later versions
    // removed the slice parameter; keep it configurable for A/B recovery.
    graph_candidate_slice_ms = clamp<double>(
        graph_config.at("layout_graph_candidate_slice_ms").n(internal_lns_requested ? 0.0 : 350.0), 0.0,
        10000.0);
    // Depth-priority pressure scheduling.  Active work is taken deepest-first;
    // once the active queue reaches the high watermark, newly generated work is
    // parked in a deferred frontier instead of being pushed into the active
    // queue.  The deferred frontier is promoted back only after the active
    // queue reaches the low watermark.
    internal_depth_priority_enabled = graph_config.at("layout_graph_depth_priority_enabled")
                                          .b(internal_lns_requested && !internal_solver_quality);
    internal_depth_window = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_depth_window").n(2))), 0, 1000000));
    internal_depth_pressure_high_ratio =
        clamp<double>(graph_config.at("layout_graph_depth_pressure_high_ratio").n(0.70), 0.05, 1.0);
    internal_depth_pressure_low_ratio =
        clamp<double>(graph_config.at("layout_graph_depth_pressure_low_ratio").n(0.30), 0.0, 0.95);
    internal_deferred_task_cap = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_deferred_task_cap").n(20000))), 0,
        1000000000));
    internal_destroy_base = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_internal_destroy_base").n(3))), 1, 64));
    internal_destroy_growth =
        clamp<double>(graph_config.at("layout_graph_internal_destroy_growth").n(1.70), 1.0, 4.0);
    // Repeated failed directions must not grow the destroy set until the seed
    // collapses to one part.  Keep each perturbation large enough to escape a
    // local minimum but small enough to preserve the hardest placement
    // structure discovered so far.
    internal_destroy_max_parts = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_internal_destroy_max_parts").n(5))), 1,
        64));
    // Optional deterministic per-episode candidate-order randomization.  A
    // nonzero seed changes only the order in which already-valid candidate
    // poses are tried; generation, validation and feasibility semantics stay
    // unchanged.  This gives direction-switching LNS episodes a different
    // edge-order trajectory without weakening exact checks.
    candidate_random_seed = static_cast<uint64_t>(
        max<int64_t>(0, static_cast<int64_t>(llround(graph_config.at("layout_graph_candidate_seed").n(0)))));
    // Probability of choosing an older perturbed seed instead of the current
    // deepest partial.  With a reliable deepest-partial source this is mostly
    // harmful: it throws away dozens of already-placed parts.  Keep it as an
    // explicit diversity option, but default off.
    internal_elite_source_percent = static_cast<uint64_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_internal_elite_source_percent").n(0))), 0,
        100));
    candidate_order_randomized = candidate_random_seed != 0;
    // Experimental storage compression for suspended candidate batches.
    // Immediate candidates are still processed as full Tiles; only the tail
    // left for a later producer continuation is converted to compact
    // descriptors and re-materialized on demand.
    compact_pending_candidates_enabled = graph_config.at("layout_graph_compact_pending_candidates").b(false);
    compact_pending_candidate_validate = getenv("PACKER_COMPACT_PENDING_CANDIDATE_VALIDATE") != nullptr;
    // Optional periodic live-memory accounting.  Zero disables periodic
    // snapshots; final accounting is still collected when this is non-zero.
    memory_accounting_every_sec =
        clamp<double>(graph_config.at("layout_graph_memory_accounting_every_sec").n(0.0), 0.0, 86400.0);
    // Hard incumbent-height pruning.  Unlike the repair policy, this rejects
    // new nodes above the live threshold and marks existing over-threshold
    // nodes obsolete.  This matches the intended monotone search semantics.
    hard_height_prune = graph_config.at("layout_graph_hard_height_prune").b(true);
    node_event_limit = static_cast<size_t>(max<int64_t>(
        0, static_cast<int64_t>(llround(graph_config.at("layout_graph_node_event_limit").n(2048)))));
    // Local top height (z + tile height) that any complete layout must not
    // exceed.  Initially this is the input's hard max top; every accepted
    // complete solution tightens it to the incumbent height.
    // Strict live top threshold.  From the first node onward,
    // top >= height_limit_um is obsolete.  The initial limit is the input
    // hard bound, optionally tightened by an episode incumbent lid.  Add one
    // micrometre so the seed root itself (at exactly the incumbent height)
    // can still be processed for remove/move operations; anything above the
    // incumbent is pruned.
    initial_height_limit_um = mm2um(model.input.zmax);
    if (graph_config.has("incumbent_lid_mm")) {
        const double incumbent_lid =
            graph_config.at("incumbent_lid_mm").n(numeric_limits<double>::quiet_NaN());
        if (isfinite(incumbent_lid))
            initial_height_limit_um =
                min(initial_height_limit_um, mm2um(model.input.boxH + incumbent_lid) + 1);
    }
    height_limit_um.store(initial_height_limit_um);

    // Optional per-depth beam frontier.  0 disables the beam scheduler and
    // preserves the historical depth-ranked queue.  A positive value is the
    // initial K; each exhausted pass doubles K up to the configured maximum.
    beam_width_start = static_cast<size_t>(
        max<int64_t>(0, static_cast<int64_t>(llround(graph_config.at("layout_graph_beam_width").n(0)))));
    beam_width_max = static_cast<size_t>(
        max<int64_t>(static_cast<int64_t>(beam_width_start),
                     static_cast<int64_t>(llround(graph_config.at("layout_graph_beam_max_width").n(4096)))));
    beam_growth_factor = static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_beam_growth_factor").n(2))), 2, 16));
    beam_mode = graph_config.at("layout_graph_beam_mode").s("online");
    if (beam_mode != "online" && beam_mode != "layer_barrier")
        throw runtime_error("INVALID: layout_graph_beam_mode must be 'online' or 'layer_barrier'");
    beam_enabled = beam_width_start > 0;
    strict_layer_barrier = beam_enabled && beam_mode == "layer_barrier";
    beam_k.store(beam_width_start);
    strict_beam_add_phase.store(strict_layer_barrier);
    post_beam_repair_enabled = graph_config.at("layout_graph_post_beam_repair").b(true);

    queue = make_unique<TaskQueue>(graph_queue_capacity, beam_enabled);
    node_frontier = make_unique<NodeFrontier>(internal_node_frontier_width);
    use_node_frontier = internal_lns_enabled && internal_node_frontier_enabled;
    internal_depth_pressure_high = static_cast<size_t>(
        max<int64_t>(1, static_cast<int64_t>(llround(static_cast<double>(graph_queue_capacity) *
                                                     internal_depth_pressure_high_ratio))));
    internal_depth_pressure_low = static_cast<size_t>(
        max<int64_t>(0, min<int64_t>(static_cast<int64_t>(internal_depth_pressure_high),
                                     static_cast<int64_t>(llround(static_cast<double>(graph_queue_capacity) *
                                                                  internal_depth_pressure_low_ratio)))));
    queue->configure_depth_priority(internal_depth_priority_enabled, internal_depth_window,
                                    internal_depth_pressure_high, internal_depth_pressure_low,
                                    internal_deferred_task_cap);
    // Worker-local task staging.  Only workers set this pointer; coordinator
    // scheduling (direction seeds/resume) therefore continues to use the
    // shared queue directly.
    next_node_id = 0;
    // Node with the largest placed-part count (tie: lower top).  LNS source
    // selection must use this rather than best_node, whose hardness-first
    // ordering can prefer a much smaller but harder subset and destroy the
    // useful partial structure.
    // Deepest non-complete progress seen anywhere in the persistent graph.
    // Protected by state_mu; used by the direction scheduler to distinguish
    // real partial-frontier progress from noisy task churn.
    best_partial_parts = 0;
    best_partial_hardness_mm3 = 0.0;
    best_partial_top_mm = numeric_limits<double>::infinity();

    // All instance-specific search policy comes from the input's `search`
    // object.  The layout graph itself contains no board-game part names,
    // quantities, or depth thresholds.

    if (const auto& rows = policy.at("layout_graph_recovery_targets"); !rows.is_null()) {
        if (!rows.is_arr())
            throw runtime_error("INVALID: layout_graph_recovery_targets must be an array");
        for (const auto& row : rows.a()) {
            if (!row.is_obj() || !row.at("type_id").is_str())
                throw runtime_error(
                    "INVALID: each layout_graph_recovery_targets entry needs a string type_id");
            RecoveryRule rule;
            rule.type = type_by_id(row.at("type_id").s(), "layout_graph_recovery_targets");
            const double min_parts = row.at("min_parts").n(0);
            if (!(min_parts >= 0 && min_parts <= 1e9 && floor(min_parts) == min_parts))
                throw runtime_error(
                    "INVALID: layout_graph_recovery_targets.min_parts must be a nonnegative integer");
            rule.min_parts = static_cast<size_t>(min_parts);
            rule.aabb_fallback = row.at("aabb_fallback").b(true);
            recovery_rules.push_back(rule);
        }
    }
    for (const string& id :
         string_array(policy.at("layout_graph_targeted_pair_types"), "layout_graph_targeted_pair_types"))
        targeted_pair_types.insert(type_by_id(id, "layout_graph_targeted_pair_types"));
    if (const auto& row = policy.at("layout_graph_endgame_fill"); !row.is_null()) {
        if (!row.is_obj() || !row.at("trigger_type_id").is_str())
            throw runtime_error("INVALID: layout_graph_endgame_fill needs a string trigger_type_id");
        endgame_fill.trigger_type = type_by_id(row.at("trigger_type_id").s(), "layout_graph_endgame_fill");
        const double within = row.at("within_parts").n(3);
        if (!(within >= 0 && within <= 1e9 && floor(within) == within))
            throw runtime_error(
                "INVALID: layout_graph_endgame_fill.within_parts must be a nonnegative integer");
        endgame_fill.within_parts = static_cast<size_t>(within);
        for (const string& id : string_array(row.at("type_ids"), "layout_graph_endgame_fill.type_ids"))
            endgame_fill.fill_types.push_back(type_by_id(id, "layout_graph_endgame_fill.type_ids"));
    }

    part_hardness_mm3 = vector<double>(model.input.parts.size(), 1.0);
    for (size_t t = 0; t < model.input.parts.size(); ++t) {
        double best = 0.0;
        if (t < model.shapes.size()) {
            for (const auto& form : model.shapes[t]) {
                const double area = poly_area_abs(form.poly);
                best = max(best, area * max(1e-9, form.height));
            }
        }
        part_hardness_mm3[t] = best > 0.0 ? best : 1.0;
    }

    index.emplace(
        [this](const Node& node) { return full_key_of(node); },
        [this](const Node& node) { return part_count_of(node); },
        [this](const Node& node, size_t i) { return part_id_of(node, i); },
        [this](const Node& node, size_t i) { return drop_key_of(node, i); },
        [](const IdentityKey& key) { return identity_key_hash(key); },
        [](size_t type) { return std::hash<size_t>{}(type); }, [](size_t a, size_t b) { return a == b; },
        [](const Key& key) { return static_cast<size_t>(key.hash); },
        [](const Key& a, const Key& b) { return a == b; },
        [this](const Node& node) { return layout_key_of_node(node); },
        [this](const Node& node) { return node_id_of(node); },
        [this](const Node& node, const IdentityKey& key) { return node_matches_full_key(node, key); });

    // Resource checkpoints pause new task intake only long enough to drain
    // active tasks and decide whether to extend or rotate.  It is not a
    // fixed-window wait and workers are never left parked here.
    wall_last_escape_time = started;
    max_graph_nodes = configured_max_graph_nodes;
    {
        const char* path = getenv("PACKER_MEMORY_ACCOUNTING_LOG");
        if (path && *path)
            memory_accounting_log.open(path, ios::out | ios::trunc);
    }
    next_memory_accounting_sec = memory_accounting_every_sec;

    // Cheap beam score.  Lower tuple is better.
    //   1. lower current top
    //   2. less unusable free volume ("void")
    //   3. higher remaining-volume/free-volume pressure
    //   4. stable node id / key tie-break
    // The pressure term is a cheap surrogate for "few remaining candidate
    // poses"; exact candidate counts are intentionally not computed just for
    // scoring.

    // Add-type order is a strict hard-first frontier.  The input's explicit
    // priority_types come first; within each rank, Model's lazy_type_order is
    // volume-descending.  A target must never be scheduled while a harder
    // remaining target is still live, otherwise an already packed partial can
    // be filled with small parts and make a large board impossible forever.

    // Assigned after schedule_move() is defined.  schedule_add_type() may run
    // later from worker threads, by which point this std::function is ready.

    request_height_repair = [this](const shared_ptr<Node>& node) {
        const Layout node_layout = node->layout();
        if (!height_repair_enabled || !node || !node_over_height_limit(node))
            return;
        {
            lock_guard lock(node->mu);
            if (node->height_repair_requested)
                return;
            node->height_repair_requested = true;
        }
        height_repair_nodes_started.fetch_add(1, memory_order_relaxed);
        vector<size_t> order(node->part_count());
        iota(order.begin(), order.end(), size_t{0});
        sort(order.begin(), order.end(), [&](size_t a, size_t b) {
            const double ta = node_layout[a].top(), tb = node_layout[b].top();
            if (abs(ta - tb) > graph_epsilon)
                return ta > tb;
            return node_layout[a].type < node_layout[b].type;
        });
        const size_t count = min(order.size(), height_repair_max_moves);
        {
            lock_guard lock(node->mu);
            node->height_repair_moves_expected = count;
        }
        size_t scheduled = 0;
        for (size_t i = 0; i < count; ++i) {
            if (schedule_move(node, order[i], numeric_limits<size_t>::max(), true, true)) {
                ++scheduled;
                height_repair_moves_scheduled.fetch_add(1, memory_order_relaxed);
            }
        }
        if (scheduled == 0) {
            height_repair_failed_nodes.fetch_add(1, memory_order_relaxed);
            lock_guard lock(node->mu);
            node->height_repair_exhausted = true;
        }
    };

    incumbent_files_written = 0;

    // Stagnation-triggered macro perturbation.  When the complete-layout
    // incumbent has not improved for a long expansion window, release a
    // spatially/topologically related group of parts in one macro action and
    // queue their focused reinsertion.  This is intentionally a heuristic
    // escape path, not a completeness proof.

    // Bounded, target-window-driven two-part recovery.  This is deliberately
    // synchronous and small: it tries only the minimal target-window blockers
    // and the single blockers of each released part's own target window.  It
    // exists to avoid flooding the graph queue with generic pair tasks.

    // A node becomes add-dead as soon as one remaining target has been fully
    // enumerated and yielded no feasible child.  In an add-only frontier,
    // later descendants only reduce free volume and cannot make that target
    // feasible.  Close AddNext work on this immutable node; blocker/remove
    // children are separate states and may still be explored.

    // True when this immutable node still has an add target that has not
    // already been fully explored (state 2) or proven dead.  State 3 means a
    // queued task was lost under pressure and is still retryable.

    // Open blocker recovery only after direct add targets have been exhausted.
    // The preferred (just-failed) target is considered first; remaining dead
    // targets are ranked by how likely a remove is to expose a real cavity.

    queue->set_drop_callback([&](const Task& task, const char* reason) {
        drop_callback_calls.fetch_add(1, memory_order_relaxed);
        if (!task.node) {
            drop_retry_skipped_obsolete.fetch_add(1, memory_order_relaxed);
            return;
        }
        const bool node_is_obsolete =
            task.node->obsolete.load(memory_order_relaxed) ||
            (hard_height_prune && mm2um(task.node->top_mm) >= height_limit_um.load(memory_order_relaxed));
        if (task.node->search_exhausted.load(memory_order_relaxed)) {
            exhausted_tasks_skipped.fetch_add(1, memory_order_relaxed);
            return;
        }
        if (task.kind == TaskKind::AddNext) {
            lock_guard lock(task.node->mu);
            if (task.node->add_frontier_closed) {
                task.node->add_state.erase(task.target_type);
                task.node->producers.erase(
                    ProducerKey{TaskKind::AddNext, static_cast<uint64_t>(task.target_type), 0, 0});
                add_tasks_skipped_closed.fetch_add(1, memory_order_relaxed);
                return;
            }
            auto found = task.node->add_state.find(task.target_type);
            if (found != task.node->add_state.end() && found->second == 1) {
                found->second = 3;
                unfinished_generations.fetch_add(1, memory_order_relaxed);
            }
            task.node->producers.erase(
                ProducerKey{TaskKind::AddNext, static_cast<uint64_t>(task.target_type), 0, 0});
            if (task.node->add_dead_reason.contains(task.target_type)) {
                task.node->add_state[task.target_type] = 4;
                return;
            }
            if (!node_is_obsolete && graph_queue_retry_nodes_enabled) {
                RetryOp op;
                op.kind = TaskKind::AddNext;
                op.target_type = task.target_type;
                op.force_boost = task.force_boost;
                push_retry_op_locked(*task.node, op);
            }
        } else if (task.kind == TaskKind::BlockerScan) {
            lock_guard lock(task.node->mu);
            task.node->blocker_queued_by_type.erase(task.target_type);
            task.node->blocker_unfinished_by_type.insert(task.target_type);
            task.node->producers.erase(
                ProducerKey{TaskKind::BlockerScan, static_cast<uint64_t>(task.target_type), 0, 0});
            unfinished_rearrangements.fetch_add(1, memory_order_relaxed);
            if (!node_is_obsolete && graph_queue_retry_nodes_enabled) {
                RetryOp op;
                op.kind = TaskKind::BlockerScan;
                op.target_type = task.target_type;
                push_retry_op_locked(*task.node, op);
            }
        } else if (task.kind == TaskKind::MoveOne) {
            uint64_t key = 1469598103934665603ULL;
            auto mix = [&](uint64_t value) {
                key = (key ^ value) * 1099511628211ULL;
                key ^= key >> 29;
            };
            mix(static_cast<uint64_t>(task.move_index));
            mix(static_cast<uint64_t>(task.target_type));
            mix(task.continuation_target == numeric_limits<size_t>::max() ? 0 : task.continuation_target + 1);
            lock_guard lock(task.node->mu);
            task.node->move_state[key] = 3;
            task.node->producers.erase(ProducerKey{TaskKind::MoveOne, key, 0, 0});
            unfinished_rearrangements.fetch_add(1, memory_order_relaxed);
            if (!node_is_obsolete && graph_queue_retry_nodes_enabled) {
                RetryOp op;
                op.kind = TaskKind::MoveOne;
                op.target_type = task.target_type;
                op.move_index = task.move_index;
                op.continuation_target = task.continuation_target;
                op.force_boost = task.force_boost;
                op.repair_move = task.repair_move;
                push_retry_op_locked(*task.node, op);
            }
        } else if (task.kind == TaskKind::NeighborScan && task.producer) {
            uint64_t key = task.producer->neighbor_remaining.hash;
            auto mix = [&](uint64_t value) {
                key = (key ^ value) * 1099511628211ULL;
                key ^= key >> 29;
            };
            mix(static_cast<uint64_t>(task.producer->neighbor_part_type));
            mix(static_cast<uint64_t>(task.target_type));
            lock_guard lock(task.node->mu);
            task.node->neighbor_state[key] = 3;
            task.node->producers.erase(ProducerKey{TaskKind::NeighborScan, key, 0, 0});
            unfinished_rearrangements.fetch_add(1, memory_order_relaxed);
            if (!node_is_obsolete && graph_queue_retry_nodes_enabled) {
                RetryOp op;
                op.kind = TaskKind::NeighborScan;
                op.target_type = task.target_type;
                op.neighbor_part_type = task.producer->neighbor_part_type;
                op.neighbor_remaining = task.producer->neighbor_remaining;
                op.force_boost = task.force_boost;
                push_retry_op_locked(*task.node, op);
            }
        }
        if (!node_is_obsolete && graph_queue_retry_nodes_enabled) {
            retry_node_enqueue_attempts.fetch_add(1, memory_order_relaxed);
            queue->enqueue_retry_node(task.node);
        } else if (!node_is_obsolete) {
            // Legacy path: the task is dropped without a retry-node entry.
            // Operation state is left unfinished so a later normal scheduling
            // path may regenerate it.
        } else {
            drop_retry_skipped_obsolete.fetch_add(1, memory_order_relaxed);
        }
        if (event_log.enabled) {
            ostringstream j;
            const double now_sec = chrono::duration<double>(Clock::now() - started).count();
            j << "{\"t\":" << fixed << setprecision(6) << now_sec << ",\"event\":\"task_drop\""
              << ",\"reason\":\"" << graph_log_json_string(reason ? reason : "unknown") << "\""
              << ",\"kind\":" << static_cast<int>(task.kind) << ",\"node_id\":" << task.node->id
              << ",\"parts\":" << task.node->part_count()
              << ",\"target_type\":" << graph_type_json(task.target_type) << ",\"target_type_index\":"
              << (task.target_type < model.input.parts.size() ? static_cast<long long>(task.target_type)
                                                              : -1LL)
              << ",\"move_index\":"
              << (task.move_index == numeric_limits<size_t>::max() ? static_cast<long long>(-1)
                                                                   : static_cast<long long>(task.move_index))
              << ",\"continuation_target_index\":"
              << (task.continuation_target < model.input.parts.size()
                      ? static_cast<long long>(task.continuation_target)
                      : -1LL)
              << ",\"queue_size\":" << queue->size() << "}";
            event_log.log(j.str());
        }
    });

    if (event_log.enabled) {
        ostringstream j;
        j << "{\"t\":" << fixed << setprecision(6) << elapsed_seconds() << ",\"event\":\"run_start\""
          << ",\"input\":\"" << graph_log_json_string(model.input.source_path) << "\""
          << ",\"seed_parts\":" << initial_placed << ",\"inventory_parts\":" << model.quantity
          << ",\"threads\":" << threads << ",\"beam_enabled\":" << (beam_enabled ? "true" : "false")
          << ",\"beam_mode\":\"" << graph_log_json_string(beam_enabled ? beam_mode : string("off")) << "\""
          << ",\"height_repair_enabled\":" << (height_repair_enabled ? "true" : "false")
          << ",\"memory_guard_mb\":" << memory_guard_mb << "}";
        event_log.log(j.str(), true);
    }

    // Start at the empty box or a validated layout supplied by the caller.
    {
        Layout root_layout = seed_layout ? *seed_layout : Layout{};
        auto [root, inserted] =
            register_node(move(root_layout), "root", nullptr, numeric_limits<size_t>::max(),
                          numeric_limits<size_t>::max(), numeric_limits<size_t>::max(), true, nullptr);
        if (!root)
            throw runtime_error("layout graph root failed validation");
        // A saved seed can be a dead end. Keep alternative first moves available.
        if (seed_layout && !seed_layout->empty() && !stop.load())
            register_node({}, "root", nullptr, numeric_limits<size_t>::max(), numeric_limits<size_t>::max(),
                          numeric_limits<size_t>::max(), true, nullptr);
    }

    cold_sweep_callback = [this]() {
        maybe_cold_state_sweep();
    };
}

void LayoutGraphSearchState::run_strict_layer_barrier() {

    // Strict add-only layer barrier.  Each sweep starts at the root layer,
    // selects the top-K nodes at every depth, expands only selected nodes
    // that were not expanded before, and lets newly generated children stay
    // pending until their exact layer is processed.
    while (!stop.load(memory_order_relaxed) && Clock::now() < deadline) {
        const int64_t pass_start_limit_um = height_limit_um.load(memory_order_relaxed);
        bool pass_had_new_expansion = false;
        bool stopped_in_sweep = false;
        size_t first_depth = 0;
        {
            lock_guard lock(beam_mu);
            if (!strict_known.empty())
                first_depth = strict_known.begin()->first;
            else {
                beam_frontier_exhausted.store(true, memory_order_relaxed);
                break;
            }
        }
        for (size_t depth = first_depth; depth <= model.quantity; ++depth) {
            if (stop.load(memory_order_relaxed) || Clock::now() >= deadline) {
                stopped_in_sweep = true;
                break;
            }
            vector<shared_ptr<Node>> candidates;
            {
                lock_guard lock(beam_mu);
                auto found = strict_known.find(depth);
                if (found == strict_known.end() || found->second.empty())
                    break;
                candidates = found->second;
            }
            stable_sort(candidates.begin(), candidates.end(),
                        [&](const shared_ptr<Node>& a, const shared_ptr<Node>& b) {
                            return beam_node_score(a) < beam_node_score(b);
                        });
            const size_t current_k = beam_k.load(memory_order_relaxed);
            if (candidates.size() > current_k)
                candidates.resize(current_k);
            {
                lock_guard lock(beam_mu);
                strict_active.clear();
                for (const auto& node : candidates)
                    strict_active.insert(node.get());
            }
            strict_layers_processed.fetch_add(1, memory_order_relaxed);
            size_t newly_expanded = 0;
            for (auto& node : candidates) {
                bool fresh = false;
                {
                    lock_guard lock(beam_mu);
                    fresh = strict_expanded.insert(node.get()).second;
                }
                if (!fresh)
                    continue;
                ++newly_expanded;
                pass_had_new_expansion = true;
                strict_new_nodes_expanded.fetch_add(1, memory_order_relaxed);
                vector<size_t> pending_targets;
                {
                    lock_guard lock(node->mu);
                    pending_targets.assign(node->beam_pending_add_targets.begin(),
                                           node->beam_pending_add_targets.end());
                    node->beam_pending_add_targets.clear();
                }
                if (node_over_height_limit(node)) {
                    strict_height_pruned_nodes.fetch_add(1, memory_order_relaxed);
                    continue;
                }
                for (size_t target : pending_targets)
                    schedule_add_type(node, target, false);
                schedule_add(node);
            }
            if (newly_expanded > 0 || queue->size() > 0 || queue->active() > 0)
                run_worker_wave();
            if (stop.load(memory_order_relaxed) || Clock::now() >= deadline) {
                stopped_in_sweep = true;
                break;
            }
        }
        if (stopped_in_sweep)
            break;

        bool has_unexpanded = false;
        {
            lock_guard lock(beam_mu);
            for (const auto& [depth, nodes] : strict_known) {
                for (const auto& node : nodes) {
                    if (!strict_expanded.contains(node.get())) {
                        has_unexpanded = true;
                        break;
                    }
                }
                if (has_unexpanded)
                    break;
            }
        }
        if (!has_unexpanded) {
            beam_frontier_exhausted.store(true, memory_order_relaxed);
            break;
        }

        beam_passes.fetch_add(1, memory_order_relaxed);
        const bool pass_improved = height_limit_um.load(memory_order_relaxed) < pass_start_limit_um;
        if (pass_improved && pass_had_new_expansion) {
            // A productive improving pass keeps the current K; the next
            // sweep may select additional nodes at the same width.
            continue;
        }
        const size_t current_k = beam_k.load(memory_order_relaxed);
        if (current_k >= beam_width_max) {
            beam_width_cap_hit.store(true, memory_order_relaxed);
            break;
        }
        const size_t next_k = min(beam_width_max, current_k * beam_growth_factor);
        if (next_k <= current_k) {
            beam_width_cap_hit.store(true, memory_order_relaxed);
            break;
        }
        beam_k.store(next_k, memory_order_relaxed);
    }
    strict_beam_add_phase.store(false, memory_order_relaxed);

    // Optional post-beam local repair.  The strict add-only sweep above is
    // exact for its restricted graph.  Once that frontier is exhausted (or
    // width-capped), seed local move/blocker recovery from the best partial
    // node and run the normal graph scheduler in the remaining wall time.
    if (post_beam_repair_enabled && !stop.load(memory_order_relaxed) && Clock::now() < deadline) {
        shared_ptr<Node> seed;
        {
            lock_guard lock(state_mu);
            seed = best_node;
        }
        if (seed) {
            post_beam_repair_ran.store(true, memory_order_relaxed);
            size_t seeded = 0;
            const auto remaining = remaining_counts(model, seed->layout());
            for (size_t type = 0; type < remaining.size(); ++type) {
                if (remaining[type] > 0) {
                    schedule_blocker_scan(seed, type);
                    ++seeded;
                }
            }
            vector<size_t> move_order(seed->part_count());
            iota(move_order.begin(), move_order.end(), size_t{0});
            stable_sort(move_order.begin(), move_order.end(), [&](size_t a, size_t b) {
                const double ta = seed->layout()[a].top(), tb = seed->layout()[b].top();
                if (abs(ta - tb) > graph_epsilon)
                    return ta > tb;
                return seed->layout()[a].type < seed->layout()[b].type;
            });
            const size_t move_count = min(move_order.size(), height_repair_max_moves);
            for (size_t i = 0; i < move_count; ++i) {
                if (schedule_move(seed, move_order[i], numeric_limits<size_t>::max(), true, false))
                    ++seeded;
            }
            post_beam_repair_seeded_tasks.fetch_add(seeded, memory_order_relaxed);
            const uint64_t before = expanded.load(memory_order_relaxed);
            run_worker_wave();
            const uint64_t after = expanded.load(memory_order_relaxed);
            post_beam_repair_expanded_tasks.fetch_add(after - before, memory_order_relaxed);
        }
    }
}

void LayoutGraphSearchState::run_default_search() {

    int64_t pass_start_height_limit_um = height_limit_um.load(memory_order_relaxed);
    while (!stop.load(memory_order_relaxed) && Clock::now() < deadline) {
        run_worker_wave();
        if (stop.load(memory_order_relaxed) || Clock::now() >= deadline)
            break;
        if (!beam_enabled)
            break;
        const bool pass_improved = height_limit_um.load(memory_order_relaxed) < pass_start_height_limit_um;
        if (!promote_next_beam_pass(pass_improved))
            break;
        pass_start_height_limit_um = height_limit_um.load(memory_order_relaxed);
    }
}

void LayoutGraphSearchState::finalize() {

    diag_nodes = 0;
    diag_tiles = 0;
    diag_emitted_poses = 0;
    diag_cold_state_nodes = 0;
    diag_add_state = 0;
    diag_add_boost = 0;
    diag_add_children = 0;
    diag_move_state = 0;
    diag_neighbor_state = 0;
    diag_neighbor_pending = 0;
    diag_blocker_sets = 0;
    diag_readd_queue = 0;
    diag_recovery_targets = 0;
    diag_producers = 0;
    diag_pending_candidates = 0;
    diag_compact_pending_candidates = 0;
    diag_analytic_origins = 0;
    diag_floating_height_cache = 0;
    diag_provenance_tiles = 0;
    diag_contact_evidence = 0;
    diag_support_evidence = 0;
    diag_zero_gap_interfaces = 0;
    diag_open_gap_interfaces = 0;
    diag_legacy_tile_edge_refs = 0;
    diag_contact_graph_exact_nodes = 0;
    diag_contact_graph_fallback_nodes = 0;
    diag_contact_graph_edge_refs = 0;
    diag_contact_graph_added_refs = 0;
    diag_contact_graph_removed_refs = 0;
    diag_contact_graph_shared_refs = 0;
    diag_contact_graph_overlay_depth_max = 0;
    diag_contact_graph_bytes = 0;
    diag_contact_graph_invariant_checks = 0;
    diag_contact_graph_invariant_failures = 0;
    diag_index_bytes = 0;
    diag_active_nodes = 0;
    diag_obsolete_nodes = 0;
    diag_search_exhausted_nodes = 0;
    diag_dead_add_targets = 0;
    {
        lock_guard lock(index_mu);
        diag_index_bytes = index->estimated_bytes();
        index->for_each_node([&](const shared_ptr<Node>& node) {
            ++diag_nodes;
            if (node->cold_state)
                ++diag_cold_state_nodes;
            const bool obsolete_node =
                node->obsolete.load(memory_order_relaxed) ||
                (hard_height_prune && mm2um(node->top_mm) >= height_limit_um.load(memory_order_relaxed));
            if (obsolete_node)
                ++diag_obsolete_nodes;
            else
                ++diag_active_nodes;
            if (node->search_exhausted.load(memory_order_relaxed))
                ++diag_search_exhausted_nodes;
            diag_dead_add_targets += node->add_dead_reason.size();
            diag_tiles += node->part_count();
            if (node->contact_graph_state == ContactGraphState::Exact) {
                ++diag_contact_graph_exact_nodes;
                ++diag_contact_graph_exact_by_operation[node->discovery_operation];
                if (node->contact_graph) {
                    diag_contact_graph_edge_refs += node->contact_graph->edge_refs;
                    const size_t added = node->contact_graph_added_edges;
                    const size_t removed = node->contact_graph_removed_edges;
                    diag_contact_graph_added_refs += added;
                    diag_contact_graph_removed_refs += removed;
                    const uint64_t before_removal = node->contact_graph->edge_refs + removed;
                    diag_contact_graph_shared_refs +=
                        before_removal > added ? static_cast<size_t>(before_removal - added) : 0;
                    note_contact_overlay(node->contact_graph);
                    if (getenv("PACKER_CONTACT_GRAPH_VALIDATE")) {
                        ++diag_contact_graph_invariant_checks;
                        const auto effective = materialize_contact_graph(node->contact_graph);
                        if (effective.size() != node->contact_graph->edge_refs)
                            ++diag_contact_graph_invariant_failures;
                        uint64_t recomputed = 1469598103934665603ULL;
                        for (uint32_t edge_id : effective)
                            recomputed += contact_graph_edge_hash(edge_id);
                        if (recomputed != node->contact_graph->edge_set_hash)
                            ++diag_contact_graph_invariant_failures;
                        const auto endpoints = layout_contact_endpoints(node->layout());
                        for (uint32_t edge_id : effective) {
                            auto evidence = contact_edge_provenance_lookup(edge_id);
                            if (!evidence) {
                                ++diag_contact_graph_invariant_failures;
                                continue;
                            }
                            if (!contact_endpoint_in_sorted(endpoints, evidence->source))
                                ++diag_contact_graph_invariant_failures;
                            if (!contact_endpoint_in_sorted(endpoints, evidence->target))
                                ++diag_contact_graph_invariant_failures;
                        }
                    }
                }
            } else if (node->contact_graph_state == ContactGraphState::LazyFallback) {
                ++diag_contact_graph_fallback_nodes;
                ++diag_contact_graph_fallback_by_operation[node->discovery_operation];
            }
            for (const auto& tile : node->layout()) {
                if (!tile.dependencies)
                    continue;
                ++diag_provenance_tiles;
                // Exact nodes transferred these ids into the node overlay;
                // any remaining per-tile ids are legacy/lazy data and are
                // reported separately rather than merged into graph topology.
                for (uint32_t edge_id : tile.dependencies->contact_edge_ids) {
                    ++diag_legacy_tile_edge_refs;
                    diag_contact_edge_ids.insert(edge_id);
                }
            }
            diag_emitted_poses += node->emitted_add_poses.size();
            diag_add_state += node->add_state.size();
            diag_add_boost += node->add_boost_requested.size();
            diag_add_children += node->add_children_by_type.size();
            diag_move_state += node->move_state.size();
            diag_neighbor_state += node->neighbor_state.size();
            diag_neighbor_pending +=
                node->neighbor_target_pending.size() + node->neighbor_target_counted.size();
            diag_blocker_sets += node->blocker_queued_by_type.size() + node->blocker_complete_by_type.size() +
                                 node->blocker_unfinished_by_type.size();
            diag_readd_queue += node->readd_queue.size();
            diag_recovery_targets += node->recovery_targets.size();
            diag_producers += node->producers.size();
            for (const auto& [key, producer] : node->producers) {
                diag_pending_candidates += producer->pending_candidates.size();
                diag_compact_pending_candidates += producer->pending_candidates_compact.size();
                diag_analytic_origins += producer->cursor.analytic_circle_origins.size();
                diag_floating_height_cache += producer->cursor.floating_height_cache.size();
            }
        });
    }
    for (uint32_t edge_id : diag_contact_edge_ids) {
        const auto evidence = contact_edge_provenance_lookup(edge_id);
        if (!evidence)
            continue;
        if (evidence->kind == 0 || evidence->kind == 1)
            ++diag_contact_evidence;
        else
            ++diag_support_evidence;
        if (evidence->gap_um == 0)
            ++diag_zero_gap_interfaces;
        else if (evidence->kind == 1)
            ++diag_open_gap_interfaces;
    }
    contact_graph_exact_by_operation = Json(Json::Object{});
    for (const auto& [operation, count] : diag_contact_graph_exact_by_operation)
        contact_graph_exact_by_operation[operation] = static_cast<int64_t>(count);
    contact_graph_fallback_by_operation = Json(Json::Object{});
    for (const auto& [operation, count] : diag_contact_graph_fallback_by_operation)
        contact_graph_fallback_by_operation[operation] = static_cast<int64_t>(count);
    contact_graph_policy =
        !model.contact_provenance
            ? "disabled"
            : (diag_contact_graph_fallback_nodes > 0 ? "exact_add_remove_move_overlay_with_lazy_seed_fallback"
                                                     : "exact_add_remove_move_overlay");
    clearance_pruned_by_type = Json(Json::Object{});
    for (size_t type = 0; type < clearance_prune_stats.candidate_prunes_by_type.size(); ++type) {
        const uint64_t count =
            clearance_prune_stats.candidate_prunes_by_type[type].load(memory_order_relaxed);
        if (!count)
            continue;
        const string id =
            type < model.input.parts.size() ? model.input.parts[type].id : "type_" + to_string(type);
        clearance_pruned_by_type[id] = static_cast<int64_t>(count);
    }
    clearance_target_pruned_by_type = Json(Json::Object{});
    for (size_t type = 0; type < clearance_prune_stats.target_prunes_by_type.size(); ++type) {
        const uint64_t count = clearance_prune_stats.target_prunes_by_type[type].load(memory_order_relaxed);
        if (!count)
            continue;
        const string id =
            type < model.input.parts.size() ? model.input.parts[type].id : "type_" + to_string(type);
        clearance_target_pruned_by_type[id] = static_cast<int64_t>(count);
    }
    clearance_candidate_checks = clearance_prune_stats.candidate_checks.load(memory_order_relaxed);
    clearance_candidate_prunes = clearance_prune_stats.candidate_prunes.load(memory_order_relaxed);
    clearance_aabb_overlaps = clearance_prune_stats.candidate_aabb_overlaps.load(memory_order_relaxed);
    clearance_candidate_hit_rate = clearance_candidate_checks
                                       ? static_cast<double>(clearance_candidate_prunes) /
                                             static_cast<double>(clearance_candidate_checks)
                                       : 0.;
    clearance_aabb_hit_rate = clearance_aabb_overlaps ? static_cast<double>(clearance_candidate_prunes) /
                                                            static_cast<double>(clearance_aabb_overlaps)
                                                      : 0.;
    diag_catalog_cache_entries = 0;
    diag_catalog_cache_bytes = 0;
    diag_catalog_key_bytes = 0;
    {
        lock_guard lock(model.floating_catalog_cache_mutex);
        for (const auto& [key, catalog] : model.floating_catalog_cache) {
            diag_catalog_key_bytes += key.capacity() * sizeof(uint64_t);
            if (!catalog)
                continue;
            ++diag_catalog_cache_entries;
            diag_catalog_cache_bytes += catalog->estimated_bytes();
        }
    }
    diag_node_event_tiles = 0;
    diag_audit_tiles = 0;
    diag_example_tiles = 0;
    for (const auto& event : result.node_events)
        diag_node_event_tiles += event.layout.capacity();
    for (const auto& audit : result.arrangement_audits)
        diag_audit_tiles += audit.before.capacity() + audit.after.capacity();
    diag_example_tiles += result.floating_node_examples.size() * 39;
    diag_example_tiles += result.remove_preservation_examples.size() * 78;
    diag_example_tiles += result.move_examples.size() * 78;
    diag_example_tiles += result.move_then_add_chain.size() * 39;
    diag_visited_size = visited.size();
    if (getenv("PACKER_LOG_MALLOC")) {
        log_malloc_stats("before_trim");
        trim_process_heap();
        log_malloc_stats("after_trim");
    }
    memory_accounting_json = Json(Json::Object{});
    if (memory_accounting_every_sec > 0.0 || getenv("PACKER_MEMORY_ACCOUNTING") != nullptr) {
        memory_accounting_json = collect_memory_accounting();
        memory_accounting_json["event"] = "memory_accounting_final";
        memory_accounting_json["sec"] = elapsed_seconds();
        if (memory_accounting_log) {
            memory_accounting_log << json_dump(memory_accounting_json, 0) << '\n';
            memory_accounting_log.flush();
        }
    }
    result.graph_diagnostics = Json::Object{
        {"nodes", static_cast<int64_t>(diag_nodes)},
        {"layout_tiles", static_cast<int64_t>(diag_tiles)},
        {"cold_state_enabled", cold_state_enabled},
        {"cold_state_start_nodes", static_cast<int64_t>(cold_state_start_nodes)},
        {"cold_state_interval_nodes", static_cast<int64_t>(cold_state_interval_nodes)},
        {"cold_state_sweeps", static_cast<int64_t>(cold_state_sweeps.load(memory_order_relaxed))},
        {"cold_state_released_nodes", static_cast<int64_t>(cold_state_nodes.load(memory_order_relaxed))},
        {"cold_state_current_nodes", static_cast<int64_t>(diag_cold_state_nodes)},
        {"cold_state_estimated_bytes_released",
         static_cast<int64_t>(cold_state_estimated_bytes_released.load(memory_order_relaxed))},
        {"cold_state_thawed_nodes", static_cast<int64_t>(cold_state_thawed_nodes.load(memory_order_relaxed))},
        {"cold_state_validation_checks",
         static_cast<int64_t>(cold_state_validation_checks.load(memory_order_relaxed))},
        {"cold_state_validation_failures",
         static_cast<int64_t>(cold_state_validation_failures.load(memory_order_relaxed))},
        {"cold_state_operation_state_preserved", true},
        {"cold_state_compact_tile_bytes", static_cast<int64_t>(sizeof(CompactTile))},
        {"cold_state_cold_tile_bytes", static_cast<int64_t>(sizeof(ColdTile))},
        {"cold_state_reconstruction_skips",
         static_cast<int64_t>(cold_state_reconstruction_skips.load(memory_order_relaxed))},
        {"cold_state_geometry_identity", "exact_key"},
        {"cold_state_release_geometry_guard", "exact_profile_polygon"},
        {"cold_state_semantic_payload", "cold_tiles_preserve_profile_dependencies_scores"},
        {"emitted_add_poses", static_cast<int64_t>(diag_emitted_poses)},
        {"add_state_entries", static_cast<int64_t>(diag_add_state)},
        {"add_boost_entries", static_cast<int64_t>(diag_add_boost)},
        {"add_child_entries", static_cast<int64_t>(diag_add_children)},
        {"move_state_entries", static_cast<int64_t>(diag_move_state)},
        {"neighbor_state_entries", static_cast<int64_t>(diag_neighbor_state)},
        {"neighbor_target_entries", static_cast<int64_t>(diag_neighbor_pending)},
        {"blocker_set_entries", static_cast<int64_t>(diag_blocker_sets)},
        {"readd_queue_entries", static_cast<int64_t>(diag_readd_queue)},
        {"recovery_target_entries", static_cast<int64_t>(diag_recovery_targets)},
        {"producers", static_cast<int64_t>(diag_producers)},
        {"pending_candidates", static_cast<int64_t>(diag_pending_candidates)},
        {"compact_pending_candidates", static_cast<int64_t>(diag_compact_pending_candidates)},
        {"compact_pending_candidates_enabled", compact_pending_candidates_enabled},
        {"compact_pending_candidate_validate", compact_pending_candidate_validate},
        {"compact_pending_candidate_bytes", static_cast<int64_t>(sizeof(CompactPendingCandidate))},
        {"compact_pending_tile_bytes", static_cast<int64_t>(sizeof(Tile))},
        {"compact_pending_batches_compacted",
         static_cast<int64_t>(compact_candidate_batches_compacted.load(memory_order_relaxed))},
        {"compact_pending_items_compacted",
         static_cast<int64_t>(compact_candidate_items_compacted.load(memory_order_relaxed))},
        {"compact_pending_items_materialized",
         static_cast<int64_t>(compact_candidate_items_materialized.load(memory_order_relaxed))},
        {"compact_pending_conversion_fallbacks",
         static_cast<int64_t>(compact_candidate_conversion_fallbacks.load(memory_order_relaxed))},
        {"analytic_circle_origins", static_cast<int64_t>(diag_analytic_origins)},
        {"floating_height_cache_entries", static_cast<int64_t>(diag_floating_height_cache)},
        {"contact_provenance_enabled", model.contact_provenance},
        {"contact_graph_policy", contact_graph_policy},
        {"contact_graph_exact_nodes", static_cast<int64_t>(diag_contact_graph_exact_nodes)},
        {"contact_graph_lazy_fallback_nodes", static_cast<int64_t>(diag_contact_graph_fallback_nodes)},
        {"contact_graph_exact_nodes_by_operation", contact_graph_exact_by_operation},
        {"contact_graph_fallback_nodes_by_operation", contact_graph_fallback_by_operation},
        {"contact_graph_exact_root_attempts", static_cast<int64_t>(contact_graph_exact_root_nodes.load())},
        {"contact_graph_exact_add_attempts", static_cast<int64_t>(contact_graph_exact_add_nodes.load())},
        {"contact_graph_exact_structural_attempts",
         static_cast<int64_t>(contact_graph_exact_structural_nodes.load())},
        {"contact_graph_fallback_parent_not_exact_attempts",
         static_cast<int64_t>(contact_graph_fallback_parent_not_exact.load())},
        {"contact_graph_fallback_unsupported_operation_attempts",
         static_cast<int64_t>(contact_graph_fallback_unsupported_operation.load())},
        {"contact_graph_fallback_pending_mismatch_attempts",
         static_cast<int64_t>(contact_graph_fallback_pending_mismatch.load())},
        {"contact_graph_fallback_resolve_failed_attempts",
         static_cast<int64_t>(contact_graph_fallback_resolve_failed.load())},
        {"contact_graph_fallback_edge_lookup_failed_attempts",
         static_cast<int64_t>(contact_graph_fallback_edge_lookup_failed.load())},
        {"contact_graph_fallback_root_has_pending_attempts",
         static_cast<int64_t>(contact_graph_fallback_root_has_pending.load())},
        {"contact_graph_fallback_root_layout_needs_provenance_attempts",
         static_cast<int64_t>(contact_graph_fallback_root_layout_needs_provenance.load())},
        {"contact_graph_overlay_count", static_cast<int64_t>(diag_contact_graph_overlays.size())},
        {"contact_graph_overlay_depth_max", static_cast<int64_t>(diag_contact_graph_overlay_depth_max)},
        {"contact_graph_edge_refs", static_cast<int64_t>(diag_contact_graph_edge_refs)},
        {"contact_graph_added_edge_refs", static_cast<int64_t>(diag_contact_graph_added_refs)},
        {"contact_graph_removed_edge_refs", static_cast<int64_t>(diag_contact_graph_removed_refs)},
        {"contact_graph_shared_edge_refs", static_cast<int64_t>(diag_contact_graph_shared_refs)},
        {"contact_graph_estimated_bytes", static_cast<int64_t>(diag_contact_graph_bytes)},
        {"contact_graph_invariant_checks", static_cast<int64_t>(diag_contact_graph_invariant_checks)},
        {"contact_graph_invariant_failures", static_cast<int64_t>(diag_contact_graph_invariant_failures)},
        {"clearance_prune_enabled", model.clearance_prune},
        {"clearance_target_prune_enabled", model.clearance_target_prune},
        {"clearance_index_builds",
         static_cast<int64_t>(clearance_prune_stats.index_builds.load(memory_order_relaxed))},
        {"clearance_interface_records",
         static_cast<int64_t>(clearance_prune_stats.interface_records.load(memory_order_relaxed))},
        {"clearance_open_interface_records",
         static_cast<int64_t>(clearance_prune_stats.open_interface_records.load(memory_order_relaxed))},
        {"clearance_zero_gap_interface_records",
         static_cast<int64_t>(clearance_prune_stats.zero_gap_interface_records.load(memory_order_relaxed))},
        {"clearance_interface_probe_records",
         static_cast<int64_t>(clearance_prune_stats.interface_probes.load(memory_order_relaxed))},
        {"clearance_max_open_gap_mm",
         static_cast<double>(clearance_prune_stats.max_open_gap_um.load(memory_order_relaxed)) * 1e-6},
        {"clearance_target_checks",
         static_cast<int64_t>(clearance_prune_stats.target_checks.load(memory_order_relaxed))},
        {"clearance_target_prunes",
         static_cast<int64_t>(clearance_prune_stats.target_prunes.load(memory_order_relaxed))},
        {"clearance_target_volume_prunes",
         static_cast<int64_t>(clearance_prune_stats.target_volume_prunes.load(memory_order_relaxed))},
        {"clearance_target_box_free_space_checks",
         static_cast<int64_t>(clearance_prune_stats.target_box_free_space_checks.load(memory_order_relaxed))},
        {"clearance_target_box_free_space_prunes",
         static_cast<int64_t>(clearance_prune_stats.target_box_free_space_prunes.load(memory_order_relaxed))},
        {"clearance_target_aabb_lookahead_checks",
         static_cast<int64_t>(clearance_prune_stats.target_aabb_lookahead_checks.load(memory_order_relaxed))},
        {"clearance_target_aabb_lookahead_prunes",
         static_cast<int64_t>(clearance_prune_stats.target_aabb_lookahead_prunes.load(memory_order_relaxed))},
        {"clearance_target_aabb_lookahead_soundness_failures",
         static_cast<int64_t>(
             clearance_prune_stats.target_aabb_lookahead_soundness_failures.load(memory_order_relaxed))},
        {"clearance_target_prune_soundness_failures",
         static_cast<int64_t>(
             clearance_prune_stats.target_prune_soundness_failures.load(memory_order_relaxed))},
        {"clearance_candidate_checks", static_cast<int64_t>(clearance_candidate_checks)},
        {"clearance_candidate_aabb_overlaps", static_cast<int64_t>(clearance_aabb_overlaps)},
        {"clearance_candidate_prunes", static_cast<int64_t>(clearance_candidate_prunes)},
        {"clearance_candidate_hit_rate", clearance_candidate_hit_rate},
        {"clearance_aabb_overlap_hit_rate", clearance_aabb_hit_rate},
        {"clearance_lower_bound_probes",
         static_cast<int64_t>(clearance_prune_stats.lower_bound_probes.load(memory_order_relaxed))},
        {"clearance_duplicate_endpoint_prunes",
         static_cast<int64_t>(clearance_prune_stats.duplicate_endpoint_prunes.load(memory_order_relaxed))},
        {"clearance_candidate_sample_prunes",
         static_cast<int64_t>(clearance_prune_stats.candidate_sample_prunes.load(memory_order_relaxed))},
        {"clearance_prior_vertex_prunes",
         static_cast<int64_t>(clearance_prune_stats.prior_vertex_prunes.load(memory_order_relaxed))},
        {"clearance_closed_interface_probe_prunes",
         static_cast<int64_t>(
             clearance_prune_stats.closed_interface_probe_prunes.load(memory_order_relaxed))},
        {"clearance_pruned_by_type", clearance_pruned_by_type},
        {"clearance_target_pruned_by_type", clearance_target_pruned_by_type},
        {"contact_provenance_tiles", static_cast<int64_t>(diag_provenance_tiles)},
        {"legacy_tile_contact_edge_refs", static_cast<int64_t>(diag_legacy_tile_edge_refs)},
        // Evidence counters below count unique canonical edges reachable from
        // exact overlays (plus legacy tile ids), not per-Tile occurrences.
        {"contact_evidence_edges", static_cast<int64_t>(diag_contact_evidence)},
        {"unique_contact_edge_ids", static_cast<int64_t>(diag_contact_edge_ids.size())},
        {"contact_edge_registry_entries", static_cast<int64_t>(contact_edge_provenance_registry_size())},
        {"support_evidence_edges", static_cast<int64_t>(diag_support_evidence)},
        {"zero_gap_interfaces", static_cast<int64_t>(diag_zero_gap_interfaces)},
        {"open_gap_interfaces", static_cast<int64_t>(diag_open_gap_interfaces)},
        {"queue_tasks", static_cast<int64_t>(use_node_frontier ? node_frontier->size() : queue->size())},
        {"queue_deferred_tasks", static_cast<int64_t>(use_node_frontier ? 0 : queue->deferred_size())},
        {"queue_total_tasks",
         static_cast<int64_t>(use_node_frontier ? node_frontier->total_pending() : queue->total_pending())},
        {"queue_deferred_peak", static_cast<int64_t>(use_node_frontier ? 0 : queue->deferred_peak())},
        {"queue_promoted_deferred", static_cast<int64_t>(use_node_frontier ? 0 : queue->promoted_deferred())},
        {"queue_deferred_dropped", static_cast<int64_t>(use_node_frontier ? 0 : queue->deferred_dropped())},
        {"node_frontier_enabled", use_node_frontier},
        {"node_frontier_pending", static_cast<int64_t>(use_node_frontier ? node_frontier->size() : 0)},
        {"node_frontier_deferred",
         static_cast<int64_t>(use_node_frontier ? node_frontier->deferred_size() : 0)},
        {"node_frontier_peak", static_cast<int64_t>(use_node_frontier ? node_frontier->peak() : 0)},
        {"node_frontier_deferred_peak",
         static_cast<int64_t>(use_node_frontier ? node_frontier->deferred_peak() : 0)},
        {"node_frontier_width", static_cast<int64_t>(internal_node_frontier_width)},
        {"node_frontier_claims", static_cast<int64_t>(node_frontier_claims.load())},
        {"node_frontier_ops_processed", static_cast<int64_t>(node_frontier_ops_processed.load())},
        {"node_frontier_requeues", static_cast<int64_t>(node_frontier_requeues.load())},
        {"queue_retry_nodes", static_cast<int64_t>(queue->retry_node_size())},
        {"queue_retry_nodes_peak", static_cast<int64_t>(queue->retry_node_peak())},
        {"queue_retry_nodes_enqueued", static_cast<int64_t>(queue->retry_node_enqueued())},
        {"catalog_cache_entries", static_cast<int64_t>(diag_catalog_cache_entries)},
        {"catalog_cache_estimated_bytes", static_cast<int64_t>(diag_catalog_cache_bytes)},
        {"catalog_cache_key_bytes", static_cast<int64_t>(diag_catalog_key_bytes)},
        {"index_estimated_bytes", static_cast<int64_t>(diag_index_bytes)},
        {"node_event_count", static_cast<int64_t>(result.node_events.size())},
        {"node_event_limit", static_cast<int64_t>(node_event_limit)},
        {"node_event_layout_tiles", static_cast<int64_t>(diag_node_event_tiles)},
        {"audit_layout_tiles", static_cast<int64_t>(diag_audit_tiles)},
        {"example_layout_tiles_approx", static_cast<int64_t>(diag_example_tiles)},
        {"visited_keys", static_cast<int64_t>(diag_visited_size)},
        {"memory_accounting", memory_accounting_json},
        {"active_nodes", static_cast<int64_t>(diag_active_nodes)},
        {"obsolete_nodes", static_cast<int64_t>(diag_obsolete_nodes)},
        {"search_exhausted_nodes", static_cast<int64_t>(diag_search_exhausted_nodes)},
        {"dead_add_targets", static_cast<int64_t>(diag_dead_add_targets)},
        {"dead_add_targets_marked", static_cast<int64_t>(dead_add_targets_marked.load(memory_order_relaxed))},
        {"dead_add_no_candidates", static_cast<int64_t>(dead_add_no_candidates.load(memory_order_relaxed))},
        {"dead_add_height_blocked", static_cast<int64_t>(dead_add_height_blocked.load(memory_order_relaxed))},
        {"dead_add_fit_or_duplicate",
         static_cast<int64_t>(dead_add_fit_or_duplicate.load(memory_order_relaxed))},
        {"add_dead_next_target_schedules",
         static_cast<int64_t>(add_dead_next_target_schedules.load(memory_order_relaxed))},
        {"add_type_order_holds", static_cast<int64_t>(add_type_order_holds.load(memory_order_relaxed))},
        {"add_frontier_closed_nodes",
         static_cast<int64_t>(add_frontier_closed_nodes.load(memory_order_relaxed))},
        {"add_tasks_skipped_closed",
         static_cast<int64_t>(add_tasks_skipped_closed.load(memory_order_relaxed))},
        {"blocker_scan_schedules", static_cast<int64_t>(blocker_scan_schedules.load(memory_order_relaxed))},
        {"blocker_children_created",
         static_cast<int64_t>(blocker_children_created.load(memory_order_relaxed))},
        {"blocker_scans_no_children",
         static_cast<int64_t>(blocker_scans_no_children.load(memory_order_relaxed))},
        {"blocker_max_targets_per_node", static_cast<int64_t>(graph_blocker_max_targets_per_node)},
        {"search_exhausted_nodes_marked",
         static_cast<int64_t>(search_exhausted_nodes_marked.load(memory_order_relaxed))},
        {"exhausted_tasks_skipped", static_cast<int64_t>(exhausted_tasks_skipped.load(memory_order_relaxed))},
        {"complete_layouts_rejected_at_threshold",
         static_cast<int64_t>(complete_threshold_rejection_count.load(memory_order_relaxed))},
        {"incumbent_rediscoveries",
         static_cast<int64_t>(incumbent_rediscovery_count.load(memory_order_relaxed))},
        {"internal_lns_enabled", internal_lns_enabled},
        {"live_tile_key_count", static_cast<int64_t>(g_live_tile_key_count.load(memory_order_relaxed))},
        {"live_tile_key_bytes", static_cast<int64_t>(g_live_tile_key_bytes.load(memory_order_relaxed))},
        {"node_producer_estimated_bytes",
         static_cast<int64_t>(
             diag_nodes * sizeof(Node) + diag_tiles * sizeof(CompactTile) +
             diag_producers * sizeof(Producer) + diag_pending_candidates * sizeof(Tile) +
             diag_compact_pending_candidates * sizeof(CompactPendingCandidate) + diag_emitted_poses * 48 +
             (diag_add_state + diag_add_boost + diag_add_children + diag_move_state + diag_neighbor_state +
              diag_neighbor_pending + diag_blocker_sets + diag_readd_queue + diag_recovery_targets) *
                 64)}};
    result.elapsed_sec = chrono::duration<double>(Clock::now() - started).count();
    result.max_placed = max(result.max_placed, result.best_layout.size());
    result.timed_out = !result.zero_lid_reached && Clock::now() >= deadline &&
                       (!result.found || model.improve_after_solution);
    result.expanded = expanded.load(memory_order_relaxed);
    result.generated = generated.load(memory_order_relaxed);
    result.duplicate_edges = duplicate_edges.load(memory_order_relaxed);
    result.add_edges = add_edges.load(memory_order_relaxed);
    result.validated_rearrangements = validated_rearrangements.load(memory_order_relaxed);
    result.accepted_rearrangements = accepted_rearrangements.load(memory_order_relaxed);
    result.unfinished_candidate_generations = unfinished_generations.load(memory_order_relaxed);
    result.unfinished_rearrangements = unfinished_rearrangements.load(memory_order_relaxed);
    result.truncated_tasks = truncated_tasks.load(memory_order_relaxed);
    result.blocker_scans = blocker_scans.load(memory_order_relaxed);
    result.dropped_tasks = frontier_dropped();
    result.queue_peak = use_node_frontier ? node_frontier->peak() : queue->peak();
    result.queue_capacity = graph_queue_capacity;
    result.memory_guard_mb = memory_guard_mb;
    result.memory_guard_hit = memory_guard_hit.load(memory_order_relaxed);
    result.pending_tasks = use_node_frontier ? node_frontier->size() : queue->size();
    result.equations = equations.load(memory_order_relaxed);
    result.single_step_add_edges = add_edges.load(memory_order_relaxed);
    result.single_step_remove_edges = remove_edges.load(memory_order_relaxed);
    result.executed_move_edges = executed_moves.load(memory_order_relaxed);
    result.move_tasks = move_tasks_scheduled.load(memory_order_relaxed);
    result.neighbor_scans = neighbor_scan_count.load(memory_order_relaxed);
    result.neighbor_pages = neighbor_page_count.load(memory_order_relaxed);
    result.neighbor_target_tasks = neighbor_target_tasks.load(memory_order_relaxed);
    result.neighbor_continuation_started = neighbor_continuation_started.load(memory_order_relaxed);
    result.neighbor_continuation_children = neighbor_continuation_children.load(memory_order_relaxed);
    result.neighbor_matches = neighbor_match_count.load(memory_order_relaxed);
    result.neighbor_new_links = neighbor_new_link_count.load(memory_order_relaxed);
    result.neighbor_continuation_enabled = neighbor_continuation_enabled;
    result.wall_events = wall_event_count.load(memory_order_relaxed);
    result.escape_trials = escape_trial_count.load(memory_order_relaxed);
    result.escape_removed_parts = escape_removed_parts_count.load(memory_order_relaxed);
    result.escape_add_tasks = escape_add_task_count.load(memory_order_relaxed);
    result.escape_improvements = escape_improvement_count.load(memory_order_relaxed);
    result.wall_max_escape_level = wall_max_escape_level.load(memory_order_relaxed);
    result.wall_full_restarts = wall_full_restart_count.load(memory_order_relaxed);
    result.repair_lateral_rejections = repair_lateral_rejection_count.load(memory_order_relaxed);
    result.wall_escape_enabled = wall_escape_enabled;
    result.wall_stagnation_expansions = wall_stagnation_expansions;
    result.repair_lateral_limit = repair_lateral_limit;
    result.candidate_order_randomized = candidate_order_randomized;
    result.candidate_random_seed = candidate_random_seed;
    result.hard_height_prune_enabled = hard_height_prune;
    result.height_pruned_children = height_pruned_child_count.load(memory_order_relaxed);
    result.complete_layouts_rejected_at_threshold =
        complete_threshold_rejection_count.load(memory_order_relaxed);
    result.incumbent_rediscoveries = incumbent_rediscovery_count.load(memory_order_relaxed);
    result.obsolete_tasks_skipped = obsolete_task_skip_count.load(memory_order_relaxed);
    result.obsolete_tasks_purged = obsolete_task_purge_count.load(memory_order_relaxed);
    result.incumbent_files_written = incumbent_files_written;
    result.internal_lns_enabled = internal_lns_enabled;
    result.internal_direction_episodes = internal_direction_episodes.load(memory_order_relaxed);
    result.internal_direction_switches = internal_direction_switches.load(memory_order_relaxed);
    result.internal_perturbations = internal_perturbation_count.load(memory_order_relaxed);
    result.internal_seed_nodes_registered = internal_seed_nodes.load(memory_order_relaxed);
    result.internal_duplicate_seeds = internal_duplicate_seeds.load(memory_order_relaxed);
    result.final_active_nodes = diag_active_nodes;
    result.final_obsolete_nodes = diag_obsolete_nodes;
    result.resource_limit_hit = resource_limit_hit.load(memory_order_relaxed);
    result.height_repair_enabled = height_repair_enabled;
    result.height_repair_nodes_started = height_repair_nodes_started.load(memory_order_relaxed);
    result.height_repair_moves_scheduled = height_repair_moves_scheduled.load(memory_order_relaxed);
    result.height_repair_children = height_repair_children.load(memory_order_relaxed);
    result.height_repair_lateral_children = height_repair_lateral_children.load(memory_order_relaxed);
    result.height_repair_down_children = height_repair_down_children.load(memory_order_relaxed);
    result.height_repair_upward_rejections = height_repair_upward_rejections.load(memory_order_relaxed);
    result.height_repair_failed_nodes = height_repair_failed_nodes.load(memory_order_relaxed);
    result.height_limit_updates = height_limit_updates.load(memory_order_relaxed);
    result.final_height_limit_mm = double(height_limit_um.load(memory_order_relaxed)) * 1e-6;
    result.beam_enabled = beam_enabled;
    result.beam_mode = beam_enabled ? beam_mode : string("off");
    result.strict_layer_barrier = strict_layer_barrier;
    result.beam_width_start = beam_width_start;
    result.beam_width_final = beam_k.load(memory_order_relaxed);
    result.beam_passes = beam_passes.load(memory_order_relaxed);
    result.beam_deferred_nodes = beam_deferred_nodes.load(memory_order_relaxed);
    result.beam_promoted_nodes = beam_promoted_nodes.load(memory_order_relaxed);
    result.beam_frontier_exhausted = beam_frontier_exhausted.load(memory_order_relaxed);
    result.beam_width_cap_hit = beam_width_cap_hit.load(memory_order_relaxed);
    result.strict_new_nodes_expanded = strict_new_nodes_expanded.load(memory_order_relaxed);
    result.strict_suppressed_local_tasks = strict_suppressed_local_tasks.load(memory_order_relaxed);
    result.strict_height_pruned_nodes = strict_height_pruned_nodes.load(memory_order_relaxed);
    result.strict_layers_processed = strict_layers_processed.load(memory_order_relaxed);
    result.post_beam_repair_ran = post_beam_repair_ran.load(memory_order_relaxed);
    result.post_beam_repair_seeded_tasks = post_beam_repair_seeded_tasks.load(memory_order_relaxed);
    result.post_beam_repair_expanded_tasks = post_beam_repair_expanded_tasks.load(memory_order_relaxed);
    if (memory_guard_hit.load(memory_order_relaxed) && result.failure_reason.empty())
        result.failure_reason = "layout graph RSS memory guard reached";
    result.candidate_generation_sec = double(candidate_generation_ns.load(memory_order_relaxed)) * 1e-9;
    result.catalog_builds = model.floating_catalog_builds.load(memory_order_relaxed);
    result.catalog_reuses = model.floating_catalog_reuses.load(memory_order_relaxed);
    result.catalog_build_sec = double(model.floating_catalog_ns.load(memory_order_relaxed)) * 1e-9;
    result.catalog_resumes = model.floating_catalog_resumes.load(memory_order_relaxed);
    result.completed_segment_skips = model.floating_completed_segment_skips.load(memory_order_relaxed);
    result.axis_box_precheck_calls = axis_box_precheck_calls.load(memory_order_relaxed);
    result.axis_box_precheck_rejections = axis_box_precheck_rejections.load(memory_order_relaxed);
    result.axis_box_precheck_accepts = axis_box_precheck_accepts.load(memory_order_relaxed);
    result.axis_box_fallback_calls = axis_box_fallback_calls.load(memory_order_relaxed);
    result.axis_box_fallback_poses = axis_box_fallback_poses.load(memory_order_relaxed);
    result.axis_box_blocker_checks = axis_box_blocker_checks.load(memory_order_relaxed);
    result.axis_box_single_opening_blockers = axis_box_single_opening_blockers.load(memory_order_relaxed);
    result.axis_box_opening_layouts = axis_box_opening_layouts.load(memory_order_relaxed);
    result.axis_box_pair_release_scans = axis_box_pair_release_scans.load(memory_order_relaxed);
    result.axis_box_pair_release_nodes = axis_box_pair_release_nodes.load(memory_order_relaxed);
    result.axis_box_targeted_pair_attempts = axis_box_targeted_pair_attempts.load(memory_order_relaxed);
    result.axis_box_targeted_pair_success = axis_box_targeted_pair_success.load(memory_order_relaxed);
    result.planar_solves = model.floating_planar_solves.load(memory_order_relaxed);
    result.planar_solve_sec = double(model.floating_planar_ns.load(memory_order_relaxed)) * 1e-9;
    result.z_interval_queries = model.floating_z_interval_queries.load(memory_order_relaxed);
    result.z_interval_cache_hits = model.floating_z_interval_cache_hits.load(memory_order_relaxed);
    result.z_interval_sec = double(model.floating_z_interval_ns.load(memory_order_relaxed)) * 1e-9;
    result.validation_checks = model.floating_validation_checks.load(memory_order_relaxed);
    result.validation_sec = double(model.floating_validation_ns.load(memory_order_relaxed)) * 1e-9;
    {
        lock_guard lock(index_mu);
        const auto stats = index->stats();
        result.index_full_lookups = stats.full_lookups;
        result.index_drop_lookups = stats.drop_lookups;
        result.index_full_hits = stats.full_hits;
        result.index_drop_hits = stats.drop_hits;
        result.index_bucket_nodes_visited = stats.bucket_nodes_visited;
        result.index_neighbor_queries = stats.neighbor_queries;
        result.index_explicit_edges = stats.explicit_edges;
        result.index_peak_bucket = stats.peak_drop_bucket;
    }
    result.unique_layouts = registered_nodes.load(memory_order_relaxed);
    result.interrupted_generations = result.unfinished_candidate_generations > 0 ||
                                     result.unfinished_rearrangements > 0 || result.dropped_tasks > 0;
    result.exhausted = !stop.load(memory_order_relaxed) && !result.timed_out && queue->empty() &&
                       result.unfinished_candidate_generations == 0 &&
                       result.unfinished_rearrangements == 0 && result.dropped_tasks == 0 &&
                       !result.resource_limit_hit && !result.beam_width_cap_hit;
    result.best_layout = best_node ? best_node->layout() : result.best_layout;
    {
        lock_guard lock(audit_mu);
        result.arrangement_audits = move(audits);
    }
    if (!result.move_then_add_chain.empty()) {
        result.example_chain = result.move_then_add_chain;
    } else if (auto chain = ancestor_chain(best_node, 8)) {
        result.example_chain = move(*chain);
    }
    if (result.resource_limit_hit && result.failure_reason.empty())
        result.failure_reason = "graph node limit reached before exhaustion";
    if (event_log.enabled) {
        const size_t rss_kb = process_resident_kb();
        ostringstream j;
        j << "{\"t\":" << fixed << setprecision(6) << elapsed_seconds() << ",\"event\":\"run_end\""
          << ",\"rss_kb\":" << rss_kb << ",\"nodes\":" << result.unique_layouts
          << ",\"expanded\":" << result.expanded << ",\"generated\":" << result.generated
          << ",\"add_edges\":" << result.single_step_add_edges
          << ",\"remove_edges\":" << result.single_step_remove_edges
          << ",\"move_edges\":" << result.executed_move_edges
          << ",\"duplicate_edges\":" << result.duplicate_edges << ",\"queue_peak\":" << result.queue_peak
          << ",\"queue_dropped\":" << result.dropped_tasks
          << ",\"live_tile_key_cnt\":" << g_live_tile_key_count.load(memory_order_relaxed)
          << ",\"live_tile_key_bytes\":" << g_live_tile_key_bytes.load(memory_order_relaxed)
          << ",\"memory_guard_hit\":" << (result.memory_guard_hit ? "true" : "false")
          << ",\"exhausted\":" << (result.exhausted ? "true" : "false")
          << ",\"timed_out\":" << (result.timed_out ? "true" : "false") << ",\"failure_reason\":\""
          << graph_log_json_string(result.failure_reason) << "\""
          << "}";
        event_log.log(j.str(), true);
    }
}

} // namespace layout_graph_detail
} // namespace face_tiling
