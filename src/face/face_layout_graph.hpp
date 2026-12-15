#pragma once

// Single-step floating layout graph (version 2).
//
// The graph implementation is split into real methods of
// layout_graph_detail::LayoutGraphSearchState.  Helper declarations live in
// normal internal headers under face/internal; method bodies are compiled from
// the layout_graph_search_*.cpp translation units.
#include "face/internal/layout_graph_helpers.hpp"
#include "face/internal/layout_graph_node.hpp"
#include "face/internal/layout_graph_task_queue.hpp"
#include "face/internal/layout_graph_frontier.hpp"
#include "face/internal/layout_graph_search_utils.hpp"

using GraphProgress = function<void(const LayoutGraphSearchResult&)>;

namespace layout_graph_detail {
inline thread_local std::vector<Task>* worker_local_task_buffer=nullptr;
inline thread_local const Node* worker_local_node=nullptr;

class LayoutGraphSearchState {
public:
    LayoutGraphSearchState(
        const Model& model,
        GlobalVisited& visited,
        Clock::time_point deadline,
        int threads,
        size_t initial_placed,
        const Layout& initial_best,
        Clock::time_point started,
        const Layout* seed_layout,
        const string& output_dir);
    LayoutGraphSearchResult run(GraphProgress on_progress);

private:
    const Model& model;
    GlobalVisited& visited;
    Clock::time_point deadline;
    int threads;
    size_t initial_placed;
    const Layout& initial_best;
    Clock::time_point started;
    const Layout* seed_layout;
    const string& output_dir;

    // Shared search state.  These were local variables of the former
    // monolithic layout_graph_search() function.
    LayoutGraphSearchResult result;
    GraphProgress report_progress;
    GraphEventLogger event_log;
    atomic<bool> stop{false};
    exception_ptr worker_error;
    const Json& graph_config;
    size_t internal_protected_priority_prefix;
    vector<char> graph_hard_protected_type_mask;
    bool cold_state_enabled;
    size_t cold_state_start_nodes;
    size_t cold_state_interval_nodes;
    bool internal_lns_requested;
    size_t graph_queue_capacity;
    size_t configured_max_graph_nodes;
    double memory_guard_mb;
    bool height_repair_enabled;
    size_t height_repair_max_moves;
    size_t graph_type_branch_limit;
    size_t graph_blocker_max_targets_per_node;
    bool neighbor_continuation_enabled;
    bool wall_escape_enabled;
    size_t wall_stagnation_expansions;
    double wall_escape_cooldown_sec;
    size_t wall_remove_count;
    double wall_remove_growth_factor;
    size_t wall_max_trials;
    size_t repair_lateral_limit;
    bool internal_lns_enabled;
    string internal_scheduler_mode;
    bool internal_solver_quality;
    bool internal_node_frontier_enabled;
    size_t internal_node_frontier_width;
    double internal_legacy_direction_sec;
    double internal_direction_absolute_cap_sec;
    double internal_direction_min_sec;
    size_t internal_min_direction_expansions;
    size_t internal_stagnation_expansions;
    size_t internal_progress_grace_expansions;
    size_t internal_direction_max_nodes;
    size_t internal_node_budget_extension;
    size_t internal_progress_window_expansions;
    size_t internal_wall_yield_window_expansions;
    size_t internal_wall_min_direction_expansions;
    double internal_wall_cooldown_sec;
    size_t internal_partial_no_deep_progress_expansions;
    double internal_add_child_yield_threshold;
    bool internal_checkpoint_allow_add_yield_extension;
    double internal_checkpoint_add_yield_threshold;
    size_t internal_partial_add_yield_extension_limit;
    size_t internal_suspended_task_cap;
    size_t internal_max_resume_attempts;
    double internal_status_every_sec;
    size_t internal_max_node_budget_extensions;
    size_t internal_no_deep_progress_expansions;
    size_t internal_no_deep_progress_nodes;
    bool internal_bootstrap_enabled;
    size_t internal_bootstrap_direction_max_nodes;
    size_t internal_bootstrap_node_budget_extension;
    size_t internal_bootstrap_max_node_budget_extensions;
    size_t internal_bootstrap_stagnation_expansions;
    size_t internal_bootstrap_no_deep_progress_expansions;
    size_t internal_bootstrap_no_deep_progress_nodes;
    size_t graph_worker_local_task_budget;
    size_t graph_retry_node_task_budget;
    bool graph_queue_retry_nodes_enabled;
    double graph_candidate_slice_ms;
    bool internal_depth_priority_enabled;
    size_t internal_depth_window;
    double internal_depth_pressure_high_ratio;
    double internal_depth_pressure_low_ratio;
    size_t internal_deferred_task_cap;
    size_t internal_destroy_base;
    double internal_destroy_growth;
    size_t internal_destroy_max_parts;
    uint64_t candidate_random_seed;
    uint64_t internal_elite_source_percent;
    bool candidate_order_randomized;
    bool compact_pending_candidates_enabled;
    bool compact_pending_candidate_validate;
    double memory_accounting_every_sec;
    bool hard_height_prune;
    size_t node_event_limit;
    int64_t initial_height_limit_um;
    atomic<int64_t> height_limit_um;
    atomic<uint64_t> height_repair_nodes_started{0};
    atomic<uint64_t> height_repair_moves_scheduled{0};
    atomic<uint64_t> height_repair_children{0};
    atomic<uint64_t> height_repair_lateral_children{0};
    atomic<uint64_t> height_repair_down_children{0};
    atomic<uint64_t> height_repair_upward_rejections{0};
    atomic<uint64_t> height_repair_failed_nodes{0};
    atomic<uint64_t> height_limit_updates{0};
    atomic<bool> memory_guard_hit{false};
    atomic<uint64_t> memory_checks{0};
    size_t beam_width_start;
    size_t beam_width_max;
    size_t beam_growth_factor;
    string beam_mode;
    bool beam_enabled;
    bool strict_layer_barrier;
    atomic<size_t> beam_k;
    mutex beam_mu;
    atomic<uint64_t> beam_passes{0},beam_deferred_nodes{0},beam_promoted_nodes{0};
    atomic<bool> beam_frontier_exhausted{false};
    atomic<bool> beam_width_cap_hit{false};
    atomic<bool> strict_beam_add_phase;
    bool post_beam_repair_enabled;
    atomic<uint64_t> strict_new_nodes_expanded{0};
    atomic<uint64_t> strict_suppressed_local_tasks{0};
    atomic<uint64_t> strict_height_pruned_nodes{0};
    atomic<uint64_t> strict_layers_processed{0};
    atomic<bool> post_beam_repair_ran{false};
    atomic<uint64_t> post_beam_repair_seeded_tasks{0};
    atomic<uint64_t> post_beam_repair_expanded_tasks{0};
    map<size_t,vector<shared_ptr<Node>>> strict_known;
    map<size_t,unordered_set<const Node*>> strict_known_keys;
    unordered_set<const Node*> strict_active;
    unordered_set<const Node*> strict_expanded;
    mutex index_mu,state_mu,audit_mu,event_mu;
    set<pair<size_t,size_t>> counted_move_edges;
    mutex result_mu;
    unique_ptr<TaskQueue> queue;
    unique_ptr<NodeFrontier> node_frontier;
    bool use_node_frontier;
    size_t internal_depth_pressure_high;
    size_t internal_depth_pressure_low;
    size_t next_node_id;
    shared_ptr<Node> best_node;
    shared_ptr<Node> deepest_partial_node;
    size_t best_partial_parts;
    double best_partial_hardness_mm3;
    double best_partial_top_mm;
    atomic<size_t> registered_nodes{0};
    const Json& policy;
    struct RecoveryRule {
            size_t type=numeric_limits<size_t>::max();
            size_t min_parts=0;
            bool aabb_fallback=true;
        };
    vector<RecoveryRule> recovery_rules;
    unordered_set<size_t> targeted_pair_types;
    struct EndgameFillRule {
            size_t trigger_type=numeric_limits<size_t>::max();
            size_t within_parts=0;
            vector<size_t> fill_types;
        };
    EndgameFillRule endgame_fill;
    vector<double> part_hardness_mm3;
    using Index=SingleStepLayoutIndex<Node,IdentityKey,size_t,Key>;
    std::optional<Index> index;
    atomic<uint64_t> expanded{0},generated{0},duplicate_edges{0},add_edges{0},remove_edges{0};
    atomic<uint64_t> validated_rearrangements{0},accepted_rearrangements{0};
    atomic<uint64_t> unfinished_generations{0},unfinished_rearrangements{0};
    atomic<uint64_t> truncated_tasks{0},blocker_scans{0};
    atomic<uint64_t> worker_local_batches{0},worker_local_tasks_processed{0};
    atomic<uint64_t> worker_local_tasks_flushed{0},worker_local_tasks_flush_failed{0};
    atomic<uint64_t> worker_local_budget_exhausted{0};
    atomic<uint64_t> retry_node_batches{0},retry_node_ops_rescheduled{0};
    atomic<uint64_t> drop_callback_calls{0},drop_retry_skipped_obsolete{0};
    atomic<uint64_t> retry_node_enqueue_attempts{0};
    atomic<uint64_t> node_frontier_claims{0},node_frontier_ops_processed{0};
    atomic<uint64_t> node_frontier_requeues{0};
    atomic<uint64_t> addnext_task_executions{0},blocker_task_executions{0};
    atomic<uint64_t> move_task_executions{0},neighbor_task_executions{0};
    atomic<uint64_t> move_tasks_scheduled{0},executed_moves{0};
    atomic<uint64_t> neighbor_scan_count{0},neighbor_page_count{0},neighbor_target_tasks{0};
    atomic<uint64_t> neighbor_continuation_started{0},neighbor_continuation_children{0};
    atomic<uint64_t> neighbor_match_count{0},neighbor_new_link_count{0};
    atomic<uint64_t> contact_graph_exact_root_nodes{0};
    atomic<uint64_t> contact_graph_exact_add_nodes{0};
    atomic<uint64_t> contact_graph_exact_structural_nodes{0};
    atomic<uint64_t> contact_graph_fallback_parent_not_exact{0};
    atomic<uint64_t> contact_graph_fallback_unsupported_operation{0};
    atomic<uint64_t> contact_graph_fallback_pending_mismatch{0};
    atomic<uint64_t> contact_graph_fallback_resolve_failed{0};
    atomic<uint64_t> contact_graph_fallback_edge_lookup_failed{0};
    atomic<uint64_t> contact_graph_fallback_root_has_pending{0};
    atomic<uint64_t> contact_graph_fallback_root_layout_needs_provenance{0};
    atomic<uint64_t> wall_event_count{0},escape_trial_count{0};
    atomic<uint64_t> escape_removed_parts_count{0},escape_add_task_count{0};
    atomic<uint64_t> escape_improvement_count{0};
    atomic<uint64_t> wall_consecutive_escapes{0},wall_max_escape_level{0};
    atomic<uint64_t> wall_full_restart_count{0};
    atomic<uint64_t> repair_lateral_rejection_count{0};
    atomic<uint64_t> height_pruned_child_count{0};
    atomic<uint64_t> complete_threshold_rejection_count{0};
    atomic<uint64_t> complete_candidates_validated_count{0};
    atomic<uint64_t> incumbent_rediscovery_count{0};
    atomic<uint64_t> obsolete_task_skip_count{0};
    atomic<uint64_t> obsolete_task_purge_count{0};
    atomic<uint64_t> internal_direction_episodes{0};
    atomic<uint64_t> internal_direction_switches{0};
    atomic<uint64_t> internal_perturbation_count{0};
    atomic<uint64_t> internal_seed_nodes{0};
    atomic<uint64_t> internal_duplicate_seeds{0};
    atomic<uint64_t> internal_node_budget_hits{0};
    atomic<uint64_t> internal_node_budget_extensions{0};
    atomic<uint64_t> internal_node_budget_add_yield_extensions{0};
    atomic<uint64_t> internal_wall_detections{0};
    atomic<uint64_t> dead_add_targets_marked{0};
    atomic<uint64_t> dead_add_no_candidates{0};
    atomic<uint64_t> dead_add_height_blocked{0};
    atomic<uint64_t> dead_add_fit_or_duplicate{0};
    atomic<uint64_t> add_dead_next_target_schedules{0};
    atomic<uint64_t> add_type_order_holds{0};
    atomic<uint64_t> add_frontier_closed_nodes{0};
    atomic<uint64_t> add_tasks_skipped_closed{0};
    atomic<uint64_t> blocker_scan_schedules{0};
    atomic<uint64_t> blocker_children_created{0};
    atomic<uint64_t> blocker_scans_no_children{0};
    atomic<uint64_t> search_exhausted_nodes_marked{0};
    atomic<uint64_t> exhausted_tasks_skipped{0};
    atomic<uint64_t> internal_direction_suspended_tasks{0};
    atomic<uint64_t> internal_direction_resumed_tasks{0};
    atomic<uint64_t> internal_direction_purged_tasks{0};
    atomic<bool> internal_direction_paused{false};
    atomic<uint64_t> last_incumbent_expanded{0};
    atomic<uint64_t> next_escape_epoch{1};
    mutex wall_escape_mu;
    chrono::steady_clock::time_point wall_last_escape_time;
    atomic<size_t> created_node_count{0};
    atomic<uint64_t> cold_state_sweeps{0},cold_state_nodes{0};
    atomic<uint64_t> cold_state_estimated_bytes_released{0};
    atomic<uint64_t> cold_state_thawed_nodes{0};
    atomic<uint64_t> cold_state_validation_checks{0};
    atomic<uint64_t> cold_state_validation_failures{0};
    atomic<size_t> cold_state_last_sweep_nodes{0};
    atomic<bool> cold_state_sweep_running{false};
    atomic<uint64_t> cold_state_reconstruction_skips{0};
    ClearancePruneStats clearance_prune_stats;
    atomic<bool> resource_limit_hit{false};
    atomic<uint64_t> axis_box_precheck_calls{0},axis_box_precheck_rejections{0};
    atomic<uint64_t> axis_box_precheck_accepts{0};
    atomic<uint64_t> axis_box_fallback_calls{0},axis_box_fallback_poses{0};
    atomic<uint64_t> axis_box_blocker_checks{0},axis_box_single_opening_blockers{0};
    atomic<uint64_t> axis_box_opening_layouts{0};
    atomic<uint64_t> axis_box_pair_release_scans{0},axis_box_pair_release_nodes{0};
    atomic<uint64_t> axis_box_targeted_pair_attempts{0},axis_box_targeted_pair_success{0};
    mutex axis_box_opening_mu;
    unordered_set<uint64_t> axis_box_opening_layout_hashes;
    size_t max_graph_nodes;
    atomic<uint64_t> candidate_generation_ns{0},equations{0};
    atomic<uint64_t> compact_candidate_batches_compacted{0};
    atomic<uint64_t> compact_candidate_items_compacted{0};
    atomic<uint64_t> compact_candidate_items_materialized{0};
    atomic<uint64_t> compact_candidate_conversion_fallbacks{0};
    ofstream memory_accounting_log;
    double next_memory_accounting_sec;
    vector<LayoutGraphAudit> audits;
    static constexpr size_t audit_capacity=96;
    struct BeamLayerState {
            unordered_set<const Node*> admitted;
            unordered_set<const Node*> deferred_keys;
            vector<shared_ptr<Node>> deferred;
            size_t admitted_this_pass=0;
        };
    map<size_t,BeamLayerState> beam_layers;
    std::function<void(const shared_ptr<Node>&)> request_height_repair;
    uint64_t incumbent_files_written;
    std::function<void()> cold_sweep_callback;
    size_t diag_nodes;
    size_t diag_tiles;
    size_t diag_emitted_poses;
    size_t diag_cold_state_nodes;
    size_t diag_add_state;
    size_t diag_add_boost;
    size_t diag_add_children;
    size_t diag_move_state;
    size_t diag_neighbor_state;
    size_t diag_neighbor_pending;
    size_t diag_blocker_sets;
    size_t diag_readd_queue;
    size_t diag_recovery_targets;
    size_t diag_producers;
    size_t diag_pending_candidates;
    size_t diag_compact_pending_candidates;
    size_t diag_analytic_origins;
    size_t diag_floating_height_cache;
    size_t diag_provenance_tiles;
    size_t diag_contact_evidence;
    size_t diag_support_evidence;
    size_t diag_zero_gap_interfaces;
    size_t diag_open_gap_interfaces;
    size_t diag_legacy_tile_edge_refs;
    size_t diag_contact_graph_exact_nodes;
    size_t diag_contact_graph_fallback_nodes;
    map<string,size_t> diag_contact_graph_exact_by_operation;
    map<string,size_t> diag_contact_graph_fallback_by_operation;
    size_t diag_contact_graph_edge_refs;
    size_t diag_contact_graph_added_refs;
    size_t diag_contact_graph_removed_refs;
    size_t diag_contact_graph_shared_refs;
    size_t diag_contact_graph_overlay_depth_max;
    size_t diag_contact_graph_bytes;
    size_t diag_contact_graph_invariant_checks;
    size_t diag_contact_graph_invariant_failures;
    unordered_set<uint32_t> diag_contact_edge_ids;
    unordered_set<const ContactGraphOverlay*> diag_contact_graph_overlays;
    size_t diag_index_bytes;
    size_t diag_active_nodes;
    size_t diag_obsolete_nodes;
    size_t diag_search_exhausted_nodes;
    size_t diag_dead_add_targets;
    Json contact_graph_exact_by_operation;
    Json contact_graph_fallback_by_operation;
    string contact_graph_policy;
    Json clearance_pruned_by_type;
    Json clearance_target_pruned_by_type;
    uint64_t clearance_candidate_checks;
    uint64_t clearance_candidate_prunes;
    uint64_t clearance_aabb_overlaps;
    double clearance_candidate_hit_rate;
    double clearance_aabb_hit_rate;
    size_t diag_catalog_cache_entries;
    size_t diag_catalog_cache_bytes;
    size_t diag_catalog_key_bytes;
    size_t diag_node_event_tiles;
    size_t diag_audit_tiles;
    size_t diag_example_tiles;
    size_t diag_visited_size;
    Json memory_accounting_json;

    // Former function-local lambdas, promoted to real member methods.
    void frontier_notify_all();
    bool frontier_is_quiet();
    size_t frontier_pending_count();
    size_t frontier_deferred_size();
    size_t frontier_active_count();
    size_t frontier_dropped();
    bool frontier_wait_active_zero_until(Clock::time_point deadline);
    bool submit_task(Task task,bool critical);
    size_t type_by_id(const string& id,const string& where);
    string graph_type_id(size_t type);
    string graph_type_json(size_t type);
    vector<string> string_array(const Json& value,const string& where);
    const RecoveryRule* recovery_rule_for(size_t target);
    bool box_recovery_enabled(size_t target,size_t depth);
    bool aabb_fallback_enabled(size_t target);
    IdentityKey full_key_of(const Node& node);
    Key layout_key_of_node(const Node& node);
    size_t part_count_of(const Node& node);
    size_t part_id_of(const Node& node,size_t index);
    Key drop_key_of(const Node& node,size_t index);
    SingleStepLayoutIndex<
                Node,IdentityKey,size_t,Key>::NodeId node_id_of(const Node& node);
    bool node_matches_full_key(const Node& node,
                                       const IdentityKey& key);
    double elapsed_seconds();
    Json collect_memory_accounting();
    void maybe_compact_pending_suffix(Producer& producer);
    Tile take_pending_candidate_checked(Producer& producer);
    bool node_over_height_limit(const shared_ptr<Node>& node);
    bool node_above_hard_height_limit(const shared_ptr<Node>& node);
    void tighten_height_limit(double new_top_mm);
    tuple<double,double,double,uint64_t,uint64_t> beam_node_score(const shared_ptr<Node>& node);
    bool beam_try_admit(const shared_ptr<Node>& node);
    shared_ptr<Producer> get_producer(const shared_ptr<Node>& node,const ProducerKey& key);
    void erase_producer(const shared_ptr<Node>& node,const ProducerKey& key);
    void trim_producer_caches(Producer& producer);
    void remember_best(const shared_ptr<Node>& node);
    size_t add_type_rank(size_t type);
    bool has_strictly_harder_live_target(const shared_ptr<Node>& node,
                                                  size_t target);
    void schedule_add_type(const shared_ptr<Node>& node,size_t target,
                                   bool force_boost);
    void schedule_add(const shared_ptr<Node>& node);
    void schedule_blocker_scan(const shared_ptr<Node>& node,size_t target);
    bool schedule_move(const shared_ptr<Node>& node,size_t move_index,
                                size_t continuation_target,bool force_boost,
                                bool repair_move=false);
    void schedule_neighbor_scan(const shared_ptr<Node>& node,
                                        const Key& remaining,size_t part_type,
                                        size_t target_type,bool force_boost);
    bool record_solution(const Layout& floating,Layout settled);
    pair<shared_ptr<Node>,bool> register_node(Layout layout,const string& operation,
                               const shared_ptr<Node>& parent,size_t target_type,
                               size_t removed_type,size_t continuation_target,
                               bool already_validated,
                               const shared_ptr<Node>& contact_graph_source);
    void maybe_wall_escape();
    bool try_targeted_pair_recovery(const shared_ptr<Node>& node,size_t target);
    PlacementCursor make_cursor(size_t type);
    bool rebuild_clearance_context(const Layout& layout,
                                           const shared_ptr<const ContactGraphOverlay>& graph,
                                           ClearancePruneContext& context);
    void mark_add_target_dead(const shared_ptr<Node>& node,
                                        size_t target,
                                        AddDeadReason reason);
    bool close_add_frontier(const shared_ptr<Node>& node);
    bool node_has_live_add_target(const shared_ptr<Node>& node);
    size_t schedule_dead_target_blockers(const shared_ptr<Node>& node,
                                                size_t preferred_target);
    void maybe_mark_search_exhausted(const shared_ptr<Node>& node);
    void process_add(Task task);
    void process_move(Task task);
    void process_neighbor_scan(Task task);
    void process_blocker_scan(Task task);
    bool promote_next_beam_pass(bool pass_improved);
    size_t resume_node_retries(const shared_ptr<Node>& node);
    Task make_task_from_op(const shared_ptr<Node>& node,
                                  const RetryOp& op);
    bool execute_task(Task task);
    void node_frontier_worker(size_t);
    void worker(size_t);
    void maybe_cold_state_sweep();
    void run_worker_wave();
    void note_contact_overlay(const shared_ptr<const ContactGraphOverlay>& graph);

    void initialize();
    void run_internal_lns();
    void run_strict_layer_barrier();
    void run_default_search();
    void finalize();
};

} // namespace layout_graph_detail

LayoutGraphSearchResult layout_graph_search(
        const Model& model,GlobalVisited& visited,chrono::steady_clock::time_point deadline,
        int threads,size_t initial_placed,const Layout& initial_best,
        chrono::steady_clock::time_point started,const Layout* seed_layout=nullptr,
        const string& output_dir=string(),GraphProgress on_progress={});
