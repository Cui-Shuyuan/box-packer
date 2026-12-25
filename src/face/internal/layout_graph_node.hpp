#pragma once

// layout_graph_node.hpp - included inside the face_tiling namespace context.
// Persistent graph node and retry metadata.
namespace layout_graph_detail {
struct Node;

// Keep the cache on the search/worker stack. MinGW can release emulated TLS
// storage before running C++ destructors on a terminating worker thread.
struct HydrationCache {
    inline static thread_local HydrationCache* current = nullptr;
    HydrationCache* previous = current;
    unordered_map<const Node*, shared_ptr<const Layout>> entries;
    deque<const Node*> order;
    static constexpr size_t capacity = 24;

    HydrationCache() {
        current = this;
    }
    ~HydrationCache() {
        current = previous;
    }
    HydrationCache(const HydrationCache&) = delete;
    HydrationCache& operator=(const HydrationCache&) = delete;
};

struct Node {
    CompactLayout compact_layout;
    Key key;
    // Persistent contact graph for this layout.  Exact nodes share all
    // unchanged edges through parent overlays and add only newly documented
    // contacts.  Structural move/remove nodes use LazyFallback and deliberately
    // do not publish an overlay, because owner indices may have shifted and a
    // stale edge must never be presented as exact topology.
    shared_ptr<const ContactGraphOverlay> contact_graph;
    ContactGraphState contact_graph_state = ContactGraphState::Disabled;
    uint64_t contact_graph_hash = 0;
    // Number of contact-edge references introduced/removed by this node (zero
    // for reused overlays and lazy fallback nodes).  Kept on the node so
    // shared vs added diagnostics do not misattribute an ancestor's delta.
    uint32_t contact_graph_added_edges = 0;
    uint32_t contact_graph_removed_edges = 0;
    // Current maximum local top (max(tile.z+tile.height)).  Nodes are
    // immutable, so this value is stable after construction.
    double top_mm = 0.0;
    double used_volume_mm3 = 0.0;
    double remaining_volume_mm3 = 0.0;
    // Difficulty-weighted progress used to choose the deepest useful partial.
    // Plain part count is misleading when the missing parts are the largest
    // boards/containers; this value rewards placing those first.
    double placed_hardness_mm3 = 0.0;
    // Macro-escape provenance.  Descendants inherit this epoch so a solution
    // produced by a wall-break perturbation can be distinguished from ordinary
    // local search.
    uint64_t escape_epoch = 0;
    // Internal-LNS direction provenance.  The persistent graph keeps nodes from
    // every direction; the active frontier is selected by this epoch instead of
    // rebuilding a process-local index.
    uint64_t direction_epoch = 0;
    // Per-node cap on accepted lateral height-repair children.  This prevents
    // one layout from monopolising the queue with same-top move variants.
    size_t lateral_repair_children = 0;
    // Set once the node's floating top is above the live incumbent threshold.
    // Obsolete nodes may still have queued tasks, but those tasks must not be
    // expanded or allowed to generate children.
    atomic<bool> obsolete{false};
    // Beam scheduler deferred add-target requests for this node.
    set<size_t> beam_pending_add_targets;
    mutex mu;
    // Height-repair state.  Once an incumbent tightens the lid threshold,
    // over-threshold nodes stop adding parts and schedule descending moves.
    bool height_repair_requested = false;
    size_t height_repair_children = 0;
    size_t height_repair_moves_expected = 0;
    size_t height_repair_moves_completed = 0;
    bool height_repair_exhausted = false;
    // Per-target producer state.  1=queued, 2=complete, 3=unfinished.
    map<size_t, uint8_t> add_state;
    map<size_t, bool> add_boost_requested;
    map<size_t, size_t> add_children_by_type;
    // Per-target add exhaustion.  A dead target never needs to be enumerated
    // again on this immutable node.  It does not imply the whole node is dead:
    // move/remove operations may still open a different continuation.
    map<size_t, uint8_t> add_dead_reason;
    map<uint64_t, uint8_t> move_state;
    map<uint64_t, uint8_t> neighbor_state;
    set<size_t> neighbor_target_pending;
    set<size_t> neighbor_target_counted;
    set<size_t> blocker_queued_by_type;
    set<size_t> blocker_complete_by_type;
    set<size_t> blocker_unfinished_by_type;
    // Yield telemetry for bounded blocker recovery on this immutable node.
    // These are guarded by mu like the sets above.
    size_t blocker_scan_attempts = 0;
    size_t blocker_children_created = 0;
    bool freed_space = false;
    // Parts removed along the current recovery path, in release order.  They
    // are reinserted only after the pending target has been added.
    vector<size_t> readd_queue;
    // Box targets that were scheduled specifically to restore a released
    // part.  They get the same exact AABB fallback and blocker recovery even
    // if their type is not one of the globally prioritised frontier types.
    set<size_t> recovery_targets;
    size_t id = numeric_limits<size_t>::max();
    size_t target_type = numeric_limits<size_t>::max();
    size_t removed_type = numeric_limits<size_t>::max();
    size_t continuation_target = numeric_limits<size_t>::max();
    string discovery_operation;
    shared_ptr<Node> parent;
    unordered_set<uint64_t> emitted_add_poses;
    // One producer cursor per (node, operation). The queue only carries shared
    // references to these entries; it never owns a second copy of the cursor.
    map<ProducerKey, shared_ptr<Producer>> producers;
    // Compact node-local retry intents.  Protected by mu.  This is what lets a
    // dropped task release its producer/candidate memory while keeping the node
    // semantically unexpanded and eligible for later node-frontier traversal.
    vector<RetryOp> retry_ops;
    atomic<bool> frontier_queued{false};
    atomic<bool> frontier_claimed{false};
    // Set once the node has a remaining target that was exhaustively proven
    // to have no feasible child.  Additional add-only descendants cannot
    // recover that target, so no more AddNext work is allowed on this node.
    // Blocker/move child states remain independent and may still open space.
    // Guarded by mu.
    bool add_frontier_closed = false;
    // Set only when every remaining add target is dead/no-op and no other
    // producer, retry, blocker, move or neighbor work remains for this node.
    // This is a search-state tombstone, not physical graph deletion.
    atomic<bool> search_exhausted{false};
    // Hot/cold payload state.  cold_state is protected by mu.  active_uses
    // prevents a sweep from releasing the compact payload while a worker is
    // using the node.  Operation maps/producers are never released here.
    atomic<uint32_t> active_uses{0};
    bool cold_state = false;
    bool compact_payload_released = false;
    // Semantic cold payload retained when the heavier CompactTile vector is
    // released.  Keys stay in the original layout order (node.key is
    // symmetry-canonical and must not be used to reconstruct a prior layout).
    // Profile geometry is rebuilt bit-exactly from the source form plus the
    // preserved profile pose; the exact key remains the fallback/identity.
    // All other candidate-generation fields are retained exactly and
    // dependencies keep their object identity.
    shared_ptr<const vector<ColdTile>> cold_tiles;
    // Owned by the enclosing layout_graph_search call and outlives every
    // graph node.  Used only to rebuild exact profile-generated geometry.
    const Model* cold_model = nullptr;

    size_t part_count() const {
        return compact_payload_released ? key.tiles.size() : compact_layout.size();
    }
    bool layout_empty() const {
        return compact_payload_released ? key.tiles.empty() : compact_layout.empty();
    }
    Layout layout_uncached() const {
        Layout hydrated;
        if (compact_payload_released) {
            if (!cold_tiles)
                throw runtime_error("cold node has no semantic cold payload");
            hydrated.reserve(cold_tiles->size());
            for (const auto& cold : *cold_tiles)
                hydrated.push_back(cold_tile_materialize(cold, cold_model));
        } else {
            hydrated.reserve(compact_layout.size());
            for (const auto& compact : compact_layout.tiles)
                hydrated.push_back(compact_tile_materialize(compact));
        }
        return hydrated;
    }
    const Layout& layout() const {
        auto& cache = *HydrationCache::current;
        auto found = cache.entries.find(this);
        if (found == cache.entries.end()) {
            auto hydrated = make_shared<Layout>(layout_uncached());
            while (cache.entries.size() >= cache.capacity && !cache.order.empty()) {
                const Node* victim = cache.order.front();
                cache.order.pop_front();
                cache.entries.erase(victim);
            }
            cache.entries.emplace(this, hydrated);
            cache.order.push_back(this);
            return *hydrated;
        }
        return *found->second;
    }
};

struct NodeUseGuard {
    shared_ptr<Node> node;
    explicit NodeUseGuard(shared_ptr<Node> node_) : node(move(node_)) {
        if (node)
            node->active_uses.fetch_add(1, memory_order_relaxed);
    }
    ~NodeUseGuard() {
        if (node)
            node->active_uses.fetch_sub(1, memory_order_relaxed);
    }
    NodeUseGuard(const NodeUseGuard&) = delete;
    NodeUseGuard& operator=(const NodeUseGuard&) = delete;
};

static bool same_retry_op(const RetryOp& a, const RetryOp& b) {
    return a.kind == b.kind && a.target_type == b.target_type && a.move_index == b.move_index &&
           a.continuation_target == b.continuation_target && a.neighbor_part_type == b.neighbor_part_type &&
           a.neighbor_remaining.hash == b.neighbor_remaining.hash && a.force_boost == b.force_boost &&
           a.repair_move == b.repair_move;
}
// Caller holds node.mu.
static inline void push_retry_op_locked(Node& node, const RetryOp& op) {
    for (const auto& existing : node.retry_ops)
        if (same_retry_op(existing, op))
            return;
    node.retry_ops.push_back(op);
}
} // namespace layout_graph_detail
