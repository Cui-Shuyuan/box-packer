#include "face/layout_graph_search_common.hpp"

namespace face_tiling {
namespace layout_graph_detail {
// Approximate live-heap estimates for memory accounting.  These deliberately
// include a conservative per-entry allocator/node overhead so the report does
// not under-count map/set/unordered containers merely because their inline
// sizeof() is small.  They are accounting estimates, not exact allocator
// measurements; mallinfo2/RSS are reported alongside them.
template <class Vec> static size_t estimated_vector_bytes(const Vec& value) {
    return value.capacity() * sizeof(typename Vec::value_type);
}
template <class Map> static size_t estimated_map_bytes(const Map& value) {
    return value.size() * (sizeof(typename Map::value_type) + 3 * sizeof(void*));
}
template <class Set> static size_t estimated_set_bytes(const Set& value) {
    return value.size() * (sizeof(typename Set::value_type) + 3 * sizeof(void*));
}
template <class Map> static size_t estimated_unordered_map_bytes(const Map& value) {
    return value.bucket_count() * sizeof(void*) +
           value.size() * (sizeof(typename Map::value_type) + 2 * sizeof(void*));
}
template <class Set> static size_t estimated_unordered_set_bytes(const Set& value) {
    return value.bucket_count() * sizeof(void*) +
           value.size() * (sizeof(typename Set::value_type) + 2 * sizeof(void*));
}
static size_t estimated_poly_bytes(const Poly& poly) {
    size_t bytes = sizeof(Poly) + 32;
    bytes += poly.outer.capacity() * sizeof(Vec2);
    bytes += poly.holes.capacity() * sizeof(vector<Vec2>);
    for (const auto& hole : poly.holes)
        bytes += hole.capacity() * sizeof(Vec2);
    return bytes;
}
static size_t estimated_dependencies_bytes(const CandidateDependencies& deps) {
    size_t bytes = sizeof(CandidateDependencies) + 32;
    bytes += deps.contact_owners.capacity() * sizeof(uint16_t);
    bytes += deps.support_owners.capacity() * sizeof(uint16_t);
    bytes += deps.pending_edges.capacity() * sizeof(ContactEdgeProvenance);
    bytes += deps.contact_edge_ids.capacity() * sizeof(uint32_t);
    bytes += deps.dep_versions.capacity() * sizeof(CandidateDependencies::Version);
    return bytes;
}
static size_t estimated_contact_graph_bytes(const ContactGraphOverlay& graph) {
    size_t bytes = sizeof(ContactGraphOverlay);
    bytes += graph.added_edges.capacity() * sizeof(uint32_t);
    bytes += graph.removed_edges.capacity() * sizeof(uint32_t);
    return bytes;
}
static size_t estimated_polynomial_profile_bytes(const polynomial_fit::Profile& profile) {
    size_t bytes = sizeof(polynomial_fit::Profile);
    bytes += profile.bands.capacity() * sizeof(polynomial_fit::Band);
    for (const auto& band : profile.bands)
        bytes += band.intervals.capacity() * sizeof(pair<polynomial_fit::Curve, polynomial_fit::Curve>);
    return bytes;
}

static Tile compact_pending_candidate_materialize(const CompactPendingCandidate& compact,
                                                  const Model& model) {
    if (!compact.key || compact.key->values.size() < 3)
        throw runtime_error("compact pending candidate has no valid exact key");
    const size_t type = static_cast<size_t>(compact.type);
    const size_t form = compact.profile_form_index;
    if (type >= model.shapes.size() || form >= model.shapes[type].size())
        throw runtime_error("compact pending candidate has invalid profile form");
    const auto& source = model.shapes[type][form];
    Poly world = Model::rotate(source.poly, compact.profile_c, compact.profile_s);
    const Vec2 origin{compact.profile_origin_x, compact.profile_origin_y};
    world = translate_poly(world, origin);
    Tile tile(type, move(world), compact.z, source.height,
              (compact.flags & 2u) ? optional<double>(compact.third_gap) : nullopt,
              compact.preferred_side_contacts, compact.side_overlap_score);
    tile.exact_key = compact.key;
    tile.dependencies = compact.dependencies;
    tile.has_profile_pose = (compact.flags & 1u) != 0;
    tile.profile_form_index = compact.profile_form_index;
    tile.profile_c = compact.profile_c;
    tile.profile_s = compact.profile_s;
    tile.profile_origin = origin;
    return tile;
}

static bool compact_pending_candidate_from_tile(const Tile& tile, const Model& model, bool validate_exact,
                                                CompactPendingCandidate& out) {
    if (!tile.exact_key || !tile.has_profile_pose || tile.type > numeric_limits<uint16_t>::max() ||
        tile.profile_form_index > numeric_limits<uint16_t>::max())
        return false;
    if (tile.type >= model.shapes.size() || tile.profile_form_index >= model.shapes[tile.type].size())
        return false;
    const auto& source = model.shapes[tile.type][tile.profile_form_index];
    if (tile.height != source.height)
        return false;
    out.type = static_cast<uint16_t>(tile.type);
    out.profile_form_index = static_cast<uint16_t>(tile.profile_form_index);
    out.preferred_side_contacts = static_cast<int16_t>(tile.preferred_side_contacts);
    out.flags = (tile.has_profile_pose ? 1u : 0u) | (tile.third_gap ? 2u : 0u);
    out.key = tile.exact_key;
    out.dependencies = tile.dependencies;
    out.z = tile.z;
    out.profile_c = tile.profile_c;
    out.profile_s = tile.profile_s;
    out.profile_origin_x = tile.profile_origin.x;
    out.profile_origin_y = tile.profile_origin.y;
    out.third_gap = tile.third_gap.value_or(numeric_limits<double>::quiet_NaN());
    out.side_overlap_score = tile.side_overlap_score;
    if (validate_exact) {
        const Tile rebuilt = compact_pending_candidate_materialize(out, model);
        if (rebuilt.type != tile.type || rebuilt.z != tile.z || rebuilt.height != tile.height ||
            rebuilt.third_gap.has_value() != tile.third_gap.has_value() ||
            (tile.third_gap && *rebuilt.third_gap != *tile.third_gap) ||
            rebuilt.preferred_side_contacts != tile.preferred_side_contacts ||
            rebuilt.side_overlap_score != tile.side_overlap_score ||
            rebuilt.profile_form_index != tile.profile_form_index || rebuilt.profile_c != tile.profile_c ||
            rebuilt.profile_s != tile.profile_s || rebuilt.profile_origin.x != tile.profile_origin.x ||
            rebuilt.profile_origin.y != tile.profile_origin.y || rebuilt.exact_key != tile.exact_key ||
            rebuilt.dependencies != tile.dependencies ||
            !tile_poly_exactly_equal(rebuilt.poly(), tile.poly()))
            return false;
    }
    return true;
}

static Tile take_pending_candidate(Producer& producer, const Model& model) {
    if (producer.pending_candidates_compact_active) {
        const auto& compact = producer.pending_candidates_compact[producer.pending_next++];
        return compact_pending_candidate_materialize(compact, model);
    }
    return move(producer.pending_candidates[producer.pending_next++]);
}

static void compact_pending_candidate_suffix(Producer& producer, const Model& model, bool enabled,
                                             bool validate_exact) {
    if (!enabled || producer.pending_candidates_compact_active)
        return;
    if (producer.pending_next >= producer.pending_candidates.size())
        return;
    vector<CompactPendingCandidate> compact;
    compact.reserve(producer.pending_candidates.size() - producer.pending_next);
    for (size_t i = producer.pending_next; i < producer.pending_candidates.size(); ++i) {
        CompactPendingCandidate entry;
        if (!compact_pending_candidate_from_tile(producer.pending_candidates[i], model, validate_exact,
                                                 entry))
            return;
        compact.push_back(move(entry));
    }
    producer.pending_candidates_compact = move(compact);
    producer.pending_candidates.clear();
    producer.pending_candidates.shrink_to_fit();
    producer.pending_candidates_compact_active = true;
    producer.pending_next = 0;
}

static Key key_drop_one(const Key& full, size_t drop_index) {
    vector<SharedTileKey> keys;
    keys.reserve(full.tiles.size() > 0 ? full.tiles.size() - 1 : 0);
    for (size_t i = 0; i < full.tiles.size(); ++i)
        if (i != drop_index)
            keys.push_back(full.tiles[i]);
    sort(keys.begin(), keys.end(), tile_key_less);
    Key key;
    key.tiles = move(keys);
    key.prepare_hash();
    return key;
}

static optional<size_t> next_type(const Model& model, const Layout& layout) {
    const auto remaining = remaining_counts(model, layout);
    if (!model.lazy_type_order.empty()) {
        for (size_t type : model.lazy_type_order)
            if (type < remaining.size() && remaining[type] > 0)
                return type;
    }
    for (size_t type = 0; type < remaining.size(); ++type)
        if (remaining[type] > 0)
            return type;
    return nullopt;
}

void LayoutGraphSearchState::frontier_notify_all() {

    if (use_node_frontier)
        node_frontier->notify_all();
    else
        queue->notify_all();
}

bool LayoutGraphSearchState::frontier_is_quiet() {

    return use_node_frontier ? node_frontier->is_quiet() : queue->is_quiet();
}

size_t LayoutGraphSearchState::frontier_pending_count() {

    return use_node_frontier ? node_frontier->pending_count() : queue->pending_count();
}

size_t LayoutGraphSearchState::frontier_deferred_size() {

    return use_node_frontier ? node_frontier->deferred_size() : queue->deferred_size();
}

size_t LayoutGraphSearchState::frontier_active_count() {

    return use_node_frontier ? node_frontier->active_count() : queue->active_count();
}

size_t LayoutGraphSearchState::frontier_dropped() {

    return use_node_frontier ? 0 : queue->dropped();
}

bool LayoutGraphSearchState::frontier_wait_active_zero_until(Clock::time_point deadline) {

    return use_node_frontier ? node_frontier->wait_for_active_zero_until(deadline)
                             : queue->wait_for_active_zero_until(deadline);
}

bool LayoutGraphSearchState::submit_task(Task task, bool critical) {

    if (!task.node)
        return false;
    if (use_node_frontier) {
        RetryOp op;
        op.kind = task.kind;
        op.target_type = task.target_type;
        op.move_index = task.move_index;
        op.continuation_target = task.continuation_target;
        op.force_boost = task.force_boost;
        op.repair_move = task.repair_move;
        if (task.kind == TaskKind::NeighborScan && task.producer) {
            op.neighbor_remaining = task.producer->neighbor_remaining;
            op.neighbor_part_type = task.producer->neighbor_part_type;
        }
        {
            lock_guard lock(task.node->mu);
            push_retry_op_locked(*task.node, op);
        }
        node_frontier->push(task.node);
        return true;
    }
    // Keep only same-node continuation work private to this worker.  Tasks
    // for child/other nodes go back to the shared priority queue so the
    // global frontier remains load-balanced and depth-prioritized.
    if (worker_local_task_buffer && worker_local_node && task.node.get() == worker_local_node) {
        worker_local_task_buffer->push_back(move(task));
        return true;
    }
    return queue->push(move(task), critical);
}

size_t LayoutGraphSearchState::type_by_id(const string& id, const string& where) {

    const auto found = find_if(model.input.parts.begin(), model.input.parts.end(),
                               [&](const PartType& part) { return part.id == id; });
    if (found == model.input.parts.end())
        throw runtime_error("INVALID: " + where + " references unknown type_id '" + id + "'");
    return static_cast<size_t>(found - model.input.parts.begin());
}

string LayoutGraphSearchState::graph_type_id(size_t type) {

    if (type < model.input.parts.size())
        return model.input.parts[type].id;
    return string{};
}

string LayoutGraphSearchState::graph_type_json(size_t type) {

    if (type < model.input.parts.size())
        return "\"" + graph_log_json_string(model.input.parts[type].id) + "\"";
    return "null";
}

vector<string> LayoutGraphSearchState::string_array(const Json& value, const string& where) {

    vector<string> out;
    if (value.is_null())
        return out;
    if (!value.is_arr())
        throw runtime_error("INVALID: " + where + " must be an array");
    for (const auto& row : value.a()) {
        if (!row.is_str())
            throw runtime_error("INVALID: " + where + " entries must be strings");
        out.push_back(row.s());
    }
    return out;
}

const LayoutGraphSearchState::RecoveryRule* LayoutGraphSearchState::recovery_rule_for(size_t target) {

    for (const auto& rule : recovery_rules)
        if (rule.type == target)
            return &rule;
    return nullptr;
}

bool LayoutGraphSearchState::box_recovery_enabled(size_t target, size_t depth) {

    const RecoveryRule* rule = recovery_rule_for(target);
    return rule && depth >= rule->min_parts;
}

bool LayoutGraphSearchState::aabb_fallback_enabled(size_t target) {

    const RecoveryRule* rule = recovery_rule_for(target);
    return rule && rule->aabb_fallback;
}

IdentityKey LayoutGraphSearchState::full_key_of(const Node& node) {

    return IdentityKey{node.key, node.contact_graph_hash, static_cast<uint8_t>(node.contact_graph_state)};
}

Key LayoutGraphSearchState::layout_key_of_node(const Node& node) {
    return node.key;
}

size_t LayoutGraphSearchState::part_count_of(const Node& node) {
    return node.part_count();
}

size_t LayoutGraphSearchState::part_id_of(const Node& node, size_t index) {

    return static_cast<size_t>(node.key.tiles[index]->values[0]);
}

Key LayoutGraphSearchState::drop_key_of(const Node& node, size_t index) {

    return key_drop_one(node.key, index);
}

SingleStepLayoutIndex<Node, IdentityKey, size_t, Key>::NodeId
LayoutGraphSearchState::node_id_of(const Node& node) {

    if (node.id > numeric_limits<uint32_t>::max())
        throw runtime_error("graph node id exceeds uint32 NodeId");
    return static_cast<uint32_t>(node.id);
}

bool LayoutGraphSearchState::node_matches_full_key(const Node& node, const IdentityKey& key) {

    return node.key == key.layout && node.contact_graph_hash == key.contact_graph_hash &&
           static_cast<uint8_t>(node.contact_graph_state) == key.contact_graph_state;
}

double LayoutGraphSearchState::elapsed_seconds() {

    return chrono::duration<double>(Clock::now() - started).count();
}

Json LayoutGraphSearchState::collect_memory_accounting() {

    size_t node_count = 0;
    size_t node_object_bytes = 0;
    size_t compact_layout_bytes = 0;
    size_t cold_layout_bytes = 0;
    size_t node_key_vector_bytes = 0;
    size_t node_retry_bytes = 0;
    size_t node_readd_bytes = 0;
    size_t node_operation_bytes = 0;
    size_t node_operation_entries = 0;
    size_t node_emitted_poses = 0;
    size_t node_emitted_bytes = 0;
    size_t node_producer_map_bytes = 0;
    size_t producer_count = 0;
    size_t producer_object_bytes = 0;
    size_t producer_pending_full_bytes = 0;
    size_t producer_pending_compact_bytes = 0;
    size_t producer_cursor_bytes = 0;
    size_t producer_workspace_bytes = 0;
    size_t producer_contact_group_workspace_bytes = 0;
    size_t producer_blocker_bytes = 0;
    size_t pending_full_candidates = 0;
    size_t pending_compact_candidates = 0;
    size_t layout_tiles = 0;
    size_t cold_layout_tiles = 0;
    size_t queue_pending = frontier_pending_count();
    size_t queue_deferred = frontier_deferred_size();
    unordered_set<const Poly*> unique_geometries;
    unordered_set<const CandidateDependencies*> unique_dependencies;
    unordered_set<const ContactGraphOverlay*> unique_contact_graphs;
    unordered_set<const vector<ColdTile>*> unique_cold_vectors;
    vector<shared_ptr<Node>> nodes;
    {
        lock_guard lock(index_mu);
        nodes.reserve(index->size());
        index->for_each_node([&](const shared_ptr<Node>& node) {
            if (node)
                nodes.push_back(node);
        });
    }
    for (const auto& node : nodes) {
        if (!node)
            continue;
        lock_guard lock(node->mu);
        ++node_count;
        node_object_bytes += sizeof(Node);
        layout_tiles +=
            node->compact_payload_released ? node->key.tiles.size() : node->compact_layout.tiles.size();
        compact_layout_bytes += node->compact_layout.tiles.capacity() * sizeof(CompactTile);
        node_key_vector_bytes += node->key.tiles.capacity() * sizeof(SharedTileKey);
        node_retry_bytes += node->retry_ops.capacity() * sizeof(RetryOp);
        node_readd_bytes += node->readd_queue.capacity() * sizeof(size_t);
        node_operation_bytes +=
            estimated_map_bytes(node->add_state) + estimated_map_bytes(node->add_boost_requested) +
            estimated_map_bytes(node->add_children_by_type) + estimated_map_bytes(node->move_state) +
            estimated_map_bytes(node->neighbor_state) + estimated_set_bytes(node->neighbor_target_pending) +
            estimated_set_bytes(node->neighbor_target_counted) +
            estimated_set_bytes(node->blocker_queued_by_type) +
            estimated_set_bytes(node->blocker_complete_by_type) +
            estimated_set_bytes(node->blocker_unfinished_by_type) +
            estimated_set_bytes(node->beam_pending_add_targets) + estimated_set_bytes(node->recovery_targets);
        node_operation_entries +=
            node->add_state.size() + node->add_boost_requested.size() + node->add_children_by_type.size() +
            node->move_state.size() + node->neighbor_state.size() + node->neighbor_target_pending.size() +
            node->neighbor_target_counted.size() + node->blocker_queued_by_type.size() +
            node->blocker_complete_by_type.size() + node->blocker_unfinished_by_type.size() +
            node->beam_pending_add_targets.size() + node->recovery_targets.size();
        node_emitted_poses += node->emitted_add_poses.size();
        node_emitted_bytes += estimated_unordered_set_bytes(node->emitted_add_poses);
        node_producer_map_bytes += estimated_map_bytes(node->producers);
        if (node->cold_tiles && unique_cold_vectors.insert(node->cold_tiles.get()).second) {
            cold_layout_bytes += node->cold_tiles->capacity() * sizeof(ColdTile);
            cold_layout_tiles += node->cold_tiles->size();
            for (const auto& cold : *node->cold_tiles) {
                if (cold.dependencies)
                    unique_dependencies.insert(cold.dependencies.get());
            }
        }
        for (const auto& compact : node->compact_layout.tiles) {
            if (compact.geometry)
                unique_geometries.insert(compact.geometry.get());
            if (compact.dependencies)
                unique_dependencies.insert(compact.dependencies.get());
        }
        for (auto graph = node->contact_graph; graph; graph = graph->base) {
            if (!unique_contact_graphs.insert(graph.get()).second)
                break;
        }
        // Producer cursors, pending candidate vectors and workspaces are
        // mutated by worker threads while a task holds only its local
        // shared_ptr; node->mu does not protect those fields.  Memory
        // accounting must therefore treat producers as opaque allocation
        // owners.  Reading their inner vectors here raced with candidate
        // generation and could dereference a vector being reallocated.
        producer_count += node->producers.size();
        producer_object_bytes += node->producers.size() * sizeof(Producer);
    }
    size_t geometry_bytes = 0;
    for (const Poly* geometry : unique_geometries)
        if (geometry)
            geometry_bytes += estimated_poly_bytes(*geometry);
    size_t dependency_bytes = 0;
    for (const CandidateDependencies* deps : unique_dependencies)
        if (deps)
            dependency_bytes += estimated_dependencies_bytes(*deps);
    size_t contact_graph_bytes = 0;
    for (const ContactGraphOverlay* graph : unique_contact_graphs)
        if (graph)
            contact_graph_bytes += estimated_contact_graph_bytes(*graph);
    size_t index_bytes = 0;
    {
        lock_guard lock(index_mu);
        index_bytes = index->estimated_bytes();
    }
    size_t catalog_cache_bytes = 0;
    size_t catalog_cache_entries = 0;
    {
        lock_guard lock(model.floating_catalog_cache_mutex);
        for (const auto& [key, catalog] : model.floating_catalog_cache) {
            ++catalog_cache_entries;
            catalog_cache_bytes +=
                key.capacity() * sizeof(uint64_t) + sizeof(shared_ptr<const contact_events::Catalog>);
            if (catalog)
                catalog_cache_bytes += catalog->estimated_bytes();
        }
        catalog_cache_bytes += estimated_map_bytes(model.floating_catalog_cache);
    }
    size_t lookahead_cache_bytes = 0;
    size_t lookahead_cache_entries = 0;
    {
        lock_guard lock(model.box_lookahead_cover_cache_mutex);
        lookahead_cache_entries = model.box_lookahead_cover_cache.size();
        for (const auto& [owner, entry] : model.box_lookahead_cover_cache) {
            if (owner)
                unique_geometries.insert(owner);
            lookahead_cache_bytes += sizeof(entry) + entry.rectangles.capacity() * sizeof(array<double, 4>);
        }
        lookahead_cache_bytes += estimated_unordered_map_bytes(model.box_lookahead_cover_cache);
    }
    size_t contour_cache_bytes = 0;
    size_t contour_anchor_entries = 0, contour_contact_entries = 0;
    {
        lock_guard lock(model.contour_anchor_cache_mutex);
        contour_anchor_entries = model.contour_anchor_cache.size();
        for (const auto& [form, faces] : model.contour_anchor_cache) {
            (void)form;
            contour_cache_bytes += faces.capacity() * sizeof(SideFace);
        }
        contour_cache_bytes += estimated_unordered_map_bytes(model.contour_anchor_cache);
    }
    {
        lock_guard lock(model.contour_contact_cache_mutex);
        contour_contact_entries = model.contour_contact_cache.size();
        for (const auto& [form, set] : model.contour_contact_cache) {
            (void)form;
            if (!set)
                continue;
            contour_cache_bytes += sizeof(FeatureContactSet);
            contour_cache_bytes += set->primitives.capacity() * sizeof(ContactPrimitive);
        }
        contour_cache_bytes += estimated_unordered_map_bytes(model.contour_contact_cache);
    }
    size_t polynomial_cache_bytes = 0;
    size_t polynomial_pose_entries = 0, polynomial_world_entries = 0;
    {
        lock_guard lock(model.polynomial_cache_lock);
        polynomial_pose_entries = model.polynomial_pose_profiles.size();
        for (const auto& [key, profile] : model.polynomial_pose_profiles) {
            (void)key;
            if (profile)
                polynomial_cache_bytes += estimated_polynomial_profile_bytes(*profile);
        }
        polynomial_world_entries = model.polynomial_world_profiles.size();
        for (const auto& [owner, entry] : model.polynomial_world_profiles) {
            if (entry.owner)
                unique_geometries.insert(entry.owner.get());
            if (entry.profile)
                polynomial_cache_bytes += estimated_polynomial_profile_bytes(*entry.profile);
        }
        polynomial_cache_bytes += estimated_map_bytes(model.polynomial_pose_profiles) +
                                  estimated_map_bytes(model.polynomial_world_profiles);
    }
    // Recompute geometry after cache caches may have added unique owners.
    geometry_bytes = 0;
    for (const Poly* geometry : unique_geometries)
        if (geometry)
            geometry_bytes += estimated_poly_bytes(*geometry);
    size_t malloc_arena = 0, malloc_hblkhd = 0, malloc_uordblks = 0;
    size_t malloc_fordblks = 0, malloc_keepcost = 0;
#if defined(__linux__)
    {
        const struct mallinfo2 info = mallinfo2();
        malloc_arena = info.arena;
        malloc_hblkhd = info.hblkhd;
        malloc_uordblks = info.uordblks;
        malloc_fordblks = info.fordblks;
        malloc_keepcost = info.keepcost;
    }
#endif
    const size_t rss_kb = process_resident_kb();
    const size_t total_estimated =
        node_object_bytes + compact_layout_bytes + cold_layout_bytes + node_key_vector_bytes +
        node_retry_bytes + node_readd_bytes + node_operation_bytes + node_emitted_bytes +
        node_producer_map_bytes + producer_object_bytes + producer_pending_full_bytes +
        producer_pending_compact_bytes + producer_cursor_bytes + producer_workspace_bytes +
        producer_contact_group_workspace_bytes + producer_blocker_bytes + geometry_bytes + dependency_bytes +
        contact_graph_bytes + index_bytes + catalog_cache_bytes + lookahead_cache_bytes +
        contour_cache_bytes + polynomial_cache_bytes + g_live_tile_key_bytes.load(memory_order_relaxed);
    return Json(Json::Object{
        {"rss_kb", static_cast<int64_t>(rss_kb)},
        {"malloc_arena_bytes", static_cast<int64_t>(malloc_arena)},
        {"malloc_hblkhd_bytes", static_cast<int64_t>(malloc_hblkhd)},
        {"malloc_used_bytes", static_cast<int64_t>(malloc_uordblks + malloc_hblkhd)},
        {"malloc_free_bytes", static_cast<int64_t>(malloc_fordblks)},
        {"malloc_keepcost_bytes", static_cast<int64_t>(malloc_keepcost)},
        {"total_estimated_bytes", static_cast<int64_t>(total_estimated)},
        {"counts",
         Json(Json::Object{{"nodes", static_cast<int64_t>(node_count)},
                           {"layout_tiles", static_cast<int64_t>(layout_tiles)},
                           {"cold_layout_tiles", static_cast<int64_t>(cold_layout_tiles)},
                           {"producers", static_cast<int64_t>(producer_count)},
                           {"pending_full_candidates", static_cast<int64_t>(pending_full_candidates)},
                           {"pending_compact_candidates", static_cast<int64_t>(pending_compact_candidates)},
                           {"node_operation_entries", static_cast<int64_t>(node_operation_entries)},
                           {"node_emitted_poses", static_cast<int64_t>(node_emitted_poses)},
                           {"geometry_objects", static_cast<int64_t>(unique_geometries.size())},
                           {"dependency_objects", static_cast<int64_t>(unique_dependencies.size())},
                           {"contact_graph_overlays", static_cast<int64_t>(unique_contact_graphs.size())},
                           {"catalog_cache_entries", static_cast<int64_t>(catalog_cache_entries)},
                           {"lookahead_cache_entries", static_cast<int64_t>(lookahead_cache_entries)},
                           {"contour_anchor_entries", static_cast<int64_t>(contour_anchor_entries)},
                           {"contour_contact_entries", static_cast<int64_t>(contour_contact_entries)},
                           {"polynomial_pose_entries", static_cast<int64_t>(polynomial_pose_entries)},
                           {"polynomial_world_entries", static_cast<int64_t>(polynomial_world_entries)},
                           {"queue_pending", static_cast<int64_t>(queue_pending)},
                           {"queue_deferred", static_cast<int64_t>(queue_deferred)},
                           {"live_tile_key_count",
                            static_cast<int64_t>(g_live_tile_key_count.load(memory_order_relaxed))}})},
        {"types",
         Json(Json::Object{
             {"Node", static_cast<int64_t>(sizeof(Node))},
             {"Producer", static_cast<int64_t>(sizeof(Producer))},
             {"Tile", static_cast<int64_t>(sizeof(Tile))},
             {"CompactTile", static_cast<int64_t>(sizeof(CompactTile))},
             {"ColdTile", static_cast<int64_t>(sizeof(ColdTile))},
             {"CompactPendingCandidate", static_cast<int64_t>(sizeof(CompactPendingCandidate))},
             {"RetryOp", static_cast<int64_t>(sizeof(RetryOp))},
             {"PlacementCursor", static_cast<int64_t>(sizeof(PlacementCursor))},
             {"PlacementWorkspace", static_cast<int64_t>(sizeof(PlacementWorkspace))},
             {"contact_groups_Workspace", static_cast<int64_t>(sizeof(contact_groups::Workspace))}})},
        {"estimated_bytes",
         Json(Json::Object{
             {"node_objects", static_cast<int64_t>(node_object_bytes)},
             {"node_compact_layouts", static_cast<int64_t>(compact_layout_bytes)},
             {"node_cold_layouts", static_cast<int64_t>(cold_layout_bytes)},
             {"node_key_vectors", static_cast<int64_t>(node_key_vector_bytes)},
             {"node_retry_ops", static_cast<int64_t>(node_retry_bytes)},
             {"node_readd_queues", static_cast<int64_t>(node_readd_bytes)},
             {"node_operation_maps_sets", static_cast<int64_t>(node_operation_bytes)},
             {"node_emitted_add_poses", static_cast<int64_t>(node_emitted_bytes)},
             {"node_producer_maps", static_cast<int64_t>(node_producer_map_bytes)},
             {"producer_objects", static_cast<int64_t>(producer_object_bytes)},
             {"producer_pending_full", static_cast<int64_t>(producer_pending_full_bytes)},
             {"producer_pending_compact", static_cast<int64_t>(producer_pending_compact_bytes)},
             {"producer_cursor_sets_maps", static_cast<int64_t>(producer_cursor_bytes)},
             {"producer_workspaces", static_cast<int64_t>(producer_workspace_bytes)},
             {"producer_contact_group_workspaces",
              static_cast<int64_t>(producer_contact_group_workspace_bytes)},
             {"producer_blockers", static_cast<int64_t>(producer_blocker_bytes)},
             {"geometries", static_cast<int64_t>(geometry_bytes)},
             {"dependencies", static_cast<int64_t>(dependency_bytes)},
             {"contact_graphs", static_cast<int64_t>(contact_graph_bytes)},
             {"index", static_cast<int64_t>(index_bytes)},
             {"catalog_cache", static_cast<int64_t>(catalog_cache_bytes)},
             {"lookahead_cache", static_cast<int64_t>(lookahead_cache_bytes)},
             {"contour_caches", static_cast<int64_t>(contour_cache_bytes)},
             {"polynomial_caches", static_cast<int64_t>(polynomial_cache_bytes)},
             {"live_tile_keys", static_cast<int64_t>(g_live_tile_key_bytes.load(memory_order_relaxed))}})}});
}

void LayoutGraphSearchState::maybe_compact_pending_suffix(Producer& producer) {

    if (!compact_pending_candidates_enabled)
        return;
    const bool was_compact = producer.pending_candidates_compact_active;
    compact_pending_candidate_suffix(producer, model, compact_pending_candidates_enabled,
                                     compact_pending_candidate_validate);
    if (!was_compact && producer.pending_candidates_compact_active) {
        compact_candidate_batches_compacted.fetch_add(1, memory_order_relaxed);
        compact_candidate_items_compacted.fetch_add(producer.pending_candidates_compact.size(),
                                                    memory_order_relaxed);
    } else if (!producer.pending_candidates_compact_active &&
               producer.pending_next < producer.pending_candidates.size()) {
        compact_candidate_conversion_fallbacks.fetch_add(1, memory_order_relaxed);
    }
}

Tile LayoutGraphSearchState::take_pending_candidate_checked(Producer& producer) {

    if (producer.pending_candidates_compact_active)
        compact_candidate_items_materialized.fetch_add(1, memory_order_relaxed);
    return take_pending_candidate(producer, model);
}

bool LayoutGraphSearchState::node_over_height_limit(const shared_ptr<Node>& node) {

    if (!height_repair_enabled || !node)
        return false;
    return mm2um(node->top_mm) > height_limit_um.load(memory_order_relaxed) + 1;
}

bool LayoutGraphSearchState::node_above_hard_height_limit(const shared_ptr<Node>& node) {

    if (!hard_height_prune || !node)
        return false;
    return mm2um(node->top_mm) >= height_limit_um.load(memory_order_relaxed);
}

void LayoutGraphSearchState::tighten_height_limit(double new_top_mm) {

    if (!height_repair_enabled && !hard_height_prune)
        return;
    const int64_t desired = mm2um(new_top_mm);
    int64_t current = height_limit_um.load(memory_order_relaxed);
    while (desired < current) {
        if (height_limit_um.compare_exchange_weak(current, desired, memory_order_relaxed,
                                                  memory_order_relaxed)) {
            height_limit_updates.fetch_add(1, memory_order_relaxed);
            break;
        }
    }
}

tuple<double, double, double, uint64_t, uint64_t>
LayoutGraphSearchState::beam_node_score(const shared_ptr<Node>& node) {

    const double box_volume = max(1e-12, model.width * model.depth * model.input.boxH);
    const double free_volume = max(0.0, box_volume - node->used_volume_mm3);
    const double void_volume = max(0.0, free_volume - node->remaining_volume_mm3);
    const double pressure = node->remaining_volume_mm3 / max(1e-12, free_volume);
    return tuple<double, double, double, uint64_t, uint64_t>{node->top_mm, void_volume, -pressure,
                                                             static_cast<uint64_t>(node->id), node->key.hash};
}

bool LayoutGraphSearchState::beam_try_admit(const shared_ptr<Node>& node) {

    if (!beam_enabled || !node)
        return true;
    const size_t depth = node->part_count();
    lock_guard lock(beam_mu);
    if (strict_layer_barrier) {
        if (!strict_beam_add_phase.load(memory_order_relaxed))
            return true; // post-beam local repair phase: no beam gate
        // Strict add-only layer barrier: every discovered node is recorded
        // in its exact layer, but only nodes selected for the active layer
        // may schedule add work.  Selection is done offline by the driver
        // after the previous layer is quiescent.
        auto& keys = strict_known_keys[depth];
        if (keys.insert(node.get()).second)
            strict_known[depth].push_back(node);
        return strict_active.contains(node.get());
    }
    auto& layer = beam_layers[depth];
    if (layer.admitted.contains(node.get()))
        return true;
    const size_t current_k = beam_k.load(memory_order_relaxed);
    if (layer.admitted_this_pass < current_k) {
        layer.admitted.insert(node.get());
        ++layer.admitted_this_pass;
        return true;
    }
    if (layer.deferred_keys.insert(node.get()).second) {
        layer.deferred.push_back(node);
        beam_deferred_nodes.fetch_add(1, memory_order_relaxed);
    }
    return false;
}

shared_ptr<Producer> LayoutGraphSearchState::get_producer(const shared_ptr<Node>& node,
                                                          const ProducerKey& key) {

    lock_guard lock(node->mu);
    auto& producer = node->producers[key];
    if (!producer)
        producer = make_shared<Producer>();
    return producer;
}

void LayoutGraphSearchState::erase_producer(const shared_ptr<Node>& node, const ProducerKey& key) {

    lock_guard lock(node->mu);
    node->producers.erase(key);
}

void LayoutGraphSearchState::trim_producer_caches(Producer& producer) {

    producer.cursor.workspace.reset();
    producer.cursor.contact_group_workspace.reset();
    producer.cursor.floating_height_cache.clear();
}

void LayoutGraphSearchState::remember_best(const shared_ptr<Node>& node) {

    lock_guard lock(state_mu);
    result.unique_layouts++;
    const auto& layout = node->layout();
    bool better = false;
    if (!best_node) {
        better = true;
    } else if (layout.size() > best_node->part_count()) {
        // Part count is the primary completion signal.  Hardness only
        // breaks ties between equally deep partials.
        better = true;
    } else if (layout.size() == best_node->part_count()) {
        const double hardness_delta = node->placed_hardness_mm3 - best_node->placed_hardness_mm3;
        if (hardness_delta > 1e-6)
            better = true;
        else if (fabs(hardness_delta) <= 1e-6 && layout_height(layout) < layout_height(best_node->layout()))
            better = true;
    }
    if (better) {
        result.best_layout = layout;
        best_node = node;
    }
    if (layout.size() < model.quantity) {
        const double layout_top = layout_height(layout);
        const bool more_parts = layout.size() > best_partial_parts;
        const bool same_parts = layout.size() == best_partial_parts;
        const bool harder = same_parts && node->placed_hardness_mm3 > best_partial_hardness_mm3 + 1e-6;
        const bool lower = same_parts && abs(node->placed_hardness_mm3 - best_partial_hardness_mm3) <= 1e-6 &&
                           layout_top < best_partial_top_mm - graph_epsilon;
        if (more_parts || harder || lower) {
            best_partial_parts = layout.size();
            best_partial_hardness_mm3 = node->placed_hardness_mm3;
            best_partial_top_mm = layout_top;
        }
        const bool deepest_node = !deepest_partial_node ||
                                  layout.size() > deepest_partial_node->part_count() ||
                                  (layout.size() == deepest_partial_node->part_count() &&
                                   node->top_mm < deepest_partial_node->top_mm - graph_epsilon);
        if (deepest_node)
            deepest_partial_node = node;
    }
    if (layout.size() > result.max_placed_layout.size())
        result.max_placed_layout = layout;
    result.max_placed = max(result.max_placed, layout.size());
    if (report_progress)
        report_progress(result);
    const double now = elapsed_seconds();
    if (result.first_advance_sec < 0 && layout.size() > initial_placed)
        result.first_advance_sec = now;
    if (!result.first_part_count_sec.contains(layout.size())) {
        result.first_part_count_sec.emplace(layout.size(), now);
        cout << "layout_graph_progress placed=" << layout.size() << " seconds=" << now << endl;
    }
}

size_t LayoutGraphSearchState::add_type_rank(size_t type) {

    if (type < model.part_priority.size() && !model.lazy_type_order.empty())
        return model.part_priority[type];
    return type;
}

bool LayoutGraphSearchState::has_strictly_harder_live_target(const shared_ptr<Node>& node, size_t target) {

    if (!node || target >= model.input.parts.size())
        return false;
    const auto remaining = remaining_counts(model, node->layout());
    const size_t target_rank = add_type_rank(target);
    lock_guard lock(node->mu);
    for (size_t type = 0; type < remaining.size(); ++type) {
        if (type == target || remaining[type] <= 0)
            continue;
        if (type >= graph_hard_protected_type_mask.size() || !graph_hard_protected_type_mask[type])
            continue;
        auto found = node->add_state.find(type);
        // A dead protected target still blocks easier inserts.  Only a
        // successfully completed target (state 2 without death reason)
        // releases the protected hard-first barrier.
        if (found != node->add_state.end() && found->second == 2 && !node->add_dead_reason.contains(type))
            continue;
        if (add_type_rank(type) < target_rank)
            return true;
    }
    return false;
}

void LayoutGraphSearchState::schedule_add_type(const shared_ptr<Node>& node, size_t target,
                                               bool force_boost) {

    const Layout node_layout = node->layout();
    if (!node || node->search_exhausted.load(memory_order_relaxed))
        return;
    {
        lock_guard lock(node->mu);
        if (node->add_frontier_closed)
            return;
    }
    if (hard_height_prune && node &&
        (node->obsolete.load(memory_order_relaxed) || node_above_hard_height_limit(node))) {
        node->obsolete.store(true, memory_order_relaxed);
        return;
    }
    if (node_over_height_limit(node)) {
        if (strict_layer_barrier && strict_beam_add_phase.load(memory_order_relaxed)) {
            strict_height_pruned_nodes.fetch_add(1, memory_order_relaxed);
            return;
        }
        request_height_repair(node);
        return;
    }
    if (beam_enabled && !beam_try_admit(node)) {
        lock_guard lock(node->mu);
        node->beam_pending_add_targets.insert(target);
        return;
    }
    if (internal_lns_enabled && has_strictly_harder_live_target(node, target)) {
        add_type_order_holds.fetch_add(1, memory_order_relaxed);
        return;
    }
    {
        lock_guard lock(node->mu);
        if (node->add_dead_reason.contains(target))
            return;
        auto found = node->add_state.find(target);
        if (found != node->add_state.end()) {
            if (found->second == 1) {
                // The producer cursor already exists.  Reuse it and raise
                // its priority on the next continuation instead of
                // duplicating the target task.
                node->add_boost_requested[target] = true;
                return;
            }
            if (found->second == 2)
                return;
        }
        node->add_state[target] = 1;
        if (force_boost)
            node->add_boost_requested[target] = true;
    }
    {
        lock_guard lock(result_mu);
        if (target < result.type_attempts.size())
            ++result.type_attempts[target];
    }
    const ProducerKey producer_key{TaskKind::AddNext, static_cast<uint64_t>(target), 0, 0};
    Task task;
    task.node = node;
    task.producer = get_producer(node, producer_key);
    task.kind = TaskKind::AddNext;
    task.target_type = target;
    task.force_boost = force_boost;
    if (event_log.enabled) {
        ostringstream j;
        j << "{\"t\":" << fixed << setprecision(6) << elapsed_seconds() << ",\"event\":\"schedule_add\""
          << ",\"node_id\":" << node->id << ",\"parts\":" << node->part_count()
          << ",\"target_type_index\":" << static_cast<long long>(target)
          << ",\"force_boost\":" << (force_boost ? "true" : "false") << "}";
        event_log.log(j.str());
    }
    if (!submit_task(move(task), true)) {
        {
            lock_guard lock(node->mu);
            node->add_state[target] = 3;
            node->producers.erase(producer_key);
        }
        unfinished_generations.fetch_add(1, memory_order_relaxed);
    }
}

void LayoutGraphSearchState::schedule_add(const shared_ptr<Node>& node) {

    if (!node)
        return;
    {
        lock_guard lock(node->mu);
        if (node->add_frontier_closed || node->search_exhausted.load(memory_order_relaxed))
            return;
    }
    const Layout node_layout = node->layout();
    if (hard_height_prune && node &&
        (node->obsolete.load(memory_order_relaxed) || node_above_hard_height_limit(node))) {
        node->obsolete.store(true, memory_order_relaxed);
        return;
    }
    if (node_over_height_limit(node)) {
        request_height_repair(node);
        return;
    }
    auto target = next_type(model, node_layout);
    // Skip targets already proven add-dead on this immutable node.
    if (target) {
        bool dead = false;
        {
            lock_guard lock(node->mu);
            dead = node->add_dead_reason.contains(*target);
        }
        if (dead) {
            const auto remaining = remaining_counts(model, node_layout);
            optional<size_t> next;
            auto consider = [&](size_t type) {
                if (next || type >= remaining.size() || remaining[type] <= 0)
                    return;
                lock_guard lock(node->mu);
                if (!node->add_dead_reason.contains(type))
                    next = type;
            };
            if (!model.lazy_type_order.empty())
                for (size_t type : model.lazy_type_order)
                    consider(type);
            for (size_t type = 0; !next && type < remaining.size(); ++type)
                consider(type);
            target = next;
        }
    }
    if (!target) {
        if (event_log.enabled) {
            ostringstream j;
            j << "{\"t\":" << fixed << setprecision(6) << elapsed_seconds()
              << ",\"event\":\"schedule_add_none\""
              << ",\"node_id\":" << node->id << ",\"parts\":" << node->part_count() << "}";
            event_log.log(j.str());
        }
        return;
    }
    // Configured endgame fillers may take earlier slots when the trigger
    // type is close to the inventory frontier.  This is policy data, not a
    // hardcoded game rule.
    if (endgame_fill.trigger_type == *target && endgame_fill.within_parts <= model.quantity &&
        node->part_count() + endgame_fill.within_parts >= model.quantity) {
        const auto remaining = remaining_counts(model, node_layout);
        for (const size_t filler : endgame_fill.fill_types) {
            if (filler < remaining.size() && remaining[filler] > 0) {
                schedule_add_type(node, filler, true);
                return;
            }
        }
    }
    if (graph_type_branch_limit <= 1) {
        schedule_add_type(node, *target, node->freed_space);
        return;
    }
    // Multi-type frontier: keep the large/difficult types first, but do
    // not hard-prune the alternative insertion orders.  Candidate
    // generation is still lazy and deduplicated per (node,target).
    const auto remaining = remaining_counts(model, node_layout);
    const auto ordered = model.lazy_type_order.empty() ? vector<size_t>{} : model.lazy_type_order;
    size_t scheduled = 0;
    auto already_scheduled = [&](size_t type) {
        lock_guard lock(node->mu);
        const auto found = node->add_state.find(type);
        return found != node->add_state.end() && (found->second == 1 || found->second == 2);
    };
    auto try_schedule = [&](size_t type, bool boost) {
        if (scheduled >= graph_type_branch_limit)
            return;
        if (type >= remaining.size() || remaining[type] <= 0)
            return;
        if (already_scheduled(type))
            return;
        schedule_add_type(node, type, boost);
        ++scheduled;
    };
    // The primary (largest/difficult) type gets a boost and always has the
    // first slot; alternative insertion orders fill the remaining slots.
    try_schedule(*target, true);
    for (size_t type : ordered) {
        if (scheduled >= graph_type_branch_limit)
            break;
        if (type != *target)
            try_schedule(type, false);
    }
    for (size_t type = 0; type < remaining.size() && scheduled < graph_type_branch_limit; ++type) {
        if (type != *target)
            try_schedule(type, false);
    }
}

void LayoutGraphSearchState::schedule_blocker_scan(const shared_ptr<Node>& node, size_t target) {

    const Layout node_layout = node->layout();
    if (hard_height_prune && node &&
        (node->obsolete.load(memory_order_relaxed) || node_above_hard_height_limit(node))) {
        node->obsolete.store(true, memory_order_relaxed);
        return;
    }
    if (strict_layer_barrier && strict_beam_add_phase.load(memory_order_relaxed)) {
        strict_suppressed_local_tasks.fetch_add(1, memory_order_relaxed);
        return;
    }
    {
        lock_guard lock(node->mu);
        if (node->blocker_queued_by_type.contains(target) ||
            node->blocker_complete_by_type.contains(target) ||
            node->blocker_unfinished_by_type.contains(target))
            return;
        node->blocker_queued_by_type.insert(target);
    }
    blocker_scan_schedules.fetch_add(1, memory_order_relaxed);
    const ProducerKey producer_key{TaskKind::BlockerScan, static_cast<uint64_t>(target), 0, 0};
    Task task;
    task.node = node;
    task.producer = get_producer(node, producer_key);
    task.kind = TaskKind::BlockerScan;
    task.target_type = target;
    if (!submit_task(move(task), false)) {
        {
            lock_guard lock(node->mu);
            node->blocker_queued_by_type.erase(target);
            node->blocker_unfinished_by_type.insert(target);
            node->producers.erase(producer_key);
        }
        unfinished_rearrangements.fetch_add(1, memory_order_relaxed);
    }
}
} // namespace layout_graph_detail
} // namespace face_tiling
