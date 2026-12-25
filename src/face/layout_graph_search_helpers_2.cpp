#include "face/layout_graph_search_common.hpp"

namespace face_tiling {
namespace layout_graph_detail {
static CompactLayout make_compact_layout(const Layout& layout) {
    CompactLayout compact;
    compact.tiles.reserve(layout.size());
    for (const auto& tile : layout) {
        if (!tile.exact_key)
            throw runtime_error("cannot compact a tile without exact_key");
        CompactTile entry;
        entry.type = static_cast<uint16_t>(tile.type);
        entry.profile_form_index = static_cast<uint16_t>(tile.profile_form_index);
        entry.preferred_side_contacts = static_cast<int16_t>(tile.preferred_side_contacts);
        entry.flags = (tile.has_profile_pose ? 1u : 0u) | (tile.third_gap ? 2u : 0u);
        entry.key = tile.exact_key;
        entry.geometry = tile.geometry;
        entry.dependencies = tile.dependencies;
        entry.profile_c = tile.profile_c;
        entry.profile_s = tile.profile_s;
        entry.profile_origin_x = tile.profile_origin.x;
        entry.profile_origin_y = tile.profile_origin.y;
        if (tile.third_gap)
            entry.third_gap = *tile.third_gap;
        entry.side_overlap_score = tile.side_overlap_score;
        compact.tiles.push_back(move(entry));
    }
    return compact;
}

static bool inventory_complete(const Model& model, const Layout& layout) {
    auto remaining = remaining_counts(model, layout);
    return all_of(remaining.begin(), remaining.end(), [](int count) { return count == 0; });
}

static bool layout_has_floating_part(const Layout& layout) {
    for (size_t i = 0; i < layout.size(); ++i) {
        const auto& tile = layout[i];
        if (tile.z <= graph_epsilon)
            continue;
        bool bottom_contact = false;
        for (size_t j = 0; j < layout.size(); ++j) {
            if (i == j)
                continue;
            const auto& other = layout[j];
            if (abs(other.top() - tile.z) > graph_epsilon)
                continue;
            if (sweep::overlap(tile.poly(), other.poly())) {
                bottom_contact = true;
                break;
            }
        }
        if (!bottom_contact)
            return true;
    }
    return false;
}

// Vertical drop after a complete floating layout is found.  The drop itself is
// post-processing and is not counted as a graph adjustment.
static optional<Layout> drop_and_validate(const Model& model, const Layout& floating, string& reason) {
    Layout box = floating;
    vector<size_t> order(box.size());
    iota(order.begin(), order.end(), 0);
    stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
        if (abs(box[a].z - box[b].z) > graph_epsilon)
            return box[a].z < box[b].z;
        if (box[a].type != box[b].type)
            return box[a].type < box[b].type;
        return tile_pose_version(box[a]) < tile_pose_version(box[b]);
    });
    for (size_t index : order) {
        Tile tile = box[index];
        double lowest = 0.;
        for (size_t j = 0; j < box.size(); ++j) {
            if (j == index)
                continue;
            const auto& other = box[j];
            if (!sweep::overlap(tile.poly(), other.poly()))
                continue;
            if (other.top() <= tile.z + graph_epsilon)
                lowest = max(lowest, other.top());
            else if (other.z < tile.top() - graph_epsilon && other.top() > tile.z + graph_epsilon) {
                reason = "complete floating layout contains a vertical collision";
                return nullopt;
            }
        }
        tile.z = lowest;
        box[index] = tile;
    }
    stable_sort(box.begin(), box.end(), [&](const Tile& a, const Tile& b) {
        if (abs(a.z - b.z) > graph_epsilon)
            return a.z < b.z;
        if (a.type != b.type)
            return a.type < b.type;
        return tile_pose_version(a) < tile_pose_version(b);
    });
    Layout prior;
    prior.reserve(box.size());
    for (size_t i = 0; i < box.size(); ++i) {
        if (!model.fits(box[i], prior, true, nullptr, nullptr, true)) {
            reason = "gravity-dropped layout failed bounds/collision recheck at part " + to_string(i + 1);
            return nullopt;
        }
        prior.push_back(box[i]);
    }
    return box;
}

static bool layout_graph_same_pose(const Tile& a, const Tile& b) {
    return a.type == b.type && tile_pose_version(a) == tile_pose_version(b);
}

static LayoutGraphAudit layout_graph_make_audit(const string& kind, size_t target_type, const Layout& before,
                                                const Layout& after, double elapsed_sec, bool new_layout) {
    LayoutGraphAudit audit;
    audit.kind = kind;
    audit.target_type = target_type;
    audit.before = before;
    audit.after = after;
    audit.new_layout = new_layout;
    audit.elapsed_sec = elapsed_sec;
    audit.target_added = after.size() > before.size() ? after.size() - before.size() : 0;
    map<pair<size_t, uint64_t>, deque<size_t>> buckets;
    for (size_t i = 0; i < after.size(); ++i)
        buckets[{after[i].type, tile_pose_version(after[i])}].push_back(i);
    vector<char> used(after.size(), 0);
    for (size_t i = 0; i < before.size(); ++i) {
        auto found = buckets.find({before[i].type, tile_pose_version(before[i])});
        if (found != buckets.end() && !found->second.empty()) {
            used[found->second.front()] = 1;
            found->second.pop_front();
            ++audit.preserved;
        } else if (find_if(after.begin(), after.end(), [&](const Tile& tile) {
                       return layout_graph_same_pose(before[i], tile);
                   }) != after.end()) {
            ++audit.preserved;
        } else {
            audit.changed_from.push_back(i);
        }
    }
    for (size_t i = 0; i < after.size(); ++i)
        if (!used[i])
            audit.changed_to.push_back(i);
    return audit;
}

bool LayoutGraphSearchState::schedule_move(const shared_ptr<Node>& node, size_t move_index,
                                           size_t continuation_target, bool force_boost, bool repair_move) {

    const Layout node_layout = node->layout();
    if (hard_height_prune && node &&
        (node->obsolete.load(memory_order_relaxed) || node_above_hard_height_limit(node))) {
        node->obsolete.store(true, memory_order_relaxed);
        return false;
    }
    if (strict_layer_barrier && strict_beam_add_phase.load(memory_order_relaxed)) {
        strict_suppressed_local_tasks.fetch_add(1, memory_order_relaxed);
        return false;
    }
    if (move_index >= node->part_count())
        return false;
    const size_t moved_type = node_layout[move_index].type;
    uint64_t key = 1469598103934665603ULL;
    auto mix = [&](uint64_t value) {
        key = (key ^ value) * 1099511628211ULL;
        key ^= key >> 29;
    };
    mix(static_cast<uint64_t>(move_index));
    mix(static_cast<uint64_t>(moved_type));
    mix(continuation_target == numeric_limits<size_t>::max() ? 0 : continuation_target + 1);
    {
        lock_guard lock(node->mu);
        auto found = node->move_state.find(key);
        if (found != node->move_state.end() && found->second != 0)
            return false;
        node->move_state[key] = 1;
    }
    move_tasks_scheduled.fetch_add(1, memory_order_relaxed);
    const ProducerKey producer_key{TaskKind::MoveOne, key, 0, 0};
    Task task;
    task.node = node;
    task.producer = get_producer(node, producer_key);
    task.kind = TaskKind::MoveOne;
    task.target_type = moved_type;
    task.continuation_target = continuation_target;
    task.move_index = move_index;
    task.force_boost = force_boost;
    task.repair_move = repair_move;
    if (!submit_task(move(task), true)) {
        {
            lock_guard lock(node->mu);
            node->move_state[key] = 3;
            node->producers.erase(producer_key);
        }
        unfinished_rearrangements.fetch_add(1, memory_order_relaxed);
        return false;
    }
    return true;
}

void LayoutGraphSearchState::schedule_neighbor_scan(const shared_ptr<Node>& node, const Key& remaining,
                                                    size_t part_type, size_t target_type, bool force_boost) {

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
    uint64_t key = remaining.hash;
    auto mix = [&](uint64_t value) {
        key = (key ^ value) * 1099511628211ULL;
        key ^= key >> 29;
    };
    mix(static_cast<uint64_t>(part_type));
    mix(static_cast<uint64_t>(target_type));
    {
        lock_guard lock(node->mu);
        auto found = node->neighbor_state.find(key);
        if (found != node->neighbor_state.end() && found->second != 0)
            return;
        node->neighbor_state[key] = 1;
    }
    const ProducerKey producer_key{TaskKind::NeighborScan, key, 0, 0};
    auto producer = get_producer(node, producer_key);
    producer->neighbor_remaining = remaining;
    producer->neighbor_part_type = part_type;
    producer->neighbor_offset = 0;
    Task task;
    task.node = node;
    task.producer = move(producer);
    task.kind = TaskKind::NeighborScan;
    task.target_type = target_type;
    task.force_boost = force_boost;
    if (!submit_task(move(task), false)) {
        {
            lock_guard lock(node->mu);
            node->neighbor_state[key] = 3;
            node->producers.erase(producer_key);
        }
        unfinished_rearrangements.fetch_add(1, memory_order_relaxed);
    }
}

bool LayoutGraphSearchState::record_solution(const Layout& floating, Layout settled) {

    lock_guard lock(state_mu);
    const double lift = layout_height(settled) - model.input.boxH;
    const bool closes_lid = lift <= graph_epsilon;
    const double lid = closes_lid ? 0. : lift;
    if (result.found &&
        (result.zero_lid_reached ||
         (!closes_lid && lid >= max(0., layout_height(result.solution) - model.input.boxH) - graph_epsilon)))
        return false;
    // Persist the incumbent before changing the live threshold.  This
    // makes an improvement durable even if the run is later interrupted,
    // and guarantees that the just-found layout is recorded before its own
    // top height becomes an obsolete threshold.
    if (!output_dir.empty()) {
        try {
            Json saved(Json::Object{});
            saved["schema"] = "face-layout-poses/v1";
            saved["placements"] = model.encode(settled);
            saved["height_mm"] = layout_height(settled);
            saved["lid_lift_mm"] = lift;
            const string text = json_dump(saved, 2);
            write_text_atomic((fs::path(output_dir) / "best-layout.json").string(), text);
            ++incumbent_files_written;
            ostringstream name;
            name << "incumbent-" << setw(2) << setfill('0') << incumbent_files_written << "-lid-" << fixed
                 << setprecision(3) << lid << ".json";
            write_text_atomic((fs::path(output_dir) / name.str()).string(), text);
        } catch (const exception& error) {
            cerr << "incumbent_persist_failed: " << error.what() << endl;
        }
    }
    if (!result.found)
        result.first_solution_sec = elapsed_seconds();
    result.found = true;
    result.zero_lid_reached = closes_lid;
    result.solution = move(settled);
    result.floating_solution = floating;
    last_incumbent_expanded.store(expanded.load(memory_order_relaxed), memory_order_relaxed);
    wall_consecutive_escapes.store(0, memory_order_relaxed);
    // Every improved complete layout tightens the partial-layout repair
    // threshold.  All nodes above it now enter repair-only mode instead of
    // continuing to add parts.
    tighten_height_limit(layout_height(result.solution));
    if (hard_height_prune && !use_node_frontier) {
        const size_t purged = queue->purge_if([&](const Task& task) {
            return task.node && (task.node->obsolete.load(memory_order_relaxed) ||
                                 mm2um(task.node->top_mm) >= height_limit_um.load(memory_order_relaxed));
        });
        obsolete_task_purge_count.fetch_add(purged, memory_order_relaxed);
    }
    if (model.improve_after_solution)
        result.improvements.push_back({elapsed_seconds(), lid, result.solution});
    if (report_progress)
        report_progress(result);
    cout << "layout_graph_incumbent parts=" << floating.size() << " lid_lift_mm=" << lid
         << " seconds=" << elapsed_seconds() << endl;
    if (event_log.enabled) {
        ostringstream j;
        j << "{\"t\":" << fixed << setprecision(6) << elapsed_seconds() << ",\"event\":\"solution\""
          << ",\"parts\":" << floating.size() << ",\"lid_lift_mm\":" << lid
          << ",\"local_top_mm\":" << layout_height(result.solution)
          << ",\"zero_lid\":" << (closes_lid ? "true" : "false")
          << ",\"improve_after_solution\":" << (model.improve_after_solution ? "true" : "false") << "}";
        event_log.log(j.str(), true);
    }
    if (closes_lid || !model.improve_after_solution)
        stop.store(true, memory_order_relaxed);
    frontier_notify_all();
    return true;
}

pair<shared_ptr<Node>, bool>
LayoutGraphSearchState::register_node(Layout layout, const string& operation, const shared_ptr<Node>& parent,
                                      size_t target_type, size_t removed_type, size_t continuation_target,
                                      bool already_validated, const shared_ptr<Node>& contact_graph_source) {

    if (!inventory_ok(model, layout))
        return {nullptr, false};
    if (hard_height_prune) {
        if (parent && parent->obsolete.load(memory_order_relaxed)) {
            height_pruned_child_count.fetch_add(1, memory_order_relaxed);
            return {nullptr, false};
        }
        const double layout_top = layout_height(layout);
        if (mm2um(layout_top) >= height_limit_um.load(memory_order_relaxed)) {
            height_pruned_child_count.fetch_add(1, memory_order_relaxed);
            if (inventory_complete(model, layout))
                complete_threshold_rejection_count.fetch_add(1, memory_order_relaxed);
            return {nullptr, false};
        }
    }
    // Compaction requires a canonical tile key for every placement.  It is
    // also exactly the representation used by the graph index and by
    // on-demand Tile/Layout hydration.
    for (auto& tile : layout) {
        if (!tile.exact_key)
            tile.exact_key = make_shared<const HashedTileKey>(tile_key(tile, tile.poly()));
    }
    const Key key = model.key(layout);

    shared_ptr<const ContactGraphOverlay> contact_graph;
    ContactGraphState contact_graph_state = ContactGraphState::Disabled;
    size_t contact_graph_added_edges = 0;
    size_t contact_graph_removed_edges = 0;
    if (model.contact_provenance) {
        size_t pending_count = 0;
        size_t pending_index = numeric_limits<size_t>::max();
        for (size_t i = 0; i < layout.size(); ++i) {
            if (!layout[i].dependencies || layout[i].dependencies->pending_edges.empty())
                continue;
            ++pending_count;
            pending_index = i;
        }
        vector<ResolvedContactEdgeProvenance> resolved_pending;
        ContactGraphFallbackReason fallback_reason = ContactGraphFallbackReason::UnsupportedOperation;
        auto graph_parent = parent;
        if (operation == "lns_seed" && contact_graph_source)
            graph_parent = contact_graph_source;
        if (graph_parent && graph_parent->contact_graph_state != ContactGraphState::Exact)
            fallback_reason = ContactGraphFallbackReason::ParentNotExact;
        auto resolve_pending_tile = [&](size_t tile_index, size_t owner_limit) -> bool {
            if (tile_index >= layout.size() || !layout[tile_index].dependencies)
                return true;
            const ContactEndpointId source = tile_contact_endpoint(layout[tile_index]);
            for (const auto& pending : layout[tile_index].dependencies->pending_edges) {
                ResolvedContactEdgeProvenance resolved;
                resolved.source = source;
                if (pending.owner == numeric_limits<uint16_t>::max()) {
                    resolved.target = container_contact_endpoint();
                } else if (pending.owner < owner_limit) {
                    resolved.target = tile_contact_endpoint(layout[pending.owner]);
                } else {
                    return false;
                }
                resolved.feature_id = pending.feature_id;
                resolved.gap_um = pending.gap_um;
                resolved.kind = pending.kind;
                resolved_pending.push_back(resolved);
            }
            return true;
        };
        auto intern_resolved_pending = [&]() {
            vector<uint32_t> ids;
            ids.reserve(resolved_pending.size());
            for (const auto& edge : resolved_pending)
                ids.push_back(intern_resolved_contact_edge(edge));
            sort(ids.begin(), ids.end());
            ids.erase(unique(ids.begin(), ids.end()), ids.end());
            return ids;
        };
        bool exact = false;
        if (operation == "root" && !parent) {
            if (pending_count == 0 && layout.empty()) {
                contact_graph = make_contact_graph_overlay(nullptr, {});
                exact = true;
            } else if (pending_count > 0) {
                fallback_reason = ContactGraphFallbackReason::RootHasPending;
            } else {
                // A non-empty layout seed has no candidate-local
                // provenance from which to reconstruct its contact graph.
                fallback_reason = ContactGraphFallbackReason::RootLayoutNeedsProvenance;
            }
        } else if (graph_parent && graph_parent->contact_graph_state == ContactGraphState::Exact) {
            if (operation == "add") {
                const bool pending_ok =
                    pending_count == 0 || (pending_count == 1 && pending_index + 1 == layout.size());
                if (pending_ok && parent && layout.size() == parent->part_count() + 1) {
                    const bool resolved =
                        pending_count == 0 || resolve_pending_tile(pending_index, layout.size() - 1);
                    if (resolved) {
                        auto added = intern_resolved_pending();
                        contact_graph_added_edges = added.size();
                        contact_graph = added.empty()
                                            ? parent->contact_graph
                                            : make_contact_graph_overlay(parent->contact_graph, move(added));
                        exact = true;
                    } else {
                        fallback_reason = ContactGraphFallbackReason::ResolveFailed;
                    }
                } else {
                    fallback_reason = ContactGraphFallbackReason::PendingMismatch;
                }
            } else if (operation == "remove" || operation == "escape_remove" || operation == "lns_seed" ||
                       operation == "move") {
                const bool pending_ok = pending_count == 0 || (operation == "move" && pending_count == 1 &&
                                                               pending_index + 1 == layout.size());
                bool resolved = pending_ok;
                if (!pending_ok)
                    fallback_reason = ContactGraphFallbackReason::PendingMismatch;
                if (resolved && operation == "move" && pending_count == 1)
                    resolved = resolve_pending_tile(pending_index, layout.size() - 1);
                if (!resolved && pending_ok)
                    fallback_reason = ContactGraphFallbackReason::ResolveFailed;
                if (resolved) {
                    const auto child_endpoints = layout_contact_endpoints(layout);
                    auto parent_edges = materialize_contact_graph(graph_parent->contact_graph);
                    vector<uint32_t> keep;
                    vector<uint32_t> removed;
                    keep.reserve(parent_edges.size());
                    bool edge_lookup_ok = true;
                    for (uint32_t edge_id : parent_edges) {
                        auto evidence = contact_edge_provenance_lookup(edge_id);
                        if (!evidence) {
                            edge_lookup_ok = false;
                            break;
                        }
                        if (contact_endpoint_in_sorted(child_endpoints, evidence->source) &&
                            contact_endpoint_in_sorted(child_endpoints, evidence->target)) {
                            keep.push_back(edge_id);
                        } else {
                            removed.push_back(edge_id);
                        }
                    }
                    if (!edge_lookup_ok)
                        fallback_reason = ContactGraphFallbackReason::EdgeLookupFailed;
                    if (edge_lookup_ok) {
                        auto added = intern_resolved_pending();
                        if (!keep.empty()) {
                            sort(keep.begin(), keep.end());
                            keep.erase(unique(keep.begin(), keep.end()), keep.end());
                            vector<uint32_t> filtered;
                            filtered.reserve(added.size());
                            for (uint32_t edge_id : added)
                                if (!binary_search(keep.begin(), keep.end(), edge_id))
                                    filtered.push_back(edge_id);
                            added = move(filtered);
                        }
                        contact_graph_added_edges = added.size();
                        contact_graph_removed_edges = removed.size();
                        if (added.empty() && removed.empty()) {
                            contact_graph = graph_parent->contact_graph;
                        } else {
                            contact_graph = make_contact_graph_overlay(graph_parent->contact_graph,
                                                                       move(added), move(removed));
                        }
                        exact = true;
                    }
                }
            }
        }
        if (!exact) {
            contact_graph_state = ContactGraphState::LazyFallback;
            contact_graph.reset();
            contact_graph_added_edges = 0;
            contact_graph_removed_edges = 0;
            switch (fallback_reason) {
                case ContactGraphFallbackReason::ParentNotExact:
                    contact_graph_fallback_parent_not_exact.fetch_add(1, memory_order_relaxed);
                    break;
                case ContactGraphFallbackReason::UnsupportedOperation:
                    contact_graph_fallback_unsupported_operation.fetch_add(1, memory_order_relaxed);
                    break;
                case ContactGraphFallbackReason::PendingMismatch:
                    contact_graph_fallback_pending_mismatch.fetch_add(1, memory_order_relaxed);
                    break;
                case ContactGraphFallbackReason::ResolveFailed:
                    contact_graph_fallback_resolve_failed.fetch_add(1, memory_order_relaxed);
                    break;
                case ContactGraphFallbackReason::EdgeLookupFailed:
                    contact_graph_fallback_edge_lookup_failed.fetch_add(1, memory_order_relaxed);
                    break;
                case ContactGraphFallbackReason::RootHasPending:
                    contact_graph_fallback_root_has_pending.fetch_add(1, memory_order_relaxed);
                    break;
                case ContactGraphFallbackReason::RootLayoutNeedsProvenance:
                    contact_graph_fallback_root_layout_needs_provenance.fetch_add(1, memory_order_relaxed);
                    break;
                default:
                    break;
            }
        } else {
            contact_graph_state = ContactGraphState::Exact;
            if (operation == "root")
                contact_graph_exact_root_nodes.fetch_add(1, memory_order_relaxed);
            else if (operation == "add")
                contact_graph_exact_add_nodes.fetch_add(1, memory_order_relaxed);
            else
                contact_graph_exact_structural_nodes.fetch_add(1, memory_order_relaxed);
        }
        // Candidate-local pending edges are never retained after node
        // registration.  Exact nodes transferred them into the overlay;
        // fallback nodes explicitly discard unproven topology.
        for (auto& tile : layout) {
            if (!tile.dependencies)
                continue;
            if (tile.dependencies->pending_edges.empty() && tile.dependencies->contact_edge_ids.empty())
                continue;
            auto normalized = make_shared<CandidateDependencies>(*tile.dependencies);
            normalized->pending_edges.clear();
            normalized->contact_edge_ids.clear();
            tile.dependencies = move(normalized);
        }
    }
    const IdentityKey identity_key{
        key,
        contact_graph_state == ContactGraphState::Exact && contact_graph ? contact_graph->edge_set_hash : 0,
        static_cast<uint8_t>(contact_graph_state)};
    {
        lock_guard lock(index_mu);
        auto existing = index->lookup_full(identity_key);
        if (!existing.empty()) {
            duplicate_edges.fetch_add(1, memory_order_relaxed);
            return {existing.front(), false};
        }
    }
    if (!already_validated && !validate_floating_layout(model, layout))
        return {nullptr, false};
    if (created_node_count.fetch_add(1, memory_order_relaxed) >= max_graph_nodes) {
        resource_limit_hit.store(true, memory_order_relaxed);
        stop.store(true, memory_order_relaxed);
        return {nullptr, false};
    }
    auto node = make_shared<Node>();
    node->cold_model = &model;
    node->compact_layout = make_compact_layout(layout);
    node->contact_graph = move(contact_graph);
    node->contact_graph_state = contact_graph_state;
    node->contact_graph_hash = contact_graph_state == ContactGraphState::Exact && node->contact_graph
                                   ? node->contact_graph->edge_set_hash
                                   : 0;
    node->contact_graph_added_edges =
        static_cast<uint32_t>(min<size_t>(contact_graph_added_edges, numeric_limits<uint32_t>::max()));
    node->contact_graph_removed_edges =
        static_cast<uint32_t>(min<size_t>(contact_graph_removed_edges, numeric_limits<uint32_t>::max()));
    node->top_mm = layout_height(layout);
    {
        const auto remaining = remaining_counts(model, layout);
        for (size_t t = 0; t < node->part_count(); ++t) {
            const size_t type = layout[t].type;
            if (type < model.part_volumes_mm3.size())
                node->used_volume_mm3 += model.part_volumes_mm3[type];
            if (type < part_hardness_mm3.size())
                node->placed_hardness_mm3 += part_hardness_mm3[type];
        }
        for (size_t type = 0; type < remaining.size(); ++type) {
            if (type < model.part_volumes_mm3.size() && remaining[type] > 0)
                node->remaining_volume_mm3 += model.part_volumes_mm3[type] * remaining[type];
        }
    }
    node->key = key;
    node->parent = parent;
    node->discovery_operation = operation;
    node->target_type = target_type;
    node->removed_type = removed_type;
    node->continuation_target = continuation_target;
    node->escape_epoch = parent ? parent->escape_epoch : 0;
    node->direction_epoch = parent ? parent->direction_epoch : 0;
    node->freed_space = (operation == "remove" || operation == "escape_remove" || operation == "lns_seed");
    if (operation == "remove" && parent &&
        ((targeted_pair_types.contains(continuation_target)) || !parent->readd_queue.empty())) {
        node->readd_queue = parent->readd_queue;
        if (removed_type != numeric_limits<size_t>::max())
            node->readd_queue.push_back(removed_type);
    }
    vector<shared_ptr<Node>> known_neighbors;
    {
        lock_guard lock(index_mu);
        node->id = next_node_id++;
        auto inserted = index->insert(node);
        if (!inserted.inserted) {
            duplicate_edges.fetch_add(1, memory_order_relaxed);
            return {inserted.node, false};
        }
        visited.insert(node->key);
        bool truncated = false;
        known_neighbors = index->neighbors(node, 16, &truncated);
    }
    {
        lock_guard lock(result_mu);
        if (operation == "add")
            add_edges.fetch_add(1, memory_order_relaxed);
        if (operation == "remove")
            remove_edges.fetch_add(1, memory_order_relaxed);
        if (parent) {
            validated_rearrangements.fetch_add(1, memory_order_relaxed);
            accepted_rearrangements.fetch_add(1, memory_order_relaxed);
            if (operation == "add")
                result.single_step_add_edges++;
            if (operation == "remove")
                result.single_step_remove_edges++;
            if (operation == "move")
                result.executed_move_edges++;
        }
        for (const auto& neighbor : known_neighbors) {
            if (neighbor->part_count() == node->part_count() && neighbor->part_count() != 0) {
                // Same-size neighbors from the same Drop bucket are move
                // edges.  Count each undirected pair once.
                const size_t lo = min(node->id, neighbor->id);
                const size_t hi = max(node->id, neighbor->id);
                if (counted_move_edges.emplace(lo, hi).second)
                    ++result.single_step_move_edges;
            }
        }
    }
    {
        lock_guard lock(event_mu);
        registered_nodes.fetch_add(1, memory_order_relaxed);
        if (operation == "add" || operation == "remove" || operation == "move" || operation == "root" ||
            operation == "lns_seed") {
            if (result.node_events.size() < node_event_limit) {
                LayoutGraphNodeEvent event;
                event.id = node->id;
                event.parent_id = parent ? parent->id : numeric_limits<size_t>::max();
                event.operation = operation;
                event.target_type = target_type;
                event.parts = node->part_count();
                event.elapsed_sec = elapsed_seconds();
                event.layout = layout;
                result.node_events.push_back(move(event));
            }
            // End-to-end move->add diagnostics must not depend on the
            // bounded node-event ring.  In a heavily constrained graph the
            // first productive move can occur after thousands of nodes, so
            // record the chain independently of node_event_limit.
            if (operation == "add" && parent && parent->discovery_operation == "move" &&
                parent->continuation_target == target_type && result.move_then_add_chain.empty()) {
                LayoutGraphNodeEvent chain_event;
                chain_event.id = node->id;
                chain_event.parent_id = parent->id;
                chain_event.operation = operation;
                chain_event.target_type = target_type;
                chain_event.parts = node->part_count();
                chain_event.elapsed_sec = elapsed_seconds();
                chain_event.layout = layout;
                if (auto ancestors = ancestor_chain(parent, 7)) {
                    result.move_then_add_chain = move(*ancestors);
                    result.move_then_add_chain.push_back(move(chain_event));
                }
            }
        }
        if (result.floating_node_examples.size() < 4 && layout_has_floating_part(layout)) {
            LayoutGraphNodeEvent event;
            event.id = node->id;
            event.parent_id = parent ? parent->id : numeric_limits<size_t>::max();
            event.operation = operation;
            event.target_type = target_type;
            event.parts = node->part_count();
            event.elapsed_sec = elapsed_seconds();
            event.layout = layout;
            result.floating_node_examples.push_back(move(event));
        }
        if (operation == "remove" && parent && result.remove_preservation_examples.size() < 4) {
            auto removal = layout_graph_make_audit("remove", removed_type, parent->layout(), layout,
                                                   elapsed_seconds(), true);
            result.remove_preservation_examples.push_back(move(removal));
        }
        if (operation == "move" && parent && result.move_examples.size() < 4) {
            auto move_audit = layout_graph_make_audit("move", target_type, parent->layout(), layout,
                                                      elapsed_seconds(), true);
            result.move_examples.push_back(move(move_audit));
        }
    }
    remember_best(node);
    if (event_log.enabled) {
        ostringstream j;
        j << "{\"t\":" << fixed << setprecision(6) << elapsed_seconds() << ",\"event\":\"node\""
          << ",\"node_id\":" << node->id
          << ",\"parent_id\":" << (parent ? static_cast<long long>(parent->id) : -1LL) << ",\"op\":\""
          << graph_log_json_string(operation) << "\""
          << ",\"target_type\":" << graph_type_json(target_type) << ",\"target_type_index\":"
          << (target_type < model.input.parts.size() ? static_cast<long long>(target_type) : -1LL)
          << ",\"removed_type\":" << graph_type_json(removed_type) << ",\"removed_type_index\":"
          << (removed_type < model.input.parts.size() ? static_cast<long long>(removed_type) : -1LL)
          << ",\"parts\":" << node->part_count() << ",\"top_mm\":" << node->top_mm
          << ",\"remaining_volume_mm3\":" << node->remaining_volume_mm3 << "}";
        event_log.log(j.str());
    }
    if (parent) {
        auto audit = layout_graph_make_audit(operation, target_type, parent->layout(), layout,
                                             elapsed_seconds(), true);
        lock_guard lock(audit_mu);
        if (audits.size() < audit_capacity)
            audits.push_back(move(audit));
    }
    if (inventory_complete(model, layout)) {
        string reason;
        if (auto dropped = drop_and_validate(model, layout, reason)) {
            complete_candidates_validated_count.fetch_add(1, memory_order_relaxed);
            const bool improved = record_solution(layout, *dropped);
            if (improved && node->escape_epoch > 0)
                escape_improvement_count.fetch_add(1, memory_order_relaxed);
            if (!improved)
                incumbent_rediscovery_count.fetch_add(1, memory_order_relaxed);
            // The node that just set the incumbent is itself above the
            // newly tightened strict threshold and therefore tombstoned.
            if (hard_height_prune && mm2um(node->top_mm) >= height_limit_um.load(memory_order_relaxed))
                node->obsolete.store(true, memory_order_relaxed);
            const double top = layout_height(*dropped);
            if (model.improve_after_solution && top > model.input.boxH + graph_epsilon &&
                !stop.load(memory_order_relaxed)) {
                // A complete layout can be an intermediate step even if
                // it has the same lid height as the incumbent.
                for (const auto& tile : *dropped) {
                    if (tile.top() < top - graph_epsilon)
                        continue;
                    const auto original = find_if(layout.begin(), layout.end(), [&](const auto& placed) {
                        return tile_identity_equal(placed, tile);
                    });
                    if (original != layout.end())
                        schedule_move(node, original - layout.begin(), numeric_limits<size_t>::max(),
                                      improved);
                }
            }
        } else {
            lock_guard lock(state_mu);
            if (result.failure_reason.empty())
                result.failure_reason = "complete floating layout rejected by gravity recheck: " + reason;
        }
    }
    if (operation != "escape_remove")
        schedule_add(node);
    return {node, true};
}

void LayoutGraphSearchState::maybe_wall_escape() {

    if (!wall_escape_enabled || stop.load(memory_order_relaxed) || Clock::now() >= deadline)
        return;
    if (strict_layer_barrier && strict_beam_add_phase.load(memory_order_relaxed))
        return;
    const uint64_t now_expanded = expanded.load(memory_order_relaxed);
    const uint64_t last_incumbent = last_incumbent_expanded.load(memory_order_relaxed);
    if (now_expanded < last_incumbent + wall_stagnation_expansions)
        return;
    if (wall_max_trials > 0 && escape_trial_count.load(memory_order_relaxed) >= wall_max_trials)
        return;
    const auto now = Clock::now();
    {
        lock_guard lock(wall_escape_mu);
        const double since = chrono::duration<double>(now - wall_last_escape_time).count();
        if (since < wall_escape_cooldown_sec)
            return;
        // Reserve this trigger window before doing the expensive part.
        wall_last_escape_time = now;
    }
    // A complete incumbent is not required: partial seeds must also be
    // able to trigger a bounded remove/rebuild escape.  Choose the best
    // known graph node as the source and let the remove-top logic create
    // headroom even when the layout is not complete yet.
    shared_ptr<Node> source;
    {
        lock_guard lock(state_mu);
        source = best_node;
    }
    if (!source)
        return;

    const uint64_t trial = escape_trial_count.fetch_add(1, memory_order_relaxed) + 1;
    const uint64_t level = wall_consecutive_escapes.fetch_add(1, memory_order_relaxed) + 1;
    uint64_t previous_max = wall_max_escape_level.load(memory_order_relaxed);
    while (level > previous_max && !wall_max_escape_level.compare_exchange_weak(
                                       previous_max, level, memory_order_relaxed, memory_order_relaxed)) {
    }
    wall_event_count.fetch_add(1, memory_order_relaxed);
    // Progressive widening: each consecutive escape goes farther.  Local
    // top-cluster perturbations come first; later trials remove a large
    // random subset and eventually rebuild from the full inventory.
    const size_t n = source->part_count();
    const double scaled = static_cast<double>(wall_remove_count) *
                          pow(wall_remove_growth_factor, static_cast<double>(level - 1));
    const size_t k = min<size_t>(n, max<size_t>(2, static_cast<size_t>(llround(scaled))));
    if (k < 2)
        return;
    if (k >= n)
        wall_full_restart_count.fetch_add(1, memory_order_relaxed);

    Layout layout = source->layout();
    size_t anchor = 0;
    for (size_t i = 1; i < n; ++i)
        if (layout[i].top() > layout[anchor].top() + graph_epsilon)
            anchor = i;
    auto center_of = [&](const Tile& tile) {
        return Vec2{(tile.lo.x + tile.hi.x) * 0.5, (tile.lo.y + tile.hi.y) * 0.5};
    };
    const Vec2 anchor_center = center_of(layout[anchor]);
    const double top_max = max(graph_epsilon, layout[anchor].top());
    const double diagonal = max(1.0, sqrt(model.width * model.width + model.depth * model.depth));
    mt19937_64 rng(static_cast<uint64_t>(model.input.cfg.seed) ^ (trial * 0x9e3779b97f4a7c15ULL));
    uniform_real_distribution<double> jitter(0.0, 1.0);
    vector<char> taken(n, 0);
    vector<size_t> selected;
    if (k >= n) {
        for (size_t i = 0; i < n; ++i) {
            taken[i] = 1;
            selected.push_back(i);
        }
    } else {
        vector<size_t> top_order(n);
        iota(top_order.begin(), top_order.end(), size_t{0});
        stable_sort(top_order.begin(), top_order.end(), [&](size_t a, size_t b) {
            if (abs(layout[a].top() - layout[b].top()) > graph_epsilon)
                return layout[a].top() > layout[b].top();
            return layout[a].type < layout[b].type;
        });
        // Always release the top-height band first: surviving tall parts
        // would otherwise make a lower complete layout impossible.
        const double top_band = max(2.0, 0.05 * max(1.0, model.input.boxH));
        for (const size_t index : top_order) {
            if (selected.size() >= k)
                break;
            if (layout[index].top() < top_max - top_band - graph_epsilon)
                break;
            taken[index] = 1;
            selected.push_back(index);
        }
        // Early stages keep a tight top/spatial cluster.  Once the trial
        // has repeated, fill the remaining removal slots with a uniform
        // random sample so the search can leave the current basin.
        const size_t local_target = min<size_t>(k, 6);
        while (selected.size() < local_target) {
            size_t best_index = numeric_limits<size_t>::max();
            double best_score = -numeric_limits<double>::infinity();
            for (size_t i = 0; i < n; ++i) {
                if (taken[i])
                    continue;
                const Vec2 center = center_of(layout[i]);
                const double distance = dist2(center, anchor_center);
                const double top_score = layout[i].top() / top_max;
                const double proximity = 1.0 / (1.0 + distance / diagonal);
                const double score = 0.60 * top_score + 0.30 * proximity + 0.10 * jitter(rng);
                if (score > best_score) {
                    best_score = score;
                    best_index = i;
                }
            }
            if (best_index == numeric_limits<size_t>::max())
                break;
            taken[best_index] = 1;
            selected.push_back(best_index);
        }
        vector<size_t> rest;
        rest.reserve(n - selected.size());
        for (size_t i = 0; i < n; ++i)
            if (!taken[i])
                rest.push_back(i);
        shuffle(rest.begin(), rest.end(), rng);
        for (const size_t index : rest) {
            if (selected.size() >= k)
                break;
            taken[index] = 1;
            selected.push_back(index);
        }
    }
    sort(selected.begin(), selected.end(), greater<size_t>());
    vector<size_t> removed_types;
    removed_types.reserve(selected.size());
    for (const size_t index : selected)
        if (index < layout.size())
            removed_types.push_back(layout[index].type);
    for (const size_t index : selected)
        if (index < layout.size())
            layout.erase(layout.begin() + static_cast<ptrdiff_t>(index));
    vector<size_t> unique_types;
    for (const size_t type : removed_types)
        if (find(unique_types.begin(), unique_types.end(), type) == unique_types.end())
            unique_types.push_back(type);

    auto [escape_node, inserted] =
        register_node(move(layout), "escape_remove", source, numeric_limits<size_t>::max(),
                      numeric_limits<size_t>::max(), numeric_limits<size_t>::max(), true, nullptr);
    if (!escape_node)
        return;
    const uint64_t epoch = next_escape_epoch.fetch_add(1, memory_order_relaxed);
    {
        lock_guard lock(escape_node->mu);
        escape_node->escape_epoch = epoch;
        escape_node->readd_queue = unique_types;
        for (const size_t type : unique_types)
            escape_node->recovery_targets.insert(type);
    }
    escape_removed_parts_count.fetch_add(removed_types.size(), memory_order_relaxed);
    size_t scheduled = 0;
    for (const size_t type : unique_types) {
        schedule_add_type(escape_node, type, true);
        ++scheduled;
    }
    // Continue from the escape node even when the source was only a
    // partial layout and some missing types were not in the removed set.
    schedule_add(escape_node);
    escape_add_task_count.fetch_add(scheduled, memory_order_relaxed);
    cout << "layout_graph_wall_escape trial=" << trial << " level=" << level
         << " parts_removed=" << removed_types.size() << " total_parts=" << n
         << " readd_types=" << unique_types.size() << " full_restart=" << (k >= n ? "yes" : "no")
         << " elapsed_sec=" << elapsed_seconds() << endl;
    if (event_log.enabled) {
        ostringstream j;
        j << "{\"t\":" << fixed << setprecision(6) << elapsed_seconds() << ",\"event\":\"wall_escape\""
          << ",\"trial\":" << trial << ",\"level\":" << level << ",\"epoch\":" << epoch
          << ",\"source_parts\":" << source->part_count()
          << ",\"full_restart\":" << (k >= n ? "true" : "false")
          << ",\"removed_parts\":" << removed_types.size() << ",\"readd_types\":" << unique_types.size()
          << ",\"expanded_since_incumbent\":" << (now_expanded - last_incumbent)
          << ",\"inserted\":" << (inserted ? "true" : "false") << "}";
        event_log.log(j.str(), true);
    }
}

bool LayoutGraphSearchState::try_targeted_pair_recovery(const shared_ptr<Node>& node, size_t target) {

    if (!node || !targeted_pair_types.contains(target) || target >= model.input.parts.size() ||
        !model.is_box_type(target) || node->part_count() + 1 != model.quantity)
        return false;
    if (Clock::now() >= deadline || stop.load(memory_order_relaxed))
        return false;
    axis_box_targeted_pair_attempts.fetch_add(1, memory_order_relaxed);
    const auto local_deadline = deadline;
    auto type_volume = [&](size_t type) -> double {
        if (type < model.part_volumes_mm3.size() && model.part_volumes_mm3[type] > 0)
            return model.part_volumes_mm3[type];
        double volume = numeric_limits<double>::infinity();
        for (const auto& form : model.shapes[type])
            volume = min(volume, poly_area_abs(form.poly) * form.height);
        return isfinite(volume) ? volume : numeric_limits<double>::max();
    };
    auto target_sets = box_target_blocker_sets(model, node->layout(), target, local_deadline);
    vector<size_t> first_blockers;
    for (const auto& set : target_sets)
        if (set.size() == 1)
            first_blockers.push_back(*set.begin());
    sort(first_blockers.begin(), first_blockers.end(), [&](size_t a, size_t b) {
        const double va =
            a < node->part_count() ? type_volume(node->layout()[a].type) : numeric_limits<double>::max();
        const double vb =
            b < node->part_count() ? type_volume(node->layout()[b].type) : numeric_limits<double>::max();
        return va != vb ? va < vb : a < b;
    });
    constexpr size_t max_first = 4, max_second = 12, max_target_poses = 6;
    constexpr size_t max_readd_poses = 96;
    for (size_t b_idx = 0; b_idx < min(first_blockers.size(), max_first); ++b_idx) {
        const size_t b_pos = first_blockers[b_idx];
        if (b_pos >= node->part_count())
            continue;
        const Tile b_tile = node->layout()[b_pos];
        if (!model.is_box_type(b_tile.type))
            continue;
        Layout without_b = node->layout();
        without_b.erase(without_b.begin() + static_cast<ptrdiff_t>(b_pos));
        auto relocation_sets = box_target_blocker_sets(model, without_b, b_tile.type, local_deadline);
        vector<size_t> second_blockers;
        for (const auto& set : relocation_sets)
            if (set.size() == 1)
                second_blockers.push_back(*set.begin());
        sort(second_blockers.begin(), second_blockers.end(), [&](size_t a, size_t b) {
            const double va =
                a < without_b.size() ? type_volume(without_b[a].type) : numeric_limits<double>::max();
            const double vb =
                b < without_b.size() ? type_volume(without_b[b].type) : numeric_limits<double>::max();
            return va != vb ? va < vb : a < b;
        });
        for (size_t c_idx = 0; c_idx < min(second_blockers.size(), max_second); ++c_idx) {
            if (Clock::now() >= local_deadline || stop.load(memory_order_relaxed))
                return false;
            const size_t c_pos = second_blockers[c_idx];
            if (c_pos >= without_b.size())
                continue;
            const Tile c_tile = without_b[c_pos];
            if (!model.is_box_type(c_tile.type))
                continue;
            Layout pair_layout = without_b;
            pair_layout.erase(pair_layout.begin() + static_cast<ptrdiff_t>(c_pos));
            auto target_poses = model.box_type_aabb_placements(target, pair_layout, max_target_poses);
            for (const auto& target_tile : target_poses) {
                if (Clock::now() >= local_deadline)
                    return false;
                Layout with_target = pair_layout;
                with_target.push_back(target_tile);
                for (int order = 0; order < 2; ++order) {
                    const Tile first_tile = order ? c_tile : b_tile;
                    const Tile second_tile = order ? b_tile : c_tile;
                    if (!model.box_type_has_aabb_placement(first_tile.type, with_target))
                        continue;
                    auto first_poses =
                        model.box_type_aabb_placements(first_tile.type, with_target, max_readd_poses);
                    for (const auto& first : first_poses) {
                        Layout after_first = with_target;
                        after_first.push_back(first);
                        if (!model.box_type_has_aabb_placement(second_tile.type, after_first))
                            continue;
                        auto second_poses = model.box_type_aabb_placements(second_tile.type, after_first, 8);
                        for (const auto& second : second_poses) {
                            Layout complete = after_first;
                            complete.push_back(second);
                            if (!inventory_complete(model, complete))
                                continue;
                            string reason;
                            auto dropped = drop_and_validate(model, complete, reason);
                            if (!dropped)
                                continue;
                            auto one = register_node(without_b, "remove", node, b_tile.type, b_tile.type,
                                                     target, true, nullptr)
                                           .first;
                            if (!one)
                                continue;
                            auto two = register_node(pair_layout, "remove", one, c_tile.type, c_tile.type,
                                                     target, true, nullptr)
                                           .first;
                            if (!two)
                                continue;
                            auto three = register_node(with_target, "add", two, target,
                                                       numeric_limits<size_t>::max(), target, true, nullptr)
                                             .first;
                            if (!three)
                                continue;
                            auto four = register_node(after_first, "add", three, first.type,
                                                      numeric_limits<size_t>::max(), target, true, nullptr)
                                            .first;
                            if (!four)
                                continue;
                            auto full = register_node(move(complete), "add", four, second.type,
                                                      numeric_limits<size_t>::max(), target, true, nullptr)
                                            .first;
                            if (!full)
                                continue;
                            axis_box_targeted_pair_success.fetch_add(1, memory_order_relaxed);
                            return true;
                        }
                    }
                }
            }
        }
    }
    return false;
}
} // namespace layout_graph_detail
} // namespace face_tiling
