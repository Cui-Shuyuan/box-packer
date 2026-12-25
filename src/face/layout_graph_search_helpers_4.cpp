#include "face/layout_graph_search_common.hpp"

namespace face_tiling {
namespace layout_graph_detail {
static bool cold_geometry_reconstructs_exactly(const CompactTile& compact, const Model& model) {
    if (!(compact.flags & 1u) || !compact.key || !compact.geometry || compact.key->values.size() < 3)
        return false;
    const size_t type = static_cast<size_t>(compact.key->values[0]);
    const size_t form = compact.profile_form_index;
    if (type >= model.shapes.size() || form >= model.shapes[type].size())
        return false;
    Poly rebuilt = Model::rotate(model.shapes[type][form].poly, compact.profile_c, compact.profile_s);
    const Vec2 origin{compact.profile_origin_x, compact.profile_origin_y};
    rebuilt = translate_poly(rebuilt, origin);
    return tile_poly_exactly_equal(rebuilt, *compact.geometry);
}

static vector<ColdTile> make_cold_tiles(const CompactLayout& compact) {
    vector<ColdTile> cold;
    cold.reserve(compact.tiles.size());
    for (const auto& entry : compact.tiles) {
        ColdTile tile;
        tile.profile_form_index = entry.profile_form_index;
        tile.preferred_side_contacts = entry.preferred_side_contacts;
        tile.flags = entry.flags;
        tile.key = entry.key;
        tile.dependencies = entry.dependencies;
        tile.profile_c = entry.profile_c;
        tile.profile_s = entry.profile_s;
        tile.profile_origin_x = entry.profile_origin_x;
        tile.profile_origin_y = entry.profile_origin_y;
        if (entry.flags & 2u)
            tile.third_gap = entry.third_gap;
        tile.side_overlap_score = entry.side_overlap_score;
        cold.push_back(move(tile));
    }
    return cold;
}

static bool cold_dependencies_equal(const shared_ptr<const CandidateDependencies>& a,
                                    const shared_ptr<const CandidateDependencies>& b) {
    if (a == b)
        return true;
    if (!a || !b)
        return false;
    if (a->contact_owners != b->contact_owners || a->support_owners != b->support_owners ||
        a->pending_edges != b->pending_edges || a->contact_edge_ids != b->contact_edge_ids ||
        a->dep_versions != b->dep_versions)
        return false;
    return true;
}

// Validate a hydrated cold Tile against the exact CompactTile snapshot that
// was present immediately before release.  The caller separately verifies
// profile-derived polygons bit-for-bit; geometry identity itself is logical
// exact_key identity, never a fresh shared_ptr address.
static bool cold_tile_matches_compact(const Tile& tile, const CompactTile& compact) {
    if (!compact.key || !tile.exact_key)
        return false;
    if (tile.exact_key != compact.key)
        return false;
    if (tile.type != static_cast<size_t>(compact.type))
        return false;
    if (tile.has_profile_pose != ((compact.flags & 1u) != 0))
        return false;
    if (tile.profile_form_index != compact.profile_form_index)
        return false;
    if (tile.profile_c != compact.profile_c || tile.profile_s != compact.profile_s)
        return false;
    if (tile.profile_origin.x != compact.profile_origin_x ||
        tile.profile_origin.y != compact.profile_origin_y)
        return false;
    if (tile.preferred_side_contacts != compact.preferred_side_contacts)
        return false;
    if (tile.side_overlap_score != compact.side_overlap_score)
        return false;
    const bool has_third = (compact.flags & 2u) != 0;
    if (tile.third_gap.has_value() != has_third)
        return false;
    if (has_third && *tile.third_gap != compact.third_gap)
        return false;
    if (!cold_dependencies_equal(tile.dependencies, compact.dependencies))
        return false;
    return true;
}

// Contact-window blocker filter.  It only shortlists candidate parts; actual
// node acceptance still uses exact collision checks.
static vector<size_t> find_target_blockers(const Model& model, const Layout& layout, size_t target_type,
                                           chrono::steady_clock::time_point deadline) {
    if (layout.empty() || target_type >= model.shapes.size())
        return {};
    vector<double> weight(layout.size(), 0.);
    auto overlap_2d = [](double alo_x, double alo_y, double ahi_x, double ahi_y, double blo_x, double blo_y,
                         double bhi_x, double bhi_y) {
        return min(ahi_x, bhi_x) - max(alo_x, blo_x) > graph_epsilon &&
               min(ahi_y, bhi_y) - max(alo_y, blo_y) > graph_epsilon;
    };
    size_t windows_checked = 0;
    for (const auto& form : model.shapes[target_type]) {
        if (!model.height_ok(form.height))
            continue;
        double form_lo_x = form.poly.outer.front().x, form_lo_y = form.poly.outer.front().y;
        double form_hi_x = form_lo_x, form_hi_y = form_lo_y;
        for (Vec2 p : form.poly.outer) {
            form_lo_x = min(form_lo_x, p.x);
            form_lo_y = min(form_lo_y, p.y);
            form_hi_x = max(form_hi_x, p.x);
            form_hi_y = max(form_hi_y, p.y);
        }
        const double tw = form_hi_x - form_lo_x, th = form_hi_y - form_lo_y;
        if (!(tw > graph_epsilon && th > graph_epsilon))
            continue;
        vector<double> levels{0., max(0., model.input.zmax - form.height)};
        for (const auto& tile : layout) {
            for (double z : {tile.z, tile.top(), tile.z - form.height, tile.top() - form.height}) {
                if (z >= -graph_epsilon && z + form.height <= model.input.zmax + graph_epsilon)
                    levels.push_back(clamp(z, 0., max(0., model.input.zmax - form.height)));
            }
        }
        sort(levels.begin(), levels.end());
        levels.erase(unique(levels.begin(), levels.end(),
                            [](double a, double b) { return abs(a - b) <= graph_epsilon; }),
                     levels.end());
        for (size_t li = 0; li < levels.size(); ++li) {
            if ((windows_checked++ & 255) == 0 && chrono::steady_clock::now() >= deadline)
                break;
            const double z = levels[li];
            for (size_t obstacle_index = 0; obstacle_index < layout.size(); ++obstacle_index) {
                const auto& obstacle = layout[obstacle_index];
                const array<pair<double, double>, 4> anchors{{{obstacle.lo.x - tw, obstacle.lo.y},
                                                              {obstacle.hi.x, obstacle.lo.y},
                                                              {obstacle.lo.x, obstacle.hi.y - th},
                                                              {obstacle.hi.x - tw, obstacle.hi.y - th}}};
                for (const auto& [raw_x, raw_y] : anchors) {
                    const double x = clamp(raw_x, 0., max(0., model.width - tw));
                    const double y = clamp(raw_y, 0., max(0., model.depth - th));
                    vector<size_t> blockers;
                    for (size_t j = 0; j < layout.size(); ++j) {
                        const auto& tile = layout[j];
                        if (min(z + form.height, tile.top()) - max(z, tile.z) <= graph_epsilon)
                            continue;
                        if (overlap_2d(x, y, x + tw, y + th, tile.lo.x, tile.lo.y, tile.hi.x, tile.hi.y))
                            blockers.push_back(j);
                    }
                    if (blockers.empty() || blockers.size() > 6)
                        continue;
                    const double contribution = 1.0 / static_cast<double>(blockers.size());
                    for (size_t index : blockers)
                        weight[index] += contribution;
                }
            }
        }
    }
    vector<size_t> order(layout.size());
    iota(order.begin(), order.end(), 0);
    const bool remove_small_first = model.input.cfg.extra.at("layout_graph_remove_small_first").b(true);
    stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
        if (weight[a] != weight[b])
            return weight[a] > weight[b];
        if (remove_small_first)
            return layout[a].footprint_area < layout[b].footprint_area;
        return layout[a].footprint_area > layout[b].footprint_area;
    });
    vector<size_t> result;
    for (size_t index : order) {
        if (result.size() >= 12)
            break;
        if (weight[index] > 0.)
            result.push_back(index);
    }
    // Always give the first placed part a chance even when the target-window
    // heuristic cannot localise a small-blocker window.
    if (result.empty() || find(result.begin(), result.end(), 0) == result.end())
        result.push_back(0);
    return result;
}

void LayoutGraphSearchState::process_blocker_scan(Task task) {

    auto node = task.node;
    const Layout node_layout = node->layout();
    const size_t target = task.target_type;
    auto producer = task.producer;
    if (!producer)
        throw runtime_error("layout graph blocker task lost its producer state");
    const ProducerKey producer_key{TaskKind::BlockerScan, static_cast<uint64_t>(target), 0, 0};
    auto release_blocker_producer = [&] {
        lock_guard lock(node->mu);
        node->producers.erase(producer_key);
    };
    if (!producer->blockers_ready) {
        if (Clock::now() >= deadline) {
            lock_guard lock(node->mu);
            node->blocker_queued_by_type.erase(target);
            node->blocker_unfinished_by_type.insert(target);
            node->producers.erase(producer_key);
            unfinished_rearrangements.fetch_add(1, memory_order_relaxed);
            return;
        }
        producer->blockers = find_target_blockers(model, node_layout, target, deadline);
        if (target < model.input.parts.size() && aabb_fallback_enabled(target) && model.is_box_type(target) &&
            (box_recovery_enabled(target, node->part_count()) || node->recovery_targets.contains(target))) {
            auto window_sets = box_target_blocker_sets(model, node_layout, target, deadline);
            for (const auto& set : window_sets) {
                if (set.size() == 1)
                    producer->minimal_target_blockers.insert(*set.begin());
                for (const size_t part : set)
                    if (find(producer->blockers.begin(), producer->blockers.end(), part) ==
                        producer->blockers.end())
                        producer->blockers.push_back(part);
            }
        }
        producer->blockers_ready = true;
        blocker_scans.fetch_add(1, memory_order_relaxed);
        {
            lock_guard lock(node->mu);
            ++node->blocker_scan_attempts;
        }
        if (event_log.enabled) {
            ostringstream j;
            j << "{\"t\":" << fixed << setprecision(6) << elapsed_seconds() << ",\"event\":\"blocker_scan\""
              << ",\"node_id\":" << node->id << ",\"target_type\":" << graph_type_json(target)
              << ",\"target_type_index\":" << static_cast<long long>(target)
              << ",\"blocker_count\":" << producer->blockers.size() << ",\"blocker_types\":[";
            for (size_t bi = 0; bi < min<size_t>(producer->blockers.size(), 16); ++bi) {
                if (bi)
                    j << ",";
                const size_t pos = producer->blockers[bi];
                j << graph_type_json(pos < node->part_count() ? node_layout[pos].type
                                                              : numeric_limits<size_t>::max());
            }
            j << "]}";
            event_log.log(j.str());
        }
        // For an axis-aligned box target, do not let a generic weight
        // order bury the few parts whose single removal actually opens a
        // relaxed target AABB.  This is an auditable short list, not a
        // generic thousands-of-rearrangements enumeration.  It also gives
        // recursive recovery a chance: if a released old piece cannot be
        // re-added, its own target scan can release the next blocker.
        if (target < model.input.parts.size() && model.is_box_type(target) &&
            (box_recovery_enabled(target, node->part_count()) || node->recovery_targets.contains(target))) {
            vector<size_t> opening, rest;
            opening.reserve(producer->blockers.size());
            rest.reserve(producer->blockers.size());
            vector<size_t> opener_types;
            for (const size_t blocker : producer->blockers) {
                if (blocker >= node->part_count())
                    continue;
                Layout without = node_layout;
                without.erase(without.begin() + static_cast<ptrdiff_t>(blocker));
                axis_box_blocker_checks.fetch_add(1, memory_order_relaxed);
                if (model.box_type_has_aabb_placement(target, without)) {
                    opening.push_back(blocker);
                    opener_types.push_back(node_layout[blocker].type);
                    const uint64_t opening_hash = model.key(without).hash;
                    bool fresh = false;
                    {
                        lock_guard opening_lock(axis_box_opening_mu);
                        fresh = axis_box_opening_layout_hashes.insert(opening_hash).second;
                    }
                    if (fresh)
                        axis_box_opening_layouts.fetch_add(1, memory_order_relaxed);
                } else {
                    rest.push_back(blocker);
                }
            }
            opening.insert(opening.end(), rest.begin(), rest.end());
            producer->blockers = move(opening);
            axis_box_single_opening_blockers.fetch_add(opener_types.size(), memory_order_relaxed);
            if (!opener_types.empty()) {
                lock_guard lock(result_mu);
                for (const size_t type : opener_types) {
                    if (find(result.axis_box_single_opener_types.begin(),
                             result.axis_box_single_opener_types.end(),
                             type) == result.axis_box_single_opener_types.end())
                        result.axis_box_single_opener_types.push_back(type);
                }
            }
        }
    }
    if (try_targeted_pair_recovery(node, target)) {
        release_blocker_producer();
        return;
    }
    size_t current_best = 0;
    {
        lock_guard lock(state_mu);
        current_best = result.max_placed;
    }
    // Expensive blocker/move exploration is useful only near the current
    // deepest frontier.  A freed-space node at best_depth-2 is still
    // admitted so short exchanges can continue.
    if (node->part_count() + 2 < current_best) {
        lock_guard lock(node->mu);
        node->blocker_queued_by_type.erase(target);
        node->blocker_complete_by_type.insert(target);
        node->producers.erase(producer_key);
        return;
    }
    static constexpr size_t max_move_tasks_per_run = 5000;
    static constexpr size_t max_neighbor_tasks_per_run = 2000;
    size_t processed = 0;
    while (producer->next_blocker < producer->blockers.size()) {
        if (Clock::now() >= deadline || stop.load(memory_order_relaxed))
            break;
        const size_t blocker_position = producer->next_blocker++;
        const size_t blocker = producer->blockers[blocker_position];
        if (blocker >= node->part_count())
            continue;
        Layout child = node_layout;
        const size_t removed_type = child[blocker].type;
        child.erase(child.begin() + static_cast<ptrdiff_t>(blocker));
        const Key remaining_key = model.key(child);
        // Execute the direct one-part move for the top-ranked blocker.
        // Further blockers are still registered as remove edges and get
        // their own target producer, but do not flood the queue with
        // thousands of move/neighbor tasks.
        if (blocker_position == 0 &&
            move_tasks_scheduled.load(memory_order_relaxed) < max_move_tasks_per_run) {
            schedule_move(node, blocker, target, true);
        }
        if (blocker_position == 0 &&
            neighbor_scan_count.load(memory_order_relaxed) < max_neighbor_tasks_per_run) {
            schedule_neighbor_scan(node, remaining_key, removed_type, target, true);
        }
        if (event_log.enabled) {
            ostringstream j;
            j << "{\"t\":" << fixed << setprecision(6) << elapsed_seconds() << ",\"event\":\"blocker_remove\""
              << ",\"node_id\":" << node->id << ",\"parent_parts\":" << node->part_count()
              << ",\"target_type\":" << graph_type_json(target)
              << ",\"target_type_index\":" << static_cast<long long>(target)
              << ",\"removed_type\":" << graph_type_json(removed_type)
              << ",\"removed_type_index\":" << static_cast<long long>(removed_type)
              << ",\"blocker_position\":" << blocker_position
              << ",\"blocker_count\":" << producer->blockers.size() << "}";
            event_log.log(j.str());
        }
        auto [child_node, inserted] =
            register_node(move(child), "remove", node, removed_type, removed_type, target, true, nullptr);
        if (inserted) {
            {
                lock_guard lock(child_node->mu);
                child_node->freed_space = true;
            }
            {
                lock_guard lock(node->mu);
                ++node->blocker_children_created;
            }
            blocker_children_created.fetch_add(1, memory_order_relaxed);
            // Direct continuation of the target cavity: try to place the
            // missing target while the released blocker is still absent.
            schedule_add_type(child_node, target, true);
            ++processed;
        } else if (!child_node) {
            duplicate_edges.fetch_add(1, memory_order_relaxed);
        }
        if (processed >= 4)
            break;
    }
    if (producer->next_blocker < producer->blockers.size()) {
        if (Clock::now() >= deadline || stop.load(memory_order_relaxed)) {
            lock_guard lock(node->mu);
            node->blocker_queued_by_type.erase(target);
            node->blocker_unfinished_by_type.insert(target);
            node->producers.erase(producer_key);
            unfinished_rearrangements.fetch_add(1, memory_order_relaxed);
            return;
        }
        if (!submit_task(move(task), false)) {
            lock_guard lock(node->mu);
            node->blocker_queued_by_type.erase(target);
            node->blocker_unfinished_by_type.insert(target);
            node->producers.erase(producer_key);
            unfinished_rearrangements.fetch_add(1, memory_order_relaxed);
        } else {
            truncated_tasks.fetch_add(1, memory_order_relaxed);
        }
        return;
    }
    bool no_children = false;
    {
        lock_guard lock(node->mu);
        node->blocker_queued_by_type.erase(target);
        node->blocker_complete_by_type.insert(target);
        node->producers.erase(producer_key);
        no_children = node->blocker_children_created == 0;
    }
    if (no_children)
        blocker_scans_no_children.fetch_add(1, memory_order_relaxed);
}

bool LayoutGraphSearchState::promote_next_beam_pass(bool pass_improved) {

    if (!beam_enabled)
        return false;
    // Empty deferred frontier is a completed beam search regardless of the
    // current width.  Check it before the width cap so an exhausted search
    // is not mislabelled as width-limited.
    {
        lock_guard lock(beam_mu);
        bool has_deferred = false;
        for (auto& [depth, layer] : beam_layers)
            if (!layer.deferred.empty()) {
                has_deferred = true;
                break;
            }
        if (!has_deferred) {
            beam_frontier_exhausted.store(true, memory_order_relaxed);
            return false;
        }
    }
    const size_t current_k = beam_k.load(memory_order_relaxed);
    // If this pass improved the incumbent, keep the same K and spend it on
    // the next batch of deferred nodes.  Only a pass without improvement
    // widens K.  This follows the requested iterative-widening rule.
    size_t next_k = current_k;
    if (!pass_improved) {
        if (current_k >= beam_width_max) {
            beam_width_cap_hit.store(true, memory_order_relaxed);
            return false;
        }
        next_k = min(beam_width_max, current_k * beam_growth_factor);
        if (next_k <= current_k) {
            beam_width_cap_hit.store(true, memory_order_relaxed);
            return false;
        }
    }

    vector<shared_ptr<Node>> promoted;
    {
        lock_guard lock(beam_mu);
        beam_k.store(next_k, memory_order_relaxed);
        for (auto& [depth, layer] : beam_layers) {
            layer.admitted_this_pass = 0;
            sort(layer.deferred.begin(), layer.deferred.end(),
                 [&](const shared_ptr<Node>& a, const shared_ptr<Node>& b) {
                     return beam_node_score(a) < beam_node_score(b);
                 });
            vector<shared_ptr<Node>> keep;
            size_t take = 0;
            for (auto& node : layer.deferred) {
                if (!node || !layer.deferred_keys.contains(node.get()))
                    continue;
                if (take < next_k) {
                    layer.deferred_keys.erase(node.get());
                    layer.admitted.insert(node.get());
                    ++layer.admitted_this_pass;
                    promoted.push_back(node);
                    ++take;
                    beam_promoted_nodes.fetch_add(1, memory_order_relaxed);
                } else {
                    keep.push_back(node);
                }
            }
            layer.deferred = move(keep);
        }
    }
    if (promoted.empty()) {
        beam_frontier_exhausted.store(true, memory_order_relaxed);
        return false;
    }
    for (auto& node : promoted) {
        vector<size_t> targets;
        {
            lock_guard lock(node->mu);
            targets.assign(node->beam_pending_add_targets.begin(), node->beam_pending_add_targets.end());
            node->beam_pending_add_targets.clear();
        }
        if (node_over_height_limit(node)) {
            request_height_repair(node);
            continue;
        }
        for (size_t target : targets)
            schedule_add_type(node, target, false);
        // Retry the normal frontier as well; add_state/beam state make this
        // idempotent if a target was already scheduled.
        schedule_add(node);
    }
    beam_passes.fetch_add(1, memory_order_relaxed);
    return true;
}

size_t LayoutGraphSearchState::resume_node_retries(const shared_ptr<Node>& node) {

    if (!node)
        return 0;
    vector<RetryOp> ops;
    {
        lock_guard lock(node->mu);
        if (node->search_exhausted.load(memory_order_relaxed)) {
            node->retry_ops.clear();
            return 0;
        }
        if (node->obsolete.load(memory_order_relaxed))
            return 0;
        if (node_over_height_limit(node))
            return 0;
        ops.swap(node->retry_ops);
        for (const auto& op : ops) {
            if (op.kind == TaskKind::AddNext) {
                auto found = node->add_state.find(op.target_type);
                if (found != node->add_state.end() && found->second == 3)
                    found->second = 0;
            } else if (op.kind == TaskKind::BlockerScan) {
                node->blocker_unfinished_by_type.erase(op.target_type);
            } else if (op.kind == TaskKind::MoveOne) {
                uint64_t key = 1469598103934665603ULL;
                auto mix = [&](uint64_t value) {
                    key = (key ^ value) * 1099511628211ULL;
                    key ^= key >> 29;
                };
                mix(static_cast<uint64_t>(op.move_index));
                mix(static_cast<uint64_t>(op.target_type));
                mix(op.continuation_target == numeric_limits<size_t>::max() ? 0 : op.continuation_target + 1);
                auto found = node->move_state.find(key);
                if (found != node->move_state.end() && found->second == 3)
                    node->move_state.erase(found);
            } else if (op.kind == TaskKind::NeighborScan) {
                uint64_t key = op.neighbor_remaining.hash;
                auto mix = [&](uint64_t value) {
                    key = (key ^ value) * 1099511628211ULL;
                    key ^= key >> 29;
                };
                mix(static_cast<uint64_t>(op.neighbor_part_type));
                mix(static_cast<uint64_t>(op.target_type));
                auto found = node->neighbor_state.find(key);
                if (found != node->neighbor_state.end() && found->second == 3)
                    node->neighbor_state.erase(found);
            }
        }
    }
    size_t scheduled = 0;
    for (const auto& op : ops) {
        if (op.kind == TaskKind::AddNext) {
            schedule_add_type(node, op.target_type, op.force_boost);
            ++scheduled;
        } else if (op.kind == TaskKind::BlockerScan) {
            schedule_blocker_scan(node, op.target_type);
            ++scheduled;
        } else if (op.kind == TaskKind::MoveOne) {
            if (schedule_move(node, op.move_index, op.continuation_target, op.force_boost, op.repair_move))
                ++scheduled;
        } else if (op.kind == TaskKind::NeighborScan) {
            schedule_neighbor_scan(node, op.neighbor_remaining, op.neighbor_part_type, op.target_type,
                                   op.force_boost);
            ++scheduled;
        }
    }
    return scheduled;
}

Task LayoutGraphSearchState::make_task_from_op(const shared_ptr<Node>& node, const RetryOp& op) {

    Task task;
    task.node = node;
    task.kind = op.kind;
    task.target_type = op.target_type;
    task.move_index = op.move_index;
    task.continuation_target = op.continuation_target;
    task.force_boost = op.force_boost;
    task.repair_move = op.repair_move;
    if (op.kind == TaskKind::AddNext || op.kind == TaskKind::BlockerScan) {
        const ProducerKey key{op.kind, static_cast<uint64_t>(op.target_type), 0, 0};
        task.producer = get_producer(node, key);
    } else if (op.kind == TaskKind::MoveOne) {
        uint64_t key = 1469598103934665603ULL;
        auto mix = [&](uint64_t value) {
            key = (key ^ value) * 1099511628211ULL;
            key ^= key >> 29;
        };
        mix(static_cast<uint64_t>(op.move_index));
        mix(static_cast<uint64_t>(op.target_type));
        mix(op.continuation_target == numeric_limits<size_t>::max() ? 0 : op.continuation_target + 1);
        task.producer = get_producer(node, ProducerKey{TaskKind::MoveOne, key, 0, 0});
    } else if (op.kind == TaskKind::NeighborScan) {
        uint64_t key = op.neighbor_remaining.hash;
        auto mix = [&](uint64_t value) {
            key = (key ^ value) * 1099511628211ULL;
            key ^= key >> 29;
        };
        mix(static_cast<uint64_t>(op.neighbor_part_type));
        mix(static_cast<uint64_t>(op.target_type));
        task.producer = get_producer(node, ProducerKey{TaskKind::NeighborScan, key, 0, 0});
        task.producer->neighbor_remaining = op.neighbor_remaining;
        task.producer->neighbor_part_type = op.neighbor_part_type;
    }
    return task;
}

bool LayoutGraphSearchState::execute_task(Task task) {

    if (stop.load(memory_order_relaxed) || Clock::now() >= deadline)
        return false;
    if (cold_sweep_callback) {
        const uint64_t expansion = expanded.load(memory_order_relaxed);
        if ((expansion & 1023u) == 0)
            cold_sweep_callback();
    }
    NodeUseGuard active_node_use(task.node);
    if (task.node) {
        lock_guard lock(task.node->mu);
        if (task.node->cold_state) {
            task.node->cold_state = false;
            cold_state_thawed_nodes.fetch_add(1, memory_order_relaxed);
        }
    }
    if (task.node && task.node->search_exhausted.load(memory_order_relaxed)) {
        exhausted_tasks_skipped.fetch_add(1, memory_order_relaxed);
        return true;
    }
    if (hard_height_prune && task.node) {
        const bool over = task.node->obsolete.load(memory_order_relaxed) ||
                          mm2um(task.node->top_mm) >= height_limit_um.load(memory_order_relaxed);
        if (over) {
            task.node->obsolete.store(true, memory_order_relaxed);
            {
                lock_guard lock(task.node->mu);
                task.node->producers.clear();
                task.node->beam_pending_add_targets.clear();
            }
            obsolete_task_skip_count.fetch_add(1, memory_order_relaxed);
            return true;
        }
    }
    if (task.kind == TaskKind::AddNext && task.node) {
        lock_guard lock(task.node->mu);
        if (task.node->add_frontier_closed) {
            task.node->add_state.erase(task.target_type);
            task.node->producers.erase(
                ProducerKey{TaskKind::AddNext, static_cast<uint64_t>(task.target_type), 0, 0});
            add_tasks_skipped_closed.fetch_add(1, memory_order_relaxed);
            return true;
        }
    }
    expanded.fetch_add(1, memory_order_relaxed);
    if (memory_guard_mb > 0.0) {
        const uint64_t check = memory_checks.fetch_add(1, memory_order_relaxed);
        if ((check & 63) == 0) {
            const size_t rss_kb = process_resident_kb();
            if (rss_kb > 0 && static_cast<double>(rss_kb) > memory_guard_mb * 1024.0) {
                memory_guard_hit.store(true, memory_order_relaxed);
                resource_limit_hit.store(true, memory_order_relaxed);
                stop.store(true, memory_order_relaxed);
                if (event_log.enabled) {
                    ostringstream j;
                    j << "{\"t\":" << fixed << setprecision(6) << elapsed_seconds()
                      << ",\"event\":\"memory_guard\""
                      << ",\"rss_kb\":" << rss_kb << ",\"expanded\":" << expanded.load(memory_order_relaxed)
                      << ",\"registered_nodes\":" << registered_nodes.load(memory_order_relaxed)
                      << ",\"queue_tasks\":" << queue->size()
                      << ",\"live_tile_key_cnt\":" << g_live_tile_key_count.load(memory_order_relaxed)
                      << ",\"live_tile_key_bytes\":" << g_live_tile_key_bytes.load(memory_order_relaxed)
                      << "}";
                    event_log.log(j.str(), true);
                }
                frontier_notify_all();
                return false;
            }
        }
    }
    const shared_ptr<Node> task_node = task.node;
    if (task.kind == TaskKind::AddNext) {
        addnext_task_executions.fetch_add(1, memory_order_relaxed);
        process_add(move(task));
    } else if (task.kind == TaskKind::BlockerScan) {
        blocker_task_executions.fetch_add(1, memory_order_relaxed);
        process_blocker_scan(move(task));
    } else if (task.kind == TaskKind::MoveOne) {
        move_task_executions.fetch_add(1, memory_order_relaxed);
        process_move(move(task));
    } else {
        neighbor_task_executions.fetch_add(1, memory_order_relaxed);
        process_neighbor_scan(move(task));
    }
    // Task completion is the only point where all operation state for the
    // node is settled.  Re-check the tombstone conditions here so blocker
    // or move completions cannot leave an immutable node permanently
    // "unfinished" in the frontier.
    maybe_mark_search_exhausted(task_node);
    if (wall_escape_enabled && !internal_lns_enabled && (expanded.load(memory_order_relaxed) & 63ULL) == 0ULL)
        maybe_wall_escape();
    return !stop.load(memory_order_relaxed);
}

void LayoutGraphSearchState::node_frontier_worker(size_t) {

    try {
        const size_t local_budget =
            max<size_t>(1, graph_worker_local_task_budget > 0 ? graph_worker_local_task_budget : 64);
        while (!stop.load(memory_order_relaxed) && Clock::now() < deadline) {
            shared_ptr<Node> node;
            {
                auto lock = node_frontier->lock();
                while ((node_frontier->empty() || internal_direction_paused.load(memory_order_relaxed)) &&
                       !stop.load(memory_order_relaxed) && Clock::now() < deadline) {
                    node_frontier->wait_until(lock, deadline, [&] {
                        return stop.load(memory_order_relaxed) ||
                               (!internal_direction_paused.load(memory_order_relaxed) &&
                                !node_frontier->empty());
                    });
                }
                if (stop.load(memory_order_relaxed) || Clock::now() >= deadline)
                    break;
                if (internal_direction_paused.load(memory_order_relaxed))
                    continue;
                auto next = node_frontier->take_node_locked();
                if (!next)
                    continue;
                node = move(*next);
            }
            node_frontier_claims.fetch_add(1, memory_order_relaxed);
            size_t processed = 0;
            while (!stop.load(memory_order_relaxed) && Clock::now() < deadline && processed < local_budget) {
                if (internal_lns_enabled && internal_direction_paused.load(memory_order_relaxed))
                    break;
                RetryOp op;
                bool got = false;
                {
                    lock_guard lock(node->mu);
                    if (!node->retry_ops.empty()) {
                        op = move(node->retry_ops.back());
                        node->retry_ops.pop_back();
                        got = true;
                    }
                }
                if (!got)
                    break;
                Task task = make_task_from_op(node, op);
                if (!task.node)
                    continue;
                const bool keep = execute_task(move(task));
                ++processed;
                node_frontier_ops_processed.fetch_add(1, memory_order_relaxed);
                if (!keep)
                    break;
            }
            bool requeue = false;
            {
                lock_guard lock(node->mu);
                node->frontier_claimed.store(false, memory_order_relaxed);
                requeue = !node->retry_ops.empty() && !node->obsolete.load(memory_order_relaxed) &&
                          !stop.load(memory_order_relaxed);
            }
            node_frontier->finish_task();
            if (requeue) {
                node_frontier_requeues.fetch_add(1, memory_order_relaxed);
                node_frontier->push(node);
            }
        }
    } catch (...) {
        {
            lock_guard lock(state_mu);
            if (!worker_error)
                worker_error = current_exception();
        }
        stop.store(true, memory_order_relaxed);
        node_frontier->notify_all();
    }
}

void LayoutGraphSearchState::worker(size_t) {
    HydrationCache cache;
    if (use_node_frontier) {
        node_frontier_worker(0);
        return;
    }
    vector<Task> local_tasks;
    if (graph_worker_local_task_budget > 0)
        local_tasks.reserve(graph_worker_local_task_budget);
    bool batch_active = false;
    try {
        while (!stop.load(memory_order_relaxed) && Clock::now() < deadline) {
            Task task;
            shared_ptr<Node> retry_node;
            {
                auto lock = queue->lock();
                if (internal_lns_enabled) {
                    // Persistent worker pool: an empty queue is a quiet
                    // frontier, not process termination.  The internal
                    // direction scheduler may inject a new macro seed at
                    // any time without rebuilding the graph or workers.
                    while ((queue->empty() || internal_direction_paused.load(memory_order_relaxed)) &&
                           !stop.load(memory_order_relaxed) && Clock::now() < deadline) {
                        queue->wait_until(lock, deadline, [&] {
                            return stop.load(memory_order_relaxed) ||
                                   (!internal_direction_paused.load(memory_order_relaxed) && !queue->empty());
                        });
                    }
                    if (stop.load(memory_order_relaxed) || Clock::now() >= deadline)
                        break;
                    if (queue->prefer_retry_node_locked()) {
                        auto retry = queue->take_retry_node_locked();
                        if (!retry)
                            continue;
                        retry_node = move(*retry);
                        queue->start_task_locked();
                        batch_active = true;
                    } else {
                        auto next = queue->take();
                        if (next) {
                            task = move(*next);
                            queue->start_task_locked();
                            batch_active = true;
                        } else {
                            auto retry = queue->take_retry_node_locked();
                            if (!retry)
                                continue;
                            retry_node = move(*retry);
                            queue->start_task_locked();
                            batch_active = true;
                        }
                    }
                } else {
                    if (queue->empty() && queue->active() == 0)
                        break;
                    queue->wait_until(lock, deadline, [&] {
                        return stop.load(memory_order_relaxed) || !queue->empty() || queue->active() == 0;
                    });
                    if (stop.load(memory_order_relaxed) || Clock::now() >= deadline)
                        break;
                    if (queue->prefer_retry_node_locked()) {
                        auto retry = queue->take_retry_node_locked();
                        if (!retry)
                            continue;
                        retry_node = move(*retry);
                        queue->start_task_locked();
                        batch_active = true;
                    } else {
                        auto next = queue->take();
                        if (!next) {
                            auto retry = queue->take_retry_node_locked();
                            if (!retry) {
                                if (queue->active() == 0)
                                    break;
                                continue;
                            }
                            retry_node = move(*retry);
                            queue->start_task_locked();
                            batch_active = true;
                        } else {
                            task = move(*next);
                            queue->start_task_locked();
                            batch_active = true;
                        }
                    }
                }
            }

            // Node-level retry path: the node is still the graph's source
            // of truth.  Rebuild only the lightweight scheduled operations,
            // process the resulting same-node tasks locally, and release
            // the node claim.  Dropped task objects are therefore a memory
            // optimization, not a permanent pruning decision.
            if (retry_node) {
                retry_node_batches.fetch_add(1, memory_order_relaxed);
                local_tasks.clear();
                worker_local_node = retry_node.get();
                worker_local_task_buffer = &local_tasks;
                const size_t rescheduled = resume_node_retries(retry_node);
                retry_node_ops_rescheduled.fetch_add(rescheduled, memory_order_relaxed);
                const size_t retry_budget = graph_retry_node_task_budget;
                size_t local_processed = 0;
                bool keep_processing = true;
                while (keep_processing && !local_tasks.empty()) {
                    if (stop.load(memory_order_relaxed) || Clock::now() >= deadline)
                        break;
                    if (internal_lns_enabled && internal_direction_paused.load(memory_order_relaxed))
                        break;
                    if (local_processed >= retry_budget)
                        break;
                    Task next = move(local_tasks.back());
                    local_tasks.pop_back();
                    if (queue->depth_priority_enabled() && queue->should_defer_existing_task(next)) {
                        queue->defer_task(move(next));
                        continue;
                    }
                    keep_processing = execute_task(move(next));
                    ++local_processed;
                    worker_local_tasks_processed.fetch_add(1, memory_order_relaxed);
                }
                worker_local_task_buffer = nullptr;
                worker_local_node = nullptr;
                for (auto& pending_task : local_tasks) {
                    if (queue->push(move(pending_task), false))
                        worker_local_tasks_flushed.fetch_add(1, memory_order_relaxed);
                    else
                        worker_local_tasks_flush_failed.fetch_add(1, memory_order_relaxed);
                }
                local_tasks.clear();
                queue->finish_task();
                batch_active = false;
                continue;
            }

            if (queue->depth_priority_enabled() && queue->should_defer_existing_task(task)) {
                queue->defer_task(move(task));
                queue->finish_task();
                batch_active = false;
                continue;
            }

            if (graph_worker_local_task_budget == 0) {
                execute_task(move(task));
            } else {
                worker_local_batches.fetch_add(1, memory_order_relaxed);
                local_tasks.clear();
                worker_local_node = task.node.get();
                local_tasks.push_back(move(task));
                worker_local_task_buffer = &local_tasks;
                size_t local_processed = 0;
                bool keep_processing = true;
                while (keep_processing && !local_tasks.empty()) {
                    if (stop.load(memory_order_relaxed) || Clock::now() >= deadline)
                        break;
                    if (internal_lns_enabled && internal_direction_paused.load(memory_order_relaxed))
                        break;
                    if (local_processed >= graph_worker_local_task_budget) {
                        worker_local_budget_exhausted.fetch_add(1, memory_order_relaxed);
                        break;
                    }
                    Task next = move(local_tasks.back());
                    local_tasks.pop_back();
                    if (queue->depth_priority_enabled() && queue->should_defer_existing_task(next)) {
                        queue->defer_task(move(next));
                        continue;
                    }
                    keep_processing = execute_task(move(next));
                    ++local_processed;
                    worker_local_tasks_processed.fetch_add(1, memory_order_relaxed);
                }
                worker_local_task_buffer = nullptr;
                worker_local_node = nullptr;
                // Never keep pending work private while returning the
                // queue slot; flush it back to the shared frontier.
                for (auto& pending_task : local_tasks) {
                    if (queue->push(move(pending_task), false))
                        worker_local_tasks_flushed.fetch_add(1, memory_order_relaxed);
                    else
                        worker_local_tasks_flush_failed.fetch_add(1, memory_order_relaxed);
                }
                local_tasks.clear();
            }
            queue->finish_task();
            batch_active = false;
            if (stop.load(memory_order_relaxed) || Clock::now() >= deadline)
                break;
        }
    } catch (...) {
        worker_local_task_buffer = nullptr;
        worker_local_node = nullptr;
        {
            lock_guard lock(state_mu);
            if (!worker_error)
                worker_error = current_exception();
        }
        stop.store(true, memory_order_relaxed);
        frontier_notify_all();
        if (batch_active)
            queue->finish_task();
    }
}

void LayoutGraphSearchState::maybe_cold_state_sweep() {

    if (!cold_state_enabled)
        return;
    const size_t total_nodes = registered_nodes.load(memory_order_relaxed);
    if (total_nodes < cold_state_start_nodes)
        return;
    const size_t last_total = cold_state_last_sweep_nodes.load(memory_order_relaxed);
    if (total_nodes >= last_total && total_nodes - last_total < cold_state_interval_nodes)
        return;
    bool expected = false;
    if (!cold_state_sweep_running.compare_exchange_strong(expected, true, memory_order_relaxed,
                                                          memory_order_relaxed))
        return;
    vector<shared_ptr<Node>> nodes;
    {
        lock_guard lock(index_mu);
        nodes.reserve(index->size());
        index->for_each_node([&](const shared_ptr<Node>& node) {
            if (node)
                nodes.push_back(node);
        });
    }
    size_t released_nodes = 0;
    uint64_t released_bytes = 0;
    const bool validate_cold = getenv("PACKER_COLD_STATE_VALIDATE") != nullptr;
    for (const auto& node : nodes) {
        if (!node)
            continue;
        if (node->active_uses.load(memory_order_relaxed) != 0)
            continue;
        if (node->frontier_queued.load(memory_order_relaxed) ||
            node->frontier_claimed.load(memory_order_relaxed))
            continue;
        lock_guard lock(node->mu);
        if (node->cold_state)
            continue;
        if (node->compact_payload_released || node->compact_layout.empty())
            continue;

        // Release only if every tile can be rebuilt bit-exactly from the
        // preserved profile pose and source form.  This release-time check
        // is not gated by PACKER_COLD_STATE_VALIDATE, because correctness
        // must not depend on a debug environment variable.  Tiles without
        // a profile pose, invalid form pointers, missing geometry, or a
        // reconstruction mismatch keep the node hot.
        bool profile_reconstructable = node->cold_model != nullptr;
        for (size_t i = 0; profile_reconstructable && i < node->compact_layout.tiles.size(); ++i) {
            profile_reconstructable =
                cold_geometry_reconstructs_exactly(node->compact_layout.tiles[i], *node->cold_model);
        }
        if (!profile_reconstructable) {
            cold_state_reconstruction_skips.fetch_add(1, memory_order_relaxed);
            continue;
        }

        // Keep the operation maps, retry intents and producer cursors
        // exactly as they were.  They are semantic continuation state, not
        // a cache: clearing them would make a thawed node look less
        // expanded and change the frontier.
        vector<CompactTile> expected_compact;
        if (validate_cold)
            expected_compact = node->compact_layout.tiles;

        auto cold = make_shared<vector<ColdTile>>(make_cold_tiles(node->compact_layout));
        const uint64_t compact_bytes =
            static_cast<uint64_t>(node->compact_layout.tiles.capacity()) * sizeof(CompactTile);
        const uint64_t cold_bytes = static_cast<uint64_t>(cold->capacity()) * sizeof(ColdTile);
        node->cold_tiles = move(cold);
        node->compact_layout = CompactLayout{};
        node->compact_payload_released = true;
        node->cold_state = true;

        if (validate_cold) {
            cold_state_validation_checks.fetch_add(1, memory_order_relaxed);
            const Layout hydrated = node->layout_uncached();
            bool mismatch = hydrated.size() != expected_compact.size();
            for (size_t i = 0; !mismatch && i < expected_compact.size(); ++i) {
                if (!cold_tile_matches_compact(hydrated[i], expected_compact[i])) {
                    mismatch = true;
                    break;
                }
                // For profile-generated tiles the reconstruction recipe
                // is exact, including ring order.  Verify the polygon
                // itself, not merely the canonical key.
                const Tile expected = compact_tile_materialize(expected_compact[i]);
                if (expected.has_profile_pose &&
                    !tile_poly_exactly_equal(hydrated[i].poly(), expected.poly()))
                    mismatch = true;
            }
            if (mismatch)
                cold_state_validation_failures.fetch_add(1, memory_order_relaxed);
        }
        ++released_nodes;
        released_bytes += compact_bytes > cold_bytes ? compact_bytes - cold_bytes : 0;
    }
    cold_state_sweeps.fetch_add(1, memory_order_relaxed);
    cold_state_nodes.fetch_add(released_nodes, memory_order_relaxed);
    cold_state_estimated_bytes_released.fetch_add(released_bytes, memory_order_relaxed);
    cold_state_last_sweep_nodes.store(total_nodes, memory_order_relaxed);
    cold_state_sweep_running.store(false, memory_order_relaxed);
}

void LayoutGraphSearchState::run_worker_wave() {

    maybe_cold_state_sweep();
    vector<jthread> workers;
    for (int i = 0; i < max(1, threads); ++i)
        workers.emplace_back([&] { worker(0); });
    for (auto& thread : workers)
        thread.join();
    if (worker_error)
        rethrow_exception(worker_error);
}

void LayoutGraphSearchState::note_contact_overlay(const shared_ptr<const ContactGraphOverlay>& graph) {

    for (auto current = graph; current; current = current->base) {
        if (!diag_contact_graph_overlays.insert(current.get()).second)
            break;
        diag_contact_graph_overlay_depth_max =
            max<size_t>(diag_contact_graph_overlay_depth_max, current->depth);
        diag_contact_graph_bytes += sizeof(ContactGraphOverlay);
        diag_contact_graph_bytes += current->added_edges.capacity() * sizeof(uint32_t);
        diag_contact_graph_bytes += current->removed_edges.capacity() * sizeof(uint32_t);
        for (uint32_t edge_id : current->added_edges)
            diag_contact_edge_ids.insert(edge_id);
        for (uint32_t edge_id : current->removed_edges)
            diag_contact_edge_ids.insert(edge_id);
    }
}
} // namespace layout_graph_detail
} // namespace face_tiling
