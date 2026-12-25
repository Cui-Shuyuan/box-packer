#pragma once

// layout_graph_search_utils.hpp - included inside the face_tiling namespace context.
// Validation, blocker lookup and drop-and-validate helpers.
namespace layout_graph_detail {
static vector<int> remaining_counts(const Model& model, const Layout& layout) {
    vector<int> remaining(model.input.parts.size());
    for (size_t t = 0; t < remaining.size(); ++t)
        remaining[t] = model.input.parts[t].quantity;
    for (const auto& tile : layout)
        if (tile.type < remaining.size())
            --remaining[tile.type];
    return remaining;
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

static size_t type_slot(const Model& model, size_t type) {
    if (type < model.part_priority.size()) {
        const size_t slot = model.part_priority[type];
        if (slot < model.lazy_type_order.size() && model.lazy_type_order[slot] == type)
            return slot;
    }
    const auto found = find(model.lazy_type_order.begin(), model.lazy_type_order.end(), type);
    return found == model.lazy_type_order.end() ? type
                                                : static_cast<size_t>(found - model.lazy_type_order.begin());
}

static bool inventory_ok(const Model& model, const Layout& layout) {
    auto remaining = remaining_counts(model, layout);
    return all_of(remaining.begin(), remaining.end(), [](int count) { return count >= 0; });
}

static bool inventory_complete(const Model& model, const Layout& layout) {
    auto remaining = remaining_counts(model, layout);
    return all_of(remaining.begin(), remaining.end(), [](int count) { return count == 0; });
}

// Floating search-node validity: inventory, bounds, allowed extrusion and
// collision only.  Support is intentionally not consulted here.
static bool validate_floating_layout(const Model& model, const Layout& layout) {
    if (!inventory_ok(model, layout))
        return false;
    Layout prior;
    prior.reserve(layout.size() > 0 ? layout.size() - 1 : 0);
    for (size_t i = 0; i < layout.size(); ++i) {
        prior.clear();
        for (size_t j = 0; j < layout.size(); ++j)
            if (i != j)
                prior.push_back(layout[j]);
        if (!model.fits(layout[i], prior, true, nullptr, nullptr, true))
            return false;
    }
    return true;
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

static bool same_spatial_pose(const Tile& a, const Tile& b) {
    return a.type == b.type && tile_pose_version(a) == tile_pose_version(b);
}

// Enumerate coarse axis-aligned target windows for a box target and return
// their conservative inner-rectangle blocker sets.  Only unique sets with at
// most two blockers are kept; this is a bounded blocker-discovery pass, not a
// placement generator.  Exact placement is still validated by fits() and by
// the AABB fallback pose generator.
struct BoxLike {
    double lo_x, lo_y, hi_x, hi_y, z, top;
};

static vector<set<size_t>> box_target_blocker_sets(const Model& model, const Layout& layout,
                                                   size_t target_type,
                                                   chrono::steady_clock::time_point deadline) {
    vector<set<size_t>> out;
    if (target_type >= model.shapes.size())
        return out;
    struct Cover {
        double z, top;
        array<double, 4> rect;
        size_t owner;
    };
    vector<Cover> covers;
    vector<BoxLike> owners;
    for (size_t i = 0; i < layout.size(); ++i) {
        for (const auto& rect : model.tile_lookahead_rectangles(layout[i]))
            covers.push_back({layout[i].z, layout[i].top(), rect, i});
        owners.push_back(
            {layout[i].lo.x, layout[i].lo.y, layout[i].hi.x, layout[i].hi.y, layout[i].z, layout[i].top()});
    }
    set<set<size_t>> unique_sets;
    size_t checks = 0;
    for (size_t fi = 0; fi < model.shapes[target_type].size(); ++fi) {
        const auto& form = model.shapes[target_type][fi];
        if (!model.height_ok(form.height))
            continue;
        double lox = form.poly.outer.front().x, hix = lox, loy = form.poly.outer.front().y, hiy = loy;
        for (const Vec2 p : form.poly.outer) {
            lox = min(lox, p.x);
            hix = max(hix, p.x);
            loy = min(loy, p.y);
            hiy = max(hiy, p.y);
        }
        const double base_w = hix - lox, base_d = hiy - loy;
        for (int yaw = 0; yaw < 2; ++yaw) {
            const double w = yaw ? base_d : base_w, d = yaw ? base_w : base_d;
            if (w <= graph_epsilon || d <= graph_epsilon || w > model.width + graph_epsilon ||
                d > model.depth + graph_epsilon)
                continue;
            vector<double> zs{0.};
            for (const auto& tile : layout)
                for (const double z : {tile.z, tile.top(), tile.z - form.height, tile.top() - form.height})
                    if (z >= -graph_epsilon && z + form.height <= model.input.zmax + graph_epsilon)
                        zs.push_back(clamp(z, 0., max(0., model.input.zmax - form.height)));
            sort(zs.begin(), zs.end());
            zs.erase(
                unique(zs.begin(), zs.end(), [](double a, double b) { return abs(a - b) <= graph_epsilon; }),
                zs.end());
            for (const double z : zs) {
                if ((checks++ & 31) == 0 && chrono::steady_clock::now() >= deadline)
                    return out;
                vector<const Cover*> active;
                for (const auto& cover : covers)
                    if (min(z + form.height, cover.top) - max(z, cover.z) > graph_epsilon)
                        active.push_back(&cover);
                set<pair<double, double>> positions;
                const double xmax = max(0., model.width - w), ymax = max(0., model.depth - d);
                positions.insert({0., 0.});
                positions.insert({0., ymax});
                positions.insert({xmax, 0.});
                positions.insert({xmax, ymax});
                // Anchor the target rectangle around each actual obstacle
                // boundary.  This keeps the pass bounded to O(parts*z) while
                // still exposing the shared target/relocation blockers.
                for (const auto& o : owners) {
                    array<pair<double, double>, 4> anchors{{{o.lo_x - w, o.lo_y},
                                                            {o.hi_x, o.lo_y},
                                                            {o.lo_x, o.hi_y - d},
                                                            {o.hi_x - w, o.hi_y - d}}};
                    for (const auto [raw_x, raw_y] : anchors)
                        positions.insert({clamp(raw_x, 0., xmax), clamp(raw_y, 0., ymax)});
                }
                for (const auto [x, y] : positions) {
                    set<size_t> blockers;
                    for (const auto* cover : active) {
                        const auto& b = cover->rect;
                        if (min(x + w, b[2]) - max(x, b[0]) > graph_epsilon &&
                            min(y + d, b[3]) - max(y, b[1]) > graph_epsilon)
                            blockers.insert(cover->owner);
                    }
                    if (blockers.size() <= 2)
                        unique_sets.insert(move(blockers));
                }
            }
        }
    }
    out.assign(unique_sets.begin(), unique_sets.end());
    sort(out.begin(), out.end(), [](const auto& a, const auto& b) {
        if (a.size() != b.size())
            return a.size() < b.size();
        return a < b;
    });
    return out;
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
                for (const auto [raw_x, raw_y] : anchors) {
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

static optional<vector<LayoutGraphNodeEvent>> ancestor_chain(const shared_ptr<Node>& selected,
                                                             size_t max_events) {
    if (!selected)
        return nullopt;
    vector<LayoutGraphNodeEvent> chain;
    auto current = selected;
    while (current && chain.size() < max_events) {
        LayoutGraphNodeEvent event;
        event.id = current->id;
        event.parent_id = current->parent ? current->parent->id : numeric_limits<size_t>::max();
        event.operation = current->discovery_operation;
        event.target_type = current->target_type;
        event.parts = current->part_count();
        event.layout = current->layout();
        chain.push_back(move(event));
        current = current->parent;
    }
    reverse(chain.begin(), chain.end());
    return chain;
}
} // namespace layout_graph_detail
