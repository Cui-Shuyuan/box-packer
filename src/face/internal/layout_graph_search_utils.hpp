#pragma once

// layout_graph_search_utils.hpp - included inside the face_tiling namespace context.
// Shared validation, blocker lookup and ancestry helpers.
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

static bool inventory_ok(const Model& model, const Layout& layout) {
    auto remaining = remaining_counts(model, layout);
    return all_of(remaining.begin(), remaining.end(), [](int count) { return count >= 0; });
}

// Floating search-node validity: inventory, bounds, allowed extrusion and
// collision only.  Support is intentionally not consulted here.
static inline bool validate_floating_layout(const Model& model, const Layout& layout) {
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

// Enumerate coarse axis-aligned target windows for a box target and return
// their conservative inner-rectangle blocker sets.  Only unique sets with at
// most two blockers are kept; this is a bounded blocker-discovery pass, not a
// placement generator.  Exact placement is still validated by fits() and by
// the AABB fallback pose generator.
struct BoxLike {
    double lo_x, lo_y, hi_x, hi_y, z, top;
};

static inline vector<set<size_t>> box_target_blocker_sets(const Model& model, const Layout& layout,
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
                    for (const auto& [raw_x, raw_y] : anchors)
                        positions.insert({clamp(raw_x, 0., xmax), clamp(raw_y, 0., ymax)});
                }
                for (const auto& [x, y] : positions) {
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

static inline optional<vector<LayoutGraphNodeEvent>> ancestor_chain(const shared_ptr<Node>& selected,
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
