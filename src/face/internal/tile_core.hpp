#pragma once

// tile_core.hpp - included inside the face_tiling namespace context.
// Tile identity, contact graph overlays and core tile types.
inline vector<Vec2> convex_hull_vertices(const vector<Vec2>& input) {
    vector<Vec2> points = input;
    sort(points.begin(), points.end(), [](Vec2 a, Vec2 b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
    points.erase(
        unique(points.begin(), points.end(), [](Vec2 a, Vec2 b) { return a.x == b.x && a.y == b.y; }),
        points.end());
    if (points.size() < 3)
        return input;
    const auto add = [](vector<Vec2>& chain, Vec2 p) {
        while (chain.size() >= 2) {
            const Vec2 a = chain[chain.size() - 2], b = chain.back();
            const long double left =
                (static_cast<long double>(b.x) - a.x) * (static_cast<long double>(p.y) - a.y);
            const long double right =
                (static_cast<long double>(b.y) - a.y) * (static_cast<long double>(p.x) - a.x);
            const long double roundoff =
                8.L * numeric_limits<long double>::epsilon() * (abs(left) + abs(right));
            if (left - right >= -roundoff)
                break;
            chain.pop_back();
        }
        chain.push_back(p);
    };
    vector<Vec2> lower, upper;
    for (const auto p : points)
        add(lower, p);
    for (auto it = points.rbegin(); it != points.rend(); ++it)
        add(upper, *it);
    lower.pop_back();
    upper.pop_back();
    lower.insert(lower.end(), upper.begin(), upper.end());
    return lower.size() < input.size() ? lower : input;
}

using TileKey = vector<int64_t>;
inline atomic<long long> g_live_tile_key_bytes{0};
inline atomic<long long> g_live_tile_key_count{0};
struct HashedTileKey {
    TileKey values;
    uint64_t hash = 1469598103934665603ULL;
    explicit HashedTileKey(TileKey key) : values(move(key)) {
        for (int64_t value : values)
            hash = (hash ^ static_cast<uint64_t>(value)) * 1099511628211ULL;
        g_live_tile_key_bytes.fetch_add(
            static_cast<long long>(sizeof(HashedTileKey) + values.capacity() * sizeof(int64_t)),
            memory_order_relaxed);
        g_live_tile_key_count.fetch_add(1, memory_order_relaxed);
    }
    ~HashedTileKey() {
        g_live_tile_key_bytes.fetch_sub(
            static_cast<long long>(sizeof(HashedTileKey) + values.capacity() * sizeof(int64_t)),
            memory_order_relaxed);
        g_live_tile_key_count.fetch_sub(1, memory_order_relaxed);
    }
};
using SharedTileKey = shared_ptr<const HashedTileKey>;

// Owner indices that a candidate's contact equations or bottom support
// actually depend on. Owner index = position in the parent Layout; walls and
// floor are omitted. This is intentionally coarser than primitive IDs: moving
// a piece invalidates all candidates that depend on any feature of that piece.
struct ContactEdgeProvenance {
    uint16_t owner = numeric_limits<uint16_t>::max();
    uint32_t feature_id = 0;
    int64_t gap_um = 0;
    uint8_t kind = 0;
    bool operator==(const ContactEdgeProvenance& other) const {
        return owner == other.owner && feature_id == other.feature_id && gap_um == other.gap_um &&
               kind == other.kind;
    }
};

struct CandidateDependencies {
    vector<uint16_t> contact_owners;
    vector<uint16_t> support_owners;
    // Candidate-local provenance is collected while generating a pose.  It is
    // interned into contact_edge_ids only when the candidate becomes a real
    // graph node, so discarded candidates do not pollute the global table.
    vector<ContactEdgeProvenance> pending_edges;
    vector<uint32_t> contact_edge_ids;
    struct Version {
        uint16_t owner = 0;
        uint64_t pose_hash = 0;
        bool operator<(const Version& other) const {
            return owner < other.owner || (owner == other.owner && pose_hash < other.pose_hash);
        }
        bool operator==(const Version& other) const {
            return owner == other.owner && pose_hash == other.pose_hash;
        }
    };
    // Sorted unique (prior owner index, pose hash) pairs. A cached candidate is
    // valid only when every current dependency owner still has this pose.
    vector<Version> dep_versions;
};

// Stable contact endpoint identity.  Endpoint hashes are derived from the
// Tile's canonical type/pose content, never from its position in a Layout.
// Container/floor contacts use a sentinel endpoint with type==UINT16_MAX.
struct ContactEndpointId {
    uint16_t type = numeric_limits<uint16_t>::max();
    uint64_t pose_hash = 0;
    bool operator==(const ContactEndpointId& other) const {
        return type == other.type && pose_hash == other.pose_hash;
    }
};
struct ContactEndpointIdHash {
    size_t operator()(const ContactEndpointId& endpoint) const {
        uint64_t h = static_cast<uint64_t>(endpoint.type);
        h ^= endpoint.pose_hash + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
        h ^= h >> 33;
        h *= 0xff51afd7ed558ccdULL;
        h ^= h >> 33;
        return static_cast<size_t>(h);
    }
};
inline bool contact_endpoint_less(const ContactEndpointId& a, const ContactEndpointId& b) {
    return a.type != b.type ? a.type < b.type : a.pose_hash < b.pose_hash;
}
inline ContactEndpointId container_contact_endpoint() {
    return ContactEndpointId{};
}

// Persistent edge form.  Candidate generation still records the local target
// owner index; registration resolves both ends into stable endpoint ids before
// interning.  Thus remove/move can filter incident edges without an owner-index
// remap, and the same final layout has a path-independent edge set.
struct ResolvedContactEdgeProvenance {
    ContactEndpointId source;
    ContactEndpointId target;
    uint32_t feature_id = 0;
    int64_t gap_um = 0;
    uint8_t kind = 0;
    bool operator==(const ResolvedContactEdgeProvenance& other) const {
        return source == other.source && target == other.target && feature_id == other.feature_id &&
               gap_um == other.gap_um && kind == other.kind;
    }
};
struct ResolvedContactEdgeProvenanceHash {
    size_t operator()(const ResolvedContactEdgeProvenance& e) const {
        uint64_t h = static_cast<uint64_t>(e.source.type);
        auto mix = [&](uint64_t value) {
            h ^= value + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
            h ^= h >> 33;
            h *= 0xff51afd7ed558ccdULL;
            h ^= h >> 33;
        };
        mix(e.source.pose_hash);
        mix(static_cast<uint64_t>(e.target.type));
        mix(e.target.pose_hash);
        mix(static_cast<uint64_t>(e.feature_id));
        mix(static_cast<uint64_t>(e.gap_um));
        mix(static_cast<uint64_t>(e.kind));
        return static_cast<size_t>(h);
    }
};
struct ContactEdgeRegistryState {
    mutex mu;
    unordered_map<ResolvedContactEdgeProvenance, uint32_t, ResolvedContactEdgeProvenanceHash> ids;
    vector<ResolvedContactEdgeProvenance> records;
};
inline ContactEdgeRegistryState& contact_edge_registry() {
    static ContactEdgeRegistryState state;
    return state;
}
inline uint32_t intern_resolved_contact_edge(const ResolvedContactEdgeProvenance& edge) {
    auto& registry = contact_edge_registry();
    lock_guard lock(registry.mu);
    auto found = registry.ids.find(edge);
    if (found != registry.ids.end())
        return found->second;
    const uint32_t id = static_cast<uint32_t>(registry.records.size());
    registry.records.push_back(edge);
    registry.ids.emplace(edge, id);
    return id;
}
inline size_t contact_edge_provenance_registry_size() {
    auto& registry = contact_edge_registry();
    lock_guard lock(registry.mu);
    return registry.records.size();
}
inline vector<ResolvedContactEdgeProvenance> contact_edge_provenance_snapshot() {
    auto& registry = contact_edge_registry();
    lock_guard lock(registry.mu);
    return registry.records;
}
inline optional<ResolvedContactEdgeProvenance> contact_edge_provenance_lookup(uint32_t id) {
    auto& registry = contact_edge_registry();
    lock_guard lock(registry.mu);
    if (id >= registry.records.size())
        return nullopt;
    return registry.records[id];
}
inline void add_pending_contact_edge(CandidateDependencies& dependencies, const ContactEdgeProvenance& edge) {
    if (dependencies.pending_edges.size() >= 64)
        return;
    for (const auto& old : dependencies.pending_edges)
        if (old == edge)
            return;
    dependencies.pending_edges.push_back(edge);
}

// Persistent node-level contact graph.  A node owns one immutable overlay.
// added_edges/removed_edges are exact deltas over base; edge_set_hash is an
// order-independent hash of the effective edge-id set and intentionally does
// not include parent/path identity.
struct ContactGraphOverlay {
    shared_ptr<const ContactGraphOverlay> base;
    vector<uint32_t> added_edges;
    vector<uint32_t> removed_edges;
    uint64_t edge_refs = 0;
    uint64_t edge_set_hash = 1469598103934665603ULL;
    uint32_t depth = 0;
};
inline uint64_t contact_graph_edge_hash(uint32_t id) {
    uint64_t x = static_cast<uint64_t>(id) + 0x9e3779b97f4a7c15ULL;
    x ^= x >> 30;
    x *= 0xbf58476d1ce4e5b9ULL;
    x ^= x >> 27;
    x *= 0x94d049bb133111ebULL;
    x ^= x >> 31;
    return x;
}
inline shared_ptr<const ContactGraphOverlay>
make_contact_graph_overlay(shared_ptr<const ContactGraphOverlay> base, vector<uint32_t> added_edges,
                           vector<uint32_t> removed_edges = {}) {
    sort(added_edges.begin(), added_edges.end());
    added_edges.erase(unique(added_edges.begin(), added_edges.end()), added_edges.end());
    sort(removed_edges.begin(), removed_edges.end());
    removed_edges.erase(unique(removed_edges.begin(), removed_edges.end()), removed_edges.end());
    auto overlay = make_shared<ContactGraphOverlay>();
    overlay->base = move(base);
    overlay->added_edges = move(added_edges);
    overlay->removed_edges = move(removed_edges);
    const uint64_t base_refs = overlay->base ? overlay->base->edge_refs : 0;
    overlay->edge_refs = base_refs + overlay->added_edges.size();
    overlay->edge_refs = overlay->edge_refs > overlay->removed_edges.size()
                             ? overlay->edge_refs - overlay->removed_edges.size()
                             : 0;
    overlay->depth = overlay->base ? overlay->base->depth + 1 : 1;
    uint64_t edge_hash = overlay->base ? overlay->base->edge_set_hash : 1469598103934665603ULL;
    for (uint32_t id : overlay->added_edges)
        edge_hash += contact_graph_edge_hash(id);
    for (uint32_t id : overlay->removed_edges)
        edge_hash -= contact_graph_edge_hash(id);
    overlay->edge_set_hash = edge_hash;
    return overlay;
}
inline vector<uint32_t> materialize_contact_graph(const shared_ptr<const ContactGraphOverlay>& graph) {
    vector<const ContactGraphOverlay*> chain;
    for (auto current = graph; current; current = current->base)
        chain.push_back(current.get());
    reverse(chain.begin(), chain.end());
    vector<uint32_t> edges;
    for (const auto* overlay : chain) {
        edges.insert(edges.end(), overlay->added_edges.begin(), overlay->added_edges.end());
        for (uint32_t removed : overlay->removed_edges)
            edges.erase(remove(edges.begin(), edges.end(), removed), edges.end());
    }
    sort(edges.begin(), edges.end());
    edges.erase(unique(edges.begin(), edges.end()), edges.end());
    return edges;
}
inline void append_unique_contact_edges(vector<uint32_t>& dst, const vector<uint32_t>& src) {
    dst.insert(dst.end(), src.begin(), src.end());
    sort(dst.begin(), dst.end());
    dst.erase(unique(dst.begin(), dst.end()), dst.end());
}
