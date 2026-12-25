#pragma once

// layout_graph_helpers.hpp - included inside the face_tiling namespace context.
// Common compact keys, memory estimators and producer types.
namespace layout_graph_detail {

using Clock = chrono::steady_clock;
static constexpr double graph_epsilon = 1e-7;

static string graph_log_json_string(const string& input) {
    string out;
    out.reserve(input.size() + 8);
    for (char c : input) {
        switch (c) {
            case '\\':
                out += "\\\\";
                break;
            case '"':
                out += "\\\"";
                break;
            case '\n':
                out += "\\n";
                break;
            case '\r':
                out += "\\r";
                break;
            case '\t':
                out += "\\t";
                break;
            default:
                out += c;
                break;
        }
    }
    return out;
}

// Optional streaming event log for diagnosing graph growth.  It never stores
// events in memory; each line is written under a mutex and periodically
// flushed so the file is usable even if the run later hits the memory guard.
struct GraphEventLogger {
    mutex mu;
    ofstream out;
    bool enabled = false;
    uint64_t lines = 0;
    GraphEventLogger() {
        const char* path = getenv("PACKER_LAYOUT_EVENT_LOG");
        if (path && *path) {
            out.open(path, ios::out | ios::trunc);
            enabled = out.good();
        }
    }
    ~GraphEventLogger() {
        if (out) {
            lock_guard lock(mu);
            out.flush();
        }
    }
    void log(const string& line, bool force_flush = false) {
        if (!enabled)
            return;
        lock_guard lock(mu);
        out << line << '\n';
        ++lines;
        if (force_flush || (lines & 511ULL) == 0)
            out.flush();
    }
};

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

enum class TaskKind { AddNext, BlockerScan, MoveOne, NeighborScan };
enum class AddDeadReason : uint8_t { None = 0, NoCandidates = 1, HeightBlocked = 2, FitOrDuplicateOnly = 3 };

// Lightweight node-local record of work that was deferred/dropped from the
// operation queue.  It contains no producer and no candidate vector; the node
// remains the source of truth and can regenerate the work when revisited.
struct RetryOp {
    TaskKind kind = TaskKind::AddNext;
    size_t target_type = numeric_limits<size_t>::max();
    size_t move_index = numeric_limits<size_t>::max();
    size_t continuation_target = numeric_limits<size_t>::max();
    size_t neighbor_part_type = numeric_limits<size_t>::max();
    Key neighbor_remaining;
    bool force_boost = false;
    bool repair_move = false;
};

// Compact representation for a suspended candidate batch.  Candidate
// geometry is derivable exactly from the source form and the stored profile
// pose; z/origin/dependencies/contact scores are retained because they are not
// recoverable from neighbours or current graph topology.  Only batches that
// are not processed immediately are converted.
struct CompactPendingCandidate {
    uint16_t type = numeric_limits<uint16_t>::max();
    uint16_t profile_form_index = 0;
    int16_t preferred_side_contacts = 0;
    uint8_t flags = 0; // bit 0: has_profile_pose, bit 1: third_gap
    SharedTileKey key;
    shared_ptr<const CandidateDependencies> dependencies;
    double z = 0.;
    double profile_c = 1., profile_s = 0.;
    double profile_origin_x = 0., profile_origin_y = 0.;
    double third_gap = numeric_limits<double>::quiet_NaN();
    double side_overlap_score = 0.;
};

// Shared producer state: one instance per (node, operation). Work items carry
// only a reference to it, never a private copy of the cursor/caches.
struct Producer {
    PlacementCursor cursor;
    bool cursor_initialized = false;
    vector<Tile> pending_candidates;
    vector<CompactPendingCandidate> pending_candidates_compact;
    bool pending_candidates_compact_active = false;
    size_t pending_next = 0;
    bool box_fallback_generated = false;
    Key neighbor_remaining;
    size_t neighbor_part_type = numeric_limits<size_t>::max();
    size_t neighbor_offset = 0;
    bool blockers_ready = false;
    vector<size_t> blockers;
    set<size_t> minimal_target_blockers;
    size_t next_blocker = 0;
    int attempts = 0;
    // AddNext producer lifetime accounting.  These counters are retained with
    // the producer so a target can be marked add-dead only after its cursor has
    // genuinely finished, not merely because one batch was unproductive.
    uint64_t target_candidates_seen = 0;
    uint64_t target_candidates_height_pruned = 0;
    uint64_t target_candidates_rejected = 0;
    uint64_t target_children_accepted = 0;
};

struct ProducerKey {
    TaskKind kind = TaskKind::AddNext;
    uint64_t a = 0, b = 0, c = 0;
    bool operator<(const ProducerKey& other) const {
        if (kind != other.kind)
            return kind < other.kind;
        return tie(a, b, c) < tie(other.a, other.b, other.c);
    }
};

enum class ContactGraphState : uint8_t { Disabled = 0, Exact = 1, LazyFallback = 2 };
enum class ContactGraphFallbackReason : uint8_t {
    None = 0,
    ParentNotExact = 1,
    UnsupportedOperation = 2,
    PendingMismatch = 3,
    ResolveFailed = 4,
    EdgeLookupFailed = 5,
    RootHasPending = 6,
    RootLayoutNeedsProvenance = 7
};

// Canonical graph-node identity.  layout is the content key; exact contact
// graph hash and state make two same-layout nodes with different proven
// topology distinct.  Lazy fallback deliberately uses a fixed unknown hash.
struct IdentityKey {
    Key layout;
    uint64_t contact_graph_hash = 0;
    uint8_t contact_graph_state = 0;
    bool operator==(const IdentityKey& other) const {
        return layout == other.layout && contact_graph_hash == other.contact_graph_hash &&
               contact_graph_state == other.contact_graph_state;
    }
};
inline size_t identity_key_hash(const IdentityKey& key) {
    uint64_t h = key.layout.hash;
    h ^= key.contact_graph_hash + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
    h ^= static_cast<uint64_t>(key.contact_graph_state) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
    h ^= h >> 33;
    h *= 0xff51afd7ed558ccdULL;
    h ^= h >> 33;
    return static_cast<size_t>(h);
}

// Compact immutable node payload.  A placement is represented by its shared
// canonical tile key plus the (optional) candidate dependency record.  The
// full Tile/Poly/Layout objects are reconstructed on demand.  Unchanged tiles
// copied from a parent share the same HashedTileKey object.
struct CompactTile {
    uint16_t type = numeric_limits<uint16_t>::max();
    uint16_t profile_form_index = 0;
    int16_t preferred_side_contacts = 0;
    uint8_t flags = 0; // bit 0: has_profile_pose, bit 1: third_gap
    SharedTileKey key;
    shared_ptr<const Poly> geometry;
    shared_ptr<const CandidateDependencies> dependencies;
    double profile_c = 1., profile_s = 0.;
    double profile_origin_x = 0., profile_origin_y = 0.;
    double third_gap = numeric_limits<double>::quiet_NaN();
    double side_overlap_score = 0.;
};

struct CompactLayout {
    vector<CompactTile> tiles;
    size_t size() const {
        return tiles.size();
    }
    bool empty() const {
        return tiles.empty();
    }
};

// Cold payload for a single placement.  Geometry is not retained: profile-
// generated tiles rebuild their exact world polygon from the source form and
// the preserved profile pose (c, s, origin).  The canonical raw key remains
// the fallback and the logical geometry identity.  All non-derivable candidate-
// generation metadata (dependencies and contact scores) remains bit-for-bit
// available.  Keeping this separate from CompactTile makes the retained
// payload smaller while preserving the search semantics.
struct ColdTile {
    uint16_t profile_form_index = 0;
    int16_t preferred_side_contacts = 0;
    uint8_t flags = 0; // bit 0: has_profile_pose, bit 1: third_gap
    SharedTileKey key;
    shared_ptr<const CandidateDependencies> dependencies;
    double profile_c = 1., profile_s = 0.;
    double profile_origin_x = 0., profile_origin_y = 0.;
    double third_gap = numeric_limits<double>::quiet_NaN();
    double side_overlap_score = 0.;
};

static Poly compact_tile_poly_from_key(const TileKey& values) {
    if (values.size() < 3)
        throw runtime_error("compact tile key is truncated");
    Poly poly;
    size_t p = 3;
    auto read_ring = [&](vector<Vec2>& ring) {
        while (p + 1 < values.size() && values[p] != numeric_limits<int64_t>::min()) {
            ring.emplace_back(um2mm(values[p]), um2mm(values[p + 1]));
            p += 2;
        }
    };
    read_ring(poly.outer);
    while (p < values.size()) {
        if (values[p] == numeric_limits<int64_t>::min())
            ++p;
        else
            break;
        vector<Vec2> hole;
        read_ring(hole);
        if (hole.size() >= 3)
            poly.holes.push_back(move(hole));
    }
    if (poly.outer.size() < 3)
        throw runtime_error("compact tile key has invalid outer ring");
    return poly;
}

static Tile compact_tile_materialize(const CompactTile& compact) {
    if (!compact.key)
        throw runtime_error("compact tile has no canonical key");
    const auto& values = compact.key->values;
    if (values.size() < 3)
        throw runtime_error("compact tile key is truncated");
    const size_t type = static_cast<size_t>(values[0]);
    const double z = um2mm(values[1]);
    const double height = um2mm(values[2]);
    if (compact.geometry) {
        Tile tile(type, *compact.geometry, z, height);
        tile.geometry = compact.geometry;
        tile.exact_key = compact.key;
        tile.dependencies = compact.dependencies;
        tile.has_profile_pose = (compact.flags & 1u) != 0;
        tile.profile_form_index = compact.profile_form_index;
        tile.profile_c = compact.profile_c;
        tile.profile_s = compact.profile_s;
        tile.profile_origin = {compact.profile_origin_x, compact.profile_origin_y};
        tile.preferred_side_contacts = compact.preferred_side_contacts;
        tile.side_overlap_score = compact.side_overlap_score;
        if (compact.flags & 2u)
            tile.third_gap = compact.third_gap;
        return tile;
    }
    Tile tile(type, compact_tile_poly_from_key(values), z, height);
    tile.exact_key = compact.key;
    tile.dependencies = compact.dependencies;
    tile.has_profile_pose = (compact.flags & 1u) != 0;
    tile.profile_form_index = compact.profile_form_index;
    tile.profile_c = compact.profile_c;
    tile.profile_s = compact.profile_s;
    tile.profile_origin = {compact.profile_origin_x, compact.profile_origin_y};
    tile.preferred_side_contacts = compact.preferred_side_contacts;
    tile.side_overlap_score = compact.side_overlap_score;
    if (compact.flags & 2u)
        tile.third_gap = compact.third_gap;
    return tile;
}

static Tile cold_tile_materialize(const ColdTile& cold, const Model* model) {
    if (!cold.key)
        throw runtime_error("cold tile has no canonical key");
    const auto& values = cold.key->values;
    if (values.size() < 3)
        throw runtime_error("cold tile key is truncated");
    const size_t type = static_cast<size_t>(values[0]);
    const double z = um2mm(values[1]);
    const double height = um2mm(values[2]);
    Poly poly;
    bool rebuilt_from_profile = false;
    if ((cold.flags & 1u) && model && type < model->shapes.size() &&
        cold.profile_form_index < model->shapes[type].size()) {
        // Reproduce the exact candidate geometry: rotate the source form with
        // the preserved c/s bits and translate by the preserved exact origin.
        // This is bit-for-bit the same recipe used when the Tile was created,
        // unlike reconstructing a quantized polygon from the exact_key.
        const auto& form = model->shapes[type][cold.profile_form_index];
        poly = Model::rotate(form.poly, cold.profile_c, cold.profile_s);
        const Vec2 origin{cold.profile_origin_x, cold.profile_origin_y};
        poly = translate_poly(poly, origin);
        rebuilt_from_profile = true;
    }
    if (!rebuilt_from_profile)
        poly = compact_tile_poly_from_key(values);
    Tile tile(type, move(poly), z, height);
    tile.exact_key = cold.key;
    tile.dependencies = cold.dependencies;
    tile.has_profile_pose = (cold.flags & 1u) != 0;
    tile.profile_form_index = cold.profile_form_index;
    tile.profile_c = cold.profile_c;
    tile.profile_s = cold.profile_s;
    tile.profile_origin = {cold.profile_origin_x, cold.profile_origin_y};
    tile.preferred_side_contacts = cold.preferred_side_contacts;
    tile.side_overlap_score = cold.side_overlap_score;
    if (cold.flags & 2u)
        tile.third_gap = cold.third_gap;
    return tile;
}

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

static size_t pending_candidate_count(const Producer& producer) {
    return producer.pending_candidates_compact_active ? producer.pending_candidates_compact.size()
                                                      : producer.pending_candidates.size();
}

static Tile take_pending_candidate(Producer& producer, const Model& model) {
    if (producer.pending_candidates_compact_active) {
        const auto& compact = producer.pending_candidates_compact[producer.pending_next++];
        return compact_pending_candidate_materialize(compact, model);
    }
    return move(producer.pending_candidates[producer.pending_next++]);
}

static void clear_pending_candidates(Producer& producer) {
    producer.pending_candidates.clear();
    producer.pending_candidates_compact.clear();
    producer.pending_candidates_compact_active = false;
    producer.pending_next = 0;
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
} // namespace layout_graph_detail
