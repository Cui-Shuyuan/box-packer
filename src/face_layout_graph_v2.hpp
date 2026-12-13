// Single-step floating layout graph (version 2).
//
// Every graph edge changes exactly one part and every valid intermediate
// layout is registered as a node.  The search uses contact-derived candidate
// poses, a Full/Drop-one index for automatic neighbor linking, and a bounded
// on-demand frontier.  Support is deliberately ignored while searching; only
// a complete layout is dropped vertically and revalidated.
namespace layout_graph_v2_detail {

using Clock=chrono::steady_clock;
static constexpr double graph_epsilon=1e-7;

static string graph_log_json_string(const string& input) {
    string out;
    out.reserve(input.size()+8);
    for(char c : input) {
        switch(c) {
            case '\\': out+="\\\\"; break;
            case '"': out+="\\\""; break;
            case '\n': out+="\\n"; break;
            case '\r': out+="\\r"; break;
            case '\t': out+="\\t"; break;
            default: out+=c; break;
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
    bool enabled=false;
    uint64_t lines=0;
    GraphEventLogger() {
        const char* path=getenv("PACKER_LAYOUT_EVENT_LOG");
        if(path && *path) {
            out.open(path,ios::out|ios::trunc);
            enabled=out.good();
        }
    }
    ~GraphEventLogger() {
        if(out) {
            lock_guard lock(mu);
            out.flush();
        }
    }
    void log(const string& line,bool force_flush=false) {
        if(!enabled) return;
        lock_guard lock(mu);
        out<<line<<'\n';
        ++lines;
        if(force_flush || (lines&511ULL)==0) out.flush();
    }
};

// Approximate live-heap estimates for memory accounting.  These deliberately
// include a conservative per-entry allocator/node overhead so the report does
// not under-count map/set/unordered containers merely because their inline
// sizeof() is small.  They are accounting estimates, not exact allocator
// measurements; mallinfo2/RSS are reported alongside them.
template<class Vec>
static size_t estimated_vector_bytes(const Vec& value) {
    return value.capacity()*sizeof(typename Vec::value_type);
}
template<class Map>
static size_t estimated_map_bytes(const Map& value) {
    return value.size()*(sizeof(typename Map::value_type)+3*sizeof(void*));
}
template<class Set>
static size_t estimated_set_bytes(const Set& value) {
    return value.size()*(sizeof(typename Set::value_type)+3*sizeof(void*));
}
template<class Map>
static size_t estimated_unordered_map_bytes(const Map& value) {
    return value.bucket_count()*sizeof(void*)+
        value.size()*(sizeof(typename Map::value_type)+2*sizeof(void*));
}
template<class Set>
static size_t estimated_unordered_set_bytes(const Set& value) {
    return value.bucket_count()*sizeof(void*)+
        value.size()*(sizeof(typename Set::value_type)+2*sizeof(void*));
}
static size_t estimated_poly_bytes(const Poly& poly) {
    size_t bytes=sizeof(Poly)+32;
    bytes+=poly.outer.capacity()*sizeof(Vec2);
    bytes+=poly.holes.capacity()*sizeof(vector<Vec2>);
    for(const auto& hole : poly.holes)
        bytes+=hole.capacity()*sizeof(Vec2);
    return bytes;
}
static size_t estimated_dependencies_bytes(const CandidateDependencies& deps) {
    size_t bytes=sizeof(CandidateDependencies)+32;
    bytes+=deps.contact_owners.capacity()*sizeof(uint16_t);
    bytes+=deps.support_owners.capacity()*sizeof(uint16_t);
    bytes+=deps.pending_edges.capacity()*sizeof(ContactEdgeProvenance);
    bytes+=deps.contact_edge_ids.capacity()*sizeof(uint32_t);
    bytes+=deps.dep_versions.capacity()*sizeof(CandidateDependencies::Version);
    return bytes;
}
static size_t estimated_contact_graph_bytes(const ContactGraphOverlay& graph) {
    size_t bytes=sizeof(ContactGraphOverlay);
    bytes+=graph.added_edges.capacity()*sizeof(uint32_t);
    bytes+=graph.removed_edges.capacity()*sizeof(uint32_t);
    return bytes;
}
static size_t estimated_polynomial_profile_bytes(
        const polynomial_fit::Profile& profile) {
    size_t bytes=sizeof(polynomial_fit::Profile);
    bytes+=profile.bands.capacity()*sizeof(polynomial_fit::Band);
    for(const auto& band : profile.bands)
        bytes+=band.intervals.capacity()*
            sizeof(pair<polynomial_fit::Curve,polynomial_fit::Curve>);
    return bytes;
}

enum class V2TaskKind { AddNext, BlockerScan, MoveOne, NeighborScan };
enum class V2AddDeadReason : uint8_t {
    None=0,
    NoCandidates=1,
    HeightBlocked=2,
    FitOrDuplicateOnly=3
};

// Lightweight node-local record of work that was deferred/dropped from the
// operation queue.  It contains no producer and no candidate vector; the node
// remains the source of truth and can regenerate the work when revisited.
struct V2RetryOp {
    V2TaskKind kind=V2TaskKind::AddNext;
    size_t target_type=numeric_limits<size_t>::max();
    size_t move_index=numeric_limits<size_t>::max();
    size_t continuation_target=numeric_limits<size_t>::max();
    size_t neighbor_part_type=numeric_limits<size_t>::max();
    Key neighbor_remaining;
    bool force_boost=false;
    bool repair_move=false;
};

// Compact representation for a suspended candidate batch.  Candidate
// geometry is derivable exactly from the source form and the stored profile
// pose; z/origin/dependencies/contact scores are retained because they are not
// recoverable from neighbours or current graph topology.  Only batches that
// are not processed immediately are converted.
struct CompactPendingCandidate {
    uint16_t type=numeric_limits<uint16_t>::max();
    uint16_t profile_form_index=0;
    int16_t preferred_side_contacts=0;
    uint8_t flags=0;               // bit 0: has_profile_pose, bit 1: third_gap
    SharedTileKey key;
    shared_ptr<const CandidateDependencies> dependencies;
    double z=0.;
    double profile_c=1.,profile_s=0.;
    double profile_origin_x=0.,profile_origin_y=0.;
    double third_gap=numeric_limits<double>::quiet_NaN();
    double side_overlap_score=0.;
};

// Shared producer state: one instance per (node, operation). Work items carry
// only a reference to it, never a private copy of the cursor/caches.
struct V2Producer {
    PlacementCursor cursor;
    bool cursor_initialized=false;
    vector<Tile> pending_candidates;
    vector<CompactPendingCandidate> pending_candidates_compact;
    bool pending_candidates_compact_active=false;
    size_t pending_next=0;
    bool box_fallback_generated=false;
    Key neighbor_remaining;
    size_t neighbor_part_type=numeric_limits<size_t>::max();
    size_t neighbor_offset=0;
    bool blockers_ready=false;
    vector<size_t> blockers;
    set<size_t> minimal_target_blockers;
    size_t next_blocker=0;
    int attempts=0;
    // AddNext producer lifetime accounting.  These counters are retained with
    // the producer so a target can be marked add-dead only after its cursor has
    // genuinely finished, not merely because one batch was unproductive.
    uint64_t target_candidates_seen=0;
    uint64_t target_candidates_height_pruned=0;
    uint64_t target_candidates_rejected=0;
    uint64_t target_children_accepted=0;
};

struct ProducerKey {
    V2TaskKind kind=V2TaskKind::AddNext;
    uint64_t a=0,b=0,c=0;
    bool operator<(const ProducerKey& other) const {
        if(kind!=other.kind) return kind<other.kind;
        return tie(a,b,c)<tie(other.a,other.b,other.c);
    }
};

enum class V2ContactGraphState : uint8_t {
    Disabled=0,
    Exact=1,
    LazyFallback=2
};
enum class V2ContactGraphFallbackReason : uint8_t {
    None=0,
    ParentNotExact=1,
    UnsupportedOperation=2,
    PendingMismatch=3,
    ResolveFailed=4,
    EdgeLookupFailed=5,
    RootHasPending=6,
    RootLayoutNeedsProvenance=7
};

// Canonical graph-node identity.  layout is the content key; exact contact
// graph hash and state make two same-layout nodes with different proven
// topology distinct.  Lazy fallback deliberately uses a fixed unknown hash.
struct V2IdentityKey {
    Key layout;
    uint64_t contact_graph_hash=0;
    uint8_t contact_graph_state=0;
    bool operator==(const V2IdentityKey& other) const {
        return layout==other.layout &&
            contact_graph_hash==other.contact_graph_hash &&
            contact_graph_state==other.contact_graph_state;
    }
};
inline size_t v2_identity_key_hash(const V2IdentityKey& key) {
    uint64_t h=key.layout.hash;
    h^=key.contact_graph_hash+0x9e3779b97f4a7c15ULL+(h<<6)+(h>>2);
    h^=static_cast<uint64_t>(key.contact_graph_state)+
        0x9e3779b97f4a7c15ULL+(h<<6)+(h>>2);
    h^=h>>33; h*=0xff51afd7ed558ccdULL; h^=h>>33;
    return static_cast<size_t>(h);
}

// Compact immutable node payload.  A placement is represented by its shared
// canonical tile key plus the (optional) candidate dependency record.  The
// full Tile/Poly/Layout objects are reconstructed on demand.  Unchanged tiles
// copied from a parent share the same HashedTileKey object.
struct CompactTile {
    uint16_t type=numeric_limits<uint16_t>::max();
    uint16_t profile_form_index=0;
    int16_t preferred_side_contacts=0;
    uint8_t flags=0;               // bit 0: has_profile_pose, bit 1: third_gap
    SharedTileKey key;
    shared_ptr<const Poly> geometry;
    shared_ptr<const CandidateDependencies> dependencies;
    double profile_c=1.,profile_s=0.;
    double profile_origin_x=0.,profile_origin_y=0.;
    double third_gap=numeric_limits<double>::quiet_NaN();
    double side_overlap_score=0.;
};

struct CompactLayout {
    vector<CompactTile> tiles;
    size_t size() const { return tiles.size(); }
    bool empty() const { return tiles.empty(); }
};

// Cold payload for a single placement.  Geometry is not retained: profile-
// generated tiles rebuild their exact world polygon from the source form and
// the preserved profile pose (c, s, origin).  The canonical raw key remains
// the fallback and the logical geometry identity.  All non-derivable candidate-
// generation metadata (dependencies and contact scores) remains bit-for-bit
// available.  Keeping this separate from CompactTile makes the retained
// payload smaller while preserving the search semantics.
struct ColdTile {
    uint16_t profile_form_index=0;
    int16_t preferred_side_contacts=0;
    uint8_t flags=0;               // bit 0: has_profile_pose, bit 1: third_gap
    SharedTileKey key;
    shared_ptr<const CandidateDependencies> dependencies;
    double profile_c=1.,profile_s=0.;
    double profile_origin_x=0.,profile_origin_y=0.;
    double third_gap=numeric_limits<double>::quiet_NaN();
    double side_overlap_score=0.;
};

static Poly compact_tile_poly_from_key(const TileKey& values) {
    if(values.size()<3) throw runtime_error("compact tile key is truncated");
    Poly poly;
    size_t p=3;
    auto read_ring=[&](vector<Vec2>& ring) {
        while(p+1<values.size() && values[p]!=
              numeric_limits<int64_t>::min()) {
            ring.emplace_back(um2mm(values[p]),um2mm(values[p+1]));
            p+=2;
        }
    };
    read_ring(poly.outer);
    while(p<values.size()) {
        if(values[p]==numeric_limits<int64_t>::min()) ++p;
        else break;
        vector<Vec2> hole;
        read_ring(hole);
        if(hole.size()>=3) poly.holes.push_back(move(hole));
    }
    if(poly.outer.size()<3)
        throw runtime_error("compact tile key has invalid outer ring");
    return poly;
}

static Tile compact_tile_materialize(const CompactTile& compact) {
    if(!compact.key)
        throw runtime_error("compact tile has no canonical key");
    const auto& values=compact.key->values;
    if(values.size()<3)
        throw runtime_error("compact tile key is truncated");
    const size_t type=static_cast<size_t>(values[0]);
    const double z=um2mm(values[1]);
    const double height=um2mm(values[2]);
    if(compact.geometry) {
        Tile tile(type,*compact.geometry,z,height);
        tile.geometry=compact.geometry;
        tile.exact_key=compact.key;
        tile.dependencies=compact.dependencies;
        tile.has_profile_pose=(compact.flags&1u)!=0;
        tile.profile_form_index=compact.profile_form_index;
        tile.profile_c=compact.profile_c;
        tile.profile_s=compact.profile_s;
        tile.profile_origin={compact.profile_origin_x,compact.profile_origin_y};
        tile.preferred_side_contacts=compact.preferred_side_contacts;
        tile.side_overlap_score=compact.side_overlap_score;
        if(compact.flags&2u) tile.third_gap=compact.third_gap;
        return tile;
    }
    Tile tile(type,compact_tile_poly_from_key(values),z,height);
    tile.exact_key=compact.key;
    tile.dependencies=compact.dependencies;
    tile.has_profile_pose=(compact.flags&1u)!=0;
    tile.profile_form_index=compact.profile_form_index;
    tile.profile_c=compact.profile_c;
    tile.profile_s=compact.profile_s;
    tile.profile_origin={compact.profile_origin_x,compact.profile_origin_y};
    tile.preferred_side_contacts=compact.preferred_side_contacts;
    tile.side_overlap_score=compact.side_overlap_score;
    if(compact.flags&2u) tile.third_gap=compact.third_gap;
    return tile;
}

static Tile cold_tile_materialize(const ColdTile& cold,const Model* model) {
    if(!cold.key)
        throw runtime_error("cold tile has no canonical key");
    const auto& values=cold.key->values;
    if(values.size()<3)
        throw runtime_error("cold tile key is truncated");
    const size_t type=static_cast<size_t>(values[0]);
    const double z=um2mm(values[1]);
    const double height=um2mm(values[2]);
    Poly poly;
    bool rebuilt_from_profile=false;
    if((cold.flags&1u) && model && type<model->shapes.size() &&
       cold.profile_form_index<model->shapes[type].size()) {
        // Reproduce the exact candidate geometry: rotate the source form with
        // the preserved c/s bits and translate by the preserved exact origin.
        // This is bit-for-bit the same recipe used when the Tile was created,
        // unlike reconstructing a quantized polygon from the exact_key.
        const auto& form=model->shapes[type][cold.profile_form_index];
        poly=Model::rotate(form.poly,cold.profile_c,cold.profile_s);
        const Vec2 origin{cold.profile_origin_x,cold.profile_origin_y};
        for(auto& q : poly.outer) q=q+origin;
        for(auto& hole : poly.holes) for(auto& q : hole) q=q+origin;
        rebuilt_from_profile=true;
    }
    if(!rebuilt_from_profile) poly=compact_tile_poly_from_key(values);
    Tile tile(type,move(poly),z,height);
    tile.exact_key=cold.key;
    tile.dependencies=cold.dependencies;
    tile.has_profile_pose=(cold.flags&1u)!=0;
    tile.profile_form_index=cold.profile_form_index;
    tile.profile_c=cold.profile_c;
    tile.profile_s=cold.profile_s;
    tile.profile_origin={cold.profile_origin_x,cold.profile_origin_y};
    tile.preferred_side_contacts=cold.preferred_side_contacts;
    tile.side_overlap_score=cold.side_overlap_score;
    if(cold.flags&2u) tile.third_gap=cold.third_gap;
    return tile;
}

static bool cold_geometry_reconstructs_exactly(
        const CompactTile& compact,const Model& model) {
    if(!(compact.flags&1u) || !compact.key || !compact.geometry ||
       compact.key->values.size()<3) return false;
    const size_t type=static_cast<size_t>(compact.key->values[0]);
    const size_t form=compact.profile_form_index;
    if(type>=model.shapes.size() || form>=model.shapes[type].size())
        return false;
    Poly rebuilt=Model::rotate(
        model.shapes[type][form].poly,compact.profile_c,compact.profile_s);
    const Vec2 origin{compact.profile_origin_x,compact.profile_origin_y};
    for(auto& q : rebuilt.outer) q=q+origin;
    for(auto& hole : rebuilt.holes) for(auto& q : hole) q=q+origin;
    return tile_poly_exactly_equal(rebuilt,*compact.geometry);
}

static Tile compact_pending_candidate_materialize(
        const CompactPendingCandidate& compact,const Model& model) {
    if(!compact.key || compact.key->values.size()<3)
        throw runtime_error("compact pending candidate has no valid exact key");
    const size_t type=static_cast<size_t>(compact.type);
    const size_t form=compact.profile_form_index;
    if(type>=model.shapes.size() || form>=model.shapes[type].size())
        throw runtime_error("compact pending candidate has invalid profile form");
    const auto& source=model.shapes[type][form];
    Poly world=Model::rotate(
        source.poly,compact.profile_c,compact.profile_s);
    const Vec2 origin{compact.profile_origin_x,compact.profile_origin_y};
    for(auto& q : world.outer) q=q+origin;
    for(auto& hole : world.holes) for(auto& q : hole) q=q+origin;
    Tile tile(type,move(world),compact.z,source.height,
        (compact.flags&2u)?optional<double>(compact.third_gap):nullopt,
        compact.preferred_side_contacts,compact.side_overlap_score);
    tile.exact_key=compact.key;
    tile.dependencies=compact.dependencies;
    tile.has_profile_pose=(compact.flags&1u)!=0;
    tile.profile_form_index=compact.profile_form_index;
    tile.profile_c=compact.profile_c;
    tile.profile_s=compact.profile_s;
    tile.profile_origin=origin;
    return tile;
}

static bool compact_pending_candidate_from_tile(
        const Tile& tile,const Model& model,bool validate_exact,
        CompactPendingCandidate& out) {
    if(!tile.exact_key || !tile.has_profile_pose ||
       tile.type>numeric_limits<uint16_t>::max() ||
       tile.profile_form_index>numeric_limits<uint16_t>::max())
        return false;
    if(tile.type>=model.shapes.size() ||
       tile.profile_form_index>=model.shapes[tile.type].size())
        return false;
    const auto& source=model.shapes[tile.type][tile.profile_form_index];
    if(tile.height!=source.height) return false;
    out.type=static_cast<uint16_t>(tile.type);
    out.profile_form_index=static_cast<uint16_t>(tile.profile_form_index);
    out.preferred_side_contacts=static_cast<int16_t>(
        tile.preferred_side_contacts);
    out.flags=(tile.has_profile_pose?1u:0u)|
              (tile.third_gap?2u:0u);
    out.key=tile.exact_key;
    out.dependencies=tile.dependencies;
    out.z=tile.z;
    out.profile_c=tile.profile_c;
    out.profile_s=tile.profile_s;
    out.profile_origin_x=tile.profile_origin.x;
    out.profile_origin_y=tile.profile_origin.y;
    out.third_gap=tile.third_gap.value_or(
        numeric_limits<double>::quiet_NaN());
    out.side_overlap_score=tile.side_overlap_score;
    if(validate_exact) {
        const Tile rebuilt=compact_pending_candidate_materialize(out,model);
        if(rebuilt.type!=tile.type || rebuilt.z!=tile.z ||
           rebuilt.height!=tile.height ||
           rebuilt.third_gap.has_value()!=tile.third_gap.has_value() ||
           (tile.third_gap && *rebuilt.third_gap!=*tile.third_gap) ||
           rebuilt.preferred_side_contacts!=tile.preferred_side_contacts ||
           rebuilt.side_overlap_score!=tile.side_overlap_score ||
           rebuilt.profile_form_index!=tile.profile_form_index ||
           rebuilt.profile_c!=tile.profile_c ||
           rebuilt.profile_s!=tile.profile_s ||
           rebuilt.profile_origin.x!=tile.profile_origin.x ||
           rebuilt.profile_origin.y!=tile.profile_origin.y ||
           rebuilt.exact_key!=tile.exact_key ||
           rebuilt.dependencies!=tile.dependencies ||
           !tile_poly_exactly_equal(rebuilt.poly(),tile.poly()))
            return false;
    }
    return true;
}

static size_t pending_candidate_count(const V2Producer& producer) {
    return producer.pending_candidates_compact_active ?
        producer.pending_candidates_compact.size() :
        producer.pending_candidates.size();
}

static Tile take_pending_candidate(V2Producer& producer,const Model& model) {
    if(producer.pending_candidates_compact_active) {
        const auto& compact=producer.pending_candidates_compact[
            producer.pending_next++];
        return compact_pending_candidate_materialize(compact,model);
    }
    return move(producer.pending_candidates[producer.pending_next++]);
}

static void clear_pending_candidates(V2Producer& producer) {
    producer.pending_candidates.clear();
    producer.pending_candidates_compact.clear();
    producer.pending_candidates_compact_active=false;
    producer.pending_next=0;
}

static void compact_pending_candidate_suffix(V2Producer& producer,
        const Model& model,bool enabled,bool validate_exact) {
    if(!enabled || producer.pending_candidates_compact_active) return;
    if(producer.pending_next>=producer.pending_candidates.size()) return;
    vector<CompactPendingCandidate> compact;
    compact.reserve(producer.pending_candidates.size()-producer.pending_next);
    for(size_t i=producer.pending_next;
        i<producer.pending_candidates.size();++i) {
        CompactPendingCandidate entry;
        if(!compact_pending_candidate_from_tile(
               producer.pending_candidates[i],model,validate_exact,entry))
            return;
        compact.push_back(move(entry));
    }
    producer.pending_candidates_compact=move(compact);
    producer.pending_candidates.clear();
    producer.pending_candidates.shrink_to_fit();
    producer.pending_candidates_compact_active=true;
    producer.pending_next=0;
}

static CompactLayout make_compact_layout(const Layout& layout) {
    CompactLayout compact;
    compact.tiles.reserve(layout.size());
    for(const auto& tile : layout) {
        if(!tile.exact_key)
            throw runtime_error("cannot compact a tile without exact_key");
        CompactTile entry;
        entry.type=static_cast<uint16_t>(tile.type);
        entry.profile_form_index=static_cast<uint16_t>(tile.profile_form_index);
        entry.preferred_side_contacts=static_cast<int16_t>(
            tile.preferred_side_contacts);
        entry.flags=(tile.has_profile_pose?1u:0u)|
                    (tile.third_gap?2u:0u);
        entry.key=tile.exact_key;
        entry.geometry=tile.geometry;
        entry.dependencies=tile.dependencies;
        entry.profile_c=tile.profile_c;
        entry.profile_s=tile.profile_s;
        entry.profile_origin_x=tile.profile_origin.x;
        entry.profile_origin_y=tile.profile_origin.y;
        if(tile.third_gap) entry.third_gap=*tile.third_gap;
        entry.side_overlap_score=tile.side_overlap_score;
        compact.tiles.push_back(move(entry));
    }
    return compact;
}

static vector<ColdTile> make_cold_tiles(const CompactLayout& compact) {
    vector<ColdTile> cold;
    cold.reserve(compact.tiles.size());
    for(const auto& entry : compact.tiles) {
        ColdTile tile;
        tile.profile_form_index=entry.profile_form_index;
        tile.preferred_side_contacts=entry.preferred_side_contacts;
        tile.flags=entry.flags;
        tile.key=entry.key;
        tile.dependencies=entry.dependencies;
        tile.profile_c=entry.profile_c;
        tile.profile_s=entry.profile_s;
        tile.profile_origin_x=entry.profile_origin_x;
        tile.profile_origin_y=entry.profile_origin_y;
        if(entry.flags&2u) tile.third_gap=entry.third_gap;
        tile.side_overlap_score=entry.side_overlap_score;
        cold.push_back(move(tile));
    }
    return cold;
}

static bool cold_dependencies_equal(
        const shared_ptr<const CandidateDependencies>& a,
        const shared_ptr<const CandidateDependencies>& b) {
    if(a==b) return true;
    if(!a || !b) return false;
    if(a->contact_owners!=b->contact_owners ||
       a->support_owners!=b->support_owners ||
       a->pending_edges!=b->pending_edges ||
       a->contact_edge_ids!=b->contact_edge_ids ||
       a->dep_versions!=b->dep_versions) return false;
    return true;
}

// Validate a hydrated cold Tile against the exact CompactTile snapshot that
// was present immediately before release.  The caller separately verifies
// profile-derived polygons bit-for-bit; geometry identity itself is logical
// exact_key identity, never a fresh shared_ptr address.
static bool cold_tile_matches_compact(const Tile& tile,const CompactTile& compact) {
    if(!compact.key || !tile.exact_key) return false;
    if(tile.exact_key!=compact.key) return false;
    if(tile.type!=static_cast<size_t>(compact.type)) return false;
    if(tile.has_profile_pose!=((compact.flags&1u)!=0)) return false;
    if(tile.profile_form_index!=compact.profile_form_index) return false;
    if(tile.profile_c!=compact.profile_c || tile.profile_s!=compact.profile_s)
        return false;
    if(tile.profile_origin.x!=compact.profile_origin_x ||
       tile.profile_origin.y!=compact.profile_origin_y) return false;
    if(tile.preferred_side_contacts!=compact.preferred_side_contacts)
        return false;
    if(tile.side_overlap_score!=compact.side_overlap_score) return false;
    const bool has_third=(compact.flags&2u)!=0;
    if(tile.third_gap.has_value()!=has_third) return false;
    if(has_third && *tile.third_gap!=compact.third_gap) return false;
    if(!cold_dependencies_equal(tile.dependencies,compact.dependencies))
        return false;
    return true;
}

static Key key_drop_one(const Key& full,size_t drop_index) {
    vector<SharedTileKey> keys;
    keys.reserve(full.tiles.size()>0?full.tiles.size()-1:0);
    for(size_t i=0;i<full.tiles.size();++i)
        if(i!=drop_index) keys.push_back(full.tiles[i]);
    sort(keys.begin(),keys.end(),tile_key_less);
    Key key;
    key.tiles=move(keys);
    key.prepare_hash();
    return key;
}

struct V2Node {
    CompactLayout compact_layout;
    Key key;
    // Persistent contact graph for this layout.  Exact nodes share all
    // unchanged edges through parent overlays and add only newly documented
    // contacts.  Structural move/remove nodes use LazyFallback and deliberately
    // do not publish an overlay, because owner indices may have shifted and a
    // stale edge must never be presented as exact topology.
    shared_ptr<const ContactGraphOverlay> contact_graph;
    V2ContactGraphState contact_graph_state=V2ContactGraphState::Disabled;
    uint64_t contact_graph_hash=0;
    // Number of contact-edge references introduced/removed by this node (zero
    // for reused overlays and lazy fallback nodes).  Kept on the node so
    // shared vs added diagnostics do not misattribute an ancestor's delta.
    uint32_t contact_graph_added_edges=0;
    uint32_t contact_graph_removed_edges=0;
    // Current maximum local top (max(tile.z+tile.height)).  Nodes are
    // immutable, so this value is stable after construction.
    double top_mm=0.0;
    double used_volume_mm3=0.0;
    double remaining_volume_mm3=0.0;
    // Difficulty-weighted progress used to choose the deepest useful partial.
    // Plain part count is misleading when the missing parts are the largest
    // boards/containers; this value rewards placing those first.
    double placed_hardness_mm3=0.0;
    // Macro-escape provenance.  Descendants inherit this epoch so a solution
    // produced by a wall-break perturbation can be distinguished from ordinary
    // local search.
    uint64_t escape_epoch=0;
    // Internal-LNS direction provenance.  The persistent graph keeps nodes from
    // every direction; the active frontier is selected by this epoch instead of
    // rebuilding a process-local index.
    uint64_t direction_epoch=0;
    // Per-node cap on accepted lateral height-repair children.  This prevents
    // one layout from monopolising the queue with same-top move variants.
    size_t lateral_repair_children=0;
    // Set once the node's floating top is above the live incumbent threshold.
    // Obsolete nodes may still have queued tasks, but those tasks must not be
    // expanded or allowed to generate children.
    atomic<bool> obsolete{false};
    // Beam scheduler deferred add-target requests for this node.
    set<size_t> beam_pending_add_targets;
    mutex mu;
    // Height-repair state.  Once an incumbent tightens the lid threshold,
    // over-threshold nodes stop adding parts and schedule descending moves.
    bool height_repair_requested=false;
    size_t height_repair_children=0;
    size_t height_repair_moves_expected=0;
    size_t height_repair_moves_completed=0;
    bool height_repair_exhausted=false;
    // Per-target producer state.  1=queued, 2=complete, 3=unfinished.
    map<size_t,uint8_t> add_state;
    map<size_t,bool> add_boost_requested;
    map<size_t,size_t> add_children_by_type;
    // Per-target add exhaustion.  A dead target never needs to be enumerated
    // again on this immutable node.  It does not imply the whole node is dead:
    // move/remove operations may still open a different continuation.
    map<size_t,uint8_t> add_dead_reason;
    map<uint64_t,uint8_t> move_state;
    map<uint64_t,uint8_t> neighbor_state;
    set<size_t> neighbor_target_pending;
    set<size_t> neighbor_target_counted;
    set<size_t> blocker_queued_by_type;
    set<size_t> blocker_complete_by_type;
    set<size_t> blocker_unfinished_by_type;
    // Yield telemetry for bounded blocker recovery on this immutable node.
    // These are guarded by mu like the sets above.
    size_t blocker_scan_attempts=0;
    size_t blocker_children_created=0;
    bool freed_space=false;
    // Parts removed along the current recovery path, in release order.  They
    // are reinserted only after the pending target has been added.
    vector<size_t> readd_queue;
    // Box targets that were scheduled specifically to restore a released
    // part.  They get the same exact AABB fallback and blocker recovery even
    // if their type is not one of the globally prioritised frontier types.
    set<size_t> recovery_targets;
    size_t id=numeric_limits<size_t>::max();
    size_t target_type=numeric_limits<size_t>::max();
    size_t removed_type=numeric_limits<size_t>::max();
    size_t continuation_target=numeric_limits<size_t>::max();
    string discovery_operation;
    shared_ptr<V2Node> parent;
    unordered_set<uint64_t> emitted_add_poses;
    // One producer cursor per (node, operation). The queue only carries shared
    // references to these entries; it never owns a second copy of the cursor.
    map<ProducerKey,shared_ptr<V2Producer>> producers;
    // Compact node-local retry intents.  Protected by mu.  This is what lets a
    // dropped task release its producer/candidate memory while keeping the node
    // semantically unexpanded and eligible for later node-frontier traversal.
    vector<V2RetryOp> retry_ops;
    atomic<bool> frontier_queued{false};
    atomic<bool> frontier_claimed{false};
    // Set once the node has a remaining target that was exhaustively proven
    // to have no feasible child.  Additional add-only descendants cannot
    // recover that target, so no more AddNext work is allowed on this node.
    // Blocker/move child states remain independent and may still open space.
    // Guarded by mu.
    bool add_frontier_closed=false;
    // Set only when every remaining add target is dead/no-op and no other
    // producer, retry, blocker, move or neighbor work remains for this node.
    // This is a search-state tombstone, not physical graph deletion.
    atomic<bool> search_exhausted{false};
    // Hot/cold payload state.  cold_state is protected by mu.  active_uses
    // prevents a sweep from releasing the compact payload while a worker is
    // using the node.  Operation maps/producers are never released here.
    atomic<uint32_t> active_uses{0};
    bool cold_state=false;
    bool compact_payload_released=false;
    // Semantic cold payload retained when the heavier CompactTile vector is
    // released.  Keys stay in the original layout order (node.key is
    // symmetry-canonical and must not be used to reconstruct a prior layout).
    // Profile geometry is rebuilt bit-exactly from the source form plus the
    // preserved profile pose; the exact key remains the fallback/identity.
    // All other candidate-generation fields are retained exactly and
    // dependencies keep their object identity.
    shared_ptr<const vector<ColdTile>> cold_tiles;
    // Owned by the enclosing layout_graph_search_v2 call and outlives every
    // graph node.  Used only to rebuild exact profile-generated geometry.
    const Model* cold_model=nullptr;

    size_t part_count() const {
        return compact_payload_released?key.tiles.size():compact_layout.size();
    }
    bool layout_empty() const {
        return compact_payload_released?key.tiles.empty():compact_layout.empty();
    }
    Layout layout_uncached() const {
        Layout hydrated;
        if(compact_payload_released) {
            if(!cold_tiles)
                throw runtime_error("cold node has no semantic cold payload");
            hydrated.reserve(cold_tiles->size());
            for(const auto& cold : *cold_tiles)
                hydrated.push_back(cold_tile_materialize(cold,cold_model));
        } else {
            hydrated.reserve(compact_layout.size());
            for(const auto& compact : compact_layout.tiles)
                hydrated.push_back(compact_tile_materialize(compact));
        }
        return hydrated;
    }
    const Layout& layout() const {
        struct HydrationCache {
            unordered_map<const V2Node*,shared_ptr<const Layout>> entries;
            deque<const V2Node*> order;
            const size_t capacity=24;
        };
        static thread_local HydrationCache cache;
        auto found=cache.entries.find(this);
        if(found==cache.entries.end()) {
            auto hydrated=make_shared<Layout>(layout_uncached());
            while(cache.entries.size()>=cache.capacity &&
                  !cache.order.empty()) {
                const V2Node* victim=cache.order.front();
                cache.order.pop_front();
                cache.entries.erase(victim);
            }
            cache.entries.emplace(this,hydrated);
            cache.order.push_back(this);
            return *hydrated;
        }
        return *found->second;
    }
};

struct V2NodeUseGuard {
    shared_ptr<V2Node> node;
    explicit V2NodeUseGuard(shared_ptr<V2Node> node_) : node(move(node_)) {
        if(node) node->active_uses.fetch_add(1,memory_order_relaxed);
    }
    ~V2NodeUseGuard() {
        if(node) node->active_uses.fetch_sub(1,memory_order_relaxed);
    }
    V2NodeUseGuard(const V2NodeUseGuard&)=delete;
    V2NodeUseGuard& operator=(const V2NodeUseGuard&)=delete;
};

static bool v2_same_retry_op(const V2RetryOp& a,const V2RetryOp& b) {
    return a.kind==b.kind && a.target_type==b.target_type &&
        a.move_index==b.move_index &&
        a.continuation_target==b.continuation_target &&
        a.neighbor_part_type==b.neighbor_part_type &&
        a.neighbor_remaining.hash==b.neighbor_remaining.hash &&
        a.force_boost==b.force_boost && a.repair_move==b.repair_move;
}
// Caller holds node.mu.
static void v2_push_retry_op_locked(V2Node& node,const V2RetryOp& op) {
    for(const auto& existing : node.retry_ops)
        if(v2_same_retry_op(existing,op)) return;
    node.retry_ops.push_back(op);
}

struct V2Task {
    shared_ptr<V2Node> node;
    shared_ptr<V2Producer> producer;
    V2TaskKind kind=V2TaskKind::AddNext;
    size_t target_type=numeric_limits<size_t>::max();
    size_t continuation_target=numeric_limits<size_t>::max();
    size_t move_index=numeric_limits<size_t>::max();
    bool force_boost=false;
    // True when this MoveOne task was generated by the height-repair policy.
    // Repair children may not increase the node's current top height.
    bool repair_move=false;
};

class V2TaskQueue {
    struct Slot {
        mutex mu;
        condition_variable cv;
        map<size_t,deque<V2Task>> add_bins;
        map<size_t,deque<V2Task>> urgent_bins;
        map<size_t,deque<V2Task>> boost_bins;
        map<size_t,deque<V2Task>> blocker_bins;
        // Legacy LIFO blocker queue used when depth priority is disabled.
        // Keeping it separate preserves the original non-depth scheduling
        // order exactly.
        deque<V2Task> blocker_bin;
        // Overflow frontier used only when the active queue is under depth
        // pressure.  Tasks here are not visible to take() until the active
        // queue falls to the low watermark and high-depth tasks are promoted.
        map<size_t,deque<V2Task>> deferred_bins;
        size_t count=0;
        size_t active=0;
        size_t dropped=0;
        size_t peak=0;
        size_t take_cursor=0;
        size_t capacity;
        bool beam_depth_order=false;
        bool depth_priority_enabled=false;
        // Hysteresis latch: once the high watermark is crossed, keep parking
        // new work until the active queue actually drains to the low watermark.
        // Without this latch the queue hovers just below "high" forever.
        bool pressure_latched=false;
        size_t depth_window=2;
        size_t pressure_high=0;
        size_t pressure_low=0;
        size_t deferred_capacity=0;
        size_t deferred_count=0;
        size_t deferred_peak=0;
        size_t deferred_dropped=0;
        size_t promoted_deferred=0;
        // Node-level revisit frontier.  One entry per node, depth-bucketed.
        // The node's compact retry intents live on the node itself.
        map<size_t,deque<shared_ptr<V2Node>>> retry_node_bins;
        unordered_set<const V2Node*> retry_node_set;
        size_t retry_node_count=0;
        size_t retry_node_peak=0;
        size_t retry_node_enqueued=0;
        size_t callback_attempts=0;
        explicit Slot(size_t capacity_,bool beam_depth_order_)
            : capacity(capacity_),beam_depth_order(beam_depth_order_) {}
    };
    shared_ptr<Slot> slot;
    // 0 add deepest, 1 urgent deepest, 2 blocker scan, 3 add second,
    // 4 boost deepest, 5 add third.
    static constexpr array<unsigned,24> schedule{
        0,0,1,0,2,0,3,1,0,0,4,0,2,0,1,0,3,5,0,1,2,0,0,4};

    static size_t task_depth(const V2Task& task) {
        return task.node ? task.node->part_count() : 0;
    }

    optional<V2Task> take_depth_bin_locked(map<size_t,deque<V2Task>>& bins,
                                                  unsigned rank,size_t& count) {
        if (bins.empty()) return nullopt;
        auto selected=slot->beam_depth_order ? bins.begin() : prev(bins.end());
        const size_t want=min<size_t>(rank,bins.size()-1);
        if(slot->beam_depth_order) {
            for(size_t i=0;i<want;++i) ++selected;
        } else {
            for (size_t i=0;i<want;++i) --selected;
        }
        auto& bin=selected->second;
        V2Task task=move(bin.back());
        bin.pop_back();
        --count;
        if (bin.empty()) bins.erase(selected);
        return task;
    }

    optional<V2Task> take_from_bin_at_depth_locked(
            map<size_t,deque<V2Task>>& bins,size_t depth,size_t& count) {
        auto found=bins.find(depth);
        if(found==bins.end() || found->second.empty()) return nullopt;
        V2Task task=move(found->second.back());
        found->second.pop_back();
        --count;
        if(found->second.empty()) bins.erase(found);
        return task;
    }

    optional<V2Task> take_deepest_from_map_locked(
            map<size_t,deque<V2Task>>& bins) {
        if(bins.empty()) return nullopt;
        auto selected=prev(bins.end());
        V2Task task=move(selected->second.back());
        selected->second.pop_back();
        --slot->count;
        if(selected->second.empty()) bins.erase(selected);
        return task;
    }

    optional<V2Task> take_deepest_locked() {
        size_t max_depth=0;
        bool any=false;
        auto scan=[&](const auto& bins) {
            if(!bins.empty()) {
                any=true;
                max_depth=max(max_depth,bins.rbegin()->first);
            }
        };
        scan(slot->add_bins);
        scan(slot->urgent_bins);
        scan(slot->boost_bins);
        scan(slot->blocker_bins);
        if(!any) return nullopt;
        // At the same depth, preserve urgency/boost semantics.  AddNext tasks
        // remain naturally preferred because normal/boosted add bins are tried
        // before blocker scans.
        if(auto task=take_from_bin_at_depth_locked(
                slot->urgent_bins,max_depth,slot->count)) return task;
        if(auto task=take_from_bin_at_depth_locked(
                slot->boost_bins,max_depth,slot->count)) return task;
        if(auto task=take_from_bin_at_depth_locked(
                slot->add_bins,max_depth,slot->count)) return task;
        if(auto task=take_from_bin_at_depth_locked(
                slot->blocker_bins,max_depth,slot->count)) return task;
        return nullopt;
    }

    size_t max_active_depth_locked() const {
        size_t max_depth=0;
        bool any=false;
        auto scan=[&](const auto& bins) {
            if(!bins.empty()) {
                any=true;
                max_depth=max(max_depth,bins.rbegin()->first);
            }
        };
        scan(slot->add_bins);
        scan(slot->urgent_bins);
        scan(slot->boost_bins);
        scan(slot->blocker_bins);
        return any ? max_depth : 0;
    }

    void enqueue_active_locked(V2Task task) {
        const size_t depth=task_depth(task);
        if(task.kind==V2TaskKind::BlockerScan) {
            if(slot->depth_priority_enabled)
                slot->blocker_bins[depth].push_back(move(task));
            else
                slot->blocker_bin.push_back(move(task));
        } else if(task.force_boost) {
            slot->urgent_bins[depth].push_back(move(task));
        } else if(task.node && task.node->freed_space) {
            slot->boost_bins[depth].push_back(move(task));
        } else {
            slot->add_bins[depth].push_back(move(task));
        }
        ++slot->count;
        slot->peak=max(slot->peak,slot->count);
    }

    bool enqueue_deferred_locked(V2Task&& task) {
        if(slot->deferred_capacity==0 ||
           slot->deferred_count>=slot->deferred_capacity)
            return false;
        const size_t depth=task_depth(task);
        slot->deferred_bins[depth].push_back(move(task));
        ++slot->deferred_count;
        slot->deferred_peak=max(slot->deferred_peak,slot->deferred_count);
        return true;
    }

    size_t promote_deferred_locked() {
        if(slot->deferred_count==0 || slot->count>slot->pressure_low)
            return 0;
        const size_t promotion_slack=max<size_t>(
            min<size_t>(512,slot->pressure_high-slot->pressure_low),
            max<size_t>(64,(slot->pressure_high-slot->pressure_low)/4));
        const size_t target=min<size_t>(slot->pressure_high,
            slot->pressure_low+promotion_slack);
        size_t promoted=0;
        while(slot->deferred_count>0 && slot->count<target) {
            auto it=prev(slot->deferred_bins.end());
            V2Task task=move(it->second.back());
            it->second.pop_back();
            --slot->deferred_count;
            if(it->second.empty()) slot->deferred_bins.erase(it);
            enqueue_active_locked(move(task));
            ++promoted;
        }
        if(promoted) {
            slot->promoted_deferred+=promoted;
            slot->cv.notify_all();
        }
        return promoted;
    }

    bool should_defer_new_locked() {
        if(!slot->depth_priority_enabled || slot->pressure_high==0)
            return false;
        if(slot->count>=slot->pressure_high)
            slot->pressure_latched=true;
        if(!slot->pressure_latched)
            return false;
        if(slot->count<=slot->pressure_low) {
            slot->pressure_latched=false;
            return false;
        }
        return true;
    }

    optional<V2Task> take_locked() {
        if(slot->depth_priority_enabled) {
            if(slot->count<=slot->pressure_low && slot->deferred_count>0)
                promote_deferred_locked();
            return take_deepest_locked();
        }
        for (unsigned trial=0;trial<schedule.size();++trial) {
            const unsigned token=schedule[(slot->take_cursor+trial)%schedule.size()];
            optional<V2Task> task;
            if (token==0) {
                task=take_depth_bin_locked(slot->add_bins,0,slot->count);
            } else if (token==1) {
                task=take_depth_bin_locked(slot->urgent_bins,0,slot->count);
            } else if (token==2 && !slot->blocker_bin.empty()) {
                task=move(slot->blocker_bin.back());
                slot->blocker_bin.pop_back();
                --slot->count;
            } else if (token==3) {
                task=take_depth_bin_locked(slot->add_bins,1,slot->count);
            } else if (token==4) {
                task=take_depth_bin_locked(slot->boost_bins,0,slot->count);
            } else if (token==5) {
                task=take_depth_bin_locked(slot->add_bins,2,slot->count);
            }
            if (task) {
                slot->take_cursor=(slot->take_cursor+trial+1)%schedule.size();
                return task;
            }
        }
        return nullopt;
    }

    std::function<void(const V2Task&,const char*)> drop_callback;

public:
    explicit V2TaskQueue(size_t capacity,bool beam_depth_order=false)
        : slot(make_shared<Slot>(capacity,beam_depth_order)) {}
    void set_drop_callback(std::function<void(const V2Task&,const char*)> callback) {
        lock_guard lock(slot->mu);
        drop_callback=move(callback);
    }
    void configure_depth_priority(bool enabled,size_t depth_window,
                                  size_t pressure_high,size_t pressure_low,
                                  size_t deferred_capacity) {
        lock_guard lock(slot->mu);
        slot->depth_priority_enabled=enabled;
        slot->depth_window=max<size_t>(0,depth_window);
        slot->pressure_high=min(slot->capacity,pressure_high);
        slot->pressure_low=min(slot->pressure_high,pressure_low);
        slot->deferred_capacity=deferred_capacity;
        slot->pressure_latched=false;
    }
    bool depth_priority_enabled() const { return slot->depth_priority_enabled; }
    bool pressure_high() const {
        lock_guard lock(slot->mu);
        return slot->depth_priority_enabled && slot->pressure_high>0 &&
            (slot->pressure_latched || slot->count>=slot->pressure_high);
    }
    bool should_defer_existing_task(const V2Task& task) const {
        lock_guard lock(slot->mu);
        if(!slot->depth_priority_enabled || slot->pressure_high==0 ||
           (!slot->pressure_latched && slot->count<slot->pressure_high))
            return false;
        const size_t floor=max_active_depth_locked()>slot->depth_window ?
            max_active_depth_locked()-slot->depth_window : 0;
        return task_depth(task)<floor;
    }
    bool defer_task(V2Task task) {
        V2Task callback_task;
        bool invoke_callback=false;
        {
            lock_guard lock(slot->mu);
            if(enqueue_deferred_locked(move(task))) {
                slot->cv.notify_all();
                return true;
            }
            ++slot->dropped;
            ++slot->deferred_dropped;
            ++slot->callback_attempts;
            callback_task=move(task);
            invoke_callback=true;
        }
        if(invoke_callback && drop_callback)
            drop_callback(callback_task,"rejected_deferred_cap");
        return false;
    }
    bool push(V2Task task,bool critical) {
        (void)critical;
        V2Task callback_task;
        const char* callback_reason=nullptr;
        bool invoke_callback=false;
        {
            unique_lock<mutex> lock(slot->mu);
            if(should_defer_new_locked()) {
                if(enqueue_deferred_locked(move(task))) {
                    slot->cv.notify_all();
                    lock.unlock();
                    return true;
                }
                ++slot->dropped;
                ++slot->deferred_dropped;
                ++slot->callback_attempts;
                callback_task=move(task);
                callback_reason="rejected_deferred_cap";
                invoke_callback=true;
                lock.unlock();
                if(invoke_callback && drop_callback)
                    drop_callback(callback_task,callback_reason);
                return false;
            }
            if (slot->count>=slot->capacity) {
                bool removed=false;
                V2Task dropped_task;
                const char* drop_reason="none";
                if (slot->depth_priority_enabled && !slot->blocker_bins.empty()) {
                    auto blocker=prev(slot->blocker_bins.end());
                    dropped_task=move(blocker->second.back());
                    blocker->second.pop_back();
                    --slot->count;
                    if(blocker->second.empty()) slot->blocker_bins.erase(blocker);
                    ++slot->dropped;
                    removed=true;
                    drop_reason="evicted_blocker";
                }
                if (!removed && !slot->blocker_bin.empty()) {
                    dropped_task=move(slot->blocker_bin.back());
                    slot->blocker_bin.pop_back();
                    --slot->count;
                    ++slot->dropped;
                    removed=true;
                    drop_reason="evicted_blocker";
                }
                if (!removed && !slot->add_bins.empty()) {
                    auto shallow=slot->add_bins.begin();
                    dropped_task=move(shallow->second.front());
                    shallow->second.pop_front();
                    --slot->count;
                    ++slot->dropped;
                    if (shallow->second.empty()) slot->add_bins.erase(shallow);
                    removed=true;
                    drop_reason="evicted_shallow_add";
                }
                if (!removed) {
                    ++slot->dropped;
                    callback_task=move(task);
                    callback_reason="rejected_queue_full";
                    invoke_callback=true;
                } else if(dropped_task.node) {
                    callback_task=move(dropped_task);
                    callback_reason=drop_reason;
                    invoke_callback=true;
                }
                if(!removed) {
                    lock.unlock();
                    if(invoke_callback && drop_callback)
                        drop_callback(callback_task,callback_reason);
                    return false;
                }
            }
            enqueue_active_locked(move(task));
            slot->cv.notify_one();
            lock.unlock();
        }
        if(invoke_callback && drop_callback)
            drop_callback(callback_task,callback_reason);
        return true;
    }

    void enqueue_retry_node(const shared_ptr<V2Node>& node) {
        if(!node || node->search_exhausted.load(memory_order_relaxed)) return;
        lock_guard lock(slot->mu);
        if(node->search_exhausted.load(memory_order_relaxed)) return;
        if(!slot->retry_node_set.insert(node.get()).second) return;
        const size_t depth=node->part_count();
        slot->retry_node_bins[depth].push_back(node);
        ++slot->retry_node_count;
        ++slot->retry_node_enqueued;
        slot->retry_node_peak=max(slot->retry_node_peak,slot->retry_node_count);
        slot->cv.notify_all();
    }

    // Caller holds slot->mu.  Prefer a retry node when it is at least as deep
    // as the deepest queued operation, or when the retry frontier has grown
    // large enough that fairness requires draining it.
    bool prefer_retry_node_locked() const {
        if(slot->retry_node_bins.empty()) return false;
        if(slot->count==0) return true;
        const size_t retry_depth=slot->retry_node_bins.rbegin()->first;
        const size_t active_depth=max_active_depth_locked();
        if(retry_depth>=active_depth) return true;
        return slot->retry_node_count>=1024 &&
            slot->retry_node_count>slot->count;
    }

    // Caller holds slot->mu.
    optional<shared_ptr<V2Node>> take_retry_node_locked() {
        if(slot->retry_node_bins.empty()) return nullopt;
        auto selected=prev(slot->retry_node_bins.end());
        shared_ptr<V2Node> node=move(selected->second.back());
        selected->second.pop_back();
        if(selected->second.empty()) slot->retry_node_bins.erase(selected);
        slot->retry_node_set.erase(node.get());
        if(slot->retry_node_count) --slot->retry_node_count;
        return node;
    }

    unique_lock<mutex> lock() { return unique_lock<mutex>(slot->mu); }
    bool empty() const {
        return slot->count==0 && slot->deferred_count==0 &&
            slot->retry_node_count==0;
    }
    size_t size() const { return slot->count; }
    size_t deferred_size() const { return slot->deferred_count; }
    size_t retry_node_size() const { return slot->retry_node_count; }
    size_t retry_node_peak() const { return slot->retry_node_peak; }
    size_t retry_node_enqueued() const { return slot->retry_node_enqueued; }
    size_t callback_attempts() const { return slot->callback_attempts; }
    bool has_drop_callback() {
        lock_guard lock(slot->mu);
        return static_cast<bool>(drop_callback);
    }
    size_t total_pending() const {
        return slot->count+slot->deferred_count+slot->retry_node_count;
    }
    size_t active() const { return slot->active; }
    size_t dropped() const { return slot->dropped; }
    size_t peak() const { return slot->peak; }
    size_t deferred_peak() const { return slot->deferred_peak; }
    size_t deferred_dropped() const { return slot->deferred_dropped; }
    size_t promoted_deferred() const { return slot->promoted_deferred; }

    // Remove pending tasks that can no longer produce useful work.  Active
    // tasks are not touched; callers use this for obsolete nodes after the
    // live height threshold tightens.
    size_t purge_if(const std::function<bool(const V2Task&)>& predicate) {
        lock_guard lock(slot->mu);
        size_t removed=0;
        auto purge_map=[&](auto& bins,bool deferred) {
            for(auto it=bins.begin();it!=bins.end();) {
                auto& queue=it->second;
                for(auto qi=queue.begin();qi!=queue.end();) {
                    if(predicate(*qi)) {
                        qi=queue.erase(qi);
                        if(deferred) --slot->deferred_count;
                        else --slot->count;
                        ++removed;
                    } else {
                        ++qi;
                    }
                }
                if(queue.empty()) it=bins.erase(it);
                else ++it;
            }
        };
        purge_map(slot->add_bins,false);
        purge_map(slot->urgent_bins,false);
        purge_map(slot->boost_bins,false);
        purge_map(slot->blocker_bins,false);
        for(auto it=slot->blocker_bin.begin();it!=slot->blocker_bin.end();) {
            if(predicate(*it)) {
                it=slot->blocker_bin.erase(it);
                --slot->count;
                ++removed;
            } else {
                ++it;
            }
        }
        purge_map(slot->deferred_bins,true);
        if(removed) slot->cv.notify_all();
        return removed;
    }
    // Suspend matching pending tasks without discarding them.  Active tasks
    // are left alone; the scheduler first quiesces active workers, then calls
    // this to preserve the old direction's unfinished frontier for a possible
    // later resume.
    size_t extract_if(const std::function<bool(const V2Task&)>& predicate,
                      vector<V2Task>& extracted) {
        lock_guard lock(slot->mu);
        size_t removed=0;
        auto extract_map=[&](auto& bins,bool deferred) {
            for(auto it=bins.begin();it!=bins.end();) {
                auto& queue=it->second;
                for(auto qi=queue.begin();qi!=queue.end();) {
                    if(predicate(*qi)) {
                        extracted.push_back(move(*qi));
                        qi=queue.erase(qi);
                        if(deferred) --slot->deferred_count;
                        else --slot->count;
                        ++removed;
                    } else {
                        ++qi;
                    }
                }
                if(queue.empty()) it=bins.erase(it);
                else ++it;
            }
        };
        extract_map(slot->add_bins,false);
        extract_map(slot->urgent_bins,false);
        extract_map(slot->boost_bins,false);
        extract_map(slot->blocker_bins,false);
        for(auto it=slot->blocker_bin.begin();it!=slot->blocker_bin.end();) {
            if(predicate(*it)) {
                extracted.push_back(move(*it));
                it=slot->blocker_bin.erase(it);
                --slot->count;
                ++removed;
            } else {
                ++it;
            }
        }
        extract_map(slot->deferred_bins,true);
        if(removed) slot->cv.notify_all();
        return removed;
    }

    // Run the normal drop callback for a task that has been removed from the
    // active queue but will never be resumed.  This keeps producer/add/move
    // state consistent when a suspended frontier is finally purged.
    void discard_task(const V2Task& task,const char* reason) {
        std::function<void(const V2Task&,const char*)> callback;
        {
            lock_guard lock(slot->mu);
            callback=drop_callback;
        }
        if(callback) callback(task,reason);
    }

    // Predicate scan used by the direction scheduler only after a stagnation
    // window, to decide whether a non-quiet queue still contains a
    // sufficiently deep unfinished frontier.
    bool any_if(const std::function<bool(const V2Task&)>& predicate) {
        lock_guard lock(slot->mu);
        auto any_map=[&](const auto& bins) {
            for(const auto& [depth,queue] : bins) {
                (void)depth;
                for(const auto& task : queue)
                    if(predicate(task)) return true;
            }
            return false;
        };
        if(any_map(slot->add_bins)) return true;
        if(any_map(slot->urgent_bins)) return true;
        if(any_map(slot->boost_bins)) return true;
        if(any_map(slot->blocker_bins)) return true;
        for(const auto& task : slot->blocker_bin)
            if(predicate(task)) return true;
        if(any_map(slot->deferred_bins)) return true;
        return false;
    }

    bool is_quiet() {
        lock_guard lock(slot->mu);
        return slot->count==0 && slot->deferred_count==0 &&
            slot->retry_node_count==0 && slot->active==0;
    }
    size_t pending_count() {
        lock_guard lock(slot->mu);
        return slot->count;
    }
    size_t active_count() {
        lock_guard lock(slot->mu);
        return slot->active;
    }
    template<class ClockArg,class Duration>
    bool wait_for_active_zero_until(
            const chrono::time_point<ClockArg,Duration>& deadline) {
        unique_lock lock(slot->mu);
        return slot->cv.wait_until(lock,deadline,[&] {
            return slot->active==0;
        });
    }

    void notify_all() { slot->cv.notify_all(); }
    template<class Predicate>
    void wait(unique_lock<mutex>& lock,Predicate predicate) { slot->cv.wait(lock,predicate); }
    template<class ClockArg,class Duration,class Predicate>
    bool wait_until(unique_lock<mutex>& lock,
                    const chrono::time_point<ClockArg,Duration>& deadline,
                    Predicate predicate) { return slot->cv.wait_until(lock,deadline,predicate); }
    optional<V2Task> take() { return take_locked(); }
    void start_task_locked() { ++slot->active; }
    void finish_task() {
        lock_guard lock(slot->mu);
        if (slot->active) --slot->active;
        slot->cv.notify_all();
    }
};

// Node-centric internal frontier.  The frontier owns only node handles; all
// unfinished operations are stored compactly on the node itself.  A worker
// claims one node, expands it locally, and requeues the node if work remains.
class V2NodeFrontier {
    struct Slot {
        mutex mu;
        condition_variable cv;
        map<size_t,deque<shared_ptr<V2Node>>> active_bins;
        map<size_t,deque<shared_ptr<V2Node>>> deferred_bins;
        size_t count=0;
        size_t deferred_count=0;
        size_t active=0;
        size_t peak=0;
        size_t deferred_peak=0;
        size_t active_width=64;
    };
    shared_ptr<Slot> slot;

    // Caller holds slot->mu.  Promote deferred nodes only when their depth is
    // deeper than the currently active frontier (or when active is empty).
    // This preserves the depth-first ordering instead of draining a shallow
    // deferred bucket just because an active slot became available.
    size_t promote_deferred_locked() {
        size_t promoted=0;
        while(!slot->deferred_bins.empty()) {
            auto deferred_it=prev(slot->deferred_bins.end());
            const size_t deferred_depth=deferred_it->first;
            const size_t active_depth=slot->active_bins.empty() ? 0 :
                slot->active_bins.rbegin()->first;
            if(!slot->active_bins.empty() && deferred_depth<=active_depth)
                break;
            auto& deferred_queue=deferred_it->second;
            auto& active_queue=slot->active_bins[deferred_depth];
            while(!deferred_queue.empty() &&
                  active_queue.size()<slot->active_width) {
                active_queue.push_back(move(deferred_queue.back()));
                deferred_queue.pop_back();
                ++slot->count;
                --slot->deferred_count;
                ++promoted;
            }
            if(deferred_queue.empty()) slot->deferred_bins.erase(deferred_it);
            if(active_queue.empty()) break;
            // After promoting the deepest deferred depth, the next deferred
            // depth is shallower, so stop unless active is still empty.
            if(!slot->active_bins.empty()) break;
        }
        if(promoted) {
            slot->peak=max(slot->peak,slot->count);
            slot->cv.notify_all();
        }
        return promoted;
    }
public:
    explicit V2NodeFrontier(size_t active_width=64)
        : slot(make_shared<Slot>()) {
        slot->active_width=max<size_t>(1,active_width);
    }
    size_t active_width() const { return slot->active_width; }
    unique_lock<mutex> lock() { return unique_lock<mutex>(slot->mu); }
    bool empty() const {
        return slot->count==0 && slot->deferred_count==0;
    }
    size_t size() const { return slot->count; }
    size_t pending_count() const { return slot->count; }
    size_t deferred_size() const { return slot->deferred_count; }
    size_t total_pending() const { return slot->count+slot->deferred_count; }
    size_t active_count() const { return slot->active; }
    size_t active() const { return slot->active; }
    size_t peak() const { return slot->peak; }
    size_t deferred_peak() const { return slot->deferred_peak; }
    bool is_quiet() const {
        return slot->count==0 && slot->deferred_count==0 && slot->active==0;
    }
    bool any_node_deeper_than(size_t depth) {
        lock_guard lock(slot->mu);
        const bool active_deeper=!slot->active_bins.empty() &&
            slot->active_bins.rbegin()->first>depth;
        const bool deferred_deeper=!slot->deferred_bins.empty() &&
            slot->deferred_bins.rbegin()->first>depth;
        return active_deeper || deferred_deeper;
    }
    void push(const shared_ptr<V2Node>& node) {
        if(!node) return;
        if(node->frontier_claimed.load(memory_order_relaxed)) return;
        if(node->frontier_queued.exchange(true,memory_order_relaxed)) return;
        lock_guard lock(slot->mu);
        const size_t depth=node->part_count();
        auto& active=slot->active_bins[depth];
        if(active.size()<slot->active_width) {
            active.push_back(node);
            ++slot->count;
            slot->peak=max(slot->peak,slot->count);
        } else {
            slot->deferred_bins[depth].push_back(node);
            ++slot->deferred_count;
            slot->deferred_peak=max(slot->deferred_peak,slot->deferred_count);
        }
        slot->cv.notify_all();
    }
    // Caller holds the frontier lock.
    optional<shared_ptr<V2Node>> take_node_locked() {
        promote_deferred_locked();
        if(slot->active_bins.empty()) return nullopt;
        auto selected=prev(slot->active_bins.end());
        shared_ptr<V2Node> node=move(selected->second.back());
        selected->second.pop_back();
        if(selected->second.empty()) slot->active_bins.erase(selected);
        --slot->count;
        node->frontier_queued.store(false,memory_order_relaxed);
        node->frontier_claimed.store(true,memory_order_relaxed);
        ++slot->active;
        return node;
    }
    void finish_task() {
        lock_guard lock(slot->mu);
        if(slot->active) --slot->active;
        slot->cv.notify_all();
    }
    void notify_all() { slot->cv.notify_all(); }
    template<class ClockArg,class Duration,class Predicate>
    bool wait_until(unique_lock<mutex>& lock,
                    const chrono::time_point<ClockArg,Duration>& deadline,
                    Predicate predicate) {
        return slot->cv.wait_until(lock,deadline,predicate);
    }
    template<class ClockArg,class Duration>
    bool wait_for_active_zero_until(
            const chrono::time_point<ClockArg,Duration>& deadline) {
        unique_lock lock(slot->mu);
        return slot->cv.wait_until(lock,deadline,[&] {
            return slot->active==0;
        });
    }
    size_t extract_all(vector<shared_ptr<V2Node>>& out) {
        lock_guard lock(slot->mu);
        size_t extracted=0;
        auto extract_bins=[&](auto& bins) {
            for(auto& [depth,queue] : bins) {
                (void)depth;
                for(auto& node : queue) {
                    node->frontier_queued.store(false,memory_order_relaxed);
                    out.push_back(move(node));
                    ++extracted;
                }
                queue.clear();
            }
            bins.clear();
        };
        extract_bins(slot->active_bins);
        extract_bins(slot->deferred_bins);
        slot->count=0;
        slot->deferred_count=0;
        slot->cv.notify_all();
        return extracted;
    }
};

static vector<int> v2_remaining_counts(const Model& model,const Layout& layout) {
    vector<int> remaining(model.input.parts.size());
    for (size_t t=0;t<remaining.size();++t) remaining[t]=model.input.parts[t].quantity;
    for (const auto& tile : layout)
        if (tile.type<remaining.size()) --remaining[tile.type];
    return remaining;
}

static optional<size_t> v2_next_type(const Model& model,const Layout& layout) {
    const auto remaining=v2_remaining_counts(model,layout);
    if (!model.lazy_type_order.empty()) {
        for (size_t type : model.lazy_type_order)
            if (type<remaining.size() && remaining[type]>0) return type;
    }
    for (size_t type=0;type<remaining.size();++type)
        if (remaining[type]>0) return type;
    return nullopt;
}

static size_t v2_type_slot(const Model& model,size_t type) {
    if (type<model.part_priority.size()) {
        const size_t slot=model.part_priority[type];
        if (slot<model.lazy_type_order.size() && model.lazy_type_order[slot]==type) return slot;
    }
    const auto found=find(model.lazy_type_order.begin(),model.lazy_type_order.end(),type);
    return found==model.lazy_type_order.end() ? type :
        static_cast<size_t>(found-model.lazy_type_order.begin());
}

static bool v2_inventory_ok(const Model& model,const Layout& layout) {
    auto remaining=v2_remaining_counts(model,layout);
    return all_of(remaining.begin(),remaining.end(),[](int count){return count>=0;});
}

static bool v2_inventory_complete(const Model& model,const Layout& layout) {
    auto remaining=v2_remaining_counts(model,layout);
    return all_of(remaining.begin(),remaining.end(),[](int count){return count==0;});
}

// Floating search-node validity: inventory, bounds, allowed extrusion and
// collision only.  Support is intentionally not consulted here.
static bool v2_validate_floating_layout(const Model& model,const Layout& layout) {
    if (!v2_inventory_ok(model,layout)) return false;
    Layout prior;
    prior.reserve(layout.size()>0 ? layout.size()-1 : 0);
    for (size_t i=0;i<layout.size();++i) {
        prior.clear();
        for (size_t j=0;j<layout.size();++j)
            if (i!=j) prior.push_back(layout[j]);
        if (!model.fits(layout[i],prior,true,nullptr,nullptr,true)) return false;
    }
    return true;
}

static bool v2_layout_has_floating_part(const Layout& layout) {
    for (size_t i=0;i<layout.size();++i) {
        const auto& tile=layout[i];
        if (tile.z<=graph_epsilon) continue;
        bool bottom_contact=false;
        for (size_t j=0;j<layout.size();++j) {
            if (i==j) continue;
            const auto& other=layout[j];
            if (abs(other.top()-tile.z)>graph_epsilon) continue;
            if (sweep::overlap(tile.poly(),other.poly())) {bottom_contact=true;break;}
        }
        if (!bottom_contact) return true;
    }
    return false;
}

static bool v2_same_spatial_pose(const Tile& a,const Tile& b) {
    return a.type==b.type && tile_pose_version(a)==tile_pose_version(b);
}

// Enumerate coarse axis-aligned target windows for a box target and return
// their conservative inner-rectangle blocker sets.  Only unique sets with at
// most two blockers are kept; this is a bounded blocker-discovery pass, not a
// placement generator.  Exact placement is still validated by fits() and by
// the AABB fallback pose generator.
struct BoxLike {double lo_x,lo_y,hi_x,hi_y,z,top;};

static vector<set<size_t>> v2_box_target_blocker_sets(const Model& model,
                                                      const Layout& layout,
                                                      size_t target_type,
                                                      chrono::steady_clock::time_point deadline) {
    vector<set<size_t>> out;
    if(target_type>=model.shapes.size()) return out;
    struct Cover {double z,top; array<double,4> rect; size_t owner;};
    vector<Cover> covers;
    vector<BoxLike> owners;
    for(size_t i=0;i<layout.size();++i) {
        for(const auto& rect:model.tile_lookahead_rectangles(layout[i]))
            covers.push_back({layout[i].z,layout[i].top(),rect,i});
        owners.push_back({layout[i].lo.x,layout[i].lo.y,layout[i].hi.x,layout[i].hi.y,
                          layout[i].z,layout[i].top()});
    }
    set<set<size_t>> unique_sets;
    size_t checks=0;
    for(size_t fi=0;fi<model.shapes[target_type].size();++fi) {
        const auto& form=model.shapes[target_type][fi];
        if(!model.height_ok(form.height)) continue;
        double lox=form.poly.outer.front().x,hix=lox,loy=form.poly.outer.front().y,hiy=loy;
        for(const Vec2 p:form.poly.outer) {
            lox=min(lox,p.x);hix=max(hix,p.x);loy=min(loy,p.y);hiy=max(hiy,p.y);
        }
        const double base_w=hix-lox,base_d=hiy-loy;
        for(int yaw=0;yaw<2;++yaw) {
            const double w=yaw?base_d:base_w,d=yaw?base_w:base_d;
            if(w<=graph_epsilon||d<=graph_epsilon||
               w>model.width+graph_epsilon||d>model.depth+graph_epsilon) continue;
            vector<double> zs{0.};
            for(const auto& tile:layout)
                for(const double z:{tile.z,tile.top(),tile.z-form.height,tile.top()-form.height})
                    if(z>=-graph_epsilon&&z+form.height<=model.input.zmax+graph_epsilon)
                        zs.push_back(clamp(z,0.,max(0.,model.input.zmax-form.height)));
            sort(zs.begin(),zs.end());
            zs.erase(unique(zs.begin(),zs.end(),[](double a,double b){
                return abs(a-b)<=graph_epsilon;}),zs.end());
            for(const double z:zs) {
                if((checks++&31)==0 && chrono::steady_clock::now()>=deadline) return out;
                vector<const Cover*> active;
                for(const auto& cover:covers)
                    if(min(z+form.height,cover.top)-max(z,cover.z)>graph_epsilon)
                        active.push_back(&cover);
                set<pair<double,double>> positions;
                const double xmax=max(0.,model.width-w),ymax=max(0.,model.depth-d);
                positions.insert({0.,0.}); positions.insert({0.,ymax});
                positions.insert({xmax,0.}); positions.insert({xmax,ymax});
                // Anchor the target rectangle around each actual obstacle
                // boundary.  This keeps the pass bounded to O(parts*z) while
                // still exposing the shared target/relocation blockers.
                for(const auto& o:owners) {
                    array<pair<double,double>,4> anchors{{
                        {o.lo_x-w,o.lo_y},{o.hi_x,o.lo_y},
                        {o.lo_x,o.hi_y-d},{o.hi_x-w,o.hi_y-d}}};
                    for(const auto [raw_x,raw_y]:anchors)
                        positions.insert({clamp(raw_x,0.,xmax),clamp(raw_y,0.,ymax)});
                }
                for(const auto [x,y]:positions) {
                    set<size_t> blockers;
                    for(const auto* cover:active) {
                        const auto& b=cover->rect;
                        if(min(x+w,b[2])-max(x,b[0])>graph_epsilon&&
                           min(y+d,b[3])-max(y,b[1])>graph_epsilon)
                            blockers.insert(cover->owner);
                    }
                    if(blockers.size()<=2) unique_sets.insert(move(blockers));
                }
            }
        }
    }
    out.assign(unique_sets.begin(),unique_sets.end());
    sort(out.begin(),out.end(),[](const auto& a,const auto& b){
        if(a.size()!=b.size()) return a.size()<b.size();
        return a<b;
    });
    return out;
}

// Contact-window blocker filter.  It only shortlists candidate parts; actual
// node acceptance still uses exact collision checks.
static vector<size_t> v2_find_target_blockers(const Model& model,const Layout& layout,
                                              size_t target_type,
                                              chrono::steady_clock::time_point deadline) {
    if (layout.empty() || target_type>=model.shapes.size()) return {};
    vector<double> weight(layout.size(),0.);
    auto overlap_2d=[](double alo_x,double alo_y,double ahi_x,double ahi_y,
                       double blo_x,double blo_y,double bhi_x,double bhi_y) {
        return min(ahi_x,bhi_x)-max(alo_x,blo_x)>graph_epsilon &&
               min(ahi_y,bhi_y)-max(alo_y,blo_y)>graph_epsilon;
    };
    size_t windows_checked=0;
    for (const auto& form : model.shapes[target_type]) {
        if (!model.height_ok(form.height)) continue;
        double form_lo_x=form.poly.outer.front().x, form_lo_y=form.poly.outer.front().y;
        double form_hi_x=form_lo_x, form_hi_y=form_lo_y;
        for (Vec2 p : form.poly.outer) {
            form_lo_x=min(form_lo_x,p.x); form_lo_y=min(form_lo_y,p.y);
            form_hi_x=max(form_hi_x,p.x); form_hi_y=max(form_hi_y,p.y);
        }
        const double tw=form_hi_x-form_lo_x, th=form_hi_y-form_lo_y;
        if (!(tw>graph_epsilon && th>graph_epsilon)) continue;
        vector<double> levels{0.,max(0.,model.input.zmax-form.height)};
        for (const auto& tile : layout) {
            for (double z : {tile.z,tile.top(),tile.z-form.height,tile.top()-form.height}) {
                if (z>=-graph_epsilon && z+form.height<=model.input.zmax+graph_epsilon)
                    levels.push_back(clamp(z,0.,max(0.,model.input.zmax-form.height)));
            }
        }
        sort(levels.begin(),levels.end());
        levels.erase(unique(levels.begin(),levels.end(),[](double a,double b) {
            return abs(a-b)<=graph_epsilon;
        }),levels.end());
        for (size_t li=0;li<levels.size();++li) {
            if ((windows_checked++&255)==0 && chrono::steady_clock::now()>=deadline) break;
            const double z=levels[li];
            for (size_t obstacle_index=0;obstacle_index<layout.size();++obstacle_index) {
                const auto& obstacle=layout[obstacle_index];
                const array<pair<double,double>,4> anchors{{
                    {obstacle.lo.x-tw,obstacle.lo.y},
                    {obstacle.hi.x,obstacle.lo.y},
                    {obstacle.lo.x,obstacle.hi.y-th},
                    {obstacle.hi.x-tw,obstacle.hi.y-th}
                }};
                for (const auto [raw_x,raw_y] : anchors) {
                    const double x=clamp(raw_x,0.,max(0.,model.width-tw));
                    const double y=clamp(raw_y,0.,max(0.,model.depth-th));
                    vector<size_t> blockers;
                    for (size_t j=0;j<layout.size();++j) {
                        const auto& tile=layout[j];
                        if (min(z+form.height,tile.top())-max(z,tile.z)<=graph_epsilon) continue;
                        if (overlap_2d(x,y,x+tw,y+th,tile.lo.x,tile.lo.y,tile.hi.x,tile.hi.y))
                            blockers.push_back(j);
                    }
                    if (blockers.empty() || blockers.size()>6) continue;
                    const double contribution=1.0/static_cast<double>(blockers.size());
                    for (size_t index : blockers) weight[index]+=contribution;
                }
            }
        }
    }
    vector<size_t> order(layout.size());
    iota(order.begin(),order.end(),0);
    const bool remove_small_first=
        model.input.cfg.extra.at("layout_graph_remove_small_first").b(true);
    stable_sort(order.begin(),order.end(),[&](size_t a,size_t b) {
        if (weight[a]!=weight[b]) return weight[a]>weight[b];
        if (remove_small_first)
            return layout[a].footprint_area<layout[b].footprint_area;
        return layout[a].footprint_area>layout[b].footprint_area;
    });
    vector<size_t> result;
    for (size_t index : order) {
        if (result.size()>=12) break;
        if (weight[index]>0.) result.push_back(index);
    }
    // Always give the first placed part a chance even when the target-window
    // heuristic cannot localise a small-blocker window.
    if (result.empty() || find(result.begin(),result.end(),0)==result.end())
        result.push_back(0);
    return result;
}

// Vertical drop after a complete floating layout is found.  The drop itself is
// post-processing and is not counted as a graph adjustment.
static optional<Layout> v2_drop_and_validate(const Model& model,const Layout& floating,
                                             string& reason) {
    Layout box=floating;
    vector<size_t> order(box.size());
    iota(order.begin(),order.end(),0);
    stable_sort(order.begin(),order.end(),[&](size_t a,size_t b) {
        if (abs(box[a].z-box[b].z)>graph_epsilon) return box[a].z<box[b].z;
        if (box[a].type!=box[b].type) return box[a].type<box[b].type;
        return tile_pose_version(box[a])<tile_pose_version(box[b]);
    });
    for (size_t index : order) {
        Tile tile=box[index];
        double lowest=0.;
        for (size_t j=0;j<box.size();++j) {
            if (j==index) continue;
            const auto& other=box[j];
            if (!sweep::overlap(tile.poly(),other.poly())) continue;
            if (other.top()<=tile.z+graph_epsilon)
                lowest=max(lowest,other.top());
            else if (other.z<tile.top()-graph_epsilon &&
                     other.top()>tile.z+graph_epsilon) {
                reason="complete floating layout contains a vertical collision";
                return nullopt;
            }
        }
        tile.z=lowest;
        box[index]=tile;
    }
    stable_sort(box.begin(),box.end(),[&](const Tile& a,const Tile& b) {
        if (abs(a.z-b.z)>graph_epsilon) return a.z<b.z;
        if (a.type!=b.type) return a.type<b.type;
        return tile_pose_version(a)<tile_pose_version(b);
    });
    Layout prior;
    prior.reserve(box.size());
    for (size_t i=0;i<box.size();++i) {
        if (!model.fits(box[i],prior,true,nullptr,nullptr,true)) {
            reason="gravity-dropped layout failed bounds/collision recheck at part "+
                to_string(i+1);
            return nullopt;
        }
        prior.push_back(box[i]);
    }
    return box;
}

static optional<vector<LayoutGraphNodeEvent>>
v2_ancestor_chain(const shared_ptr<V2Node>& selected,size_t max_events) {
    if (!selected) return nullopt;
    vector<LayoutGraphNodeEvent> chain;
    auto current=selected;
    while (current && chain.size()<max_events) {
        LayoutGraphNodeEvent event;
        event.id=current->id;
        event.parent_id=current->parent ? current->parent->id : numeric_limits<size_t>::max();
        event.operation=current->discovery_operation;
        event.target_type=current->target_type;
        event.parts=current->part_count();
        event.layout=current->layout();
        chain.push_back(move(event));
        current=current->parent;
    }
    reverse(chain.begin(),chain.end());
    return chain;
}

} // namespace layout_graph_v2_detail

static LayoutGraphSearchResult layout_graph_search_v2(
        const Model& model,GlobalVisited& visited,chrono::steady_clock::time_point deadline,
        int threads,size_t initial_placed,const Layout& initial_best,
        chrono::steady_clock::time_point started,const Layout* seed_layout=nullptr,
        const string& output_dir=string()) {
    using namespace layout_graph_v2_detail;
    LayoutGraphSearchResult result;
    result.v2=true;
    result.initial_placed=initial_placed;
    result.explicit_seed=seed_layout!=nullptr;
    result.seed_parts=seed_layout ? seed_layout->size() : 0;
    result.best_layout=initial_best;
    result.max_placed=initial_best.size();
    result.type_batches.assign(model.shapes.size(),0);
    result.type_attempts.assign(model.shapes.size(),0);
    GraphEventLogger event_log;
    atomic<bool> stop{false};
    exception_ptr worker_error;
    const Json& graph_config=model.input.cfg.extra;
    // Protect the largest/hardest slice of Model::lazy_type_order from being
    // skipped by easier inserts.  The explicit priority_types sit at the front
    // of this order; a volumetric prefix also catches large grouped boards
    // that are not named by the input's priority list.
    const size_t internal_protected_priority_prefix=static_cast<size_t>(
        clamp<int64_t>(static_cast<int64_t>(llround(
            graph_config.at("layout_graph_internal_protected_priority_prefix")
                .n(6))),0,static_cast<int64_t>(model.input.parts.size())));
    vector<char> graph_hard_protected_type_mask(model.input.parts.size(),0);
    for(size_t slot=0;
        slot<min(internal_protected_priority_prefix,
                 model.lazy_type_order.size());++slot) {
        const size_t type=model.lazy_type_order[slot];
        if(type<graph_hard_protected_type_mask.size())
            graph_hard_protected_type_mask[type]=1;
    }
    const bool cold_state_enabled=
        graph_config.at("layout_graph_cold_state").b(false);
    const size_t cold_state_start_nodes=static_cast<size_t>(max<int64_t>(1,
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_cold_state_start_nodes").n(50000)))));
    const size_t cold_state_interval_nodes=static_cast<size_t>(max<int64_t>(1,
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_cold_state_interval_nodes").n(25000)))));
    const bool internal_lns_requested=
        graph_config.at("layout_graph_internal_lns").b(false);
    const size_t graph_queue_capacity=static_cast<size_t>(max<int64_t>(1,
        static_cast<int64_t>(llround(graph_config.at("layout_graph_queue_capacity").n(
            internal_lns_requested ? 30000 : 20000)))));
    // Persistent LNS keeps the whole iteration history by design.  Raise the
    // default node budget for this mode, while the existing RSS guard still
    // protects the process.  Explicit input/CLI settings always win.
    const size_t configured_max_graph_nodes=static_cast<size_t>(max<int64_t>(1,
        static_cast<int64_t>(llround(graph_config.at("layout_graph_max_nodes").n(
            internal_lns_requested ? 1000000 : 40000)))));
    const double memory_guard_mb=graph_config.at("layout_graph_memory_guard_mb").n(
        internal_lns_requested ? 12000.0 : 0.0);
    // Incumbent-height repair is a heuristic repair policy for partial
    // layouts.  It is enabled by default; existing candidate generation and
    // exact validation semantics are unchanged.
    const bool height_repair_enabled=graph_config.at("layout_graph_height_repair").b(true);
    const size_t height_repair_max_moves=static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_height_repair_max_moves").n(8))),1,64));
    const size_t graph_type_branch_limit=static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_type_branch_limit").n(1))),1,
        static_cast<int64_t>(max<size_t>(1,model.input.parts.size()))));
    // Blocker recovery is only attempted after every direct add target on an
    // immutable node has been enumerated.  Cap the number of dead targets that
    // may open blocker scans from one node so a node with many impossible
    // types cannot monopolise the queue with speculative remove work.
    const size_t graph_blocker_max_targets_per_node=static_cast<size_t>(
        clamp<int64_t>(static_cast<int64_t>(llround(
            graph_config.at("layout_graph_blocker_max_targets_per_node").n(4))),
            0,static_cast<int64_t>(max<size_t>(1,model.input.parts.size()))));
    // Drop-one matches are always linked as graph neighbours.  The historical
    // neighbour-continuation heuristic additionally schedules AddNext work on
    // every matched larger node, which can create additional search nodes.
    // Default to link-only: a Drop-one lookup must not itself spawn nodes.
    const bool neighbor_continuation_enabled=
        graph_config.at("layout_graph_neighbor_continuation").b(false);
    // Wall-break macro perturbation.  Disabled by default so existing search
    // policies are unchanged; enable it for seeded local-improvement runs.
    // Wall detection is always active.  The legacy input switch is
    // intentionally ignored: a search must never silently disable its
    // dead-end recovery path.
    const bool wall_escape_enabled=true;
    const size_t wall_stagnation_expansions=static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_wall_stagnation_expansions").n(4000))),
        1,1000000000));
    const double wall_escape_cooldown_sec=max<double>(0.0,
        graph_config.at("layout_graph_wall_escape_cooldown_sec").n(20.0));
    const size_t wall_remove_count=static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_wall_remove_count").n(4))),2,64));
    const double wall_remove_growth_factor=clamp<double>(
        graph_config.at("layout_graph_wall_remove_growth_factor").n(1.75),
        1.0,4.0);
    const size_t wall_max_trials=static_cast<size_t>(max<int64_t>(0,
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_wall_max_trials").n(0)))));
    // 0 disables the per-node lateral-move cap.
    const size_t repair_lateral_limit=static_cast<size_t>(max<int64_t>(0,
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_repair_lateral_limit").n(0)))));
    // Internal persistent-graph LNS scheduler.  When enabled, one worker pool
    // and one SingleStepLayoutIndex live for the complete wall-clock budget.
    // Direction changes only inject a macro-perturbed partial seed and reprioritise
    // the active queue; visited state, tombstones, and the incumbent threshold
    // are never rebuilt.
    const bool internal_lns_enabled=internal_lns_requested;
    // Search-quality mode is the default because the historical solver_quality
    // trajectory must not be silently replaced by the newer memory experiment.
    // The node-frontier/depth-priority/batching path remains available and is
    // selected explicitly with "memory_experiment".
    string internal_scheduler_mode=
        graph_config.at("layout_graph_internal_scheduler_mode").s(
            "solver_quality");
    if(graph_config.at("layout_graph_internal_solver_quality").is_bool()) {
        internal_scheduler_mode=
            graph_config.at("layout_graph_internal_solver_quality").b(true) ?
                "solver_quality" : "memory_experiment";
    }
    if(internal_scheduler_mode!="solver_quality" &&
       internal_scheduler_mode!="memory_experiment")
        throw runtime_error(
            "INVALID: layout_graph_internal_scheduler_mode must be "
            "'solver_quality' or 'memory_experiment'");
    const bool internal_solver_quality=
        internal_scheduler_mode=="solver_quality";
    const bool internal_node_frontier_enabled=
        graph_config.at("layout_graph_internal_node_frontier").b(
            internal_lns_requested && !internal_solver_quality);
    const size_t internal_node_frontier_width=static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_node_frontier_width").n(64))),
        1,1000000));
    // `direction_sec` is retained only as a backwards-compatible absolute cap
    // spelling.  The scheduler's primary switch signal is local progress
    // stagnation, never a fixed 30-second window.  A value <= 0 disables the
    // legacy cap and uses the explicit absolute cap instead.
    const double internal_legacy_direction_sec=clamp<double>(
        graph_config.at("layout_graph_internal_direction_sec").n(0.0),0.0,86400.0);
    const double internal_direction_absolute_cap_sec=clamp<double>(
        graph_config.at("layout_graph_internal_direction_absolute_cap_sec").n(
            internal_legacy_direction_sec>0.0 ? internal_legacy_direction_sec : 600.0),
        0.0,86400.0);
    const double internal_direction_min_sec=clamp<double>(
        graph_config.at("layout_graph_internal_min_direction_sec").n(0.0),
        0.0,internal_direction_absolute_cap_sec>0.0 ?
            internal_direction_absolute_cap_sec : 86400.0);
    const size_t internal_min_direction_expansions=static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_internal_min_direction_expansions").n(1000))),
        0,1000000000));
    const size_t internal_stagnation_expansions=static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_internal_stagnation_expansions")
                .n(internal_solver_quality ? 60000 : 8000))),
        1,1000000000));
    // Extra expansion grace after the last observed local progress before a
    // direction is declared locally stalled.
    const size_t internal_progress_grace_expansions=static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_internal_progress_grace_expansions").n(1000))),
        0,1000000000));
    // Bound the number of graph nodes a single direction may add before a
    // resource checkpoint.  A productive direction may extend its budget;
    // an unproductive one switches immediately after its active tasks drain.
    const size_t internal_direction_max_nodes=static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_internal_direction_max_nodes").n(6000))),
        1,1000000000));
    const size_t internal_node_budget_extension=static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_internal_node_budget_extension").n(4000))),
        1,1000000000));
    const size_t internal_progress_window_expansions=static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_internal_progress_window_expansions").n(1024))),
        1,1000000000));
    // Unified wall detector window.  A direction that expands many tasks but
    // produces zero unique children while hard-height pruning is active is in
    // an add-dead-end; rotate immediately to a top-destroy seed instead of
    // waiting for the much larger no_deep_progress_expansions threshold.
    const size_t internal_wall_yield_window_expansions=static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_internal_wall_yield_window_expansions")
                .n(2048))),
        1,1000000000));
    // A wall seed is only useful after the current direction has had enough
    // time to produce real add children.  Very early detection mostly creates
    // fresh frontiers and inflates memory without improving the partial.
    const size_t internal_wall_min_direction_expansions=static_cast<size_t>(
        clamp<int64_t>(static_cast<int64_t>(llround(
            graph_config.at(
                "layout_graph_internal_wall_min_direction_expansions")
                .n(8192))),
            0,1000000000));
    const double internal_wall_cooldown_sec=clamp<double>(
        graph_config.at("layout_graph_internal_wall_cooldown_sec").n(10.0),
        0.0,3600.0);
    // Seeded partial-completion runs need faster direction turnover than
    // empty-box bootstrap.  A repair direction can generate huge numbers of
    // same-depth add children without ever increasing the partial part count;
    // rotate after this many expansions without a deep-progress event.
    const size_t internal_partial_no_deep_progress_expansions=
        static_cast<size_t>(clamp<int64_t>(
            static_cast<int64_t>(llround(
                graph_config.at(
                    "layout_graph_internal_partial_no_deep_progress_expansions")
                    .n(internal_solver_quality ? 12000 : 1000000000))),
            1,1000000000));
    const double internal_add_child_yield_threshold=clamp<double>(
        graph_config.at("layout_graph_internal_add_child_yield_threshold").n(0.02),
        0.0,1.0);
    // Resource checkpoints may renew a direction when it is still producing
    // add children at a useful rate, even when no "deep" milestone changed.
    // The old winning support direction had add_yield around 0.2-0.6 while
    // running for ~50k nodes, so this signal is essential in solver_quality.
    const bool internal_checkpoint_allow_add_yield_extension=
        graph_config.at(
            "layout_graph_internal_checkpoint_allow_add_yield_extension")
            .b(internal_solver_quality);
    const double internal_checkpoint_add_yield_threshold=clamp<double>(
        graph_config.at(
            "layout_graph_internal_checkpoint_add_yield_threshold")
            .n(internal_solver_quality ? 0.10 : 1.0),
        0.0,1.0);
    // In partial-completion mode there is no complete incumbent yet.  A
    // direction can produce many add children while never increasing the
    // deepest part count; cap those same-depth add-yield renewals so the
    // scheduler rotates without waiting for the much larger no-deep limit.
    const size_t internal_partial_add_yield_extension_limit=
        static_cast<size_t>(clamp<int64_t>(
            static_cast<int64_t>(llround(
                graph_config.at(
                    "layout_graph_internal_partial_add_yield_extension_limit")
                    .n(internal_solver_quality ? 2 : 1000000))),
            0,1000000));
    const size_t internal_suspended_task_cap=static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_internal_suspended_task_cap").n(60000))),
        0,1000000000));
    const size_t internal_max_resume_attempts=static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_internal_max_resume_attempts").n(1))),
        0,64));
    // Periodic scheduler telemetry.  This is deliberately bounded and goes to
    // stdout plus the result JSON, so long runs can be analysed without an
    // enormous event log.
    const double internal_status_every_sec=clamp<double>(
        graph_config.at("layout_graph_internal_status_every_sec").n(15.0),
        1.0,3600.0);
    // A direction may extend its node budget only when it makes "deep"
    // progress (deeper/harder partial, complete candidate, or incumbent).
    // Raw add-child generation is logged as churn, not progress.
    const size_t internal_max_node_budget_extensions=
        static_cast<size_t>(clamp<int64_t>(
            static_cast<int64_t>(llround(
                graph_config.at("layout_graph_internal_max_node_budget_extensions")
                    .n(internal_solver_quality ? 16 : 3))),
            0,1000000));
    const size_t internal_no_deep_progress_expansions=
        static_cast<size_t>(clamp<int64_t>(
            static_cast<int64_t>(llround(
                graph_config.at("layout_graph_internal_no_deep_progress_expansions")
                    .n(internal_solver_quality ? 200000 : 30000))),
            1,1000000000));
    const size_t internal_no_deep_progress_nodes=
        static_cast<size_t>(clamp<int64_t>(
            static_cast<int64_t>(llround(
                graph_config.at("layout_graph_internal_no_deep_progress_nodes")
                    .n(internal_solver_quality ? 70000 : 12000))),
            1,1000000000));
    // Before the first complete layout exists, LNS rotation is actively
    // harmful: there is no incumbent threshold to prune against, and a short
    // 6k-node probe rarely reaches a full 39-part layout.  Bootstrap mode gives
    // one direction a much larger, still bounded graph budget.
    const bool internal_bootstrap_enabled=
        graph_config.at("layout_graph_internal_bootstrap_enabled").b(true);
    const size_t internal_bootstrap_direction_max_nodes=
        static_cast<size_t>(clamp<int64_t>(
            static_cast<int64_t>(llround(
                graph_config.at("layout_graph_internal_bootstrap_direction_max_nodes")
                    .n(50000))),
            1,1000000000));
    const size_t internal_bootstrap_node_budget_extension=
        static_cast<size_t>(clamp<int64_t>(
            static_cast<int64_t>(llround(
                graph_config.at("layout_graph_internal_bootstrap_node_budget_extension")
                    .n(25000))),
            1,1000000000));
    const size_t internal_bootstrap_max_node_budget_extensions=
        static_cast<size_t>(clamp<int64_t>(
            static_cast<int64_t>(llround(
                graph_config.at("layout_graph_internal_bootstrap_max_node_budget_extensions")
                    .n(4))),
            0,1000000));
    const size_t internal_bootstrap_stagnation_expansions=
        static_cast<size_t>(clamp<int64_t>(
            static_cast<int64_t>(llround(
                graph_config.at("layout_graph_internal_bootstrap_stagnation_expansions")
                    .n(60000))),
            1,1000000000));
    const size_t internal_bootstrap_no_deep_progress_expansions=
        static_cast<size_t>(clamp<int64_t>(
            static_cast<int64_t>(llround(
                graph_config.at("layout_graph_internal_bootstrap_no_deep_progress_expansions")
                    .n(120000))),
            1,1000000000));
    const size_t internal_bootstrap_no_deep_progress_nodes=
        static_cast<size_t>(clamp<int64_t>(
            static_cast<int64_t>(llround(
                graph_config.at("layout_graph_internal_bootstrap_no_deep_progress_nodes")
                    .n(60000))),
            1,1000000000));
    // Worker-local batch queue.  A worker takes one global task, then keeps
    // draining tasks generated while exploring that frontier locally before
    // flushing the remainder back to the shared queue.  This reduces global
    // queue churn without changing producer cursor semantics.
    const size_t graph_worker_local_task_budget=
        static_cast<size_t>(clamp<int64_t>(
            static_cast<int64_t>(llround(
                graph_config.at("layout_graph_worker_local_task_budget")
                    .n(internal_lns_requested && !internal_solver_quality ?
                        64 : 0))),
            0,1000000));
    // Retry nodes are a bundle of already-discovered work.  Processing only a
    // single task from such a bundle while the shared queue is full causes the
    // remaining tasks to be flushed back through the drop callback, which
    // re-enqueues the same node and repeats indefinitely.  Give retry-node
    // bundles their own bounded local budget independent of the normal
    // worker-local batch policy.
    const size_t graph_retry_node_task_budget=
        static_cast<size_t>(clamp<int64_t>(
            static_cast<int64_t>(llround(
                graph_config.at("layout_graph_retry_node_task_budget")
                    .n(internal_lns_requested ?
                        (internal_solver_quality ? 8 : 64) : 1))),
            1,1000000));
    // The legacy solver_quality path uses operation-task drops directly.  The
    // retry-node frontier is part of the newer persistent-memory experiment
    // and causes large stale-task churn when enabled by default on partial
    // completion searches.
    const bool graph_queue_retry_nodes_enabled=
        graph_config.at("layout_graph_queue_retry_nodes").b(
            internal_lns_requested);
    // Cooperative candidate-generation slices.  The archived empty-box solver
    // yielded an add producer after 350 ms and a move producer after 300 ms so
    // one expensive cursor could not monopolise the frontier.  Later versions
    // removed the slice parameter; keep it configurable for A/B recovery.
    const double graph_candidate_slice_ms=clamp<double>(
        graph_config.at("layout_graph_candidate_slice_ms")
            .n(internal_lns_requested ? 0.0 : 350.0),
        0.0,10000.0);
    // Depth-priority pressure scheduling.  Active work is taken deepest-first;
    // once the active queue reaches the high watermark, newly generated work is
    // parked in a deferred frontier instead of being pushed into the active
    // queue.  The deferred frontier is promoted back only after the active
    // queue reaches the low watermark.
    const bool internal_depth_priority_enabled=
        graph_config.at("layout_graph_depth_priority_enabled")
            .b(internal_lns_requested && !internal_solver_quality);
    const size_t internal_depth_window=static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_depth_window").n(2))),
        0,1000000));
    const double internal_depth_pressure_high_ratio=clamp<double>(
        graph_config.at("layout_graph_depth_pressure_high_ratio").n(0.70),
        0.05,1.0);
    const double internal_depth_pressure_low_ratio=clamp<double>(
        graph_config.at("layout_graph_depth_pressure_low_ratio").n(0.30),
        0.0,0.95);
    const size_t internal_deferred_task_cap=static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_deferred_task_cap").n(20000))),
        0,1000000000));
    const size_t internal_destroy_base=static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_internal_destroy_base").n(3))),1,64));
    const double internal_destroy_growth=clamp<double>(
        graph_config.at("layout_graph_internal_destroy_growth").n(1.70),1.0,4.0);
    // Repeated failed directions must not grow the destroy set until the seed
    // collapses to one part.  Keep each perturbation large enough to escape a
    // local minimum but small enough to preserve the hardest placement
    // structure discovered so far.
    const size_t internal_destroy_max_parts=static_cast<size_t>(
        clamp<int64_t>(static_cast<int64_t>(llround(
            graph_config.at("layout_graph_internal_destroy_max_parts").n(5))),
            1,64));
    // Optional deterministic per-episode candidate-order randomization.  A
    // nonzero seed changes only the order in which already-valid candidate
    // poses are tried; generation, validation and feasibility semantics stay
    // unchanged.  This gives direction-switching LNS episodes a different
    // edge-order trajectory without weakening exact checks.
    const uint64_t candidate_random_seed=static_cast<uint64_t>(max<int64_t>(0,
        static_cast<int64_t>(llround(
            graph_config.at("layout_graph_candidate_seed").n(0)))));
    // Probability of choosing an older perturbed seed instead of the current
    // deepest partial.  With a reliable deepest-partial source this is mostly
    // harmful: it throws away dozens of already-placed parts.  Keep it as an
    // explicit diversity option, but default off.
    const uint64_t internal_elite_source_percent=static_cast<uint64_t>(
        clamp<int64_t>(static_cast<int64_t>(llround(
            graph_config.at("layout_graph_internal_elite_source_percent")
                .n(0))),0,100));
    const bool candidate_order_randomized=candidate_random_seed!=0;
    // Experimental storage compression for suspended candidate batches.
    // Immediate candidates are still processed as full Tiles; only the tail
    // left for a later producer continuation is converted to compact
    // descriptors and re-materialized on demand.
    const bool compact_pending_candidates_enabled=
        graph_config.at("layout_graph_compact_pending_candidates").b(false);
    const bool compact_pending_candidate_validate=
        getenv("PACKER_COMPACT_PENDING_CANDIDATE_VALIDATE")!=nullptr;
    // Optional periodic live-memory accounting.  Zero disables periodic
    // snapshots; final accounting is still collected when this is non-zero.
    const double memory_accounting_every_sec=clamp<double>(
        graph_config.at("layout_graph_memory_accounting_every_sec").n(0.0),
        0.0,86400.0);
    // Hard incumbent-height pruning.  Unlike the repair policy, this rejects
    // new nodes above the live threshold and marks existing over-threshold
    // nodes obsolete.  This matches the intended monotone search semantics.
    const bool hard_height_prune=graph_config.at("layout_graph_hard_height_prune").b(true);
    const size_t node_event_limit=static_cast<size_t>(max<int64_t>(0,
        static_cast<int64_t>(llround(graph_config.at("layout_graph_node_event_limit").n(2048)))));
    // Local top height (z + tile height) that any complete layout must not
    // exceed.  Initially this is the input's hard max top; every accepted
    // complete solution tightens it to the incumbent height.
    // Strict live top threshold.  From the first node onward,
    // top >= height_limit_um is obsolete.  The initial limit is the input
    // hard bound, so a layout exactly at box_height + max_lid is not admitted.
    atomic<int64_t> height_limit_um{mm2um(model.input.zmax)};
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

    // Optional per-depth beam frontier.  0 disables the beam scheduler and
    // preserves the historical depth-ranked queue.  A positive value is the
    // initial K; each exhausted pass doubles K up to the configured maximum.
    const size_t beam_width_start=static_cast<size_t>(max<int64_t>(0,
        static_cast<int64_t>(llround(graph_config.at("layout_graph_beam_width").n(0)))));
    const size_t beam_width_max=static_cast<size_t>(max<int64_t>(
        static_cast<int64_t>(beam_width_start),
        static_cast<int64_t>(llround(graph_config.at("layout_graph_beam_max_width").n(4096)))));
    const size_t beam_growth_factor=static_cast<size_t>(clamp<int64_t>(
        static_cast<int64_t>(llround(graph_config.at("layout_graph_beam_growth_factor").n(2))),2,16));
    const string beam_mode=graph_config.at("layout_graph_beam_mode").s("online");
    if(beam_mode!="online" && beam_mode!="layer_barrier")
        throw runtime_error("INVALID: layout_graph_beam_mode must be 'online' or 'layer_barrier'");
    const bool beam_enabled=beam_width_start>0;
    const bool strict_layer_barrier=beam_enabled && beam_mode=="layer_barrier";
    atomic<size_t> beam_k{beam_width_start};
    mutex beam_mu;
    atomic<uint64_t> beam_passes{0},beam_deferred_nodes{0},beam_promoted_nodes{0};
    atomic<bool> beam_frontier_exhausted{false};
    atomic<bool> beam_width_cap_hit{false};
    atomic<bool> strict_beam_add_phase{strict_layer_barrier};
    const bool post_beam_repair_enabled=
        graph_config.at("layout_graph_post_beam_repair").b(true);
    atomic<uint64_t> strict_new_nodes_expanded{0};
    atomic<uint64_t> strict_suppressed_local_tasks{0};
    atomic<uint64_t> strict_height_pruned_nodes{0};
    atomic<uint64_t> strict_layers_processed{0};
    atomic<bool> post_beam_repair_ran{false};
    atomic<uint64_t> post_beam_repair_seeded_tasks{0};
    atomic<uint64_t> post_beam_repair_expanded_tasks{0};
    map<size_t,vector<shared_ptr<V2Node>>> strict_known;
    map<size_t,unordered_set<const V2Node*>> strict_known_keys;
    unordered_set<const V2Node*> strict_active;
    unordered_set<const V2Node*> strict_expanded;

    mutex index_mu,state_mu,audit_mu,event_mu;
    mutex result_mu;
    unique_ptr<V2TaskQueue> queue=make_unique<V2TaskQueue>(graph_queue_capacity,beam_enabled);
    unique_ptr<V2NodeFrontier> node_frontier=
        make_unique<V2NodeFrontier>(internal_node_frontier_width);
    const bool use_node_frontier=
        internal_lns_enabled && internal_node_frontier_enabled;
    auto frontier_notify_all=[&] {
        if(use_node_frontier) node_frontier->notify_all();
        else queue->notify_all();
    };
    auto frontier_is_quiet=[&]() {
        return use_node_frontier ? node_frontier->is_quiet() : queue->is_quiet();
    };
    auto frontier_pending_count=[&]() -> size_t {
        return use_node_frontier ? node_frontier->pending_count() :
            queue->pending_count();
    };
    auto frontier_deferred_size=[&]() -> size_t {
        return use_node_frontier ? node_frontier->deferred_size() :
            queue->deferred_size();
    };
    auto frontier_active_count=[&]() -> size_t {
        return use_node_frontier ? node_frontier->active_count() :
            queue->active_count();
    };
    auto frontier_dropped=[&]() -> size_t {
        return use_node_frontier ? 0 : queue->dropped();
    };
    auto frontier_wait_active_zero_until=[&](auto deadline) {
        return use_node_frontier ?
            node_frontier->wait_for_active_zero_until(deadline) :
            queue->wait_for_active_zero_until(deadline);
    };
    const size_t internal_depth_pressure_high=static_cast<size_t>(max<int64_t>(1,
        static_cast<int64_t>(llround(
            static_cast<double>(graph_queue_capacity)*
            internal_depth_pressure_high_ratio))));
    const size_t internal_depth_pressure_low=static_cast<size_t>(max<int64_t>(0,
        min<int64_t>(static_cast<int64_t>(internal_depth_pressure_high),
            static_cast<int64_t>(llround(
                static_cast<double>(graph_queue_capacity)*
                internal_depth_pressure_low_ratio)))));
    queue->configure_depth_priority(
        internal_depth_priority_enabled,
        internal_depth_window,
        internal_depth_pressure_high,
        internal_depth_pressure_low,
        internal_deferred_task_cap);
    // Worker-local task staging.  Only workers set this pointer; coordinator
    // scheduling (direction seeds/resume) therefore continues to use the
    // shared queue directly.
    thread_local std::vector<V2Task>* worker_local_task_buffer=nullptr;
    thread_local const V2Node* worker_local_node=nullptr;
    auto submit_task=[&](V2Task task,bool critical)->bool {
        if(!task.node) return false;
        if(use_node_frontier) {
            V2RetryOp op;
            op.kind=task.kind;
            op.target_type=task.target_type;
            op.move_index=task.move_index;
            op.continuation_target=task.continuation_target;
            op.force_boost=task.force_boost;
            op.repair_move=task.repair_move;
            if(task.kind==V2TaskKind::NeighborScan && task.producer) {
                op.neighbor_remaining=task.producer->neighbor_remaining;
                op.neighbor_part_type=task.producer->neighbor_part_type;
            }
            {
                lock_guard lock(task.node->mu);
                v2_push_retry_op_locked(*task.node,op);
            }
            node_frontier->push(task.node);
            return true;
        }
        // Keep only same-node continuation work private to this worker.  Tasks
        // for child/other nodes go back to the shared priority queue so the
        // global frontier remains load-balanced and depth-prioritized.
        if(worker_local_task_buffer && worker_local_node &&
           task.node.get()==worker_local_node) {
            worker_local_task_buffer->push_back(move(task));
            return true;
        }
        return queue->push(move(task),critical);
    };
    size_t next_node_id=0;
    shared_ptr<V2Node> best_node;
    // Node with the largest placed-part count (tie: lower top).  LNS source
    // selection must use this rather than best_node, whose hardness-first
    // ordering can prefer a much smaller but harder subset and destroy the
    // useful partial structure.
    shared_ptr<V2Node> deepest_partial_node;
    // Deepest non-complete progress seen anywhere in the persistent graph.
    // Protected by state_mu; used by the direction scheduler to distinguish
    // real partial-frontier progress from noisy task churn.
    size_t best_partial_parts=0;
    double best_partial_hardness_mm3=0.0;
    double best_partial_top_mm=numeric_limits<double>::infinity();
    atomic<size_t> registered_nodes{0};

    // All instance-specific search policy comes from the input's `search`
    // object.  The layout graph itself contains no board-game part names,
    // quantities, or depth thresholds.
    const Json& policy=model.input.cfg.extra;
    auto type_by_id=[&](const string& id,const string& where)->size_t {
        const auto found=find_if(model.input.parts.begin(),model.input.parts.end(),
            [&](const PartType& part){return part.id==id;});
        if (found==model.input.parts.end())
            throw runtime_error("INVALID: "+where+" references unknown type_id '"+id+"'");
        return static_cast<size_t>(found-model.input.parts.begin());
    };
    auto graph_type_id=[&](size_t type)->string {
        if(type<model.input.parts.size()) return model.input.parts[type].id;
        return string{};
    };
    auto graph_type_json=[&](size_t type)->string {
        if(type<model.input.parts.size())
            return "\""+graph_log_json_string(model.input.parts[type].id)+"\"";
        return "null";
    };


    auto string_array=[&](const Json& value,const string& where) {
        vector<string> out;
        if (value.is_null()) return out;
        if (!value.is_arr()) throw runtime_error("INVALID: "+where+" must be an array");
        for (const auto& row : value.a()) {
            if (!row.is_str()) throw runtime_error("INVALID: "+where+" entries must be strings");
            out.push_back(row.s());
        }
        return out;
    };
    struct RecoveryRule {
        size_t type=numeric_limits<size_t>::max();
        size_t min_parts=0;
        bool aabb_fallback=true;
    };
    vector<RecoveryRule> recovery_rules;
    if (const auto& rows=policy.at("layout_graph_recovery_targets"); !rows.is_null()) {
        if (!rows.is_arr())
            throw runtime_error("INVALID: layout_graph_recovery_targets must be an array");
        for (const auto& row : rows.a()) {
            if (!row.is_obj() || !row.at("type_id").is_str())
                throw runtime_error("INVALID: each layout_graph_recovery_targets entry needs a string type_id");
            RecoveryRule rule;
            rule.type=type_by_id(row.at("type_id").s(),"layout_graph_recovery_targets");
            const double min_parts=row.at("min_parts").n(0);
            if (!(min_parts>=0 && min_parts<=1e9 && floor(min_parts)==min_parts))
                throw runtime_error("INVALID: layout_graph_recovery_targets.min_parts must be a nonnegative integer");
            rule.min_parts=static_cast<size_t>(min_parts);
            rule.aabb_fallback=row.at("aabb_fallback").b(true);
            recovery_rules.push_back(rule);
        }
    }
    unordered_set<size_t> targeted_pair_types;
    for (const string& id : string_array(policy.at("layout_graph_targeted_pair_types"),
                                        "layout_graph_targeted_pair_types"))
        targeted_pair_types.insert(type_by_id(id,"layout_graph_targeted_pair_types"));
    struct EndgameFillRule {
        size_t trigger_type=numeric_limits<size_t>::max();
        size_t within_parts=0;
        vector<size_t> fill_types;
    };
    EndgameFillRule endgame_fill;
    if (const auto& row=policy.at("layout_graph_endgame_fill"); !row.is_null()) {
        if (!row.is_obj() || !row.at("trigger_type_id").is_str())
            throw runtime_error("INVALID: layout_graph_endgame_fill needs a string trigger_type_id");
        endgame_fill.trigger_type=type_by_id(row.at("trigger_type_id").s(),
                                             "layout_graph_endgame_fill");
        const double within=row.at("within_parts").n(3);
        if (!(within>=0 && within<=1e9 && floor(within)==within))
            throw runtime_error("INVALID: layout_graph_endgame_fill.within_parts must be a nonnegative integer");
        endgame_fill.within_parts=static_cast<size_t>(within);
        for (const string& id : string_array(row.at("type_ids"),
                                             "layout_graph_endgame_fill.type_ids"))
            endgame_fill.fill_types.push_back(type_by_id(id,"layout_graph_endgame_fill.type_ids"));
    }
    auto recovery_rule_for=[&](size_t target)->const RecoveryRule* {
        for (const auto& rule : recovery_rules)
            if (rule.type==target) return &rule;
        return nullptr;
    };
    auto box_recovery_enabled=[&](size_t target,size_t depth) {
        const RecoveryRule* rule=recovery_rule_for(target);
        return rule && depth>=rule->min_parts;
    };
    auto aabb_fallback_enabled=[&](size_t target) {
        const RecoveryRule* rule=recovery_rule_for(target);
        return rule && rule->aabb_fallback;
    };

    auto full_key_of=[&](const V2Node& node) {
        return V2IdentityKey{node.key,node.contact_graph_hash,
                             static_cast<uint8_t>(node.contact_graph_state)};
    };
    auto layout_key_of_node=[](const V2Node& node) { return node.key; };
    auto part_count_of=[](const V2Node& node) { return node.part_count(); };
    auto part_id_of=[](const V2Node& node,size_t index) {
        return static_cast<size_t>(node.key.tiles[index]->values[0]);
    };
    auto drop_key_of=[](const V2Node& node,size_t index) {
        return key_drop_one(node.key,index);
    };
    vector<double> part_hardness_mm3(model.input.parts.size(),1.0);
    for(size_t t=0;t<model.input.parts.size();++t) {
        double best=0.0;
        if(t<model.shapes.size()) {
            for(const auto& form : model.shapes[t]) {
                const double area=poly_area_abs(form.poly);
                best=max(best,area*max(1e-9,form.height));
            }
        }
        part_hardness_mm3[t]=best>0.0 ? best : 1.0;
    }

    auto node_id_of=[](const V2Node& node)->SingleStepLayoutIndex<
            V2Node,V2IdentityKey,size_t,Key>::NodeId {
        if(node.id>numeric_limits<uint32_t>::max())
            throw runtime_error("graph node id exceeds uint32 NodeId");
        return static_cast<uint32_t>(node.id);
    };
    auto node_matches_full_key=[](const V2Node& node,
                                   const V2IdentityKey& key) {
        return node.key==key.layout &&
            node.contact_graph_hash==key.contact_graph_hash &&
            static_cast<uint8_t>(node.contact_graph_state)==
                key.contact_graph_state;
    };
    using Index=SingleStepLayoutIndex<V2Node,V2IdentityKey,size_t,Key>;
    Index index(full_key_of,part_count_of,part_id_of,drop_key_of,
        [](const V2IdentityKey& key){return v2_identity_key_hash(key);},
        [](size_t type){return std::hash<size_t>{}(type);},
        [](size_t a,size_t b){return a==b;},
        [](const Key& key){return static_cast<size_t>(key.hash);},
        [](const Key& a,const Key& b){return a==b;},
        layout_key_of_node,node_id_of,node_matches_full_key);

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
    // Resource checkpoints pause new task intake only long enough to drain
    // active tasks and decide whether to extend or rotate.  It is not a
    // fixed-window wait and workers are never left parked here.
    atomic<bool> internal_direction_paused{false};
    atomic<uint64_t> last_incumbent_expanded{0};
    atomic<uint64_t> next_escape_epoch{1};
    mutex wall_escape_mu;
    chrono::steady_clock::time_point wall_last_escape_time=started;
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
    const size_t max_graph_nodes=configured_max_graph_nodes;
    atomic<uint64_t> candidate_generation_ns{0},equations{0};
    atomic<uint64_t> compact_candidate_batches_compacted{0};
    atomic<uint64_t> compact_candidate_items_compacted{0};
    atomic<uint64_t> compact_candidate_items_materialized{0};
    atomic<uint64_t> compact_candidate_conversion_fallbacks{0};
    ofstream memory_accounting_log;
    {
        const char* path=getenv("PACKER_MEMORY_ACCOUNTING_LOG");
        if(path && *path) memory_accounting_log.open(path,ios::out|ios::trunc);
    }
    double next_memory_accounting_sec=memory_accounting_every_sec;
    vector<LayoutGraphAudit> audits;
    static constexpr size_t audit_capacity=96;

    auto elapsed_seconds=[&]() {
        return chrono::duration<double>(Clock::now()-started).count();
    };
    auto collect_memory_accounting=[&]()->Json {
        size_t node_count=0;
        size_t node_object_bytes=0;
        size_t compact_layout_bytes=0;
        size_t cold_layout_bytes=0;
        size_t node_key_vector_bytes=0;
        size_t node_retry_bytes=0;
        size_t node_readd_bytes=0;
        size_t node_operation_bytes=0;
        size_t node_operation_entries=0;
        size_t node_emitted_poses=0;
        size_t node_emitted_bytes=0;
        size_t node_producer_map_bytes=0;
        size_t producer_count=0;
        size_t producer_object_bytes=0;
        size_t producer_pending_full_bytes=0;
        size_t producer_pending_compact_bytes=0;
        size_t producer_cursor_bytes=0;
        size_t producer_workspace_bytes=0;
        size_t producer_contact_group_workspace_bytes=0;
        size_t producer_blocker_bytes=0;
        size_t pending_full_candidates=0;
        size_t pending_compact_candidates=0;
        size_t layout_tiles=0;
        size_t cold_layout_tiles=0;
        size_t queue_pending=frontier_pending_count();
        size_t queue_deferred=frontier_deferred_size();
        unordered_set<const Poly*> unique_geometries;
        unordered_set<const CandidateDependencies*> unique_dependencies;
        unordered_set<const ContactGraphOverlay*> unique_contact_graphs;
        unordered_set<const vector<ColdTile>*> unique_cold_vectors;
        vector<shared_ptr<V2Node>> nodes;
        {
            lock_guard lock(index_mu);
            nodes.reserve(index.size());
            index.for_each_node([&](const shared_ptr<V2Node>& node) {
                if(node) nodes.push_back(node);
            });
        }
        for(const auto& node : nodes) {
            if(!node) continue;
            lock_guard lock(node->mu);
            ++node_count;
            node_object_bytes+=sizeof(V2Node);
            layout_tiles+=node->compact_payload_released?
                node->key.tiles.size():node->compact_layout.tiles.size();
            compact_layout_bytes+=
                node->compact_layout.tiles.capacity()*sizeof(CompactTile);
            node_key_vector_bytes+=node->key.tiles.capacity()*
                sizeof(SharedTileKey);
            node_retry_bytes+=node->retry_ops.capacity()*sizeof(V2RetryOp);
            node_readd_bytes+=node->readd_queue.capacity()*sizeof(size_t);
            node_operation_bytes+=
                estimated_map_bytes(node->add_state)+
                estimated_map_bytes(node->add_boost_requested)+
                estimated_map_bytes(node->add_children_by_type)+
                estimated_map_bytes(node->move_state)+
                estimated_map_bytes(node->neighbor_state)+
                estimated_set_bytes(node->neighbor_target_pending)+
                estimated_set_bytes(node->neighbor_target_counted)+
                estimated_set_bytes(node->blocker_queued_by_type)+
                estimated_set_bytes(node->blocker_complete_by_type)+
                estimated_set_bytes(node->blocker_unfinished_by_type)+
                estimated_set_bytes(node->beam_pending_add_targets)+
                estimated_set_bytes(node->recovery_targets);
            node_operation_entries+=
                node->add_state.size()+
                node->add_boost_requested.size()+
                node->add_children_by_type.size()+
                node->move_state.size()+
                node->neighbor_state.size()+
                node->neighbor_target_pending.size()+
                node->neighbor_target_counted.size()+
                node->blocker_queued_by_type.size()+
                node->blocker_complete_by_type.size()+
                node->blocker_unfinished_by_type.size()+
                node->beam_pending_add_targets.size()+
                node->recovery_targets.size();
            node_emitted_poses+=node->emitted_add_poses.size();
            node_emitted_bytes+=
                estimated_unordered_set_bytes(node->emitted_add_poses);
            node_producer_map_bytes+=estimated_map_bytes(node->producers);
            if(node->cold_tiles &&
               unique_cold_vectors.insert(node->cold_tiles.get()).second) {
                cold_layout_bytes+=node->cold_tiles->capacity()*sizeof(ColdTile);
                cold_layout_tiles+=node->cold_tiles->size();
                for(const auto& cold : *node->cold_tiles) {
                    if(cold.dependencies)
                        unique_dependencies.insert(cold.dependencies.get());
                }
            }
            for(const auto& compact : node->compact_layout.tiles) {
                if(compact.geometry)
                    unique_geometries.insert(compact.geometry.get());
                if(compact.dependencies)
                    unique_dependencies.insert(compact.dependencies.get());
            }
            for(auto graph=node->contact_graph;graph;graph=graph->base) {
                if(!unique_contact_graphs.insert(graph.get()).second) break;
            }
            // Producer cursors, pending candidate vectors and workspaces are
            // mutated by worker threads while a task holds only its local
            // shared_ptr; node->mu does not protect those fields.  Memory
            // accounting must therefore treat producers as opaque allocation
            // owners.  Reading their inner vectors here raced with candidate
            // generation and could dereference a vector being reallocated.
            producer_count+=node->producers.size();
            producer_object_bytes+=node->producers.size()*sizeof(V2Producer);
        }
        size_t geometry_bytes=0;
        for(const Poly* geometry : unique_geometries)
            if(geometry) geometry_bytes+=estimated_poly_bytes(*geometry);
        size_t dependency_bytes=0;
        for(const CandidateDependencies* deps : unique_dependencies)
            if(deps) dependency_bytes+=estimated_dependencies_bytes(*deps);
        size_t contact_graph_bytes=0;
        for(const ContactGraphOverlay* graph : unique_contact_graphs)
            if(graph) contact_graph_bytes+=estimated_contact_graph_bytes(*graph);
        size_t index_bytes=0;
        {
            lock_guard lock(index_mu);
            index_bytes=index.estimated_bytes();
        }
        size_t catalog_cache_bytes=0;
        size_t catalog_cache_entries=0;
        {
            lock_guard lock(model.floating_catalog_cache_mutex);
            for(const auto& [key,catalog] : model.floating_catalog_cache) {
                ++catalog_cache_entries;
                catalog_cache_bytes+=key.capacity()*sizeof(uint64_t)+
                    sizeof(shared_ptr<const contact_events::Catalog>);
                if(catalog) catalog_cache_bytes+=catalog->estimated_bytes();
            }
            catalog_cache_bytes+=estimated_map_bytes(model.floating_catalog_cache);
        }
        size_t lookahead_cache_bytes=0;
        size_t lookahead_cache_entries=0;
        {
            lock_guard lock(model.box_lookahead_cover_cache_mutex);
            lookahead_cache_entries=model.box_lookahead_cover_cache.size();
            for(const auto& [owner,entry] : model.box_lookahead_cover_cache) {
                if(owner) unique_geometries.insert(owner);
                lookahead_cache_bytes+=sizeof(entry)+
                    entry.rectangles.capacity()*sizeof(array<double,4>);
            }
            lookahead_cache_bytes+=
                estimated_unordered_map_bytes(model.box_lookahead_cover_cache);
        }
        size_t contour_cache_bytes=0;
        size_t contour_anchor_entries=0,contour_contact_entries=0;
        {
            lock_guard lock(model.contour_anchor_cache_mutex);
            contour_anchor_entries=model.contour_anchor_cache.size();
            for(const auto& [form,faces] : model.contour_anchor_cache) {
                (void)form;
                contour_cache_bytes+=faces.capacity()*sizeof(SideFace);
            }
            contour_cache_bytes+=estimated_unordered_map_bytes(
                model.contour_anchor_cache);
        }
        {
            lock_guard lock(model.contour_contact_cache_mutex);
            contour_contact_entries=model.contour_contact_cache.size();
            for(const auto& [form,set] : model.contour_contact_cache) {
                (void)form;
                if(!set) continue;
                contour_cache_bytes+=sizeof(FeatureContactSet);
                contour_cache_bytes+=set->primitives.capacity()*
                    sizeof(ContactPrimitive);
            }
            contour_cache_bytes+=estimated_unordered_map_bytes(
                model.contour_contact_cache);
        }
        size_t polynomial_cache_bytes=0;
        size_t polynomial_pose_entries=0,polynomial_world_entries=0;
        {
            lock_guard lock(model.polynomial_cache_lock);
            polynomial_pose_entries=model.polynomial_pose_profiles.size();
            for(const auto& [key,profile] : model.polynomial_pose_profiles) {
                (void)key;
                if(profile) polynomial_cache_bytes+=
                    estimated_polynomial_profile_bytes(*profile);
            }
            polynomial_world_entries=model.polynomial_world_profiles.size();
            for(const auto& [owner,entry] : model.polynomial_world_profiles) {
                if(entry.owner) unique_geometries.insert(entry.owner.get());
                if(entry.profile) polynomial_cache_bytes+=
                    estimated_polynomial_profile_bytes(*entry.profile);
            }
            polynomial_cache_bytes+=estimated_map_bytes(
                model.polynomial_pose_profiles)+
                estimated_map_bytes(model.polynomial_world_profiles);
        }
        // Recompute geometry after cache caches may have added unique owners.
        geometry_bytes=0;
        for(const Poly* geometry : unique_geometries)
            if(geometry) geometry_bytes+=estimated_poly_bytes(*geometry);
        size_t malloc_arena=0,malloc_hblkhd=0,malloc_uordblks=0;
        size_t malloc_fordblks=0,malloc_keepcost=0;
#if defined(__linux__)
        {
            const struct mallinfo2 info=mallinfo2();
            malloc_arena=info.arena;
            malloc_hblkhd=info.hblkhd;
            malloc_uordblks=info.uordblks;
            malloc_fordblks=info.fordblks;
            malloc_keepcost=info.keepcost;
        }
#endif
        const size_t rss_kb=process_resident_kb();
        const size_t total_estimated=
            node_object_bytes+
            compact_layout_bytes+cold_layout_bytes+node_key_vector_bytes+
            node_retry_bytes+node_readd_bytes+node_operation_bytes+
            node_emitted_bytes+node_producer_map_bytes+
            producer_object_bytes+producer_pending_full_bytes+
            producer_pending_compact_bytes+producer_cursor_bytes+
            producer_workspace_bytes+producer_contact_group_workspace_bytes+
            producer_blocker_bytes+geometry_bytes+dependency_bytes+
            contact_graph_bytes+index_bytes+catalog_cache_bytes+
            lookahead_cache_bytes+contour_cache_bytes+polynomial_cache_bytes+
            g_live_tile_key_bytes.load(memory_order_relaxed);
        return Json(Json::Object{
            {"rss_kb",static_cast<int64_t>(rss_kb)},
            {"malloc_arena_bytes",static_cast<int64_t>(malloc_arena)},
            {"malloc_hblkhd_bytes",static_cast<int64_t>(malloc_hblkhd)},
            {"malloc_used_bytes",static_cast<int64_t>(
                malloc_uordblks+malloc_hblkhd)},
            {"malloc_free_bytes",static_cast<int64_t>(malloc_fordblks)},
            {"malloc_keepcost_bytes",static_cast<int64_t>(malloc_keepcost)},
            {"total_estimated_bytes",static_cast<int64_t>(total_estimated)},
            {"counts",Json(Json::Object{
                {"nodes",static_cast<int64_t>(node_count)},
                {"layout_tiles",static_cast<int64_t>(layout_tiles)},
                {"cold_layout_tiles",static_cast<int64_t>(cold_layout_tiles)},
                {"producers",static_cast<int64_t>(producer_count)},
                {"pending_full_candidates",static_cast<int64_t>(
                    pending_full_candidates)},
                {"pending_compact_candidates",static_cast<int64_t>(
                    pending_compact_candidates)},
                {"node_operation_entries",static_cast<int64_t>(
                    node_operation_entries)},
                {"node_emitted_poses",static_cast<int64_t>(
                    node_emitted_poses)},
                {"geometry_objects",static_cast<int64_t>(
                    unique_geometries.size())},
                {"dependency_objects",static_cast<int64_t>(
                    unique_dependencies.size())},
                {"contact_graph_overlays",static_cast<int64_t>(
                    unique_contact_graphs.size())},
                {"catalog_cache_entries",static_cast<int64_t>(
                    catalog_cache_entries)},
                {"lookahead_cache_entries",static_cast<int64_t>(
                    lookahead_cache_entries)},
                {"contour_anchor_entries",static_cast<int64_t>(
                    contour_anchor_entries)},
                {"contour_contact_entries",static_cast<int64_t>(
                    contour_contact_entries)},
                {"polynomial_pose_entries",static_cast<int64_t>(
                    polynomial_pose_entries)},
                {"polynomial_world_entries",static_cast<int64_t>(
                    polynomial_world_entries)},
                {"queue_pending",static_cast<int64_t>(queue_pending)},
                {"queue_deferred",static_cast<int64_t>(queue_deferred)},
                {"live_tile_key_count",static_cast<int64_t>(
                    g_live_tile_key_count.load(memory_order_relaxed))}
            })},
            {"types",Json(Json::Object{
                {"V2Node",static_cast<int64_t>(sizeof(V2Node))},
                {"V2Producer",static_cast<int64_t>(sizeof(V2Producer))},
                {"Tile",static_cast<int64_t>(sizeof(Tile))},
                {"CompactTile",static_cast<int64_t>(sizeof(CompactTile))},
                {"ColdTile",static_cast<int64_t>(sizeof(ColdTile))},
                {"CompactPendingCandidate",static_cast<int64_t>(
                    sizeof(CompactPendingCandidate))},
                {"V2RetryOp",static_cast<int64_t>(sizeof(V2RetryOp))},
                {"PlacementCursor",static_cast<int64_t>(
                    sizeof(PlacementCursor))},
                {"PlacementWorkspace",static_cast<int64_t>(
                    sizeof(PlacementWorkspace))},
                {"contact_groups_Workspace",static_cast<int64_t>(
                    sizeof(contact_groups::Workspace))}
            })},
            {"estimated_bytes",Json(Json::Object{
                {"node_objects",static_cast<int64_t>(node_object_bytes)},
                {"node_compact_layouts",static_cast<int64_t>(
                    compact_layout_bytes)},
                {"node_cold_layouts",static_cast<int64_t>(cold_layout_bytes)},
                {"node_key_vectors",static_cast<int64_t>(
                    node_key_vector_bytes)},
                {"node_retry_ops",static_cast<int64_t>(node_retry_bytes)},
                {"node_readd_queues",static_cast<int64_t>(node_readd_bytes)},
                {"node_operation_maps_sets",static_cast<int64_t>(
                    node_operation_bytes)},
                {"node_emitted_add_poses",static_cast<int64_t>(
                    node_emitted_bytes)},
                {"node_producer_maps",static_cast<int64_t>(
                    node_producer_map_bytes)},
                {"producer_objects",static_cast<int64_t>(
                    producer_object_bytes)},
                {"producer_pending_full",static_cast<int64_t>(
                    producer_pending_full_bytes)},
                {"producer_pending_compact",static_cast<int64_t>(
                    producer_pending_compact_bytes)},
                {"producer_cursor_sets_maps",static_cast<int64_t>(
                    producer_cursor_bytes)},
                {"producer_workspaces",static_cast<int64_t>(
                    producer_workspace_bytes)},
                {"producer_contact_group_workspaces",static_cast<int64_t>(
                    producer_contact_group_workspace_bytes)},
                {"producer_blockers",static_cast<int64_t>(
                    producer_blocker_bytes)},
                {"geometries",static_cast<int64_t>(geometry_bytes)},
                {"dependencies",static_cast<int64_t>(dependency_bytes)},
                {"contact_graphs",static_cast<int64_t>(contact_graph_bytes)},
                {"index",static_cast<int64_t>(index_bytes)},
                {"catalog_cache",static_cast<int64_t>(catalog_cache_bytes)},
                {"lookahead_cache",static_cast<int64_t>(
                    lookahead_cache_bytes)},
                {"contour_caches",static_cast<int64_t>(contour_cache_bytes)},
                {"polynomial_caches",static_cast<int64_t>(
                    polynomial_cache_bytes)},
                {"live_tile_keys",static_cast<int64_t>(
                    g_live_tile_key_bytes.load(memory_order_relaxed))}
            })}
        });
    };
    auto maybe_compact_pending_suffix=[&](V2Producer& producer) {
        if(!compact_pending_candidates_enabled) return;
        const bool was_compact=producer.pending_candidates_compact_active;
        compact_pending_candidate_suffix(producer,model,
            compact_pending_candidates_enabled,
            compact_pending_candidate_validate);
        if(!was_compact && producer.pending_candidates_compact_active) {
            compact_candidate_batches_compacted.fetch_add(
                1,memory_order_relaxed);
            compact_candidate_items_compacted.fetch_add(
                producer.pending_candidates_compact.size(),
                memory_order_relaxed);
        } else if(!producer.pending_candidates_compact_active &&
                  producer.pending_next<
                    producer.pending_candidates.size()) {
            compact_candidate_conversion_fallbacks.fetch_add(
                1,memory_order_relaxed);
        }
    };
    auto take_pending_candidate_checked=[&](V2Producer& producer)->Tile {
        if(producer.pending_candidates_compact_active)
            compact_candidate_items_materialized.fetch_add(
                1,memory_order_relaxed);
        return take_pending_candidate(producer,model);
    };

    auto node_over_height_limit=[&](const shared_ptr<V2Node>& node) {
        if(!height_repair_enabled || !node) return false;
        return mm2um(node->top_mm)>height_limit_um.load(memory_order_relaxed)+1;
    };
    auto node_above_hard_height_limit=[&](const shared_ptr<V2Node>& node) {
        if(!hard_height_prune || !node) return false;
        return mm2um(node->top_mm)>=height_limit_um.load(memory_order_relaxed);
    };
    auto tighten_height_limit=[&](double new_top_mm) {
        if(!height_repair_enabled && !hard_height_prune) return;
        const int64_t desired=mm2um(new_top_mm);
        int64_t current=height_limit_um.load(memory_order_relaxed);
        while(desired<current) {
            if(height_limit_um.compare_exchange_weak(current,desired,
                    memory_order_relaxed,memory_order_relaxed)) {
                height_limit_updates.fetch_add(1,memory_order_relaxed);
                break;
            }
        }
    };

    struct BeamLayerState {
        unordered_set<const V2Node*> admitted;
        unordered_set<const V2Node*> deferred_keys;
        vector<shared_ptr<V2Node>> deferred;
        size_t admitted_this_pass=0;
    };
    map<size_t,BeamLayerState> beam_layers;

    // Cheap beam score.  Lower tuple is better.
    //   1. lower current top
    //   2. less unusable free volume ("void")
    //   3. higher remaining-volume/free-volume pressure
    //   4. stable node id / key tie-break
    // The pressure term is a cheap surrogate for "few remaining candidate
    // poses"; exact candidate counts are intentionally not computed just for
    // scoring.
    auto beam_node_score=[&](const shared_ptr<V2Node>& node) {
        const double box_volume=max(1e-12,model.width*model.depth*model.input.boxH);
        const double free_volume=max(0.0,box_volume-node->used_volume_mm3);
        const double void_volume=max(0.0,free_volume-node->remaining_volume_mm3);
        const double pressure=node->remaining_volume_mm3/max(1e-12,free_volume);
        return tuple<double,double,double,uint64_t,uint64_t>{
            node->top_mm,void_volume,-pressure,
            static_cast<uint64_t>(node->id),node->key.hash};
    };

    auto beam_try_admit=[&](const shared_ptr<V2Node>& node)->bool {
        if(!beam_enabled || !node) return true;
        const size_t depth=node->part_count();
        lock_guard lock(beam_mu);
        if(strict_layer_barrier) {
            if(!strict_beam_add_phase.load(memory_order_relaxed))
                return true;  // post-beam local repair phase: no beam gate
            // Strict add-only layer barrier: every discovered node is recorded
            // in its exact layer, but only nodes selected for the active layer
            // may schedule add work.  Selection is done offline by the driver
            // after the previous layer is quiescent.
            auto& keys=strict_known_keys[depth];
            if(keys.insert(node.get()).second)
                strict_known[depth].push_back(node);
            return strict_active.contains(node.get());
        }
        auto& layer=beam_layers[depth];
        if(layer.admitted.contains(node.get())) return true;
        const size_t current_k=beam_k.load(memory_order_relaxed);
        if(layer.admitted_this_pass<current_k) {
            layer.admitted.insert(node.get());
            ++layer.admitted_this_pass;
            return true;
        }
        if(layer.deferred_keys.insert(node.get()).second) {
            layer.deferred.push_back(node);
            beam_deferred_nodes.fetch_add(1,memory_order_relaxed);
        }
        return false;
    };

    auto get_producer=[&](const shared_ptr<V2Node>& node,const ProducerKey& key) {
        lock_guard lock(node->mu);
        auto& producer=node->producers[key];
        if (!producer) producer=make_shared<V2Producer>();
        return producer;
    };
    auto erase_producer=[&](const shared_ptr<V2Node>& node,const ProducerKey& key) {
        lock_guard lock(node->mu);
        node->producers.erase(key);
    };
    auto trim_producer_caches=[&](V2Producer& producer) {
        producer.cursor.workspace.reset();
        producer.cursor.contact_group_workspace.reset();
        producer.cursor.floating_height_cache.clear();
    };

    auto remember_best=[&](const shared_ptr<V2Node>& node) {
        lock_guard lock(state_mu);
        result.unique_layouts++;
        const auto& layout=node->layout();
        bool better=false;
        if(!best_node) {
            better=true;
        } else if(layout.size()>best_node->part_count()) {
            // Part count is the primary completion signal.  Hardness only
            // breaks ties between equally deep partials.
            better=true;
        } else if(layout.size()==best_node->part_count()) {
            const double hardness_delta=
                node->placed_hardness_mm3-best_node->placed_hardness_mm3;
            if(hardness_delta>1e-6) better=true;
            else if(fabs(hardness_delta)<=1e-6 &&
                    layout_height(layout)<layout_height(best_node->layout()))
                better=true;
        }
        if (better) {
            result.best_layout=layout;
            best_node=node;
        }
        if(layout.size()<model.quantity) {
            const double layout_top=layout_height(layout);
            const bool more_parts=layout.size()>best_partial_parts;
            const bool same_parts=layout.size()==best_partial_parts;
            const bool harder=same_parts &&
                node->placed_hardness_mm3>
                    best_partial_hardness_mm3+1e-6;
            const bool lower=same_parts &&
                abs(node->placed_hardness_mm3-
                    best_partial_hardness_mm3)<=1e-6 &&
                layout_top<best_partial_top_mm-graph_epsilon;
            if(more_parts || harder || lower) {
                best_partial_parts=layout.size();
                best_partial_hardness_mm3=node->placed_hardness_mm3;
                best_partial_top_mm=layout_top;
            }
            const bool deepest_node=
                !deepest_partial_node ||
                layout.size()>deepest_partial_node->part_count() ||
                (layout.size()==deepest_partial_node->part_count() &&
                 node->top_mm<deepest_partial_node->top_mm-graph_epsilon);
            if(deepest_node) deepest_partial_node=node;
        }
        if(layout.size()>result.max_placed_layout.size())
            result.max_placed_layout=layout;
        result.max_placed=max(result.max_placed,layout.size());
        const double now=elapsed_seconds();
        if (result.first_advance_sec<0 && layout.size()>initial_placed)
            result.first_advance_sec=now;
        if (!result.first_part_count_sec.contains(layout.size())) {
            result.first_part_count_sec.emplace(layout.size(),now);
            cout<<"layout_graph_progress placed="<<layout.size()
                <<" seconds="<<now<<endl;
        }
    };

    // Add-type order is a strict hard-first frontier.  The input's explicit
    // priority_types come first; within each rank, Model's lazy_type_order is
    // volume-descending.  A target must never be scheduled while a harder
    // remaining target is still live, otherwise an already packed partial can
    // be filled with small parts and make a large board impossible forever.
    auto add_type_rank=[&](size_t type)->size_t {
        if(type<model.part_priority.size() && !model.lazy_type_order.empty())
            return model.part_priority[type];
        return type;
    };
    auto has_strictly_harder_live_target=[&](const shared_ptr<V2Node>& node,
                                              size_t target)->bool {
        if(!node || target>=model.input.parts.size()) return false;
        const auto remaining=v2_remaining_counts(model,node->layout());
        const size_t target_rank=add_type_rank(target);
        lock_guard lock(node->mu);
        for(size_t type=0;type<remaining.size();++type) {
            if(type==target || remaining[type]<=0) continue;
            if(type>=graph_hard_protected_type_mask.size() ||
               !graph_hard_protected_type_mask[type])
                continue;
            auto found=node->add_state.find(type);
            // A dead protected target still blocks easier inserts.  Only a
            // successfully completed target (state 2 without death reason)
            // releases the protected hard-first barrier.
            if(found!=node->add_state.end() && found->second==2 &&
               !node->add_dead_reason.contains(type))
                continue;
            if(add_type_rank(type)<target_rank) return true;
        }
        return false;
    };

    // Assigned after schedule_move() is defined.  schedule_add_type() may run
    // later from worker threads, by which point this std::function is ready.
    std::function<void(const shared_ptr<V2Node>&)> request_height_repair;

    auto schedule_add_type=[&](const shared_ptr<V2Node>& node,size_t target,
                               bool force_boost) {
        const Layout node_layout=node->layout();
        if(!node || node->search_exhausted.load(memory_order_relaxed))
            return;
        {
            lock_guard lock(node->mu);
            if(node->add_frontier_closed) return;
        }
        if(hard_height_prune && node &&
           (node->obsolete.load(memory_order_relaxed) ||
            node_above_hard_height_limit(node))) {
            node->obsolete.store(true,memory_order_relaxed);
            return;
        }
        if(node_over_height_limit(node)) {
            if(strict_layer_barrier && strict_beam_add_phase.load(memory_order_relaxed)) {
                strict_height_pruned_nodes.fetch_add(1,memory_order_relaxed);
                return;
            }
            request_height_repair(node);
            return;
        }
        if(beam_enabled && !beam_try_admit(node)) {
            lock_guard lock(node->mu);
            node->beam_pending_add_targets.insert(target);
            return;
        }
        if(internal_lns_enabled &&
           has_strictly_harder_live_target(node,target)) {
            add_type_order_holds.fetch_add(1,memory_order_relaxed);
            return;
        }
        {
            lock_guard lock(node->mu);
            if(node->add_dead_reason.contains(target)) return;
            auto found=node->add_state.find(target);
            if (found!=node->add_state.end()) {
                if (found->second==1) {
                    // The producer cursor already exists.  Reuse it and raise
                    // its priority on the next continuation instead of
                    // duplicating the target task.
                    node->add_boost_requested[target]=true;
                    return;
                }
                if (found->second==2) return;
            }
            node->add_state[target]=1;
            if (force_boost) node->add_boost_requested[target]=true;
        }
        {
            lock_guard lock(result_mu);
            if (target<result.type_attempts.size()) ++result.type_attempts[target];
        }
        const ProducerKey producer_key{V2TaskKind::AddNext,
            static_cast<uint64_t>(target),0,0};
        V2Task task;
        task.node=node;
        task.producer=get_producer(node,producer_key);
        task.kind=V2TaskKind::AddNext;
        task.target_type=target;
        task.force_boost=force_boost;
        if(event_log.enabled) {
            ostringstream j;
            j<<"{\"t\":"<<fixed<<setprecision(6)<<elapsed_seconds()
             <<",\"event\":\"schedule_add\""
             <<",\"node_id\":"<<node->id
             <<",\"parts\":"<<node->part_count()
             <<",\"target_type_index\":"<<static_cast<long long>(target)
             <<",\"force_boost\":"<<(force_boost?"true":"false")
             <<"}";
            event_log.log(j.str());
        }
        if (!submit_task(move(task),true)) {
            {
                lock_guard lock(node->mu);
                node->add_state[target]=3;
                node->producers.erase(producer_key);
            }
            unfinished_generations.fetch_add(1,memory_order_relaxed);
        }
    };

    auto schedule_add=[&](const shared_ptr<V2Node>& node) {
        if(!node) return;
        {
            lock_guard lock(node->mu);
            if(node->add_frontier_closed ||
               node->search_exhausted.load(memory_order_relaxed))
                return;
        }
        const Layout node_layout=node->layout();
        if(hard_height_prune && node &&
           (node->obsolete.load(memory_order_relaxed) ||
            node_above_hard_height_limit(node))) {
            node->obsolete.store(true,memory_order_relaxed);
            return;
        }
        if(node_over_height_limit(node)) {
            request_height_repair(node);
            return;
        }
        auto target=v2_next_type(model,node_layout);
        // Skip targets already proven add-dead on this immutable node.
        if(target) {
            bool dead=false;
            {
                lock_guard lock(node->mu);
                dead=node->add_dead_reason.contains(*target);
            }
            if(dead) {
                const auto remaining=v2_remaining_counts(model,node_layout);
                optional<size_t> next;
                auto consider=[&](size_t type) {
                    if(next || type>=remaining.size() || remaining[type]<=0)
                        return;
                    lock_guard lock(node->mu);
                    if(!node->add_dead_reason.contains(type)) next=type;
                };
                if(!model.lazy_type_order.empty())
                    for(size_t type : model.lazy_type_order) consider(type);
                for(size_t type=0;!next && type<remaining.size();++type)
                    consider(type);
                target=next;
            }
        }
        if (!target) {
            if(event_log.enabled) {
                ostringstream j;
                j<<"{\"t\":"<<fixed<<setprecision(6)<<elapsed_seconds()
                 <<",\"event\":\"schedule_add_none\""
                 <<",\"node_id\":"<<node->id
                 <<",\"parts\":"<<node->part_count()<<"}";
                event_log.log(j.str());
            }
            return;
        }
        // Configured endgame fillers may take earlier slots when the trigger
        // type is close to the inventory frontier.  This is policy data, not a
        // hardcoded game rule.
        if (endgame_fill.trigger_type==*target && endgame_fill.within_parts<=model.quantity &&
            node->part_count()+endgame_fill.within_parts>=model.quantity) {
            const auto remaining=v2_remaining_counts(model,node_layout);
            for (const size_t filler : endgame_fill.fill_types) {
                if (filler<remaining.size() && remaining[filler]>0) {
                    schedule_add_type(node,filler,true);
                    return;
                }
            }
        }
        if(graph_type_branch_limit<=1) {
            schedule_add_type(node,*target,node->freed_space);
            return;
        }
        // Multi-type frontier: keep the large/difficult types first, but do
        // not hard-prune the alternative insertion orders.  Candidate
        // generation is still lazy and deduplicated per (node,target).
        const auto remaining=v2_remaining_counts(model,node_layout);
        const auto ordered=model.lazy_type_order.empty()
            ? vector<size_t>{} : model.lazy_type_order;
        size_t scheduled=0;
        auto already_scheduled=[&](size_t type) {
            lock_guard lock(node->mu);
            const auto found=node->add_state.find(type);
            return found!=node->add_state.end() &&
                   (found->second==1 || found->second==2);
        };
        auto try_schedule=[&](size_t type,bool boost) {
            if(scheduled>=graph_type_branch_limit) return;
            if(type>=remaining.size() || remaining[type]<=0) return;
            if(already_scheduled(type)) return;
            schedule_add_type(node,type,boost);
            ++scheduled;
        };
        // The primary (largest/difficult) type gets a boost and always has the
        // first slot; alternative insertion orders fill the remaining slots.
        try_schedule(*target,true);
        for(size_t type : ordered) {
            if(scheduled>=graph_type_branch_limit) break;
            if(type!=*target) try_schedule(type,false);
        }
        for(size_t type=0;type<remaining.size() && scheduled<graph_type_branch_limit;++type) {
            if(type!=*target) try_schedule(type,false);
        }
    };

    auto schedule_blocker_scan=[&](const shared_ptr<V2Node>& node,size_t target) {
        const Layout node_layout=node->layout();
        if(hard_height_prune && node &&
           (node->obsolete.load(memory_order_relaxed) ||
            node_above_hard_height_limit(node))) {
            node->obsolete.store(true,memory_order_relaxed);
            return;
        }
        if(strict_layer_barrier && strict_beam_add_phase.load(memory_order_relaxed)) {
            strict_suppressed_local_tasks.fetch_add(1,memory_order_relaxed);
            return;
        }
        {
            lock_guard lock(node->mu);
            if (node->blocker_queued_by_type.contains(target) ||
                node->blocker_complete_by_type.contains(target) ||
                node->blocker_unfinished_by_type.contains(target)) return;
            node->blocker_queued_by_type.insert(target);
        }
        blocker_scan_schedules.fetch_add(1,memory_order_relaxed);
        const ProducerKey producer_key{V2TaskKind::BlockerScan,
            static_cast<uint64_t>(target),0,0};
        V2Task task;
        task.node=node;
        task.producer=get_producer(node,producer_key);
        task.kind=V2TaskKind::BlockerScan;
        task.target_type=target;
        if (!submit_task(move(task),false)) {
            {
                lock_guard lock(node->mu);
                node->blocker_queued_by_type.erase(target);
                node->blocker_unfinished_by_type.insert(target);
                node->producers.erase(producer_key);
            }
            unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
        }
    };

    auto schedule_move=[&](const shared_ptr<V2Node>& node,size_t move_index,
                            size_t continuation_target,bool force_boost,
                            bool repair_move=false)->bool {
        const Layout node_layout=node->layout();
        if(hard_height_prune && node &&
           (node->obsolete.load(memory_order_relaxed) ||
            node_above_hard_height_limit(node))) {
            node->obsolete.store(true,memory_order_relaxed);
            return false;
        }
        if(strict_layer_barrier && strict_beam_add_phase.load(memory_order_relaxed)) {
            strict_suppressed_local_tasks.fetch_add(1,memory_order_relaxed);
            return false;
        }
        if (move_index>=node->part_count()) return false;
        const size_t moved_type=node_layout[move_index].type;
        uint64_t key=1469598103934665603ULL;
        auto mix=[&](uint64_t value){key=(key^value)*1099511628211ULL;key^=key>>29;};
        mix(static_cast<uint64_t>(move_index));
        mix(static_cast<uint64_t>(moved_type));
        mix(continuation_target==numeric_limits<size_t>::max()?0:continuation_target+1);
        {
            lock_guard lock(node->mu);
            auto found=node->move_state.find(key);
            if (found!=node->move_state.end() && found->second!=0) return false;
            node->move_state[key]=1;
        }
        move_tasks_scheduled.fetch_add(1,memory_order_relaxed);
        const ProducerKey producer_key{V2TaskKind::MoveOne,key,0,0};
        V2Task task;
        task.node=node;
        task.producer=get_producer(node,producer_key);
        task.kind=V2TaskKind::MoveOne;
        task.target_type=moved_type;
        task.continuation_target=continuation_target;
        task.move_index=move_index;
        task.force_boost=force_boost;
        task.repair_move=repair_move;
        if (!submit_task(move(task),true)) {
            {
                lock_guard lock(node->mu);
                node->move_state[key]=3;
                node->producers.erase(producer_key);
            }
            unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
            return false;
        }
        return true;
    };

    request_height_repair=[&](const shared_ptr<V2Node>& node) {
        const Layout node_layout=node->layout();
        if(!height_repair_enabled || !node || !node_over_height_limit(node)) return;
        {
            lock_guard lock(node->mu);
            if(node->height_repair_requested) return;
            node->height_repair_requested=true;
        }
        height_repair_nodes_started.fetch_add(1,memory_order_relaxed);
        vector<size_t> order(node->part_count());
        iota(order.begin(),order.end(),size_t{0});
        sort(order.begin(),order.end(),[&](size_t a,size_t b) {
            const double ta=node_layout[a].top(),tb=node_layout[b].top();
            if(abs(ta-tb)>graph_epsilon) return ta>tb;
            return node_layout[a].type<node_layout[b].type;
        });
        const size_t count=min(order.size(),height_repair_max_moves);
        {
            lock_guard lock(node->mu);
            node->height_repair_moves_expected=count;
        }
        size_t scheduled=0;
        for(size_t i=0;i<count;++i) {
            if(schedule_move(node,order[i],numeric_limits<size_t>::max(),true,true)) {
                ++scheduled;
                height_repair_moves_scheduled.fetch_add(1,memory_order_relaxed);
            }
        }
        if(scheduled==0) {
            height_repair_failed_nodes.fetch_add(1,memory_order_relaxed);
            lock_guard lock(node->mu);
            node->height_repair_exhausted=true;
        }
    };

    auto schedule_neighbor_scan=[&](const shared_ptr<V2Node>& node,
                                    const Key& remaining,size_t part_type,
                                    size_t target_type,bool force_boost) {
        const Layout node_layout=node->layout();
        if(hard_height_prune && node &&
           (node->obsolete.load(memory_order_relaxed) ||
            node_above_hard_height_limit(node))) {
            node->obsolete.store(true,memory_order_relaxed);
            return;
        }
        if(strict_layer_barrier && strict_beam_add_phase.load(memory_order_relaxed)) {
            strict_suppressed_local_tasks.fetch_add(1,memory_order_relaxed);
            return;
        }
        uint64_t key=remaining.hash;
        auto mix=[&](uint64_t value){key=(key^value)*1099511628211ULL;key^=key>>29;};
        mix(static_cast<uint64_t>(part_type));
        mix(static_cast<uint64_t>(target_type));
        {
            lock_guard lock(node->mu);
            auto found=node->neighbor_state.find(key);
            if (found!=node->neighbor_state.end() && found->second!=0) return;
            node->neighbor_state[key]=1;
        }
        const ProducerKey producer_key{V2TaskKind::NeighborScan,key,0,0};
        auto producer=get_producer(node,producer_key);
        producer->neighbor_remaining=remaining;
        producer->neighbor_part_type=part_type;
        producer->neighbor_offset=0;
        V2Task task;
        task.node=node;
        task.producer=move(producer);
        task.kind=V2TaskKind::NeighborScan;
        task.target_type=target_type;
        task.force_boost=force_boost;
        if (!submit_task(move(task),false)) {
            {
                lock_guard lock(node->mu);
                node->neighbor_state[key]=3;
                node->producers.erase(producer_key);
            }
            unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
        }
    };

    uint64_t incumbent_files_written=0;
    auto record_solution=[&](const Layout& floating,Layout settled) {
        lock_guard lock(state_mu);
        const double lift=layout_height(settled)-model.input.boxH;
        const bool closes_lid=lift<=graph_epsilon;
        const double lid=closes_lid ? 0. : lift;
        if (result.found && (result.zero_lid_reached || (!closes_lid &&
            lid>=max(0.,layout_height(result.solution)-model.input.boxH)-graph_epsilon)))
            return false;
        // Persist the incumbent before changing the live threshold.  This
        // makes an improvement durable even if the run is later interrupted,
        // and guarantees that the just-found layout is recorded before its own
        // top height becomes an obsolete threshold.
        if(!output_dir.empty()) {
            try {
                Json saved(Json::Object{});
                saved["schema"]="face-layout-poses/v1";
                saved["placements"]=model.encode(settled);
                saved["height_mm"]=layout_height(settled);
                saved["lid_lift_mm"]=lift;
                const string text=json_dump(saved,2);
                write_text_atomic((fs::path(output_dir)/"best-layout.json").string(),text);
                ++incumbent_files_written;
                ostringstream name;
                name<<"incumbent-"<<setw(2)<<setfill('0')<<incumbent_files_written
                    <<"-lid-"<<fixed<<setprecision(3)<<lid<<".json";
                write_text_atomic((fs::path(output_dir)/name.str()).string(),text);
            } catch(const exception& error) {
                cerr<<"incumbent_persist_failed: "<<error.what()<<endl;
            }
        }
        result.found=true;
        result.zero_lid_reached=closes_lid;
        result.solution=move(settled);
        result.floating_solution=floating;
        last_incumbent_expanded.store(expanded.load(memory_order_relaxed),
                                      memory_order_relaxed);
        wall_consecutive_escapes.store(0,memory_order_relaxed);
        // Every improved complete layout tightens the partial-layout repair
        // threshold.  All nodes above it now enter repair-only mode instead of
        // continuing to add parts.
        tighten_height_limit(layout_height(result.solution));
        if (hard_height_prune && !use_node_frontier) {
            const size_t purged=queue->purge_if([&](const V2Task& task) {
                return task.node &&
                    (task.node->obsolete.load(memory_order_relaxed) ||
                     mm2um(task.node->top_mm)>=
                         height_limit_um.load(memory_order_relaxed));
            });
            obsolete_task_purge_count.fetch_add(purged,memory_order_relaxed);
        }
        if (model.improve_after_solution)
            result.improvements.push_back({elapsed_seconds(),lid,result.solution});
        cout<<"layout_graph_incumbent parts="<<floating.size()<<" lid_lift_mm="<<lid
            <<" seconds="<<elapsed_seconds()<<endl;
        if(event_log.enabled) {
            ostringstream j;
            j<<"{\"t\":"<<fixed<<setprecision(6)<<elapsed_seconds()
             <<",\"event\":\"solution\""
             <<",\"parts\":"<<floating.size()
             <<",\"lid_lift_mm\":"<<lid
             <<",\"local_top_mm\":"<<layout_height(result.solution)
             <<",\"zero_lid\":"<<(closes_lid?"true":"false")
             <<",\"improve_after_solution\":"<<(model.improve_after_solution?"true":"false")
             <<"}";
            event_log.log(j.str(),true);
        }
        if (closes_lid || !model.improve_after_solution) stop.store(true,memory_order_relaxed);
        frontier_notify_all();
        return true;
    };

    auto register_node=[&](Layout layout,const string& operation,
                           const shared_ptr<V2Node>& parent,size_t target_type,
                           size_t removed_type,size_t continuation_target,
                           bool already_validated,
                           const shared_ptr<V2Node>& contact_graph_source)->
                           pair<shared_ptr<V2Node>,bool> {
        if (!v2_inventory_ok(model,layout)) return {nullptr,false};
        if (hard_height_prune) {
            if (parent && parent->obsolete.load(memory_order_relaxed)) {
                height_pruned_child_count.fetch_add(1,memory_order_relaxed);
                return {nullptr,false};
            }
            const double layout_top=layout_height(layout);
            if (mm2um(layout_top)>=
                height_limit_um.load(memory_order_relaxed)) {
                height_pruned_child_count.fetch_add(1,memory_order_relaxed);
                if (v2_inventory_complete(model,layout))
                    complete_threshold_rejection_count.fetch_add(
                        1,memory_order_relaxed);
                return {nullptr,false};
            }
        }
        // Compaction requires a canonical tile key for every placement.  It is
        // also exactly the representation used by the graph index and by
        // on-demand Tile/Layout hydration.
        for(auto& tile : layout) {
            if(!tile.exact_key)
                tile.exact_key=make_shared<const HashedTileKey>(
                    tile_key(tile,tile.poly()));
        }
        const Key key=model.key(layout);

        shared_ptr<const ContactGraphOverlay> contact_graph;
        V2ContactGraphState contact_graph_state=V2ContactGraphState::Disabled;
        size_t contact_graph_added_edges=0;
        size_t contact_graph_removed_edges=0;
        if(model.contact_provenance) {
            size_t pending_count=0;
            size_t pending_index=numeric_limits<size_t>::max();
            for(size_t i=0;i<layout.size();++i) {
                if(!layout[i].dependencies ||
                   layout[i].dependencies->pending_edges.empty()) continue;
                ++pending_count;
                pending_index=i;
            }
            vector<ResolvedContactEdgeProvenance> resolved_pending;
            V2ContactGraphFallbackReason fallback_reason=
                V2ContactGraphFallbackReason::UnsupportedOperation;
            auto graph_parent=parent;
            if(operation=="lns_seed" && contact_graph_source)
                graph_parent=contact_graph_source;
            if(graph_parent &&
               graph_parent->contact_graph_state!=V2ContactGraphState::Exact)
                fallback_reason=V2ContactGraphFallbackReason::ParentNotExact;
            auto resolve_pending_tile=[&](size_t tile_index,size_t owner_limit)->bool {
                if(tile_index>=layout.size() || !layout[tile_index].dependencies)
                    return true;
                const ContactEndpointId source=tile_contact_endpoint(layout[tile_index]);
                for(const auto& pending : layout[tile_index].dependencies->pending_edges) {
                    ResolvedContactEdgeProvenance resolved;
                    resolved.source=source;
                    if(pending.owner==numeric_limits<uint16_t>::max()) {
                        resolved.target=container_contact_endpoint();
                    } else if(pending.owner<owner_limit) {
                        resolved.target=tile_contact_endpoint(layout[pending.owner]);
                    } else {
                        return false;
                    }
                    resolved.feature_id=pending.feature_id;
                    resolved.gap_um=pending.gap_um;
                    resolved.kind=pending.kind;
                    resolved_pending.push_back(resolved);
                }
                return true;
            };
            auto intern_resolved_pending=[&]() {
                vector<uint32_t> ids;
                ids.reserve(resolved_pending.size());
                for(const auto& edge : resolved_pending)
                    ids.push_back(intern_resolved_contact_edge(edge));
                sort(ids.begin(),ids.end());
                ids.erase(unique(ids.begin(),ids.end()),ids.end());
                return ids;
            };
            bool exact=false;
            if(operation=="root" && !parent) {
                if(pending_count==0 && layout.empty()) {
                    contact_graph=make_contact_graph_overlay(nullptr,{});
                    exact=true;
                } else if(pending_count>0) {
                    fallback_reason=V2ContactGraphFallbackReason::RootHasPending;
                } else {
                    // A non-empty layout seed has no candidate-local
                    // provenance from which to reconstruct its contact graph.
                    fallback_reason=
                        V2ContactGraphFallbackReason::RootLayoutNeedsProvenance;
                }
            } else if(graph_parent &&
                      graph_parent->contact_graph_state==V2ContactGraphState::Exact) {
                if(operation=="add") {
                    const bool pending_ok=pending_count==0 ||
                        (pending_count==1 && pending_index+1==layout.size());
                    if(pending_ok && parent &&
                       layout.size()==parent->part_count()+1) {
                        const bool resolved=pending_count==0 ||
                            resolve_pending_tile(pending_index,layout.size()-1);
                        if(resolved) {
                            auto added=intern_resolved_pending();
                            contact_graph_added_edges=added.size();
                            contact_graph=added.empty()?parent->contact_graph:
                                make_contact_graph_overlay(parent->contact_graph,
                                                           move(added));
                            exact=true;
                        } else {
                            fallback_reason=V2ContactGraphFallbackReason::ResolveFailed;
                        }
                    } else {
                        fallback_reason=V2ContactGraphFallbackReason::PendingMismatch;
                    }
                } else if(operation=="remove" ||
                          operation=="escape_remove" ||
                          operation=="lns_seed" ||
                          operation=="move") {
                    const bool pending_ok=pending_count==0 ||
                        (operation=="move" && pending_count==1 &&
                         pending_index+1==layout.size());
                    bool resolved=pending_ok;
                    if(!pending_ok)
                        fallback_reason=V2ContactGraphFallbackReason::PendingMismatch;
                    if(resolved && operation=="move" && pending_count==1)
                        resolved=resolve_pending_tile(pending_index,layout.size()-1);
                    if(!resolved && pending_ok)
                        fallback_reason=V2ContactGraphFallbackReason::ResolveFailed;
                    if(resolved) {
                        const auto child_endpoints=layout_contact_endpoints(layout);
                        auto parent_edges=materialize_contact_graph(
                            graph_parent->contact_graph);
                        vector<uint32_t> keep;
                        vector<uint32_t> removed;
                        keep.reserve(parent_edges.size());
                        bool edge_lookup_ok=true;
                        for(uint32_t edge_id : parent_edges) {
                            auto evidence=contact_edge_provenance_lookup(edge_id);
                            if(!evidence) { edge_lookup_ok=false; break; }
                            if(contact_endpoint_in_sorted(child_endpoints,
                                                          evidence->source) &&
                               contact_endpoint_in_sorted(child_endpoints,
                                                          evidence->target)) {
                                keep.push_back(edge_id);
                            } else {
                                removed.push_back(edge_id);
                            }
                        }
                        if(!edge_lookup_ok)
                            fallback_reason=V2ContactGraphFallbackReason::EdgeLookupFailed;
                        if(edge_lookup_ok) {
                            auto added=intern_resolved_pending();
                            if(!keep.empty()) {
                                sort(keep.begin(),keep.end());
                                keep.erase(unique(keep.begin(),keep.end()),keep.end());
                                vector<uint32_t> filtered;
                                filtered.reserve(added.size());
                                for(uint32_t edge_id : added)
                                    if(!binary_search(keep.begin(),keep.end(),edge_id))
                                        filtered.push_back(edge_id);
                                added=move(filtered);
                            }
                            contact_graph_added_edges=added.size();
                            contact_graph_removed_edges=removed.size();
                            if(added.empty() && removed.empty()) {
                                contact_graph=graph_parent->contact_graph;
                            } else {
                                contact_graph=make_contact_graph_overlay(
                                    graph_parent->contact_graph,move(added),move(removed));
                            }
                            exact=true;
                        }
                    }
                }
            }
            if(!exact) {
                contact_graph_state=V2ContactGraphState::LazyFallback;
                contact_graph.reset();
                contact_graph_added_edges=0;
                contact_graph_removed_edges=0;
                switch(fallback_reason) {
                    case V2ContactGraphFallbackReason::ParentNotExact:
                        contact_graph_fallback_parent_not_exact.fetch_add(
                            1,memory_order_relaxed); break;
                    case V2ContactGraphFallbackReason::UnsupportedOperation:
                        contact_graph_fallback_unsupported_operation.fetch_add(
                            1,memory_order_relaxed); break;
                    case V2ContactGraphFallbackReason::PendingMismatch:
                        contact_graph_fallback_pending_mismatch.fetch_add(
                            1,memory_order_relaxed); break;
                    case V2ContactGraphFallbackReason::ResolveFailed:
                        contact_graph_fallback_resolve_failed.fetch_add(
                            1,memory_order_relaxed); break;
                    case V2ContactGraphFallbackReason::EdgeLookupFailed:
                        contact_graph_fallback_edge_lookup_failed.fetch_add(
                            1,memory_order_relaxed); break;
                    case V2ContactGraphFallbackReason::RootHasPending:
                        contact_graph_fallback_root_has_pending.fetch_add(
                            1,memory_order_relaxed); break;
                    case V2ContactGraphFallbackReason::RootLayoutNeedsProvenance:
                        contact_graph_fallback_root_layout_needs_provenance.fetch_add(
                            1,memory_order_relaxed); break;
                    default: break;
                }
            } else {
                contact_graph_state=V2ContactGraphState::Exact;
                if(operation=="root")
                    contact_graph_exact_root_nodes.fetch_add(1,memory_order_relaxed);
                else if(operation=="add")
                    contact_graph_exact_add_nodes.fetch_add(1,memory_order_relaxed);
                else
                    contact_graph_exact_structural_nodes.fetch_add(
                        1,memory_order_relaxed);
            }
            // Candidate-local pending edges are never retained after node
            // registration.  Exact nodes transferred them into the overlay;
            // fallback nodes explicitly discard unproven topology.
            for(auto& tile : layout) {
                if(!tile.dependencies) continue;
                if(tile.dependencies->pending_edges.empty() &&
                   tile.dependencies->contact_edge_ids.empty()) continue;
                auto normalized=make_shared<CandidateDependencies>(
                    *tile.dependencies);
                normalized->pending_edges.clear();
                normalized->contact_edge_ids.clear();
                tile.dependencies=move(normalized);
            }
        }
        const V2IdentityKey identity_key{key,
            contact_graph_state==V2ContactGraphState::Exact && contact_graph?
                contact_graph->edge_set_hash:0,
            static_cast<uint8_t>(contact_graph_state)};
        {
            lock_guard lock(index_mu);
            auto existing=index.lookup_full(identity_key);
            if (!existing.empty()) {
                duplicate_edges.fetch_add(1,memory_order_relaxed);
                return {existing.front(),false};
            }
        }
        if (!already_validated && !v2_validate_floating_layout(model,layout))
            return {nullptr,false};
        if (created_node_count.fetch_add(1,memory_order_relaxed)>=max_graph_nodes) {
            resource_limit_hit.store(true,memory_order_relaxed);
            stop.store(true,memory_order_relaxed);
            return {nullptr,false};
        }
        auto node=make_shared<V2Node>();
        node->cold_model=&model;
        node->compact_layout=make_compact_layout(layout);
        node->contact_graph=move(contact_graph);
        node->contact_graph_state=contact_graph_state;
        node->contact_graph_hash=
            contact_graph_state==V2ContactGraphState::Exact && node->contact_graph?
                node->contact_graph->edge_set_hash:0;
        node->contact_graph_added_edges=static_cast<uint32_t>(
            min<size_t>(contact_graph_added_edges,
                        numeric_limits<uint32_t>::max()));
        node->contact_graph_removed_edges=static_cast<uint32_t>(
            min<size_t>(contact_graph_removed_edges,
                        numeric_limits<uint32_t>::max()));
        node->top_mm=layout_height(layout);
        {
            const auto remaining=v2_remaining_counts(model,layout);
            for(size_t t=0;t<node->part_count();++t) {
                const size_t type=layout[t].type;
                if(type<model.part_volumes_mm3.size())
                    node->used_volume_mm3+=model.part_volumes_mm3[type];
                if(type<part_hardness_mm3.size())
                    node->placed_hardness_mm3+=part_hardness_mm3[type];
            }
            for(size_t type=0;type<remaining.size();++type) {
                if(type<model.part_volumes_mm3.size() && remaining[type]>0)
                    node->remaining_volume_mm3+=
                        model.part_volumes_mm3[type]*remaining[type];
            }
        }
        node->key=key;
        node->parent=parent;
        node->discovery_operation=operation;
        node->target_type=target_type;
        node->removed_type=removed_type;
        node->continuation_target=continuation_target;
        node->escape_epoch=parent ? parent->escape_epoch : 0;
        node->direction_epoch=parent ? parent->direction_epoch : 0;
        node->freed_space=(operation=="remove" || operation=="escape_remove" ||
                           operation=="lns_seed");
        if(operation=="remove" && parent &&
           ((targeted_pair_types.contains(continuation_target)) ||
            !parent->readd_queue.empty())) {
            node->readd_queue=parent->readd_queue;
            if(removed_type!=numeric_limits<size_t>::max())
                node->readd_queue.push_back(removed_type);
        }
        vector<shared_ptr<V2Node>> known_neighbors;
        {
            lock_guard lock(index_mu);
            node->id=next_node_id++;
            auto inserted=index.insert(node);
            if (!inserted.inserted) {
                duplicate_edges.fetch_add(1,memory_order_relaxed);
                return {inserted.node,false};
            }
            visited.insert(node->key);
            bool truncated=false;
            known_neighbors=index.neighbors(node,16,&truncated);
        }
        {
            lock_guard lock(result_mu);
            if (operation=="add") add_edges.fetch_add(1,memory_order_relaxed);
            if (operation=="remove") remove_edges.fetch_add(1,memory_order_relaxed);
            if (parent) {
                validated_rearrangements.fetch_add(1,memory_order_relaxed);
                accepted_rearrangements.fetch_add(1,memory_order_relaxed);
                if (operation=="add") result.single_step_add_edges++;
                if (operation=="remove") result.single_step_remove_edges++;
                if (operation=="move") result.executed_move_edges++;
            }
            for (const auto& neighbor : known_neighbors) {
                if (neighbor->part_count()==node->part_count() &&
                    neighbor->part_count()!=0) {
                    // Same-size neighbors from the same Drop bucket are move
                    // edges.  Count each undirected pair once.
                    const size_t lo=min(node->id,neighbor->id);
                    const size_t hi=max(node->id,neighbor->id);
                    static thread_local set<pair<size_t,size_t>> counted;
                    if (counted.insert({lo,hi}).second) ++result.single_step_move_edges;
                }
            }
        }
        {
            lock_guard lock(event_mu);
            registered_nodes.fetch_add(1,memory_order_relaxed);
            if (operation=="add" || operation=="remove" || operation=="move" ||
                operation=="root" || operation=="lns_seed") {
                if(result.node_events.size()<node_event_limit) {
                LayoutGraphNodeEvent event;
                event.id=node->id;
                event.parent_id=parent ? parent->id : numeric_limits<size_t>::max();
                event.operation=operation;
                event.target_type=target_type;
                event.parts=node->part_count();
                event.elapsed_sec=elapsed_seconds();
                event.layout=layout;
                result.node_events.push_back(move(event));
                }
                // End-to-end move->add diagnostics must not depend on the
                // bounded node-event ring.  In a heavily constrained graph the
                // first productive move can occur after thousands of nodes, so
                // record the chain independently of node_event_limit.
                if (operation=="add" && parent &&
                    parent->discovery_operation=="move" &&
                    parent->continuation_target==target_type &&
                    result.move_then_add_chain.empty()) {
                    LayoutGraphNodeEvent chain_event;
                    chain_event.id=node->id;
                    chain_event.parent_id=parent->id;
                    chain_event.operation=operation;
                    chain_event.target_type=target_type;
                    chain_event.parts=node->part_count();
                    chain_event.elapsed_sec=elapsed_seconds();
                    chain_event.layout=layout;
                    if (auto ancestors=v2_ancestor_chain(parent,7)) {
                        result.move_then_add_chain=move(*ancestors);
                        result.move_then_add_chain.push_back(
                            move(chain_event));
                    }
                }
            }
            if (result.floating_node_examples.size()<4 &&
                v2_layout_has_floating_part(layout)) {
                LayoutGraphNodeEvent event;
                event.id=node->id;
                event.parent_id=parent ? parent->id : numeric_limits<size_t>::max();
                event.operation=operation;
                event.target_type=target_type;
                event.parts=node->part_count();
                event.elapsed_sec=elapsed_seconds();
                event.layout=layout;
                result.floating_node_examples.push_back(move(event));
            }
            if (operation=="remove" && parent &&
                result.remove_preservation_examples.size()<4) {
                auto removal=layout_graph_make_audit("remove",removed_type,
                    parent->layout(),layout,elapsed_seconds(),true);
                result.remove_preservation_examples.push_back(move(removal));
            }
            if (operation=="move" && parent && result.move_examples.size()<4) {
                auto move_audit=layout_graph_make_audit("move",target_type,
                    parent->layout(),layout,elapsed_seconds(),true);
                result.move_examples.push_back(move(move_audit));
            }
        }
        remember_best(node);
        if(event_log.enabled) {
            ostringstream j;
            j<<"{\"t\":"<<fixed<<setprecision(6)<<elapsed_seconds()
             <<",\"event\":\"node\""
             <<",\"node_id\":"<<node->id
             <<",\"parent_id\":"<<(parent?static_cast<long long>(parent->id):-1LL)
             <<",\"op\":\""<<graph_log_json_string(operation)<<"\""
             <<",\"target_type\":"<<graph_type_json(target_type)
             <<",\"target_type_index\":"<<(target_type<model.input.parts.size()?static_cast<long long>(target_type):-1LL)
             <<",\"removed_type\":"<<graph_type_json(removed_type)
             <<",\"removed_type_index\":"<<(removed_type<model.input.parts.size()?static_cast<long long>(removed_type):-1LL)
             <<",\"parts\":"<<node->part_count()
             <<",\"top_mm\":"<<node->top_mm
             <<",\"remaining_volume_mm3\":"<<node->remaining_volume_mm3
             <<"}";
            event_log.log(j.str());
        }
        if (parent) {
            auto audit=layout_graph_make_audit(operation,target_type,parent->layout(),
                layout,elapsed_seconds(),true);
            lock_guard lock(audit_mu);
            if (audits.size()<audit_capacity) audits.push_back(move(audit));
        }
        if (v2_inventory_complete(model,layout)) {
            string reason;
            if (auto dropped=v2_drop_and_validate(model,layout,reason)) {
                complete_candidates_validated_count.fetch_add(1,memory_order_relaxed);
                const bool improved=record_solution(layout,*dropped);
                if (improved && node->escape_epoch>0)
                    escape_improvement_count.fetch_add(1,memory_order_relaxed);
                if (!improved)
                    incumbent_rediscovery_count.fetch_add(1,memory_order_relaxed);
                // The node that just set the incumbent is itself above the
                // newly tightened strict threshold and therefore tombstoned.
                if (hard_height_prune &&
                    mm2um(node->top_mm)>=height_limit_um.load(memory_order_relaxed))
                    node->obsolete.store(true,memory_order_relaxed);
                const double top=layout_height(*dropped);
                if (model.improve_after_solution && top>model.input.boxH+graph_epsilon &&
                    !stop.load(memory_order_relaxed)) {
                    // A complete layout can be an intermediate step even if
                    // it has the same lid height as the incumbent.
                    for (const auto& tile : *dropped) {
                        if (tile.top()<top-graph_epsilon) continue;
                        const auto original=find_if(layout.begin(),layout.end(),
                            [&](const auto& placed){return tile_identity_equal(placed,tile);});
                        if (original!=layout.end())
                            schedule_move(node,original-layout.begin(),
                                          numeric_limits<size_t>::max(),improved);
                    }
                }
            } else {
                lock_guard lock(state_mu);
                if (result.failure_reason.empty())
                    result.failure_reason="complete floating layout rejected by gravity recheck: "+reason;
            }
        }
        if (operation!="escape_remove") schedule_add(node);
        return {node,true};
    };


    // Stagnation-triggered macro perturbation.  When the complete-layout
    // incumbent has not improved for a long expansion window, release a
    // spatially/topologically related group of parts in one macro action and
    // queue their focused reinsertion.  This is intentionally a heuristic
    // escape path, not a completeness proof.
    auto maybe_wall_escape=[&]() {
        if(!wall_escape_enabled || stop.load(memory_order_relaxed) ||
           Clock::now()>=deadline) return;
        if(strict_layer_barrier && strict_beam_add_phase.load(memory_order_relaxed))
            return;
        const uint64_t now_expanded=expanded.load(memory_order_relaxed);
        const uint64_t last_incumbent=last_incumbent_expanded.load(memory_order_relaxed);
        if(now_expanded<last_incumbent+wall_stagnation_expansions) return;
        if(wall_max_trials>0 &&
           escape_trial_count.load(memory_order_relaxed)>=wall_max_trials) return;
        const auto now=Clock::now();
        {
            lock_guard lock(wall_escape_mu);
            const double since=chrono::duration<double>(now-wall_last_escape_time).count();
            if(since<wall_escape_cooldown_sec) return;
            // Reserve this trigger window before doing the expensive part.
            wall_last_escape_time=now;
        }
        // A complete incumbent is not required: partial seeds must also be
        // able to trigger a bounded remove/rebuild escape.  Choose the best
        // known graph node as the source and let the remove-top logic create
        // headroom even when the layout is not complete yet.
        shared_ptr<V2Node> source;
        {
            lock_guard lock(state_mu);
            source=best_node;
        }
        if(!source) return;

        const uint64_t trial=escape_trial_count.fetch_add(1,memory_order_relaxed)+1;
        const uint64_t level=wall_consecutive_escapes.fetch_add(1,memory_order_relaxed)+1;
        uint64_t previous_max=wall_max_escape_level.load(memory_order_relaxed);
        while(level>previous_max &&
              !wall_max_escape_level.compare_exchange_weak(previous_max,level,
                  memory_order_relaxed,memory_order_relaxed)) {}
        wall_event_count.fetch_add(1,memory_order_relaxed);
        // Progressive widening: each consecutive escape goes farther.  Local
        // top-cluster perturbations come first; later trials remove a large
        // random subset and eventually rebuild from the full inventory.
        const size_t n=source->part_count();
        const double scaled=static_cast<double>(wall_remove_count)*
            pow(wall_remove_growth_factor,static_cast<double>(level-1));
        const size_t k=min<size_t>(n,max<size_t>(2,
            static_cast<size_t>(llround(scaled))));
        if(k<2) return;
        if(k>=n) wall_full_restart_count.fetch_add(1,memory_order_relaxed);

        Layout layout=source->layout();
        size_t anchor=0;
        for(size_t i=1;i<n;++i)
            if(layout[i].top()>layout[anchor].top()+graph_epsilon) anchor=i;
        auto center_of=[&](const Tile& tile) {
            return Vec2{(tile.lo.x+tile.hi.x)*0.5,(tile.lo.y+tile.hi.y)*0.5};
        };
        const Vec2 anchor_center=center_of(layout[anchor]);
        const double top_max=max(graph_epsilon,layout[anchor].top());
        const double diagonal=max(1.0,sqrt(model.width*model.width+
                                            model.depth*model.depth));
        mt19937_64 rng(static_cast<uint64_t>(model.input.cfg.seed)^
                       (trial*0x9e3779b97f4a7c15ULL));
        uniform_real_distribution<double> jitter(0.0,1.0);
        vector<char> taken(n,0);
        vector<size_t> selected;
        if(k>=n) {
            for(size_t i=0;i<n;++i) { taken[i]=1; selected.push_back(i); }
        } else {
            vector<size_t> top_order(n);
            iota(top_order.begin(),top_order.end(),size_t{0});
            stable_sort(top_order.begin(),top_order.end(),[&](size_t a,size_t b) {
                if(abs(layout[a].top()-layout[b].top())>graph_epsilon)
                    return layout[a].top()>layout[b].top();
                return layout[a].type<layout[b].type;
            });
            // Always release the top-height band first: surviving tall parts
            // would otherwise make a lower complete layout impossible.
            const double top_band=max(2.0,0.05*max(1.0,model.input.boxH));
            for(const size_t index : top_order) {
                if(selected.size()>=k) break;
                if(layout[index].top()<top_max-top_band-graph_epsilon) break;
                taken[index]=1;
                selected.push_back(index);
            }
            // Early stages keep a tight top/spatial cluster.  Once the trial
            // has repeated, fill the remaining removal slots with a uniform
            // random sample so the search can leave the current basin.
            const size_t local_target=min<size_t>(k,6);
            while(selected.size()<local_target) {
                size_t best_index=numeric_limits<size_t>::max();
                double best_score=-numeric_limits<double>::infinity();
                for(size_t i=0;i<n;++i) {
                    if(taken[i]) continue;
                    const Vec2 center=center_of(layout[i]);
                    const double distance=dist2(center,anchor_center);
                    const double top_score=layout[i].top()/top_max;
                    const double proximity=1.0/(1.0+distance/diagonal);
                    const double score=0.60*top_score+0.30*proximity+
                        0.10*jitter(rng);
                    if(score>best_score) { best_score=score; best_index=i; }
                }
                if(best_index==numeric_limits<size_t>::max()) break;
                taken[best_index]=1;
                selected.push_back(best_index);
            }
            vector<size_t> rest;
            rest.reserve(n-selected.size());
            for(size_t i=0;i<n;++i) if(!taken[i]) rest.push_back(i);
            shuffle(rest.begin(),rest.end(),rng);
            for(const size_t index : rest) {
                if(selected.size()>=k) break;
                taken[index]=1;
                selected.push_back(index);
            }
        }
        sort(selected.begin(),selected.end(),greater<size_t>());
        vector<size_t> removed_types;
        removed_types.reserve(selected.size());
        for(const size_t index : selected)
            if(index<layout.size()) removed_types.push_back(layout[index].type);
        for(const size_t index : selected)
            if(index<layout.size()) layout.erase(layout.begin()+static_cast<ptrdiff_t>(index));
        vector<size_t> unique_types;
        for(const size_t type : removed_types)
            if(find(unique_types.begin(),unique_types.end(),type)==unique_types.end())
                unique_types.push_back(type);

        auto [escape_node,inserted]=register_node(move(layout),"escape_remove",source,
            numeric_limits<size_t>::max(),numeric_limits<size_t>::max(),
            numeric_limits<size_t>::max(),true,nullptr);
        if(!escape_node) return;
        const uint64_t epoch=next_escape_epoch.fetch_add(1,memory_order_relaxed);
        {
            lock_guard lock(escape_node->mu);
            escape_node->escape_epoch=epoch;
            escape_node->readd_queue=unique_types;
            for(const size_t type : unique_types)
                escape_node->recovery_targets.insert(type);
        }
        escape_removed_parts_count.fetch_add(removed_types.size(),
                                             memory_order_relaxed);
        size_t scheduled=0;
        for(const size_t type : unique_types) {
            schedule_add_type(escape_node,type,true);
            ++scheduled;
        }
        // Continue from the escape node even when the source was only a
        // partial layout and some missing types were not in the removed set.
        schedule_add(escape_node);
        escape_add_task_count.fetch_add(scheduled,memory_order_relaxed);
        cout<<"layout_graph_wall_escape trial="<<trial
            <<" level="<<level
            <<" parts_removed="<<removed_types.size()
            <<" total_parts="<<n
            <<" readd_types="<<unique_types.size()
            <<" full_restart="<<(k>=n?"yes":"no")
            <<" elapsed_sec="<<elapsed_seconds()<<endl;
        if(event_log.enabled) {
            ostringstream j;
            j<<"{\"t\":"<<fixed<<setprecision(6)<<elapsed_seconds()
             <<",\"event\":\"wall_escape\""
             <<",\"trial\":"<<trial
             <<",\"level\":"<<level
             <<",\"epoch\":"<<epoch
             <<",\"source_parts\":"<<source->part_count()
             <<",\"full_restart\":"<<(k>=n?"true":"false")
             <<",\"removed_parts\":"<<removed_types.size()
             <<",\"readd_types\":"<<unique_types.size()
             <<",\"expanded_since_incumbent\":"
             <<(now_expanded-last_incumbent)
             <<",\"inserted\":"<<(inserted?"true":"false")
             <<"}";
            event_log.log(j.str(),true);
        }
    };

    // Bounded, target-window-driven two-part recovery.  This is deliberately
    // synchronous and small: it tries only the minimal target-window blockers
    // and the single blockers of each released part's own target window.  It
    // exists to avoid flooding the graph queue with generic pair tasks.
    auto try_targeted_pair_recovery=[&](const shared_ptr<V2Node>& node,size_t target)->bool {
        if(!node || !targeted_pair_types.contains(target) || target>=model.input.parts.size() ||
           !model.is_box_type(target) || node->part_count()+1!=model.quantity) return false;
        if(Clock::now()>=deadline||stop.load(memory_order_relaxed)) return false;
        axis_box_targeted_pair_attempts.fetch_add(1,memory_order_relaxed);
        const auto local_deadline=deadline;
        auto type_volume=[&](size_t type)->double {
            if(type<model.part_volumes_mm3.size()&&model.part_volumes_mm3[type]>0)
                return model.part_volumes_mm3[type];
            double volume=numeric_limits<double>::infinity();
            for(const auto& form:model.shapes[type])
                volume=min(volume,poly_area_abs(form.poly)*form.height);
            return isfinite(volume)?volume:numeric_limits<double>::max();
        };
        auto target_sets=v2_box_target_blocker_sets(model,node->layout(),target,local_deadline);
        vector<size_t> first_blockers;
        for(const auto& set:target_sets)
            if(set.size()==1) first_blockers.push_back(*set.begin());
        sort(first_blockers.begin(),first_blockers.end(),[&](size_t a,size_t b){
            const double va=a<node->part_count()?type_volume(node->layout()[a].type):
                numeric_limits<double>::max();
            const double vb=b<node->part_count()?type_volume(node->layout()[b].type):
                numeric_limits<double>::max();
            return va!=vb?va<vb:a<b;
        });
        constexpr size_t max_first=4,max_second=12,max_target_poses=6;
        constexpr size_t max_readd_poses=96;
        for(size_t b_idx=0;b_idx<min(first_blockers.size(),max_first);++b_idx) {
            const size_t b_pos=first_blockers[b_idx];
            if(b_pos>=node->part_count()) continue;
            const Tile b_tile=node->layout()[b_pos];
            if(!model.is_box_type(b_tile.type)) continue;
            Layout without_b=node->layout();
            without_b.erase(without_b.begin()+static_cast<ptrdiff_t>(b_pos));
            auto relocation_sets=v2_box_target_blocker_sets(
                model,without_b,b_tile.type,local_deadline);
            vector<size_t> second_blockers;
            for(const auto& set:relocation_sets)
                if(set.size()==1) second_blockers.push_back(*set.begin());
            sort(second_blockers.begin(),second_blockers.end(),[&](size_t a,size_t b){
                const double va=a<without_b.size()?type_volume(without_b[a].type):
                    numeric_limits<double>::max();
                const double vb=b<without_b.size()?type_volume(without_b[b].type):
                    numeric_limits<double>::max();
                return va!=vb?va<vb:a<b;
            });
            for(size_t c_idx=0;c_idx<min(second_blockers.size(),max_second);++c_idx) {
                if(Clock::now()>=local_deadline||stop.load(memory_order_relaxed)) return false;
                const size_t c_pos=second_blockers[c_idx];
                if(c_pos>=without_b.size()) continue;
                const Tile c_tile=without_b[c_pos];
                if(!model.is_box_type(c_tile.type)) continue;
                Layout pair_layout=without_b;
                pair_layout.erase(pair_layout.begin()+static_cast<ptrdiff_t>(c_pos));
                auto target_poses=model.box_type_aabb_placements(target,pair_layout,max_target_poses);
                for(const auto& target_tile:target_poses) {
                    if(Clock::now()>=local_deadline) return false;
                    Layout with_target=pair_layout;
                    with_target.push_back(target_tile);
                    for(int order=0;order<2;++order) {
                        const Tile first_tile=order?c_tile:b_tile;
                        const Tile second_tile=order?b_tile:c_tile;
                        if(!model.box_type_has_aabb_placement(first_tile.type,with_target))
                            continue;
                        auto first_poses=model.box_type_aabb_placements(
                            first_tile.type,with_target,max_readd_poses);
                        for(const auto& first:first_poses) {
                            Layout after_first=with_target;
                            after_first.push_back(first);
                            if(!model.box_type_has_aabb_placement(second_tile.type,after_first))
                                continue;
                            auto second_poses=model.box_type_aabb_placements(
                                second_tile.type,after_first,8);
                            for(const auto& second:second_poses) {
                                Layout complete=after_first;
                                complete.push_back(second);
                                if(!v2_inventory_complete(model,complete)) continue;
                                string reason;
                                auto dropped=v2_drop_and_validate(model,complete,reason);
                                if(!dropped) continue;
                                auto one=register_node(without_b,"remove",node,
                                    b_tile.type,b_tile.type,target,true,nullptr).first;
                                if (!one) continue;
                                auto two=register_node(pair_layout,"remove",one,
                                    c_tile.type,c_tile.type,target,true,nullptr).first;
                                if (!two) continue;
                                auto three=register_node(with_target,"add",two,
                                    target,numeric_limits<size_t>::max(),target,true,nullptr).first;
                                if (!three) continue;
                                auto four=register_node(after_first,"add",three,
                                    first.type,numeric_limits<size_t>::max(),target,true,nullptr).first;
                                if (!four) continue;
                                auto full=register_node(move(complete),"add",four,
                                    second.type,numeric_limits<size_t>::max(),target,true,nullptr).first;
                                if (!full) continue;
                                axis_box_targeted_pair_success.fetch_add(1,memory_order_relaxed);
                                return true;
                            }
                        }
                    }
                }
            }
        }
        return false;
    };

    auto make_cursor=[&](size_t type) {
        PlacementCursor cursor;
        cursor.single_type=true;
        cursor.after[0]=v2_type_slot(model,type);
        return cursor;
    };

    auto rebuild_clearance_context=[&](const Layout& layout,
                                       const shared_ptr<const ContactGraphOverlay>& graph,
                                       ClearancePruneContext& context)->bool {
        if(!model.clearance_prune || !graph) return false;
        context.index.build(layout,graph,
            model.width*model.depth*model.input.boxH,
            model.width,model.depth);
        context.stats=&clearance_prune_stats;
        clearance_prune_stats.record_index(
            context.index.interfaces.size(),
            context.index.open_interface_count,
            context.index.zero_gap_interface_count,
            context.index.closed_interface_probes.size(),
            static_cast<uint64_t>(llround(
                max(0.,context.index.max_open_gap_mm)*1e6)));
        return true;
    };

    auto mark_add_target_dead=[&](const shared_ptr<V2Node>& node,
                                    size_t target,
                                    V2AddDeadReason reason) {
        if(!node) return;
        bool newly_marked=false;
        {
            lock_guard lock(node->mu);
            if(!node->add_dead_reason.contains(target)) {
                node->add_dead_reason[target]=
                    static_cast<uint8_t>(reason);
                newly_marked=true;
            }
            node->add_state[target]=4;
            node->producers.erase(ProducerKey{V2TaskKind::AddNext,
                static_cast<uint64_t>(target),0,0});
        }
        if(newly_marked) {
            dead_add_targets_marked.fetch_add(1,memory_order_relaxed);
            if(reason==V2AddDeadReason::NoCandidates)
                dead_add_no_candidates.fetch_add(1,memory_order_relaxed);
            else if(reason==V2AddDeadReason::HeightBlocked)
                dead_add_height_blocked.fetch_add(1,memory_order_relaxed);
            else
                dead_add_fit_or_duplicate.fetch_add(1,memory_order_relaxed);
        }
    };

    // A node becomes add-dead as soon as one remaining target has been fully
    // enumerated and yielded no feasible child.  In an add-only frontier,
    // later descendants only reduce free volume and cannot make that target
    // feasible.  Close AddNext work on this immutable node; blocker/remove
    // children are separate states and may still be explored.
    auto close_add_frontier=[&](const shared_ptr<V2Node>& node)->bool {
        if(!node) return false;
        bool newly_closed=false;
        {
            lock_guard lock(node->mu);
            if(!node->add_frontier_closed) {
                node->add_frontier_closed=true;
                newly_closed=true;
            }
            node->add_state.clear();
            node->add_boost_requested.clear();
            node->beam_pending_add_targets.clear();
            for(auto it=node->producers.begin();it!=node->producers.end();) {
                if(it->first.kind==V2TaskKind::AddNext)
                    it=node->producers.erase(it);
                else
                    ++it;
            }
        }
        if(newly_closed)
            add_frontier_closed_nodes.fetch_add(1,memory_order_relaxed);
        return newly_closed;
    };

    // True when this immutable node still has an add target that has not
    // already been fully explored (state 2) or proven dead.  State 3 means a
    // queued task was lost under pressure and is still retryable.
    auto node_has_live_add_target=[&](const shared_ptr<V2Node>& node)->bool {
        if(!node) return false;
        const auto remaining=v2_remaining_counts(model,node->layout());
        lock_guard lock(node->mu);
        for(size_t target=0;target<remaining.size();++target) {
            if(remaining[target]<=0) continue;
            if(node->add_dead_reason.contains(target)) continue;
            auto found=node->add_state.find(target);
            if(found==node->add_state.end() || found->second!=2) return true;
        }
        return false;
    };

    // Open blocker recovery only after direct add targets have been exhausted.
    // The preferred (just-failed) target is considered first; remaining dead
    // targets are ranked by how likely a remove is to expose a real cavity.
    auto schedule_dead_target_blockers=[&](const shared_ptr<V2Node>& node,
                                            size_t preferred_target)->size_t {
        if(!node || graph_blocker_max_targets_per_node==0) return 0;
        const auto remaining=v2_remaining_counts(model,node->layout());
        struct BlockerCandidate {
            int rank=3;
            size_t target=0;
        };
        vector<BlockerCandidate> candidates;
        size_t already_queued=0;
        {
            lock_guard lock(node->mu);
            already_queued=node->blocker_queued_by_type.size()+
                node->blocker_unfinished_by_type.size();
            if(node->blocker_scan_attempts>=graph_blocker_max_targets_per_node)
                return 0;
            for(size_t target=0;target<remaining.size();++target) {
                if(remaining[target]<=0) continue;
                auto dead=node->add_dead_reason.find(target);
                if(dead==node->add_dead_reason.end()) continue;
                // Removing a blocker changes XY occupancy, not the hard height
                // threshold that caused this dead state.
                if(dead->second==static_cast<uint8_t>(
                       V2AddDeadReason::HeightBlocked))
                    continue;
                if(node->blocker_queued_by_type.contains(target) ||
                   node->blocker_complete_by_type.contains(target) ||
                   node->blocker_unfinished_by_type.contains(target))
                    continue;
                int rank=2;
                if(dead->second==static_cast<uint8_t>(
                       V2AddDeadReason::FitOrDuplicateOnly))
                    rank=0;
                else if(dead->second==static_cast<uint8_t>(
                            V2AddDeadReason::NoCandidates))
                    rank=1;
                if(target==preferred_target) rank-=3;
                candidates.push_back({rank,target});
            }
        }
        sort(candidates.begin(),candidates.end(),
            [](const BlockerCandidate& a,const BlockerCandidate& b) {
                if(a.rank!=b.rank) return a.rank<b.rank;
                return a.target<b.target;
            });
        const size_t cap_remaining=
            graph_blocker_max_targets_per_node>already_queued ?
            graph_blocker_max_targets_per_node-already_queued : 0;
        const size_t limit=min(candidates.size(),cap_remaining);
        size_t scheduled=0;
        for(size_t i=0;i<limit;++i) {
            schedule_blocker_scan(node,candidates[i].target);
            ++scheduled;
        }
        return scheduled;
    };

    auto maybe_mark_search_exhausted=[&](const shared_ptr<V2Node>& node) {
        if(!node || node->search_exhausted.load(memory_order_relaxed))
            return;
        // remaining is derived from the immutable layout, so compute it before
        // taking node.mu and avoid materializing while holding locks.
        const auto remaining=v2_remaining_counts(model,node->layout());
        bool exhausted=true;
        {
            lock_guard lock(node->mu);
            if(node->search_exhausted.load(memory_order_relaxed)) return;
            if(node->obsolete.load(memory_order_relaxed) ||
               node->frontier_queued.load(memory_order_relaxed) ||
               node->frontier_claimed.load(memory_order_relaxed) ||
               !node->producers.empty() ||
               !node->retry_ops.empty() ||
               !node->beam_pending_add_targets.empty() ||
               !node->neighbor_target_pending.empty() ||
               !node->blocker_queued_by_type.empty() ||
               !node->blocker_unfinished_by_type.empty()) {
                exhausted=false;
            }
            if(exhausted) {
                for(const auto& [target,state] : node->add_state)
                    if(state==1 || state==3) { exhausted=false; break; }
            }
            if(exhausted) {
                for(const auto& [key,state] : node->move_state)
                    if(state==1 || state==3) { exhausted=false; break; }
            }
            if(exhausted) {
                for(const auto& [key,state] : node->neighbor_state)
                    if(state==1 || state==3) { exhausted=false; break; }
            }
            if(exhausted && !node->add_frontier_closed) {
                for(size_t target=0;target<remaining.size();++target) {
                    if(remaining[target]<=0) continue;
                    if(node->add_dead_reason.contains(target)) continue;
                    auto found=node->add_state.find(target);
                    if(found==node->add_state.end() || found->second!=2) {
                        exhausted=false;
                        break;
                    }
                }
            }
            if(!exhausted) return;
            // Search-state tombstone.  The node and its layout/key/contact
            // graph stay in the graph, but it will no longer receive tasks or
            // retry entries.  Operation state can be released safely now.
            node->search_exhausted.store(true,memory_order_relaxed);
            node->producers.clear();
            node->retry_ops.clear();
            node->add_state.clear();
            node->add_boost_requested.clear();
            node->add_children_by_type.clear();
            node->move_state.clear();
            node->neighbor_state.clear();
            node->neighbor_target_pending.clear();
            node->neighbor_target_counted.clear();
            node->blocker_queued_by_type.clear();
            node->blocker_complete_by_type.clear();
            node->blocker_unfinished_by_type.clear();
            node->beam_pending_add_targets.clear();
            node->emitted_add_poses.clear();
            node->readd_queue.clear();
            node->recovery_targets.clear();
        }
        search_exhausted_nodes_marked.fetch_add(1,memory_order_relaxed);
    };

    auto process_add=[&](V2Task task) {
        auto node=task.node;
        const Layout node_layout=node->layout();
        const size_t target=task.target_type;
        auto producer=task.producer;
        if (!producer) throw runtime_error("layout graph add task lost its producer state");
        const ProducerKey producer_key{V2TaskKind::AddNext,
            static_cast<uint64_t>(target),0,0};
        if(node_over_height_limit(node)) {
            // A solution lowered the incumbent after this add task was queued.
            // Stop increasing this over-height partial and hand it to repair.
            {
                lock_guard lock(node->mu);
                node->add_state[target]=3;
                node->producers.erase(producer_key);
            }
            request_height_repair(node);
            return;
        }
        {
            lock_guard lock(node->mu);
            auto boosted=node->add_boost_requested.find(target);
            if (boosted!=node->add_boost_requested.end() && boosted->second)
                task.force_boost=true;
        }
        auto set_producer_state=[&](uint8_t state) {
            lock_guard lock(node->mu);
            node->add_state[target]=state;
            if (state!=1) node->producers.erase(producer_key);
        };
        {
            lock_guard lock(node->mu);
            if (node->neighbor_target_pending.contains(target) &&
                !node->neighbor_target_counted.contains(target)) {
                node->neighbor_target_counted.insert(target);
                neighbor_continuation_started.fetch_add(1,memory_order_relaxed);
            }
        }
        const auto remaining=v2_remaining_counts(model,node_layout);
        if (target>=remaining.size() || remaining[target]<=0) {
            set_producer_state(2);
            return;
        }
        ClearancePruneContext clearance_context;
        const bool clearance_enabled=
            model.clearance_prune &&
            node->contact_graph_state==V2ContactGraphState::Exact &&
            static_cast<bool>(node->contact_graph) &&
            rebuild_clearance_context(node_layout,node->contact_graph,
                                      clearance_context);
        if(clearance_enabled && model.clearance_target_prune &&
           !producer->cursor_initialized) {
            clearance_prune_stats.target_checks.fetch_add(
                1,memory_order_relaxed);
            const double target_volume=target<model.part_volumes_mm3.size()?
                model.part_volumes_mm3[target]:numeric_limits<double>::infinity();
            if(clearance_context.index.target_volume_conservatively_impossible(
                   target_volume)) {
                clearance_prune_stats.target_volume_prunes.fetch_add(
                    1,memory_order_relaxed);
                clearance_prune_stats.record_target_prune(target);
                set_producer_state(2);
                schedule_blocker_scan(node,target);
                return;
            }
            if(target<model.shapes.size() && model.is_box_type(target)) {
                clearance_prune_stats.target_aabb_lookahead_checks.fetch_add(
                    1,memory_order_relaxed);
                if(!model.box_type_has_aabb_placement(target,node_layout)) {
                    bool validation_failure=false;
                    if(getenv("PACKER_CLEARANCE_VALIDATE_PRUNE")) {
                        auto exact_poses=model.box_type_aabb_placements(
                            target,node_layout,1);
                        if(!exact_poses.empty()) {
                            clearance_prune_stats
                                .target_aabb_lookahead_soundness_failures
                                .fetch_add(1,memory_order_relaxed);
                            validation_failure=true;
                        }
                    }
                    if(!validation_failure) {
                        clearance_prune_stats.target_aabb_lookahead_prunes.fetch_add(
                            1,memory_order_relaxed);
                        clearance_prune_stats.record_target_prune(target);
                        set_producer_state(2);
                        schedule_blocker_scan(node,target);
                        return;
                    }
                }
            }
            const bool all_prior_axis_boxes=all_of(
                node_layout.begin(),node_layout.end(),
                [&](const Tile& placed){return model.is_box_type(placed.type);});
            if(target<model.shapes.size() && model.is_box_type(target) &&
               all_prior_axis_boxes) {
                clearance_prune_stats.target_box_free_space_checks.fetch_add(
                    1,memory_order_relaxed);
                bool rectangle_possible=false;
                for(const auto& form : model.shapes[target]) {
                    if(form.poly.outer.empty()) continue;
                    double lo_x=numeric_limits<double>::infinity(),hi_x=-lo_x;
                    double lo_y=lo_x,hi_y=hi_x;
                    for(const Vec2 point : form.poly.outer) {
                        lo_x=min(lo_x,point.x); hi_x=max(hi_x,point.x);
                        lo_y=min(lo_y,point.y); hi_y=max(hi_y,point.y);
                    }
                    const double width=hi_x-lo_x;
                    const double depth=hi_y-lo_y;
                    if(clearance_context.index.free_axis_aligned_box_possible(
                           width,depth,form.height) ||
                       clearance_context.index.free_axis_aligned_box_possible(
                           depth,width,form.height)) {
                        rectangle_possible=true;
                        break;
                    }
                }
                if(!rectangle_possible &&
                   getenv("PACKER_CLEARANCE_VALIDATE_PRUNE") &&
                   model.box_type_has_aabb_placement(target,node_layout)) {
                    // Independent conservative AABB-placement check found a
                    // place.  Treat this as a soundness alarm and do not prune.
                    clearance_prune_stats.target_prune_soundness_failures.fetch_add(
                        1,memory_order_relaxed);
                    rectangle_possible=true;
                }
                if(!rectangle_possible) {
                    clearance_prune_stats.target_box_free_space_prunes.fetch_add(
                        1,memory_order_relaxed);
                    clearance_prune_stats.record_target_prune(target);
                    set_producer_state(2);
                    schedule_blocker_scan(node,target);
                    return;
                }
            }
        }
        if (!producer->cursor_initialized) {
            producer->cursor=make_cursor(target);
            producer->cursor_initialized=true;
        }
        const bool recovery_box_target=target<model.input.parts.size() &&
            (box_recovery_enabled(target,node->part_count()) ||
             node->recovery_targets.contains(target));
        if (target<model.input.parts.size() && model.is_box_type(target) &&
            recovery_box_target) {
            axis_box_precheck_calls.fetch_add(1,memory_order_relaxed);
            if (!model.box_type_has_aabb_placement(target,node_layout)) {
                axis_box_precheck_rejections.fetch_add(1,memory_order_relaxed);
                set_producer_state(2);
                schedule_blocker_scan(node,target);
                return;
            }
            axis_box_precheck_accepts.fetch_add(1,memory_order_relaxed);
        }
        if(!producer->box_fallback_generated && target<model.input.parts.size() &&
           model.is_box_type(target) && recovery_box_target && aabb_fallback_enabled(target)) {
            producer->box_fallback_generated=true;
            axis_box_fallback_calls.fetch_add(1,memory_order_relaxed);
            auto box_poses=model.box_type_aabb_placements(target,node_layout,512);
            axis_box_fallback_poses.fetch_add(box_poses.size(),memory_order_relaxed);
            if(producer->pending_candidates_compact_active)
                throw runtime_error(
                    "candidate append while compact pending batch is active");
            producer->pending_candidates.insert(producer->pending_candidates.end(),
                make_move_iterator(box_poses.begin()),make_move_iterator(box_poses.end()));
        }
        auto process_candidate=[&](Tile tile)->bool {
            ++producer->target_candidates_seen;
            if (tile.type!=target) return false;
            if(clearance_enabled && clearance_context.reject(tile)) {
                ++producer->target_candidates_rejected;
                return false;
            }
            if (hard_height_prune) {
                const double candidate_top=max(node->top_mm,tile.top());
                if (mm2um(candidate_top)>=
                    height_limit_um.load(memory_order_relaxed)) {
                    ++producer->target_candidates_height_pruned;
                    ++producer->target_candidates_rejected;
                    height_pruned_child_count.fetch_add(1,memory_order_relaxed);
                    if (node->part_count()+1==model.quantity)
                        complete_threshold_rejection_count.fetch_add(
                            1,memory_order_relaxed);
                    return false;
                }
            }
            if (!model.fits(tile,node_layout,true,nullptr,nullptr,true)) {
                ++producer->target_candidates_rejected;
                return false;
            }
            const uint64_t pose=tile_pose_version(tile);
            {
                lock_guard lock(node->mu);
                if (!node->emitted_add_poses.insert(pose).second) {
                    ++producer->target_candidates_rejected;
                    return false;
                }
            }
            Layout child=node_layout;
            child.push_back(move(tile));
            auto [child_node,inserted]=register_node(move(child),"add",node,target,
                numeric_limits<size_t>::max(),numeric_limits<size_t>::max(),true,nullptr);
            if (inserted) {
                ++producer->target_children_accepted;
                {
                    lock_guard lock(node->mu);
                    ++node->add_children_by_type[target];
                    generated.fetch_add(1,memory_order_relaxed);
                    if (node->neighbor_target_pending.contains(target))
                        neighbor_continuation_children.fetch_add(1,memory_order_relaxed);
                    lock_guard result_lock(result_mu);
                    if (target<result.type_batches.size()) ++result.type_batches[target];
                }
                for(const size_t readd_type : node->readd_queue) {
                    {
                        lock_guard lock(child_node->mu);
                        child_node->recovery_targets.insert(readd_type);
                    }
                    schedule_add_type(child_node,readd_type,true);
                }
                if (node->removed_type!=numeric_limits<size_t>::max() &&
                    find(node->readd_queue.begin(),node->readd_queue.end(),
                         node->removed_type)==node->readd_queue.end())
                    schedule_add_type(child_node,node->removed_type,true);
                return true;
            }
            ++producer->target_candidates_rejected;
            if (!child_node) duplicate_edges.fetch_add(1,memory_order_relaxed);
            return false;
        };
        const size_t max_children_per_batch=queue->pressure_high() ? 1 : 4;
        size_t processed_children=0;
        while (producer->pending_next<pending_candidate_count(*producer) &&
               processed_children<max_children_per_batch) {
            Tile tile=take_pending_candidate_checked(*producer);
            if (process_candidate(move(tile))) ++processed_children;
        }
        if (producer->pending_next<pending_candidate_count(*producer)) {
            maybe_compact_pending_suffix(*producer);
            trim_producer_caches(*producer);
            if (!submit_task(move(task),true)) {
                set_producer_state(3);
                unfinished_generations.fetch_add(1,memory_order_relaxed);
            }
            return;
        }
        clear_pending_candidates(*producer);
        if (producer->cursor.finished) {
            const bool no_children=producer->target_children_accepted==0;
            {
                lock_guard lock(node->mu);
                node->add_state[target]=2;
                node->producers.erase(producer_key);
            }
            if (no_children) {
                const V2AddDeadReason reason=
                    producer->target_candidates_seen==0 ?
                        V2AddDeadReason::NoCandidates :
                    producer->target_candidates_height_pruned>0 ?
                        V2AddDeadReason::HeightBlocked :
                        V2AddDeadReason::FitOrDuplicateOnly;
                mark_add_target_dead(node,target,reason);
                // This node has a remaining part that cannot produce any
                // feasible add child.  More add-only descendants cannot
                // improve that; close AddNext and keep only remove/blocker
                // recovery as a way to open a different child state.
                close_add_frontier(node);
                schedule_dead_target_blockers(node,target);
                maybe_mark_search_exhausted(node);
            } else {
                maybe_mark_search_exhausted(node);
            }
            return;
        }
        uint64_t local_equations=0;
        bool interrupted=false;
        const auto generation_started=Clock::now();
        const auto generation_deadline=graph_candidate_slice_ms>0.0 ?
            min(deadline,Clock::now()+chrono::milliseconds(
                static_cast<long long>(llround(graph_candidate_slice_ms)))) :
            deadline;
        WorkerProfile generation_profile;
        auto candidates=model.placements(node_layout,local_equations,
            generation_deadline,&interrupted,&stop,false,&producer->cursor,
            nullptr,&generation_profile,nullptr);
        const size_t add_generated=candidates.size();
        candidate_generation_ns.fetch_add(
            static_cast<uint64_t>(chrono::duration_cast<chrono::nanoseconds>(
                Clock::now()-generation_started).count()),memory_order_relaxed);
        {
            lock_guard result_lock(result_mu);
            result.candidate_phase_totals.merge(generation_profile.totals);
        }
        equations.fetch_add(local_equations,memory_order_relaxed);
        if (node->layout_empty() && !candidates.empty()) {
            lock_guard lock(result_mu);
            result.root_first_candidates=candidates.size();
            result.root_first_equations=local_equations;
        }
        producer->pending_candidates=move(candidates);
        if(candidate_order_randomized) {
            mt19937_64 order_rng(candidate_random_seed ^
                (static_cast<uint64_t>(node->id)*0x9e3779b97f4a7c15ULL) ^
                (static_cast<uint64_t>(target)*0xbf58476d1ce4e5b9ULL));
            shuffle(producer->pending_candidates.begin(),producer->pending_candidates.end(),
                    order_rng);
        } else {
            stable_sort(producer->pending_candidates.begin(),producer->pending_candidates.end(),
                [](const Tile& a,const Tile& b) {
                    if (abs(a.z-b.z)>graph_epsilon) return a.z<b.z;
                    return a.footprint_area>b.footprint_area;
                });
        }
        producer->pending_next=0;
        if(event_log.enabled) {
            ostringstream j;
            j<<"{\"t\":"<<fixed<<setprecision(6)<<elapsed_seconds()
             <<",\"event\":\"add_batch\""
             <<",\"node_id\":"<<node->id
             <<",\"target_type\":"<<graph_type_json(target)
             <<",\"target_type_index\":"<<static_cast<long long>(target)
             <<",\"generated\":"<<add_generated
             <<",\"pending_total\":"<<pending_candidate_count(*producer)
             <<",\"pending_compact\":"
             <<(producer->pending_candidates_compact_active?"true":"false")
             <<",\"interrupted\":"<<(interrupted?"true":"false")
             <<",\"cursor_finished\":"<<(producer->cursor.finished?"true":"false")
             <<",\"equations\":"<<local_equations
             <<"}";
            event_log.log(j.str());
        }
        while (producer->pending_next<pending_candidate_count(*producer) &&
               processed_children<max_children_per_batch) {
            Tile tile=take_pending_candidate_checked(*producer);
            if (process_candidate(move(tile))) ++processed_children;
        }
        // Do not open blocker recovery while the current add cursor still
        // has candidate batches left.  The cursor completion path below will
        // schedule blockers exactly once if no child was accepted.
        const bool cursor_finished=producer->cursor.finished;
        if (producer->pending_next<pending_candidate_count(*producer)) {
            maybe_compact_pending_suffix(*producer);
            trim_producer_caches(*producer);
            if (!submit_task(move(task),true)) {
                set_producer_state(3);
                unfinished_generations.fetch_add(1,memory_order_relaxed);
            } else {
                truncated_tasks.fetch_add(1,memory_order_relaxed);
            }
            return;
        }
        if (Clock::now()>=deadline || stop.load(memory_order_relaxed)) {
            if (!cursor_finished) {
                set_producer_state(3);
                unfinished_generations.fetch_add(1,memory_order_relaxed);
            }
            return;
        }
        if (!cursor_finished) {
            ++producer->attempts;
            trim_producer_caches(*producer);
            if (!submit_task(move(task),true)) {
                set_producer_state(3);
                unfinished_generations.fetch_add(1,memory_order_relaxed);
            } else {
                truncated_tasks.fetch_add(1,memory_order_relaxed);
            }
            return;
        }
        const bool no_children=producer->target_children_accepted==0;
        {
            lock_guard lock(node->mu);
            node->add_state[target]=2;
            node->producers.erase(producer_key);
        }
        if (no_children) {
            const V2AddDeadReason reason=
                producer->target_candidates_seen==0 ?
                    V2AddDeadReason::NoCandidates :
                producer->target_candidates_height_pruned>0 ?
                    V2AddDeadReason::HeightBlocked :
                    V2AddDeadReason::FitOrDuplicateOnly;
            mark_add_target_dead(node,target,reason);
            close_add_frontier(node);
            schedule_dead_target_blockers(node,target);
            maybe_mark_search_exhausted(node);
        } else {
            maybe_mark_search_exhausted(node);
        }
    };

    auto process_move=[&](V2Task task) {
        auto node=task.node;
        const Layout node_layout=node->layout();
        auto producer=task.producer;
        if (!producer) throw runtime_error("layout graph move task lost its producer state");
        if (task.move_index>=node->part_count()) return;
        const Tile original=node_layout[task.move_index];
        const size_t moved_type=original.type;
        uint64_t key=1469598103934665603ULL;
        auto mix=[&](uint64_t value){key=(key^value)*1099511628211ULL;key^=key>>29;};
        mix(static_cast<uint64_t>(task.move_index));
        mix(static_cast<uint64_t>(moved_type));
        mix(task.continuation_target==numeric_limits<size_t>::max()?0:
            task.continuation_target+1);
        const ProducerKey producer_key{V2TaskKind::MoveOne,key,0,0};
        auto set_state=[&](uint8_t state) {
            lock_guard lock(node->mu);
            node->move_state[key]=state;
            if (state!=1) node->producers.erase(producer_key);
        };
        auto finish_height_repair_task=[&]() {
            if(!task.repair_move || !producer) return;
            bool exhausted=false;
            {
                lock_guard lock(node->mu);
                if(producer->cursor.finished) {
                    ++node->height_repair_moves_completed;
                    if(!node->height_repair_exhausted &&
                       node->height_repair_moves_completed>=node->height_repair_moves_expected &&
                       node->height_repair_children==0) {
                        node->height_repair_exhausted=true;
                        exhausted=true;
                    }
                }
            }
            if(exhausted) height_repair_failed_nodes.fetch_add(1,memory_order_relaxed);
        };
        Layout reduced=node_layout;
        reduced.erase(reduced.begin()+static_cast<ptrdiff_t>(task.move_index));
        ClearancePruneContext clearance_context;
        const bool clearance_enabled=
            model.clearance_prune &&
            node->contact_graph_state==V2ContactGraphState::Exact &&
            static_cast<bool>(node->contact_graph) &&
            rebuild_clearance_context(reduced,node->contact_graph,
                                      clearance_context);
        if(clearance_enabled && model.clearance_target_prune &&
           !producer->cursor_initialized) {
            clearance_prune_stats.target_checks.fetch_add(
                1,memory_order_relaxed);
            const double target_volume=
                moved_type<model.part_volumes_mm3.size()?
                    model.part_volumes_mm3[moved_type]:
                    numeric_limits<double>::infinity();
            if(clearance_context.index.target_volume_conservatively_impossible(
                   target_volume)) {
                clearance_prune_stats.target_volume_prunes.fetch_add(
                    1,memory_order_relaxed);
                clearance_prune_stats.record_target_prune(moved_type);
                set_state(2);
                return;
            }
            if(moved_type<model.shapes.size() &&
               model.is_box_type(moved_type)) {
                clearance_prune_stats.target_aabb_lookahead_checks.fetch_add(
                    1,memory_order_relaxed);
                if(!model.box_type_has_aabb_placement(moved_type,reduced)) {
                    clearance_prune_stats.target_aabb_lookahead_prunes.fetch_add(
                        1,memory_order_relaxed);
                    clearance_prune_stats.record_target_prune(moved_type);
                    set_state(2);
                    return;
                }
            }
        }
        if (!producer->cursor_initialized) {
            if (task.continuation_target==numeric_limits<size_t>::max() &&
                node->part_count()==model.quantity) {
                auto released=register_node(reduced,"remove",node,moved_type,
                    moved_type,numeric_limits<size_t>::max(),true,nullptr).first;
                if (released) schedule_blocker_scan(released,moved_type);
            }
            producer->cursor=make_cursor(moved_type);
            producer->cursor_initialized=true;
        }
        const size_t max_move_children=queue->pressure_high() ? 1 : 4;
        size_t accepted=0;
        auto process_candidate=[&](Tile tile)->bool {
            if (tile.type!=moved_type) return false;
            if (tile_pose_version(tile)==tile_pose_version(original)) return false;
            if(clearance_enabled && clearance_context.reject(tile)) return false;
            if (hard_height_prune) {
                const double candidate_top=max(layout_height(reduced),tile.top());
                if (mm2um(candidate_top)>=
                    height_limit_um.load(memory_order_relaxed)) {
                    height_pruned_child_count.fetch_add(1,memory_order_relaxed);
                    if (node->part_count()==model.quantity)
                        complete_threshold_rejection_count.fetch_add(
                            1,memory_order_relaxed);
                    return false;
                }
            }
            if (!model.fits(tile,reduced,true,nullptr,nullptr,true)) return false;
            Layout child=reduced;
            child.push_back(move(tile));
            if (child.size()!=node->part_count()) return false;
            bool lateral_repair=false;
            if (task.repair_move) {
                const double parent_top=node->top_mm;
                const double child_top=layout_height(child);
                if (child_top>parent_top+graph_epsilon) {
                    height_repair_upward_rejections.fetch_add(1,memory_order_relaxed);
                    return false;
                }
                lateral_repair=child_top>=parent_top-graph_epsilon;
                if (lateral_repair && repair_lateral_limit>0) {
                    lock_guard lock(node->mu);
                    if (node->lateral_repair_children>=repair_lateral_limit) {
                        repair_lateral_rejection_count.fetch_add(1,memory_order_relaxed);
                        return false;
                    }
                }
            }
            auto [child_node,inserted]=register_node(move(child),"move",node,
                moved_type,moved_type,task.continuation_target,true,nullptr);
            if (inserted) {
                if (task.repair_move) {
                    height_repair_children.fetch_add(1,memory_order_relaxed);
                    lock_guard lock(node->mu);
                    ++node->height_repair_children;
                    if (lateral_repair) {
                        ++node->lateral_repair_children;
                        height_repair_lateral_children.fetch_add(1,memory_order_relaxed);
                    } else {
                        height_repair_down_children.fetch_add(1,memory_order_relaxed);
                    }
                }
                executed_moves.fetch_add(1,memory_order_relaxed);
                if (task.continuation_target<model.input.parts.size())
                    schedule_add_type(child_node,task.continuation_target,true);
                return true;
            }
            if (task.repair_move && child_node && node_over_height_limit(child_node))
                request_height_repair(child_node);
            if (!child_node) duplicate_edges.fetch_add(1,memory_order_relaxed);
            return false;
        };
        while (producer->pending_next<pending_candidate_count(*producer) &&
               accepted<max_move_children) {
            Tile tile=take_pending_candidate_checked(*producer);
            if (process_candidate(move(tile))) ++accepted;
        }
        if (producer->pending_next<pending_candidate_count(*producer)) {
            maybe_compact_pending_suffix(*producer);
            trim_producer_caches(*producer);
            if (!submit_task(move(task),true)) {
                set_state(3);
                unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
            } else {
                truncated_tasks.fetch_add(1,memory_order_relaxed);
            }
            return;
        }
        clear_pending_candidates(*producer);
        if (producer->cursor.finished) {
            finish_height_repair_task();
            set_state(2);
            return;
        }
        uint64_t local_equations=0;
        bool interrupted=false;
        const auto generation_started=Clock::now();
        const auto generation_deadline=graph_candidate_slice_ms>0.0 ?
            min(deadline,Clock::now()+chrono::milliseconds(
                static_cast<long long>(llround(graph_candidate_slice_ms)))) :
            deadline;
        WorkerProfile generation_profile;
        auto candidates=model.placements(reduced,local_equations,
            generation_deadline,&interrupted,&stop,false,&producer->cursor,
            nullptr,&generation_profile,nullptr);
        const size_t move_generated=candidates.size();
        candidate_generation_ns.fetch_add(
            static_cast<uint64_t>(chrono::duration_cast<chrono::nanoseconds>(
                Clock::now()-generation_started).count()),memory_order_relaxed);
        {
            lock_guard result_lock(result_mu);
            result.candidate_phase_totals.merge(generation_profile.totals);
        }
        equations.fetch_add(local_equations,memory_order_relaxed);
        producer->pending_candidates=move(candidates);
        if(candidate_order_randomized) {
            mt19937_64 order_rng(candidate_random_seed ^
                (static_cast<uint64_t>(node->id)*0xd6e8feb86659fd93ULL) ^
                (static_cast<uint64_t>(moved_type)*0x94d049bb133111ebULL) ^
                static_cast<uint64_t>(task.move_index));
            shuffle(producer->pending_candidates.begin(),producer->pending_candidates.end(),
                    order_rng);
        } else {
            stable_sort(producer->pending_candidates.begin(),producer->pending_candidates.end(),
                [](const Tile& a,const Tile& b) {
                    if (abs(a.z-b.z)>graph_epsilon) return a.z<b.z;
                    return a.footprint_area>b.footprint_area;
                });
        }
        producer->pending_next=0;
        if(event_log.enabled) {
            ostringstream j;
            j<<"{\"t\":"<<fixed<<setprecision(6)<<elapsed_seconds()
             <<",\"event\":\"move_batch\""
             <<",\"node_id\":"<<node->id
             <<",\"moved_type\":"<<graph_type_json(moved_type)
             <<",\"moved_type_index\":"<<static_cast<long long>(moved_type)
             <<",\"generated\":"<<move_generated
             <<",\"pending_total\":"<<pending_candidate_count(*producer)
             <<",\"pending_compact\":"
             <<(producer->pending_candidates_compact_active?"true":"false")
             <<",\"interrupted\":"<<(interrupted?"true":"false")
             <<",\"cursor_finished\":"<<(producer->cursor.finished?"true":"false")
             <<",\"equations\":"<<local_equations
             <<",\"repair_move\":"<<(task.repair_move?"true":"false")
             <<"}";
            event_log.log(j.str());
        }
        while (producer->pending_next<pending_candidate_count(*producer) &&
               accepted<max_move_children) {
            Tile tile=take_pending_candidate_checked(*producer);
            if (process_candidate(move(tile))) ++accepted;
        }
        if (producer->pending_next<pending_candidate_count(*producer)) {
            maybe_compact_pending_suffix(*producer);
            trim_producer_caches(*producer);
            if (!submit_task(move(task),true)) {
                set_state(3);
                unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
            } else {
                truncated_tasks.fetch_add(1,memory_order_relaxed);
            }
            return;
        }
        if (producer->cursor.finished) {
            finish_height_repair_task();
            set_state(2);
            return;
        }
        if (Clock::now()>=deadline || stop.load(memory_order_relaxed)) {
            set_state(3);
            unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
            return;
        }
        ++producer->attempts;
        trim_producer_caches(*producer);
        if (!submit_task(move(task),true)) {
            set_state(3);
            unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
        } else {
            truncated_tasks.fetch_add(1,memory_order_relaxed);
        }
    };

    auto process_neighbor_scan=[&](V2Task task) {
        auto node=task.node;
        const Layout node_layout=node->layout();
        auto producer=task.producer;
        if (!producer) throw runtime_error("layout graph neighbor task lost its producer state");
        neighbor_scan_count.fetch_add(1,memory_order_relaxed);
        constexpr size_t page_size=4;
        bool has_more=false;
        vector<shared_ptr<V2Node>> page;
        {
            lock_guard lock(index_mu);
            page=index.lookup_drop_page(producer->neighbor_remaining,
                producer->neighbor_part_type,producer->neighbor_offset,page_size,has_more);
        }
        neighbor_page_count.fetch_add(1,memory_order_relaxed);
        producer->neighbor_offset+=page.size();
        for (const auto& neighbor : page) {
            if (!neighbor || neighbor.get()==node.get()) continue;
            if (hard_height_prune && neighbor->obsolete.load(memory_order_relaxed))
                continue;
            neighbor_match_count.fetch_add(1,memory_order_relaxed);
            if (!neighbor_continuation_enabled) {
                // Link-only Drop-one handling: the matching nodes already
                // carry their own frontier/producer state.  Do not schedule a
                // new AddNext task merely because the drop bucket matched.
                lock_guard lock(index_mu);
                if (index.link_existing(node,neighbor))
                    neighbor_new_link_count.fetch_add(1,memory_order_relaxed);
                continue;
            }
            const auto remaining=v2_remaining_counts(model,neighbor->layout());
            if (task.target_type>=remaining.size() || remaining[task.target_type]<=0)
                continue;
            bool reused=false;
            {
                lock_guard lock(neighbor->mu);
                auto found=neighbor->add_state.find(task.target_type);
                reused=found!=neighbor->add_state.end() && found->second==1;
            }
            {
                lock_guard lock(neighbor->mu);
                neighbor->neighbor_target_pending.insert(task.target_type);
            }
            schedule_add_type(neighbor,task.target_type,true);
            neighbor_target_tasks.fetch_add(1,memory_order_relaxed);
            {
                lock_guard lock(event_mu);
                if (result.neighbor_resume_examples.size()<8) {
                    LayoutGraphNeighborResume example;
                    example.source_node_id=node->id;
                    example.neighbor_node_id=neighbor->id;
                    example.target_type=task.target_type;
                    example.bucket_offset=producer->neighbor_offset;
                    example.reused_existing_progress=reused;
                    example.parts=neighbor->part_count();
                    example.elapsed_sec=elapsed_seconds();
                    result.neighbor_resume_examples.push_back(example);
                }
            }
        }
        uint64_t key=producer->neighbor_remaining.hash;
        auto mix=[&](uint64_t value){key=(key^value)*1099511628211ULL;key^=key>>29;};
        mix(static_cast<uint64_t>(producer->neighbor_part_type));
        mix(static_cast<uint64_t>(task.target_type));
        const ProducerKey producer_key{V2TaskKind::NeighborScan,key,0,0};
        auto set_state=[&](uint8_t state) {
            lock_guard lock(node->mu);
            node->neighbor_state[key]=state;
            if (state!=1) node->producers.erase(producer_key);
        };
        if (has_more) {
            if (Clock::now()>=deadline || stop.load(memory_order_relaxed)) {
                set_state(3);
                unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
                return;
            }
            if (!submit_task(move(task),false)) {
                set_state(3);
                unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
            } else {
                truncated_tasks.fetch_add(1,memory_order_relaxed);
            }
            return;
        }
        set_state(2);
    };

    auto process_blocker_scan=[&](V2Task task) {
        auto node=task.node;
        const Layout node_layout=node->layout();
        const size_t target=task.target_type;
        auto producer=task.producer;
        if (!producer) throw runtime_error("layout graph blocker task lost its producer state");
        const ProducerKey producer_key{V2TaskKind::BlockerScan,
            static_cast<uint64_t>(target),0,0};
        auto release_blocker_producer=[&] {
            lock_guard lock(node->mu);
            node->producers.erase(producer_key);
        };
        if (!producer->blockers_ready) {
            if (Clock::now()>=deadline) {
                lock_guard lock(node->mu);
                node->blocker_queued_by_type.erase(target);
                node->blocker_unfinished_by_type.insert(target);
                node->producers.erase(producer_key);
                unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
                return;
            }
            producer->blockers=v2_find_target_blockers(model,node_layout,target,deadline);
            if(target<model.input.parts.size() && aabb_fallback_enabled(target) &&
               model.is_box_type(target) &&
               (box_recovery_enabled(target,node->part_count()) ||
                node->recovery_targets.contains(target))) {
                auto window_sets=v2_box_target_blocker_sets(model,node_layout,target,deadline);
                for(const auto& set:window_sets) {
                    if(set.size()==1) producer->minimal_target_blockers.insert(*set.begin());
                    for(const size_t part:set)
                        if(find(producer->blockers.begin(),producer->blockers.end(),part)==producer->blockers.end())
                            producer->blockers.push_back(part);
                }
            }
            producer->blockers_ready=true;
            blocker_scans.fetch_add(1,memory_order_relaxed);
            {
                lock_guard lock(node->mu);
                ++node->blocker_scan_attempts;
            }
            if(event_log.enabled) {
                ostringstream j;
                j<<"{\"t\":"<<fixed<<setprecision(6)<<elapsed_seconds()
                 <<",\"event\":\"blocker_scan\""
                 <<",\"node_id\":"<<node->id
                 <<",\"target_type\":"<<graph_type_json(target)
                 <<",\"target_type_index\":"<<static_cast<long long>(target)
                 <<",\"blocker_count\":"<<producer->blockers.size()
                 <<",\"blocker_types\":[";
                for(size_t bi=0;bi<min<size_t>(producer->blockers.size(),16);++bi) {
                    if(bi) j<<",";
                    const size_t pos=producer->blockers[bi];
                    j<<graph_type_json(pos<node->part_count()?node_layout[pos].type:numeric_limits<size_t>::max());
                }
                j<<"]}";
                event_log.log(j.str());
            }
            // For an axis-aligned box target, do not let a generic weight
            // order bury the few parts whose single removal actually opens a
            // relaxed target AABB.  This is an auditable short list, not a
            // generic thousands-of-rearrangements enumeration.  It also gives
            // recursive recovery a chance: if a released old piece cannot be
            // re-added, its own target scan can release the next blocker.
            if (target<model.input.parts.size() && model.is_box_type(target) &&
                (box_recovery_enabled(target,node->part_count()) ||
                 node->recovery_targets.contains(target))) {
                vector<size_t> opening,rest;
                opening.reserve(producer->blockers.size());
                rest.reserve(producer->blockers.size());
                vector<size_t> opener_types;
                for(const size_t blocker : producer->blockers) {
                    if (blocker>=node->part_count()) continue;
                    Layout without=node_layout;
                    without.erase(without.begin()+static_cast<ptrdiff_t>(blocker));
                    axis_box_blocker_checks.fetch_add(1,memory_order_relaxed);
                    if (model.box_type_has_aabb_placement(target,without)) {
                        opening.push_back(blocker);
                        opener_types.push_back(node_layout[blocker].type);
                        const uint64_t opening_hash=model.key(without).hash;
                        bool fresh=false;
                        {
                            lock_guard opening_lock(axis_box_opening_mu);
                            fresh=axis_box_opening_layout_hashes.insert(opening_hash).second;
                        }
                        if (fresh) axis_box_opening_layouts.fetch_add(1,memory_order_relaxed);
                    } else {
                        rest.push_back(blocker);
                    }
                }
                opening.insert(opening.end(),rest.begin(),rest.end());
                producer->blockers=move(opening);
                axis_box_single_opening_blockers.fetch_add(
                    opener_types.size(),memory_order_relaxed);
                if (!opener_types.empty()) {
                    lock_guard lock(result_mu);
                    for (const size_t type : opener_types) {
                        if (find(result.axis_box_single_opener_types.begin(),
                                 result.axis_box_single_opener_types.end(),type)==
                            result.axis_box_single_opener_types.end())
                            result.axis_box_single_opener_types.push_back(type);
                    }
                }
            }
        }
        if(try_targeted_pair_recovery(node,target)) { release_blocker_producer(); return; }
        size_t current_best=0;
        {
            lock_guard lock(state_mu);
            current_best=result.max_placed;
        }
        // Expensive blocker/move exploration is useful only near the current
        // deepest frontier.  A freed-space node at best_depth-2 is still
        // admitted so short exchanges can continue.
        if (node->part_count()+2<current_best) {
            lock_guard lock(node->mu);
            node->blocker_queued_by_type.erase(target);
            node->blocker_complete_by_type.insert(target);
            node->producers.erase(producer_key);
            return;
        }
        static constexpr size_t max_move_tasks_per_run=5000;
        static constexpr size_t max_neighbor_tasks_per_run=2000;
        size_t processed=0;
        while (producer->next_blocker<producer->blockers.size()) {
            if (Clock::now()>=deadline || stop.load(memory_order_relaxed)) break;
            const size_t blocker_position=producer->next_blocker++;
            const size_t blocker=producer->blockers[blocker_position];
            if (blocker>=node->part_count()) continue;
            Layout child=node_layout;
            const size_t removed_type=child[blocker].type;
            child.erase(child.begin()+static_cast<ptrdiff_t>(blocker));
            const Key remaining_key=model.key(child);
            // Execute the direct one-part move for the top-ranked blocker.
            // Further blockers are still registered as remove edges and get
            // their own target producer, but do not flood the queue with
            // thousands of move/neighbor tasks.
            if (blocker_position==0 &&
                move_tasks_scheduled.load(memory_order_relaxed)<max_move_tasks_per_run) {
                schedule_move(node,blocker,target,true);
            }
            if (blocker_position==0 &&
                neighbor_scan_count.load(memory_order_relaxed)<max_neighbor_tasks_per_run) {
                schedule_neighbor_scan(node,remaining_key,removed_type,target,true);
            }
            if(event_log.enabled) {
                ostringstream j;
                j<<"{\"t\":"<<fixed<<setprecision(6)<<elapsed_seconds()
                 <<",\"event\":\"blocker_remove\""
                 <<",\"node_id\":"<<node->id
                 <<",\"parent_parts\":"<<node->part_count()
                 <<",\"target_type\":"<<graph_type_json(target)
                 <<",\"target_type_index\":"<<static_cast<long long>(target)
                 <<",\"removed_type\":"<<graph_type_json(removed_type)
                 <<",\"removed_type_index\":"<<static_cast<long long>(removed_type)
                 <<",\"blocker_position\":"<<blocker_position
                 <<",\"blocker_count\":"<<producer->blockers.size()
                 <<"}";
                event_log.log(j.str());
            }
            auto [child_node,inserted]=register_node(move(child),"remove",node,
                removed_type,removed_type,target,true,nullptr);
            if (inserted) {
                {
                    lock_guard lock(child_node->mu);
                    child_node->freed_space=true;
                }
                {
                    lock_guard lock(node->mu);
                    ++node->blocker_children_created;
                }
                blocker_children_created.fetch_add(
                    1,memory_order_relaxed);
                // Direct continuation of the target cavity: try to place the
                // missing target while the released blocker is still absent.
                schedule_add_type(child_node,target,true);
                ++processed;
            } else if (!child_node) {
                duplicate_edges.fetch_add(1,memory_order_relaxed);
            }
            if (processed>=4) break;
        }
        if (producer->next_blocker<producer->blockers.size()) {
            if (Clock::now()>=deadline || stop.load(memory_order_relaxed)) {
                lock_guard lock(node->mu);
                node->blocker_queued_by_type.erase(target);
                node->blocker_unfinished_by_type.insert(target);
                node->producers.erase(producer_key);
                unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
                return;
            }
            if (!submit_task(move(task),false)) {
                lock_guard lock(node->mu);
                node->blocker_queued_by_type.erase(target);
                node->blocker_unfinished_by_type.insert(target);
                node->producers.erase(producer_key);
                unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
            } else {
                truncated_tasks.fetch_add(1,memory_order_relaxed);
            }
            return;
        }
        bool no_children=false;
        {
            lock_guard lock(node->mu);
            node->blocker_queued_by_type.erase(target);
            node->blocker_complete_by_type.insert(target);
            node->producers.erase(producer_key);
            no_children=node->blocker_children_created==0;
        }
        if(no_children)
            blocker_scans_no_children.fetch_add(1,memory_order_relaxed);
    };

    auto promote_next_beam_pass=[&](bool pass_improved)->bool {
        if(!beam_enabled) return false;
        // Empty deferred frontier is a completed beam search regardless of the
        // current width.  Check it before the width cap so an exhausted search
        // is not mislabelled as width-limited.
        {
            lock_guard lock(beam_mu);
            bool has_deferred=false;
            for(auto& [depth,layer] : beam_layers)
                if(!layer.deferred.empty()) { has_deferred=true; break; }
            if(!has_deferred) {
                beam_frontier_exhausted.store(true,memory_order_relaxed);
                return false;
            }
        }
        const size_t current_k=beam_k.load(memory_order_relaxed);
        // If this pass improved the incumbent, keep the same K and spend it on
        // the next batch of deferred nodes.  Only a pass without improvement
        // widens K.  This follows the requested iterative-widening rule.
        size_t next_k=current_k;
        if(!pass_improved) {
            if(current_k>=beam_width_max) {
                beam_width_cap_hit.store(true,memory_order_relaxed);
                return false;
            }
            next_k=min(beam_width_max,current_k*beam_growth_factor);
            if(next_k<=current_k) {
                beam_width_cap_hit.store(true,memory_order_relaxed);
                return false;
            }
        }

        vector<shared_ptr<V2Node>> promoted;
        {
            lock_guard lock(beam_mu);
            beam_k.store(next_k,memory_order_relaxed);
            for(auto& [depth,layer] : beam_layers) {
                layer.admitted_this_pass=0;
                sort(layer.deferred.begin(),layer.deferred.end(),
                    [&](const shared_ptr<V2Node>& a,const shared_ptr<V2Node>& b) {
                        return beam_node_score(a)<beam_node_score(b);
                    });
                vector<shared_ptr<V2Node>> keep;
                size_t take=0;
                for(auto& node : layer.deferred) {
                    if(!node || !layer.deferred_keys.contains(node.get())) continue;
                    if(take<next_k) {
                        layer.deferred_keys.erase(node.get());
                        layer.admitted.insert(node.get());
                        ++layer.admitted_this_pass;
                        promoted.push_back(node);
                        ++take;
                        beam_promoted_nodes.fetch_add(1,memory_order_relaxed);
                    } else {
                        keep.push_back(node);
                    }
                }
                layer.deferred=move(keep);
            }
        }
        if(promoted.empty()) {
            beam_frontier_exhausted.store(true,memory_order_relaxed);
            return false;
        }
        for(auto& node : promoted) {
            vector<size_t> targets;
            {
                lock_guard lock(node->mu);
                targets.assign(node->beam_pending_add_targets.begin(),
                               node->beam_pending_add_targets.end());
                node->beam_pending_add_targets.clear();
            }
            if(node_over_height_limit(node)) {
                request_height_repair(node);
                continue;
            }
            for(size_t target : targets)
                schedule_add_type(node,target,false);
            // Retry the normal frontier as well; add_state/beam state make this
            // idempotent if a target was already scheduled.
            schedule_add(node);
        }
        beam_passes.fetch_add(1,memory_order_relaxed);
        return true;
    };

    queue->set_drop_callback([&](const V2Task& task,const char* reason) {
        drop_callback_calls.fetch_add(1,memory_order_relaxed);
        if(!task.node) {
            drop_retry_skipped_obsolete.fetch_add(1,memory_order_relaxed);
            return;
        }
        const bool node_is_obsolete=
            task.node->obsolete.load(memory_order_relaxed) ||
            (hard_height_prune &&
             mm2um(task.node->top_mm)>=height_limit_um.load(memory_order_relaxed));
        if(task.node->search_exhausted.load(memory_order_relaxed)) {
            exhausted_tasks_skipped.fetch_add(1,memory_order_relaxed);
            return;
        }
        if(task.kind==V2TaskKind::AddNext) {
            lock_guard lock(task.node->mu);
            if(task.node->add_frontier_closed) {
                task.node->add_state.erase(task.target_type);
                task.node->producers.erase(ProducerKey{V2TaskKind::AddNext,
                    static_cast<uint64_t>(task.target_type),0,0});
                add_tasks_skipped_closed.fetch_add(
                    1,memory_order_relaxed);
                return;
            }
            auto found=task.node->add_state.find(task.target_type);
            if(found!=task.node->add_state.end() && found->second==1) {
                found->second=3;
                unfinished_generations.fetch_add(1,memory_order_relaxed);
            }
            task.node->producers.erase(ProducerKey{V2TaskKind::AddNext,
                static_cast<uint64_t>(task.target_type),0,0});
            if(task.node->add_dead_reason.contains(task.target_type)) {
                task.node->add_state[task.target_type]=4;
                return;
            }
            if(!node_is_obsolete && graph_queue_retry_nodes_enabled) {
                V2RetryOp op;
                op.kind=V2TaskKind::AddNext;
                op.target_type=task.target_type;
                op.force_boost=task.force_boost;
                v2_push_retry_op_locked(*task.node,op);
            }
        } else if(task.kind==V2TaskKind::BlockerScan) {
            lock_guard lock(task.node->mu);
            task.node->blocker_queued_by_type.erase(task.target_type);
            task.node->blocker_unfinished_by_type.insert(task.target_type);
            task.node->producers.erase(ProducerKey{V2TaskKind::BlockerScan,
                static_cast<uint64_t>(task.target_type),0,0});
            unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
            if(!node_is_obsolete && graph_queue_retry_nodes_enabled) {
                V2RetryOp op;
                op.kind=V2TaskKind::BlockerScan;
                op.target_type=task.target_type;
                v2_push_retry_op_locked(*task.node,op);
            }
        } else if(task.kind==V2TaskKind::MoveOne) {
            uint64_t key=1469598103934665603ULL;
            auto mix=[&](uint64_t value){key=(key^value)*1099511628211ULL;key^=key>>29;};
            mix(static_cast<uint64_t>(task.move_index));
            mix(static_cast<uint64_t>(task.target_type));
            mix(task.continuation_target==numeric_limits<size_t>::max()?0:
                task.continuation_target+1);
            lock_guard lock(task.node->mu);
            task.node->move_state[key]=3;
            task.node->producers.erase(ProducerKey{V2TaskKind::MoveOne,key,0,0});
            unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
            if(!node_is_obsolete && graph_queue_retry_nodes_enabled) {
                V2RetryOp op;
                op.kind=V2TaskKind::MoveOne;
                op.target_type=task.target_type;
                op.move_index=task.move_index;
                op.continuation_target=task.continuation_target;
                op.force_boost=task.force_boost;
                op.repair_move=task.repair_move;
                v2_push_retry_op_locked(*task.node,op);
            }
        } else if(task.kind==V2TaskKind::NeighborScan && task.producer) {
            uint64_t key=task.producer->neighbor_remaining.hash;
            auto mix=[&](uint64_t value){key=(key^value)*1099511628211ULL;key^=key>>29;};
            mix(static_cast<uint64_t>(task.producer->neighbor_part_type));
            mix(static_cast<uint64_t>(task.target_type));
            lock_guard lock(task.node->mu);
            task.node->neighbor_state[key]=3;
            task.node->producers.erase(ProducerKey{V2TaskKind::NeighborScan,key,0,0});
            unfinished_rearrangements.fetch_add(1,memory_order_relaxed);
            if(!node_is_obsolete && graph_queue_retry_nodes_enabled) {
                V2RetryOp op;
                op.kind=V2TaskKind::NeighborScan;
                op.target_type=task.target_type;
                op.neighbor_part_type=task.producer->neighbor_part_type;
                op.neighbor_remaining=task.producer->neighbor_remaining;
                op.force_boost=task.force_boost;
                v2_push_retry_op_locked(*task.node,op);
            }
        }
        if(!node_is_obsolete && graph_queue_retry_nodes_enabled) {
            retry_node_enqueue_attempts.fetch_add(1,memory_order_relaxed);
            queue->enqueue_retry_node(task.node);
        } else if(!node_is_obsolete) {
            // Legacy path: the task is dropped without a retry-node entry.
            // Operation state is left unfinished so a later normal scheduling
            // path may regenerate it.
        } else {
            drop_retry_skipped_obsolete.fetch_add(1,memory_order_relaxed);
        }
        if(event_log.enabled) {
            ostringstream j;
            const double now_sec=chrono::duration<double>(Clock::now()-started).count();
            j<<"{\"t\":"<<fixed<<setprecision(6)<<now_sec
             <<",\"event\":\"task_drop\""
             <<",\"reason\":\""<<graph_log_json_string(reason?reason:"unknown")<<"\""
             <<",\"kind\":"<<static_cast<int>(task.kind)
             <<",\"node_id\":"<<task.node->id
             <<",\"parts\":"<<task.node->part_count()
             <<",\"target_type\":"<<graph_type_json(task.target_type)
             <<",\"target_type_index\":"<<(task.target_type<model.input.parts.size()?static_cast<long long>(task.target_type):-1LL)
             <<",\"move_index\":"<<(task.move_index==numeric_limits<size_t>::max()?static_cast<long long>(-1):static_cast<long long>(task.move_index))
             <<",\"continuation_target_index\":"<<(task.continuation_target<model.input.parts.size()?static_cast<long long>(task.continuation_target):-1LL)
             <<",\"queue_size\":"<<queue->size()
             <<"}";
            event_log.log(j.str());
        }
    });

    if(event_log.enabled) {
        ostringstream j;
        j<<"{\"t\":"<<fixed<<setprecision(6)<<elapsed_seconds()
         <<",\"event\":\"run_start\""
         <<",\"input\":\""<<graph_log_json_string(model.input.source_path)<<"\""
         <<",\"seed_parts\":"<<initial_placed
         <<",\"inventory_parts\":"<<model.quantity
         <<",\"threads\":"<<threads
         <<",\"beam_enabled\":"<<(beam_enabled?"true":"false")
         <<",\"beam_mode\":\""<<graph_log_json_string(beam_enabled?beam_mode:string("off"))<<"\""
         <<",\"height_repair_enabled\":"<<(height_repair_enabled?"true":"false")
         <<",\"memory_guard_mb\":"<<memory_guard_mb
         <<"}";
        event_log.log(j.str(),true);
    }

    // Start at the empty box or a validated layout supplied by the caller.
    {
        Layout root_layout=seed_layout ? *seed_layout : Layout{};
        auto [root,inserted]=register_node(move(root_layout),"root",nullptr,
            numeric_limits<size_t>::max(),numeric_limits<size_t>::max(),
            numeric_limits<size_t>::max(),true,nullptr);
        if (!root) throw runtime_error("layout graph root failed validation");
    }

    auto resume_node_retries=[&](const shared_ptr<V2Node>& node)->size_t {
        if(!node) return 0;
        vector<V2RetryOp> ops;
        {
            lock_guard lock(node->mu);
            if(node->search_exhausted.load(memory_order_relaxed)) {
                node->retry_ops.clear();
                return 0;
            }
            if(node->obsolete.load(memory_order_relaxed)) return 0;
            if(node_over_height_limit(node)) return 0;
            ops.swap(node->retry_ops);
            for(const auto& op : ops) {
                if(op.kind==V2TaskKind::AddNext) {
                    auto found=node->add_state.find(op.target_type);
                    if(found!=node->add_state.end() && found->second==3)
                        found->second=0;
                } else if(op.kind==V2TaskKind::BlockerScan) {
                    node->blocker_unfinished_by_type.erase(op.target_type);
                } else if(op.kind==V2TaskKind::MoveOne) {
                    uint64_t key=1469598103934665603ULL;
                    auto mix=[&](uint64_t value){
                        key=(key^value)*1099511628211ULL;key^=key>>29;};
                    mix(static_cast<uint64_t>(op.move_index));
                    mix(static_cast<uint64_t>(op.target_type));
                    mix(op.continuation_target==numeric_limits<size_t>::max()?0:
                        op.continuation_target+1);
                    auto found=node->move_state.find(key);
                    if(found!=node->move_state.end() && found->second==3)
                        node->move_state.erase(found);
                } else if(op.kind==V2TaskKind::NeighborScan) {
                    uint64_t key=op.neighbor_remaining.hash;
                    auto mix=[&](uint64_t value){
                        key=(key^value)*1099511628211ULL;key^=key>>29;};
                    mix(static_cast<uint64_t>(op.neighbor_part_type));
                    mix(static_cast<uint64_t>(op.target_type));
                    auto found=node->neighbor_state.find(key);
                    if(found!=node->neighbor_state.end() && found->second==3)
                        node->neighbor_state.erase(found);
                }
            }
        }
        size_t scheduled=0;
        for(const auto& op : ops) {
            if(op.kind==V2TaskKind::AddNext) {
                schedule_add_type(node,op.target_type,op.force_boost);
                ++scheduled;
            } else if(op.kind==V2TaskKind::BlockerScan) {
                schedule_blocker_scan(node,op.target_type);
                ++scheduled;
            } else if(op.kind==V2TaskKind::MoveOne) {
                if(schedule_move(node,op.move_index,op.continuation_target,
                                 op.force_boost,op.repair_move))
                    ++scheduled;
            } else if(op.kind==V2TaskKind::NeighborScan) {
                schedule_neighbor_scan(node,op.neighbor_remaining,
                    op.neighbor_part_type,op.target_type,op.force_boost);
                ++scheduled;
            }
        }
        return scheduled;
    };

    auto make_task_from_op=[&](const shared_ptr<V2Node>& node,
                              const V2RetryOp& op)->V2Task {
        V2Task task;
        task.node=node;
        task.kind=op.kind;
        task.target_type=op.target_type;
        task.move_index=op.move_index;
        task.continuation_target=op.continuation_target;
        task.force_boost=op.force_boost;
        task.repair_move=op.repair_move;
        if(op.kind==V2TaskKind::AddNext || op.kind==V2TaskKind::BlockerScan) {
            const ProducerKey key{op.kind,
                static_cast<uint64_t>(op.target_type),0,0};
            task.producer=get_producer(node,key);
        } else if(op.kind==V2TaskKind::MoveOne) {
            uint64_t key=1469598103934665603ULL;
            auto mix=[&](uint64_t value){key=(key^value)*1099511628211ULL;key^=key>>29;};
            mix(static_cast<uint64_t>(op.move_index));
            mix(static_cast<uint64_t>(op.target_type));
            mix(op.continuation_target==numeric_limits<size_t>::max()?0:
                op.continuation_target+1);
            task.producer=get_producer(node,ProducerKey{V2TaskKind::MoveOne,key,0,0});
        } else if(op.kind==V2TaskKind::NeighborScan) {
            uint64_t key=op.neighbor_remaining.hash;
            auto mix=[&](uint64_t value){key=(key^value)*1099511628211ULL;key^=key>>29;};
            mix(static_cast<uint64_t>(op.neighbor_part_type));
            mix(static_cast<uint64_t>(op.target_type));
            task.producer=get_producer(node,ProducerKey{
                V2TaskKind::NeighborScan,key,0,0});
            task.producer->neighbor_remaining=op.neighbor_remaining;
            task.producer->neighbor_part_type=op.neighbor_part_type;
        }
        return task;
    };

    std::function<void()> cold_sweep_callback;
    auto execute_task=[&](V2Task task)->bool {
        if(stop.load(memory_order_relaxed) || Clock::now()>=deadline) return false;
        if(cold_sweep_callback) {
            const uint64_t expansion=expanded.load(memory_order_relaxed);
            if((expansion&1023u)==0) cold_sweep_callback();
        }
        V2NodeUseGuard active_node_use(task.node);
        if(task.node) {
            lock_guard lock(task.node->mu);
            if(task.node->cold_state) {
                task.node->cold_state=false;
                cold_state_thawed_nodes.fetch_add(1,memory_order_relaxed);
            }
        }
        if(task.node &&
           task.node->search_exhausted.load(memory_order_relaxed)) {
            exhausted_tasks_skipped.fetch_add(1,memory_order_relaxed);
            return true;
        }
        if (hard_height_prune && task.node) {
            const bool over=
                task.node->obsolete.load(memory_order_relaxed) ||
                mm2um(task.node->top_mm)>=
                    height_limit_um.load(memory_order_relaxed);
            if (over) {
                task.node->obsolete.store(true,memory_order_relaxed);
                {
                    lock_guard lock(task.node->mu);
                    task.node->producers.clear();
                    task.node->beam_pending_add_targets.clear();
                }
                obsolete_task_skip_count.fetch_add(1,memory_order_relaxed);
                return true;
            }
        }
        if(task.kind==V2TaskKind::AddNext && task.node) {
            lock_guard lock(task.node->mu);
            if(task.node->add_frontier_closed) {
                task.node->add_state.erase(task.target_type);
                task.node->producers.erase(ProducerKey{V2TaskKind::AddNext,
                    static_cast<uint64_t>(task.target_type),0,0});
                add_tasks_skipped_closed.fetch_add(
                    1,memory_order_relaxed);
                return true;
            }
        }
        expanded.fetch_add(1,memory_order_relaxed);
        if (memory_guard_mb>0.0) {
            const uint64_t check=memory_checks.fetch_add(1,memory_order_relaxed);
            if ((check&63)==0) {
                const size_t rss_kb=process_resident_kb();
                if (rss_kb>0 &&
                    static_cast<double>(rss_kb)>memory_guard_mb*1024.0) {
                    memory_guard_hit.store(true,memory_order_relaxed);
                    resource_limit_hit.store(true,memory_order_relaxed);
                    stop.store(true,memory_order_relaxed);
                    if(event_log.enabled) {
                        ostringstream j;
                        j<<"{\"t\":"<<fixed<<setprecision(6)<<elapsed_seconds()
                         <<",\"event\":\"memory_guard\""
                         <<",\"rss_kb\":"<<rss_kb
                         <<",\"expanded\":"<<expanded.load(memory_order_relaxed)
                         <<",\"registered_nodes\":"<<registered_nodes.load(memory_order_relaxed)
                         <<",\"queue_tasks\":"<<queue->size()
                         <<",\"live_tile_key_cnt\":"<<g_live_tile_key_count.load(memory_order_relaxed)
                         <<",\"live_tile_key_bytes\":"<<g_live_tile_key_bytes.load(memory_order_relaxed)
                         <<"}";
                        event_log.log(j.str(),true);
                    }
                    frontier_notify_all();
                    return false;
                }
            }
        }
        const shared_ptr<V2Node> task_node=task.node;
        if (task.kind==V2TaskKind::AddNext) {
            addnext_task_executions.fetch_add(1,memory_order_relaxed);
            process_add(move(task));
        } else if (task.kind==V2TaskKind::BlockerScan) {
            blocker_task_executions.fetch_add(1,memory_order_relaxed);
            process_blocker_scan(move(task));
        } else if (task.kind==V2TaskKind::MoveOne) {
            move_task_executions.fetch_add(1,memory_order_relaxed);
            process_move(move(task));
        } else {
            neighbor_task_executions.fetch_add(1,memory_order_relaxed);
            process_neighbor_scan(move(task));
        }
        // Task completion is the only point where all operation state for the
        // node is settled.  Re-check the tombstone conditions here so blocker
        // or move completions cannot leave an immutable node permanently
        // "unfinished" in the frontier.
        maybe_mark_search_exhausted(task_node);
        if(wall_escape_enabled && !internal_lns_enabled &&
           (expanded.load(memory_order_relaxed)&63ULL)==0ULL)
            maybe_wall_escape();
        return !stop.load(memory_order_relaxed);
    };

    auto node_frontier_worker=[&](size_t) {
        try {
            const size_t local_budget=max<size_t>(
                1,graph_worker_local_task_budget>0 ?
                    graph_worker_local_task_budget : 64);
            while(!stop.load(memory_order_relaxed) && Clock::now()<deadline) {
                shared_ptr<V2Node> node;
                {
                    auto lock=node_frontier->lock();
                    while((node_frontier->empty() ||
                          internal_direction_paused.load(memory_order_relaxed)) &&
                          !stop.load(memory_order_relaxed) &&
                          Clock::now()<deadline) {
                        node_frontier->wait_until(lock,deadline,[&] {
                            return stop.load(memory_order_relaxed) ||
                                   (!internal_direction_paused.load(
                                        memory_order_relaxed) &&
                                    !node_frontier->empty());
                        });
                    }
                    if(stop.load(memory_order_relaxed) ||
                       Clock::now()>=deadline) break;
                    if(internal_direction_paused.load(memory_order_relaxed))
                        continue;
                    auto next=node_frontier->take_node_locked();
                    if(!next) continue;
                    node=move(*next);
                }
                node_frontier_claims.fetch_add(1,memory_order_relaxed);
                size_t processed=0;
                while(!stop.load(memory_order_relaxed) &&
                      Clock::now()<deadline && processed<local_budget) {
                    if(internal_lns_enabled &&
                       internal_direction_paused.load(memory_order_relaxed))
                        break;
                    V2RetryOp op;
                    bool got=false;
                    {
                        lock_guard lock(node->mu);
                        if(!node->retry_ops.empty()) {
                            op=move(node->retry_ops.back());
                            node->retry_ops.pop_back();
                            got=true;
                        }
                    }
                    if(!got) break;
                    V2Task task=make_task_from_op(node,op);
                    if(!task.node) continue;
                    const bool keep=execute_task(move(task));
                    ++processed;
                    node_frontier_ops_processed.fetch_add(
                        1,memory_order_relaxed);
                    if(!keep) break;
                }
                bool requeue=false;
                {
                    lock_guard lock(node->mu);
                    node->frontier_claimed.store(false,memory_order_relaxed);
                    requeue=!node->retry_ops.empty() &&
                        !node->obsolete.load(memory_order_relaxed) &&
                        !stop.load(memory_order_relaxed);
                }
                node_frontier->finish_task();
                if(requeue) {
                    node_frontier_requeues.fetch_add(1,memory_order_relaxed);
                    node_frontier->push(node);
                }
            }
        } catch(...) {
            {
                lock_guard lock(state_mu);
                if(!worker_error) worker_error=current_exception();
            }
            stop.store(true,memory_order_relaxed);
            node_frontier->notify_all();
        }
    };

    auto worker=[&](size_t) {
        if(use_node_frontier) {
            node_frontier_worker(0);
            return;
        }
        vector<V2Task> local_tasks;
        if(graph_worker_local_task_budget>0)
            local_tasks.reserve(graph_worker_local_task_budget);
        bool batch_active=false;
        try {
            while (!stop.load(memory_order_relaxed) && Clock::now()<deadline) {
                V2Task task;
                shared_ptr<V2Node> retry_node;
                {
                    auto lock=queue->lock();
                    if (internal_lns_enabled) {
                        // Persistent worker pool: an empty queue is a quiet
                        // frontier, not process termination.  The internal
                        // direction scheduler may inject a new macro seed at
                        // any time without rebuilding the graph or workers.
                        while((queue->empty() ||
                              internal_direction_paused.load(memory_order_relaxed)) &&
                              !stop.load(memory_order_relaxed) &&
                              Clock::now()<deadline) {
                            queue->wait_until(lock,deadline,[&] {
                                return stop.load(memory_order_relaxed) ||
                                       (!internal_direction_paused.load(
                                            memory_order_relaxed) &&
                                        !queue->empty());
                            });
                        }
                        if (stop.load(memory_order_relaxed) ||
                            Clock::now()>=deadline) break;
                        if(queue->prefer_retry_node_locked()) {
                            auto retry=queue->take_retry_node_locked();
                            if(!retry) continue;
                            retry_node=move(*retry);
                            queue->start_task_locked();
                            batch_active=true;
                        } else {
                            auto next=queue->take();
                            if (next) {
                                task=move(*next);
                                queue->start_task_locked();
                                batch_active=true;
                            } else {
                                auto retry=queue->take_retry_node_locked();
                                if (!retry) continue;
                                retry_node=move(*retry);
                                queue->start_task_locked();
                                batch_active=true;
                            }
                        }
                    } else {
                        if (queue->empty() && queue->active()==0) break;
                        queue->wait_until(lock,deadline,[&] {
                            return stop.load(memory_order_relaxed) || !queue->empty() ||
                                   queue->active()==0;
                        });
                        if (stop.load(memory_order_relaxed) || Clock::now()>=deadline) break;
                        if(queue->prefer_retry_node_locked()) {
                            auto retry=queue->take_retry_node_locked();
                            if(!retry) continue;
                            retry_node=move(*retry);
                            queue->start_task_locked();
                            batch_active=true;
                        } else {
                            auto next=queue->take();
                            if (!next) {
                                auto retry=queue->take_retry_node_locked();
                                if (!retry) {
                                    if (queue->active()==0) break;
                                    continue;
                                }
                                retry_node=move(*retry);
                                queue->start_task_locked();
                                batch_active=true;
                            } else {
                                task=move(*next);
                                queue->start_task_locked();
                                batch_active=true;
                            }
                        }
                    }
                }

                // Node-level retry path: the node is still the graph's source
                // of truth.  Rebuild only the lightweight scheduled operations,
                // process the resulting same-node tasks locally, and release
                // the node claim.  Dropped task objects are therefore a memory
                // optimization, not a permanent pruning decision.
                if(retry_node) {
                    retry_node_batches.fetch_add(1,memory_order_relaxed);
                    local_tasks.clear();
                    worker_local_node=retry_node.get();
                    worker_local_task_buffer=&local_tasks;
                    const size_t rescheduled=resume_node_retries(retry_node);
                    retry_node_ops_rescheduled.fetch_add(
                        rescheduled,memory_order_relaxed);
                    const size_t retry_budget=graph_retry_node_task_budget;
                    size_t local_processed=0;
                    bool keep_processing=true;
                    while(keep_processing && !local_tasks.empty()) {
                        if(stop.load(memory_order_relaxed) ||
                           Clock::now()>=deadline) break;
                        if(internal_lns_enabled &&
                           internal_direction_paused.load(memory_order_relaxed))
                            break;
                        if(local_processed>=retry_budget) break;
                        V2Task next=move(local_tasks.back());
                        local_tasks.pop_back();
                        if(queue->depth_priority_enabled() &&
                           queue->should_defer_existing_task(next)) {
                            queue->defer_task(move(next));
                            continue;
                        }
                        keep_processing=execute_task(move(next));
                        ++local_processed;
                        worker_local_tasks_processed.fetch_add(
                            1,memory_order_relaxed);
                    }
                    worker_local_task_buffer=nullptr;
                    worker_local_node=nullptr;
                    for(auto& pending_task : local_tasks) {
                        if(queue->push(move(pending_task),false))
                            worker_local_tasks_flushed.fetch_add(
                                1,memory_order_relaxed);
                        else
                            worker_local_tasks_flush_failed.fetch_add(
                                1,memory_order_relaxed);
                    }
                    local_tasks.clear();
                    queue->finish_task();
                    batch_active=false;
                    continue;
                }

                if(queue->depth_priority_enabled() &&
                   queue->should_defer_existing_task(task)) {
                    queue->defer_task(move(task));
                    queue->finish_task();
                    batch_active=false;
                    continue;
                }

                if(graph_worker_local_task_budget==0) {
                    execute_task(move(task));
                } else {
                    worker_local_batches.fetch_add(1,memory_order_relaxed);
                    local_tasks.clear();
                    worker_local_node=task.node.get();
                    local_tasks.push_back(move(task));
                    worker_local_task_buffer=&local_tasks;
                    size_t local_processed=0;
                    bool keep_processing=true;
                    while(keep_processing && !local_tasks.empty()) {
                        if(stop.load(memory_order_relaxed) ||
                           Clock::now()>=deadline) break;
                        if(internal_lns_enabled &&
                           internal_direction_paused.load(memory_order_relaxed))
                            break;
                        if(local_processed>=graph_worker_local_task_budget) {
                            worker_local_budget_exhausted.fetch_add(
                                1,memory_order_relaxed);
                            break;
                        }
                        V2Task next=move(local_tasks.back());
                        local_tasks.pop_back();
                        if(queue->depth_priority_enabled() &&
                           queue->should_defer_existing_task(next)) {
                            queue->defer_task(move(next));
                            continue;
                        }
                        keep_processing=execute_task(move(next));
                        ++local_processed;
                        worker_local_tasks_processed.fetch_add(
                            1,memory_order_relaxed);
                    }
                    worker_local_task_buffer=nullptr;
                    worker_local_node=nullptr;
                    // Never keep pending work private while returning the
                    // queue slot; flush it back to the shared frontier.
                    for(auto& pending_task : local_tasks) {
                        if(queue->push(move(pending_task),false))
                            worker_local_tasks_flushed.fetch_add(
                                1,memory_order_relaxed);
                        else
                            worker_local_tasks_flush_failed.fetch_add(
                                1,memory_order_relaxed);
                    }
                    local_tasks.clear();
                }
                queue->finish_task();
                batch_active=false;
                if(stop.load(memory_order_relaxed) ||
                   Clock::now()>=deadline) break;
            }
        } catch (...) {
            worker_local_task_buffer=nullptr;
            worker_local_node=nullptr;
            {
                lock_guard lock(state_mu);
                if (!worker_error) worker_error=current_exception();
            }
            stop.store(true,memory_order_relaxed);
            frontier_notify_all();
            if(batch_active) queue->finish_task();
        }
    };

    auto maybe_cold_state_sweep=[&]() {
        if(!cold_state_enabled) return;
        const size_t total_nodes=registered_nodes.load(memory_order_relaxed);
        if(total_nodes<cold_state_start_nodes) return;
        const size_t last_total=cold_state_last_sweep_nodes.load(memory_order_relaxed);
        if(total_nodes>=last_total &&
           total_nodes-last_total<cold_state_interval_nodes) return;
        bool expected=false;
        if(!cold_state_sweep_running.compare_exchange_strong(
               expected,true,memory_order_relaxed,memory_order_relaxed)) return;
        vector<shared_ptr<V2Node>> nodes;
        {
            lock_guard lock(index_mu);
            nodes.reserve(index.size());
            index.for_each_node([&](const shared_ptr<V2Node>& node) {
                if(node) nodes.push_back(node);
            });
        }
        size_t released_nodes=0;
        uint64_t released_bytes=0;
        const bool validate_cold=getenv("PACKER_COLD_STATE_VALIDATE")!=nullptr;
        for(const auto& node : nodes) {
            if(!node) continue;
            if(node->active_uses.load(memory_order_relaxed)!=0) continue;
            if(node->frontier_queued.load(memory_order_relaxed) ||
               node->frontier_claimed.load(memory_order_relaxed)) continue;
            lock_guard lock(node->mu);
            if(node->cold_state) continue;
            if(node->compact_payload_released || node->compact_layout.empty())
                continue;

            // Release only if every tile can be rebuilt bit-exactly from the
            // preserved profile pose and source form.  This release-time check
            // is not gated by PACKER_COLD_STATE_VALIDATE, because correctness
            // must not depend on a debug environment variable.  Tiles without
            // a profile pose, invalid form pointers, missing geometry, or a
            // reconstruction mismatch keep the node hot.
            bool profile_reconstructable=node->cold_model!=nullptr;
            for(size_t i=0;profile_reconstructable &&
                  i<node->compact_layout.tiles.size();++i) {
                profile_reconstructable=cold_geometry_reconstructs_exactly(
                    node->compact_layout.tiles[i],*node->cold_model);
            }
            if(!profile_reconstructable) {
                cold_state_reconstruction_skips.fetch_add(
                    1,memory_order_relaxed);
                continue;
            }

            // Keep the operation maps, retry intents and producer cursors
            // exactly as they were.  They are semantic continuation state, not
            // a cache: clearing them would make a thawed node look less
            // expanded and change the frontier.
            vector<CompactTile> expected_compact;
            if(validate_cold) expected_compact=node->compact_layout.tiles;

            auto cold=make_shared<vector<ColdTile>>(
                make_cold_tiles(node->compact_layout));
            const uint64_t compact_bytes=static_cast<uint64_t>(
                node->compact_layout.tiles.capacity())*sizeof(CompactTile);
            const uint64_t cold_bytes=static_cast<uint64_t>(
                cold->capacity())*sizeof(ColdTile);
            node->cold_tiles=move(cold);
            node->compact_layout=CompactLayout{};
            node->compact_payload_released=true;
            node->cold_state=true;

            if(validate_cold) {
                cold_state_validation_checks.fetch_add(1,memory_order_relaxed);
                const Layout hydrated=node->layout_uncached();
                bool mismatch=hydrated.size()!=expected_compact.size();
                for(size_t i=0;!mismatch && i<expected_compact.size();++i) {
                    if(!cold_tile_matches_compact(
                            hydrated[i],expected_compact[i])) {
                        mismatch=true;
                        break;
                    }
                    // For profile-generated tiles the reconstruction recipe
                    // is exact, including ring order.  Verify the polygon
                    // itself, not merely the canonical key.
                    const Tile expected=compact_tile_materialize(
                        expected_compact[i]);
                    if(expected.has_profile_pose &&
                       !tile_poly_exactly_equal(
                           hydrated[i].poly(),expected.poly())) mismatch=true;
                }
                if(mismatch)
                    cold_state_validation_failures.fetch_add(
                        1,memory_order_relaxed);
            }
            ++released_nodes;
            released_bytes+=compact_bytes>cold_bytes?
                compact_bytes-cold_bytes:0;
        }
        cold_state_sweeps.fetch_add(1,memory_order_relaxed);
        cold_state_nodes.fetch_add(released_nodes,memory_order_relaxed);
        cold_state_estimated_bytes_released.fetch_add(
            released_bytes,memory_order_relaxed);
        cold_state_last_sweep_nodes.store(total_nodes,memory_order_relaxed);
        cold_state_sweep_running.store(false,memory_order_relaxed);
    };
    cold_sweep_callback=[&](){ maybe_cold_state_sweep(); };

    auto run_worker_wave=[&]() {
        maybe_cold_state_sweep();
        vector<jthread> workers;
        for (int i=0;i<max(1,threads);++i) workers.emplace_back([&]{worker(0);});
        for (auto& thread : workers) thread.join();
        if (worker_error) rethrow_exception(worker_error);
    };

    if(internal_lns_enabled) {
        // ------------------------------------------------------------------
        // Persistent single-graph direction scheduler.
        //
        // The worker pool below is started once and lives until the global
        // deadline.  Each direction injects one macro-perturbed partial seed
        // into the same index, purges stale queued work, and then lets the same
        // workers continue.  No process restart, visited reset, or threshold
        // relaxation occurs between directions.
        // ------------------------------------------------------------------
        struct InternalDirectionRecord {
            uint64_t epoch=0;
            string direction;
            string trigger;
            size_t source_parts=0;
            size_t seed_parts=0;
            size_t requested_remove=0;
            size_t removed_parts=0;
            size_t focused_types=0;
            uint64_t expanded_start=0,expanded_end=0;
            uint64_t nodes_before=0,nodes_after=0;
            uint64_t queue_purged=0;
            uint64_t queue_suspended=0;
            uint64_t queue_resumed=0;
            uint64_t queue_dropped_before=0,queue_dropped_after=0;
            uint64_t node_budget_checkpoints=0;
            uint64_t node_budget_extensions=0;
            uint64_t node_budget_add_yield_extensions=0;
            uint64_t direction_added_nodes=0;
            uint64_t direction_add_children=0;
            uint64_t direction_complete_candidates=0;
            uint64_t direction_complete_threshold_rejections=0;
            size_t direction_best_partial_parts=0;
            double direction_best_partial_hardness_mm3=0.0;
            double direction_best_partial_top_mm=numeric_limits<double>::infinity();
            uint64_t direction_last_progress_expanded=0;
            double direction_last_progress_sec=0.0;
            uint64_t direction_last_deep_progress_expanded=0;
            uint64_t direction_last_deep_progress_nodes=0;
            double direction_last_deep_progress_sec=0.0;
            uint64_t direction_deep_progress_events=0;
            uint64_t direction_churn_progress_events=0;
            uint64_t recent_window_expanded=0;
            uint64_t recent_window_complete_candidates=0;
            double recent_add_child_yield=0.0;
            string direction_switch_reason;
            size_t resume_attempts=0;
            bool resumed_from_suspension=false;
            double start_sec=0.0,end_sec=0.0;
            double best_lid_before=numeric_limits<double>::infinity();
            double best_lid_after=numeric_limits<double>::infinity();
            bool inserted=false;
            bool improved=false;
            bool quiet_exit=false;
            bool node_budget_hit=false;
            bool bootstrap_mode=false;
            vector<string> removed_type_ids;
        };
        struct SuspendedFrontier {
            InternalDirectionRecord record;
            vector<V2Task> tasks;
            vector<shared_ptr<V2Node>> nodes;
            uint64_t suspended_sec=0;
            size_t resume_attempts=0;
        };
        struct InternalStatusSample {
            double sec=0.0;
            double episode_sec=0.0;
            uint64_t epoch=0;
            string direction;
            bool resumed_from_suspension=false;
            uint64_t expanded_total=0;
            uint64_t expanded_direction=0;
            uint64_t nodes_total=0;
            uint64_t nodes_direction=0;
            size_t queue_pending=0;
            size_t queue_deferred=0;
            size_t queue_total=0;
            size_t queue_active=0;
            size_t suspended_tasks=0;
            size_t suspended_frontiers=0;
            double best_lid_mm=numeric_limits<double>::infinity();
            size_t best_partial_parts=0;
            double best_partial_hardness_mm3=0.0;
            double best_partial_top_mm=numeric_limits<double>::infinity();
            uint64_t since_progress_exp=0;
            double since_progress_sec=0.0;
            uint64_t since_deep_progress_exp=0;
            uint64_t since_deep_progress_nodes=0;
            uint64_t deep_progress_events=0;
            uint64_t churn_progress_events=0;
            uint64_t recent_window_expanded=0;
            double recent_add_child_yield=0.0;
            uint64_t recent_complete_candidates=0;
            uint64_t complete_candidates_direction=0;
            uint64_t complete_threshold_rejections_direction=0;
            uint64_t node_budget_checkpoints=0;
            uint64_t node_budget_extensions=0;
            uint64_t next_node_budget=0;
            double expanded_per_sec=0.0;
            uint64_t queue_dropped_total=0;
            size_t rss_kb=0;
        };
        vector<InternalDirectionRecord> direction_history;
        vector<InternalStatusSample> status_history;
        // A small elite pool of deep partial seeds produced by earlier macro
        // perturbations.  Failure rounds can destroy from one of these instead
        // of always re-perturbing the complete incumbent.
        vector<pair<Layout,shared_ptr<V2Node>>> elite_partial_layouts;
        const vector<string> direction_order{
            "top","support","region","layer","type","random","empty"};
        uint64_t next_direction_epoch=1;
        size_t direction_index=0;
        size_t failure_streak=0;
        bool force_top_destroy=false;
        bool initial_completion_attempted=false;
        double last_wall_detection_sec=-numeric_limits<double>::infinity();
        uint64_t wall_detection_cooldown_blocks=0;
        mt19937_64 direction_rng(
            static_cast<uint64_t>(model.input.cfg.seed)^0x6a09e667f3bcc909ULL);

        auto best_lid_now=[&]()->double {
            lock_guard lock(state_mu);
            if(!result.found) return numeric_limits<double>::infinity();
            return layout_height(result.solution)-model.input.boxH;
        };
        auto best_source_layout=[&]()->Layout {
            lock_guard lock(state_mu);
            if(result.found) return result.solution;
            if(deepest_partial_node) return deepest_partial_node->layout();
            if(best_node) return best_node->layout();
            return result.best_layout;
        };
        auto select_remove_indices=[&](const Layout& layout,const string& direction,
                                       size_t requested,
                                       mt19937_64& rng)->vector<size_t> {
            const size_t n=layout.size();
            vector<size_t> selected;
            if(n==0) return selected;
            const size_t k=min(n,max<size_t>(1,requested));
            if(direction=="empty" || k>=n) {
                selected.resize(n);
                iota(selected.begin(),selected.end(),size_t{0});
                return selected;
            }
            auto append_unique=[&](size_t index) {
                if(index<n && find(selected.begin(),selected.end(),index)==selected.end())
                    selected.push_back(index);
            };
            auto fill_random=[&]() {
                vector<size_t> rest;
                rest.reserve(n);
                for(size_t i=0;i<n;++i)
                    if(find(selected.begin(),selected.end(),i)==selected.end())
                        rest.push_back(i);
                shuffle(rest.begin(),rest.end(),rng);
                for(size_t index : rest) {
                    if(selected.size()>=k) break;
                    selected.push_back(index);
                }
            };
            if(direction=="random") {
                vector<size_t> all(n);
                iota(all.begin(),all.end(),size_t{0});
                shuffle(all.begin(),all.end(),rng);
                all.resize(k);
                return all;
            }
            if(direction=="top") {
                vector<size_t> order(n);
                iota(order.begin(),order.end(),size_t{0});
                stable_sort(order.begin(),order.end(),[&](size_t a,size_t b) {
                    if(abs(layout[a].top()-layout[b].top())>graph_epsilon)
                        return layout[a].top()>layout[b].top();
                    return layout[a].type<layout[b].type;
                });
                const double top_max=layout[order.front()].top();
                const double band=max(2.0,0.05*max(1.0,model.input.boxH));
                for(size_t index : order) {
                    if(selected.size()>=k) break;
                    if(layout[index].top()<top_max-band-graph_epsilon) break;
                    append_unique(index);
                }
                fill_random();
                return selected;
            }
            auto center_of=[](const Tile& tile) {
                return Vec2{(tile.lo.x+tile.hi.x)*0.5,
                            (tile.lo.y+tile.hi.y)*0.5};
            };
            const double diagonal=max(1.0,sqrt(model.width*model.width+
                                                model.depth*model.depth));
            if(direction=="support") {
                size_t anchor=0;
                for(size_t i=1;i<n;++i)
                    if(layout[i].top()>layout[anchor].top()+graph_epsilon)
                        anchor=i;
                const Vec2 anchor_center=center_of(layout[anchor]);
                const double top_max=max(graph_epsilon,layout[anchor].top());
                vector<pair<double,size_t>> scores;
                scores.reserve(n);
                for(size_t i=0;i<n;++i) {
                    if(i==anchor) {
                        scores.push_back({numeric_limits<double>::infinity(),i});
                        continue;
                    }
                    const double distance=dist2(center_of(layout[i]),anchor_center);
                    const double proximity=1.0/(1.0+distance/diagonal);
                    const double vertical=1.0/(1.0+
                        abs(layout[i].z-layout[anchor].z)/
                        max(1.0,model.input.boxH));
                    const double score=0.55*layout[i].top()/top_max+
                        0.30*proximity+0.15*vertical+
                        1e-6*static_cast<double>(rng()&0xffffULL);
                    scores.push_back({score,i});
                }
                sort(scores.begin(),scores.end(),[](const auto& a,const auto& b) {
                    return a.first>b.first;
                });
                for(const auto& [score,index] : scores) {
                    (void)score;
                    if(selected.size()>=k) break;
                    append_unique(index);
                }
                fill_random();
                return selected;
            }
            if(direction=="region") {
                const array<Vec2,5> anchors{{
                    {0.25*model.width,0.25*model.depth},
                    {0.75*model.width,0.25*model.depth},
                    {0.25*model.width,0.75*model.depth},
                    {0.75*model.width,0.75*model.depth},
                    {0.50*model.width,0.50*model.depth}}};
                const Vec2 anchor=anchors[static_cast<size_t>(rng()%anchors.size())];
                vector<pair<double,size_t>> candidates;
                candidates.reserve(n);
                for(size_t i=0;i<n;++i) {
                    const double score=dist2(center_of(layout[i]),anchor)+
                        static_cast<double>(rng()%1000000ULL)*1e-9*diagonal;
                    candidates.push_back({score,i});
                }
                sort(candidates.begin(),candidates.end());
                for(const auto& [score,index] : candidates) {
                    (void)score;
                    if(selected.size()>=k) break;
                    selected.push_back(index);
                }
                fill_random();
                return selected;
            }
            if(direction=="layer") {
                double zlo=numeric_limits<double>::infinity();
                double zhi=-numeric_limits<double>::infinity();
                for(const auto& tile : layout) {
                    zlo=min(zlo,tile.z);
                    zhi=max(zhi,tile.top());
                }
                uniform_real_distribution<double> z_dist(zlo,zhi);
                const double target=z_dist(rng);
                vector<pair<double,size_t>> candidates;
                candidates.reserve(n);
                for(size_t i=0;i<n;++i) {
                    const double score=abs(layout[i].z-target)+
                        static_cast<double>(rng()%1000000ULL)*1e-9*
                        max(0.5,zhi-zlo);
                    candidates.push_back({score,i});
                }
                sort(candidates.begin(),candidates.end());
                for(const auto& [score,index] : candidates) {
                    (void)score;
                    if(selected.size()>=k) break;
                    selected.push_back(index);
                }
                fill_random();
                return selected;
            }
            // direction == "type": release one frequent type first, then fill.
            map<size_t,size_t> counts;
            for(const auto& tile : layout) ++counts[tile.type];
            vector<pair<size_t,size_t>> type_counts;
            for(const auto& [type,count] : counts)
                type_counts.push_back({count,type});
            sort(type_counts.begin(),type_counts.end(),[](const auto& a,const auto& b) {
                if(a.first!=b.first) return a.first>b.first;
                return a.second<b.second;
            });
            if(!type_counts.empty()) {
                const size_t choice_count=min<size_t>(3,type_counts.size());
                const size_t chosen=type_counts[static_cast<size_t>(rng()%choice_count)].second;
                for(size_t i=0;i<n && selected.size()<k;++i)
                    if(layout[i].type==chosen) selected.push_back(i);
            }
            fill_random();
            return selected;
        };

        struct PartialSnapshot {
            bool has=false;
            size_t parts=0;
            double hardness_mm3=0.0;
            double top_mm=numeric_limits<double>::infinity();
        };
        auto partial_snapshot=[&]()->PartialSnapshot {
            lock_guard lock(state_mu);
            PartialSnapshot snapshot;
            snapshot.has=best_partial_parts>0;
            snapshot.parts=best_partial_parts;
            snapshot.hardness_mm3=best_partial_hardness_mm3;
            snapshot.top_mm=best_partial_top_mm;
            return snapshot;
        };
        auto snapshot_is_better=[](const PartialSnapshot& now,
                                   const PartialSnapshot& before)->bool {
            if(!now.has) return false;
            if(!before.has) return true;
            // Part count dominates: a 37/39 partial is a stronger completion
            // signal than a harder 34/39 subset.  Hardness and top break ties.
            if(now.parts>before.parts) return true;
            if(now.parts<before.parts) return false;
            if(now.hardness_mm3>before.hardness_mm3+1e-6) return true;
            if(abs(now.hardness_mm3-before.hardness_mm3)<=1e-6 &&
               now.top_mm<before.top_mm-graph_epsilon) return true;
            return false;
        };

        const int worker_count=max(1,threads);
        vector<jthread> persistent_workers;
        persistent_workers.reserve(static_cast<size_t>(worker_count));
        for(int i=0;i<worker_count;++i)
            persistent_workers.emplace_back([&]{worker(0);});
        cout<<"internal_lns_start threads="<<worker_count
            <<" scheduler_mode="<<internal_scheduler_mode
            <<" direction_mode=local_progress_stagnation"
            <<" absolute_cap_sec="<<internal_direction_absolute_cap_sec
            <<" min_direction_expansions="<<internal_min_direction_expansions
            <<" stagnation_expansions="<<internal_stagnation_expansions
            <<" progress_grace_expansions="<<internal_progress_grace_expansions
            <<" add_child_yield_threshold="<<internal_add_child_yield_threshold
            <<" checkpoint_allow_add_yield_extension="
            <<(internal_checkpoint_allow_add_yield_extension?"yes":"no")
            <<" checkpoint_add_yield_threshold="
            <<internal_checkpoint_add_yield_threshold
            <<" max_node_budget_extensions="<<internal_max_node_budget_extensions
            <<" no_deep_progress_expansions="<<internal_no_deep_progress_expansions
            <<" no_deep_progress_nodes="<<internal_no_deep_progress_nodes
            <<" bootstrap_enabled="<<(internal_bootstrap_enabled?"yes":"no")
            <<" bootstrap_direction_max_nodes="
            <<internal_bootstrap_direction_max_nodes
            <<" bootstrap_node_budget_extension="
            <<internal_bootstrap_node_budget_extension
            <<" bootstrap_max_node_budget_extensions="
            <<internal_bootstrap_max_node_budget_extensions
            <<" bootstrap_stagnation_expansions="
            <<internal_bootstrap_stagnation_expansions
            <<" bootstrap_no_deep_progress_expansions="
            <<internal_bootstrap_no_deep_progress_expansions
            <<" bootstrap_no_deep_progress_nodes="
            <<internal_bootstrap_no_deep_progress_nodes
            <<" worker_local_task_budget="<<graph_worker_local_task_budget
            <<" retry_node_task_budget="<<graph_retry_node_task_budget
            <<" queue_retry_nodes_enabled="
            <<(graph_queue_retry_nodes_enabled?"yes":"no")
            <<" node_frontier_enabled="
            <<(internal_node_frontier_enabled?"yes":"no")
            <<" node_frontier_width="<<internal_node_frontier_width
            <<" depth_priority_enabled="
            <<(internal_depth_priority_enabled?"yes":"no")
            <<" depth_window="<<internal_depth_window
            <<" pressure_high="<<internal_depth_pressure_high
            <<" pressure_low="<<internal_depth_pressure_low
            <<" deferred_task_cap="<<internal_deferred_task_cap
            <<" status_every_sec="<<internal_status_every_sec
            <<" destroy_base="<<internal_destroy_base
            <<" destroy_growth="<<internal_destroy_growth<<endl;

        vector<SuspendedFrontier> suspended_frontiers;
        uint64_t direction_purged_total=0;
        uint64_t suspended_tasks_at_exit=0;
        uint64_t most_recent_epoch=0;
        bool allow_resume_next=false;

        auto task_is_obsolete=[&](const V2Task& task)->bool {
            if(!task.node) return true;
            if(task.node->search_exhausted.load(memory_order_relaxed)) return true;
            if(task.node->obsolete.load(memory_order_relaxed)) return true;
            if(hard_height_prune &&
               mm2um(task.node->top_mm)>=height_limit_um.load(memory_order_relaxed))
                return true;
            return false;
        };
        auto node_is_obsolete=[&](const shared_ptr<V2Node>& node)->bool {
            if(!node) return true;
            if(node->search_exhausted.load(memory_order_relaxed)) return true;
            if(node->obsolete.load(memory_order_relaxed)) return true;
            if(hard_height_prune &&
               mm2um(node->top_mm)>=height_limit_um.load(memory_order_relaxed))
                return true;
            return false;
        };
        auto frontier_size=[&](const SuspendedFrontier& frontier)->size_t {
            return frontier.tasks.size()+frontier.nodes.size();
        };
        auto purge_suspended_frontier=[&](size_t index,const char* reason) {
            auto& frontier=suspended_frontiers[index];
            const size_t purged=frontier_size(frontier);
            for(const auto& task : frontier.tasks)
                queue->discard_task(task,reason);
            for(auto& node : frontier.nodes) {
                lock_guard lock(node->mu);
                node->retry_ops.clear();
            }
            direction_purged_total+=purged;
            internal_direction_purged_tasks.fetch_add(purged,memory_order_relaxed);
            cout<<"internal_lns_suspended_purge epoch="<<frontier.record.epoch
                <<" direction="<<frontier.record.direction
                <<" reason="<<reason
                <<" items="<<purged
                <<" nodes="<<frontier.nodes.size()
                <<" tasks="<<frontier.tasks.size()<<endl;
            suspended_frontiers.erase(suspended_frontiers.begin()+
                static_cast<ptrdiff_t>(index));
        };
        auto suspended_task_count=[&]()->size_t {
            size_t total=0;
            for(const auto& frontier : suspended_frontiers)
                total+=frontier_size(frontier);
            return total;
        };

        while(!stop.load(memory_order_relaxed) && Clock::now()<deadline) {
            maybe_cold_state_sweep();
            internal_direction_paused.store(true,memory_order_relaxed);
            frontier_notify_all();

            // Re-evaluate deferred frontiers against the latest incumbent
            // threshold.  Obsolete tasks are genuinely valueless and can be
            // discarded; everything else remains suspended and resumable.
            uint64_t deferred_live_tasks=0;
            for(size_t i=0;i<suspended_frontiers.size();) {
                auto& frontier=suspended_frontiers[i];
                size_t purged=0;
                if(use_node_frontier) {
                    size_t write=0;
                    for(size_t node_index=0;node_index<frontier.nodes.size();
                        ++node_index) {
                        auto& node=frontier.nodes[node_index];
                        if(node_is_obsolete(node)) {
                            lock_guard lock(node->mu);
                            node->retry_ops.clear();
                            ++purged;
                        } else {
                            if(write!=node_index)
                                frontier.nodes[write]=move(node);
                            ++write;
                        }
                    }
                    frontier.nodes.resize(write);
                } else {
                    size_t write=0;
                    for(size_t task_index=0;task_index<frontier.tasks.size();
                        ++task_index) {
                        auto& task=frontier.tasks[task_index];
                        if(task_is_obsolete(task)) {
                            queue->discard_task(task,"suspended_obsolete");
                            ++purged;
                        } else {
                            if(write!=task_index)
                                frontier.tasks[write]=move(task);
                            ++write;
                        }
                    }
                    frontier.tasks.resize(write);
                }
                if(purged) {
                    direction_purged_total+=purged;
                    internal_direction_purged_tasks.fetch_add(
                        purged,memory_order_relaxed);
                }
                if(frontier_size(frontier)==0) {
                    suspended_frontiers.erase(
                        suspended_frontiers.begin()+static_cast<ptrdiff_t>(i));
                } else {
                    deferred_live_tasks+=frontier_size(frontier);
                    ++i;
                }
            }
            // Resource cap for preserved frontiers.  This is a resource-limit
            // purge only; the default cap is much larger than one queue.
            while(internal_suspended_task_cap>0 &&
                  deferred_live_tasks>internal_suspended_task_cap &&
                  !suspended_frontiers.empty()) {
                size_t worst=0;
                double worst_score=numeric_limits<double>::infinity();
                for(size_t i=0;i<suspended_frontiers.size();++i) {
                    const auto& record=suspended_frontiers[i].record;
                    const double score=static_cast<double>(record.direction_best_partial_parts)*
                            1e9+record.direction_best_partial_hardness_mm3+
                            (record.improved?1e15:0.0);
                    if(score<worst_score) {
                        worst_score=score;
                        worst=i;
                    }
                }
                const size_t purged=frontier_size(suspended_frontiers[worst]);
                deferred_live_tasks-=purged;
                purge_suspended_frontier(worst,"suspended_resource_cap");
            }
            if(internal_suspended_task_cap==0 && !suspended_frontiers.empty()) {
                while(!suspended_frontiers.empty())
                    purge_suspended_frontier(
                        suspended_frontiers.size()-1,"suspended_resource_cap");
                deferred_live_tasks=0;
            }

            SuspendedFrontier resumed_frontier;
            bool resume_this_episode=false;
            if(allow_resume_next) {
                size_t best_index=numeric_limits<size_t>::max();
                double best_score=-numeric_limits<double>::infinity();
                for(size_t i=0;i<suspended_frontiers.size();++i) {
                    const auto& frontier=suspended_frontiers[i];
                    if(frontier.resume_attempts>=internal_max_resume_attempts)
                        continue;
                    // Give a fresh direction at least one full episode before
                    // resuming the frontier it just produced.
                    if(frontier.record.epoch==most_recent_epoch) continue;
                    const auto& record=frontier.record;
                    const double score=static_cast<double>(record.direction_best_partial_parts)*
                            1e9+record.direction_best_partial_hardness_mm3+
                            static_cast<double>(frontier_size(frontier))*1e3+
                            (record.improved?1e15:0.0);
                    if(score>best_score) {
                        best_score=score;
                        best_index=i;
                    }
                }
                if(best_index!=numeric_limits<size_t>::max()) {
                    resumed_frontier=move(suspended_frontiers[best_index]);
                    suspended_frontiers.erase(suspended_frontiers.begin()+
                        static_cast<ptrdiff_t>(best_index));
                    deferred_live_tasks-=frontier_size(resumed_frontier);
                    resume_this_episode=true;
                }
            }

            InternalDirectionRecord record;
            const uint64_t expanded_before=expanded.load(memory_order_relaxed);
            const uint64_t nodes_before=registered_nodes.load(memory_order_relaxed);
            const uint64_t add_children_before=add_edges.load(memory_order_relaxed);
            const uint64_t complete_candidates_before=
                complete_candidates_validated_count.load(memory_order_relaxed);
            const uint64_t complete_threshold_before=
                complete_threshold_rejection_count.load(memory_order_relaxed);
            const uint64_t dropped_before=frontier_dropped();
            const double start_sec=elapsed_seconds();
            const double best_before=best_lid_now();
            const PartialSnapshot start_partial=partial_snapshot();
            // Bootstrap budgets are for true empty-box exploration.  A
            // caller-supplied partial seed already has structure; using the
            // 50k-node bootstrap budget for every repair direction causes
            // massive node churn without completion progress.  Seeded runs
            // use the normal bounded direction budget instead.
            const bool seeded_nonempty =
                initial_placed>0 || (seed_layout && !seed_layout->empty());
            const bool bootstrap_episode=
                internal_bootstrap_enabled && !isfinite(best_before) &&
                !seeded_nonempty;
            const size_t episode_direction_max_nodes=bootstrap_episode ?
                internal_bootstrap_direction_max_nodes :
                internal_direction_max_nodes;
            const size_t episode_node_budget_extension=bootstrap_episode ?
                internal_bootstrap_node_budget_extension :
                internal_node_budget_extension;
            const size_t episode_max_node_budget_extensions=bootstrap_episode ?
                internal_bootstrap_max_node_budget_extensions :
                internal_max_node_budget_extensions;
            const size_t episode_stagnation_expansions=bootstrap_episode ?
                internal_bootstrap_stagnation_expansions :
                internal_stagnation_expansions;
            const size_t episode_no_deep_progress_expansions=bootstrap_episode ?
                internal_bootstrap_no_deep_progress_expansions :
                internal_no_deep_progress_expansions;
            const size_t episode_no_deep_progress_nodes=bootstrap_episode ?
                internal_bootstrap_no_deep_progress_nodes :
                internal_no_deep_progress_nodes;

            if(resume_this_episode) {
                record=move(resumed_frontier.record);
                record.epoch=next_direction_epoch++;
                record.trigger="resume_suspended_frontier";
                record.resumed_from_suspension=true;
                record.bootstrap_mode=bootstrap_episode;
                record.expanded_start=expanded_before;
                record.nodes_before=nodes_before;
                record.queue_purged=0;
                record.queue_suspended=0;
                record.queue_resumed=0;
                record.queue_dropped_before=dropped_before;
                record.start_sec=start_sec;
                record.best_lid_before=best_before;
                record.improved=false;
                record.quiet_exit=false;
                record.node_budget_hit=false;
                record.node_budget_checkpoints=0;
                record.node_budget_extensions=0;
                record.node_budget_add_yield_extensions=0;
                record.direction_added_nodes=0;
                record.direction_add_children=0;
                record.direction_complete_candidates=0;
                record.direction_complete_threshold_rejections=0;
                record.direction_best_partial_parts=start_partial.parts;
                record.direction_best_partial_hardness_mm3=start_partial.hardness_mm3;
                record.direction_best_partial_top_mm=start_partial.top_mm;
                record.direction_last_progress_expanded=expanded_before;
                record.direction_last_progress_sec=start_sec;
                record.direction_last_deep_progress_expanded=expanded_before;
                record.direction_last_deep_progress_nodes=nodes_before;
                record.direction_last_deep_progress_sec=start_sec;
                record.direction_deep_progress_events=0;
                record.direction_churn_progress_events=0;
                record.direction_switch_reason.clear();
                record.recent_window_expanded=0;
                record.recent_window_complete_candidates=0;
                record.recent_add_child_yield=0.0;
                record.resume_attempts=resumed_frontier.resume_attempts+1;

                size_t resumed_count=0;
                size_t rejected_count=0;
                if(use_node_frontier) {
                    for(auto& node : resumed_frontier.nodes) {
                        node_frontier->push(node);
                        ++resumed_count;
                    }
                } else {
                    for(auto& task : resumed_frontier.tasks) {
                        if(submit_task(move(task),true)) ++resumed_count;
                        else ++rejected_count;
                    }
                }
                record.queue_resumed=resumed_count;
                record.queue_purged+=rejected_count;
                direction_purged_total+=rejected_count;
                internal_direction_resumed_tasks.fetch_add(
                    resumed_count,memory_order_relaxed);
                internal_direction_purged_tasks.fetch_add(
                    rejected_count,memory_order_relaxed);
                cout<<"internal_lns_resume epoch="<<record.epoch
                    <<" direction="<<record.direction
                    <<" source_epoch="<<resumed_frontier.record.epoch
                    <<" resumed_tasks="<<resumed_count
                    <<" rejected_tasks="<<rejected_count
                    <<" seed_parts="<<record.seed_parts
                    <<" best_lid_before="<<fixed<<setprecision(3)
                    <<(isfinite(best_before)?best_before:-1.0)
                    <<" elapsed_sec="<<start_sec<<endl;
                if(event_log.enabled) {
                    ostringstream j;
                    j<<"{\"t\":"<<fixed<<setprecision(6)<<start_sec
                     <<",\"event\":\"internal_lns_resume\""
                     <<",\"epoch\":"<<record.epoch
                     <<",\"source_epoch\":"<<resumed_frontier.record.epoch
                     <<",\"direction\":\""<<graph_log_json_string(record.direction)<<"\""
                     <<",\"resumed_tasks\":"<<resumed_count
                     <<",\"rejected_tasks\":"<<rejected_count
                     <<"}";
                    event_log.log(j.str(),true);
                }
            } else {
                string direction;
                const bool have_complete_before=isfinite(best_before);
                if(!initial_completion_attempted && seeded_nonempty &&
                   !have_complete_before) {
                    // Before macro perturbing a caller-supplied seed, spend
                    // one bounded direction trying to complete it in place.
                    // This prevents every iteration from destroying a good
                    // partial before asking whether its missing parts fit.
                    direction="complete";
                    initial_completion_attempted=true;
                } else if(force_top_destroy) {
                    direction="top";
                    force_top_destroy=false;
                } else {
                    direction=direction_order[
                        direction_index%direction_order.size()];
                }
                Layout source=best_source_layout();
                shared_ptr<V2Node> source_node;
                if(direction!="empty" && failure_streak>0 &&
                   !elite_partial_layouts.empty() &&
                   internal_elite_source_percent>0 &&
                   (direction_rng()%100ULL)<internal_elite_source_percent) {
                    auto& elite=elite_partial_layouts[
                        static_cast<size_t>(direction_rng()%elite_partial_layouts.size())];
                    // Never replace a deeper source with a smaller seed merely
                    // for diversity; the destroy operation already supplies
                    // the perturbation.
                    if(elite.first.size()>=source.size()) {
                        source=elite.first;
                        source_node=elite.second;
                    }
                }
                if(!source_node) {
                    const Key source_key=model.key(source);
                    lock_guard lock(index_mu);
                    auto candidates=index.lookup_layout(source_key);
                    for(const auto& candidate : candidates) {
                        if(candidate->contact_graph_state==
                           V2ContactGraphState::Exact) {
                            source_node=candidate;
                            break;
                        }
                    }
                }
                const size_t source_n=source.size();
                const double raw_k=static_cast<double>(internal_destroy_base)*
                    pow(internal_destroy_growth,
                        static_cast<double>(min<size_t>(failure_streak,64)));
                size_t requested_k=source_n==0 ? 0 :
                    min<size_t>(source_n,max<size_t>(1,
                        static_cast<size_t>(llround(raw_k))));
                requested_k=min<size_t>(requested_k,
                    internal_destroy_max_parts);
                if(direction=="empty") requested_k=source_n;
                else if(direction=="complete") requested_k=0;
                else if(source_n>0) requested_k=min<size_t>(source_n-1,requested_k);
                if(source_n<=1 && direction!="empty" &&
                   direction!="complete") direction="empty";
                const uint64_t epoch=next_direction_epoch++;
                const size_t source_parts=source.size();

                vector<size_t> selected;
                if(direction!="complete")
                    selected=select_remove_indices(
                        source,direction,requested_k,direction_rng);
                sort(selected.begin(),selected.end(),greater<size_t>());
                Layout partial=source;
                vector<size_t> removed_types;
                for(size_t index : selected) {
                    if(index>=partial.size()) continue;
                    removed_types.push_back(partial[index].type);
                    partial.erase(partial.begin()+static_cast<ptrdiff_t>(index));
                }
                while(!partial.empty() &&
                      mm2um(layout_height(partial))>=
                          height_limit_um.load(memory_order_relaxed)) {
                    size_t top_index=0;
                    for(size_t i=1;i<partial.size();++i)
                        if(partial[i].top()>partial[top_index].top()+graph_epsilon)
                            top_index=i;
                    removed_types.push_back(partial[top_index].type);
                    partial.erase(partial.begin()+static_cast<ptrdiff_t>(top_index));
                }
                vector<size_t> unique_types;
                for(size_t type : removed_types)
                    if(find(unique_types.begin(),unique_types.end(),type)==
                       unique_types.end())
                        unique_types.push_back(type);

                record.epoch=epoch;
                record.direction=direction;
                record.trigger=direction=="complete" ?
                    "seed_completion" : "local_lns_perturbation";
                record.bootstrap_mode=bootstrap_episode;
                record.source_parts=source_parts;
                record.requested_remove=requested_k;
                record.removed_parts=removed_types.size();
                record.seed_parts=partial.size();
                record.focused_types=unique_types.size();
                record.expanded_start=expanded_before;
                record.nodes_before=nodes_before;
                record.queue_dropped_before=dropped_before;
                record.start_sec=start_sec;
                record.best_lid_before=best_before;
                record.direction_best_partial_parts=start_partial.parts;
                record.direction_best_partial_hardness_mm3=start_partial.hardness_mm3;
                record.direction_best_partial_top_mm=start_partial.top_mm;
                record.direction_last_progress_expanded=expanded_before;
                record.direction_last_progress_sec=start_sec;
                record.direction_last_deep_progress_expanded=expanded_before;
                record.direction_last_deep_progress_nodes=nodes_before;
                record.direction_last_deep_progress_sec=start_sec;
                record.direction_deep_progress_events=0;
                record.direction_churn_progress_events=0;
                for(size_t type : unique_types)
                    record.removed_type_ids.push_back(graph_type_id(type));

                auto [seed_node,inserted]=register_node(move(partial),"lns_seed",nullptr,
                    numeric_limits<size_t>::max(),numeric_limits<size_t>::max(),
                    numeric_limits<size_t>::max(),true,source_node);
                if(!seed_node) {
                    record.inserted=false;
                } else {
                    {
                        lock_guard lock(seed_node->mu);
                        seed_node->direction_epoch=epoch;
                        seed_node->freed_space=true;
                        seed_node->readd_queue=unique_types;
                        for(size_t type : unique_types)
                            seed_node->recovery_targets.insert(type);
                    }
                    record.inserted=true;
                    internal_perturbation_count.fetch_add(1,memory_order_relaxed);
                    if(inserted) {
                        internal_seed_nodes.fetch_add(1,memory_order_relaxed);
                        if(seed_node->part_count()>=2) {
                            elite_partial_layouts.push_back(
                                {seed_node->layout(),seed_node});
                            if(elite_partial_layouts.size()>12) {
                                sort(elite_partial_layouts.begin(),
                                     elite_partial_layouts.end(),
                                    [&](const auto& a,const auto& b) {
                                        if(a.first.size()!=b.first.size())
                                            return a.first.size()>b.first.size();
                                        return layout_height(a.first)<layout_height(b.first);
                                    });
                                elite_partial_layouts.resize(12);
                            }
                        }
                    } else {
                        internal_duplicate_seeds.fetch_add(1,memory_order_relaxed);
                    }
                    schedule_add(seed_node);
                    size_t focused=0;
                    for(size_t type : unique_types) {
                        schedule_add_type(seed_node,type,true);
                        ++focused;
                    }
                    record.focused_types=focused;
                    cout<<"internal_lns_direction epoch="<<epoch
                        <<" direction="<<direction
                        <<" bootstrap="<<(bootstrap_episode?"yes":"no")
                        <<" node_limit="<<episode_direction_max_nodes
                        <<" source_parts="<<source_parts
                        <<" remove_k="<<record.removed_parts
                        <<" seed_parts="<<record.seed_parts
                        <<" focused_types="<<focused
                        <<" inserted="<<(inserted?"yes":"duplicate")
                        <<" best_lid_before="<<fixed<<setprecision(3)
                        <<(isfinite(best_before)?best_before:-1.0)
                        <<" elapsed_sec="<<start_sec<<endl;
                    if(event_log.enabled) {
                        ostringstream j;
                        j<<"{\"t\":"<<fixed<<setprecision(6)<<start_sec
                         <<",\"event\":\"internal_direction\""
                         <<",\"epoch\":"<<epoch
                         <<",\"direction\":\""<<graph_log_json_string(direction)<<"\""
                         <<",\"bootstrap\":"<<(bootstrap_episode?"true":"false")
                         <<",\"node_limit\":"<<episode_direction_max_nodes
                         <<",\"source_parts\":"<<source_parts
                         <<",\"remove_parts\":"<<record.removed_parts
                         <<",\"seed_parts\":"<<record.seed_parts
                         <<",\"focused_types\":"<<record.focused_types
                         <<",\"inserted\":"<<(inserted?"true":"false")
                         <<",\"best_lid_before_mm\":"<<best_before
                         <<"}";
                        event_log.log(j.str(),true);
                    }
                }
            }

            // Release the workers into this direction/frontier.
            internal_direction_paused.store(false,memory_order_relaxed);
            frontier_notify_all();

            const auto episode_started=Clock::now();
            uint64_t window_start_expanded=expanded_before;
            uint64_t window_start_add_children=add_children_before;
            uint64_t window_start_complete=complete_candidates_before;
            uint64_t last_deep_progress_expanded=expanded_before;
            uint64_t last_deep_progress_nodes=nodes_before;
            size_t last_deep_partial_parts=start_partial.parts;
            double last_deep_partial_hardness=start_partial.hardness_mm3;
            double last_deep_partial_top=start_partial.top_mm;
            uint64_t last_deep_complete=complete_candidates_before;
            uint64_t last_churn_add_children=add_children_before;
            uint64_t wall_window_start_expanded=expanded_before;
            uint64_t wall_window_start_children=add_children_before;
            uint64_t wall_window_start_height_pruned=
                height_pruned_child_count.load(memory_order_relaxed);
            uint64_t deep_progress_events=0;
            uint64_t churn_progress_events=0;
            double last_deep_progress_sec=start_sec;
            uint64_t next_node_budget=nodes_before+episode_direction_max_nodes;
            uint64_t checkpoint_expanded=expanded_before;
            uint64_t checkpoint_add_children=add_children_before;
            uint64_t checkpoint_complete=complete_candidates_before;
            size_t checkpoint_partial_parts=start_partial.parts;
            double checkpoint_partial_hardness=start_partial.hardness_mm3;
            double checkpoint_partial_top=start_partial.top_mm;
            double checkpoint_best_lid=best_before;
            uint64_t checkpoint_nodes=nodes_before;
            bool queue_was_quiet=false;
            string switch_reason;
            uint64_t last_status_expanded=expanded_before;
            double last_status_sec=elapsed_seconds();
            double next_status_sec=last_status_sec+internal_status_every_sec;

            while(!stop.load(memory_order_relaxed) && Clock::now()<deadline) {
                this_thread::sleep_for(chrono::milliseconds(100));
                maybe_cold_state_sweep();
                const double episode_elapsed=
                    chrono::duration<double>(Clock::now()-episode_started).count();
                const uint64_t expanded_now=expanded.load(memory_order_relaxed);
                const uint64_t nodes_now=registered_nodes.load(memory_order_relaxed);
                const uint64_t add_children_now=add_edges.load(memory_order_relaxed);
                const uint64_t complete_now=
                    complete_candidates_validated_count.load(memory_order_relaxed);
                const uint64_t threshold_now=
                    complete_threshold_rejection_count.load(memory_order_relaxed);
                const double best_now=best_lid_now();
                const PartialSnapshot partial_now=partial_snapshot();
                const bool quiet_now=frontier_is_quiet();

                const uint64_t local_expanded=expanded_now-record.expanded_start;
                record.direction_add_children=
                    add_children_now-add_children_before;
                record.direction_complete_candidates=
                    complete_now-complete_candidates_before;
                record.direction_complete_threshold_rejections=
                    threshold_now-complete_threshold_before;
                record.direction_best_partial_parts=partial_now.parts;
                record.direction_best_partial_hardness_mm3=partial_now.hardness_mm3;
                record.direction_best_partial_top_mm=partial_now.top_mm;

                const uint64_t wall_window_expanded=
                    expanded_now-wall_window_start_expanded;
                const uint64_t wall_window_children=
                    add_children_now-wall_window_start_children;
                const uint64_t wall_window_height_pruned=
                    height_pruned_child_count.load(memory_order_relaxed)-
                    wall_window_start_height_pruned;
                if(wall_window_expanded>=
                       internal_wall_yield_window_expansions) {
                    const bool wall_candidate=
                        wall_window_children==0 &&
                        wall_window_height_pruned>0;
                    wall_window_start_expanded=expanded_now;
                    wall_window_start_children=add_children_now;
                    wall_window_start_height_pruned=
                        height_pruned_child_count.load(memory_order_relaxed);
                    if(wall_candidate) {
                        const double now_sec=elapsed_seconds();
                        const bool enough_direction_work=
                            local_expanded>=
                                internal_wall_min_direction_expansions;
                        const bool cooldown_elapsed=
                            now_sec-last_wall_detection_sec>=
                                internal_wall_cooldown_sec;
                        if(enough_direction_work && cooldown_elapsed) {
                            internal_wall_detections.fetch_add(
                                1,memory_order_relaxed);
                            last_wall_detection_sec=now_sec;
                            ++failure_streak;
                            force_top_destroy=true;
                            switch_reason="wall_detected_add_dead_end";
                            break;
                        }
                        if(!enough_direction_work || !cooldown_elapsed)
                            wall_detection_cooldown_blocks++;
                    }
                }

                const uint64_t window_expanded=
                    expanded_now-window_start_expanded;
                const uint64_t window_add_children=
                    add_children_now-window_start_add_children;
                const uint64_t window_complete=
                    complete_now-window_start_complete;
                const double recent_yield=window_expanded>0 ?
                    static_cast<double>(window_add_children)/
                        static_cast<double>(window_expanded) : 0.0;
                record.recent_window_expanded=window_expanded;
                record.recent_window_complete_candidates=window_complete;
                record.recent_add_child_yield=recent_yield;
                if(window_expanded>=internal_progress_window_expansions) {
                    window_start_expanded=expanded_now;
                    window_start_add_children=add_children_now;
                    window_start_complete=complete_now;
                }

                bool deep_progress=false;
                if(isfinite(best_now) &&
                   (!isfinite(record.best_lid_before) ||
                    best_now<record.best_lid_before-1e-6))
                    deep_progress=true;
                if(snapshot_is_better(partial_now, PartialSnapshot{
                        .has=last_deep_partial_parts>0,
                        .parts=last_deep_partial_parts,
                        .hardness_mm3=last_deep_partial_hardness,
                        .top_mm=last_deep_partial_top}))
                    deep_progress=true;
                if(complete_now>last_deep_complete)
                    deep_progress=true;
                const bool add_child_churn=
                    add_children_now>last_churn_add_children &&
                    recent_yield>=internal_add_child_yield_threshold;
                const bool queue_churn=!quiet_now && queue_was_quiet;
                queue_was_quiet=quiet_now;

                if(deep_progress) {
                    ++deep_progress_events;
                    last_deep_progress_expanded=expanded_now;
                    last_deep_progress_nodes=nodes_now;
                    last_deep_partial_parts=partial_now.parts;
                    last_deep_partial_hardness=partial_now.hardness_mm3;
                    last_deep_partial_top=partial_now.top_mm;
                    last_deep_complete=complete_now;
                    last_deep_progress_sec=elapsed_seconds();
                    record.direction_last_deep_progress_expanded=expanded_now;
                    record.direction_last_deep_progress_nodes=nodes_now;
                    record.direction_last_deep_progress_sec=last_deep_progress_sec;
                    record.direction_last_progress_expanded=expanded_now;
                    record.direction_last_progress_sec=last_deep_progress_sec;
                }
                if(add_child_churn || queue_churn) {
                    ++churn_progress_events;
                    last_churn_add_children=add_children_now;
                    record.direction_churn_progress_events=churn_progress_events;
                }
                record.direction_deep_progress_events=deep_progress_events;

                const double status_now_sec=elapsed_seconds();
                if(status_now_sec>=next_status_sec) {
                    const size_t queue_pending=frontier_pending_count();
                    const size_t queue_deferred=frontier_deferred_size();
                    const size_t queue_total=queue_pending+queue_deferred;
                    const size_t queue_active=frontier_active_count();
                    const size_t suspended_now=suspended_task_count();
                    const uint64_t dropped_now=frontier_dropped();
                    const double status_dt=max(1e-9,status_now_sec-last_status_sec);
                    const double expanded_per_sec=
                        static_cast<double>(expanded_now-last_status_expanded)/
                            status_dt;
                    const size_t rss_kb=process_resident_kb();

                    InternalStatusSample sample;
                    sample.sec=status_now_sec;
                    sample.episode_sec=episode_elapsed;
                    sample.epoch=record.epoch;
                    sample.direction=record.direction;
                    sample.resumed_from_suspension=record.resumed_from_suspension;
                    sample.expanded_total=expanded_now;
                    sample.expanded_direction=local_expanded;
                    sample.nodes_total=nodes_now;
                    sample.nodes_direction=nodes_now-record.nodes_before;
                    sample.queue_pending=queue_pending;
                    sample.queue_deferred=queue_deferred;
                    sample.queue_total=queue_total;
                    sample.queue_active=queue_active;
                    sample.suspended_tasks=suspended_now;
                    sample.suspended_frontiers=suspended_frontiers.size();
                    sample.best_lid_mm=best_now;
                    sample.best_partial_parts=partial_now.parts;
                    sample.best_partial_hardness_mm3=partial_now.hardness_mm3;
                    sample.best_partial_top_mm=partial_now.top_mm;
                    sample.since_progress_exp=expanded_now-last_deep_progress_expanded;
                    sample.since_progress_sec=
                        status_now_sec-last_deep_progress_sec;
                    sample.since_deep_progress_exp=
                        expanded_now-last_deep_progress_expanded;
                    sample.since_deep_progress_nodes=
                        nodes_now-last_deep_progress_nodes;
                    sample.deep_progress_events=deep_progress_events;
                    sample.churn_progress_events=churn_progress_events;
                    sample.recent_window_expanded=record.recent_window_expanded;
                    sample.recent_add_child_yield=record.recent_add_child_yield;
                    sample.recent_complete_candidates=
                        record.recent_window_complete_candidates;
                    sample.complete_candidates_direction=
                        complete_now-complete_candidates_before;
                    sample.complete_threshold_rejections_direction=
                        threshold_now-complete_threshold_before;
                    sample.node_budget_checkpoints=
                        record.node_budget_checkpoints;
                    sample.node_budget_extensions=
                        record.node_budget_extensions;
                    sample.next_node_budget=next_node_budget;
                    sample.expanded_per_sec=expanded_per_sec;
                    sample.queue_dropped_total=dropped_now;
                    sample.rss_kb=rss_kb;
                    status_history.push_back(sample);

                    ostringstream line;
                    line<<fixed<<setprecision(3)
                        <<"internal_lns_status t="<<status_now_sec
                        <<" epoch="<<record.epoch
                        <<" dir="<<record.direction
                        <<" resumed="<<(record.resumed_from_suspension?"yes":"no")
                        <<" episode_sec="<<episode_elapsed
                        <<" expanded_total="<<expanded_now
                        <<" expanded_dir="<<local_expanded
                        <<" expanded_per_sec="<<expanded_per_sec
                        <<" nodes_total="<<nodes_now
                        <<" nodes_dir="<<(nodes_now-record.nodes_before)
                        <<" queue_pending="<<queue_pending
                        <<" queue_deferred="<<queue_deferred
                        <<" queue_total="<<queue_total
                        <<" queue_active="<<queue_active
                        <<" suspended_tasks="<<suspended_now
                        <<" suspended_frontiers="<<suspended_frontiers.size()
                        <<" best_lid_mm="
                        <<(isfinite(best_now)?to_string(best_now):string("inf"))
                        <<" best_partial="<<partial_now.parts
                        <<" best_partial_hardness_mm3="
                        <<partial_now.hardness_mm3
                        <<" best_partial_top_mm="<<partial_now.top_mm
                        <<" since_deep_progress_exp="
                        <<(expanded_now-last_deep_progress_expanded)
                        <<" since_deep_progress_nodes="
                        <<(nodes_now-last_deep_progress_nodes)
                        <<" since_deep_progress_sec="
                        <<(status_now_sec-last_deep_progress_sec)
                        <<" deep_progress_events="<<deep_progress_events
                        <<" churn_progress_events="<<churn_progress_events
                        <<" recent_window_expanded="<<record.recent_window_expanded
                        <<" recent_add_yield="<<record.recent_add_child_yield
                        <<" recent_complete="
                        <<record.recent_window_complete_candidates
                        <<" complete_candidates_dir="
                        <<(complete_now-complete_candidates_before)
                        <<" threshold_rejects_dir="
                        <<(threshold_now-complete_threshold_before)
                        <<" checkpoints="<<record.node_budget_checkpoints
                        <<" extensions="<<record.node_budget_extensions
                        <<" next_node_budget="<<next_node_budget
                        <<" queue_dropped_total="<<dropped_now
                        <<" rss_mb="
                        <<(rss_kb>0?static_cast<double>(rss_kb)/1024.0:0.0);
                    cout<<line.str()<<endl;

                    if(event_log.enabled) {
                        ostringstream j;
                        j<<"{\"t\":"<<fixed<<setprecision(6)<<status_now_sec
                         <<",\"event\":\"internal_lns_status\""
                         <<",\"epoch\":"<<record.epoch
                         <<",\"direction\":\""<<graph_log_json_string(record.direction)<<"\""
                         <<",\"resumed\":"<<(record.resumed_from_suspension?"true":"false")
                         <<",\"episode_sec\":"<<episode_elapsed
                         <<",\"expanded_total\":"<<expanded_now
                         <<",\"expanded_dir\":"<<local_expanded
                         <<",\"expanded_per_sec\":"<<expanded_per_sec
                         <<",\"nodes_total\":"<<nodes_now
                         <<",\"queue_pending\":"<<queue_pending
                         <<",\"queue_deferred\":"<<queue_deferred
                         <<",\"queue_total\":"<<queue_total
                         <<",\"queue_active\":"<<queue_active
                         <<",\"suspended_tasks\":"<<suspended_now
                         <<",\"best_partial_parts\":"<<partial_now.parts
                         <<",\"since_deep_progress_exp\":"
                         <<(expanded_now-last_deep_progress_expanded)
                         <<",\"since_deep_progress_nodes\":"
                         <<(nodes_now-last_deep_progress_nodes)
                         <<",\"deep_progress_events\":"<<deep_progress_events
                         <<",\"recent_add_yield\":"<<record.recent_add_child_yield
                         <<",\"recent_complete\":"<<record.recent_window_complete_candidates
                         <<",\"rss_kb\":"<<rss_kb
                         <<"}";
                        event_log.log(j.str());
                    }

                    last_status_expanded=expanded_now;
                    last_status_sec=status_now_sec;
                    next_status_sec=status_now_sec+internal_status_every_sec;
                    if(memory_accounting_every_sec>0.0 &&
                       status_now_sec>=next_memory_accounting_sec) {
                        Json account=collect_memory_accounting();
                        account["event"]="memory_accounting";
                        account["sec"]=status_now_sec;
                        if(memory_accounting_log) {
                            memory_accounting_log<<json_dump(account,0)<<'\n';
                            memory_accounting_log.flush();
                        }
                        cout<<"memory_accounting "<<json_dump(account,0)<<endl;
                        next_memory_accounting_sec=
                            status_now_sec+memory_accounting_every_sec;
                    }
                }

                if(isfinite(best_now) &&
                   (!isfinite(record.best_lid_before) ||
                    best_now<record.best_lid_before-1e-6)) {
                    switch_reason="incumbent_improved";
                    break;
                }

                if(nodes_now>=next_node_budget) {
                    record.node_budget_hit=true;
                    ++record.node_budget_checkpoints;
                    internal_node_budget_hits.fetch_add(1,memory_order_relaxed);
                    // Resource checkpoint: stop taking new work, let active
                    // tasks finish, then decide extend-vs-rotate.  This is not
                    // a time window and must not park workers indefinitely.
                    internal_direction_paused.store(true,memory_order_relaxed);
                    frontier_notify_all();
                    const bool drained=frontier_wait_active_zero_until(deadline);
                    if(stop.load(memory_order_relaxed) ||
                       Clock::now()>=deadline) {
                        switch_reason="global_stop";
                        break;
                    }
                    if(!drained) {
                        switch_reason="global_deadline_waiting_for_active";
                        break;
                    }
                    const uint64_t drain_expanded=
                        expanded.load(memory_order_relaxed);
                    const uint64_t drain_nodes=
                        registered_nodes.load(memory_order_relaxed);
                    const uint64_t drain_add_children=
                        add_edges.load(memory_order_relaxed);
                    const uint64_t drain_complete=
                        complete_candidates_validated_count.load(memory_order_relaxed);
                    const double drain_best=best_lid_now();
                    const PartialSnapshot drain_partial=partial_snapshot();
                    const uint64_t checkpoint_expanded_delta=
                        drain_expanded-checkpoint_expanded;
                    const uint64_t checkpoint_add_delta=
                        drain_add_children-checkpoint_add_children;
                    const double checkpoint_yield=checkpoint_expanded_delta>0 ?
                        static_cast<double>(checkpoint_add_delta)/
                            static_cast<double>(checkpoint_expanded_delta) : 0.0;
                    bool checkpoint_deep_progress=false;
                    if(isfinite(drain_best) &&
                       (!isfinite(checkpoint_best_lid) ||
                        drain_best<checkpoint_best_lid-1e-6))
                        checkpoint_deep_progress=true;
                    if(snapshot_is_better(drain_partial, PartialSnapshot{
                            .has=checkpoint_partial_parts>0,
                            .parts=checkpoint_partial_parts,
                            .hardness_mm3=checkpoint_partial_hardness,
                            .top_mm=checkpoint_partial_top}))
                        checkpoint_deep_progress=true;
                    if(drain_complete>checkpoint_complete)
                        checkpoint_deep_progress=true;
                    const bool checkpoint_add_yield_progress=
                        internal_checkpoint_allow_add_yield_extension &&
                        checkpoint_add_delta>0 &&
                        checkpoint_yield>=
                            internal_checkpoint_add_yield_threshold;
                    const bool completion_mode=
                        !isfinite(record.best_lid_before);
                    const bool partial_add_yield_cap_reached=
                        completion_mode &&
                        record.node_budget_add_yield_extensions>=
                            internal_partial_add_yield_extension_limit;
                    const bool checkpoint_add_yield_allowed=
                        checkpoint_add_yield_progress &&
                        !partial_add_yield_cap_reached;
                    const bool checkpoint_progress=
                        checkpoint_deep_progress ||
                        checkpoint_add_yield_allowed;
                    const string checkpoint_progress_kind=
                        checkpoint_deep_progress &&
                            checkpoint_add_yield_allowed ? "deep+add_yield" :
                        checkpoint_deep_progress ? "deep" :
                        checkpoint_add_yield_allowed ? "add_yield" :
                        checkpoint_add_yield_progress ? "add_yield_capped" :
                        "none";
                    const bool extension_cap_reached=
                        record.node_budget_extensions>=
                            episode_max_node_budget_extensions;
                    const bool will_extend=
                        checkpoint_progress && !extension_cap_reached;
                    const string checkpoint_action=will_extend ?
                        (checkpoint_deep_progress ?
                            string("extend") : string("extend_add_yield")) :
                        (checkpoint_progress ? string("rotate_extension_cap") :
                         checkpoint_add_yield_progress ?
                            string("rotate_add_yield_limit") :
                            string("rotate_no_deep_progress"));

                    const size_t checkpoint_queue_pending=
                        frontier_pending_count();
                    const size_t checkpoint_queue_active=
                        frontier_active_count();
                    const size_t checkpoint_suspended_tasks=
                        suspended_task_count();
                    const uint64_t checkpoint_nodes_delta=
                        drain_nodes-checkpoint_nodes;
                    const size_t checkpoint_rss_kb=process_resident_kb();
                    cout<<"internal_lns_checkpoint t="<<fixed<<setprecision(3)
                        <<elapsed_seconds()
                        <<" epoch="<<record.epoch
                        <<" dir="<<record.direction
                        <<" checkpoint="<<record.node_budget_checkpoints
                        <<" nodes_total="<<drain_nodes
                        <<" nodes_dir="<<(drain_nodes-record.nodes_before)
                        <<" nodes_since_checkpoint="<<checkpoint_nodes_delta
                        <<" next_node_budget="<<next_node_budget
                        <<" expanded_delta="<<checkpoint_expanded_delta
                        <<" add_children_delta="<<checkpoint_add_delta
                        <<" add_yield="<<checkpoint_yield
                        <<" complete_candidates_delta="
                        <<(drain_complete-checkpoint_complete)
                        <<" deep_progress="
                        <<(checkpoint_deep_progress?"yes":"no")
                        <<" add_yield_progress="
                        <<(checkpoint_add_yield_progress?"yes":"no")
                        <<" checkpoint_progress="<<checkpoint_progress_kind
                        <<" extensions_used="<<record.node_budget_extensions
                        <<" extensions_max="<<episode_max_node_budget_extensions
                        <<" bootstrap="<<(bootstrap_episode?"yes":"no")
                        <<" best_partial="<<drain_partial.parts
                        <<" best_partial_hardness_mm3="
                        <<drain_partial.hardness_mm3
                        <<" since_deep_progress_exp="
                        <<(drain_expanded-last_deep_progress_expanded)
                        <<" since_deep_progress_nodes="
                        <<(drain_nodes-last_deep_progress_nodes)
                        <<" queue_pending="<<checkpoint_queue_pending
                        <<" queue_active="<<checkpoint_queue_active
                        <<" suspended_tasks="<<checkpoint_suspended_tasks
                        <<" queue_dropped_total="<<frontier_dropped()
                        <<" rss_mb="
                        <<(checkpoint_rss_kb>0 ?
                            static_cast<double>(checkpoint_rss_kb)/1024.0:0.0)
                        <<" action="<<checkpoint_action
                        <<endl;
                    if(event_log.enabled) {
                        ostringstream j;
                        j<<"{\"t\":"<<fixed<<setprecision(6)<<elapsed_seconds()
                         <<",\"event\":\"internal_lns_checkpoint\""
                         <<",\"epoch\":"<<record.epoch
                         <<",\"direction\":\""<<graph_log_json_string(record.direction)<<"\""
                         <<",\"checkpoint\":"<<record.node_budget_checkpoints
                         <<",\"nodes_total\":"<<drain_nodes
                         <<",\"nodes_since_checkpoint\":"<<checkpoint_nodes_delta
                         <<",\"expanded_delta\":"<<checkpoint_expanded_delta
                         <<",\"add_children_delta\":"<<checkpoint_add_delta
                         <<",\"add_yield\":"<<checkpoint_yield
                         <<",\"complete_candidates_delta\":"
                         <<(drain_complete-checkpoint_complete)
                         <<",\"best_partial_parts\":"<<drain_partial.parts
                         <<",\"deep_progress\":"
                         <<(checkpoint_deep_progress?"true":"false")
                         <<",\"add_yield_progress\":"
                         <<(checkpoint_add_yield_progress?"true":"false")
                         <<",\"checkpoint_progress\":\""
                         <<checkpoint_progress_kind<<"\""
                         <<",\"extensions_used\":"<<record.node_budget_extensions
                         <<",\"queue_pending\":"<<checkpoint_queue_pending
                         <<",\"suspended_tasks\":"<<checkpoint_suspended_tasks
                         <<",\"rss_kb\":"<<checkpoint_rss_kb
                         <<",\"action\":\""<<checkpoint_action<<"\""
                         <<"}";
                        event_log.log(j.str(),true);
                    }

                    if(will_extend) {
                        ++record.node_budget_extensions;
                        internal_node_budget_extensions.fetch_add(
                            1,memory_order_relaxed);
                        if(checkpoint_add_yield_allowed &&
                           !checkpoint_deep_progress) {
                            ++record.node_budget_add_yield_extensions;
                            internal_node_budget_add_yield_extensions.fetch_add(
                                1,memory_order_relaxed);
                        }
                        next_node_budget=drain_nodes+
                            episode_node_budget_extension;
                        checkpoint_expanded=drain_expanded;
                        checkpoint_add_children=drain_add_children;
                        checkpoint_complete=drain_complete;
                        checkpoint_partial_parts=drain_partial.parts;
                        checkpoint_partial_hardness=drain_partial.hardness_mm3;
                        checkpoint_partial_top=drain_partial.top_mm;
                        checkpoint_best_lid=drain_best;
                        checkpoint_nodes=drain_nodes;
                        if(checkpoint_deep_progress) {
                            ++deep_progress_events;
                            last_deep_progress_expanded=drain_expanded;
                            last_deep_progress_nodes=drain_nodes;
                            last_deep_partial_parts=drain_partial.parts;
                            last_deep_partial_hardness=drain_partial.hardness_mm3;
                            last_deep_partial_top=drain_partial.top_mm;
                            last_deep_complete=drain_complete;
                            last_deep_progress_sec=elapsed_seconds();
                            record.direction_deep_progress_events=
                                deep_progress_events;
                            record.direction_last_deep_progress_expanded=
                                drain_expanded;
                            record.direction_last_deep_progress_nodes=
                                drain_nodes;
                            record.direction_last_deep_progress_sec=
                                last_deep_progress_sec;
                            record.direction_last_progress_expanded=
                                drain_expanded;
                            record.direction_last_progress_sec=
                                last_deep_progress_sec;
                        }
                        internal_direction_paused.store(false,memory_order_relaxed);
                        frontier_notify_all();
                        continue;
                    }
                    switch_reason=checkpoint_progress ?
                        "node_budget_extension_cap" :
                        checkpoint_add_yield_progress ?
                            "add_yield_extension_limit" :
                            "node_budget_checkpoint_no_deep_progress";
                    break;
                }

                if(episode_elapsed>=0.25 && quiet_now) {
                    switch_reason="frontier_quiet";
                    break;
                }
                if(internal_direction_absolute_cap_sec>0.0 &&
                   episode_elapsed>=internal_direction_absolute_cap_sec) {
                    switch_reason="absolute_cap";
                    break;
                }
                if(episode_elapsed<internal_direction_min_sec) continue;

                const uint64_t since_deep_progress_exp=
                    expanded_now-last_deep_progress_expanded;
                const uint64_t since_deep_progress_nodes=
                    nodes_now-last_deep_progress_nodes;
                const bool local_ready=
                    local_expanded>=internal_min_direction_expansions;
                const bool partial_seeded_no_deep=
                    seeded_nonempty && !isfinite(record.best_lid_before) &&
                    since_deep_progress_exp>=
                        internal_partial_no_deep_progress_expansions;
                if(local_ready && partial_seeded_no_deep) {
                    switch_reason="partial_seeded_no_deep_progress";
                    break;
                }
                const bool hard_no_deep_progress=
                    since_deep_progress_exp>=
                        episode_no_deep_progress_expansions ||
                    since_deep_progress_nodes>=
                        episode_no_deep_progress_nodes;
                const bool stagnation_done=
                    since_deep_progress_exp>=episode_stagnation_expansions &&
                    since_deep_progress_exp>=
                        internal_progress_grace_expansions;
                const bool window_ready=
                    record.recent_window_expanded>=
                        internal_progress_window_expansions;
                const bool low_yield=window_ready &&
                    record.recent_add_child_yield<
                        internal_add_child_yield_threshold;
                const bool no_recent_complete=window_ready &&
                    record.recent_window_complete_candidates==0;
                if(local_ready && hard_no_deep_progress) {
                    switch_reason=since_deep_progress_exp>=
                            episode_no_deep_progress_expansions ?
                        "no_deep_progress_expansions" :
                        "no_deep_progress_nodes";
                    break;
                }
                if(local_ready && stagnation_done && low_yield &&
                   no_recent_complete) {
                    bool promising_pending=false;
                    if(!quiet_now) {
                        const size_t seed_parts=record.seed_parts;
                        if(use_node_frontier) {
                            promising_pending=node_frontier->any_node_deeper_than(
                                seed_parts);
                        } else {
                            promising_pending=queue->any_if([&](const V2Task& task) {
                                if(task_is_obsolete(task)) return false;
                                return task.node &&
                                    task.node->part_count()>seed_parts;
                            });
                        }
                    }
                    if(quiet_now || !promising_pending) {
                        switch_reason="local_stagnation";
                        break;
                    }
                }
            }

            // Quiesce once more so the recorded end state and the suspended
            // frontier are stable.  Active tasks may still enqueue until they
            // finish, so suspension happens only after active() reaches zero.
            internal_direction_paused.store(true,memory_order_relaxed);
            frontier_notify_all();
            const bool drained=frontier_wait_active_zero_until(deadline);
            if(!drained && Clock::now()<deadline && !stop.load(memory_order_relaxed))
                switch_reason="active_drain_timeout";
            if(switch_reason.empty()) {
                if(stop.load(memory_order_relaxed)) switch_reason="global_stop";
                else if(Clock::now()>=deadline) switch_reason="global_deadline";
                else switch_reason="scheduler_loop_exit";
            }

            record.end_sec=elapsed_seconds();
            record.expanded_end=expanded.load(memory_order_relaxed);
            record.nodes_after=registered_nodes.load(memory_order_relaxed);
            record.queue_dropped_after=frontier_dropped();
            record.best_lid_after=best_lid_now();
            record.improved=isfinite(record.best_lid_after) &&
                (!isfinite(record.best_lid_before) ||
                 record.best_lid_after<record.best_lid_before-1e-6);
            record.quiet_exit=switch_reason=="frontier_quiet";
            record.direction_switch_reason=switch_reason;
            record.direction_added_nodes=
                record.nodes_after-record.nodes_before;
            const PartialSnapshot end_partial=partial_snapshot();
            record.direction_best_partial_parts=end_partial.parts;
            record.direction_best_partial_hardness_mm3=
                end_partial.hardness_mm3;
            record.direction_best_partial_top_mm=end_partial.top_mm;

            vector<V2Task> live_pending;
            vector<shared_ptr<V2Node>> live_nodes;
            size_t purged_pending=0;
            if(use_node_frontier) {
                vector<shared_ptr<V2Node>> pending_nodes;
                node_frontier->extract_all(pending_nodes);
                for(auto& node : pending_nodes) {
                    if(node_is_obsolete(node)) {
                        lock_guard lock(node->mu);
                        node->retry_ops.clear();
                        ++purged_pending;
                    } else {
                        live_nodes.push_back(move(node));
                    }
                }
            } else {
                vector<V2Task> pending;
                queue->extract_if([](const V2Task&) { return true; },pending);
                for(auto& task : pending) {
                    if(task_is_obsolete(task)) {
                        queue->discard_task(task,"direction_switch_obsolete");
                        ++purged_pending;
                    } else {
                        live_pending.push_back(move(task));
                    }
                }
            }
            record.queue_purged+=purged_pending;
            direction_purged_total+=purged_pending;
            internal_direction_purged_tasks.fetch_add(
                purged_pending,memory_order_relaxed);
            const bool wall_dead_direction=
                switch_reason=="wall_detected_add_dead_end";
            if(wall_dead_direction) {
                // The whole direction was classified as an add-dead-end.  Do
                // not suspend its remaining frontier and replay the same work
                // after a later rotate.  Leave each operation reschedulable
                // (state=3) but discard the queued task objects.
                if(use_node_frontier) {
                    for(auto& node : live_nodes) {
                        if(!node) continue;
                        lock_guard lock(node->mu);
                        node->retry_ops.clear();
                    }
                } else {
                    for(auto& pending_task : live_pending) {
                        if(!pending_task.node) continue;
                        lock_guard lock(pending_task.node->mu);
                        if(pending_task.kind==V2TaskKind::AddNext) {
                            auto found=pending_task.node->add_state.find(
                                pending_task.target_type);
                            if(found!=pending_task.node->add_state.end() &&
                               found->second==1)
                                found->second=3;
                            pending_task.node->producers.erase(
                                ProducerKey{V2TaskKind::AddNext,
                                    static_cast<uint64_t>(
                                        pending_task.target_type),0,0});
                        } else if(pending_task.kind==
                                  V2TaskKind::BlockerScan) {
                            pending_task.node->blocker_queued_by_type.erase(
                                pending_task.target_type);
                            pending_task.node->blocker_unfinished_by_type.insert(
                                pending_task.target_type);
                            pending_task.node->producers.erase(
                                ProducerKey{V2TaskKind::BlockerScan,
                                    static_cast<uint64_t>(
                                        pending_task.target_type),0,0});
                        } else if(pending_task.kind==
                                  V2TaskKind::MoveOne) {
                            uint64_t key=1469598103934665603ULL;
                            auto mix=[&](uint64_t value){
                                key=(key^value)*1099511628211ULL;
                                key^=key>>29;};
                            mix(static_cast<uint64_t>(
                                pending_task.move_index));
                            mix(static_cast<uint64_t>(
                                pending_task.target_type));
                            mix(pending_task.continuation_target==
                                    numeric_limits<size_t>::max()?0:
                                    pending_task.continuation_target+1);
                            pending_task.node->move_state[key]=3;
                            pending_task.node->producers.erase(
                                ProducerKey{V2TaskKind::MoveOne,key,0,0});
                        } else if(pending_task.kind==
                                  V2TaskKind::NeighborScan &&
                                  pending_task.producer) {
                            uint64_t key=
                                pending_task.producer->neighbor_remaining.hash;
                            auto mix=[&](uint64_t value){
                                key=(key^value)*1099511628211ULL;
                                key^=key>>29;};
                            mix(static_cast<uint64_t>(
                                pending_task.producer->
                                    neighbor_part_type));
                            mix(static_cast<uint64_t>(
                                pending_task.target_type));
                            pending_task.node->neighbor_state[key]=3;
                            pending_task.node->producers.erase(
                                ProducerKey{V2TaskKind::NeighborScan,
                                    key,0,0});
                        }
                    }
                }
                const size_t wall_purged=use_node_frontier?
                    live_nodes.size():live_pending.size();
                record.queue_purged+=wall_purged;
                direction_purged_total+=wall_purged;
                internal_direction_purged_tasks.fetch_add(
                    wall_purged,memory_order_relaxed);
                live_nodes.clear();
                live_pending.clear();
            }
            const size_t live_suspended_count=use_node_frontier ?
                live_nodes.size() : live_pending.size();
            record.queue_suspended=live_suspended_count;
            record.queue_dropped_after=frontier_dropped();
            internal_direction_suspended_tasks.fetch_add(
                live_suspended_count,memory_order_relaxed);

            direction_history.push_back(record);
            internal_direction_episodes.fetch_add(1,memory_order_relaxed);
            internal_direction_switches.fetch_add(1,memory_order_relaxed);
            most_recent_epoch=record.epoch;

            if(record.improved) failure_streak=0;

            if(record.resumed_from_suspension) {
                allow_resume_next=false;
            } else if(record.improved) {
                // Keep the same direction index for a fresh exploitation
                // episode from the improved incumbent.
                allow_resume_next=false;
            } else if(switch_reason=="wall_detected_add_dead_end") {
                allow_resume_next=false;
            } else {
                if(record.direction=="empty") {
                    failure_streak=0;
                    direction_index=0;
                } else {
                    ++failure_streak;
                    ++direction_index;
                }
                allow_resume_next=true;
            }

            if(!live_pending.empty() || !live_nodes.empty()) {
                SuspendedFrontier frontier;
                frontier.record=record;
                frontier.tasks=move(live_pending);
                frontier.nodes=move(live_nodes);
                frontier.suspended_sec=elapsed_seconds();
                frontier.resume_attempts=record.resume_attempts;
                suspended_frontiers.push_back(move(frontier));
            }

            const size_t direction_end_rss_kb=process_resident_kb();
            const size_t suspended_after_direction=suspended_task_count();
            const uint64_t direction_dropped_delta=
                record.queue_dropped_after-record.queue_dropped_before;
            const uint64_t direction_since_deep_progress_exp=
                record.expanded_end>record.direction_last_deep_progress_expanded ?
                    record.expanded_end-record.direction_last_deep_progress_expanded : 0;
            const uint64_t direction_since_deep_progress_nodes=
                record.nodes_after>record.direction_last_deep_progress_nodes ?
                    record.nodes_after-record.direction_last_deep_progress_nodes : 0;
            cout<<"internal_lns_direction_end"
                <<" t="<<fixed<<setprecision(3)<<record.end_sec
                <<" epoch="<<record.epoch
                <<" direction="<<record.direction
                <<" trigger="<<record.trigger
                <<" bootstrap="<<(record.bootstrap_mode?"yes":"no")
                <<" reason="<<record.direction_switch_reason
                <<" resumed="<<(record.resumed_from_suspension?"yes":"no")
                <<" improved="<<(record.improved?"yes":"no")
                <<" best_lid_before="<<fixed<<setprecision(3)
                <<(isfinite(record.best_lid_before)?record.best_lid_before:-1.0)
                <<" best_lid_after="<<fixed<<setprecision(3)
                <<(isfinite(record.best_lid_after)?record.best_lid_after:-1.0)
                <<" seconds="<<fixed<<setprecision(3)
                <<(record.end_sec-record.start_sec)
                <<" expanded_delta="<<(record.expanded_end-record.expanded_start)
                <<" nodes_added="<<record.direction_added_nodes
                <<" add_children="<<record.direction_add_children
                <<" complete_candidates="<<record.direction_complete_candidates
                <<" threshold_rejects="
                <<record.direction_complete_threshold_rejections
                <<" best_partial_parts="<<record.direction_best_partial_parts
                <<" best_partial_hardness_mm3="
                <<record.direction_best_partial_hardness_mm3
                <<" deep_progress_events="
                <<record.direction_deep_progress_events
                <<" churn_progress_events="
                <<record.direction_churn_progress_events
                <<" last_deep_progress_expanded="
                <<record.direction_last_deep_progress_expanded
                <<" since_deep_progress_exp="
                <<direction_since_deep_progress_exp
                <<" since_deep_progress_nodes="
                <<direction_since_deep_progress_nodes
                <<" last_deep_progress_sec="
                <<record.direction_last_deep_progress_sec
                <<" recent_window_expanded="<<record.recent_window_expanded
                <<" recent_add_yield="<<record.recent_add_child_yield
                <<" recent_complete="
                <<record.recent_window_complete_candidates
                <<" checkpoints="<<record.node_budget_checkpoints
                <<" extensions="<<record.node_budget_extensions
                <<" suspended="<<record.queue_suspended
                <<" resumed_tasks="<<record.queue_resumed
                <<" purged="<<record.queue_purged
                <<" dropped="<<direction_dropped_delta
                <<" suspended_after_direction="<<suspended_after_direction
                <<" queue_dropped_total="<<record.queue_dropped_after
                <<" rss_mb="
                <<(direction_end_rss_kb>0 ?
                    static_cast<double>(direction_end_rss_kb)/1024.0:0.0)
                <<endl;
            if(event_log.enabled) {
                ostringstream j;
                j<<"{\"t\":"<<fixed<<setprecision(6)<<record.end_sec
                 <<",\"event\":\"internal_lns_direction_end\""
                 <<",\"epoch\":"<<record.epoch
                 <<",\"direction\":\""<<graph_log_json_string(record.direction)<<"\""
                 <<",\"trigger\":\""<<graph_log_json_string(record.trigger)<<"\""
                 <<",\"reason\":\""<<graph_log_json_string(record.direction_switch_reason)<<"\""
                 <<",\"resumed\":"<<(record.resumed_from_suspension?"true":"false")
                 <<",\"improved\":"<<(record.improved?"true":"false")
                 <<",\"expanded_delta\":"
                 <<(record.expanded_end-record.expanded_start)
                 <<",\"nodes_added\":"<<record.direction_added_nodes
                 <<",\"add_children\":"<<record.direction_add_children
                 <<",\"complete_candidates\":"
                 <<record.direction_complete_candidates
                 <<",\"threshold_rejects\":"
                 <<record.direction_complete_threshold_rejections
                 <<",\"best_partial_parts\":"
                 <<record.direction_best_partial_parts
                 <<",\"deep_progress_events\":"
                 <<record.direction_deep_progress_events
                 <<",\"churn_progress_events\":"
                 <<record.direction_churn_progress_events
                 <<",\"since_deep_progress_exp\":"
                 <<direction_since_deep_progress_exp
                 <<",\"since_deep_progress_nodes\":"
                 <<direction_since_deep_progress_nodes
                 <<",\"recent_add_yield\":"
                 <<record.recent_add_child_yield
                 <<",\"checkpoints\":"<<record.node_budget_checkpoints
                 <<",\"extensions\":"<<record.node_budget_extensions
                 <<",\"suspended\":"<<record.queue_suspended
                 <<",\"resumed_tasks\":"<<record.queue_resumed
                 <<",\"purged\":"<<record.queue_purged
                 <<",\"dropped\":"<<direction_dropped_delta
                 <<",\"queue_dropped_total\":"<<record.queue_dropped_after
                 <<",\"rss_kb\":"<<direction_end_rss_kb
                 <<"}";
                event_log.log(j.str(),true);
            }
        }

        stop.store(true,memory_order_relaxed);
        frontier_notify_all();
        for(auto& thread : persistent_workers) thread.join();
        if(worker_error) rethrow_exception(worker_error);
        for(const auto& frontier : suspended_frontiers)
            suspended_tasks_at_exit+=frontier_size(frontier);
        const size_t end_rss_kb=process_resident_kb();
        cout<<"internal_lns_end"
            <<" elapsed_sec="<<fixed<<setprecision(3)<<elapsed_seconds()
            <<" expanded_total="<<expanded.load(memory_order_relaxed)
            <<" nodes_total="<<registered_nodes.load(memory_order_relaxed)
            <<" queue_peak="
            <<(use_node_frontier?node_frontier->peak():queue->peak())
            <<" queue_deferred_peak="
            <<(use_node_frontier?0:queue->deferred_peak())
            <<" queue_deferred_at_exit="
            <<(use_node_frontier?0:queue->deferred_size())
            <<" queue_promoted_deferred="
            <<(use_node_frontier?0:queue->promoted_deferred())
            <<" queue_deferred_dropped="
            <<(use_node_frontier?0:queue->deferred_dropped())
            <<" node_frontier_pending_at_exit="
            <<(use_node_frontier?node_frontier->size():0)
            <<" node_frontier_deferred_at_exit="
            <<(use_node_frontier?node_frontier->deferred_size():0)
            <<" node_frontier_deferred_peak="
            <<(use_node_frontier?node_frontier->deferred_peak():0)
            <<" node_frontier_width="<<internal_node_frontier_width
            <<" node_frontier_claims="
            <<node_frontier_claims.load(memory_order_relaxed)
            <<" node_frontier_ops_processed="
            <<node_frontier_ops_processed.load(memory_order_relaxed)
            <<" node_frontier_requeues="
            <<node_frontier_requeues.load(memory_order_relaxed)
            <<" queue_retry_nodes_peak="<<queue->retry_node_peak()
            <<" queue_retry_nodes_at_exit="<<queue->retry_node_size()
            <<" queue_retry_nodes_enqueued="<<queue->retry_node_enqueued()
            <<" retry_node_batches="
            <<retry_node_batches.load(memory_order_relaxed)
            <<" retry_node_ops_rescheduled="
            <<retry_node_ops_rescheduled.load(memory_order_relaxed)
            <<" drop_callback_calls="
            <<drop_callback_calls.load(memory_order_relaxed)
            <<" drop_retry_skipped_obsolete="
            <<drop_retry_skipped_obsolete.load(memory_order_relaxed)
            <<" retry_node_enqueue_attempts="
            <<retry_node_enqueue_attempts.load(memory_order_relaxed)
            <<" queue_callback_attempts="<<queue->callback_attempts()
            <<" queue_has_drop_callback="
            <<(queue->has_drop_callback()?"yes":"no")
            <<" queue_dropped_total="<<frontier_dropped()
            <<" suspended_tasks_at_exit="<<suspended_tasks_at_exit
            <<" suspended_frontiers_at_exit="<<suspended_frontiers.size()
            <<" status_samples="<<status_history.size()
            <<" complete_candidates_validated="
            <<complete_candidates_validated_count.load(memory_order_relaxed)
            <<" complete_rejected_at_threshold="
            <<complete_threshold_rejection_count.load(memory_order_relaxed)
            <<" incumbent_rediscoveries="
            <<incumbent_rediscovery_count.load(memory_order_relaxed)
            <<" worker_local_batches="
            <<worker_local_batches.load(memory_order_relaxed)
            <<" worker_local_tasks_processed="
            <<worker_local_tasks_processed.load(memory_order_relaxed)
            <<" worker_local_tasks_flushed="
            <<worker_local_tasks_flushed.load(memory_order_relaxed)
            <<" worker_local_tasks_flush_failed="
            <<worker_local_tasks_flush_failed.load(memory_order_relaxed)
            <<" worker_local_budget_exhausted="
            <<worker_local_budget_exhausted.load(memory_order_relaxed)
            <<" addnext_executed="
            <<addnext_task_executions.load(memory_order_relaxed)
            <<" blocker_executed="
            <<blocker_task_executions.load(memory_order_relaxed)
            <<" move_executed="
            <<move_task_executions.load(memory_order_relaxed)
            <<" neighbor_executed="
            <<neighbor_task_executions.load(memory_order_relaxed)
            <<" rss_mb="
            <<(end_rss_kb>0?static_cast<double>(end_rss_kb)/1024.0:0.0)
            <<endl;

        // Attach direction history and bounded periodic telemetry to the
        // diagnostics JSON.
        Json history_json(Json::Array{});
        for(const auto& row : direction_history) {
            Json removed(Json::Array{});
            for(const auto& id : row.removed_type_ids) removed.push_back(id);
            history_json.push_back(Json::Object{
                {"epoch",static_cast<int64_t>(row.epoch)},
                {"direction",row.direction},
                {"trigger",row.trigger},
                {"bootstrap_mode",row.bootstrap_mode},
                {"source_parts",static_cast<int64_t>(row.source_parts)},
                {"requested_remove",static_cast<int64_t>(row.requested_remove)},
                {"removed_parts",static_cast<int64_t>(row.removed_parts)},
                {"seed_parts",static_cast<int64_t>(row.seed_parts)},
                {"removed_type_ids",move(removed)},
                {"focused_types",static_cast<int64_t>(row.focused_types)},
                {"nodes_before",static_cast<int64_t>(row.nodes_before)},
                {"nodes_after",static_cast<int64_t>(row.nodes_after)},
                {"nodes_added",static_cast<int64_t>(row.direction_added_nodes)},
                {"expanded_delta",static_cast<int64_t>(
                    row.expanded_end-row.expanded_start)},
                {"add_children",static_cast<int64_t>(row.direction_add_children)},
                {"complete_candidates",static_cast<int64_t>(
                    row.direction_complete_candidates)},
                {"complete_candidates_rejected_at_threshold",static_cast<int64_t>(
                    row.direction_complete_threshold_rejections)},
                {"best_partial_parts",static_cast<int64_t>(
                    row.direction_best_partial_parts)},
                {"best_partial_hardness_mm3",row.direction_best_partial_hardness_mm3},
                {"last_progress_expanded",static_cast<int64_t>(
                    row.direction_last_progress_expanded)},
                {"last_progress_sec",row.direction_last_progress_sec},
                {"last_deep_progress_expanded",static_cast<int64_t>(
                    row.direction_last_deep_progress_expanded)},
                {"last_deep_progress_nodes",static_cast<int64_t>(
                    row.direction_last_deep_progress_nodes)},
                {"last_deep_progress_sec",row.direction_last_deep_progress_sec},
                {"since_deep_progress_exp",static_cast<int64_t>(
                    row.expanded_end>row.direction_last_deep_progress_expanded ?
                        row.expanded_end-row.direction_last_deep_progress_expanded : 0)},
                {"since_deep_progress_nodes",static_cast<int64_t>(
                    row.nodes_after>row.direction_last_deep_progress_nodes ?
                        row.nodes_after-row.direction_last_deep_progress_nodes : 0)},
                {"deep_progress_events",static_cast<int64_t>(
                    row.direction_deep_progress_events)},
                {"churn_progress_events",static_cast<int64_t>(
                    row.direction_churn_progress_events)},
                {"recent_window_expanded",static_cast<int64_t>(
                    row.recent_window_expanded)},
                {"recent_window_complete_candidates",static_cast<int64_t>(
                    row.recent_window_complete_candidates)},
                {"recent_add_child_yield",row.recent_add_child_yield},
                {"switch_reason",row.direction_switch_reason},
                {"queue_purged",static_cast<int64_t>(row.queue_purged)},
                {"queue_suspended",static_cast<int64_t>(row.queue_suspended)},
                {"queue_resumed",static_cast<int64_t>(row.queue_resumed)},
                {"queue_dropped_delta",static_cast<int64_t>(
                    row.queue_dropped_after-row.queue_dropped_before)},
                {"node_budget_hit",row.node_budget_hit},
                {"node_budget_checkpoints",static_cast<int64_t>(
                    row.node_budget_checkpoints)},
                {"node_budget_extensions",static_cast<int64_t>(
                    row.node_budget_extensions)},
                {"node_budget_add_yield_extensions",static_cast<int64_t>(
                    row.node_budget_add_yield_extensions)},
                {"resume_attempts",static_cast<int64_t>(row.resume_attempts)},
                {"resumed_from_suspension",row.resumed_from_suspension},
                {"start_sec",row.start_sec},
                {"end_sec",row.end_sec},
                {"best_lid_before_mm",isfinite(row.best_lid_before)?
                    Json(row.best_lid_before):Json(nullptr)},
                {"best_lid_after_mm",isfinite(row.best_lid_after)?
                    Json(row.best_lid_after):Json(nullptr)},
                {"inserted",row.inserted},
                {"improved",row.improved},
                {"quiet_exit",row.quiet_exit}});
        }
        Json status_json(Json::Array{});
        for(const auto& sample : status_history) {
            status_json.push_back(Json::Object{
                {"sec",sample.sec},
                {"episode_sec",sample.episode_sec},
                {"epoch",static_cast<int64_t>(sample.epoch)},
                {"direction",sample.direction},
                {"resumed_from_suspension",sample.resumed_from_suspension},
                {"expanded_total",static_cast<int64_t>(sample.expanded_total)},
                {"expanded_direction",static_cast<int64_t>(
                    sample.expanded_direction)},
                {"nodes_total",static_cast<int64_t>(sample.nodes_total)},
                {"nodes_direction",static_cast<int64_t>(
                    sample.nodes_direction)},
                {"queue_pending",static_cast<int64_t>(sample.queue_pending)},
                {"queue_deferred",static_cast<int64_t>(sample.queue_deferred)},
                {"queue_total",static_cast<int64_t>(sample.queue_total)},
                {"queue_active",static_cast<int64_t>(sample.queue_active)},
                {"suspended_tasks",static_cast<int64_t>(
                    sample.suspended_tasks)},
                {"suspended_frontiers",static_cast<int64_t>(
                    sample.suspended_frontiers)},
                {"best_lid_mm",isfinite(sample.best_lid_mm)?
                    Json(sample.best_lid_mm):Json(nullptr)},
                {"best_partial_parts",static_cast<int64_t>(
                    sample.best_partial_parts)},
                {"best_partial_hardness_mm3",
                    sample.best_partial_hardness_mm3},
                {"best_partial_top_mm",isfinite(sample.best_partial_top_mm)?
                    Json(sample.best_partial_top_mm):Json(nullptr)},
                {"since_progress_exp",static_cast<int64_t>(
                    sample.since_progress_exp)},
                {"since_progress_sec",sample.since_progress_sec},
                {"since_deep_progress_exp",static_cast<int64_t>(
                    sample.since_deep_progress_exp)},
                {"since_deep_progress_nodes",static_cast<int64_t>(
                    sample.since_deep_progress_nodes)},
                {"deep_progress_events",static_cast<int64_t>(
                    sample.deep_progress_events)},
                {"churn_progress_events",static_cast<int64_t>(
                    sample.churn_progress_events)},
                {"recent_window_expanded",static_cast<int64_t>(
                    sample.recent_window_expanded)},
                {"recent_add_child_yield",sample.recent_add_child_yield},
                {"recent_complete_candidates",static_cast<int64_t>(
                    sample.recent_complete_candidates)},
                {"complete_candidates_direction",static_cast<int64_t>(
                    sample.complete_candidates_direction)},
                {"complete_threshold_rejections_direction",static_cast<int64_t>(
                    sample.complete_threshold_rejections_direction)},
                {"node_budget_checkpoints",static_cast<int64_t>(
                    sample.node_budget_checkpoints)},
                {"node_budget_extensions",static_cast<int64_t>(
                    sample.node_budget_extensions)},
                {"next_node_budget",static_cast<int64_t>(
                    sample.next_node_budget)},
                {"expanded_per_sec",sample.expanded_per_sec},
                {"queue_dropped_total",static_cast<int64_t>(
                    sample.queue_dropped_total)},
                {"rss_kb",static_cast<int64_t>(sample.rss_kb)}});
        }
        result.internal_lns_diagnostics=Json(Json::Object{
            {"enabled",true},
            {"mode","persistent_single_graph_direction_scheduler"},
            {"scheduler_mode",internal_scheduler_mode},
            {"solver_quality",internal_solver_quality},
            {"scheduler_policy","local_progress_stagnation_not_fixed_window"},
            {"checkpoint_allow_add_yield_extension",
                internal_checkpoint_allow_add_yield_extension},
            {"checkpoint_add_yield_threshold",
                internal_checkpoint_add_yield_threshold},
            {"partial_add_yield_extension_limit",static_cast<int64_t>(
                internal_partial_add_yield_extension_limit)},
            {"worker_pool","single_persistent_pool"},
            {"visited_policy","shared_never_cleared_across_directions"},
            {"threshold_policy","incumbent_fixed_strict_monotone"},
            {"direction_window_sec",internal_legacy_direction_sec},
            {"absolute_cap_sec",internal_direction_absolute_cap_sec},
            {"min_direction_sec",internal_direction_min_sec},
            {"min_direction_expansions",static_cast<int64_t>(
                internal_min_direction_expansions)},
            {"stagnation_expansions",static_cast<int64_t>(
                internal_stagnation_expansions)},
            {"progress_grace_expansions",static_cast<int64_t>(
                internal_progress_grace_expansions)},
            {"progress_window_expansions",static_cast<int64_t>(
                internal_progress_window_expansions)},
            {"add_child_yield_threshold",internal_add_child_yield_threshold},
            {"elite_source_percent",static_cast<int64_t>(
                internal_elite_source_percent)},
            {"protected_priority_prefix",static_cast<int64_t>(
                internal_protected_priority_prefix)},
            {"destroy_base",static_cast<int64_t>(internal_destroy_base)},
            {"destroy_growth",internal_destroy_growth},
            {"destroy_max_parts",static_cast<int64_t>(
                internal_destroy_max_parts)},
            {"direction_max_nodes",static_cast<int64_t>(
                internal_direction_max_nodes)},
            {"node_budget_extension",static_cast<int64_t>(
                internal_node_budget_extension)},
            {"suspended_task_cap",static_cast<int64_t>(
                internal_suspended_task_cap)},
            {"max_resume_attempts",static_cast<int64_t>(
                internal_max_resume_attempts)},
            {"max_node_budget_extensions",static_cast<int64_t>(
                internal_max_node_budget_extensions)},
            {"no_deep_progress_expansions",static_cast<int64_t>(
                internal_no_deep_progress_expansions)},
            {"no_deep_progress_nodes",static_cast<int64_t>(
                internal_no_deep_progress_nodes)},
            {"wall_yield_window_expansions",static_cast<int64_t>(
                internal_wall_yield_window_expansions)},
            {"wall_min_direction_expansions",static_cast<int64_t>(
                internal_wall_min_direction_expansions)},
            {"wall_cooldown_sec",internal_wall_cooldown_sec},
            {"wall_detection_cooldown_blocks",static_cast<int64_t>(
                wall_detection_cooldown_blocks)},
            {"partial_no_deep_progress_expansions",static_cast<int64_t>(
                internal_partial_no_deep_progress_expansions)},
            {"wall_detections",static_cast<int64_t>(
                internal_wall_detections.load(memory_order_relaxed))},
            {"dead_add_no_candidates",static_cast<int64_t>(
                dead_add_no_candidates.load(memory_order_relaxed))},
            {"dead_add_height_blocked",static_cast<int64_t>(
                dead_add_height_blocked.load(memory_order_relaxed))},
            {"dead_add_fit_or_duplicate",static_cast<int64_t>(
                dead_add_fit_or_duplicate.load(memory_order_relaxed))},
            {"add_dead_next_target_schedules",static_cast<int64_t>(
                add_dead_next_target_schedules.load(memory_order_relaxed))},
            {"add_type_order_holds",static_cast<int64_t>(
                add_type_order_holds.load(memory_order_relaxed))},
            {"add_frontier_closed_nodes",static_cast<int64_t>(
                add_frontier_closed_nodes.load(memory_order_relaxed))},
            {"add_tasks_skipped_closed",static_cast<int64_t>(
                add_tasks_skipped_closed.load(memory_order_relaxed))},
            {"blocker_scan_schedules",static_cast<int64_t>(
                blocker_scan_schedules.load(memory_order_relaxed))},
            {"blocker_children_created",static_cast<int64_t>(
                blocker_children_created.load(memory_order_relaxed))},
            {"blocker_scans_no_children",static_cast<int64_t>(
                blocker_scans_no_children.load(memory_order_relaxed))},
            {"blocker_max_targets_per_node",static_cast<int64_t>(
                graph_blocker_max_targets_per_node)},
            {"bootstrap_enabled",internal_bootstrap_enabled},
            {"bootstrap_direction_max_nodes",static_cast<int64_t>(
                internal_bootstrap_direction_max_nodes)},
            {"bootstrap_node_budget_extension",static_cast<int64_t>(
                internal_bootstrap_node_budget_extension)},
            {"bootstrap_max_node_budget_extensions",static_cast<int64_t>(
                internal_bootstrap_max_node_budget_extensions)},
            {"bootstrap_stagnation_expansions",static_cast<int64_t>(
                internal_bootstrap_stagnation_expansions)},
            {"bootstrap_no_deep_progress_expansions",static_cast<int64_t>(
                internal_bootstrap_no_deep_progress_expansions)},
            {"bootstrap_no_deep_progress_nodes",static_cast<int64_t>(
                internal_bootstrap_no_deep_progress_nodes)},
            {"worker_local_task_budget",static_cast<int64_t>(
                graph_worker_local_task_budget)},
            {"worker_retry_node_task_budget",static_cast<int64_t>(
                graph_retry_node_task_budget)},
            {"queue_retry_nodes_enabled",graph_queue_retry_nodes_enabled},
            {"worker_local_batches",static_cast<int64_t>(
                worker_local_batches.load())},
            {"worker_local_tasks_processed",static_cast<int64_t>(
                worker_local_tasks_processed.load())},
            {"worker_local_tasks_flushed",static_cast<int64_t>(
                worker_local_tasks_flushed.load())},
            {"worker_local_tasks_flush_failed",static_cast<int64_t>(
                worker_local_tasks_flush_failed.load())},
            {"worker_local_budget_exhausted",static_cast<int64_t>(
                worker_local_budget_exhausted.load())},
            {"addnext_task_executions",static_cast<int64_t>(
                addnext_task_executions.load())},
            {"blocker_task_executions",static_cast<int64_t>(
                blocker_task_executions.load())},
            {"move_task_executions",static_cast<int64_t>(
                move_task_executions.load())},
            {"neighbor_task_executions",static_cast<int64_t>(
                neighbor_task_executions.load())},
            {"depth_priority_enabled",internal_depth_priority_enabled},
            {"depth_window",static_cast<int64_t>(internal_depth_window)},
            {"depth_pressure_high",static_cast<int64_t>(
                internal_depth_pressure_high)},
            {"depth_pressure_low",static_cast<int64_t>(
                internal_depth_pressure_low)},
            {"deferred_task_cap",static_cast<int64_t>(
                internal_deferred_task_cap)},
            {"queue_active_peak",static_cast<int64_t>(
                use_node_frontier?node_frontier->peak():queue->peak())},
            {"queue_deferred_peak",static_cast<int64_t>(
                use_node_frontier?0:queue->deferred_peak())},
            {"queue_deferred_at_exit",static_cast<int64_t>(
                use_node_frontier?0:queue->deferred_size())},
            {"queue_promoted_deferred",static_cast<int64_t>(
                use_node_frontier?0:queue->promoted_deferred())},
            {"queue_deferred_dropped",static_cast<int64_t>(
                use_node_frontier?0:queue->deferred_dropped())},
            {"node_frontier_enabled",use_node_frontier},
            {"node_frontier_claims",static_cast<int64_t>(
                node_frontier_claims.load())},
            {"node_frontier_ops_processed",static_cast<int64_t>(
                node_frontier_ops_processed.load())},
            {"node_frontier_requeues",static_cast<int64_t>(
                node_frontier_requeues.load())},
            {"node_frontier_pending_at_exit",static_cast<int64_t>(
                use_node_frontier?node_frontier->size():0)},
            {"node_frontier_deferred_at_exit",static_cast<int64_t>(
                use_node_frontier?node_frontier->deferred_size():0)},
            {"node_frontier_peak",static_cast<int64_t>(
                use_node_frontier?node_frontier->peak():0)},
            {"node_frontier_deferred_peak",static_cast<int64_t>(
                use_node_frontier?node_frontier->deferred_peak():0)},
            {"node_frontier_width",static_cast<int64_t>(
                internal_node_frontier_width)},
            {"queue_retry_nodes_peak",static_cast<int64_t>(
                queue->retry_node_peak())},
            {"queue_retry_nodes_at_exit",static_cast<int64_t>(
                queue->retry_node_size())},
            {"queue_retry_nodes_enqueued",static_cast<int64_t>(
                queue->retry_node_enqueued())},
            {"retry_node_batches",static_cast<int64_t>(
                retry_node_batches.load())},
            {"retry_node_ops_rescheduled",static_cast<int64_t>(
                retry_node_ops_rescheduled.load())},
            {"drop_callback_calls",static_cast<int64_t>(
                drop_callback_calls.load())},
            {"drop_retry_skipped_obsolete",static_cast<int64_t>(
                drop_retry_skipped_obsolete.load())},
            {"retry_node_enqueue_attempts",static_cast<int64_t>(
                retry_node_enqueue_attempts.load())},
            {"status_every_sec",internal_status_every_sec},
            {"status_sample_count",static_cast<int64_t>(
                status_history.size())},
            {"node_budget_hits",static_cast<int64_t>(
                internal_node_budget_hits.load())},
            {"node_budget_checkpoints",static_cast<int64_t>(
                internal_node_budget_hits.load())},
            {"node_budget_extensions",static_cast<int64_t>(
                internal_node_budget_extensions.load())},
            {"node_budget_add_yield_extensions",static_cast<int64_t>(
                internal_node_budget_add_yield_extensions.load())},
            {"episodes",static_cast<int64_t>(
                internal_direction_episodes.load())},
            {"switches",static_cast<int64_t>(
                internal_direction_switches.load())},
            {"perturbations",static_cast<int64_t>(
                internal_perturbation_count.load())},
            {"seed_nodes_registered",static_cast<int64_t>(
                internal_seed_nodes.load())},
            {"duplicate_seeds",static_cast<int64_t>(
                internal_duplicate_seeds.load())},
            {"suspended_tasks_total",static_cast<int64_t>(
                internal_direction_suspended_tasks.load())},
            {"resumed_tasks_total",static_cast<int64_t>(
                internal_direction_resumed_tasks.load())},
            {"purged_tasks_total",static_cast<int64_t>(
                internal_direction_purged_tasks.load())},
            {"purged_tasks_on_switch",static_cast<int64_t>(
                direction_purged_total)},
            {"suspended_tasks_at_exit",static_cast<int64_t>(
                suspended_tasks_at_exit)},
            {"suspended_frontiers_at_exit",static_cast<int64_t>(
                suspended_frontiers.size())},
            {"complete_candidates_validated",static_cast<int64_t>(
                complete_candidates_validated_count.load())},
            {"directions",move(history_json)},
            {"status_samples",move(status_json)}});
    } else if(strict_layer_barrier) {
        // Strict add-only layer barrier.  Each sweep starts at the root layer,
        // selects the top-K nodes at every depth, expands only selected nodes
        // that were not expanded before, and lets newly generated children stay
        // pending until their exact layer is processed.
        while(!stop.load(memory_order_relaxed) && Clock::now()<deadline) {
            const int64_t pass_start_limit_um=height_limit_um.load(memory_order_relaxed);
            bool pass_had_new_expansion=false;
            bool stopped_in_sweep=false;
            size_t first_depth=0;
            {
                lock_guard lock(beam_mu);
                if(!strict_known.empty()) first_depth=strict_known.begin()->first;
                else {
                    beam_frontier_exhausted.store(true,memory_order_relaxed);
                    break;
                }
            }
            for(size_t depth=first_depth;depth<=model.quantity;++depth) {
                if(stop.load(memory_order_relaxed) || Clock::now()>=deadline) {
                    stopped_in_sweep=true;
                    break;
                }
                vector<shared_ptr<V2Node>> candidates;
                {
                    lock_guard lock(beam_mu);
                    auto found=strict_known.find(depth);
                    if(found==strict_known.end() || found->second.empty()) break;
                    candidates=found->second;
                }
                stable_sort(candidates.begin(),candidates.end(),
                    [&](const shared_ptr<V2Node>& a,const shared_ptr<V2Node>& b) {
                        return beam_node_score(a)<beam_node_score(b);
                    });
                const size_t current_k=beam_k.load(memory_order_relaxed);
                if(candidates.size()>current_k) candidates.resize(current_k);
                {
                    lock_guard lock(beam_mu);
                    strict_active.clear();
                    for(const auto& node : candidates) strict_active.insert(node.get());
                }
                strict_layers_processed.fetch_add(1,memory_order_relaxed);
                size_t newly_expanded=0;
                for(auto& node : candidates) {
                    bool fresh=false;
                    {
                        lock_guard lock(beam_mu);
                        fresh=strict_expanded.insert(node.get()).second;
                    }
                    if(!fresh) continue;
                    ++newly_expanded;
                    pass_had_new_expansion=true;
                    strict_new_nodes_expanded.fetch_add(1,memory_order_relaxed);
                    vector<size_t> pending_targets;
                    {
                        lock_guard lock(node->mu);
                        pending_targets.assign(node->beam_pending_add_targets.begin(),
                                               node->beam_pending_add_targets.end());
                        node->beam_pending_add_targets.clear();
                    }
                    if(node_over_height_limit(node)) {
                        strict_height_pruned_nodes.fetch_add(1,memory_order_relaxed);
                        continue;
                    }
                    for(size_t target : pending_targets)
                        schedule_add_type(node,target,false);
                    schedule_add(node);
                }
                if(newly_expanded>0 || queue->size()>0 || queue->active()>0)
                    run_worker_wave();
                if(stop.load(memory_order_relaxed) || Clock::now()>=deadline) {
                    stopped_in_sweep=true;
                    break;
                }
            }
            if(stopped_in_sweep) break;

            bool has_unexpanded=false;
            {
                lock_guard lock(beam_mu);
                for(const auto& [depth,nodes] : strict_known) {
                    for(const auto& node : nodes) {
                        if(!strict_expanded.contains(node.get())) {
                            has_unexpanded=true;
                            break;
                        }
                    }
                    if(has_unexpanded) break;
                }
            }
            if(!has_unexpanded) {
                beam_frontier_exhausted.store(true,memory_order_relaxed);
                break;
            }

            beam_passes.fetch_add(1,memory_order_relaxed);
            const bool pass_improved=
                height_limit_um.load(memory_order_relaxed)<pass_start_limit_um;
            if(pass_improved && pass_had_new_expansion) {
                // A productive improving pass keeps the current K; the next
                // sweep may select additional nodes at the same width.
                continue;
            }
            const size_t current_k=beam_k.load(memory_order_relaxed);
            if(current_k>=beam_width_max) {
                beam_width_cap_hit.store(true,memory_order_relaxed);
                break;
            }
            const size_t next_k=min(beam_width_max,current_k*beam_growth_factor);
            if(next_k<=current_k) {
                beam_width_cap_hit.store(true,memory_order_relaxed);
                break;
            }
            beam_k.store(next_k,memory_order_relaxed);
        }
        strict_beam_add_phase.store(false,memory_order_relaxed);

        // Optional post-beam local repair.  The strict add-only sweep above is
        // exact for its restricted graph.  Once that frontier is exhausted (or
        // width-capped), seed local move/blocker recovery from the best partial
        // node and run the normal graph scheduler in the remaining wall time.
        if(post_beam_repair_enabled && !stop.load(memory_order_relaxed) &&
           Clock::now()<deadline) {
            shared_ptr<V2Node> seed;
            {
                lock_guard lock(state_mu);
                seed=best_node;
            }
            if(seed) {
                post_beam_repair_ran.store(true,memory_order_relaxed);
                size_t seeded=0;
                const auto remaining=v2_remaining_counts(model,seed->layout());
                for(size_t type=0;type<remaining.size();++type) {
                    if(remaining[type]>0) {
                        schedule_blocker_scan(seed,type);
                        ++seeded;
                    }
                }
                vector<size_t> move_order(seed->part_count());
                iota(move_order.begin(),move_order.end(),size_t{0});
                stable_sort(move_order.begin(),move_order.end(),
                    [&](size_t a,size_t b) {
                        const double ta=seed->layout()[a].top(),tb=seed->layout()[b].top();
                        if(abs(ta-tb)>graph_epsilon) return ta>tb;
                        return seed->layout()[a].type<seed->layout()[b].type;
                    });
                const size_t move_count=min(move_order.size(),height_repair_max_moves);
                for(size_t i=0;i<move_count;++i) {
                    if(schedule_move(seed,move_order[i],numeric_limits<size_t>::max(),true,false))
                        ++seeded;
                }
                post_beam_repair_seeded_tasks.fetch_add(seeded,memory_order_relaxed);
                const uint64_t before=expanded.load(memory_order_relaxed);
                run_worker_wave();
                const uint64_t after=expanded.load(memory_order_relaxed);
                post_beam_repair_expanded_tasks.fetch_add(after-before,memory_order_relaxed);
            }
        }
    } else {
        int64_t pass_start_height_limit_um=height_limit_um.load(memory_order_relaxed);
        while(!stop.load(memory_order_relaxed) && Clock::now()<deadline) {
            run_worker_wave();
            if(stop.load(memory_order_relaxed) || Clock::now()>=deadline) break;
            if(!beam_enabled) break;
            const bool pass_improved=
                height_limit_um.load(memory_order_relaxed)<pass_start_height_limit_um;
            if(!promote_next_beam_pass(pass_improved)) break;
            pass_start_height_limit_um=height_limit_um.load(memory_order_relaxed);
        }
    }

    size_t diag_nodes=0,diag_tiles=0,diag_emitted_poses=0;
    size_t diag_cold_state_nodes=0;
    size_t diag_add_state=0,diag_add_boost=0,diag_add_children=0;
    size_t diag_move_state=0,diag_neighbor_state=0,diag_neighbor_pending=0;
    size_t diag_blocker_sets=0,diag_readd_queue=0,diag_recovery_targets=0;
    size_t diag_producers=0,diag_pending_candidates=0;
    size_t diag_compact_pending_candidates=0,diag_analytic_origins=0;
    size_t diag_floating_height_cache=0;
    size_t diag_provenance_tiles=0,diag_contact_evidence=0;
    size_t diag_support_evidence=0,diag_zero_gap_interfaces=0;
    size_t diag_open_gap_interfaces=0;
    size_t diag_legacy_tile_edge_refs=0;
    size_t diag_contact_graph_exact_nodes=0,diag_contact_graph_fallback_nodes=0;
    map<string,size_t> diag_contact_graph_exact_by_operation;
    map<string,size_t> diag_contact_graph_fallback_by_operation;
    size_t diag_contact_graph_edge_refs=0,diag_contact_graph_added_refs=0;
    size_t diag_contact_graph_removed_refs=0;
    size_t diag_contact_graph_shared_refs=0;
    size_t diag_contact_graph_overlay_depth_max=0;
    size_t diag_contact_graph_bytes=0;
    size_t diag_contact_graph_invariant_checks=0;
    size_t diag_contact_graph_invariant_failures=0;
    unordered_set<uint32_t> diag_contact_edge_ids;
    unordered_set<const ContactGraphOverlay*> diag_contact_graph_overlays;
    size_t diag_index_bytes=0;
    size_t diag_active_nodes=0,diag_obsolete_nodes=0;
    size_t diag_search_exhausted_nodes=0,diag_dead_add_targets=0;
    auto note_contact_overlay=[&](const shared_ptr<const ContactGraphOverlay>& graph) {
        for(auto current=graph;current;current=current->base) {
            if(!diag_contact_graph_overlays.insert(current.get()).second) break;
            diag_contact_graph_overlay_depth_max=max<size_t>(
                diag_contact_graph_overlay_depth_max,current->depth);
            diag_contact_graph_bytes+=sizeof(ContactGraphOverlay);
            diag_contact_graph_bytes+=current->added_edges.capacity()*sizeof(uint32_t);
            diag_contact_graph_bytes+=current->removed_edges.capacity()*sizeof(uint32_t);
            for(uint32_t edge_id : current->added_edges)
                diag_contact_edge_ids.insert(edge_id);
            for(uint32_t edge_id : current->removed_edges)
                diag_contact_edge_ids.insert(edge_id);
        }
    };
    {
        lock_guard lock(index_mu);
        diag_index_bytes=index.estimated_bytes();
        index.for_each_node([&](const shared_ptr<V2Node>& node) {
            ++diag_nodes;
            if(node->cold_state) ++diag_cold_state_nodes;
            const bool obsolete_node=node->obsolete.load(memory_order_relaxed) ||
                (hard_height_prune &&
                 mm2um(node->top_mm)>=height_limit_um.load(memory_order_relaxed));
            if(obsolete_node) ++diag_obsolete_nodes;
            else ++diag_active_nodes;
            if(node->search_exhausted.load(memory_order_relaxed))
                ++diag_search_exhausted_nodes;
            diag_dead_add_targets+=node->add_dead_reason.size();
            diag_tiles+=node->part_count();
            if(node->contact_graph_state==V2ContactGraphState::Exact) {
                ++diag_contact_graph_exact_nodes;
                ++diag_contact_graph_exact_by_operation[node->discovery_operation];
                if(node->contact_graph) {
                    diag_contact_graph_edge_refs+=node->contact_graph->edge_refs;
                    const size_t added=node->contact_graph_added_edges;
                    const size_t removed=node->contact_graph_removed_edges;
                    diag_contact_graph_added_refs+=added;
                    diag_contact_graph_removed_refs+=removed;
                    const uint64_t before_removal=node->contact_graph->edge_refs+
                        removed;
                    diag_contact_graph_shared_refs+=before_removal>added?
                        static_cast<size_t>(before_removal-added):0;
                    note_contact_overlay(node->contact_graph);
                    if(getenv("PACKER_CONTACT_GRAPH_VALIDATE")) {
                        ++diag_contact_graph_invariant_checks;
                        const auto effective=materialize_contact_graph(
                            node->contact_graph);
                        if(effective.size()!=node->contact_graph->edge_refs)
                            ++diag_contact_graph_invariant_failures;
                        uint64_t recomputed=1469598103934665603ULL;
                        for(uint32_t edge_id : effective)
                            recomputed+=contact_graph_edge_hash(edge_id);
                        if(recomputed!=node->contact_graph->edge_set_hash)
                            ++diag_contact_graph_invariant_failures;
                        const auto endpoints=layout_contact_endpoints(node->layout());
                        for(uint32_t edge_id : effective) {
                            auto evidence=contact_edge_provenance_lookup(edge_id);
                            if(!evidence) {
                                ++diag_contact_graph_invariant_failures;
                                continue;
                            }
                            if(!contact_endpoint_in_sorted(endpoints,
                                                           evidence->source))
                                ++diag_contact_graph_invariant_failures;
                            if(!contact_endpoint_in_sorted(endpoints,
                                                           evidence->target))
                                ++diag_contact_graph_invariant_failures;
                        }
                    }
                }
            } else if(node->contact_graph_state==V2ContactGraphState::LazyFallback) {
                ++diag_contact_graph_fallback_nodes;
                ++diag_contact_graph_fallback_by_operation[
                    node->discovery_operation];
            }
            for(const auto& tile : node->layout()) {
                if(!tile.dependencies) continue;
                ++diag_provenance_tiles;
                // Exact nodes transferred these ids into the node overlay;
                // any remaining per-tile ids are legacy/lazy data and are
                // reported separately rather than merged into graph topology.
                for(uint32_t edge_id : tile.dependencies->contact_edge_ids) {
                    ++diag_legacy_tile_edge_refs;
                    diag_contact_edge_ids.insert(edge_id);
                }
            }
            diag_emitted_poses+=node->emitted_add_poses.size();
            diag_add_state+=node->add_state.size();
            diag_add_boost+=node->add_boost_requested.size();
            diag_add_children+=node->add_children_by_type.size();
            diag_move_state+=node->move_state.size();
            diag_neighbor_state+=node->neighbor_state.size();
            diag_neighbor_pending+=node->neighbor_target_pending.size()+
                node->neighbor_target_counted.size();
            diag_blocker_sets+=node->blocker_queued_by_type.size()+
                node->blocker_complete_by_type.size()+
                node->blocker_unfinished_by_type.size();
            diag_readd_queue+=node->readd_queue.size();
            diag_recovery_targets+=node->recovery_targets.size();
            diag_producers+=node->producers.size();
            for (const auto& [key,producer] : node->producers) {
                diag_pending_candidates+=producer->pending_candidates.size();
                diag_compact_pending_candidates+=
                    producer->pending_candidates_compact.size();
                diag_analytic_origins+=producer->cursor.analytic_circle_origins.size();
                diag_floating_height_cache+=producer->cursor.floating_height_cache.size();
            }
        });
    }
    for(uint32_t edge_id : diag_contact_edge_ids) {
        const auto evidence=contact_edge_provenance_lookup(edge_id);
        if(!evidence) continue;
        if(evidence->kind==0 || evidence->kind==1)
            ++diag_contact_evidence;
        else
            ++diag_support_evidence;
        if(evidence->gap_um==0) ++diag_zero_gap_interfaces;
        else if(evidence->kind==1) ++diag_open_gap_interfaces;
    }
    Json contact_graph_exact_by_operation(Json::Object{});
    for(const auto& [operation,count] : diag_contact_graph_exact_by_operation)
        contact_graph_exact_by_operation[operation]=static_cast<int64_t>(count);
    Json contact_graph_fallback_by_operation(Json::Object{});
    for(const auto& [operation,count] : diag_contact_graph_fallback_by_operation)
        contact_graph_fallback_by_operation[operation]=static_cast<int64_t>(count);
    const string contact_graph_policy=!model.contact_provenance?"disabled":
        (diag_contact_graph_fallback_nodes>0?
         "exact_add_remove_move_overlay_with_lazy_seed_fallback":
         "exact_add_remove_move_overlay");
    Json clearance_pruned_by_type(Json::Object{});
    for(size_t type=0;
        type<clearance_prune_stats.candidate_prunes_by_type.size();++type) {
        const uint64_t count=clearance_prune_stats
            .candidate_prunes_by_type[type].load(memory_order_relaxed);
        if(!count) continue;
        const string id=type<model.input.parts.size()?
            model.input.parts[type].id:"type_"+to_string(type);
        clearance_pruned_by_type[id]=static_cast<int64_t>(count);
    }
    Json clearance_target_pruned_by_type(Json::Object{});
    for(size_t type=0;
        type<clearance_prune_stats.target_prunes_by_type.size();++type) {
        const uint64_t count=clearance_prune_stats
            .target_prunes_by_type[type].load(memory_order_relaxed);
        if(!count) continue;
        const string id=type<model.input.parts.size()?
            model.input.parts[type].id:"type_"+to_string(type);
        clearance_target_pruned_by_type[id]=static_cast<int64_t>(count);
    }
    const uint64_t clearance_candidate_checks=
        clearance_prune_stats.candidate_checks.load(memory_order_relaxed);
    const uint64_t clearance_candidate_prunes=
        clearance_prune_stats.candidate_prunes.load(memory_order_relaxed);
    const uint64_t clearance_aabb_overlaps=
        clearance_prune_stats.candidate_aabb_overlaps.load(memory_order_relaxed);
    const double clearance_candidate_hit_rate=
        clearance_candidate_checks?
        static_cast<double>(clearance_candidate_prunes)/
            static_cast<double>(clearance_candidate_checks):0.;
    const double clearance_aabb_hit_rate=
        clearance_aabb_overlaps?
        static_cast<double>(clearance_candidate_prunes)/
            static_cast<double>(clearance_aabb_overlaps):0.;
    size_t diag_catalog_cache_entries=0,diag_catalog_cache_bytes=0,diag_catalog_key_bytes=0;
    {
        lock_guard lock(model.floating_catalog_cache_mutex);
        for (const auto& [key,catalog] : model.floating_catalog_cache) {
            diag_catalog_key_bytes+=key.capacity()*sizeof(uint64_t);
            if (!catalog) continue;
            ++diag_catalog_cache_entries;
            diag_catalog_cache_bytes+=catalog->estimated_bytes();
        }
    }
    size_t diag_node_event_tiles=0,diag_audit_tiles=0,diag_example_tiles=0;
    for (const auto& event : result.node_events) diag_node_event_tiles+=event.layout.capacity();
    for (const auto& audit : result.arrangement_audits)
        diag_audit_tiles+=audit.before.capacity()+audit.after.capacity();
    diag_example_tiles+=result.floating_node_examples.size()*39;
    diag_example_tiles+=result.remove_preservation_examples.size()*78;
    diag_example_tiles+=result.move_examples.size()*78;
    diag_example_tiles+=result.move_then_add_chain.size()*39;
    const size_t diag_visited_size=visited.size();
    if (getenv("PACKER_LOG_MALLOC")) {
        log_malloc_stats("before_trim");
        trim_process_heap();
        log_malloc_stats("after_trim");
    }
    Json memory_accounting_json(Json::Object{});
    if(memory_accounting_every_sec>0.0 ||
       getenv("PACKER_MEMORY_ACCOUNTING")!=nullptr) {
        memory_accounting_json=collect_memory_accounting();
        memory_accounting_json["event"]="memory_accounting_final";
        memory_accounting_json["sec"]=elapsed_seconds();
        if(memory_accounting_log) {
            memory_accounting_log<<json_dump(memory_accounting_json,0)<<'\n';
            memory_accounting_log.flush();
        }
    }
    result.graph_diagnostics=Json::Object{
        {"nodes",static_cast<int64_t>(diag_nodes)},
        {"layout_tiles",static_cast<int64_t>(diag_tiles)},
        {"cold_state_enabled",cold_state_enabled},
        {"cold_state_start_nodes",static_cast<int64_t>(cold_state_start_nodes)},
        {"cold_state_interval_nodes",static_cast<int64_t>(cold_state_interval_nodes)},
        {"cold_state_sweeps",static_cast<int64_t>(
            cold_state_sweeps.load(memory_order_relaxed))},
        {"cold_state_released_nodes",static_cast<int64_t>(
            cold_state_nodes.load(memory_order_relaxed))},
        {"cold_state_current_nodes",static_cast<int64_t>(diag_cold_state_nodes)},
        {"cold_state_estimated_bytes_released",static_cast<int64_t>(
            cold_state_estimated_bytes_released.load(memory_order_relaxed))},
        {"cold_state_thawed_nodes",static_cast<int64_t>(
            cold_state_thawed_nodes.load(memory_order_relaxed))},
        {"cold_state_validation_checks",static_cast<int64_t>(
            cold_state_validation_checks.load(memory_order_relaxed))},
        {"cold_state_validation_failures",static_cast<int64_t>(
            cold_state_validation_failures.load(memory_order_relaxed))},
        {"cold_state_operation_state_preserved",true},
        {"cold_state_compact_tile_bytes",static_cast<int64_t>(
            sizeof(CompactTile))},
        {"cold_state_cold_tile_bytes",static_cast<int64_t>(sizeof(ColdTile))},
        {"cold_state_reconstruction_skips",static_cast<int64_t>(
            cold_state_reconstruction_skips.load(memory_order_relaxed))},
        {"cold_state_geometry_identity","exact_key"},
        {"cold_state_release_geometry_guard","exact_profile_polygon"},
        {"cold_state_semantic_payload","cold_tiles_preserve_profile_dependencies_scores"},
        {"emitted_add_poses",static_cast<int64_t>(diag_emitted_poses)},
        {"add_state_entries",static_cast<int64_t>(diag_add_state)},
        {"add_boost_entries",static_cast<int64_t>(diag_add_boost)},
        {"add_child_entries",static_cast<int64_t>(diag_add_children)},
        {"move_state_entries",static_cast<int64_t>(diag_move_state)},
        {"neighbor_state_entries",static_cast<int64_t>(diag_neighbor_state)},
        {"neighbor_target_entries",static_cast<int64_t>(diag_neighbor_pending)},
        {"blocker_set_entries",static_cast<int64_t>(diag_blocker_sets)},
        {"readd_queue_entries",static_cast<int64_t>(diag_readd_queue)},
        {"recovery_target_entries",static_cast<int64_t>(diag_recovery_targets)},
        {"producers",static_cast<int64_t>(diag_producers)},
        {"pending_candidates",static_cast<int64_t>(diag_pending_candidates)},
        {"compact_pending_candidates",static_cast<int64_t>(
            diag_compact_pending_candidates)},
        {"compact_pending_candidates_enabled",compact_pending_candidates_enabled},
        {"compact_pending_candidate_validate",compact_pending_candidate_validate},
        {"compact_pending_candidate_bytes",static_cast<int64_t>(
            sizeof(CompactPendingCandidate))},
        {"compact_pending_tile_bytes",static_cast<int64_t>(sizeof(Tile))},
        {"compact_pending_batches_compacted",static_cast<int64_t>(
            compact_candidate_batches_compacted.load(memory_order_relaxed))},
        {"compact_pending_items_compacted",static_cast<int64_t>(
            compact_candidate_items_compacted.load(memory_order_relaxed))},
        {"compact_pending_items_materialized",static_cast<int64_t>(
            compact_candidate_items_materialized.load(memory_order_relaxed))},
        {"compact_pending_conversion_fallbacks",static_cast<int64_t>(
            compact_candidate_conversion_fallbacks.load(memory_order_relaxed))},
        {"analytic_circle_origins",static_cast<int64_t>(diag_analytic_origins)},
        {"floating_height_cache_entries",static_cast<int64_t>(diag_floating_height_cache)},
        {"contact_provenance_enabled",model.contact_provenance},
        {"contact_graph_policy",contact_graph_policy},
        {"contact_graph_exact_nodes",static_cast<int64_t>(diag_contact_graph_exact_nodes)},
        {"contact_graph_lazy_fallback_nodes",static_cast<int64_t>(
            diag_contact_graph_fallback_nodes)},
        {"contact_graph_exact_nodes_by_operation",
            contact_graph_exact_by_operation},
        {"contact_graph_fallback_nodes_by_operation",
            contact_graph_fallback_by_operation},
        {"contact_graph_exact_root_attempts",static_cast<int64_t>(
            contact_graph_exact_root_nodes.load())},
        {"contact_graph_exact_add_attempts",static_cast<int64_t>(
            contact_graph_exact_add_nodes.load())},
        {"contact_graph_exact_structural_attempts",static_cast<int64_t>(
            contact_graph_exact_structural_nodes.load())},
        {"contact_graph_fallback_parent_not_exact_attempts",static_cast<int64_t>(
            contact_graph_fallback_parent_not_exact.load())},
        {"contact_graph_fallback_unsupported_operation_attempts",static_cast<int64_t>(
            contact_graph_fallback_unsupported_operation.load())},
        {"contact_graph_fallback_pending_mismatch_attempts",static_cast<int64_t>(
            contact_graph_fallback_pending_mismatch.load())},
        {"contact_graph_fallback_resolve_failed_attempts",static_cast<int64_t>(
            contact_graph_fallback_resolve_failed.load())},
        {"contact_graph_fallback_edge_lookup_failed_attempts",static_cast<int64_t>(
            contact_graph_fallback_edge_lookup_failed.load())},
        {"contact_graph_fallback_root_has_pending_attempts",static_cast<int64_t>(
            contact_graph_fallback_root_has_pending.load())},
        {"contact_graph_fallback_root_layout_needs_provenance_attempts",
            static_cast<int64_t>(
                contact_graph_fallback_root_layout_needs_provenance.load())},
        {"contact_graph_overlay_count",static_cast<int64_t>(
            diag_contact_graph_overlays.size())},
        {"contact_graph_overlay_depth_max",static_cast<int64_t>(
            diag_contact_graph_overlay_depth_max)},
        {"contact_graph_edge_refs",static_cast<int64_t>(diag_contact_graph_edge_refs)},
        {"contact_graph_added_edge_refs",static_cast<int64_t>(
            diag_contact_graph_added_refs)},
        {"contact_graph_removed_edge_refs",static_cast<int64_t>(
            diag_contact_graph_removed_refs)},
        {"contact_graph_shared_edge_refs",static_cast<int64_t>(
            diag_contact_graph_shared_refs)},
        {"contact_graph_estimated_bytes",static_cast<int64_t>(
            diag_contact_graph_bytes)},
        {"contact_graph_invariant_checks",static_cast<int64_t>(
            diag_contact_graph_invariant_checks)},
        {"contact_graph_invariant_failures",static_cast<int64_t>(
            diag_contact_graph_invariant_failures)},
        {"clearance_prune_enabled",model.clearance_prune},
        {"clearance_target_prune_enabled",model.clearance_target_prune},
        {"clearance_index_builds",static_cast<int64_t>(
            clearance_prune_stats.index_builds.load(memory_order_relaxed))},
        {"clearance_interface_records",static_cast<int64_t>(
            clearance_prune_stats.interface_records.load(memory_order_relaxed))},
        {"clearance_open_interface_records",static_cast<int64_t>(
            clearance_prune_stats.open_interface_records.load(memory_order_relaxed))},
        {"clearance_zero_gap_interface_records",static_cast<int64_t>(
            clearance_prune_stats.zero_gap_interface_records.load(
                memory_order_relaxed))},
        {"clearance_interface_probe_records",static_cast<int64_t>(
            clearance_prune_stats.interface_probes.load(memory_order_relaxed))},
        {"clearance_max_open_gap_mm",static_cast<double>(
            clearance_prune_stats.max_open_gap_um.load(memory_order_relaxed))*
            1e-6},
        {"clearance_target_checks",static_cast<int64_t>(
            clearance_prune_stats.target_checks.load(memory_order_relaxed))},
        {"clearance_target_prunes",static_cast<int64_t>(
            clearance_prune_stats.target_prunes.load(memory_order_relaxed))},
        {"clearance_target_volume_prunes",static_cast<int64_t>(
            clearance_prune_stats.target_volume_prunes.load(
                memory_order_relaxed))},
        {"clearance_target_box_free_space_checks",static_cast<int64_t>(
            clearance_prune_stats.target_box_free_space_checks.load(
                memory_order_relaxed))},
        {"clearance_target_box_free_space_prunes",static_cast<int64_t>(
            clearance_prune_stats.target_box_free_space_prunes.load(
                memory_order_relaxed))},
        {"clearance_target_aabb_lookahead_checks",static_cast<int64_t>(
            clearance_prune_stats.target_aabb_lookahead_checks.load(
                memory_order_relaxed))},
        {"clearance_target_aabb_lookahead_prunes",static_cast<int64_t>(
            clearance_prune_stats.target_aabb_lookahead_prunes.load(
                memory_order_relaxed))},
        {"clearance_target_aabb_lookahead_soundness_failures",
            static_cast<int64_t>(
                clearance_prune_stats
                    .target_aabb_lookahead_soundness_failures.load(
                        memory_order_relaxed))},
        {"clearance_target_prune_soundness_failures",static_cast<int64_t>(
            clearance_prune_stats.target_prune_soundness_failures.load(
                memory_order_relaxed))},
        {"clearance_candidate_checks",static_cast<int64_t>(
            clearance_candidate_checks)},
        {"clearance_candidate_aabb_overlaps",static_cast<int64_t>(
            clearance_aabb_overlaps)},
        {"clearance_candidate_prunes",static_cast<int64_t>(
            clearance_candidate_prunes)},
        {"clearance_candidate_hit_rate",clearance_candidate_hit_rate},
        {"clearance_aabb_overlap_hit_rate",clearance_aabb_hit_rate},
        {"clearance_lower_bound_probes",static_cast<int64_t>(
            clearance_prune_stats.lower_bound_probes.load(memory_order_relaxed))},
        {"clearance_duplicate_endpoint_prunes",static_cast<int64_t>(
            clearance_prune_stats.duplicate_endpoint_prunes.load(
                memory_order_relaxed))},
        {"clearance_candidate_sample_prunes",static_cast<int64_t>(
            clearance_prune_stats.candidate_sample_prunes.load(
                memory_order_relaxed))},
        {"clearance_prior_vertex_prunes",static_cast<int64_t>(
            clearance_prune_stats.prior_vertex_prunes.load(
                memory_order_relaxed))},
        {"clearance_closed_interface_probe_prunes",static_cast<int64_t>(
            clearance_prune_stats.closed_interface_probe_prunes.load(
                memory_order_relaxed))},
        {"clearance_pruned_by_type",clearance_pruned_by_type},
        {"clearance_target_pruned_by_type",clearance_target_pruned_by_type},
        {"contact_provenance_tiles",static_cast<int64_t>(diag_provenance_tiles)},
        {"legacy_tile_contact_edge_refs",static_cast<int64_t>(
            diag_legacy_tile_edge_refs)},
        // Evidence counters below count unique canonical edges reachable from
        // exact overlays (plus legacy tile ids), not per-Tile occurrences.
        {"contact_evidence_edges",static_cast<int64_t>(diag_contact_evidence)},
        {"unique_contact_edge_ids",static_cast<int64_t>(diag_contact_edge_ids.size())},
        {"contact_edge_registry_entries",static_cast<int64_t>(
            contact_edge_provenance_registry_size())},
        {"support_evidence_edges",static_cast<int64_t>(diag_support_evidence)},
        {"zero_gap_interfaces",static_cast<int64_t>(diag_zero_gap_interfaces)},
        {"open_gap_interfaces",static_cast<int64_t>(diag_open_gap_interfaces)},
        {"queue_tasks",static_cast<int64_t>(
            use_node_frontier?node_frontier->size():queue->size())},
        {"queue_deferred_tasks",static_cast<int64_t>(
            use_node_frontier?0:queue->deferred_size())},
        {"queue_total_tasks",static_cast<int64_t>(
            use_node_frontier?node_frontier->total_pending():queue->total_pending())},
        {"queue_deferred_peak",static_cast<int64_t>(
            use_node_frontier?0:queue->deferred_peak())},
        {"queue_promoted_deferred",static_cast<int64_t>(
            use_node_frontier?0:queue->promoted_deferred())},
        {"queue_deferred_dropped",static_cast<int64_t>(
            use_node_frontier?0:queue->deferred_dropped())},
        {"node_frontier_enabled",use_node_frontier},
        {"node_frontier_pending",static_cast<int64_t>(
            use_node_frontier?node_frontier->size():0)},
        {"node_frontier_deferred",static_cast<int64_t>(
            use_node_frontier?node_frontier->deferred_size():0)},
        {"node_frontier_peak",static_cast<int64_t>(
            use_node_frontier?node_frontier->peak():0)},
        {"node_frontier_deferred_peak",static_cast<int64_t>(
            use_node_frontier?node_frontier->deferred_peak():0)},
        {"node_frontier_width",static_cast<int64_t>(
            internal_node_frontier_width)},
        {"node_frontier_claims",static_cast<int64_t>(
            node_frontier_claims.load())},
        {"node_frontier_ops_processed",static_cast<int64_t>(
            node_frontier_ops_processed.load())},
        {"node_frontier_requeues",static_cast<int64_t>(
            node_frontier_requeues.load())},
        {"queue_retry_nodes",static_cast<int64_t>(queue->retry_node_size())},
        {"queue_retry_nodes_peak",static_cast<int64_t>(
            queue->retry_node_peak())},
        {"queue_retry_nodes_enqueued",static_cast<int64_t>(
            queue->retry_node_enqueued())},
        {"catalog_cache_entries",static_cast<int64_t>(diag_catalog_cache_entries)},
        {"catalog_cache_estimated_bytes",static_cast<int64_t>(diag_catalog_cache_bytes)},
        {"catalog_cache_key_bytes",static_cast<int64_t>(diag_catalog_key_bytes)},
        {"index_estimated_bytes",static_cast<int64_t>(diag_index_bytes)},
        {"node_event_count",static_cast<int64_t>(result.node_events.size())},
        {"node_event_limit",static_cast<int64_t>(node_event_limit)},
        {"node_event_layout_tiles",static_cast<int64_t>(diag_node_event_tiles)},
        {"audit_layout_tiles",static_cast<int64_t>(diag_audit_tiles)},
        {"example_layout_tiles_approx",static_cast<int64_t>(diag_example_tiles)},
        {"visited_keys",static_cast<int64_t>(diag_visited_size)},
        {"memory_accounting",memory_accounting_json},
        {"active_nodes",static_cast<int64_t>(diag_active_nodes)},
        {"obsolete_nodes",static_cast<int64_t>(diag_obsolete_nodes)},
        {"search_exhausted_nodes",static_cast<int64_t>(
            diag_search_exhausted_nodes)},
        {"dead_add_targets",static_cast<int64_t>(diag_dead_add_targets)},
        {"dead_add_targets_marked",static_cast<int64_t>(
            dead_add_targets_marked.load(memory_order_relaxed))},
        {"dead_add_no_candidates",static_cast<int64_t>(
            dead_add_no_candidates.load(memory_order_relaxed))},
        {"dead_add_height_blocked",static_cast<int64_t>(
            dead_add_height_blocked.load(memory_order_relaxed))},
        {"dead_add_fit_or_duplicate",static_cast<int64_t>(
            dead_add_fit_or_duplicate.load(memory_order_relaxed))},
        {"add_dead_next_target_schedules",static_cast<int64_t>(
            add_dead_next_target_schedules.load(memory_order_relaxed))},
        {"add_type_order_holds",static_cast<int64_t>(
            add_type_order_holds.load(memory_order_relaxed))},
        {"add_frontier_closed_nodes",static_cast<int64_t>(
            add_frontier_closed_nodes.load(memory_order_relaxed))},
        {"add_tasks_skipped_closed",static_cast<int64_t>(
            add_tasks_skipped_closed.load(memory_order_relaxed))},
        {"blocker_scan_schedules",static_cast<int64_t>(
            blocker_scan_schedules.load(memory_order_relaxed))},
        {"blocker_children_created",static_cast<int64_t>(
            blocker_children_created.load(memory_order_relaxed))},
        {"blocker_scans_no_children",static_cast<int64_t>(
            blocker_scans_no_children.load(memory_order_relaxed))},
        {"blocker_max_targets_per_node",static_cast<int64_t>(
            graph_blocker_max_targets_per_node)},
        {"search_exhausted_nodes_marked",static_cast<int64_t>(
            search_exhausted_nodes_marked.load(memory_order_relaxed))},
        {"exhausted_tasks_skipped",static_cast<int64_t>(
            exhausted_tasks_skipped.load(memory_order_relaxed))},
        {"complete_layouts_rejected_at_threshold",static_cast<int64_t>(
            complete_threshold_rejection_count.load(memory_order_relaxed))},
        {"incumbent_rediscoveries",static_cast<int64_t>(
            incumbent_rediscovery_count.load(memory_order_relaxed))},
        {"internal_lns_enabled",internal_lns_enabled},
        {"live_tile_key_count",static_cast<int64_t>(g_live_tile_key_count.load(memory_order_relaxed))},
        {"live_tile_key_bytes",static_cast<int64_t>(g_live_tile_key_bytes.load(memory_order_relaxed))},
        {"node_producer_estimated_bytes",static_cast<int64_t>(
            diag_nodes*sizeof(V2Node)+diag_tiles*sizeof(CompactTile)+
            diag_producers*sizeof(V2Producer)+
            diag_pending_candidates*sizeof(Tile)+
            diag_compact_pending_candidates*
                sizeof(CompactPendingCandidate)+
            diag_emitted_poses*48+
            (diag_add_state+diag_add_boost+diag_add_children+diag_move_state+
             diag_neighbor_state+diag_neighbor_pending+diag_blocker_sets+
             diag_readd_queue+diag_recovery_targets)*64)}};
    result.elapsed_sec=chrono::duration<double>(Clock::now()-started).count();
    result.max_placed=max(result.max_placed,result.best_layout.size());
    result.timed_out=!result.zero_lid_reached && Clock::now()>=deadline &&
        (!result.found || model.improve_after_solution);
    result.expanded=expanded.load(memory_order_relaxed);
    result.generated=generated.load(memory_order_relaxed);
    result.duplicate_edges=duplicate_edges.load(memory_order_relaxed);
    result.add_edges=add_edges.load(memory_order_relaxed);
    result.validated_rearrangements=validated_rearrangements.load(memory_order_relaxed);
    result.accepted_rearrangements=accepted_rearrangements.load(memory_order_relaxed);
    result.unfinished_candidate_generations=unfinished_generations.load(memory_order_relaxed);
    result.unfinished_rearrangements=unfinished_rearrangements.load(memory_order_relaxed);
    result.truncated_tasks=truncated_tasks.load(memory_order_relaxed);
    result.blocker_scans=blocker_scans.load(memory_order_relaxed);
    result.dropped_tasks=frontier_dropped();
    result.queue_peak=use_node_frontier?node_frontier->peak():queue->peak();
    result.queue_capacity=graph_queue_capacity;
    result.memory_guard_mb=memory_guard_mb;
    result.memory_guard_hit=memory_guard_hit.load(memory_order_relaxed);
    result.pending_tasks=use_node_frontier?node_frontier->size():queue->size();
    result.equations=equations.load(memory_order_relaxed);
    result.single_step_add_edges=add_edges.load(memory_order_relaxed);
    result.single_step_remove_edges=remove_edges.load(memory_order_relaxed);
    result.executed_move_edges=executed_moves.load(memory_order_relaxed);
    result.move_tasks=move_tasks_scheduled.load(memory_order_relaxed);
    result.neighbor_scans=neighbor_scan_count.load(memory_order_relaxed);
    result.neighbor_pages=neighbor_page_count.load(memory_order_relaxed);
    result.neighbor_target_tasks=neighbor_target_tasks.load(memory_order_relaxed);
    result.neighbor_continuation_started=neighbor_continuation_started.load(memory_order_relaxed);
    result.neighbor_continuation_children=neighbor_continuation_children.load(memory_order_relaxed);
    result.neighbor_matches=neighbor_match_count.load(memory_order_relaxed);
    result.neighbor_new_links=neighbor_new_link_count.load(memory_order_relaxed);
    result.neighbor_continuation_enabled=neighbor_continuation_enabled;
    result.wall_events=wall_event_count.load(memory_order_relaxed);
    result.escape_trials=escape_trial_count.load(memory_order_relaxed);
    result.escape_removed_parts=escape_removed_parts_count.load(memory_order_relaxed);
    result.escape_add_tasks=escape_add_task_count.load(memory_order_relaxed);
    result.escape_improvements=escape_improvement_count.load(memory_order_relaxed);
    result.wall_max_escape_level=wall_max_escape_level.load(memory_order_relaxed);
    result.wall_full_restarts=wall_full_restart_count.load(memory_order_relaxed);
    result.repair_lateral_rejections=repair_lateral_rejection_count.load(memory_order_relaxed);
    result.wall_escape_enabled=wall_escape_enabled;
    result.wall_stagnation_expansions=wall_stagnation_expansions;
    result.repair_lateral_limit=repair_lateral_limit;
    result.candidate_order_randomized=candidate_order_randomized;
    result.candidate_random_seed=candidate_random_seed;
    result.hard_height_prune_enabled=hard_height_prune;
    result.height_pruned_children=height_pruned_child_count.load(memory_order_relaxed);
    result.complete_layouts_rejected_at_threshold=
        complete_threshold_rejection_count.load(memory_order_relaxed);
    result.incumbent_rediscoveries=
        incumbent_rediscovery_count.load(memory_order_relaxed);
    result.obsolete_tasks_skipped=obsolete_task_skip_count.load(memory_order_relaxed);
    result.obsolete_tasks_purged=obsolete_task_purge_count.load(memory_order_relaxed);
    result.incumbent_files_written=incumbent_files_written;
    result.internal_lns_enabled=internal_lns_enabled;
    result.internal_direction_episodes=internal_direction_episodes.load(memory_order_relaxed);
    result.internal_direction_switches=internal_direction_switches.load(memory_order_relaxed);
    result.internal_perturbations=internal_perturbation_count.load(memory_order_relaxed);
    result.internal_seed_nodes_registered=internal_seed_nodes.load(memory_order_relaxed);
    result.internal_duplicate_seeds=internal_duplicate_seeds.load(memory_order_relaxed);
    result.final_active_nodes=diag_active_nodes;
    result.final_obsolete_nodes=diag_obsolete_nodes;
    result.resource_limit_hit=resource_limit_hit.load(memory_order_relaxed);
    result.height_repair_enabled=height_repair_enabled;
    result.height_repair_nodes_started=height_repair_nodes_started.load(memory_order_relaxed);
    result.height_repair_moves_scheduled=height_repair_moves_scheduled.load(memory_order_relaxed);
    result.height_repair_children=height_repair_children.load(memory_order_relaxed);
    result.height_repair_lateral_children=height_repair_lateral_children.load(memory_order_relaxed);
    result.height_repair_down_children=height_repair_down_children.load(memory_order_relaxed);
    result.height_repair_upward_rejections=height_repair_upward_rejections.load(memory_order_relaxed);
    result.height_repair_failed_nodes=height_repair_failed_nodes.load(memory_order_relaxed);
    result.height_limit_updates=height_limit_updates.load(memory_order_relaxed);
    result.final_height_limit_mm=double(height_limit_um.load(memory_order_relaxed))*1e-6;
    result.beam_enabled=beam_enabled;
    result.beam_mode=beam_enabled ? beam_mode : string("off");
    result.strict_layer_barrier=strict_layer_barrier;
    result.beam_width_start=beam_width_start;
    result.beam_width_final=beam_k.load(memory_order_relaxed);
    result.beam_passes=beam_passes.load(memory_order_relaxed);
    result.beam_deferred_nodes=beam_deferred_nodes.load(memory_order_relaxed);
    result.beam_promoted_nodes=beam_promoted_nodes.load(memory_order_relaxed);
    result.beam_frontier_exhausted=beam_frontier_exhausted.load(memory_order_relaxed);
    result.beam_width_cap_hit=beam_width_cap_hit.load(memory_order_relaxed);
    result.strict_new_nodes_expanded=strict_new_nodes_expanded.load(memory_order_relaxed);
    result.strict_suppressed_local_tasks=strict_suppressed_local_tasks.load(memory_order_relaxed);
    result.strict_height_pruned_nodes=strict_height_pruned_nodes.load(memory_order_relaxed);
    result.strict_layers_processed=strict_layers_processed.load(memory_order_relaxed);
    result.post_beam_repair_ran=post_beam_repair_ran.load(memory_order_relaxed);
    result.post_beam_repair_seeded_tasks=post_beam_repair_seeded_tasks.load(memory_order_relaxed);
    result.post_beam_repair_expanded_tasks=post_beam_repair_expanded_tasks.load(memory_order_relaxed);
    if (memory_guard_hit.load(memory_order_relaxed) && result.failure_reason.empty())
        result.failure_reason="layout graph RSS memory guard reached";
    result.candidate_generation_sec=double(candidate_generation_ns.load(memory_order_relaxed))*1e-9;
    result.catalog_builds=model.floating_catalog_builds.load(memory_order_relaxed);
    result.catalog_reuses=model.floating_catalog_reuses.load(memory_order_relaxed);
    result.catalog_build_sec=double(model.floating_catalog_ns.load(memory_order_relaxed))*1e-9;
    result.catalog_resumes=model.floating_catalog_resumes.load(memory_order_relaxed);
    result.completed_segment_skips=model.floating_completed_segment_skips.load(memory_order_relaxed);
    result.axis_box_precheck_calls=axis_box_precheck_calls.load(memory_order_relaxed);
    result.axis_box_precheck_rejections=axis_box_precheck_rejections.load(memory_order_relaxed);
    result.axis_box_precheck_accepts=axis_box_precheck_accepts.load(memory_order_relaxed);
    result.axis_box_fallback_calls=axis_box_fallback_calls.load(memory_order_relaxed);
    result.axis_box_fallback_poses=axis_box_fallback_poses.load(memory_order_relaxed);
    result.axis_box_blocker_checks=axis_box_blocker_checks.load(memory_order_relaxed);
    result.axis_box_single_opening_blockers=
        axis_box_single_opening_blockers.load(memory_order_relaxed);
    result.axis_box_opening_layouts=axis_box_opening_layouts.load(memory_order_relaxed);
    result.axis_box_pair_release_scans=axis_box_pair_release_scans.load(memory_order_relaxed);
    result.axis_box_pair_release_nodes=axis_box_pair_release_nodes.load(memory_order_relaxed);
    result.axis_box_targeted_pair_attempts=
        axis_box_targeted_pair_attempts.load(memory_order_relaxed);
    result.axis_box_targeted_pair_success=
        axis_box_targeted_pair_success.load(memory_order_relaxed);
    result.planar_solves=model.floating_planar_solves.load(memory_order_relaxed);
    result.planar_solve_sec=double(model.floating_planar_ns.load(memory_order_relaxed))*1e-9;
    result.z_interval_queries=model.floating_z_interval_queries.load(memory_order_relaxed);
    result.z_interval_cache_hits=model.floating_z_interval_cache_hits.load(memory_order_relaxed);
    result.z_interval_sec=double(model.floating_z_interval_ns.load(memory_order_relaxed))*1e-9;
    result.validation_checks=model.floating_validation_checks.load(memory_order_relaxed);
    result.validation_sec=double(model.floating_validation_ns.load(memory_order_relaxed))*1e-9;
    {
        lock_guard lock(index_mu);
        const auto stats=index.stats();
        result.index_full_lookups=stats.full_lookups;
        result.index_drop_lookups=stats.drop_lookups;
        result.index_full_hits=stats.full_hits;
        result.index_drop_hits=stats.drop_hits;
        result.index_bucket_nodes_visited=stats.bucket_nodes_visited;
        result.index_neighbor_queries=stats.neighbor_queries;
        result.index_explicit_edges=stats.explicit_edges;
        result.index_peak_bucket=stats.peak_drop_bucket;
    }
    result.unique_layouts=registered_nodes.load(memory_order_relaxed);
    result.interrupted_generations=result.unfinished_candidate_generations>0 ||
        result.unfinished_rearrangements>0 || result.dropped_tasks>0;
    result.exhausted=!stop.load(memory_order_relaxed) && !result.timed_out &&
        queue->empty() &&
        result.unfinished_candidate_generations==0 &&
        result.unfinished_rearrangements==0 && result.dropped_tasks==0 &&
        !result.resource_limit_hit && !result.beam_width_cap_hit;
    result.best_layout=best_node ? best_node->layout() : result.best_layout;
    {
        lock_guard lock(audit_mu);
        result.arrangement_audits=move(audits);
    }
    if (!result.move_then_add_chain.empty()) {
        result.example_chain=result.move_then_add_chain;
    } else if (auto chain=v2_ancestor_chain(best_node,8)) {
        result.example_chain=move(*chain);
    }
    if (result.resource_limit_hit && result.failure_reason.empty())
        result.failure_reason="graph node limit reached before exhaustion";
    if(event_log.enabled) {
        const size_t rss_kb=process_resident_kb();
        ostringstream j;
        j<<"{\"t\":"<<fixed<<setprecision(6)<<elapsed_seconds()
         <<",\"event\":\"run_end\""
         <<",\"rss_kb\":"<<rss_kb
         <<",\"nodes\":"<<result.unique_layouts
         <<",\"expanded\":"<<result.expanded
         <<",\"generated\":"<<result.generated
         <<",\"add_edges\":"<<result.single_step_add_edges
         <<",\"remove_edges\":"<<result.single_step_remove_edges
         <<",\"move_edges\":"<<result.executed_move_edges
         <<",\"duplicate_edges\":"<<result.duplicate_edges
         <<",\"queue_peak\":"<<result.queue_peak
         <<",\"queue_dropped\":"<<result.dropped_tasks
         <<",\"live_tile_key_cnt\":"<<g_live_tile_key_count.load(memory_order_relaxed)
         <<",\"live_tile_key_bytes\":"<<g_live_tile_key_bytes.load(memory_order_relaxed)
         <<",\"memory_guard_hit\":"<<(result.memory_guard_hit?"true":"false")
         <<",\"exhausted\":"<<(result.exhausted?"true":"false")
         <<",\"timed_out\":"<<(result.timed_out?"true":"false")
         <<",\"failure_reason\":\""<<graph_log_json_string(result.failure_reason)<<"\""
         <<"}";
        event_log.log(j.str(),true);
    }
    return result;
}
