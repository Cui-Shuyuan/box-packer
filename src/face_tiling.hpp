// Prismatic packing from a bottom contact and two lateral face contacts.
// The bottom fixes Z; lateral supporting lines determine XY and yaw.
#ifdef PACKER_ENABLE_GPU_VALIDATION
#include "gpu_candidate_validation.hpp"
#endif
namespace face_tiling {
namespace contact_events { class Catalog; }

static constexpr double geometric_epsilon = 1e-7;
static constexpr const char* legacy_checkpoint_schema = "face-tiling-checkpoint/v17";
#include "face_sweep.hpp"
#include "floating_height_intervals.hpp"
#include "face_polynomial.hpp"
#include "face_contact_bands.hpp"
#include "face_cavity_filter.hpp"
#include "face_cavity_shape.hpp"
#include "face_cavity_nofit.hpp"
#include "face_contact_events.hpp"
#include "face_profile.hpp"

static vector<Vec2> convex_hull_vertices(const vector<Vec2>& input) {
    vector<Vec2> points=input;
    sort(points.begin(),points.end(),[](Vec2 a,Vec2 b) {
        return a.x<b.x || (a.x==b.x && a.y<b.y);
    });
    points.erase(unique(points.begin(),points.end(),[](Vec2 a,Vec2 b) {
        return a.x==b.x && a.y==b.y;
    }),points.end());
    if (points.size()<3) return input;
    const auto add=[](vector<Vec2>& chain,Vec2 p) {
        while (chain.size()>=2) {
            const Vec2 a=chain[chain.size()-2],b=chain.back();
            const long double left=(static_cast<long double>(b.x)-a.x)*(static_cast<long double>(p.y)-a.y);
            const long double right=(static_cast<long double>(b.y)-a.y)*(static_cast<long double>(p.x)-a.x);
            const long double roundoff=8.L*numeric_limits<long double>::epsilon()*(abs(left)+abs(right));
            if (left-right>=-roundoff) break;
            chain.pop_back();
        }
        chain.push_back(p);
    };
    vector<Vec2> lower,upper;
    for (const auto p : points) add(lower,p);
    for (auto it=points.rbegin();it!=points.rend();++it) add(upper,*it);
    lower.pop_back();
    upper.pop_back();
    lower.insert(lower.end(),upper.begin(),upper.end());
    return lower.size()<input.size() ? lower : input;
}

using TileKey=vector<int64_t>;
static atomic<long long> g_live_tile_key_bytes{0};
static atomic<long long> g_live_tile_key_count{0};
struct HashedTileKey {
    TileKey values;
    uint64_t hash=1469598103934665603ULL;
    explicit HashedTileKey(TileKey key) : values(move(key)) {
        for (int64_t value : values) hash=(hash^static_cast<uint64_t>(value))*1099511628211ULL;
        g_live_tile_key_bytes.fetch_add(
            static_cast<long long>(sizeof(HashedTileKey)+values.capacity()*sizeof(int64_t)),
            memory_order_relaxed);
        g_live_tile_key_count.fetch_add(1,memory_order_relaxed);
    }
    ~HashedTileKey() {
        g_live_tile_key_bytes.fetch_sub(
            static_cast<long long>(sizeof(HashedTileKey)+values.capacity()*sizeof(int64_t)),
            memory_order_relaxed);
        g_live_tile_key_count.fetch_sub(1,memory_order_relaxed);
    }
};
using SharedTileKey=shared_ptr<const HashedTileKey>;

#ifdef PACKER_ENABLE_GPU_VALIDATION
// Convert the packer's outer/hole representation into the plain pointer views
// used by the optional batched GPU collision service.  The pointers stay valid
// for the duration of the synchronous validation call.
static optional<gpu_validation::PolygonView> make_gpu_polygon_view(
        const Poly& polygon,bool complex,Vec2 lo,Vec2 hi) {
    static_assert(sizeof(Vec2)==2*sizeof(double),
        "GPU polygon view requires tightly packed Vec2{x,y}");
    if(polygon.outer.size()<3 || polygon.holes.size()>4) return nullopt;
    gpu_validation::PolygonView view;
    view.outer_points=reinterpret_cast<const double*>(polygon.outer.data());
    view.outer_count=static_cast<uint32_t>(polygon.outer.size());
    view.hole_count=static_cast<uint32_t>(polygon.holes.size());
    for(size_t i=0;i<polygon.holes.size();++i) {
        if(polygon.holes[i].size()<3) return nullopt;
        view.holes[i].points=reinterpret_cast<const double*>(polygon.holes[i].data());
        view.holes[i].vertex_count=static_cast<uint32_t>(polygon.holes[i].size());
    }
    view.complex=complex;
    view.min_x=lo.x; view.max_x=hi.x;
    view.min_y=lo.y; view.max_y=hi.y;
    return view;
}
#endif

// Owner indices that a candidate's contact equations or bottom support
// actually depend on. Owner index = position in the parent Layout; walls and
// floor are omitted. This is intentionally coarser than primitive IDs: moving
// a piece invalidates all candidates that depend on any feature of that piece.
struct ContactEdgeProvenance {
    uint16_t owner=numeric_limits<uint16_t>::max();
    uint32_t feature_id=0;
    int64_t gap_um=0;
    uint8_t kind=0;
    bool operator==(const ContactEdgeProvenance& other) const {
        return owner==other.owner && feature_id==other.feature_id &&
            gap_um==other.gap_um && kind==other.kind;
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
        uint16_t owner=0;
        uint64_t pose_hash=0;
        bool operator<(const Version& other) const {
            return owner<other.owner || (owner==other.owner && pose_hash<other.pose_hash);
        }
        bool operator==(const Version& other) const {
            return owner==other.owner && pose_hash==other.pose_hash;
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
    uint16_t type=numeric_limits<uint16_t>::max();
    uint64_t pose_hash=0;
    bool operator==(const ContactEndpointId& other) const {
        return type==other.type && pose_hash==other.pose_hash;
    }
};
struct ContactEndpointIdHash {
    size_t operator()(const ContactEndpointId& endpoint) const {
        uint64_t h=static_cast<uint64_t>(endpoint.type);
        h^=endpoint.pose_hash+0x9e3779b97f4a7c15ULL+(h<<6)+(h>>2);
        h^=h>>33; h*=0xff51afd7ed558ccdULL; h^=h>>33;
        return static_cast<size_t>(h);
    }
};
inline bool contact_endpoint_less(const ContactEndpointId& a,
                                  const ContactEndpointId& b) {
    return a.type!=b.type?a.type<b.type:a.pose_hash<b.pose_hash;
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
    uint32_t feature_id=0;
    int64_t gap_um=0;
    uint8_t kind=0;
    bool operator==(const ResolvedContactEdgeProvenance& other) const {
        return source==other.source && target==other.target &&
            feature_id==other.feature_id && gap_um==other.gap_um &&
            kind==other.kind;
    }
};
struct ResolvedContactEdgeProvenanceHash {
    size_t operator()(const ResolvedContactEdgeProvenance& e) const {
        uint64_t h=static_cast<uint64_t>(e.source.type);
        auto mix=[&](uint64_t value) {
            h^=value+0x9e3779b97f4a7c15ULL+(h<<6)+(h>>2);
            h^=h>>33; h*=0xff51afd7ed558ccdULL; h^=h>>33;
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
    unordered_map<ResolvedContactEdgeProvenance,uint32_t,
                  ResolvedContactEdgeProvenanceHash> ids;
    vector<ResolvedContactEdgeProvenance> records;
};
inline ContactEdgeRegistryState& contact_edge_registry() {
    static ContactEdgeRegistryState state;
    return state;
}
inline uint32_t intern_resolved_contact_edge(
        const ResolvedContactEdgeProvenance& edge) {
    auto& registry=contact_edge_registry();
    lock_guard lock(registry.mu);
    auto found=registry.ids.find(edge);
    if(found!=registry.ids.end()) return found->second;
    const uint32_t id=static_cast<uint32_t>(registry.records.size());
    registry.records.push_back(edge);
    registry.ids.emplace(edge,id);
    return id;
}
inline size_t contact_edge_provenance_registry_size() {
    auto& registry=contact_edge_registry();
    lock_guard lock(registry.mu);
    return registry.records.size();
}
inline vector<ResolvedContactEdgeProvenance> contact_edge_provenance_snapshot() {
    auto& registry=contact_edge_registry();
    lock_guard lock(registry.mu);
    return registry.records;
}
inline optional<ResolvedContactEdgeProvenance> contact_edge_provenance_lookup(
        uint32_t id) {
    auto& registry=contact_edge_registry();
    lock_guard lock(registry.mu);
    if(id>=registry.records.size()) return nullopt;
    return registry.records[id];
}
inline void add_pending_contact_edge(CandidateDependencies& dependencies,
                                     const ContactEdgeProvenance& edge) {
    if(dependencies.pending_edges.size()>=64) return;
    for(const auto& old : dependencies.pending_edges)
        if(old==edge) return;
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
    uint64_t edge_refs=0;
    uint64_t edge_set_hash=1469598103934665603ULL;
    uint32_t depth=0;
};
inline uint64_t contact_graph_edge_hash(uint32_t id) {
    uint64_t x=static_cast<uint64_t>(id)+0x9e3779b97f4a7c15ULL;
    x^=x>>30; x*=0xbf58476d1ce4e5b9ULL;
    x^=x>>27; x*=0x94d049bb133111ebULL;
    x^=x>>31;
    return x;
}
inline shared_ptr<const ContactGraphOverlay> make_contact_graph_overlay(
        shared_ptr<const ContactGraphOverlay> base,
        vector<uint32_t> added_edges,
        vector<uint32_t> removed_edges={}) {
    sort(added_edges.begin(),added_edges.end());
    added_edges.erase(unique(added_edges.begin(),added_edges.end()),
                      added_edges.end());
    sort(removed_edges.begin(),removed_edges.end());
    removed_edges.erase(unique(removed_edges.begin(),removed_edges.end()),
                        removed_edges.end());
    auto overlay=make_shared<ContactGraphOverlay>();
    overlay->base=move(base);
    overlay->added_edges=move(added_edges);
    overlay->removed_edges=move(removed_edges);
    const uint64_t base_refs=overlay->base?overlay->base->edge_refs:0;
    overlay->edge_refs=base_refs+overlay->added_edges.size();
    overlay->edge_refs=overlay->edge_refs>overlay->removed_edges.size()?
        overlay->edge_refs-overlay->removed_edges.size():0;
    overlay->depth=overlay->base?overlay->base->depth+1:1;
    uint64_t edge_hash=overlay->base?overlay->base->edge_set_hash:
        1469598103934665603ULL;
    for(uint32_t id : overlay->added_edges)
        edge_hash+=contact_graph_edge_hash(id);
    for(uint32_t id : overlay->removed_edges)
        edge_hash-=contact_graph_edge_hash(id);
    overlay->edge_set_hash=edge_hash;
    return overlay;
}
inline vector<uint32_t> materialize_contact_graph(
        const shared_ptr<const ContactGraphOverlay>& graph) {
    vector<const ContactGraphOverlay*> chain;
    for(auto current=graph;current;current=current->base)
        chain.push_back(current.get());
    reverse(chain.begin(),chain.end());
    vector<uint32_t> edges;
    for(const auto* overlay : chain) {
        edges.insert(edges.end(),overlay->added_edges.begin(),
                     overlay->added_edges.end());
        for(uint32_t removed : overlay->removed_edges)
            edges.erase(remove(edges.begin(),edges.end(),removed),edges.end());
    }
    sort(edges.begin(),edges.end());
    edges.erase(unique(edges.begin(),edges.end()),edges.end());
    return edges;
}
inline void append_unique_contact_edges(vector<uint32_t>& dst,
                                        const vector<uint32_t>& src) {
    dst.insert(dst.end(),src.begin(),src.end());
    sort(dst.begin(),dst.end());
    dst.erase(unique(dst.begin(),dst.end()),dst.end());
}

struct Tile {
    size_t type;
    shared_ptr<const Poly> geometry;
    SharedTileKey exact_key;
    double z, height;
    optional<double> third_gap;
    int preferred_side_contacts=0;
    double side_overlap_score=0;
    Vec2 lo, hi;
    double footprint_area=0;
    // Optional source pose for the cached polynomial collision proof.
    bool has_profile_pose=false;
    size_t profile_form_index=0;
    double profile_c=0,profile_s=0;
    Vec2 profile_origin{};
    shared_ptr<const CandidateDependencies> dependencies;

    Tile(size_t type_,Poly poly,double z_,double height_,optional<double> gap=nullopt,
         int preferred=0,double overlap=0)
        : type(type_),geometry(make_shared<const Poly>(move(poly))),z(z_),height(height_),
          third_gap(gap),preferred_side_contacts(preferred),side_overlap_score(overlap) {
        lo=hi=geometry->outer.front();
        for (Vec2 point : geometry->outer) {
            lo.x=min(lo.x,point.x); lo.y=min(lo.y,point.y);
            hi.x=max(hi.x,point.x); hi.y=max(hi.y,point.y);
        }
        footprint_area=poly_area_abs(*geometry);
    }

    const Poly& poly() const { return *geometry; }
    double top() const { return z+height; }
};
static bool tile_poly_exactly_equal(const Poly& a,const Poly& b) {
    auto ring_equal=[](const vector<Vec2>& x,const vector<Vec2>& y) {
        if(x.size()!=y.size()) return false;
        for(size_t i=0;i<x.size();++i)
            if(x[i].x!=y[i].x || x[i].y!=y[i].y) return false;
        return true;
    };
    if(!ring_equal(a.outer,b.outer) || a.holes.size()!=b.holes.size())
        return false;
    for(size_t i=0;i<a.holes.size();++i)
        if(!ring_equal(a.holes[i],b.holes[i])) return false;
    return true;
}

// Logical tile identity used by caches and continuation heuristics.  Cold
// hydration rebuilds Poly objects from an exact profile recipe, so geometry
// shared_ptr addresses are not stable.  A changed address is accepted only
// when the canonical exact_key and the complete polygon are bit-identical;
// this avoids treating sub-micron key collisions as the same object.
static bool tile_identity_equal(const Tile& a,const Tile& b) {
    if(a.geometry==b.geometry) return true;
    if(!a.exact_key || !b.exact_key || !a.geometry || !b.geometry)
        return false;
    const bool same_key=a.exact_key==b.exact_key ||
        (a.exact_key->hash==b.exact_key->hash &&
         a.exact_key->values==b.exact_key->values);
    return same_key && tile_poly_exactly_equal(a.poly(),b.poly());
}

static uint64_t tile_pose_version(const Tile& tile) {
    if (tile.exact_key) return tile.exact_key->hash;
    uint64_t h=1469598103934665603ULL;
    auto mix=[&](uint64_t v) { h=(h^v)*1099511628211ULL; };
    mix(static_cast<uint64_t>(tile.type));
    mix(static_cast<uint64_t>(mm2um(tile.z)));
    mix(static_cast<uint64_t>(mm2um(tile.height)));
    mix(static_cast<uint64_t>(tile.profile_form_index));
    mix(static_cast<uint64_t>(llround(tile.profile_c*1e12)));
    mix(static_cast<uint64_t>(llround(tile.profile_s*1e12)));
    mix(static_cast<uint64_t>(mm2um(tile.profile_origin.x)));
    mix(static_cast<uint64_t>(mm2um(tile.profile_origin.y)));
    mix(static_cast<uint64_t>(mm2um(tile.lo.x)));
    mix(static_cast<uint64_t>(mm2um(tile.lo.y)));
    mix(static_cast<uint64_t>(mm2um(tile.hi.x)));
    mix(static_cast<uint64_t>(mm2um(tile.hi.y)));
    h^=h>>33; h*=0xff51afd7ed558ccdULL; h^=h>>33;
    return h;
}
inline ContactEndpointId tile_contact_endpoint(const Tile& tile) {
    return ContactEndpointId{static_cast<uint16_t>(tile.type),
                             tile_pose_version(tile)};
}

struct PreparedContactFaces {
    vector<ContactPrimitive> lateral;
    vector<size_t> lateral_ids;
    bool top_support;
};

struct Form {
    Poly poly;
    double height;
    vector<SideFace> fitted;
    vector<cavity_filter::Window> local_cover;
    cavity_shape::Dimensions cavity_dimensions;
    optional<cavity_nofit::Pieces> nofit_pieces;
    double nofit_inner_radius=0;
    // Candidate-generation features in the same local frame as poly.  Null
    // means fall back to raw contour edges.
    shared_ptr<const ContourFeatureSet> contour_features;
    bool covers_equivalent_flip=false;
    vector<Vec2> support_hull; // convex outer vertices for support-function clips
    optional<PreparedContactFaces> contact_faces;
};
struct FeatureContactSet {
    vector<ContactPrimitive> primitives;
    size_t line_count=0,arc_count=0,circle_count=0;
};
struct WorldTypedContact {
    ContactPrimitive primitive;
    double z=0,top=0;
    size_t target_uid=0;
    Vec2 bounds_lo{},bounds_hi{};
    size_t owner=std::numeric_limits<size_t>::max();
};
struct SquareGroup {
    double side=0, height=0;
    bool corner_guide=false, wall_band=false, adjacent_wall_band=false;
    Vec2 origin;
    vector<bool> members;
    vector<double> allowed_edge_sums;
};
struct Surface : SideFace {
    double z, top;
    bool wall;
    optional<double> physical_wall_offset;
    size_t owner=std::numeric_limits<size_t>::max();
};
using Layout = vector<Tile>;
inline vector<ContactEndpointId> layout_contact_endpoints(const Layout& layout) {
    vector<ContactEndpointId> endpoints;
    endpoints.reserve(layout.size());
    for(const auto& tile : layout) endpoints.push_back(tile_contact_endpoint(tile));
    sort(endpoints.begin(),endpoints.end(),contact_endpoint_less);
    endpoints.erase(unique(endpoints.begin(),endpoints.end()),endpoints.end());
    return endpoints;
}
inline bool contact_endpoint_in_sorted(const vector<ContactEndpointId>& endpoints,
                                       const ContactEndpointId& endpoint) {
    if(endpoint.type==numeric_limits<uint16_t>::max()) return true;
    auto found=lower_bound(endpoints.begin(),endpoints.end(),endpoint,
                           contact_endpoint_less);
    return found!=endpoints.end() && *found==endpoint;
}

// ---------------------------------------------------------------------------
// Phase B: node-local clearance / free-interface index.
//
// The index is intentionally transient: it is rebuilt from a node's immutable
// exact contact graph for one candidate-generation batch and then destroyed.
// It never participates in node identity and it cannot physically delete or
// rewrite graph data.
// ---------------------------------------------------------------------------

enum class ClearancePruneKind : uint8_t {
    DuplicateEndpoint=0,
    CandidateSampleInsidePart=1,
    PriorVertexInsideCandidate=2,
    ClosedInterfaceProbe=3,
    TargetVolumeLowerBound=4,
    Count=5
};

struct ClearancePruneStats {
    atomic<uint64_t> index_builds{0};
    atomic<uint64_t> interface_records{0};
    atomic<uint64_t> open_interface_records{0};
    atomic<uint64_t> zero_gap_interface_records{0};
    atomic<uint64_t> interface_probes{0};
    atomic<uint64_t> max_open_gap_um{0};
    atomic<uint64_t> target_checks{0};
    atomic<uint64_t> target_prunes{0};
    atomic<uint64_t> target_volume_prunes{0};
    atomic<uint64_t> target_box_free_space_checks{0};
    atomic<uint64_t> target_box_free_space_prunes{0};
    atomic<uint64_t> target_aabb_lookahead_checks{0};
    atomic<uint64_t> target_aabb_lookahead_prunes{0};
    atomic<uint64_t> target_aabb_lookahead_soundness_failures{0};
    atomic<uint64_t> target_prune_soundness_failures{0};
    atomic<uint64_t> candidate_checks{0};
    atomic<uint64_t> candidate_aabb_overlaps{0};
    atomic<uint64_t> candidate_prunes{0};
    atomic<uint64_t> duplicate_endpoint_prunes{0};
    atomic<uint64_t> candidate_sample_prunes{0};
    atomic<uint64_t> prior_vertex_prunes{0};
    atomic<uint64_t> closed_interface_probe_prunes{0};
    atomic<uint64_t> lower_bound_probes{0};
    array<atomic<uint64_t>,128> candidate_prunes_by_type{};
    array<atomic<uint64_t>,128> target_prunes_by_type{};

    ClearancePruneStats() {
        for(auto& value : candidate_prunes_by_type) value.store(0);
        for(auto& value : target_prunes_by_type) value.store(0);
    }

    void record_index(size_t interfaces,size_t open_edges,size_t zero_edges,
                      size_t probes,uint64_t max_gap_um) {
        index_builds.fetch_add(1,memory_order_relaxed);
        interface_records.fetch_add(interfaces,memory_order_relaxed);
        open_interface_records.fetch_add(open_edges,memory_order_relaxed);
        zero_gap_interface_records.fetch_add(zero_edges,memory_order_relaxed);
        interface_probes.fetch_add(probes,memory_order_relaxed);
        uint64_t current=max_open_gap_um.load(memory_order_relaxed);
        while(current<max_gap_um &&
              !max_open_gap_um.compare_exchange_weak(current,max_gap_um,
                  memory_order_relaxed,memory_order_relaxed)) {}
    }
    void record_candidate_prune(size_t type,ClearancePruneKind kind) {
        candidate_prunes.fetch_add(1,memory_order_relaxed);
        if(type<candidate_prunes_by_type.size())
            candidate_prunes_by_type[type].fetch_add(1,memory_order_relaxed);
        switch(kind) {
            case ClearancePruneKind::DuplicateEndpoint:
                duplicate_endpoint_prunes.fetch_add(1,memory_order_relaxed); break;
            case ClearancePruneKind::CandidateSampleInsidePart:
                candidate_sample_prunes.fetch_add(1,memory_order_relaxed); break;
            case ClearancePruneKind::PriorVertexInsideCandidate:
                prior_vertex_prunes.fetch_add(1,memory_order_relaxed); break;
            case ClearancePruneKind::ClosedInterfaceProbe:
                closed_interface_probe_prunes.fetch_add(1,memory_order_relaxed); break;
            default: break;
        }
    }
    void record_target_prune(size_t type) {
        target_prunes.fetch_add(1,memory_order_relaxed);
        if(type<target_prunes_by_type.size())
            target_prunes_by_type[type].fetch_add(1,memory_order_relaxed);
    }
};

struct ClearancePartBounds {
    ContactEndpointId endpoint;
    size_t layout_index=numeric_limits<size_t>::max();
    uint16_t type=numeric_limits<uint16_t>::max();
    double lo_x=0.,hi_x=0.,lo_y=0.,hi_y=0.,z=0.,top=0.;
};

struct ClearanceInterfaceInfo {
    ContactEndpointId source;
    ContactEndpointId target;
    size_t source_part=numeric_limits<size_t>::max();
    size_t target_part=numeric_limits<size_t>::max();
    uint16_t source_type=numeric_limits<uint16_t>::max();
    uint16_t target_type=numeric_limits<uint16_t>::max();
    uint32_t feature_id=0;
    int64_t gap_um=0;
    uint8_t kind=0;
    bool closed() const { return gap_um<=0; }
    bool open_lateral() const { return kind==1 && gap_um>0; }
    double gap_mm() const { return static_cast<double>(gap_um)*1e-6; }
};

struct ClearanceInterfaceProbe {
    Vec2 point{};
    size_t part_index=numeric_limits<size_t>::max();
    size_t interface_index=numeric_limits<size_t>::max();
};

static double clearance_min_caliper(const Poly& poly) {
    if(poly.outer.size()<3) return 0.;
    auto hull=convex_hull_vertices(poly.outer);
    if(hull.size()<3) return 0.;
    double best=numeric_limits<double>::infinity();
    for(size_t i=0;i<hull.size();++i) {
        const Vec2 edge=hull[(i+1)%hull.size()]-hull[i];
        const double length=len2(edge);
        if(length<=geometric_epsilon) continue;
        const Vec2 normal=perp_left(edge)/length;
        double lo=numeric_limits<double>::infinity(),hi=-lo;
        for(const Vec2 point : hull) {
            const double value=dot2(normal,point);
            lo=min(lo,value); hi=max(hi,value);
        }
        best=min(best,hi-lo);
    }
    return isfinite(best)&&best>0.?best:0.;
}

static bool clearance_tiles_identical(const Tile& a,const Tile& b) {
    if(a.type!=b.type || abs(a.z-b.z)>1e-9 ||
       abs(a.height-b.height)>1e-9) return false;
    if(abs(a.lo.x-b.lo.x)>1e-9 || abs(a.lo.y-b.lo.y)>1e-9 ||
       abs(a.hi.x-b.hi.x)>1e-9 || abs(a.hi.y-b.hi.y)>1e-9) return false;
    if(a.poly().outer.size()!=b.poly().outer.size() ||
       a.poly().holes.size()!=b.poly().holes.size()) return false;
    for(size_t i=0;i<a.poly().outer.size();++i)
        if(dist2(a.poly().outer[i],b.poly().outer[i])>1e-18) return false;
    for(size_t h=0;h<a.poly().holes.size();++h) {
        if(a.poly().holes[h].size()!=b.poly().holes[h].size()) return false;
        for(size_t i=0;i<a.poly().holes[h].size();++i)
            if(dist2(a.poly().holes[h][i],b.poly().holes[h][i])>1e-18)
                return false;
    }
    return true;
}

struct ContactClearanceIndex {
    const Layout* layout=nullptr;
    vector<ClearancePartBounds> parts;
    vector<ClearanceInterfaceInfo> interfaces;
    vector<ClearanceInterfaceProbe> closed_interface_probes;
    size_t open_interface_count=0;
    size_t zero_gap_interface_count=0;
    double max_open_gap_mm=0.;
    double box_volume_mm3=0.;
    double occupied_volume_mm3=0.;
    double box_width_mm=0.;
    double box_depth_mm=0.;
    bool built=false;

    void build(const Layout& source_layout,
               const shared_ptr<const ContactGraphOverlay>& graph,
               double box_volume,double box_width,double box_depth) {
        layout=&source_layout;
        parts.clear(); interfaces.clear(); closed_interface_probes.clear();
        open_interface_count=0; zero_gap_interface_count=0;
        max_open_gap_mm=0.; box_volume_mm3=box_volume; occupied_volume_mm3=0.;
        box_width_mm=box_width; box_depth_mm=box_depth;
        parts.reserve(source_layout.size());
        unordered_map<ContactEndpointId,size_t,ContactEndpointIdHash> endpoint_parts;
        endpoint_parts.reserve(source_layout.size()*2+1);
        for(size_t i=0;i<source_layout.size();++i) {
            const Tile& tile=source_layout[i];
            ClearancePartBounds bounds;
            bounds.endpoint=tile_contact_endpoint(tile);
            bounds.layout_index=i;
            bounds.type=static_cast<uint16_t>(tile.type);
            bounds.lo_x=tile.lo.x; bounds.hi_x=tile.hi.x;
            bounds.lo_y=tile.lo.y; bounds.hi_y=tile.hi.y;
            bounds.z=tile.z; bounds.top=tile.top();
            parts.push_back(bounds);
            endpoint_parts.emplace(bounds.endpoint,i);
            occupied_volume_mm3+=poly_area_abs(tile.poly())*tile.height;
        }
        if(graph) {
            auto edge_ids=materialize_contact_graph(graph);
            interfaces.reserve(edge_ids.size());
            for(uint32_t edge_id : edge_ids) {
                auto evidence=contact_edge_provenance_lookup(edge_id);
                if(!evidence) continue;
                auto source_found=endpoint_parts.find(evidence->source);
                if(source_found==endpoint_parts.end()) continue;
                if(evidence->target.type!=numeric_limits<uint16_t>::max() &&
                   endpoint_parts.find(evidence->target)==endpoint_parts.end()) continue;
                ClearanceInterfaceInfo info;
                info.source=evidence->source;
                info.target=evidence->target;
                info.source_part=source_found->second;
                info.source_type=static_cast<uint16_t>(
                    source_layout[info.source_part].type);
                if(evidence->target.type!=numeric_limits<uint16_t>::max()) {
                    info.target_part=endpoint_parts.at(evidence->target);
                    info.target_type=static_cast<uint16_t>(
                        source_layout[info.target_part].type);
                }
                info.feature_id=evidence->feature_id;
                info.gap_um=max<int64_t>(0,evidence->gap_um);
                info.kind=evidence->kind;
                if(info.closed()) ++zero_gap_interface_count;
                if(info.open_lateral()) {
                    ++open_interface_count;
                    max_open_gap_mm=max(max_open_gap_mm,info.gap_mm());
                }
                interfaces.push_back(info);
            }
            // Interface-derived collision witnesses.  A point strictly inside
            // one endpoint part is a sound witness if a candidate also contains
            // it: the candidate then overlaps that part locally.
            for(size_t interface_index=0;interface_index<interfaces.size();
                ++interface_index) {
                const auto& info=interfaces[interface_index];
                if(!info.closed() ||
                   info.target_part==numeric_limits<size_t>::max()) continue;
                const auto& source=parts[info.source_part];
                const auto& target=parts[info.target_part];
                const Vec2 source_center{(source.lo_x+source.hi_x)*.5,
                                         (source.lo_y+source.hi_y)*.5};
                const Vec2 target_center{(target.lo_x+target.hi_x)*.5,
                                        (target.lo_y+target.hi_y)*.5};
                auto add_probe=[&](Vec2 point,size_t part_index) {
                    if(point_in_poly(point,source_layout[part_index].poly(),1e-8)>0)
                        closed_interface_probes.push_back(
                            ClearanceInterfaceProbe{point,part_index,interface_index});
                };
                add_probe(source_center*.75+target_center*.25,info.source_part);
                add_probe(source_center*.25+target_center*.75,info.target_part);
                const Vec2 overlap_center{
                    (max(source.lo_x,target.lo_x)+min(source.hi_x,target.hi_x))*.5,
                    (max(source.lo_y,target.lo_y)+min(source.hi_y,target.hi_y))*.5};
                add_probe(overlap_center,info.source_part);
                add_probe(overlap_center,info.target_part);
            }
        }
        built=true;
    }

    bool target_volume_conservatively_impossible(double target_volume_mm3) const {
        const double free_volume=max(0.,box_volume_mm3-occupied_volume_mm3);
        return target_volume_mm3>free_volume+1e-6;
    }

    // Conservative 2D free-space feasibility for axis-aligned rectangular
    // targets.  All existing part AABBs are projected onto XY and treated as
    // obstacles regardless of Z.  No obstruction is removed and no Z clearing
    // is assumed.  Therefore a false result proves that no 3D placement of
    // the requested axis-aligned rectangle can exist; a true result is only a
    // necessary-condition pass and is never itself a placement proof.
    bool free_axis_aligned_rectangle_possible(double width_mm,
                                              double depth_mm,
                                              double z,double height) const {
        if(!(width_mm>0.) || !(depth_mm>0.)) return false;
        if(width_mm>box_width_mm+geometric_epsilon ||
           depth_mm>box_depth_mm+geometric_epsilon) return false;
        const double max_x=max(0.,box_width_mm-width_mm);
        vector<double> candidate_x{0.};
        candidate_x.reserve(parts.size()+1);
        for(const auto& part : parts) {
            // Only parts with positive Z overlap at this candidate layer are
            // obstacles.  Parts above/below the layer must not cause a prune.
            if(min(z+height,part.top)-max(z,part.z)<=geometric_epsilon)
                continue;
            const double right=part.hi_x;
            if(right>=-geometric_epsilon && right<=max_x+geometric_epsilon)
                candidate_x.push_back(clamp(right,0.,max_x));
            const double left=part.lo_x-width_mm;
            if(left>=-geometric_epsilon && left<=max_x+geometric_epsilon)
                candidate_x.push_back(clamp(left,0.,max_x));
        }
        sort(candidate_x.begin(),candidate_x.end());
        candidate_x.erase(unique(candidate_x.begin(),candidate_x.end(),
            [](double a,double b){return abs(a-b)<=1e-9;}),candidate_x.end());
        for(double x : candidate_x) {
            if(x<-geometric_epsilon || x+width_mm>box_width_mm+geometric_epsilon)
                continue;
            vector<pair<double,double>> blocked_y;
            blocked_y.reserve(parts.size());
            for(const auto& part : parts) {
                if(min(z+height,part.top)-max(z,part.z)<=
                   geometric_epsilon) continue;
                if(min(x+width_mm,part.hi_x)-max(x,part.lo_x)<=
                   geometric_epsilon) continue;
                const double lo=max(0.,part.lo_y);
                const double hi=min(box_depth_mm,part.hi_y);
                if(hi-lo>geometric_epsilon) blocked_y.emplace_back(lo,hi);
            }
            sort(blocked_y.begin(),blocked_y.end());
            double cursor=0.;
            bool fits=false;
            for(const auto& [lo,hi] : blocked_y) {
                if(lo-cursor>=depth_mm-geometric_epsilon) {
                    fits=true;
                    break;
                }
                cursor=max(cursor,hi);
            }
            if(!fits && box_depth_mm-cursor>=
               depth_mm-geometric_epsilon) fits=true;
            if(fits) return true;
        }
        return false;
    }

    // 3D-aware conservative lower bound for an axis-aligned box.  A free
    // placement can be translated vertically until it reaches the floor/ceiling
    // or touches a part boundary, so testing z=0, z=boxH-height, every part
    // top, and every part bottom-height covers all obstacle-set regimes.  For
    // each layer we require an empty axis-aligned rectangle in XY.  Failure is
    // a proof that the axis-aligned box cannot fit; success remains only a
    // necessary-condition pass.
    bool free_axis_aligned_box_possible(double width_mm,double depth_mm,
                                        double height_mm) const {
        if(!(height_mm>0.) || height_mm>model_box_height()+
           geometric_epsilon) return false;
        const double max_z=max(0.,model_box_height()-height_mm);
        vector<double> candidate_z{0.,max_z};
        candidate_z.reserve(parts.size()*2+2);
        for(const auto& part : parts) {
            candidate_z.push_back(clamp(part.top,0.,max_z));
            candidate_z.push_back(clamp(part.z-height_mm,0.,max_z));
        }
        sort(candidate_z.begin(),candidate_z.end());
        candidate_z.erase(unique(candidate_z.begin(),candidate_z.end(),
            [](double a,double b){return abs(a-b)<=1e-9;}),candidate_z.end());
        for(double z : candidate_z)
            if(free_axis_aligned_rectangle_possible(
                   width_mm,depth_mm,z,height_mm)) return true;
        return false;
    }

    double model_box_height() const {
        if(box_width_mm<=0. || box_depth_mm<=0.) return 0.;
        return box_volume_mm3/(box_width_mm*box_depth_mm);
    }

    // Returns true only when a compact collision witness proves the candidate
    // cannot be legal.  The caller still keeps exact validation authoritative
    // for every non-rejected candidate.
    bool conservatively_reject(const Tile& candidate,
                               ClearancePruneStats& stats) const {
        stats.candidate_checks.fetch_add(1,memory_order_relaxed);
        if(!built || !layout) return false;
        const double min_caliper=clearance_min_caliper(candidate.poly());
        vector<Vec2> samples;
        samples.reserve(96);
        auto add_sample=[&](Vec2 point) {
            if(samples.size()<96) samples.push_back(point);
        };
        for(size_t i=0;i<candidate.poly().outer.size();++i) {
            const Vec2 a=candidate.poly().outer[i];
            const Vec2 b=candidate.poly().outer[
                (i+1)%candidate.poly().outer.size()];
            add_sample(a);
            add_sample((a+b)*.5);
        }
        for(const auto& hole : candidate.poly().holes) {
            for(size_t i=0;i<hole.size();++i) {
                const Vec2 a=hole[i],b=hole[(i+1)%hole.size()];
                add_sample(a);
                add_sample((a+b)*.5);
            }
        }
        const Vec2 aabb_center{(candidate.lo.x+candidate.hi.x)*.5,
                               (candidate.lo.y+candidate.hi.y)*.5};
        if(point_in_poly(aabb_center,candidate.poly(),1e-8)>0)
            add_sample(aabb_center);
        const double step=max(min_caliper*.5,1e-3);
        const double width=max(0.,candidate.hi.x-candidate.lo.x);
        const double depth=max(0.,candidate.hi.y-candidate.lo.y);
        const int grid_x=min(7,max(1,static_cast<int>(ceil(width/step))));
        const int grid_y=min(7,max(1,static_cast<int>(ceil(depth/step))));
        for(int gy=0;gy<grid_y;++gy) {
            for(int gx=0;gx<grid_x;++gx) {
                const Vec2 point{
                    candidate.lo.x+width*(gx+.5)/grid_x,
                    candidate.lo.y+depth*(gy+.5)/grid_y};
                if(point_in_poly(point,candidate.poly(),1e-8)>0)
                    add_sample(point);
            }
        }
        stats.lower_bound_probes.fetch_add(samples.size(),memory_order_relaxed);
        const ContactEndpointId candidate_endpoint=tile_contact_endpoint(candidate);
        auto reject=[&](ClearancePruneKind kind) {
            stats.record_candidate_prune(candidate.type,kind);
            return true;
        };
        bool had_aabb_overlap=false;
        for(const auto& part : parts) {
            if(min(candidate.top(),part.top)-
               max(candidate.z,part.z)<=geometric_epsilon) continue;
            if(min(candidate.hi.x,part.hi_x)-
               max(candidate.lo.x,part.lo_x)<=geometric_epsilon) continue;
            if(min(candidate.hi.y,part.hi_y)-
               max(candidate.lo.y,part.lo_y)<=geometric_epsilon) continue;
            if(!had_aabb_overlap) {
                had_aabb_overlap=true;
                stats.candidate_aabb_overlaps.fetch_add(1,memory_order_relaxed);
            }
            const Tile& prior=(*layout)[part.layout_index];
            if(candidate_endpoint==part.endpoint &&
               clearance_tiles_identical(candidate,prior))
                return reject(ClearancePruneKind::DuplicateEndpoint);
            for(const Vec2 vertex : prior.poly().outer)
                if(point_in_poly(vertex,candidate.poly(),1e-8)>0)
                    return reject(ClearancePruneKind::PriorVertexInsideCandidate);
            for(const auto& hole : prior.poly().holes)
                for(const Vec2 vertex : hole)
                    if(point_in_poly(vertex,candidate.poly(),1e-8)>0)
                        return reject(ClearancePruneKind::PriorVertexInsideCandidate);
            for(const Vec2 sample : samples)
                if(point_in_poly(sample,prior.poly(),1e-8)>0)
                    return reject(ClearancePruneKind::CandidateSampleInsidePart);
        }
        if(had_aabb_overlap) {
            for(const auto& probe : closed_interface_probes) {
                if(probe.point.x<candidate.lo.x-geometric_epsilon ||
                   probe.point.x>candidate.hi.x+geometric_epsilon ||
                   probe.point.y<candidate.lo.y-geometric_epsilon ||
                   probe.point.y>candidate.hi.y+geometric_epsilon) continue;
                if(probe.part_index>=parts.size()) continue;
                const auto& witness_part=parts[probe.part_index];
                // The witness point lies strictly inside witness_part.  A
                // candidate containing it is only a collision proof when their
                // Z intervals also have positive overlap.
                if(min(candidate.top(),witness_part.top)-
                   max(candidate.z,witness_part.z)<=geometric_epsilon) continue;
                if(point_in_poly(probe.point,candidate.poly(),1e-8)>=0)
                    return reject(ClearancePruneKind::ClosedInterfaceProbe);
            }
        }
        return false;
    }
};

struct ClearancePruneContext {
    ContactClearanceIndex index;
    ClearancePruneStats* stats=nullptr;
    bool reject(const Tile& candidate) const {
        return stats && index.conservatively_reject(candidate,*stats);
    }
};

#include "face_contact_groups.hpp"
#include "face_contact_paths.hpp"
#include "face_contact_envelopes.hpp"
struct CavityStats {
    uint64_t yaws=0, rejected_yaws=0, rejected_pairs=0, rejected_origins=0, prefix_hits=0;
    uint64_t equivalent_empty_yaws=0, visited_pairs=0, rejected_horizontal_yaws=0;
    uint64_t moving_cover_cache_hits=0, moving_cover_cache_misses=0;
};

struct CavityMemo {
    using Pose = tuple<size_t,size_t,double,double,double>;
    using Slice = pair<unsigned,vector<pair<shared_ptr<const Poly>,unsigned>>>;
    using Yaw = tuple<size_t,size_t,size_t,double,double,bool>;
    using CoverKey = array<uint64_t,4>;
    static constexpr size_t moving_cover_capacity=8192;
    Layout prefix;
    map<Pose,cavity_filter::FreeTranslations> domains;
    map<Slice,size_t> slice_ids;
    set<Yaw> empty_yaws;
    vector<optional<pair<CoverKey,vector<cavity_filter::Window>>>> moving_covers;
    CavityStats stats;

    template<class Calculate>
    const vector<cavity_filter::Window>& moving_cover(size_t type,size_t form,double c,double s,
                                                      Calculate calculate,WorkerProfile* profile) {
        ProfileScope cache(profile,ProfilePhase::cavity_moving_cover_cache);
        // These rectangles are local to the rotated form and independent of placement height and layout.
        const CoverKey key{type,form,bit_cast<uint64_t>(c),bit_cast<uint64_t>(s)};
        uint64_t hash=1469598103934665603ULL;
        for (uint64_t value : key) hash=(hash^value)*1099511628211ULL;
        if (moving_covers.empty()) moving_covers.resize(moving_cover_capacity);
        auto& slot=moving_covers[(hash^(hash>>32)^(hash>>16))%moving_cover_capacity];
        if (slot && slot->first==key) {
            ++stats.moving_cover_cache_hits;
        } else {
            ++stats.moving_cover_cache_misses;
            slot.emplace(key,calculate());
        }
        return slot->second;
    }

    void bind(const Layout& layout) {
        const size_t shared_size=layout.empty() ? 0 : layout.size()-1;
        const auto end=layout.begin()+static_cast<ptrdiff_t>(shared_size);
        if (prefix.size()==shared_size &&
            equal(prefix.begin(),prefix.end(),layout.begin(),[](const Tile& a,const Tile& b) {
                return tile_identity_equal(a,b) && a.z==b.z &&
                    a.height==b.height;
            })) return;
        prefix.assign(layout.begin(),end);
        domains.clear();
    }

    void limit_empty_cache() {
        if (slice_ids.size()<2048 && empty_yaws.size()<65536) return;
        slice_ids.clear();
        empty_yaws.clear();
    }

    optional<size_t> slice_id(Slice slice) {
        const auto found=slice_ids.find(slice);
        if (found!=slice_ids.end()) return found->second;
        if (slice_ids.size()>=2048) return nullopt;
        return slice_ids.emplace(move(slice),slice_ids.size()).first->second;
    }
};

static bool tile_key_less(const SharedTileKey& a,const SharedTileKey& b);
struct Match {
    size_t moving, target;
    cavity_filter::Window window{};
    uint64_t cavity_cells=0;
};
struct PreparedYaw {
    Poly rotated;
    vector<SideFace> sides;
    vector<Match> matches;
    Vec2 translation_lo{}, translation_hi{};
    optional<cavity_filter::Screen> screen;
    optional<cavity_filter::FreeTranslations> cavity;
    optional<cavity_filter::ConstraintTranslations> constraints;
    optional<cavity_filter::CellMatchIndex> pair_index;
    map<pair<double,double>,bool> checked_origins;
};
struct PlacementWorkspace {
    vector<int> remaining;
    vector<Surface> targets;
    vector<WorldTypedContact> typed_targets;
    vector<double> levels{0};
    map<pair<double,double>,cavity_filter::ActiveProjections> projection_cache;
    vector<optional<vector<cavity_filter::Window>>> solid_projections;
    optional<array<size_t,3>> yaw_list_for;
    vector<pair<double,double>> yaws;
    optional<array<size_t,4>> prepared_for;
    optional<PreparedYaw> prepared;
    optional<size_t> visited_type;
    set<SharedTileKey,decltype(&tile_key_less)> emitted{tile_key_less};
};
struct PlacementCursor {
    // Last processed part, form, height, yaw and pair indices.
    array<size_t,6> after{};
    bool started=false, positioned=false, finished=false, at_type_start=false, single_type=false;
    shared_ptr<PlacementWorkspace> workspace;
    shared_ptr<contact_groups::Workspace> contact_group_workspace;
    // Whole-circle analytic equations can be revisited when a producer batch
    // yields.  Key includes z and form so a centre valid at one layer is not
    // incorrectly suppressed at another.
    // Key is the WORLD circle centre (x,y,z).  Form-local origins must not
    // be used: a reflected circle form has a different local origin but the
    // same physical centre.
    set<tuple<int64_t,int64_t,int64_t>> analytic_circle_origins;
    // Floating candidates: the same planar pose can be reached from several
    // seed heights or contact branches.  Cache its exact free-Z interval so
    // the interval arithmetic is performed once per physical planar pose.
    unordered_map<uint64_t,vector<double>> floating_height_cache;
};

// Diagnostic-only counters for candidate generation.  These never gate a
// placement, mutate a candidate, or participate in pruning.  They answer the
// practical question: when a probe returns zero, did it fail because every
// constructed pose collided, or because the generator never constructed the
// needed contact/support pose in the first place?
enum class PlacementRejectReason : size_t {
    FitCall, FitPass,
    FitHeight, FitSquareGroup, FitFloorOnly, FitBounds, FitCollision, FitBoxHeading,
    FitNoHorizontalContact, FitInsufficientSupport,
    YawConsidered, YawKnownEmpty, YawTranslationNoFit, YawHorizontalSupportEmpty,
    YawCavityEmpty, YawCacheEmpty, YawNoFeasibleOrigin,
    AnchorMatch, MatchScreenReject,
    PairConsidered, PairParallel, PairScreenReject, PairYawFilter,
    PairFaceNormalsParallel, PairContactBandFail, PairSolveDomainEmpty,
    PairOriginSolveFail, PairPrimarySideOverlapFail, PairSecondSideOverlapFail,
    PoseAttempt, PoseOriginBounds, PoseCavityReject, PoseDuplicateOrigin,
    PoseDuplicateGeometry, PoseFitReject, CandidateAccepted,
    Count
};
static constexpr size_t placement_reject_reason_count=static_cast<size_t>(PlacementRejectReason::Count);
static const char* placement_reject_reason_name(PlacementRejectReason reason) {
    switch (reason) {
        case PlacementRejectReason::FitCall: return "fit_calls";
        case PlacementRejectReason::FitPass: return "fit_passed";
        case PlacementRejectReason::FitHeight: return "fit_rejected_height";
        case PlacementRejectReason::FitSquareGroup: return "fit_rejected_square_group";
        case PlacementRejectReason::FitFloorOnly: return "fit_rejected_floor_only";
        case PlacementRejectReason::FitBounds: return "fit_rejected_bounds";
        case PlacementRejectReason::FitBoxHeading: return "fit_rejected_box_heading";
        case PlacementRejectReason::FitCollision: return "fit_rejected_collision";
        case PlacementRejectReason::FitNoHorizontalContact: return "fit_rejected_no_horizontal_contact";
        case PlacementRejectReason::FitInsufficientSupport: return "fit_rejected_insufficient_support";
        case PlacementRejectReason::YawConsidered: return "yaws_considered";
        case PlacementRejectReason::YawKnownEmpty: return "yaws_cached_empty";
        case PlacementRejectReason::YawTranslationNoFit: return "yaws_translation_bounds_zero";
        case PlacementRejectReason::YawHorizontalSupportEmpty: return "yaws_horizontal_support_windows_empty";
        case PlacementRejectReason::YawCavityEmpty: return "yaws_cavity_domain_empty";
        case PlacementRejectReason::YawCacheEmpty: return "yaws_prepared_cache_empty";
        case PlacementRejectReason::YawNoFeasibleOrigin: return "yaws_no_feasible_origin";
        case PlacementRejectReason::AnchorMatch: return "anchor_matches_built";
        case PlacementRejectReason::MatchScreenReject: return "anchor_matches_screen_rejected";
        case PlacementRejectReason::PairConsidered: return "contact_pairs_considered";
        case PlacementRejectReason::PairParallel: return "contact_pairs_parallel";
        case PlacementRejectReason::PairScreenReject: return "contact_pairs_screen_rejected";
        case PlacementRejectReason::PairYawFilter: return "contact_pairs_yaw_filtered";
        case PlacementRejectReason::PairFaceNormalsParallel: return "contact_pairs_face_normals_parallel";
        case PlacementRejectReason::PairContactBandFail: return "contact_pairs_contact_band_failed";
        case PlacementRejectReason::PairSolveDomainEmpty: return "contact_pairs_solve_domain_empty";
        case PlacementRejectReason::PairOriginSolveFail: return "contact_pairs_origin_solve_failed";
        case PlacementRejectReason::PairPrimarySideOverlapFail: return "contact_pairs_primary_overlap_failed";
        case PlacementRejectReason::PairSecondSideOverlapFail: return "contact_pairs_second_overlap_failed";
        case PlacementRejectReason::PoseAttempt: return "poses_attempted";
        case PlacementRejectReason::PoseOriginBounds: return "poses_origin_outside_bbox";
        case PlacementRejectReason::PoseCavityReject: return "poses_cavity_rejected";
        case PlacementRejectReason::PoseDuplicateOrigin: return "poses_duplicate_origin";
        case PlacementRejectReason::PoseDuplicateGeometry: return "poses_duplicate_geometry";
        case PlacementRejectReason::PoseFitReject: return "poses_fit_rejected";
        case PlacementRejectReason::CandidateAccepted: return "candidates_accepted";
        case PlacementRejectReason::Count: break;
    }
    return "unknown";
}
struct PlacementDiagnostics {
    array<uint64_t,placement_reject_reason_count> totals{};
    vector<array<uint64_t,placement_reject_reason_count>> forms;
    size_t current_form=0;
    void ensure_forms(size_t count) {
        if (forms.size()<count)
            forms.resize(count,array<uint64_t,placement_reject_reason_count>{});
    }
    void set_form(size_t form) {
        ensure_forms(form+1);
        current_form=form;
    }
    void bump(PlacementRejectReason reason) {
        const size_t index=static_cast<size_t>(reason);
        ++totals[index];
        ensure_forms(current_form+1);
        ++forms[current_form][index];
    }
    void merge(const PlacementDiagnostics& other) {
        for (size_t i=0;i<totals.size();++i) totals[i]+=other.totals[i];
        ensure_forms(other.forms.size());
        for (size_t f=0;f<other.forms.size();++f)
            for (size_t i=0;i<totals.size();++i) forms[f][i]+=other.forms[f][i];
    }
};
static Json placement_diagnostics_json(const PlacementDiagnostics& diagnostics,bool include_forms=true) {
    Json totals(Json::Object{});
    for (size_t i=0;i<placement_reject_reason_count;++i)
        if (diagnostics.totals[i])
            totals[placement_reject_reason_name(static_cast<PlacementRejectReason>(i))]=
                static_cast<int64_t>(diagnostics.totals[i]);
    Json out(Json::Object{});
    out["totals"]=move(totals);
    if (!include_forms) return out;
    Json forms(Json::Array{});
    for (size_t f=0;f<diagnostics.forms.size();++f) {
        Json reasons(Json::Object{});
        bool any=false;
        for (size_t i=0;i<placement_reject_reason_count;++i)
            if (diagnostics.forms[f][i]) {
                reasons[placement_reject_reason_name(static_cast<PlacementRejectReason>(i))]=
                    static_cast<int64_t>(diagnostics.forms[f][i]);
                any=true;
            }
        if (!any) continue;
        Json entry(Json::Object{});
        entry["form_index"]=static_cast<int64_t>(f);
        entry["reasons"]=move(reasons);
        forms.push_back(move(entry));
    }
    out["by_form"]=move(forms);
    return out;
}
static bool tile_key_less(const SharedTileKey& a,const SharedTileKey& b) {
    return a!=b && a->values<b->values;
}

struct Key {
    vector<SharedTileKey> tiles;
    uint64_t hash=1469598103934665603ULL;
    void prepare_hash() {
        hash=1469598103934665603ULL;
        for (const auto& tile : tiles) hash=(hash^tile->hash)*1099511628211ULL;
        hash^=hash>>33;
        hash*=0xff51afd7ed558ccdULL;
        hash^=hash>>33;
    }
    bool operator<(const Key& other) const {
        return lexicographical_compare(tiles.begin(),tiles.end(),other.tiles.begin(),other.tiles.end(),tile_key_less);
    }
    bool operator==(const Key& other) const {
        return hash==other.hash && tiles.size()==other.tiles.size() &&
               equal(tiles.begin(),tiles.end(),other.tiles.begin(),[](const auto& a,const auto& b) {
                   return a==b || (a->hash==b->hash && a->values==b->values);
               });
    }
};

static TileKey tile_key(const Tile& tile,const Poly& shape) {
    TileKey key{static_cast<int64_t>(tile.type),mm2um(tile.z),mm2um(tile.height)};
    auto ring_key=[](const vector<Vec2>& ring) {
        vector<pair<int64_t,int64_t>> ordered;
        for (auto v : ring) ordered.emplace_back(mm2um(v.x),mm2um(v.y));
        const auto smallest=*min_element(ordered.begin(),ordered.end());
        vector<pair<int64_t,int64_t>> best;
        for (int reversed=0;reversed<2;++reversed) {
            for (auto start=ordered.begin();start!=ordered.end();++start) {
                if (*start!=smallest) continue;
                vector<pair<int64_t,int64_t>> candidate(start,ordered.end());
                candidate.insert(candidate.end(),ordered.begin(),start);
                if (best.empty() || candidate<best) best=move(candidate);
            }
            reverse(ordered.begin(),ordered.end());
        }
        return best;
    };
    for (auto [x,y] : ring_key(shape.outer)) { key.push_back(x); key.push_back(y); }
    vector<vector<pair<int64_t,int64_t>>> holes;
    for (const auto& hole : shape.holes) holes.push_back(ring_key(hole));
    sort(holes.begin(),holes.end());
    for (const auto& hole : holes) {
        key.push_back(numeric_limits<int64_t>::min());
        for (auto [x,y] : hole) { key.push_back(x); key.push_back(y); }
    }
    return key;
}

// Canonical layout keys apply box symmetries to every tile.  Recomputing a
// full HashedTileKey for every unchanged tile on every node multiplies the
// number of full-coordinate key objects dramatically.  Cache transformed tile
// keys by a strong content fingerprint of the raw tile pose plus the box
// transform.  The cache stores weak references so it does not keep otherwise
// dead keys alive.
struct TileTransformKey128 {
    uint64_t lo=0, hi=0;
    bool operator==(const TileTransformKey128& other) const {
        return lo==other.lo && hi==other.hi;
    }
};
struct TileTransformKey128Hash {
    size_t operator()(const TileTransformKey128& key) const {
        uint64_t x=key.lo^(key.hi+0x9e3779b97f4a7c15ULL+(key.lo<<6)+(key.lo>>2));
        x^=x>>33; x*=0xff51afd7ed558ccdULL; x^=x>>33;
        return static_cast<size_t>(x);
    }
};

static SharedTileKey cached_transformed_tile_key(const Tile& tile,double width,double depth,
                                                  int transpose,int mask) {
    uint64_t lo=1469598103934665603ULL;
    uint64_t hi=1099511628211ULL;
    auto mix=[&](uint64_t value,uint64_t salt) {
        lo^=value+salt+(lo<<6)+(lo>>2);
        lo*=1099511628211ULL;
        lo^=lo>>29;
        hi^=value+(salt*0x9e3779b97f4a7c15ULL)+(hi<<7)+(hi>>3);
        hi*=0xc2b2ae3d27d4eb4fULL;
        hi^=hi>>31;
    };
    mix(static_cast<uint64_t>(tile.type),1);
    mix(bit_cast<uint64_t>(tile.z),2);
    mix(bit_cast<uint64_t>(tile.height),3);
    mix(bit_cast<uint64_t>(width),4);
    mix(bit_cast<uint64_t>(depth),5);
    mix(static_cast<uint64_t>(transpose),6);
    mix(static_cast<uint64_t>(mask),7);
    const Poly& poly=tile.poly();
    mix(static_cast<uint64_t>(poly.outer.size()),8);
    for(const auto& p : poly.outer) {
        mix(bit_cast<uint64_t>(p.x),9);
        mix(bit_cast<uint64_t>(p.y),10);
    }
    mix(static_cast<uint64_t>(poly.holes.size()),11);
    for(const auto& hole : poly.holes) {
        mix(static_cast<uint64_t>(hole.size()),12);
        for(const auto& p : hole) {
            mix(bit_cast<uint64_t>(p.x),13);
            mix(bit_cast<uint64_t>(p.y),14);
        }
    }
    const TileTransformKey128 cache_key{lo,hi};

    static mutex cache_mu;
    static unordered_map<TileTransformKey128,weak_ptr<const HashedTileKey>,
                         TileTransformKey128Hash> cache;
    {
        lock_guard lock(cache_mu);
        auto found=cache.find(cache_key);
        if(found!=cache.end()) {
            if(auto key=found->second.lock()) return key;
            cache.erase(found);
        }
    }

    Poly shape=tile.poly();
    auto reflect=[&](Vec2& p) {
        if(transpose) swap(p.x,p.y);
        if(mask & 1) p.x=width-p.x;
        if(mask & 2) p.y=depth-p.y;
    };
    for(auto& p : shape.outer) reflect(p);
    for(auto& hole : shape.holes) for(auto& p : hole) reflect(p);
    auto computed=make_shared<const HashedTileKey>(tile_key(tile,shape));
    {
        lock_guard lock(cache_mu);
        if(auto found=cache.find(cache_key); found!=cache.end())
            if(auto existing=found->second.lock()) return existing;
        if(cache.size()>2000000) cache.clear();
        cache.emplace(cache_key,computed);
    }
    return computed;
}

static Key layout_key(const Layout& laid, double width, double depth, bool symmetries, bool corner_guide) {
    Key smallest;
    for (int transpose = 0; transpose <= (symmetries && width == depth); ++transpose) {
        for (int mask = 0; mask < (symmetries && !corner_guide ? 4 : 1); ++mask) {
            Key candidate;
            for (const auto& t : laid) {
                if (!transpose && !mask && t.exact_key) {
                    candidate.tiles.push_back(t.exact_key);
                    continue;
                }
                if(auto cached=cached_transformed_tile_key(t,width,depth,transpose,mask))
                    candidate.tiles.push_back(move(cached));
                else {
                    Poly shape=t.poly();
                    auto reflect=[&](Vec2& p) {
                        if (transpose) swap(p.x,p.y);
                        if (mask & 1) p.x = width - p.x;
                        if (mask & 2) p.y = depth - p.y;
                    };
                    for (auto& p : shape.outer) reflect(p);
                    for (auto& hole : shape.holes) for (auto& q : hole) reflect(q);
                    candidate.tiles.push_back(make_shared<const HashedTileKey>(tile_key(t,shape)));
                }
            }
            sort(candidate.tiles.begin(),candidate.tiles.end(),tile_key_less);
            if (smallest.tiles.empty() || candidate<smallest) smallest=move(candidate);
        }
    }
    smallest.prepare_hash();
    return smallest;
}

// Rotation-only canonical state hash used to stop the candidate forest from
// inserting children that are merely rotated copies of one another.  Unlike
// layout_key(), reflections are deliberately not applied: the box symmetry
// requested here is 0/180 degrees for a rectangle and 0/90/180/270 for a
// square.
struct RotationCanonicalHash {
    uint64_t first=0,second=0;
    bool operator<(const RotationCanonicalHash& other) const {
        return first!=other.first ? first<other.first : second<other.second;
    }
    bool operator==(const RotationCanonicalHash& other) const {
        return first==other.first && second==other.second;
    }
};
static RotationCanonicalHash canonical_rotation_layout_hash(const Layout& layout,
                                                             double width,double depth) {
    auto mix=[&](uint64_t& hash,uint64_t value) {
        hash^=value+0x9e3779b97f4a7c15ULL+(hash<<6)+(hash>>2);
        hash*=1099511628211ULL;
        hash^=hash>>29;
    };
    auto transform_for_rotation=[&](const Poly& in,int quarter_turns) {
        if (quarter_turns==0) return in;
        const Vec2 center{width*.5,depth*.5};
        if (quarter_turns==1) return rotate_poly_about(in,center,0.,1.);
        if (quarter_turns==2) return rotate_poly_about(in,center,-1.,0.);
        return rotate_poly_about(in,center,0.,-1.);
    };
    const bool square=fabs(width-depth)<=geometric_epsilon;
    const int rotation_count=square ? 4 : 2;
    RotationCanonicalHash best{numeric_limits<uint64_t>::max(),
                               numeric_limits<uint64_t>::max()};
    for (int rotation=0;rotation<rotation_count;++rotation) {
        const int quarter_turns=rotation==0 ? 0 : (square ? rotation : 2);
        vector<TileKey> keys;
        keys.reserve(layout.size());
        for (const auto& tile : layout) {
            Poly shape=transform_for_rotation(tile.poly(),quarter_turns);
            keys.push_back(tile_key(tile,shape));
        }
        sort(keys.begin(),keys.end());
        RotationCanonicalHash candidate{1469598103934665603ULL,
                                        1099511628211ULL};
        for (const auto& key : keys) {
            mix(candidate.first,static_cast<uint64_t>(key.size()));
            for (int64_t value : key)
                mix(candidate.first,static_cast<uint64_t>(value));
            mix(candidate.first,0xd6e8feb86659fd93ULL);
            mix(candidate.second,static_cast<uint64_t>(key.size()));
            for (int64_t value : key)
                mix(candidate.second,static_cast<uint64_t>(value)^0xa5a5a5a5a5a5a5a5ULL);
            mix(candidate.second,0x94d049bb133111ebULL);
        }
        if (candidate<best) best=candidate;
    }
    return best;
}

// Footprint comes first, with a penalty for narrow shapes. Volume also
// accounts for the vertical space needed by similarly sized footprints.
static constexpr const char* part_difficulty_metric=
    "0.7 * area_ratio * (minimum_width / diameter) + 0.3 * volume_ratio";

struct StaticTypeInfo {
    double score=0,area_ratio=0,concavity=0,slenderness=0,height_ratio=0,volume_ratio=0;
};

static vector<StaticTypeInfo> score_part_difficulty(const Problem& pb,double floor_area) {
    auto convex_hull=[](vector<Vec2> points) {
        sort(points.begin(),points.end(),[](Vec2 a,Vec2 b) {
            if (a.x!=b.x) return a.x<b.x;
            return a.y<b.y;
        });
        vector<Vec2> unique_points;
        for (Vec2 p : points)
            if (unique_points.empty() || dist2(unique_points.back(),p)>1e-9)
                unique_points.push_back(p);
        if (unique_points.size()<=1) return unique_points;
        vector<Vec2> lower;
        for (Vec2 p : unique_points) {
            while (lower.size()>=2 &&
                   cross2(lower.back()-lower[lower.size()-2],p-lower.back())<=1e-12)
                lower.pop_back();
            lower.push_back(p);
        }
        vector<Vec2> upper;
        for (auto it=unique_points.rbegin();it!=unique_points.rend();++it) {
            Vec2 p=*it;
            while (upper.size()>=2 &&
                   cross2(upper.back()-upper[upper.size()-2],p-upper.back())<=1e-12)
                upper.pop_back();
            upper.push_back(p);
        }
        lower.pop_back();
        upper.pop_back();
        lower.insert(lower.end(),upper.begin(),upper.end());
        return lower;
    };
    vector<StaticTypeInfo> static_info;
    for (size_t t=0;t<pb.parts.size();++t) {
        const auto& shape=pb.parts[t].versions.front().shape;
        const Poly& base=shape.base_poly;
        const double area=poly_area_abs(base);
        vector<Vec2> hull=convex_hull(base.outer);
        const double hull_area=hull.size()>=3 ? fabs(signed_area(hull)) : area;
        const double concavity=hull_area>1e-9 ? max(0.0,1.0-area/hull_area) : 0.0;
        double min_width=numeric_limits<double>::infinity();
        for (size_t i=0;i<hull.size();++i) {
            Vec2 a=hull[i],b=hull[(i+1)%hull.size()];
            Vec2 edge=b-a;
            double elen=len2(edge);
            if (elen<=1e-9) continue;
            Vec2 normal=perp_left(edge)/elen;
            double lo=numeric_limits<double>::infinity(),hi=-lo;
            for (Vec2 q : hull) {
                double v=dot2(normal,q);
                lo=min(lo,v); hi=max(hi,v);
            }
            min_width=min(min_width,hi-lo);
        }
        double diameter=0;
        for (size_t i=0;i<hull.size();++i)
            for (size_t j=i+1;j<hull.size();++j)
                diameter=max(diameter,dist2(hull[i],hull[j]));
        const double slenderness=diameter>1e-9 ? max(0.0,1.0-min_width/diameter) : 0.0;
        const double area_ratio=area/(max(1e-12,floor_area));
        const double height_ratio=shape.height/max(1e-12,pb.zmax);
        StaticTypeInfo info;
        info.area_ratio=area_ratio;
        info.concavity=concavity;
        info.slenderness=slenderness;
        info.height_ratio=height_ratio;
        info.volume_ratio=area_ratio*height_ratio;
        info.score=.7*area_ratio*(1.-slenderness)+.3*info.volume_ratio;
        static_info.push_back(info);
    }
    return static_info;
}

static bool more_difficult(const vector<StaticTypeInfo>& info,const Problem& pb,size_t a,size_t b) {
    const auto& A=info[a];
    const auto& B=info[b];
    if (abs(A.score-B.score)>1e-12) return A.score>B.score;
    if (abs(A.area_ratio-B.area_ratio)>1e-12) return A.area_ratio>B.area_ratio;
    return pb.parts[a].id<pb.parts[b].id;
}

struct Model {
    const Problem& input;
    double width, depth, thickness, ratio, wall_ratio, support_ratio, contact_tol;
    bool symmetry = true;
    bool allow_endpoint_anchor, layered, strict_limit;
    int min_contact_faces;
    bool rank_wide_contacts, fitted_contact_bands, fitted_contact_fallback_only, fixed_support_fallback;
    bool rectangular_cavity_filter;
    bool local_rect_cover;
    bool cavity_constraints;
    size_t lazy_batch=0;
    bool lazy_reuse_workspace=true;
    bool geometric_packing=false, improve_after_solution=false;
    bool batch_by_part=false;
    bool nominal_three_contacts=false;
    // Physical packing still requires collision/bounds/side-contact candidates,
    // but this can relax the coplanar top-face support rule for research runs.
    bool require_horizontal_support=true;
    bool use_contact_events=false;
    bool use_contact_groups=false;
    // Contact-group runs use a layout-graph search by default. The legacy
    // add-only generator remains available for controlled A/B comparison.
    bool layout_graph_search=false;
    // Version 2 searches floating single-step layouts.  Candidate generation
    // uses the same contact equations but does not require a support face.
    bool floating_candidates=false;
    bool layout_graph_v2=false;
    // Optional exact batch validation through src/gpu_candidate_validation.cu.
    // This is only set by the explicit --gpu-validation switch in a GPU build.
    bool gpu_validation_enabled=false;
    bool root_face_first=false;
    double fixed_floor_z=0.;
    Poly fixed_floor_support;
    mutable atomic<uint64_t> root_face_first_poses{0};
    mutable atomic<uint64_t> contact_event_pairs{0},contact_event_circle_pairs{0},
        contact_event_triples{0},contact_event_candidates{0};
    mutable atomic<uint64_t> exact_contact_slides{0},surviving_contact_slides{0};
    // Conservative collision prefilter: inner rectangles can prove that every
    // translation on a rail is blocked without constructing exact polygon spans.
    mutable atomic<uint64_t> inner_cover_slide_checks{0},inner_cover_slide_prunes{0};
    mutable atomic<uint64_t> contact_group_count{0},contact_group_fallbacks{0};
    mutable atomic<uint64_t> contact_paths_started{0},contact_paths_survived{0},contact_path_roots{0};
    mutable atomic<uint64_t> mixed_paths_started{0},mixed_paths_survived{0};
    mutable atomic<uint64_t> contact_pose_proposals{0},contact_pose_screened{0},
        contact_pose_fits{0},contact_pose_fit_reuses{0},contact_path_collision_prunes{0};
    // Research fallback: if no normal two-side-contact pose exists, slide along
    // one side contact and use collision/support interval endpoints (which are
    // themselves critical-contact positions) as extra candidates.
    bool single_side_contact_fallback=false;
    size_t single_side_contact_fallback_min_depth=0;
    // Add all top/bottom alignment heights as Z candidates, not only floor and
    // prior top faces.  Relevant when side-held/suspended arrangements are
    // allowed; support filtering still applies if enabled.
    bool critical_z_alignments=false;
    // Optional probe mode: generate candidates for one specific part type while
    // treating the supplied seed layout as fixed obstacles.  This is a local
    // constructive probe, not an infeasibility proof.
    optional<size_t> probe_target_type;
    bool probe_ignore_horizontal_support=false;
    bool polynomial_collision=false;
    double polynomial_tolerance=.005;
    unsigned polynomial_degree=4;
    struct PolynomialProfileCacheEntry {
        shared_ptr<const Poly> owner;
        shared_ptr<const polynomial_fit::Profile> profile;
    };
    mutable mutex polynomial_cache_lock;
    mutable map<array<uint64_t,4>,shared_ptr<const polynomial_fit::Profile>> polynomial_pose_profiles;
    mutable map<const Poly*,PolynomialProfileCacheEntry> polynomial_world_profiles;
    mutable atomic<uint64_t> polynomial_profile_builds{0};
    mutable atomic<uint64_t> polynomial_checks{0},polynomial_separated{0};
    mutable atomic<uint64_t> polynomial_overlapping{0},polynomial_unresolved{0};
    bool largest_remaining_cavity_prune=false;
    bool largest_remaining_cavity_shape_prune=false;
    bool largest_remaining_cavity_exact_prune=false;
    // Conservative lookahead: replace every prior solid by a subset made of
    // world-axis-aligned inner rectangles, and require the largest remaining
    // box type to have at least one collision-free axis-aligned placement at a
    // candidate support level. Since the covers are subsets of the real solids,
    // the tested free space is an over-approximation; failure is therefore a
    // sound impossibility proof for the current layout. Support/contact are
    // deliberately ignored, so the test only prunes states that cannot fit even
    // under relaxed support conditions.
    bool box_aabb_lookahead_prune=false;
    size_t box_aabb_lookahead_horizon=6;
    mutable atomic<uint64_t> box_aabb_lookahead_checks{0},box_aabb_lookahead_type_checks{0};
    mutable atomic<uint64_t> box_aabb_lookahead_deferred{0};
    mutable atomic<uint64_t> box_aabb_lookahead_fits{0},box_aabb_lookahead_prunes{0};
    mutable atomic<uint64_t> box_aabb_lookahead_ns{0};
    // Experimental sibling-candidate reuse. A child candidate generated for a
    // parent P can be reused for a sibling parent P' when only the last tile of
    // P changed and the candidate does not interact with either pose. The old
    // candidate is always revalidated with fits() before reuse.
    bool candidate_reuse_probe=false;
    bool contact_provenance=false;
    bool clearance_prune=false;
    bool clearance_target_prune=false;
    mutable atomic<uint64_t> candidate_reuse_queries{0},candidate_reuse_tested{0};
    mutable atomic<uint64_t> candidate_reuse_kept{0},candidate_reuse_skips{0};
    mutable atomic<uint64_t> candidate_reuse_cached{0},candidate_reuse_ns{0};
    mutable atomic<uint64_t> candidate_reuse_bucket_hits{0},candidate_reuse_near_rejects{0};
    mutable atomic<uint64_t> candidate_reuse_dependency_rejects{0};
    mutable atomic<uint64_t> candidate_reuse_fit_rejects{0};
    mutable atomic<uint64_t> candidate_reuse_add_calls{0},candidate_reuse_add_stored{0};
    mutable atomic<uint64_t> candidate_reuse_add_no_deps{0},candidate_reuse_bucket_lookups{0};
    mutable atomic<uint64_t> floating_catalog_builds{0},floating_catalog_reuses{0};
    mutable atomic<uint64_t> floating_catalog_ns{0};
    // All producer tasks share one bounded catalog cache.  The key is an exact
    // serialization of the immutable moving/fixed contact primitives, not a
    // transient feature ordinal from one call site.
    mutable mutex floating_catalog_cache_mutex;
    mutable map<vector<uint64_t>,shared_ptr<const contact_events::Catalog>> floating_catalog_cache;
    size_t floating_catalog_cache_capacity=512;
    // Continuation-state telemetry.  These distinguish a genuine catalog
    // object reuse from a cursor resume and from skipping an exactly completed
    // (form, height, signature) segment.  The last must never be inferred from
    // a signature alone.
    mutable atomic<uint64_t> floating_catalog_resumes{0};
    mutable atomic<uint64_t> floating_completed_segment_skips{0};
    mutable atomic<uint64_t> floating_planar_solves{0},floating_planar_ns{0};
    mutable atomic<uint64_t> floating_z_interval_queries{0},floating_z_interval_cache_hits{0};
    mutable atomic<uint64_t> floating_z_interval_ns{0};
    mutable atomic<uint64_t> floating_validation_checks{0},floating_validation_ns{0};
    struct BoxLookaheadCoverCacheEntry {
        shared_ptr<const Poly> owner;
        vector<array<double,4>> rectangles;
    };
    mutable mutex box_lookahead_cover_cache_mutex;
    mutable unordered_map<const Poly*,BoxLookaheadCoverCacheEntry> box_lookahead_cover_cache;
    static constexpr size_t box_lookahead_cover_cache_capacity=32768;
    vector<double> part_volumes_mm3;
    mutable atomic<uint64_t> cavity_probe_checks{0},cavity_probe_fits{0};
    mutable atomic<uint64_t> cavity_probe_prunes{0},cavity_probe_volume_prunes{0};
    mutable atomic<uint64_t> cavity_shape_checks{0},cavity_shape_prunes{0},cavity_shape_ns{0};
    mutable atomic<uint64_t> cavity_exact_checks{0},cavity_exact_prunes{0},cavity_exact_unresolved{0};
    mutable atomic<uint64_t> cavity_exact_angles{0},cavity_exact_ns{0};
    mutable atomic<uint64_t> cavity_exact_projections{0},cavity_exact_core_exclusions{0},cavity_exact_timeouts{0};
    mutable atomic<uint64_t> cavity_arrangements_started{0},cavity_arrangements_completed{0},cavity_event_equations{0};
    // Fast exact path for box types. The search restricts boxes to 0/90-degree
    // yaw, so the generic arbitrary-yaw exact no-fit engine is unnecessarily
    // expensive. The inner-cover check below proves impossibility for the
    // relaxed free space and therefore safely prunes the real geometry.
    mutable atomic<uint64_t> cavity_box_fast_checks{0},cavity_box_fast_prunes{0};
    mutable atomic<uint64_t> cavity_box_fast_possible{0},cavity_box_fast_ns{0};
    bool cavity_metrics=false;
    bool cavity_line_localization=false;
    bool cavity_source_prescreen=false;
    static constexpr size_t cavity_duplicate_stats_capacity=262144;

    struct CavityDiagnosticsData {
        uint64_t exact_calls=0,exact_excluded=0,exact_possible=0,exact_unresolved=0;
        uint64_t exact_timeouts=0,exact_deadline_exceeded=0,exact_incomplete_cell_limit=0;
        array<uint64_t,9> exact_duration_histogram{};
        uint64_t exact_query_total=0,exact_query_unique_approx=0;
        uint64_t exact_query_duplicates_approx=0,duplicate_stats_observed_queries=0;
        bool duplicate_stats_capped=false;
        uint64_t cavity_pruned_states=0;
        array<uint64_t,8> pruned_at_depth_histogram{};
        array<uint64_t,8> pruned_remaining_part_count_histogram{};
        uint64_t pruned_total_remaining_quantity=0;
        double prior_size_sum=0;
        uint64_t support_line_samples=0,support_lines_before=0,support_lines_after=0;
        uint64_t support_localization_checks=0,support_localization_used=0,support_localization_fallback=0;
        uint64_t source_prescreen_checks=0,source_prescreen_used=0,source_prescreen_fallback=0;
        uint64_t source_solids_before=0,source_solids_after=0,source_solids_skipped=0;
        uint64_t source_center_domain_available=0;
        uint64_t source_center_domain_incomplete_cell_limit=0;
        uint64_t source_center_domain_incomplete_budget=0;
        uint64_t source_center_cells_total=0;
        uint64_t source_center_cells_samples=0;
        size_t source_center_cells_min=numeric_limits<size_t>::max();
        size_t source_center_cells_max=0;
        long double source_center_cells_sum=0;
        uint64_t source_prescreen_before_free_space=0;
        uint64_t source_prescreen_fallback_disabled=0;
        uint64_t source_prescreen_fallback_no_center_domain=0;
        uint64_t source_prescreen_fallback_budget_expired=0;
        uint64_t source_prescreen_fallback_radius_invalid=0;
        uint64_t source_prescreen_fallback_no_reduction=0;
        uint64_t source_prescreen_fallback_all_solids_skipped=0;
        uint64_t source_prescreen_fallback_exception_or_failure=0;
        size_t support_lines_min=numeric_limits<size_t>::max(),support_lines_max=0;
        long double support_lines_sum=0;
        uint64_t yaw_projection_checks=0;
        uint64_t active_solids_samples=0;
        size_t active_solids_min=numeric_limits<size_t>::max(),active_solids_max=0;
        long double active_solids_sum=0;
        array<uint64_t,8> active_solids_histogram{};
        double support_localization_ms=0;
        double source_prescreen_ms=0;
        double exact_zero_angle_ms=0,exact_free_space_ms=0,support_line_generation_ms=0;
        double critical_events_ms=0,at_angle_verification_ms=0,core_exclusion_ms=0,z_projection_setup_ms=0;
    };
    mutable mutex cavity_diag_mutex;
    mutable CavityDiagnosticsData cavity_diag;
    mutable unordered_set<uint64_t> cavity_query_keys;

    static size_t count_histogram_bucket(size_t value) {
        return value==0 ? 0 : value<=4 ? 1 : value<=9 ? 2 : value<=19 ? 3 :
               value<=29 ? 4 : value<=39 ? 5 : value<=49 ? 6 : 7;
    }
    static size_t duration_histogram_bucket(double milliseconds) {
        if (milliseconds<5) return 0;
        if (milliseconds<20) return 1;
        if (milliseconds<50) return 2;
        if (milliseconds<100) return 3;
        if (milliseconds<149) return 4;
        if (milliseconds<200) return 5;
        if (milliseconds<500) return 6;
        if (milliseconds<1000) return 7;
        return 8;
    }
    void record_exact_query_metric(size_t type,const Layout& prior) const {
        if (!cavity_metrics) return;
        uint64_t key=layout_key(prior,width,depth,symmetry,
                                square.corner_guide || square.adjacent_wall_band).hash;
        key^=static_cast<uint64_t>(type)+0x9e3779b97f4a7c15ULL+(key<<6)+(key>>2);
        lock_guard lock(cavity_diag_mutex);
        auto& data=cavity_diag;
        ++data.exact_query_total;
        if (cavity_query_keys.size()>=cavity_duplicate_stats_capacity) {
            data.duplicate_stats_capped=true;
            return;
        }
        ++data.duplicate_stats_observed_queries;
        if (cavity_query_keys.insert(key).second) ++data.exact_query_unique_approx;
        else ++data.exact_query_duplicates_approx;
    }
    void record_exact_outcome_metric(cavity_nofit::Result combined,const Layout& prior,double duration_ms,
                                     bool deadline_hit,const cavity_nofit::Budget& budget) const {
        if (!cavity_metrics) return;
        lock_guard lock(cavity_diag_mutex);
        auto& data=cavity_diag;
        ++data.exact_calls;
        if (combined==cavity_nofit::Result::excluded) ++data.exact_excluded;
        else if (combined==cavity_nofit::Result::possible) ++data.exact_possible;
        else ++data.exact_unresolved;
        if (combined==cavity_nofit::Result::unresolved && deadline_hit) ++data.exact_timeouts;
        if (deadline_hit) ++data.exact_deadline_exceeded;
        if (combined==cavity_nofit::Result::unresolved && budget.exact_cell_limit_exceeded)
            ++data.exact_incomplete_cell_limit;
        ++data.exact_duration_histogram[duration_histogram_bucket(duration_ms)];

        data.support_line_samples+=budget.support_line_samples;
        data.support_lines_before+=budget.support_lines_before;
        data.support_lines_after+=budget.support_lines_after;
        data.support_localization_checks+=budget.support_localization_checks;
        data.support_localization_used+=budget.line_localization_used;
        data.support_localization_fallback+=budget.line_localization_fallback;
        data.source_prescreen_checks+=budget.source_prescreen_calls;
        data.source_prescreen_used+=budget.source_prescreen_used;
        data.source_prescreen_fallback+=budget.source_prescreen_fallback;
        data.source_solids_before+=budget.source_solids_before;
        data.source_solids_after+=budget.source_solids_after;
        data.source_solids_skipped+=budget.source_solids_skipped;
        data.source_center_domain_available+=budget.source_center_domain_available;
        data.source_center_domain_incomplete_cell_limit+=
            budget.source_center_domain_incomplete_cell_limit;
        data.source_center_domain_incomplete_budget+=
            budget.source_center_domain_incomplete_budget;
        data.source_center_cells_total+=budget.source_center_cells_total;
        data.source_center_cells_samples+=budget.source_center_cells_samples;
        data.source_center_cells_min=min(data.source_center_cells_min,
                                          budget.source_center_cells_min);
        data.source_center_cells_max=max(data.source_center_cells_max,
                                          budget.source_center_cells_max);
        data.source_center_cells_sum+=budget.source_center_cells_sum;
        data.source_prescreen_before_free_space+=budget.source_prescreen_before_free_space;
        data.source_prescreen_fallback_disabled+=budget.source_prescreen_fallback_disabled;
        data.source_prescreen_fallback_no_center_domain+=
            budget.source_prescreen_fallback_no_center_domain;
        data.source_prescreen_fallback_budget_expired+=
            budget.source_prescreen_fallback_budget_expired;
        data.source_prescreen_fallback_radius_invalid+=
            budget.source_prescreen_fallback_radius_invalid;
        data.source_prescreen_fallback_no_reduction+=
            budget.source_prescreen_fallback_no_reduction;
        data.source_prescreen_fallback_all_solids_skipped+=
            budget.source_prescreen_fallback_all_solids_skipped;
        data.source_prescreen_fallback_exception_or_failure+=
            budget.source_prescreen_fallback_exception_or_failure;
        data.source_prescreen_ms+=budget.source_prescreen_ms;
        data.support_lines_min=min(data.support_lines_min,budget.support_lines_min);
        data.support_lines_max=max(data.support_lines_max,budget.support_lines_max);
        data.support_lines_sum+=budget.support_lines_sum;
        data.support_localization_ms+=budget.support_localization_ms;
        data.yaw_projection_checks+=budget.yaw_projection_checks;
        data.active_solids_samples+=budget.active_solids_samples;
        data.active_solids_min=min(data.active_solids_min,budget.active_solids_min);
        data.active_solids_max=max(data.active_solids_max,budget.active_solids_max);
        data.active_solids_sum+=budget.active_solids_sum;
        for (size_t i=0;i<data.active_solids_histogram.size();++i)
            data.active_solids_histogram[i]+=budget.active_solids_histogram[i];
        data.exact_zero_angle_ms+=budget.exact_zero_angle_ms;
        data.exact_free_space_ms+=budget.exact_free_space_ms;
        data.support_line_generation_ms+=budget.support_line_generation_ms;
        data.critical_events_ms+=budget.critical_events_ms;
        data.at_angle_verification_ms+=budget.at_angle_verification_ms;
        data.core_exclusion_ms+=budget.core_exclusion_ms;
        data.z_projection_setup_ms+=budget.z_projection_setup_ms;

        if (combined==cavity_nofit::Result::excluded) {
            ++data.cavity_pruned_states;
            ++data.pruned_at_depth_histogram[count_histogram_bucket(prior.size())];
            const size_t remaining=quantity>=prior.size() ? quantity-prior.size() : 0;
            ++data.pruned_remaining_part_count_histogram[count_histogram_bucket(remaining)];
            data.pruned_total_remaining_quantity+=remaining;
            data.prior_size_sum+=static_cast<double>(prior.size());
        }
    }
    bool uses_cursor() const { return lazy_batch || batch_by_part; }
    vector<size_t> lazy_type_order,part_priority;
    size_t max_anchor_faces;
    // Optional feature-driven candidate generation.  Exact collision and
    // support still use Poly only.
    bool use_contour_features=false;
    double contour_anchor_min_length_mm=2.0;
    // A tiny arc is usually a chamfer/fillet detail.  It must not become a
    // candidate-generation circle/tangent anchor; exact raw geometry still
    // contains it for collision.
    double contour_arc_candidate_min_length_mm=5.0;
    double contour_arc_candidate_min_radius_mm=1.0;
    size_t contour_arc_tangent_samples=8;
    size_t contour_circle_tangent_samples=8;
    bool contour_circle_contacts=true;
    mutable atomic<uint64_t> contour_anchor_face_builds{0},contour_anchor_faces_emitted{0};
    mutable atomic<uint64_t> contour_anchor_cache_hits{0};
    mutable atomic<uint64_t> contour_yaw_candidates{0};
    mutable atomic<uint64_t> contour_circle_contact_checks{0},contour_circle_origins_emitted{0};
    mutable atomic<uint64_t> contour_circle_analytic_passes{0},contour_circle_line_targets_total{0};
    mutable atomic<uint64_t> contour_circle_unique_line_groups_total{0};
    mutable atomic<uint64_t> contour_circle_origin_duplicates{0};
    mutable atomic<uint64_t> contour_typed_anchor_builds{0},contour_typed_anchors_emitted{0};
    mutable atomic<uint64_t> contour_typed_matches_considered{0},contour_typed_pairs_considered{0};
    mutable atomic<uint64_t> contour_typed_origins_emitted{0},contour_typed_line_arc{0};
    mutable atomic<uint64_t> contour_typed_arc_line{0},contour_typed_arc_arc{0};
    mutable atomic<uint64_t> contour_typed_circle_line{0},contour_typed_circle_arc{0};
    mutable atomic<uint64_t> contour_typed_circle_circle{0};
    mutable atomic<uint64_t> contour_typed_pairs_spatially_rejected{0};
    mutable atomic<uint64_t> contour_typed_matches_cavity_rejected{0};
    mutable atomic<uint64_t> contour_typed_matches_attempted{0};
    mutable atomic<uint64_t> contour_placements_calls{0};
    mutable atomic<uint64_t> contour_yaw_lists_built{0};
    mutable atomic<uint64_t> contour_yaw_entries_total{0},contour_yaw_entries_max{0};
    mutable atomic<uint64_t> contour_typed_blocks{0};
    mutable atomic<uint64_t> contour_typed_constraints_total{0},contour_typed_constraints_max{0};
    mutable atomic<uint64_t> contour_typed_pair_checks_total{0},contour_typed_pair_checks_max{0};
    mutable atomic<uint64_t> contour_typed_yaws_with_constraints{0};
    mutable atomic<uint64_t> contour_yaw_normal_pairs_raw{0};
    mutable atomic<uint64_t> contour_yaw_quantized_unique_total{0};
    mutable atomic<uint64_t> contour_yaw_moving_normals_total{0};
    mutable atomic<uint64_t> contour_yaw_target_normals_total{0};
    mutable atomic<uint64_t> contour_yaw_normal_count_max{0};
    mutable atomic<uint64_t> contour_typed_arc_arc_normal_rejected{0};
    mutable atomic<uint64_t> contour_typed_match_arc_line{0},contour_typed_match_line_arc{0};
    mutable atomic<uint64_t> contour_typed_match_arc_arc{0},contour_typed_match_circle_line{0};
    mutable atomic<uint64_t> contour_typed_match_circle_arc{0},contour_typed_match_circle_circle{0};
    mutable atomic<uint64_t> contour_typed_blocks_skipped_no_typed{0};
    mutable atomic<uint64_t> contour_typed_contact_relations_examined{0};
    mutable atomic<uint64_t> contour_typed_origin_bounds_rejected{0};
    mutable atomic<uint64_t> contour_yaw_moving_directions_unique_total{0};
    mutable atomic<uint64_t> contour_yaw_target_directions_unique_total{0};
    mutable atomic<uint64_t> contour_target_anchors_buried_filtered{0};
    mutable atomic<uint64_t> contour_typed_targets_buried_filtered{0};
    mutable mutex contour_anchor_cache_mutex;
    mutable unordered_map<const Form*,vector<SideFace>> contour_anchor_cache;
    mutable mutex contour_contact_cache_mutex;
    mutable unordered_map<const Form*,shared_ptr<const FeatureContactSet>> contour_contact_cache;
    vector<vector<Form>> shapes;
    vector<bool> at_floor_only;
    vector<bool> general_outline;
    SquareGroup square;
    vector<Surface> walls;
    size_t quantity = 0;

    explicit Model(const Problem& p,bool reuse_local_cover=false,bool query_cavity_constraints=false,
                   bool prepare_contact_groups=false)
        : input(p), width(p.boxL), depth(p.boxW),
          thickness(p.parts.empty() ? 0 : p.parts.front().versions.front().shape.height),
          ratio(p.cfg.extra.at("min_face_overlap_ratio").n(.5)),
          wall_ratio(p.cfg.extra.at("min_wall_overlap_ratio").n(ratio)),
          support_ratio(p.cfg.extra.at("min_support_overlap_ratio").n(.1)),
          contact_tol(p.cfg.extra.at("contact_tol_mm").n(0)),
          allow_endpoint_anchor(p.cfg.extra.at("allow_endpoint_anchor").b(false)),
          layered(p.cfg.extra.at("allow_layers").b(false)),
          strict_limit(p.cfg.extra.at("strict_lid_limit").b(false)),
          min_contact_faces(p.cfg.extra.at("min_contact_faces").n(3)==2 ? 2 : 3),
          rank_wide_contacts(p.cfg.extra.at("rank_wide_side_contacts").b(min_contact_faces==2)),
          fitted_contact_bands(p.cfg.extra.at("fitted_contact_bands").b(false)),
          fitted_contact_fallback_only(p.cfg.extra.at("fitted_contact_fallback_only").b(false)),
          fixed_support_fallback(p.cfg.extra.at("fixed_support_fallback").b(false)),
          rectangular_cavity_filter(p.cfg.extra.at("rectangular_cavity_filter").b(false)),
          local_rect_cover(reuse_local_cover),
          cavity_constraints(query_cavity_constraints),
          max_anchor_faces(0) {
        double requested=p.cfg.extra.at("min_contact_faces").n(3);
        if (requested!=min_contact_faces)
            throw runtime_error("INVALID: min_contact_faces must be 2 or 3");
        if (!(contact_tol>=0) || !isfinite(contact_tol))
            throw runtime_error("INVALID: finite nonnegative contact_tol_mm required");
        if (!(ratio > 0 && ratio <= 1) || !(wall_ratio > 0 && wall_ratio <= 1))
            throw runtime_error("INVALID: face overlap ratios must be in (0,1]");
        if (!(support_ratio > 0 && support_ratio <= 1))
            throw runtime_error("INVALID: min_support_overlap_ratio must be in (0,1]");
        double face_limit=p.cfg.extra.at("max_anchor_faces_per_part").n(0);
        if (!(face_limit>=0 && face_limit<=100000 && floor(face_limit)==face_limit))
            throw runtime_error("INVALID: max_anchor_faces_per_part must be a nonnegative integer");
        max_anchor_faces=static_cast<size_t>(face_limit);
        // The curve/line profile is authoritative now. Use its analytic
        // primitives for candidate contacts for every profile, not only when
        // the legacy --use-contour-features flag is present.
        use_contour_features=true;
        {
            const double requested_catalog_cache=
                p.cfg.extra.at("layout_graph_catalog_cache_capacity").n(512.0);
            if (!(requested_catalog_cache>=0 && requested_catalog_cache<=8192 &&
                  floor(requested_catalog_cache)==requested_catalog_cache))
                throw runtime_error("INVALID: layout_graph_catalog_cache_capacity must be an integer in [0,8192]");
            floating_catalog_cache_capacity=static_cast<size_t>(requested_catalog_cache);
        }
        contour_anchor_min_length_mm=p.cfg.extra.at("contour_anchor_min_length_mm").n(2.0);
        contour_arc_candidate_min_length_mm=
            p.cfg.extra.at("contour_arc_candidate_min_length_mm").n(5.0);
        contour_arc_candidate_min_radius_mm=
            p.cfg.extra.at("contour_arc_candidate_min_radius_mm").n(1.0);
        contour_arc_tangent_samples=static_cast<size_t>(max(1.0,
            floor(p.cfg.extra.at("contour_arc_tangent_samples").n(8.0))));
        contour_circle_tangent_samples=static_cast<size_t>(max(1.0,
            floor(p.cfg.extra.at("contour_circle_tangent_samples").n(8.0))));
        contour_circle_contacts=p.cfg.extra.at("contour_circle_contacts").b(true);
        if(!(contour_anchor_min_length_mm>=0)||!isfinite(contour_anchor_min_length_mm))
            throw runtime_error("INVALID: contour_anchor_min_length_mm must be finite and nonnegative");
        if(!(contour_arc_candidate_min_length_mm>=0)||!isfinite(contour_arc_candidate_min_length_mm))
            throw runtime_error("INVALID: contour_arc_candidate_min_length_mm must be finite and nonnegative");
        if(!(contour_arc_candidate_min_radius_mm>=0)||!isfinite(contour_arc_candidate_min_radius_mm))
            throw runtime_error("INVALID: contour_arc_candidate_min_radius_mm must be finite and nonnegative");
        if (fitted_contact_bands && (min_contact_faces!=3 || !layered || contact_tol<=0))
            throw runtime_error("INVALID: fitted contact bands require layered three-face search and positive contact tolerance");
        if (p.parts.empty() || (!layered && (thickness>p.boxH || !height_ok(thickness))))
            throw runtime_error("UNSUPPORTED: single-layer face-tiling requires the parts to fit beneath the rim");

        square.side=p.cfg.extra.at("square_group_side_mm").n(0);
        square.corner_guide=p.cfg.extra.at("square_group_corner_guide").b(false);
        if (square.corner_guide && square.side<=0)
            throw runtime_error("INVALID: square_group_corner_guide needs square_group_side_mm");
        if (!(square.side>=0 && square.side<=min(width,depth)))
            throw runtime_error("INVALID: square_group_side_mm outside the box");
        square.wall_band=p.cfg.extra.at("square_group_wall_band").b(false);
        if (square.wall_band) {
            if (square.corner_guide || square.side<=0)
                throw runtime_error("INVALID: wall band needs a square group without corner guides");
            auto midpoint = [&](double slack) {
                double low=max(0.0,slack-contact_tol), high=min(slack,contact_tol);
                if (low>high) {
                    square.adjacent_wall_band=true;
                    return high*.5; // Representative of the near-wall contact interval.
                }
                return (low+high)*.5;
            };
            square.origin={midpoint(width-square.side),midpoint(depth-square.side)};
        }
        double group_area=0;
        size_t group_count=0;
        vector<double> group_edge_lengths;
        const double min_down_area=p.cfg.extra.at("min_down_face_area_mm2").n(0);
        if (fitted_contact_bands && square.side>0)
            throw runtime_error("UNSUPPORTED: fitted contact bands do not support square-group guides");
        const double batch=p.cfg.extra.at("lazy_candidate_batch").n(0);
        if (batch<0 || batch>32 || floor(batch)!=batch)
            throw runtime_error("INVALID: lazy_candidate_batch must be an integer from 0 to 32");
        lazy_batch=static_cast<size_t>(batch);
        lazy_reuse_workspace=p.cfg.extra.at("lazy_reuse_workspace").b(true);
        geometric_packing=p.cfg.extra.at("geometric_packing").b(false);
        nominal_three_contacts=p.cfg.extra.at("nominal_three_contacts").b(false);
        require_horizontal_support=p.cfg.extra.at("require_horizontal_support").b(true);
        root_face_first=p.cfg.extra.at("root_face_first").b(false);
        const auto& floor_support=p.cfg.extra.at("fixed_floor_support");
        if (floor_support.is_obj()) {
            fixed_floor_z=floor_support.at("world_z_mm").n(-1.);
            const auto read_ring=[](const Json& ring) {
                vector<Vec2> points;
                for (const auto& point : ring.a()) {
                    if (point.a().size()!=2 || !point.a()[0].is_num() || !point.a()[1].is_num())
                        throw runtime_error("INVALID: fixed floor support requires XY points");
                    const double x=point.a()[0].n(),y=point.a()[1].n();
                    if (!isfinite(x) || !isfinite(y))
                        throw runtime_error("INVALID: fixed floor support requires finite XY points");
                    points.push_back({x,y});
                }
                if (points.size()<3) throw runtime_error("INVALID: fixed floor support ring has fewer than three points");
                return points;
            };
            fixed_floor_support.outer=read_ring(floor_support.at("outer_mm"));
            for (const auto& hole : floor_support.at("holes_mm").a())
                fixed_floor_support.holes.push_back(read_ring(hole));
            if (!(fixed_floor_z>0.) || !isfinite(fixed_floor_z) ||
                !(poly_area_abs(fixed_floor_support)>geometric_epsilon))
                throw runtime_error("INVALID: fixed floor support needs a positive height and area");
            // The physical support can be asymmetric even if the box is not.
            symmetry=false;
        }
        single_side_contact_fallback=p.cfg.extra.at("single_side_contact_fallback").b(false);
        single_side_contact_fallback_min_depth=static_cast<size_t>(max(0.0,
            floor(p.cfg.extra.at("single_side_contact_fallback_min_depth").n(0))));
        critical_z_alignments=p.cfg.extra.at("critical_z_alignments").b(false);
        const bool auto_polynomial_collision=geometric_packing && nominal_three_contacts &&
            p.cfg.extra.at("batch_by_part").b(false);
        polynomial_collision=p.cfg.extra.at("polynomial_collision").b(auto_polynomial_collision);
        polynomial_tolerance=p.cfg.extra.at("polynomial_tolerance_mm").n(.005);
        polynomial_degree=static_cast<unsigned>(p.cfg.extra.at("polynomial_max_degree").n(4));
        if (polynomial_collision && (!(polynomial_tolerance>polynomial_fit::boundary_guard) ||
                                     !isfinite(polynomial_tolerance) || polynomial_degree<1 || polynomial_degree>5))
            throw runtime_error("INVALID: polynomial collision requires tolerance > guard and degree 1..5");
        largest_remaining_cavity_prune=p.cfg.extra.at("largest_remaining_cavity_prune").b(false);
        box_aabb_lookahead_prune=p.cfg.extra.at("box_aabb_lookahead_prune").b(false);
        box_aabb_lookahead_horizon=static_cast<size_t>(max(0.0,floor(
            p.cfg.extra.at("box_aabb_lookahead_horizon").n(6.0))));
        candidate_reuse_probe=p.cfg.extra.at("candidate_reuse_probe").b(false);
        contact_provenance=p.cfg.extra.at("layout_graph_contact_provenance").b(false);
        clearance_prune=p.cfg.extra.at("layout_graph_clearance_prune").b(false);
        clearance_target_prune=p.cfg.extra.at(
            "layout_graph_clearance_target_prune").b(clearance_prune);
        if(clearance_prune && !contact_provenance)
            throw runtime_error("INVALID: layout_graph_clearance_prune requires contact provenance");
        if(clearance_target_prune && !clearance_prune)
            throw runtime_error("INVALID: layout_graph_clearance_target_prune requires layout_graph_clearance_prune");
        improve_after_solution=p.cfg.extra.at("improve_after_solution").b(false);
        batch_by_part=p.cfg.extra.at("batch_by_part").b(false);
        if (lazy_batch && (min_contact_faces!=3 || allow_endpoint_anchor || square.side>0 ||
                            !p.cfg.extra.at("first_solution_only").b(false)))
            throw runtime_error("UNSUPPORTED: lazy search requires three-face first-solution search");
        if (lazy_batch && (fitted_contact_fallback_only || fixed_support_fallback))
            throw runtime_error("INVALID: lazy search uses direct contact generation and part priority");
        if (geometric_packing && (!layered || square.side>0 || lazy_batch ||
                                  fitted_contact_fallback_only || fixed_support_fallback || min_contact_faces!=3))
            throw runtime_error("INVALID: geometric packing requires layered batch search with direct contacts");
        if (nominal_three_contacts && (!geometric_packing || allow_endpoint_anchor))
            throw runtime_error("INVALID: nominal_three_contacts requires geometric packing without endpoint anchors");
        if (local_rect_cover && !(nominal_three_contacts && rectangular_cavity_filter))
            throw runtime_error("INVALID: --local-rect-cover requires nominal three-face cavity screening");
        if (cavity_constraints && !(nominal_three_contacts && rectangular_cavity_filter))
            throw runtime_error("INVALID: --cavity-constraints requires nominal three-face cavity screening");
        if (improve_after_solution && !p.cfg.extra.at("first_solution_only").b(false))
            throw runtime_error("INVALID: improvement search requires the depth-first scheduler");
        if (batch_by_part && (!geometric_packing || !p.cfg.extra.at("first_solution_only").b(false)))
            throw runtime_error("INVALID: batch_by_part requires geometric depth-first search");
        if (!(min_down_area>=0)) throw runtime_error("INVALID: minimum down face area must be nonnegative");
        for (const auto& part : p.parts) {
            if (part.versions.size()!=1 || part.adjustable.present)
                throw runtime_error("UNSUPPORTED: face-tiling requires one fixed shape per type");
            const auto& shape = part.versions[0].shape;
            const Poly& poly = shape.base_poly;
            // A truncated list of tied anchors need not preserve the layout's symmetry.
            if (max_anchor_faces && build_side_faces(poly).size()>max_anchor_faces) symmetry=false;
            bool grouped=part.original_part.at("in_square_group").b(false);
            square.members.push_back(grouped);
            if (grouped) {
                if (square.side<=0 || shape.kind!=ShapeDef::Kind::PolygonExtrusion ||
                    (square.height>0 && abs(square.height-shape.height)>geometric_epsilon))
                    throw runtime_error("INVALID: a square group needs a side length and equal-height extrusions");
                square.height=shape.height;
                group_area+=part.quantity*poly_area_abs(poly);
                group_count+=part.quantity;
                for (const auto& edge : build_side_faces(poly))
                    group_edge_lengths.push_back(len2(edge.b-edge.a));
            }
            if (!layered && abs(shape.height-thickness)>geometric_epsilon)
                throw runtime_error("UNSUPPORTED: single-layer face-tiling needs equal heights");
            bool complex=!poly.holes.empty();
            for (size_t i=0; i<poly.outer.size(); ++i) {
                Vec2 a=poly.outer[i], b=poly.outer[(i+1)%poly.outer.size()], c=poly.outer[(i+2)%poly.outer.size()];
                complex|=cross2(b-a,c-b) < -geometric_epsilon;
            }
            general_outline.push_back(complex);
            shapes.emplace_back();
            auto& options=shapes.back();
            if (layered && shape.kind==ShapeDef::Kind::Box) {
                if (part.original_part.at("down_faces").s("all")!="all")
                    throw runtime_error("UNSUPPORTED: layered face-tiling requires unrestricted box down faces");
                Vec3 size=shape.base_box_size;
                array<double,3> dims{size.x,size.y,size.z};
                sort(dims.begin(),dims.end());
                do {
                    double x=dims[0],y=dims[1],h=dims[2];
                    if (x<=y && x*y>min_down_area && height_ok(h))
                        options.push_back({{{{0,0},{x,0},{x,y},{0,y}},{}},h});
                } while (next_permutation(dims.begin(),dims.end()));
            } else {
                bool can_flip=part.original_part.at("allow_flip").b(p.cfg.extra.at("allow_flip").b(true));
                if (!can_flip) symmetry=false; // A mirror can change handedness.
                const bool rotational_circle=use_contour_features &&
                    shape.contour_features.present &&
                    shape.contour_features.outer.size()==1 &&
                    shape.contour_features.outer.front().kind==ContourFeature::Kind::Circle &&
                    shape.contour_features.holes.empty() && poly.holes.empty();
                if (poly_area_abs(poly)>min_down_area && height_ok(shape.height)) {
                    options.push_back({poly,shape.height});
                    if (use_contour_features && shape.contour_features.present)
                        options.back().contour_features=
                            make_shared<const ContourFeatureSet>(shape.contour_features);
                    if (can_flip && !rotational_circle) {
                        Poly flipped;
                        if (poly.curve)
                            flipped=make_poly_from_curve(curve_geom::mirror_x_profile(*poly.curve),
                                                         g_curve_mesh_tolerance_mm);
                        else {
                            flipped=poly;
                            auto reflect=[](auto& ring) {
                                for (auto& q : ring) q.x=-q.x;
                                reverse(ring.begin(),ring.end());
                            };
                            reflect(flipped.outer);
                            for (auto& hole : flipped.holes) reflect(hole);
                        }
                        Form back{move(flipped),shape.height};
                        if (use_contour_features && shape.contour_features.present)
                            back.contour_features=make_shared<const ContourFeatureSet>(
                                mirrored_contour_features(shape.contour_features));
                        // Only add a second search form when it contributes a
                        // genuinely different fitted outline or contact geometry.
                        if (prepare_contact_groups && contact_groups::same_fitted_form(options.front(),back))
                            options.front().covers_equivalent_flip=true;
                        else
                            options.push_back(move(back));
                    }
                }
            }
            // Contour features are generated from the authoritative curve profile
            // at the model layer. Source inputs may omit them entirely.
            for (auto& form : options)
                if (!form.contour_features && form.poly.curve)
                    form.contour_features=make_shared<const ContourFeatureSet>(
                        contour_features_from_curve(*form.poly.curve));
            if (fitted_contact_bands)
                for (auto& form : options) form.fitted=anchor_faces(form.poly,true);
            for (auto& form : options)
                form.support_hull=convex_hull_vertices(form.poly.outer);
            // Keep an inner rectangle cover for every form. Candidate
            // generation uses it for the conservative rail collision prefilter;
            // the cavity screen also reuses it when enabled.
            for (auto& form : options)
                form.local_cover=cavity_filter::local_rectangles(
                    form.poly,shape.kind==ShapeDef::Kind::Box);
            at_floor_only.push_back(!layered || part.original_part.at("floor_only").b(false));
            quantity += part.quantity;
        }
        part_volumes_mm3.resize(input.parts.size());
        for (size_t type=0;type<shapes.size();++type)
            if (!shapes[type].empty())
                part_volumes_mm3[type]=poly_area_abs(shapes[type].front().poly)*shapes[type].front().height;
        if (lazy_batch || geometric_packing) {
            vector<double> volume;
            for (size_t i=0;i<p.parts.size();++i) {
                lazy_type_order.push_back(i);
                const auto& shape=p.parts[i].versions.front().shape;
                volume.push_back(poly_area_abs(shape.base_poly)*shape.height);
            }
            map<string,size_t> preference;
            for (const auto& id : p.cfg.extra.at(geometric_packing ? "priority_types" : "lazy_priority_types").a())
                preference.try_emplace(id.s(),preference.size());
            auto rank=[&](size_t i) {
                auto found=preference.find(p.parts[i].id);
                return found==preference.end() ? preference.size() : found->second;
            };
            stable_sort(lazy_type_order.begin(),lazy_type_order.end(),[&](size_t a,size_t b) {
                return tuple{rank(a),-volume[a],shapes[a].size()} <
                       tuple{rank(b),-volume[b],shapes[b].size()};
            });
            part_priority.resize(p.parts.size());
            for (size_t i=0;i<lazy_type_order.size();++i) part_priority[lazy_type_order[i]]=i;
        }
        if (square.side>0 && abs(group_area-square.side*square.side)>geometric_epsilon)
            throw runtime_error("INVALID: square group parts must have the area of the target square");
        if (square.side>0) {
            for (size_t type=0; type<shapes.size(); ++type) {
                if (square.members[type]) continue;
                erase_if(shapes[type],[&](const Form& f) {
                    return avoids_square_layer(type,f.poly,f.height) && !height_ok(f.height+square.height);
                });
            }
        }
        if (prepare_contact_groups) {
            for (auto& forms : shapes) for (auto& form : forms) {
                auto lateral=local_lateral_contacts(form);
                auto ids=contact_groups::feature_ids(lateral);
                form.contact_faces.emplace(PreparedContactFaces{move(lateral),move(ids),layered});
            }
        }
        if (min_contact_faces==2 && (square.corner_guide || square.wall_band))
            square.allowed_edge_sums=edge_sums(move(group_edge_lengths),group_count,square.side);
        walls = {
            {{{1,0},{0,0},{0,depth},0},0,p.boxH,true},
            {{{-1,0},{width,depth},{width,0},-width},0,p.boxH,true},
            {{{0,1},{width,0},{0,0},0},0,p.boxH,true},
            {{{0,-1},{0,depth},{width,depth},-depth},0,p.boxH,true}
        };
    }

    shared_ptr<const polynomial_fit::Profile> build_polynomial_profile(const Poly& poly) const {
        auto profile=make_shared<polynomial_fit::Profile>(
            polynomial_fit::build(poly,polynomial_tolerance,polynomial_degree));
        polynomial_fit::prepare_derivative_bounds(*profile);
        polynomial_profile_builds.fetch_add(1,memory_order_relaxed);
        return profile;
    }

    // Returns a profile and the translation from the profile's local frame to
    // world coordinates. Pose-keyed moving profiles share fitting work across
    // every origin with the same form/yaw; checkpoint tiles fall back to a
    // geometry-keyed world profile.
    optional<pair<shared_ptr<const polynomial_fit::Profile>,Vec2>> polynomial_profile_for(const Tile& tile) const {
        if (tile.has_profile_pose && tile.type<shapes.size() && tile.profile_form_index<shapes[tile.type].size()) {
            const array<uint64_t,4> key{
                static_cast<uint64_t>(tile.type),static_cast<uint64_t>(tile.profile_form_index),
                bit_cast<uint64_t>(tile.profile_c),bit_cast<uint64_t>(tile.profile_s)};
            {
                lock_guard lock(polynomial_cache_lock);
                if (auto found=polynomial_pose_profiles.find(key);found!=polynomial_pose_profiles.end())
                    return pair{found->second,tile.profile_origin};
            }
            const Poly rotated=rotate(shapes[tile.type][tile.profile_form_index].poly,
                                      tile.profile_c,tile.profile_s);
            auto profile=build_polynomial_profile(rotated);
            {
                lock_guard lock(polynomial_cache_lock);
                if (polynomial_pose_profiles.size()>=2048) polynomial_pose_profiles.erase(polynomial_pose_profiles.begin());
                auto [found,fresh]=polynomial_pose_profiles.emplace(key,profile);
                if (!fresh) profile=found->second;
            }
            return pair{move(profile),tile.profile_origin};
        }

        {
            lock_guard lock(polynomial_cache_lock);
            if (auto found=polynomial_world_profiles.find(tile.geometry.get());found!=polynomial_world_profiles.end())
                return pair{found->second.profile,Vec2{0,0}};
        }
        auto profile=build_polynomial_profile(tile.poly());
        {
            lock_guard lock(polynomial_cache_lock);
            if (polynomial_world_profiles.size()>=2048) polynomial_world_profiles.erase(polynomial_world_profiles.begin());
            auto [found,fresh]=polynomial_world_profiles.emplace(
                tile.geometry.get(),PolynomialProfileCacheEntry{tile.geometry,profile});
            if (!fresh) profile=found->second.profile;
        }
        return pair{move(profile),Vec2{0,0}};
    }

    optional<bool> polynomial_collision_check(const Tile& moving,const Tile& fixed) const {
        try {
            auto a=polynomial_profile_for(moving);
            auto b=polynomial_profile_for(fixed);
            if (a && b) {
                const auto verdict=polynomial_fit::overlap(*a->first,*b->first,a->second-b->second);
                polynomial_checks.fetch_add(1,memory_order_relaxed);
                if (verdict==polynomial_fit::pair_overlapping) {
                    polynomial_overlapping.fetch_add(1,memory_order_relaxed);
                    return true;
                }
                if (verdict==polynomial_fit::pair_separated) {
                    polynomial_separated.fetch_add(1,memory_order_relaxed);
                    return false;
                }
                polynomial_unresolved.fetch_add(1,memory_order_relaxed);
            }
        } catch (...) {
            // A fit that cannot satisfy the configured tolerance is not a
            // correctness problem: exact geometry remains authoritative.
        }
        return nullopt;
    }

    Json polynomial_collision_stats() const {
        return Json::Object{{"enabled",polynomial_collision},
            {"tolerance_mm",polynomial_tolerance},{"maximum_degree",static_cast<int64_t>(polynomial_degree)},
            {"profile_builds",static_cast<int64_t>(polynomial_profile_builds.load(memory_order_relaxed))},
            {"checks",static_cast<int64_t>(polynomial_checks.load(memory_order_relaxed))},
            {"separated",static_cast<int64_t>(polynomial_separated.load(memory_order_relaxed))},
            {"overlapping",static_cast<int64_t>(polynomial_overlapping.load(memory_order_relaxed))},
            {"unresolved",static_cast<int64_t>(polynomial_unresolved.load(memory_order_relaxed))}};
    }

    size_t largest_remaining_type(const Layout& layout) const {
        vector<int> remaining(input.parts.size());
        for (size_t type=0;type<remaining.size();++type) remaining[type]=input.parts[type].quantity;
        for (const auto& tile : layout) if (tile.type<remaining.size()) --remaining[tile.type];
        size_t best=input.parts.size();
        double best_volume=-1;
        for (size_t type=0;type<remaining.size();++type) {
            if (remaining[type]<=0) continue;
            const double volume=type<part_volumes_mm3.size() ? part_volumes_mm3[type] : 0;
            if (volume>best_volume) {best_volume=volume;best=type;}
        }
        return best;
    }

    void enable_cavity_dimension_prune() {
        largest_remaining_cavity_prune=true;
        largest_remaining_cavity_shape_prune=true;
        for (auto& forms : shapes) for (auto& form : forms)
            form.cavity_dimensions=cavity_shape::dimensions(form.poly);
    }

    void enable_cavity_exact_prune() {
        enable_cavity_dimension_prune();
        largest_remaining_cavity_exact_prune=true;
        for (auto& forms : shapes) for (auto& form : forms) {
            form.nofit_pieces=cavity_nofit::decompose(form.poly);
            if (form.nofit_pieces)
                form.nofit_inner_radius=cavity_nofit::inscribed_radius(*form.nofit_pieces);
        }
    }

    bool box_fast_cavity_fits(size_t type,const Layout& prior) const {
        const auto start=chrono::steady_clock::now();
        cavity_box_fast_checks.fetch_add(1,memory_order_relaxed);
        const bool fits=box_type_has_aabb_placement(type,prior);
        if (fits) cavity_box_fast_possible.fetch_add(1,memory_order_relaxed);
        else cavity_box_fast_prunes.fetch_add(1,memory_order_relaxed);
        const auto elapsed=chrono::duration_cast<chrono::nanoseconds>(
            chrono::steady_clock::now()-start).count();
        cavity_box_fast_ns.fetch_add(static_cast<uint64_t>(max<int64_t>(0,elapsed)),
                                      memory_order_relaxed);
        return fits;
    }

    // Exact monotone cavity-volume filter. The free space is over-approximated
    // by subtracting inner rectangle covers of the active parts, then split at
    // all obstacle and slab coordinates. This produces exact rectangular cells
    // for that conservative free-space model. Components are connected across
    // adjacent z slabs when their free cells overlap with positive area.
    // If every such cavity is smaller in volume than the remaining part, no
    // later placement can help.
    bool has_geometric_cavity_room(size_t type,const Layout& prior,
            chrono::steady_clock::time_point search_deadline=chrono::steady_clock::time_point::max(),
            const atomic<bool>* stop=nullptr,const atomic<bool>* checkpoint_requested=nullptr,
            cavity_nofit::Backend* backend=nullptr,WorkerProfile* profile=nullptr) const {
        if (type>=shapes.size() || shapes[type].empty()) return true;
        cavity_probe_checks.fetch_add(1,memory_order_relaxed);
        double part_volume=numeric_limits<double>::infinity();
        for (const auto& form : shapes[type]) {
            if (form.height>input.zmax+geometric_epsilon) continue;
            part_volume=min(part_volume,poly_area_abs(form.poly)*form.height);
        }
        if (!isfinite(part_volume) || part_volume<=0) return true;

        struct Component {
            vector<cavity_filter::Window> cells;
            cavity_filter::Window bbox{};
            long double area=0;
        };
        auto overlap=[](cavity_filter::Window a,cavity_filter::Window b) {
            return min(a.hi.x,b.hi.x)>max(a.lo.x,b.lo.x) && min(a.hi.y,b.hi.y)>max(a.lo.y,b.lo.y);
        };
        auto bbox_of=[](const vector<cavity_filter::Window>& cells) {
            cavity_filter::Window box=cells.front();
            for (const auto& cell : cells) {
                box.lo={min(box.lo.x,cell.lo.x),min(box.lo.y,cell.lo.y)};
                box.hi={max(box.hi.x,cell.hi.x),max(box.hi.y,cell.hi.y)};
            }
            return box;
        };

        vector<double> events{0.,input.zmax};
        for (const auto& tile : prior) {
            events.push_back(clamp(tile.z,0.,input.zmax));
            events.push_back(clamp(tile.top(),0.,input.zmax));
        }
        sort(events.begin(),events.end());
        events.erase(unique(events.begin(),events.end()),events.end());

        vector<vector<cavity_filter::Window>> covers;
        covers.reserve(prior.size());
        for (const auto& tile : prior) {
            auto& cover=covers.emplace_back(cavity_filter::inner_rectangles(tile.poly(),{tile.lo,tile.hi}));
            for (auto& rect : cover) rect=rect.intersect({{0.,0.},{width,depth}});
            erase_if(cover,[](auto rect){return rect.hi.x<=rect.lo.x || rect.hi.y<=rect.lo.y;});
        }

        struct Slice {
            cavity_filter::Window bounds;
            long double area;
            double bottom,top;
        };
        vector<Slice> slices;
        vector<long double> volumes;
        vector<int> parent,rank;
        auto add_node=[&](const Component& comp,double bottom,double top) {
            const int id=static_cast<int>(volumes.size());
            volumes.push_back(comp.area*(top-bottom));
            if (largest_remaining_cavity_shape_prune)
                slices.push_back({comp.bbox,comp.area,bottom,top});
            parent.push_back(id);
            rank.push_back(0);
            return id;
        };
        function<int(int)> find=[&](int x) {
            return parent[x]==x ? x : parent[x]=find(parent[x]);
        };
        auto unite=[&](int a,int b) {
            a=find(a); b=find(b);
            if (a==b) return;
            if (rank[a]<rank[b]) swap(a,b);
            parent[b]=a;
            volumes[a]+=volumes[b];
            if (rank[a]==rank[b]) ++rank[a];
        };

        vector<Component> previous;
        vector<int> previous_nodes;
        for (size_t slab=1;slab<events.size();++slab) {
            const double lo=events[slab-1],hi=events[slab];
            vector<cavity_filter::Window> blockers;
            for (size_t i=0;i<prior.size();++i)
                if (min(hi,prior[i].top())>max(lo,prior[i].z))
                    blockers.insert(blockers.end(),covers[i].begin(),covers[i].end());
            vector<double> xs{0.,width},ys{0.,depth};
            for (const auto& blocker : blockers) {
                xs.push_back(blocker.lo.x); xs.push_back(blocker.hi.x);
                ys.push_back(blocker.lo.y); ys.push_back(blocker.hi.y);
            }
            sort(xs.begin(),xs.end());
            sort(ys.begin(),ys.end());
            xs.erase(unique(xs.begin(),xs.end()),xs.end());
            ys.erase(unique(ys.begin(),ys.end()),ys.end());
            const int nx=static_cast<int>(xs.size())-1, ny=static_cast<int>(ys.size())-1;
            if (nx<=0 || ny<=0) continue;
            vector<char> blocked(static_cast<size_t>(nx*ny),0);
            for (const auto& blocker : blockers) {
                const int ix0=static_cast<int>(lower_bound(xs.begin(),xs.end(),blocker.lo.x)-xs.begin());
                const int ix1=static_cast<int>(lower_bound(xs.begin(),xs.end(),blocker.hi.x)-xs.begin());
                const int iy0=static_cast<int>(lower_bound(ys.begin(),ys.end(),blocker.lo.y)-ys.begin());
                const int iy1=static_cast<int>(lower_bound(ys.begin(),ys.end(),blocker.hi.y)-ys.begin());
                for (int iy=iy0;iy<iy1;++iy)
                    for (int ix=ix0;ix<ix1;++ix)
                        if (ix>=0 && ix<nx && iy>=0 && iy<ny)
                            blocked[static_cast<size_t>(iy*nx+ix)]=1;
            }
            vector<int> component(static_cast<size_t>(nx*ny),-1);
            vector<Component> current;
            vector<pair<int,int>> queue;
            const int dx[4]={1,-1,0,0},dy[4]={0,0,1,-1};
            for (int iy=0;iy<ny;++iy) for (int ix=0;ix<nx;++ix) {
                const int start=iy*nx+ix;
                if (blocked[start] || component[start]>=0) continue;
                const int id=static_cast<int>(current.size());
                current.push_back({});
                queue.clear();
                queue.emplace_back(ix,iy);
                component[start]=id;
                for (size_t head=0;head<queue.size();++head) {
                    const auto [x,y]=queue[head];
                    const cavity_filter::Window cell{{xs[x],ys[y]},{xs[x+1],ys[y+1]}};
                    current.back().cells.push_back(cell);
                    current.back().area+=static_cast<long double>(cell.hi.x-cell.lo.x)*(cell.hi.y-cell.lo.y);
                    for (int k=0;k<4;++k) {
                        const int nxcell=x+dx[k],nycell=y+dy[k];
                        if (nxcell<0 || nxcell>=nx || nycell<0 || nycell>=ny) continue;
                        const int next=nycell*nx+nxcell;
                        if (blocked[next] || component[next]>=0) continue;
                        component[next]=id;
                        queue.emplace_back(nxcell,nycell);
                    }
                }
                current.back().bbox=bbox_of(current.back().cells);
            }
            vector<int> nodes;
            for (const auto& comp : current)
                nodes.push_back(add_node(comp,lo,hi));
            for (size_t i=0;i<previous.size();++i) for (size_t j=0;j<current.size();++j) {
                if (!overlap(previous[i].bbox,current[j].bbox)) continue;
                bool touching=false;
                for (const auto& a : previous[i].cells) {
                    for (const auto& b : current[j].cells)
                        if (overlap(a,b)) {touching=true;break;}
                    if (touching) break;
                }
                if (touching) unite(previous_nodes[i],nodes[j]);
            }
            previous=move(current);
            previous_nodes=move(nodes);
        }

        long double largest=0;
        for (size_t i=0;i<volumes.size();++i)
            if (parent[i]==static_cast<int>(i)) largest=max(largest,volumes[i]);
        // The component volume is an upper bound under the inner-cover free
        // space model. If even that is smaller than the part, no placement can
        // exist in any cavity of this state.
        const double volume_guard=max(geometric_epsilon,1e-12*width*depth*input.zmax);
        if (largest+volume_guard<part_volume) {
            cavity_probe_volume_prunes.fetch_add(1,memory_order_relaxed);
            cavity_probe_prunes.fetch_add(1,memory_order_relaxed);
            return false;
        }
        if (largest_remaining_cavity_shape_prune) {
            const auto start=chrono::steady_clock::now();
            cavity_shape_checks.fetch_add(1,memory_order_relaxed);
            for (size_t i=0;i<slices.size();++i) find(static_cast<int>(i));
            const bool fits=any_of(shapes[type].begin(),shapes[type].end(),[&](const Form& form){
                constexpr double guard=cavity_filter::margin;
                const double volume=form.cavity_dimensions.area*form.height;
                struct HeightSpan { double bottom=0,top=-numeric_limits<double>::infinity(); };
                vector<HeightSpan> spans(slices.size());
                // A prismatic footprint has to fit within a cross section
                // at every height it occupies. Keep consecutive qualifying
                // slabs in the same cavity, ignoring XY shifts between them.
                for (size_t i=0;i<slices.size();++i) {
                    const auto& slice=slices[i];
                    const int root=parent[i];
                    if (volumes[root]+volume_guard<volume) continue;
                    if (slice.top-slice.bottom>2*guard &&
                        !cavity_shape::can_fit_section(form.cavity_dimensions,slice.bounds,slice.area))
                        continue;
                    auto& span=spans[root];
                    if (slice.bottom>span.top+guard) span.bottom=slice.bottom;
                    span.top=max(span.top,slice.top);
                    if ((!at_floor_only[type] || span.bottom<=guard) &&
                        span.top-span.bottom+2*guard>=form.height)
                        return true;
                }
                return false;
            });
            cavity_shape_ns.fetch_add(chrono::duration_cast<chrono::nanoseconds>(
                chrono::steady_clock::now()-start).count(),memory_order_relaxed);
            if (!fits) {
                cavity_shape_prunes.fetch_add(1,memory_order_relaxed);
                cavity_probe_prunes.fetch_add(1,memory_order_relaxed);
                return false;
            }
        }
        if (largest_remaining_cavity_exact_prune && is_box_type(type)) {
            const bool fits=box_fast_cavity_fits(type,prior);
            if (fits) {
                cavity_probe_fits.fetch_add(1,memory_order_relaxed);
                return true;
            }
            cavity_probe_prunes.fetch_add(1,memory_order_relaxed);
            return false;
        }
        if (largest_remaining_cavity_exact_prune) {
            ProfileScope exact_prune_profile(profile,ProfilePhase::cavity_exact_proof);
            using cavity_nofit::Result;
            const auto start=chrono::steady_clock::now();
            vector<cavity_nofit::Obstacle> obstacles;
            obstacles.reserve(prior.size());
            for (const auto& tile : prior) obstacles.push_back({&tile.poly(),tile.z,tile.top()});
            auto run_exact_proof=[&](cavity_nofit::Budget& proof_budget) {
                Result combined=Result::excluded;
                for (const auto& form : shapes[type]) {
                    const auto result=form.nofit_pieces
                        ? cavity_nofit::check(form.poly,*form.nofit_pieces,form.height,{{0,0},{width,depth}},
                                              input.zmax,obstacles,at_floor_only[type],proof_budget,
                                              form.nofit_inner_radius)
                        : Result::unresolved;
                    if (result==Result::possible) {combined=result;break;}
                    if (result==Result::unresolved) combined=result;
                    if (proof_budget.expired()) {combined=Result::unresolved;break;}
                }
                return combined;
            };

            cavity_exact_checks.fetch_add(1,memory_order_relaxed);
            record_exact_query_metric(type,prior);
            cavity_nofit::Budget budget{search_deadline};
            budget.stop=stop;
            budget.checkpoint_requested=checkpoint_requested;
            budget.backend=backend;
            budget.metrics_enabled=cavity_metrics;
            budget.line_localization_enabled=cavity_line_localization;
            budget.line_localization_cache_enabled=true;
            budget.source_prescreen_enabled=cavity_source_prescreen;
            budget.exact_cell_limit_exceeded=false;
            const Result combined=run_exact_proof(budget);
            cavity_exact_angles.fetch_add(budget.critical_angles,memory_order_relaxed);
            cavity_exact_projections.fetch_add(budget.projections,memory_order_relaxed);
            cavity_exact_core_exclusions.fetch_add(budget.core_exclusions,memory_order_relaxed);
            cavity_arrangements_started.fetch_add(budget.arrangements_started,memory_order_relaxed);
            cavity_arrangements_completed.fetch_add(budget.arrangements_completed,memory_order_relaxed);
            cavity_event_equations.fetch_add(budget.event_equations,memory_order_relaxed);
            const auto finish=chrono::steady_clock::now();
            const double duration_ms=chrono::duration<double,milli>(finish-start).count();
            cavity_exact_ns.fetch_add(chrono::duration_cast<chrono::nanoseconds>(
                finish-start).count(),memory_order_relaxed);
            const bool deadline_hit=finish>=search_deadline;
            record_exact_outcome_metric(combined,prior,duration_ms,deadline_hit,budget);
            if (combined==Result::unresolved) {
                cavity_exact_unresolved.fetch_add(1,memory_order_relaxed);
                if (deadline_hit)
                    cavity_exact_timeouts.fetch_add(1,memory_order_relaxed);

            }
            if (combined==Result::excluded) {
                cavity_exact_prunes.fetch_add(1,memory_order_relaxed);
                cavity_probe_prunes.fetch_add(1,memory_order_relaxed);
                return false;
            }
        }
        cavity_probe_fits.fetch_add(1,memory_order_relaxed);
        return true;
    }

    Json cavity_metrics_stats() const {
        CavityDiagnosticsData data;
        {
            lock_guard lock(cavity_diag_mutex);
            data=cavity_diag;
        }
        static constexpr array<const char*,9> duration_labels{
            "lt_5_ms","5_to_20_ms","20_to_50_ms","50_to_100_ms","100_to_149_ms",
            "149_to_200_ms","200_to_500_ms","500_to_1000_ms","ge_1000_ms"};
        static constexpr array<const char*,8> count_labels{
            "0","1_to_4","5_to_9","10_to_19","20_to_29","30_to_39","40_to_49","50_plus"};
        Json duration(Json::Object{});
        for (size_t i=0;i<duration_labels.size();++i)
            duration[duration_labels[i]]=static_cast<int64_t>(data.exact_duration_histogram[i]);
        Json depth_hist(Json::Object{});
        Json remaining_hist(Json::Object{});
        Json active_hist(Json::Object{});
        for (size_t i=0;i<count_labels.size();++i) {
            depth_hist[count_labels[i]]=static_cast<int64_t>(data.pruned_at_depth_histogram[i]);
            remaining_hist[count_labels[i]]=static_cast<int64_t>(data.pruned_remaining_part_count_histogram[i]);
            active_hist[count_labels[i]]=static_cast<int64_t>(data.active_solids_histogram[i]);
        }
        const double support_mean=data.support_line_samples ?
            static_cast<double>(data.support_lines_sum/data.support_line_samples) : 0.;
        const double active_mean=data.active_solids_samples ?
            static_cast<double>(data.active_solids_sum/data.active_solids_samples) : 0.;
        const double duplicate_rate=data.duplicate_stats_observed_queries ?
            static_cast<double>(data.exact_query_duplicates_approx)/
            static_cast<double>(data.duplicate_stats_observed_queries) : 0.;
        const double average_prior_size=data.cavity_pruned_states ?
            data.prior_size_sum/static_cast<double>(data.cavity_pruned_states) : 0.;
        Json outcomes(Json::Object{
            {"exact_check_calls",static_cast<int64_t>(data.exact_calls)},
            {"exact_check_excluded",static_cast<int64_t>(data.exact_excluded)},
            {"exact_check_possible",static_cast<int64_t>(data.exact_possible)},
            {"exact_check_unresolved",static_cast<int64_t>(data.exact_unresolved)},
            {"exact_check_timeouts",static_cast<int64_t>(data.exact_timeouts)},
            {"exact_check_deadline_exceeded",static_cast<int64_t>(data.exact_deadline_exceeded)},
            {"exact_check_incomplete_due_to_cell_limit",
             static_cast<int64_t>(data.exact_incomplete_cell_limit)},
            {"exact_check_worker_seconds",cavity_exact_ns.load(memory_order_relaxed)*1e-9}});
        Json duplicates(Json::Object{
            {"exact_query_total",static_cast<int64_t>(data.exact_query_total)},
            {"exact_query_unique_approx",static_cast<int64_t>(data.exact_query_unique_approx)},
            {"exact_query_duplicates_approx",static_cast<int64_t>(data.exact_query_duplicates_approx)},
            {"exact_duplicate_rate",duplicate_rate},
            {"duplicate_stats_policy","hash_approx_capped"},
            {"duplicate_stats_capacity",static_cast<int64_t>(cavity_duplicate_stats_capacity)},
            {"duplicate_stats_observed_queries",
             static_cast<int64_t>(data.duplicate_stats_observed_queries)},
            {"duplicate_stats_capped",data.duplicate_stats_capped},
            {"participates_in_correctness",false},
            {"approximation_note",
             "Canonical layout hash plus part type; hash collisions are possible. "
             "Unique accounting stops at the fixed capacity and is diagnostic only."}});
        Json subtree(Json::Object{
            {"cavity_pruned_states",static_cast<int64_t>(data.cavity_pruned_states)},
            {"pruned_at_depth_histogram",move(depth_hist)},
            {"pruned_remaining_part_count_histogram",move(remaining_hist)},
            {"pruned_total_remaining_quantity",
             static_cast<int64_t>(data.pruned_total_remaining_quantity)},
            {"average_prior_size_at_prune",average_prior_size},
            {"proxy_semantics",
             "State-level proxy only: counts rejected parent states and their remaining "
             "inventory. It is not the number of descendant search-tree nodes removed."}});
        Json support(Json::Object{
            {"support_lines_before_localization",static_cast<int64_t>(data.support_lines_before)},
            {"support_lines_after_localization",static_cast<int64_t>(data.support_lines_after)},
            {"support_localization_checks",static_cast<int64_t>(data.support_localization_checks)},
            {"support_localization_used",static_cast<int64_t>(data.support_localization_used)},
            {"support_localization_fallback",static_cast<int64_t>(data.support_localization_fallback)},
            {"support_lines_min",static_cast<int64_t>(data.support_line_samples ?
                data.support_lines_min : 0)},
            {"support_lines_mean",support_mean},
            {"support_lines_max",static_cast<int64_t>(data.support_lines_max)},
            {"active_solids_count_histogram",move(active_hist)},
            {"active_solids_count_min",static_cast<int64_t>(data.active_solids_samples ?
                data.active_solids_min : 0)},
            {"active_solids_count_mean",active_mean},
            {"active_solids_count_max",static_cast<int64_t>(data.active_solids_max)},
            {"yaw_projection_checks",static_cast<int64_t>(data.yaw_projection_checks)},
            {"support_localization_ms",data.support_localization_ms}});
        Json phases(Json::Object{
            {"exact_zero_angle_ms",data.exact_zero_angle_ms},
            {"exact_free_space_ms",data.exact_free_space_ms},
            {"support_line_generation_ms",data.support_line_generation_ms},
            {"source_prescreen_ms",data.source_prescreen_ms},
            {"critical_events_ms",data.critical_events_ms},
            {"at_angle_verification_ms",data.at_angle_verification_ms},
            {"core_exclusion_ms",data.core_exclusion_ms},
            {"z_projection_setup_ms",data.z_projection_setup_ms}});
        const double skipped_ratio=data.source_solids_before ?
            static_cast<double>(data.source_solids_skipped)/
            static_cast<double>(data.source_solids_before) : 0.;
        const double center_cells_mean=data.source_center_cells_samples ?
            static_cast<double>(data.source_center_cells_sum/
                                static_cast<long double>(data.source_center_cells_samples)) : 0.;
        Json fallback_reasons(Json::Object{
            {"disabled",static_cast<int64_t>(data.source_prescreen_fallback_disabled)},
            {"no_center_domain",
             static_cast<int64_t>(data.source_prescreen_fallback_no_center_domain)},
            {"budget_expired",
             static_cast<int64_t>(data.source_prescreen_fallback_budget_expired)},
            {"radius_invalid",
             static_cast<int64_t>(data.source_prescreen_fallback_radius_invalid)},
            {"no_reduction",
             static_cast<int64_t>(data.source_prescreen_fallback_no_reduction)},
            {"all_solids_skipped",
             static_cast<int64_t>(data.source_prescreen_fallback_all_solids_skipped)},
            {"exception_or_failure",
             static_cast<int64_t>(data.source_prescreen_fallback_exception_or_failure)}});
        Json source_prescreen(Json::Object{
            {"enabled",cavity_source_prescreen},
            {"checks",static_cast<int64_t>(data.source_prescreen_checks)},
            {"used",static_cast<int64_t>(data.source_prescreen_used)},
            {"fallback",static_cast<int64_t>(data.source_prescreen_fallback)},
            {"center_domain_available",
             static_cast<int64_t>(data.source_center_domain_available)},
            {"center_domain_incomplete_cell_limit",
             static_cast<int64_t>(data.source_center_domain_incomplete_cell_limit)},
            {"center_domain_incomplete_budget",
             static_cast<int64_t>(data.source_center_domain_incomplete_budget)},
            {"center_cells_total",
             static_cast<int64_t>(data.source_center_cells_total)},
            {"center_cells_min",static_cast<int64_t>(
                data.source_center_cells_samples ? data.source_center_cells_min : 0)},
            {"center_cells_mean",center_cells_mean},
            {"center_cells_max",static_cast<int64_t>(data.source_center_cells_max)},
            {"solids_before",static_cast<int64_t>(data.source_solids_before)},
            {"solids_after",static_cast<int64_t>(data.source_solids_after)},
            {"solids_skipped",static_cast<int64_t>(data.source_solids_skipped)},
            {"support_line_generation_ms",data.support_line_generation_ms},
            {"source_prescreen_ms",data.source_prescreen_ms},
            {"prescreen_before_free_space",
             static_cast<int64_t>(data.source_prescreen_before_free_space)},
            {"skipped_ratio",skipped_ratio},
            {"fallback_reasons",move(fallback_reasons)}});
        return Json::Object{
            {"enabled",cavity_metrics},
            {"exact_outcomes",move(outcomes)},
            {"exact_duration_ms_histogram",move(duration)},
            {"duplicate_queries",move(duplicates)},
            {"subtree_proxy",move(subtree)},
            {"support_lines",move(support)},
            {"source_prescreen",move(source_prescreen)},
            {"phase_timing_ms",move(phases)}};
    }

    Json cavity_prune_stats() const {
        return Json::Object{{"enabled",largest_remaining_cavity_prune},
            {"shape_enabled",largest_remaining_cavity_shape_prune},
            {"shape_method",largest_remaining_cavity_shape_prune ? "section_dimensions" : "disabled"},
            {"exact_enabled",largest_remaining_cavity_exact_prune},
            {"checks",static_cast<int64_t>(cavity_probe_checks.load(memory_order_relaxed))},
            {"fits",static_cast<int64_t>(cavity_probe_fits.load(memory_order_relaxed))},
            {"prunes",static_cast<int64_t>(cavity_probe_prunes.load(memory_order_relaxed))},
            {"cavity_volume_prunes",static_cast<int64_t>(cavity_probe_volume_prunes.load(memory_order_relaxed))},
            {"cavity_shape_checks",static_cast<int64_t>(cavity_shape_checks.load(memory_order_relaxed))},
            {"cavity_shape_prunes",static_cast<int64_t>(cavity_shape_prunes.load(memory_order_relaxed))},
            {"cavity_shape_worker_seconds",cavity_shape_ns.load(memory_order_relaxed)*1e-9},
            {"cavity_exact_checks",static_cast<int64_t>(cavity_exact_checks.load(memory_order_relaxed))},
            {"cavity_exact_prunes",static_cast<int64_t>(cavity_exact_prunes.load(memory_order_relaxed))},
            {"cavity_exact_unresolved",static_cast<int64_t>(cavity_exact_unresolved.load(memory_order_relaxed))},
            {"box_fast_checks",static_cast<int64_t>(cavity_box_fast_checks.load(memory_order_relaxed))},
            {"box_fast_prunes",static_cast<int64_t>(cavity_box_fast_prunes.load(memory_order_relaxed))},
            {"box_fast_possible",static_cast<int64_t>(cavity_box_fast_possible.load(memory_order_relaxed))},
            {"box_fast_worker_seconds",cavity_box_fast_ns.load(memory_order_relaxed)*1e-9},
            {"cavity_exact_critical_angles",static_cast<int64_t>(cavity_exact_angles.load(memory_order_relaxed))},
            {"cavity_exact_projections",static_cast<int64_t>(cavity_exact_projections.load(memory_order_relaxed))},
            {"cavity_exact_core_exclusions",static_cast<int64_t>(cavity_exact_core_exclusions.load(memory_order_relaxed))},
            {"cavity_exact_arrangements_started",static_cast<int64_t>(cavity_arrangements_started.load(memory_order_relaxed))},
            {"cavity_exact_arrangements_completed",static_cast<int64_t>(cavity_arrangements_completed.load(memory_order_relaxed))},
            {"cavity_exact_event_equations",static_cast<int64_t>(cavity_event_equations.load(memory_order_relaxed))},
            {"cavity_exact_timeouts",static_cast<int64_t>(cavity_exact_timeouts.load(memory_order_relaxed))},
            {"cavity_exact_worker_seconds",cavity_exact_ns.load(memory_order_relaxed)*1e-9},
            {"cavity_metrics",cavity_metrics_stats()}};
    }

    Json box_aabb_lookahead_stats() const {
        const uint64_t checks=box_aabb_lookahead_checks.load(memory_order_relaxed);
        const uint64_t prunes=box_aabb_lookahead_prunes.load(memory_order_relaxed);
        return Json::Object{
            {"enabled",box_aabb_lookahead_prune},
            {"policy","largest_remaining_box_by_total_volume_against_inner_rectangle_covers"},
            {"support_requirement","ignored_by_lookahead"},
            {"horizon_remaining_units",static_cast<int64_t>(box_aabb_lookahead_horizon)},
            {"deferred_by_horizon",static_cast<int64_t>(box_aabb_lookahead_deferred.load(memory_order_relaxed))},
            {"checks",static_cast<int64_t>(checks)},
            {"type_checks",static_cast<int64_t>(box_aabb_lookahead_type_checks.load(memory_order_relaxed))},
            {"fits",static_cast<int64_t>(box_aabb_lookahead_fits.load(memory_order_relaxed))},
            {"prunes",static_cast<int64_t>(prunes)},
            {"worker_seconds",box_aabb_lookahead_ns.load(memory_order_relaxed)*1e-9},
            {"fits_plus_prunes_match_checks",checks==box_aabb_lookahead_fits.load(memory_order_relaxed)+prunes}};
    }

    Json candidate_reuse_stats() const {
        return Json::Object{
            {"enabled",candidate_reuse_probe},
            {"queries",static_cast<int64_t>(candidate_reuse_queries.load(memory_order_relaxed))},
            {"tested",static_cast<int64_t>(candidate_reuse_tested.load(memory_order_relaxed))},
            {"kept",static_cast<int64_t>(candidate_reuse_kept.load(memory_order_relaxed))},
            {"generation_skips",static_cast<int64_t>(candidate_reuse_skips.load(memory_order_relaxed))},
            {"cached_tiles",static_cast<int64_t>(candidate_reuse_cached.load(memory_order_relaxed))},
            {"bucket_hits",static_cast<int64_t>(candidate_reuse_bucket_hits.load(memory_order_relaxed))},
            {"near_rejects",static_cast<int64_t>(candidate_reuse_near_rejects.load(memory_order_relaxed))},
            {"dependency_rejects",static_cast<int64_t>(candidate_reuse_dependency_rejects.load(memory_order_relaxed))},
            {"fit_rejects",static_cast<int64_t>(candidate_reuse_fit_rejects.load(memory_order_relaxed))},
            {"add_calls",static_cast<int64_t>(candidate_reuse_add_calls.load(memory_order_relaxed))},
            {"add_stored",static_cast<int64_t>(candidate_reuse_add_stored.load(memory_order_relaxed))},
            {"add_no_deps",static_cast<int64_t>(candidate_reuse_add_no_deps.load(memory_order_relaxed))},
            {"bucket_lookups",static_cast<int64_t>(candidate_reuse_bucket_lookups.load(memory_order_relaxed))},
            {"worker_seconds",candidate_reuse_ns.load(memory_order_relaxed)*1e-9}};
    }

    bool cavity_allows_layout(const Layout& layout,chrono::steady_clock::time_point deadline,
                              const atomic<bool>* stop=nullptr,const atomic<bool>* checkpoint_requested=nullptr,
                              WorkerProfile* profile=nullptr) const {
        ProfileScope gate_profile(profile,ProfilePhase::cavity_layout_gate);
        const size_t type=largest_remaining_type(layout);
        if (type>=shapes.size()) return true;
        // The old target selection is by a single physical part volume. A
        // quantity-4 box can be the real binding constraint even when another
        // single box is individually larger, so preflight the largest remaining
        // box by total volume as well. This is a necessary condition and is
        // cheap for axis-aligned boxes.
        if (largest_remaining_cavity_exact_prune) {
            const size_t critical_box=largest_remaining_box_type(layout);
            if (critical_box<input.parts.size() && critical_box!=type &&
                !box_fast_cavity_fits(critical_box,layout)) {
                cavity_probe_prunes.fetch_add(1,memory_order_relaxed);
                return false;
            }
        }
        return has_geometric_cavity_room(type,layout,deadline,stop,checkpoint_requested,nullptr,profile);
    }

    vector<array<double,4>> tile_lookahead_rectangles(const Tile& tile) const {
        // Use exact axis-aligned rectangles for boxes. For other prisms compute
        // an inner rectangle cover directly in world axes. Every cover rectangle
        // is contained in the real solid material (holes stay open), so the
        // resulting origin-space free set is an over-approximation of the true
        // free set. If even this relaxed test has no placement, the real
        // geometry cannot have one either.
        if (is_box_type(tile.type))
            return {{{tile.lo.x,tile.lo.y,tile.hi.x,tile.hi.y}}};
        const Poly* key=tile.geometry.get();
        {
            lock_guard lock(box_lookahead_cover_cache_mutex);
            auto found=box_lookahead_cover_cache.find(key);
            if (found!=box_lookahead_cover_cache.end()) return found->second.rectangles;
        }
        auto world=cavity_filter::inner_rectangles(tile.poly(),{tile.lo,tile.hi});
        vector<array<double,4>> result;
        result.reserve(world.size());
        for (const auto& rect : world) {
            if (rect.hi.x-rect.lo.x<=2*cavity_filter::margin ||
                rect.hi.y-rect.lo.y<=2*cavity_filter::margin) continue;
            result.push_back({rect.lo.x,rect.lo.y,rect.hi.x,rect.hi.y});
        }
        {
            lock_guard lock(box_lookahead_cover_cache_mutex);
            if (box_lookahead_cover_cache.size()<box_lookahead_cover_cache_capacity)
                box_lookahead_cover_cache.emplace(key,BoxLookaheadCoverCacheEntry{tile.geometry,result});
        }
        return result;
    }

    struct AabbLookaheadObstacle {
        array<double,4> rect;
        double z=0,top=0;
    };

    bool aabb_origin_is_free_for_box(const vector<AabbLookaheadObstacle>& obstacles,
                                     double z,double w,double d,double h) const {
        const double xmax=width-w,ymax=depth-d;
        if (xmax < -geometric_epsilon || ymax < -geometric_epsilon || !height_ok(z+h)) return false;
        // A box origin (x,y) collides with an AABB obstacle [ax0,ax1]x[ay0,ay1]
        // exactly when x is in the open interval (ax0-w, ax1) and y is in the
        // open interval (ay0-d, ay1). Touching an obstacle boundary is allowed.
        vector<array<double,4>> forbidden;
        forbidden.reserve(obstacles.size());
        for (const auto& obstacle : obstacles) {
            if (min(z+h,obstacle.top)-max(z,obstacle.z)<=geometric_epsilon) continue;
            const auto& cover=obstacle.rect;
            forbidden.push_back({cover[0]-w,cover[1]-d,cover[2],cover[3]});
        }
        if (forbidden.empty()) return true;
        auto closed_y_interval_covered=[&](const vector<pair<double,double>>& intervals) {
            // True only when [0,ymax] is certainly contained in the union of
            // the open intervals. The strict comparisons keep this predicate
            // conservative: uncertainty falls through as "free".
            double reach=-numeric_limits<double>::infinity();
            for (const auto& [a,b] : intervals)
                if (a < -1e-12 && b > 1e-12) reach=max(reach,b);
            if (!isfinite(reach)) return false;
            if (reach > ymax+1e-12) return true;
            bool changed=true;
            while (changed) {
                changed=false;
                for (const auto& [a,b] : intervals) {
                    if (a < reach-1e-12 && b > reach+1e-12) {
                        reach=max(reach,b);
                        changed=true;
                    }
                }
                if (reach > ymax+1e-12) return true;
            }
            return false;
        };
        auto x_has_free_y=[&](double x) {
            vector<pair<double,double>> intervals;
            intervals.reserve(forbidden.size());
            for (const auto& r : forbidden)
                if (x > r[0]+1e-12 && x < r[2]-1e-12)
                    intervals.emplace_back(r[1],r[3]);
            return !closed_y_interval_covered(intervals);
        };
        vector<double> xs{0.0,xmax};
        for (const auto& r : forbidden) {
            if (r[0] > 0.0 && r[0] < xmax) xs.push_back(r[0]);
            if (r[2] > 0.0 && r[2] < xmax) xs.push_back(r[2]);
        }
        sort(xs.begin(),xs.end());
        xs.erase(unique(xs.begin(),xs.end(),[](double a,double b) {
            return abs(a-b)<=1e-12;
        }),xs.end());
        for (size_t i=0;i+1<xs.size();++i) {
            if (xs[i+1]-xs[i]<=1e-12) continue;
            if (x_has_free_y((xs[i]+xs[i+1])*0.5)) return true;
        }
        for (double x : xs) if (x_has_free_y(x)) return true;
        return false;
    }

    bool box_type_has_aabb_placement(size_t type,const Layout& prior) const {
        if (type>=shapes.size() || shapes[type].empty()) return true;
        vector<double> levels{0.0};
        levels.reserve(prior.size()+1);
        for (const auto& placed : prior) levels.push_back(placed.top());
        sort(levels.begin(),levels.end());
        levels.erase(unique(levels.begin(),levels.end(),[](double a,double b) {
            return abs(a-b)<=geometric_epsilon;
        }),levels.end());
        vector<AabbLookaheadObstacle> obstacles;
        obstacles.reserve(prior.size()*4);
        for (const auto& placed : prior) {
            for (const auto& cover : tile_lookahead_rectangles(placed))
                obstacles.push_back({cover,placed.z,placed.top()});
        }
        for (const auto& form : shapes[type]) {
            if (!height_ok(form.height)) continue;
            double lo_x=form.poly.outer.front().x,hi_x=lo_x;
            double lo_y=form.poly.outer.front().y,hi_y=lo_y;
            for (Vec2 q : form.poly.outer) {
                lo_x=min(lo_x,q.x); hi_x=max(hi_x,q.x);
                lo_y=min(lo_y,q.y); hi_y=max(hi_y,q.y);
            }
            const double w0=hi_x-lo_x,d0=hi_y-lo_y;
            if (!(w0>geometric_epsilon) || !(d0>geometric_epsilon)) continue;
            for (int yaw=0;yaw<2;++yaw) {
                const double w=yaw ? d0 : w0;
                const double d=yaw ? w0 : d0;
                for (double z : levels) {
                    if (z<-geometric_epsilon || !height_ok(z+form.height)) continue;
                    if (aabb_origin_is_free_for_box(obstacles,z,w,d,form.height)) return true;
                }
            }
        }
        return false;
    }

    // Exact axis-aligned candidate poses for a box target.  Candidate origins
    // are generated from the boundaries of conservative inner-rectangle covers
    // of the fixed solids, then every emitted tile is checked with the exact
    // fitted outline via fits().  This is the fallback when the relaxed AABB
    // test passes but contact-derived generation finds no legal pose.
    vector<Tile> box_type_aabb_placements(size_t type,const Layout& prior,
                                          size_t limit=64) const {
        vector<Tile> out;
        if(type>=shapes.size()||shapes[type].empty()||limit==0) return out;
        struct Cover {array<double,4> rect;double z,top;};
        vector<Cover> covers;
        for(const auto& tile:prior)
            for(const auto& rect:tile_lookahead_rectangles(tile))
                covers.push_back({rect,tile.z,tile.top()});
        for(size_t fi=0;fi<shapes[type].size()&&out.size()<limit;++fi) {
            const auto& form=shapes[type][fi];
            if(!height_ok(form.height)) continue;
            double lox=form.poly.outer.front().x,hix=lox;
            double loy=form.poly.outer.front().y,hiy=loy;
            for(const Vec2 p:form.poly.outer) {
                lox=min(lox,p.x);hix=max(hix,p.x);
                loy=min(loy,p.y);hiy=max(hiy,p.y);
            }
            const double base_w=hix-lox,base_d=hiy-loy;
            for(int yaw=0;yaw<2;++yaw) {
                const double w=yaw?base_d:base_w,d=yaw?base_w:base_d;
                if(w<=geometric_epsilon||d<=geometric_epsilon||
                   w>width+geometric_epsilon||d>depth+geometric_epsilon) continue;
                const double c=yaw?0.:1.,s=yaw?1.:0.;
                const Poly rotated=rotate(form.poly,c,s);
                double rlox=rotated.outer.front().x,rhix=rlox;
                double rloy=rotated.outer.front().y,rhiy=rloy;
                for(const Vec2 p:rotated.outer) {
                    rlox=min(rlox,p.x);rhix=max(rhix,p.x);
                    rloy=min(rloy,p.y);rhiy=max(rhiy,p.y);
                }
                vector<double> zs{0.};
                for(const auto& cover:covers)
                    for(const double z:{cover.z,cover.top,
                                        cover.z-form.height,cover.top-form.height})
                        if(z>=-geometric_epsilon&&z+form.height<=input.zmax+geometric_epsilon)
                            zs.push_back(clamp(z,0.,max(0.,input.zmax-form.height)));
                sort(zs.begin(),zs.end());
                zs.erase(unique(zs.begin(),zs.end(),[](double a,double b){
                    return abs(a-b)<=geometric_epsilon;}),zs.end());
                for(const double z:zs) {
                    vector<const Cover*> active;
                    for(const auto& cover:covers)
                        if(min(z+form.height,cover.top)-max(z,cover.z)>geometric_epsilon)
                            active.push_back(&cover);
                    set<double> xs{0.,max(0.,width-w)},ys{0.,max(0.,depth-d)};
                    for(const auto* cover:active) {
                        const auto& b=cover->rect;
                        for(const double v:{b[0]-w,b[2],b[0],b[2]-w})
                            if(v>=-geometric_epsilon&&v<=width-w+geometric_epsilon)
                                xs.insert(clamp(v,0.,max(0.,width-w)));
                        for(const double v:{b[1]-d,b[3],b[1],b[3]-d})
                            if(v>=-geometric_epsilon&&v<=depth-d+geometric_epsilon)
                                ys.insert(clamp(v,0.,max(0.,depth-d)));
                    }
                    // Exact obstacle bounding-box edges are a second candidate
                    // source.  Inner rectangles are used for blocking so they
                    // remain conservative; this source recovers positions that
                    // were only exposed by a real contour boundary.
                    for(const auto& placed:prior) {
                        for(const double v:{placed.lo.x-w,placed.hi.x,placed.lo.x,placed.hi.x-w})
                            if(v>=-geometric_epsilon&&v<=width-w+geometric_epsilon)
                                xs.insert(clamp(v,0.,max(0.,width-w)));
                        for(const double v:{placed.lo.y-d,placed.hi.y,placed.lo.y,placed.hi.y-d})
                            if(v>=-geometric_epsilon&&v<=depth-d+geometric_epsilon)
                                ys.insert(clamp(v,0.,max(0.,depth-d)));
                    }
                    for(const double x:xs) for(const double y:ys) {
                        bool blocked=false;
                        for(const auto* cover:active) {
                            const auto& b=cover->rect;
                            if(min(x+w,b[2])-max(x,b[0])>geometric_epsilon&&
                               min(y+d,b[3])-max(y,b[1])>geometric_epsilon) {
                                blocked=true;break;
                            }
                        }
                        if(blocked) continue;
                        Poly world=translate_poly(rotated,{x-rlox,y-rloy});
                        const Vec2 origin{x-rlox,y-rloy};
                        Tile tile(type,move(world),z,form.height);
                        tile.exact_key=make_shared<const HashedTileKey>(tile_key(tile,tile.poly()));
                        tile.has_profile_pose=true;
                        tile.profile_form_index=fi;
                        tile.profile_c=c;tile.profile_s=s;tile.profile_origin=origin;
                        if(!fits(tile,prior,true,nullptr,nullptr,true)) continue;
                        out.push_back(move(tile));
                        if(out.size()>=limit) return out;
                    }
                }
            }
        }
        stable_sort(out.begin(),out.end(),[](const Tile& a,const Tile& b){
            if(abs(a.z-b.z)>geometric_epsilon) return a.z<b.z;
            if(abs(a.lo.y-b.lo.y)>geometric_epsilon) return a.lo.y<b.lo.y;
            if(abs(a.lo.x-b.lo.x)>geometric_epsilon) return a.lo.x<b.lo.x;
            return tile_pose_version(a)<tile_pose_version(b);
        });
        return out;
    }

    size_t largest_remaining_box_type(const Layout& layout) const {
        vector<int> remaining(input.parts.size());
        for (size_t type=0;type<remaining.size();++type) remaining[type]=input.parts[type].quantity;
        for (const auto& tile : layout) if (tile.type<remaining.size()) --remaining[tile.type];
        size_t best=input.parts.size();
        double best_total_volume=-1.0;
        for (size_t type=0;type<remaining.size();++type) {
            if (remaining[type]<=0 || !is_box_type(type)) continue;
            const double volume=type<part_volumes_mm3.size() ? part_volumes_mm3[type] : 0.0;
            const double total=volume*static_cast<double>(remaining[type]);
            if (total>best_total_volume) {
                best_total_volume=total;
                best=type;
            }
        }
        return best;
    }

    size_t remaining_units_before_type(const Layout& layout,size_t target) const {
        vector<int> remaining(input.parts.size());
        for (size_t type=0;type<remaining.size();++type) remaining[type]=input.parts[type].quantity;
        for (const auto& tile : layout) if (tile.type<remaining.size()) --remaining[tile.type];
        size_t before=0;
        for (size_t slot : lazy_type_order) {
            if (slot>=remaining.size()) continue;
            if (slot==target) return before;
            if (remaining[slot]>0) before+=static_cast<size_t>(remaining[slot]);
        }
        return numeric_limits<size_t>::max();
    }

    bool box_aabb_lookahead_allows_layout(const Layout& layout) const {
        if (!box_aabb_lookahead_prune) return true;
        const size_t type=largest_remaining_box_type(layout);
        if (type<input.parts.size() && !lazy_type_order.empty() &&
            remaining_units_before_type(layout,type)>box_aabb_lookahead_horizon) {
            box_aabb_lookahead_deferred.fetch_add(1,memory_order_relaxed);
            return true;
        }
        const auto start=chrono::steady_clock::now();
        box_aabb_lookahead_checks.fetch_add(1,memory_order_relaxed);
        bool fits=true;
        if (type<input.parts.size()) {
            box_aabb_lookahead_type_checks.fetch_add(1,memory_order_relaxed);
            fits=box_type_has_aabb_placement(type,layout);
        }
        if (fits) box_aabb_lookahead_fits.fetch_add(1,memory_order_relaxed);
        else box_aabb_lookahead_prunes.fetch_add(1,memory_order_relaxed);
        const auto elapsed=chrono::duration_cast<chrono::nanoseconds>(
            chrono::steady_clock::now()-start).count();
        box_aabb_lookahead_ns.fetch_add(static_cast<uint64_t>(max<int64_t>(0,elapsed)),
                                        memory_order_relaxed);
        return fits;
    }

    bool height_ok(double top) const {
        return strict_limit ? top<input.zmax-geometric_epsilon : top<=input.zmax+geometric_epsilon;
    }

    Key key(const Layout& boxes) const {
        return layout_key(boxes,width,depth,symmetry,square.corner_guide || square.adjacent_wall_band);
    }

    bool avoids_square_layer(size_t type, const Poly& footprint, double height) const {
        if (square.side<=0 || square.members[type]) return false;
        if (poly_area_abs(footprint)>width*depth-square.side*square.side+geometric_epsilon) return true;
        const auto& shape=input.parts[type].versions.front().shape;
        if (shape.kind!=ShapeDef::Kind::Box) return false;
        Vec3 box=shape.base_box_size;
        array<double,3> sides{box.x,box.y,box.z};
        auto vertical=find(sides.begin(),sides.end(),height);
        if (vertical==sides.end()) return false;
        *vertical=numeric_limits<double>::infinity();
        const double radius=*min_element(sides.begin(),sides.end())*.5;
        // A contained disk's centre must fall inside every possible position of
        // the axis-aligned square if both clear strips are thinner than its radius.
        // At equality the centre can touch a corner of the square, but the
        // positive-radius disk still overlaps it with positive area.
        return radius>=max(width,depth)-square.side;
    }

    // An uncovered straight segment on a fully tiled square boundary must
    // be filled by whole edges of remaining pieces. The sums also allow
    // repeated use of any input edge, so the check only proves impossibility.
    static vector<double> edge_sums(vector<double> lengths, size_t count, double side) {
        auto unique_lengths=[](vector<double>& values) {
            sort(values.begin(),values.end());
            values.erase(unique(values.begin(),values.end(),[](double a,double b) {
                return abs(a-b)<geometric_epsilon;
            }),values.end());
        };
        unique_lengths(lengths);
        vector<double> sums{0};
        for (size_t i=0; i<count; ++i) {
            vector<double> next=sums;
            for (double sum : sums) for (double edge : lengths)
                if (sum+edge<=side+geometric_epsilon) next.push_back(sum+edge);
            unique_lengths(next);
            if (next==sums) break;
            if (next.size()>10000) return {};
            sums=move(next);
        }
        return sums;
    }

    bool can_finish_square_edges(const Tile& tile, const Layout& prior) const {
        if (square.allowed_edge_sums.empty()) return true;
        double tolerance=(quantity+1)*geometric_epsilon;
        auto fillable=[&](double gap) {
            if (gap<tolerance) return true;
            auto p=lower_bound(square.allowed_edge_sums.begin(),square.allowed_edge_sums.end(),gap-tolerance);
            return p!=square.allowed_edge_sums.end() && *p<=gap+tolerance;
        };
        array<vector<pair<double,double>>,4> covered;
        auto read=[&](const Tile& p) {
            const auto& q=p.poly().outer;
            for (size_t i=0;i<q.size();++i) {
                Vec2 a=q[i]-square.origin,b=q[(i+1)%q.size()]-square.origin;
                for (int axis=0;axis<2;++axis) {
                    double av=axis?a.y:a.x,bv=axis?b.y:b.x;
                    for (int far=0;far<2;++far) {
                        double edge=far?square.side:0;
                        if (abs(av-edge)>geometric_epsilon || abs(bv-edge)>geometric_epsilon) continue;
                        double u=axis?a.x:a.y,v=axis?b.x:b.y;
                        covered[axis*2+far].emplace_back(min(u,v),max(u,v));
                    }
                }
            }
        };
        read(tile);
        for (const auto& p : prior) if (square.members[p.type]) read(p);
        for (auto& lane : covered) {
            sort(lane.begin(),lane.end());
            double end=0;
            for (auto [lo,hi] : lane) {
                if (!fillable(lo-end)) return false;
                end=max(end,hi);
            }
            if (!fillable(square.side-end)) return false;
        }
        return true;
    }

    bool fits_square_group(const Tile& tile, const Layout& prior) const {
        if (square.side<=0) return true;
        auto vertically_overlaps=[&](const Tile& other) {
            return min(tile.top(),other.top())-max(tile.z,other.z)>geometric_epsilon;
        };
        if (!square.members[tile.type]) {
            if (!avoids_square_layer(tile.type,tile.poly(),tile.height)) return true;
            return none_of(prior.begin(),prior.end(),[&](const Tile& placed) {
                return square.members[placed.type] && vertically_overlaps(placed);
            });
        }
        Vec2 lo=tile.poly().outer.front(), hi=lo;
        auto grow=[&](const Poly& p) {
            for (Vec2 q : p.outer) {
                lo.x=min(lo.x,q.x); hi.x=max(hi.x,q.x);
                lo.y=min(lo.y,q.y); hi.y=max(hi.y,q.y);
            }
        };
        grow(tile.poly());
        if ((square.corner_guide || square.wall_band) &&
            (lo.x<square.origin.x-geometric_epsilon || lo.y<square.origin.y-geometric_epsilon ||
             hi.x>square.origin.x+square.side+geometric_epsilon ||
             hi.y>square.origin.y+square.side+geometric_epsilon)) return false;
        for (const auto& placed : prior) {
            if (square.members[placed.type]) {
                if (abs(tile.z-placed.z)>geometric_epsilon) return false;
                grow(placed.poly());
            } else if (vertically_overlaps(placed) && avoids_square_layer(placed.type,placed.poly(),placed.height)) {
                return false;
            }
        }
        return hi.x-lo.x<=square.side+geometric_epsilon && hi.y-lo.y<=square.side+geometric_epsilon &&
               can_finish_square_edges(tile,prior);
    }

    static Poly rotate(const Poly& poly, double c, double s) {
        return rotate_poly(poly,c,s);
    }

    vector<SideFace> anchor_faces(const Poly& poly, bool fitted=false) const {
        auto faces=fitted ?
            contact_bands::fitted_faces(poly,nominal_three_contacts ? .35 : min(.35,contact_tol*.175))
            : build_side_faces(poly);
        if (max_anchor_faces && faces.size()>max_anchor_faces) {
            stable_sort(faces.begin(),faces.end(),[](const SideFace& a,const SideFace& b) {
                return len2(a.b-a.a)>len2(b.b-b.a);
            });
            faces.resize(max_anchor_faces);
        }
        return faces;
    }

    // Build candidate-generation side anchors from parsed line features.
    // Arc/circle features are deliberately excluded here: they are consumed by
    // the typed contact equations in feature_contact_primitives().  Expanding
    // them into tangent SideFaces is exactly the approximation this backend
    // removes.
    vector<SideFace> feature_anchor_faces(const Form& form,bool fitted=false) const {
        if (!use_contour_features || !form.contour_features)
            return anchor_faces(form.poly,fitted);
        {
            lock_guard lock(contour_anchor_cache_mutex);
            auto found=contour_anchor_cache.find(&form);
            if (found!=contour_anchor_cache.end()) {
                contour_anchor_cache_hits.fetch_add(1,memory_order_relaxed);
                return found->second;
            }
        }
        const Poly& poly=form.poly;
        vector<SideFace> faces;
        const double probe_eps=max(1e-6,min(1e-3,min(width,depth)*1e-6));
        auto outward_normal=[&](Vec2 q,Vec2 candidate) {
            Vec2 a=q+candidate*probe_eps;
            Vec2 b=q-candidate*probe_eps;
            const bool outside_a=point_in_poly(a,poly,1e-6)<0;
            const bool outside_b=point_in_poly(b,poly,1e-6)<0;
            if (outside_b && !outside_a) return candidate*-1.0;
            return candidate;
        };
        auto add_face=[&](Vec2 a,Vec2 b,Vec2 normal,double feature_length) {
            double length=len2(b-a);
            if (length<contour_anchor_min_length_mm) return;
            double normal_length=len2(normal);
            if (normal_length<=geometric_epsilon) return;
            normal=normal/normal_length;
            normal=outward_normal((a+b)*.5,normal);
            faces.push_back({normal,a,b,dot2(normal,a),0.0});
            (void)feature_length;
        };
        auto process_feature=[&](const ContourFeature& f) {
            if (!f.candidate_anchor) return;
            if (f.kind==ContourFeature::Kind::Line) {
                add_face(f.p0,f.p1,perp_right(f.p1-f.p0),f.length_mm);
            } else if (f.kind==ContourFeature::Kind::Polyline) {
                for (size_t i=1;i<f.points.size();++i) {
                    Vec2 a=f.points[i-1],b=f.points[i];
                    double length=dist2(a,b);
                    add_face(a,b,perp_right(b-a),length);
                }
            }
            // Arc/circle features are consumed directly by the typed
            // contact backend below.  They must not be expanded into tangent
            // SideFaces here: doing that was the yaw explosion this backend
            // rewrite removes.
        };
        for (const auto& f : form.contour_features->outer) process_feature(f);
        for (const auto& hole : form.contour_features->holes)
            for (const auto& f : hole) process_feature(f);
        // Features are authoritative even if they contain only arcs/circles
        // for this form.  Falling back to raw polygon edges would silently
        // recreate the removed chord/tangent approximation.
        if (faces.empty() && !form.contour_features->present) return anchor_faces(form.poly,fitted);
        contour_anchor_face_builds.fetch_add(1,memory_order_relaxed);
        contour_anchor_faces_emitted.fetch_add(faces.size(),memory_order_relaxed);
        if (max_anchor_faces && faces.size()>max_anchor_faces) {
            stable_sort(faces.begin(),faces.end(),[](const SideFace& a,const SideFace& b) {
                return len2(a.b-a.a)>len2(b.b-b.a);
            });
            faces.resize(max_anchor_faces);
        }
        {
            lock_guard lock(contour_anchor_cache_mutex);
            if (contour_anchor_cache.size()>=4096) contour_anchor_cache.clear();
            contour_anchor_cache.emplace(&form,faces);
        }
        return faces;
    }

    shared_ptr<const FeatureContactSet> feature_contact_primitives(const Form& form) const {
        if (!use_contour_features || !form.contour_features) return {};
        {
            lock_guard lock(contour_contact_cache_mutex);
            auto found=contour_contact_cache.find(&form);
            if (found!=contour_contact_cache.end()) return found->second;
        }
        const Poly& poly=form.poly;
        auto set=make_shared<FeatureContactSet>();
        const double probe_eps=max(1e-5,min(0.5,min(width,depth)*1e-5+1e-6));
        auto outward_normal=[&](Vec2 q,Vec2 candidate) {
            Vec2 a=q+candidate*probe_eps;
            Vec2 b=q-candidate*probe_eps;
            const bool outside_a=point_in_poly(a,poly,1e-6)<0;
            const bool outside_b=point_in_poly(b,poly,1e-6)<0;
            if (outside_b && !outside_a) return candidate*-1.0;
            return candidate;
        };
        auto radial_side=[&](const ContourFeature& f,double sweep) {
            int plus_out=0,minus_out=0;
            const double radial_probe=max(1e-4,min(0.5,0.5*f.max_error_mm+1e-4));
            for (double t : {0.2,0.5,0.8}) {
                const double angle=f.start_angle_deg*PI/180.0+sweep*t;
                const Vec2 radial{cos(angle),sin(angle)};
                const Vec2 q=f.center+radial*f.radius;
                const bool plus=point_in_poly(q+radial*radial_probe,poly,1e-6)<0;
                const bool minus=point_in_poly(q-radial*radial_probe,poly,1e-6)<0;
                if (plus&&!minus) ++plus_out;
                else if (minus&&!plus) ++minus_out;
            }
            if (plus_out>minus_out) return 1;
            if (minus_out>plus_out) return -1;
            // Degenerate predicate (for example a fitted arc that is several
            // millimetres from the exact contour).  Traversal orientation is
            // the least surprising fallback, and exact collision remains the
            // final authority.
            return f.ccw ? 1 : -1;
        };
        auto add_line=[&](Vec2 a,Vec2 b) {
            const double length=len2(b-a);
            if (length+geometric_epsilon<contour_anchor_min_length_mm) return;
            Vec2 normal=perp_right(b-a);
            if (len2(normal)<=geometric_epsilon) return;
            normal=normal/len2(normal);
            normal=outward_normal((a+b)*0.5,normal);
            set->primitives.emplace_back(LineContact{a,b,normal,dot2(normal,a),0.0});
            ++set->line_count;
        };
        auto process_feature=[&](const ContourFeature& f) {
            if (!f.candidate_anchor) return;
            if (f.kind==ContourFeature::Kind::Line) {
                add_line(f.p0,f.p1);
                return;
            }
            if (f.kind==ContourFeature::Kind::Polyline) {
                for (size_t i=1;i<f.points.size();++i) add_line(f.points[i-1],f.points[i]);
                return;
            }
            if (f.kind!=ContourFeature::Kind::Arc && f.kind!=ContourFeature::Kind::Circle) return;
            if (!(f.radius>0) || !isfinite(f.radius)) return;
            if (f.radius<contour_arc_candidate_min_radius_mm) return;
            if (f.length_mm<contour_anchor_min_length_mm) return;
            if (f.length_mm<contour_arc_candidate_min_length_mm) return;
            const bool full=f.kind==ContourFeature::Kind::Circle || fabs(f.sweep_deg)>=360.0-1e-6;
            double sweep=full ? 2.0*PI : f.sweep_deg*PI/180.0;
            if (!isfinite(sweep) || fabs(sweep)<=1e-9) return;
            const int side=radial_side(f,sweep);
            if (full) {
                set->primitives.emplace_back(CircleContact{f.center,f.radius,side,f.max_error_mm});
                ++set->circle_count;
            } else {
                const double start=f.start_angle_deg*PI/180.0;
                set->primitives.emplace_back(ArcContact{f.center,f.radius,start,start+sweep,sweep,
                                                        f.ccw,side,f.max_error_mm});
                ++set->arc_count;
            }
        };
        for (const auto& f : form.contour_features->outer) process_feature(f);
        for (const auto& hole : form.contour_features->holes)
            for (const auto& f : hole) process_feature(f);
        contour_typed_anchor_builds.fetch_add(1,memory_order_relaxed);
        contour_typed_anchors_emitted.fetch_add(set->primitives.size(),memory_order_relaxed);
        {
            lock_guard lock(contour_contact_cache_mutex);
            if (contour_contact_cache.size()>=4096) contour_contact_cache.clear();
            contour_contact_cache.emplace(&form,set);
        }
        return set;
    }

    vector<ContactPrimitive> local_lateral_contacts(const Form& form) const {
        if (auto typed=feature_contact_primitives(form)) return typed->primitives;
        vector<ContactPrimitive> lateral;
        for (const auto& side : anchor_faces(form.poly,false))
            lateral.emplace_back(LineContact{side.a,side.b,side.normal,side.offset,0.});
        return lateral;
    }

    const PreparedContactFaces* prepared_contact_faces(const Tile& tile) const {
        if (!tile.has_profile_pose || tile.type>=shapes.size() ||
            tile.profile_form_index>=shapes[tile.type].size()) return nullptr;
        const auto& prepared=shapes[tile.type][tile.profile_form_index].contact_faces;
        return prepared ? &*prepared : nullptr;
    }

    bool accepts_top_contact(const Tile& tile) const {
        const auto* prepared=prepared_contact_faces(tile);
        return prepared ? prepared->top_support : layered;
    }

    vector<ContactPrimitive> target_contact_primitives(const Tile& tile) const {
        vector<ContactPrimitive> out;
        if (!use_contour_features || !tile.has_profile_pose ||
            tile.type>=shapes.size() || tile.profile_form_index>=shapes[tile.type].size())
            return out;
        const Form& form=shapes[tile.type][tile.profile_form_index];
        auto local=feature_contact_primitives(form);
        if (!local) return out;
        out.reserve(local->primitives.size());
        for (const auto& contact : local->primitives)
            out.push_back(transform_contact(contact,tile.profile_c,tile.profile_s,tile.profile_origin));
        return out;
    }

    Json contact_face_roles() const {
        Json::Array parts;
        const auto xy=[](Vec2 p) {return Json::Array{p.x,p.y};};
        for (size_t type=0;type<shapes.size();++type) {
            Json::Array forms;
            for (size_t fi=0;fi<shapes[type].size();++fi) {
                const Form& form=shapes[type][fi];
                const auto& prepared=*form.contact_faces;
                Json::Array lateral;
                for (size_t index=0;index<prepared.lateral.size();++index) {
                    Json::Object face{{"primitive_index",index},{"contact_id",prepared.lateral_ids[index]}};
                    visit([&](const auto& piece) {
                        using T=decay_t<decltype(piece)>;
                        if constexpr(is_same_v<T,LineContact>) {
                            face["kind"]="line";
                            face["endpoints_mm"]=Json::Array{xy(piece.p0),xy(piece.p1)};
                        } else {
                            face["center_mm"]=xy(piece.center);
                            face["radius_mm"]=piece.radius;
                            if constexpr(is_same_v<T,ArcContact>) {
                                face["kind"]="arc";
                                face["start_deg"]=piece.start_angle*180./PI;
                                face["sweep_deg"]=piece.sweep*180./PI;
                            } else face["kind"]="circle";
                        }
                    },prepared.lateral[index]);
                    lateral.emplace_back(move(face));
                }
                forms.emplace_back(Json::Object{
                    {"form_index",fi},{"height_mm",form.height},
                    {"covers_equivalent_flip",form.covers_equivalent_flip},
                    {"moving_support_face","bottom"},
                    {"placed_support_face",prepared.top_support ? Json("top") : Json(nullptr)},
                    {"moving_and_placed_lateral_faces",move(lateral)}});
            }
            parts.emplace_back(Json::Object{{"type_id",input.parts[type].id},
                {"floor_only",static_cast<bool>(at_floor_only[type])},{"forms",move(forms)}});
        }
        return parts;
    }

    vector<SideFace> target_anchor_faces(const Tile& tile,bool fitted=false) const {
        if (!use_contour_features || !tile.has_profile_pose ||
            tile.type>=shapes.size() || tile.profile_form_index>=shapes[tile.type].size())
            return anchor_faces(tile.poly(),fitted);
        const Form& form=shapes[tile.type][tile.profile_form_index];
        if (!form.contour_features) return anchor_faces(tile.poly(),fitted);
        vector<SideFace> local=feature_anchor_faces(form,false);
        const double c=tile.profile_c,s=tile.profile_s;
        auto turn=[&](Vec2 q) { return Vec2{c*q.x-s*q.y,s*q.x+c*q.y}+tile.profile_origin; };
        for (auto& side : local) {
            side.a=turn(side.a);
            side.b=turn(side.b);
            side.normal={c*side.normal.x-s*side.normal.y,s*side.normal.x+c*side.normal.y};
            side.offset=dot2(side.normal,side.a);
        }
        return local;
    }

    const ContourFeature* whole_circle_feature(const Form& form) const {
        if (!use_contour_features || !form.contour_features) return nullptr;
        if (form.contour_features->outer.size()!=1 || !form.poly.holes.empty()) return nullptr;
        for (const auto& hole : form.contour_features->holes)
            if (!hole.empty()) return nullptr;
        const auto& f=form.contour_features->outer.front();
        return f.kind==ContourFeature::Kind::Circle ? &f : nullptr;
    }

    void merge_contour_feature_metrics(const Model& other) {
        auto add_atomic=[](atomic<uint64_t>& dst,const atomic<uint64_t>& src) {
            dst.fetch_add(src.load(memory_order_relaxed),memory_order_relaxed);
        };
        add_atomic(contour_anchor_face_builds,other.contour_anchor_face_builds);
        add_atomic(contour_anchor_faces_emitted,other.contour_anchor_faces_emitted);
        add_atomic(contour_anchor_cache_hits,other.contour_anchor_cache_hits);
        add_atomic(contour_yaw_candidates,other.contour_yaw_candidates);
        add_atomic(contour_circle_contact_checks,other.contour_circle_contact_checks);
        add_atomic(contour_circle_origins_emitted,other.contour_circle_origins_emitted);
        add_atomic(contour_circle_analytic_passes,other.contour_circle_analytic_passes);
        add_atomic(contour_circle_line_targets_total,other.contour_circle_line_targets_total);
        add_atomic(contour_circle_unique_line_groups_total,other.contour_circle_unique_line_groups_total);
        add_atomic(contour_circle_origin_duplicates,other.contour_circle_origin_duplicates);
        add_atomic(contour_typed_anchor_builds,other.contour_typed_anchor_builds);
        add_atomic(contour_typed_anchors_emitted,other.contour_typed_anchors_emitted);
        add_atomic(contour_typed_matches_considered,other.contour_typed_matches_considered);
        add_atomic(contour_typed_pairs_considered,other.contour_typed_pairs_considered);
        add_atomic(contour_typed_origins_emitted,other.contour_typed_origins_emitted);
        add_atomic(contour_typed_line_arc,other.contour_typed_line_arc);
        add_atomic(contour_typed_arc_line,other.contour_typed_arc_line);
        add_atomic(contour_typed_arc_arc,other.contour_typed_arc_arc);
        add_atomic(contour_typed_circle_line,other.contour_typed_circle_line);
        add_atomic(contour_typed_circle_arc,other.contour_typed_circle_arc);
        add_atomic(contour_typed_circle_circle,other.contour_typed_circle_circle);
        add_atomic(contour_typed_pairs_spatially_rejected,other.contour_typed_pairs_spatially_rejected);
        add_atomic(contour_typed_matches_cavity_rejected,other.contour_typed_matches_cavity_rejected);
        add_atomic(contour_typed_matches_attempted,other.contour_typed_matches_attempted);
        add_atomic(contour_placements_calls,other.contour_placements_calls);
        add_atomic(contour_yaw_lists_built,other.contour_yaw_lists_built);
        add_atomic(contour_yaw_entries_total,other.contour_yaw_entries_total);
        auto update_max_atomic=[](atomic<uint64_t>& dst,const atomic<uint64_t>& src) {
            uint64_t value=src.load(memory_order_relaxed),old=dst.load(memory_order_relaxed);
            while(old<value && !dst.compare_exchange_weak(old,value,memory_order_relaxed)) {}
        };
        update_max_atomic(contour_yaw_entries_max,other.contour_yaw_entries_max);
        add_atomic(contour_typed_blocks,other.contour_typed_blocks);
        add_atomic(contour_typed_constraints_total,other.contour_typed_constraints_total);
        update_max_atomic(contour_typed_constraints_max,other.contour_typed_constraints_max);
        add_atomic(contour_typed_pair_checks_total,other.contour_typed_pair_checks_total);
        update_max_atomic(contour_typed_pair_checks_max,other.contour_typed_pair_checks_max);
        add_atomic(contour_typed_yaws_with_constraints,other.contour_typed_yaws_with_constraints);
        add_atomic(contour_yaw_normal_pairs_raw,other.contour_yaw_normal_pairs_raw);
        add_atomic(contour_typed_arc_arc_normal_rejected,other.contour_typed_arc_arc_normal_rejected);
        add_atomic(contour_typed_match_arc_line,other.contour_typed_match_arc_line);
        add_atomic(contour_typed_match_line_arc,other.contour_typed_match_line_arc);
        add_atomic(contour_typed_match_arc_arc,other.contour_typed_match_arc_arc);
        add_atomic(contour_typed_match_circle_line,other.contour_typed_match_circle_line);
        add_atomic(contour_typed_match_circle_arc,other.contour_typed_match_circle_arc);
        add_atomic(contour_typed_match_circle_circle,other.contour_typed_match_circle_circle);
        add_atomic(contour_typed_blocks_skipped_no_typed,other.contour_typed_blocks_skipped_no_typed);
        add_atomic(contour_typed_contact_relations_examined,other.contour_typed_contact_relations_examined);
        add_atomic(contour_typed_origin_bounds_rejected,other.contour_typed_origin_bounds_rejected);
        add_atomic(contour_yaw_moving_directions_unique_total,other.contour_yaw_moving_directions_unique_total);
        add_atomic(contour_yaw_target_directions_unique_total,other.contour_yaw_target_directions_unique_total);
        add_atomic(contour_target_anchors_buried_filtered,other.contour_target_anchors_buried_filtered);
        add_atomic(contour_typed_targets_buried_filtered,other.contour_typed_targets_buried_filtered);
        add_atomic(contour_yaw_quantized_unique_total,other.contour_yaw_quantized_unique_total);
        add_atomic(contour_yaw_moving_normals_total,other.contour_yaw_moving_normals_total);
        add_atomic(contour_yaw_target_normals_total,other.contour_yaw_target_normals_total);
        update_max_atomic(contour_yaw_normal_count_max,other.contour_yaw_normal_count_max);
    }

    Json contour_feature_stats() const {
        size_t forms_with_features=0,feature_count=0;
        size_t arc_features=0,arc_candidate_features=0;
        auto count_feature=[&](const ContourFeature& f) {
            if (f.kind!=ContourFeature::Kind::Arc) return;
            ++arc_features;
            if (f.candidate_anchor &&
                f.radius>=contour_arc_candidate_min_radius_mm &&
                f.length_mm>=contour_arc_candidate_min_length_mm &&
                f.length_mm>=contour_anchor_min_length_mm)
                ++arc_candidate_features;
        };
        for (const auto& type_forms : shapes) for (const auto& form : type_forms) {
            if (!form.contour_features) continue;
            ++forms_with_features;
            feature_count+=form.contour_features->outer.size();
            for (const auto& f : form.contour_features->outer) count_feature(f);
            for (const auto& hole : form.contour_features->holes) {
                feature_count+=hole.size();
                for (const auto& f : hole) count_feature(f);
            }
        }
        const uint64_t placement_calls=contour_placements_calls.load(memory_order_relaxed);
        const uint64_t yaw_lists=contour_yaw_lists_built.load(memory_order_relaxed);
        const uint64_t yaw_entries=contour_yaw_entries_total.load(memory_order_relaxed);
        const uint64_t typed_attempts=contour_typed_matches_attempted.load(memory_order_relaxed);
        const uint64_t typed_pairs=contour_typed_pairs_considered.load(memory_order_relaxed);
        const uint64_t typed_origins=contour_typed_origins_emitted.load(memory_order_relaxed);
        auto per_call=[&](uint64_t value) {
            return placement_calls ? static_cast<double>(value)/static_cast<double>(placement_calls) : 0.0;
        };
        auto per_list=[&](uint64_t value) {
            return yaw_lists ? static_cast<double>(value)/static_cast<double>(yaw_lists) : 0.0;
        };
        return Json(Json::Object{
            {"enabled",use_contour_features},
            {"forms_with_features",static_cast<int64_t>(forms_with_features)},
            {"features_in_forms",static_cast<int64_t>(feature_count)},
            {"arc_features_total",static_cast<int64_t>(arc_features)},
            {"arc_features_candidate_eligible",static_cast<int64_t>(arc_candidate_features)},
            {"anchor_face_batches_built",static_cast<int64_t>(
                contour_anchor_face_builds.load(memory_order_relaxed))},
            {"anchor_faces_emitted",static_cast<int64_t>(
                contour_anchor_faces_emitted.load(memory_order_relaxed))},
            {"anchor_face_cache_hits",static_cast<int64_t>(
                contour_anchor_cache_hits.load(memory_order_relaxed))},
            {"yaw_candidates_considered",static_cast<int64_t>(
                contour_yaw_candidates.load(memory_order_relaxed))},
            {"circle_contact_equations_checked",static_cast<int64_t>(
                contour_circle_contact_checks.load(memory_order_relaxed))},
            {"circle_analytic_passes",static_cast<int64_t>(
                contour_circle_analytic_passes.load(memory_order_relaxed))},
            {"circle_line_targets_total",static_cast<int64_t>(
                contour_circle_line_targets_total.load(memory_order_relaxed))},
            {"circle_unique_line_groups_total",static_cast<int64_t>(
                contour_circle_unique_line_groups_total.load(memory_order_relaxed))},
            {"circle_origin_duplicates_within_pass",static_cast<int64_t>(
                contour_circle_origin_duplicates.load(memory_order_relaxed))},
            {"circle_origins_emitted",static_cast<int64_t>(
                contour_circle_origins_emitted.load(memory_order_relaxed))},
            {"typed_contact_batches_built",static_cast<int64_t>(
                contour_typed_anchor_builds.load(memory_order_relaxed))},
            {"typed_contacts_emitted",static_cast<int64_t>(
                contour_typed_anchors_emitted.load(memory_order_relaxed))},
            {"typed_matches_considered",static_cast<int64_t>(
                contour_typed_matches_considered.load(memory_order_relaxed))},
            {"typed_pairs_considered",static_cast<int64_t>(
                contour_typed_pairs_considered.load(memory_order_relaxed))},
            {"typed_origins_emitted",static_cast<int64_t>(
                contour_typed_origins_emitted.load(memory_order_relaxed))},
            {"typed_line_arc_pairs",static_cast<int64_t>(
                contour_typed_line_arc.load(memory_order_relaxed))},
            {"typed_arc_line_pairs",static_cast<int64_t>(
                contour_typed_arc_line.load(memory_order_relaxed))},
            {"typed_arc_arc_pairs",static_cast<int64_t>(
                contour_typed_arc_arc.load(memory_order_relaxed))},
            {"typed_circle_line_pairs",static_cast<int64_t>(
                contour_typed_circle_line.load(memory_order_relaxed))},
            {"typed_circle_arc_pairs",static_cast<int64_t>(
                contour_typed_circle_arc.load(memory_order_relaxed))},
            {"typed_circle_circle_pairs",static_cast<int64_t>(
                contour_typed_circle_circle.load(memory_order_relaxed))},
            {"typed_pairs_spatially_rejected",static_cast<int64_t>(
                contour_typed_pairs_spatially_rejected.load(memory_order_relaxed))},
            {"typed_matches_cavity_rejected",static_cast<int64_t>(
                contour_typed_matches_cavity_rejected.load(memory_order_relaxed))},
            {"typed_matches_attempted",static_cast<int64_t>(
                contour_typed_matches_attempted.load(memory_order_relaxed))},
            {"placements_calls",static_cast<int64_t>(
                contour_placements_calls.load(memory_order_relaxed))},
            {"yaw_lists_built",static_cast<int64_t>(
                contour_yaw_lists_built.load(memory_order_relaxed))},
            {"yaw_entries_total",static_cast<int64_t>(
                contour_yaw_entries_total.load(memory_order_relaxed))},
            {"yaw_entries_max",static_cast<int64_t>(
                contour_yaw_entries_max.load(memory_order_relaxed))},
            {"typed_blocks",static_cast<int64_t>(
                contour_typed_blocks.load(memory_order_relaxed))},
            {"typed_constraints_total",static_cast<int64_t>(
                contour_typed_constraints_total.load(memory_order_relaxed))},
            {"typed_constraints_max",static_cast<int64_t>(
                contour_typed_constraints_max.load(memory_order_relaxed))},
            {"typed_pair_checks_total",static_cast<int64_t>(
                contour_typed_pair_checks_total.load(memory_order_relaxed))},
            {"typed_pair_checks_max",static_cast<int64_t>(
                contour_typed_pair_checks_max.load(memory_order_relaxed))},
            {"yaw_entries_per_placement_call",per_call(yaw_entries)},
            {"yaw_entries_per_list",per_list(yaw_entries)},
            {"typed_constraint_attempts_per_placement_call",per_call(typed_attempts)},
            {"typed_pair_checks_per_placement_call",per_call(typed_pairs)},
            {"typed_origins_per_placement_call",per_call(typed_origins)},
            {"typed_yaws_with_constraints",static_cast<int64_t>(
                contour_typed_yaws_with_constraints.load(memory_order_relaxed))},
            {"yaw_normal_pairs_raw",static_cast<int64_t>(
                contour_yaw_normal_pairs_raw.load(memory_order_relaxed))},
            {"yaw_quantized_unique_total",static_cast<int64_t>(
                contour_yaw_quantized_unique_total.load(memory_order_relaxed))},
            {"yaw_moving_normals_total",static_cast<int64_t>(
                contour_yaw_moving_normals_total.load(memory_order_relaxed))},
            {"yaw_target_normals_total",static_cast<int64_t>(
                contour_yaw_target_normals_total.load(memory_order_relaxed))},
            {"yaw_normal_count_max",static_cast<int64_t>(
                contour_yaw_normal_count_max.load(memory_order_relaxed))},
            {"typed_arc_arc_normal_rejected",static_cast<int64_t>(
                contour_typed_arc_arc_normal_rejected.load(memory_order_relaxed))},
            {"typed_contact_relations_arc_line",static_cast<int64_t>(
                contour_typed_match_arc_line.load(memory_order_relaxed))},
            {"typed_contact_relations_line_arc",static_cast<int64_t>(
                contour_typed_match_line_arc.load(memory_order_relaxed))},
            {"typed_contact_relations_arc_arc",static_cast<int64_t>(
                contour_typed_match_arc_arc.load(memory_order_relaxed))},
            {"typed_contact_relations_circle_line",static_cast<int64_t>(
                contour_typed_match_circle_line.load(memory_order_relaxed))},
            {"typed_contact_relations_circle_arc",static_cast<int64_t>(
                contour_typed_match_circle_arc.load(memory_order_relaxed))},
            {"typed_contact_relations_circle_circle",static_cast<int64_t>(
                contour_typed_match_circle_circle.load(memory_order_relaxed))},
            {"typed_blocks_skipped_no_typed",static_cast<int64_t>(
                contour_typed_blocks_skipped_no_typed.load(memory_order_relaxed))},
            {"typed_contact_relations_examined",static_cast<int64_t>(
                contour_typed_contact_relations_examined.load(memory_order_relaxed))},
            {"typed_origin_bounds_rejected",static_cast<int64_t>(
                contour_typed_origin_bounds_rejected.load(memory_order_relaxed))},
            {"yaw_moving_directions_unique_total",static_cast<int64_t>(
                contour_yaw_moving_directions_unique_total.load(memory_order_relaxed))},
            {"yaw_target_directions_unique_total",static_cast<int64_t>(
                contour_yaw_target_directions_unique_total.load(memory_order_relaxed))},
            {"target_anchors_buried_filtered",static_cast<int64_t>(
                contour_target_anchors_buried_filtered.load(memory_order_relaxed))},
            {"typed_targets_buried_filtered",static_cast<int64_t>(
                contour_typed_targets_buried_filtered.load(memory_order_relaxed))},
            {"arc_tangent_sampling_used_for_candidates",false},
            {"anchor_min_length_mm",contour_anchor_min_length_mm},
            {"arc_candidate_min_length_mm",contour_arc_candidate_min_length_mm},
            {"arc_candidate_min_radius_mm",contour_arc_candidate_min_radius_mm},
            {"arc_tangent_samples",static_cast<int64_t>(contour_arc_tangent_samples)},
            {"circle_tangent_samples",static_cast<int64_t>(contour_circle_tangent_samples)},
            {"circle_contact_equations",contour_circle_contacts},
            {"collision_geometry","authoritative line/arc CurveProfile; point rings are derived acceleration data"}
        });
    }

    static bool convex_overlap(const Poly& a, const Poly& b) {
        auto separated = [](const Poly& x, const Poly& y) {
            for (size_t i=0; i<x.outer.size(); ++i) {
                Vec2 delta=x.outer[(i+1)%x.outer.size()]-x.outer[i];
                Vec2 axis=perp_left(delta)/len2(delta);
                auto project=[&](const Poly& poly) {
                    double lo=dot2(axis,poly.outer[0]), hi=lo;
                    for (Vec2 p : poly.outer) {
                        double value=dot2(axis,p);
                        lo=min(lo,value); hi=max(hi,value);
                    }
                    return pair{lo,hi};
                };
                auto [lo_x,hi_x]=project(x);
                auto [lo_y,hi_y]=project(y);
                if (min(hi_x,hi_y)-max(lo_x,lo_y)<=geometric_epsilon) return true;
            }
            return false;
        };
        return !separated(a,b) && !separated(b,a);
    }

    static double shared_area(const Poly& a, const Poly& b) {
        // Clip the moving base by each inward half-plane of the convex support.
        vector<Vec2> cut=a.outer;
        for (size_t i=0; i<b.outer.size() && !cut.empty(); ++i) {
            Vec2 origin=b.outer[i], side=b.outer[(i+1)%b.outer.size()]-origin;
            vector<Vec2> next;
            Vec2 prev=cut.back();
            double pv=cross2(side,prev-origin);
            for (Vec2 here : cut) {
                double hv=cross2(side,here-origin);
                if ((pv<0)!=(hv<0)) next.push_back(prev+(here-prev)*(pv/(pv-hv)));
                if (hv>=0) next.push_back(here);
                prev=here; pv=hv;
            }
            cut=move(next);
        }
        return cut.size()<3 ? 0 : abs(signed_area(cut));
    }

    static bool touches_horizontal_plane(double z,double h,const Tile& placed) {
        return abs(z-placed.top())<=geometric_epsilon || abs(z+h-placed.z)<=geometric_epsilon;
    }

    bool is_box_type(size_t type) const {
        return input.parts[type].versions.front().shape.kind==ShapeDef::Kind::Box;
    }

    double floor_support_area(const Poly& footprint) const {
        return fixed_floor_support.empty() ? poly_area_abs(footprint)
                                           : sweep::shared_area(footprint,fixed_floor_support);
    }

    bool fits(const Tile& tile, const Layout& prior, bool require_horizontal_contact=false,
              WorkerProfile* profile=nullptr,PlacementDiagnostics* diagnostics=nullptr,
              bool allow_floating=false) const {
        ProfileScope fitting(profile,ProfilePhase::fit_bounds);
        if (diagnostics) diagnostics->bump(PlacementRejectReason::FitCall);
        if (is_box_type(tile.type)) {
            const auto& poly=tile.poly();
            bool aligned=poly.outer.size()==4 && poly.holes.empty();
            for (size_t i=0;aligned && i<poly.outer.size();++i) {
                const auto edge=poly.outer[(i+1)%poly.outer.size()]-poly.outer[i];
                aligned=min(abs(edge.x),abs(edge.y))<=geometric_epsilon &&
                        max(abs(edge.x),abs(edge.y))>geometric_epsilon;
            }
            if (!aligned) {
                if (diagnostics) diagnostics->bump(PlacementRejectReason::FitBoxHeading);
                return false;
            }
        }
        if (tile.z < -geometric_epsilon || !height_ok(tile.top())) {
            if (diagnostics) diagnostics->bump(PlacementRejectReason::FitHeight);
            return false;
        }
        if (!fits_square_group(tile,prior)) {
            if (diagnostics) diagnostics->bump(PlacementRejectReason::FitSquareGroup);
            return false;
        }
        if (at_floor_only[tile.type] && abs(tile.z)>=geometric_epsilon) {
            if (diagnostics) diagnostics->bump(PlacementRejectReason::FitFloorOnly);
            return false;
        }
        if (tile.lo.x < -geometric_epsilon || tile.hi.x > width+geometric_epsilon ||
            tile.lo.y < -geometric_epsilon || tile.hi.y > depth+geometric_epsilon) {
            if (diagnostics) diagnostics->bump(PlacementRejectReason::FitBounds);
            return false;
        }
        const bool enforce_horizontal_support=require_horizontal_contact &&
            require_horizontal_support && !allow_floating;
        bool supported=allow_floating ||
            (geometric_packing && !enforce_horizontal_support) ||
            abs(tile.z)<geometric_epsilon;
        if (abs(tile.z)<geometric_epsilon && !fixed_floor_support.empty() &&
            !allow_floating) {
            const double covered=floor_support_area(tile.poly());
            if (covered<=geometric_epsilon || covered+geometric_epsilon<support_ratio*poly_area_abs(tile.poly())) {
                if (diagnostics) diagnostics->bump(PlacementRejectReason::FitInsufficientSupport);
                return false;
            }
        }
#ifdef PACKER_ENABLE_GPU_VALIDATION
        // The floating layout graph deliberately validates collisions only at
        // intermediate nodes.  Once all scalar bounds/height/floor/alignment
        // checks have passed, this path submits the residual exact polygon
        // checks as one batch.  Any unsupported geometry returns to the exact
        // CPU loop below, so GPU-off and GPU-on have identical fallback logic.
        if (gpu_validation_enabled && allow_floating && !polynomial_collision &&
            gpu_validation::should_attempt_batch()) {
            vector<gpu_validation::PolygonView> gpu_obstacles;
            gpu_obstacles.reserve(prior.size());
            bool views_supported=true;
            for (const auto& placed : prior) {
                if (min(tile.hi.x,placed.hi.x)-max(tile.lo.x,placed.lo.x)<=geometric_epsilon ||
                    min(tile.hi.y,placed.hi.y)-max(tile.lo.y,placed.lo.y)<=geometric_epsilon) continue;
                if (min(tile.top(),placed.top())-max(tile.z,placed.z)<=geometric_epsilon) continue;
                auto obstacle=make_gpu_polygon_view(placed.poly(),general_outline[placed.type],
                    placed.lo,placed.hi);
                if (!obstacle) { views_supported=false; break; }
                gpu_obstacles.push_back(*obstacle);
            }
            if (views_supported && gpu_obstacles.empty()) {
                if (diagnostics) diagnostics->bump(PlacementRejectReason::FitPass);
                return true;
            }
            auto candidate=views_supported
                ? make_gpu_polygon_view(tile.poly(),general_outline[tile.type],tile.lo,tile.hi)
                : nullopt;
            if (candidate) {
                std::string gpu_error;
                const auto outcome=gpu_validation::validate_candidate(
                    *candidate,gpu_obstacles.data(),gpu_obstacles.size(),&gpu_error);
                if(getenv("PACKER_GPU_DEBUG_COMPARE")) {
                    bool cpu_collision=false;
                    for(const auto& placed : prior) {
                        if(min(tile.hi.x,placed.hi.x)-max(tile.lo.x,placed.lo.x)<=geometric_epsilon ||
                           min(tile.hi.y,placed.hi.y)-max(tile.lo.y,placed.lo.y)<=geometric_epsilon) continue;
                        if(min(tile.top(),placed.top())-max(tile.z,placed.z)<=geometric_epsilon) continue;
                        const bool complex=general_outline[tile.type] || general_outline[placed.type];
                        if(complex ? sweep::overlap(tile.poly(),placed.poly())
                                   : convex_overlap(tile.poly(),placed.poly())) {
                            cpu_collision=true; break;
                        }
                    }
                    static atomic<uint64_t> debug_compare_count{0};
                    const uint64_t compare_id=debug_compare_count.fetch_add(1);
                    if(compare_id<100 && outcome!=gpu_validation::Outcome::unsupported &&
                       outcome!=gpu_validation::Outcome::error &&
                       ((outcome==gpu_validation::Outcome::collision)!=cpu_collision)) {
                        cerr<<"GPU_DEBUG_MISMATCH id="<<compare_id
                            <<" outcome="<<static_cast<int>(outcome)
                            <<" cpu_collision="<<cpu_collision
                            <<" type="<<tile.type<<" obstacles="<<gpu_obstacles.size()
                            <<" holes="<<tile.poly().holes.size()<<endl;
                        size_t dbg_idx=0;
                        for(const auto& placed : prior) {
                            if(min(tile.hi.x,placed.hi.x)-max(tile.lo.x,placed.lo.x)<=geometric_epsilon ||
                               min(tile.hi.y,placed.hi.y)-max(tile.lo.y,placed.lo.y)<=geometric_epsilon) continue;
                            if(min(tile.top(),placed.top())-max(tile.z,placed.z)<=geometric_epsilon) continue;
                            const bool complex=general_outline[tile.type] || general_outline[placed.type];
                            const bool pair_collision=complex ? sweep::overlap(tile.poly(),placed.poly())
                                                             : convex_overlap(tile.poly(),placed.poly());
                            cerr<<"  obstacle["<<dbg_idx<<"] type="<<placed.type
                                <<" complex="<<complex<<" cpu_collision="<<pair_collision
                                <<" cand_rings="<<(1+tile.poly().holes.size())
                                <<" obs_rings="<<(1+placed.poly().holes.size())
                                <<" cand_outer="<<tile.poly().outer.size()
                                <<" obs_outer="<<placed.poly().outer.size();
                            for(size_t hi=0;hi<tile.poly().holes.size();++hi)
                                cerr<<" c_hole"<<hi<<"="<<tile.poly().holes[hi].size();
                            for(size_t hi=0;hi<placed.poly().holes.size();++hi)
                                cerr<<" o_hole"<<hi<<"="<<placed.poly().holes[hi].size();
                            cerr<<endl;
                            ++dbg_idx;
                        }
                    }
                }
                if (outcome==gpu_validation::Outcome::accepted) {
                    if (diagnostics) diagnostics->bump(PlacementRejectReason::FitPass);
                    return true;
                }
                if (outcome==gpu_validation::Outcome::collision) {
                    if (diagnostics) diagnostics->bump(PlacementRejectReason::FitCollision);
                    return false;
                }
                gpu_validation::record_cpu_fallback();
            } else {
                gpu_validation::record_cpu_fallback();
            }
        }
#endif
        bool saw_horizontal_contact=false;
        bool saw_insufficient_support=false;
        for (const auto& placed : prior) {
            if (min(tile.hi.x,placed.hi.x)-max(tile.lo.x,placed.lo.x)<=geometric_epsilon ||
                min(tile.hi.y,placed.hi.y)-max(tile.lo.y,placed.lo.y)<=geometric_epsilon) continue;
            bool complex=general_outline[tile.type] || general_outline[placed.type];
            if (min(tile.top(),placed.top())-max(tile.z,placed.z)>geometric_epsilon) {
#ifdef PACKER_BENCH_CAPTURE_COLLISION_PAIR
                PACKER_BENCH_CAPTURE_COLLISION_PAIR(tile,placed,complex);
#endif
                ProfileScope collision(profile,ProfilePhase::polygon_collision);
                bool collision_found=false,need_exact=true;
                const bool curved_pair=(tile.poly().curve && tile.poly().curve->has_arcs()) ||
                                       (placed.poly().curve && placed.poly().curve->has_arcs());
                if (complex && polynomial_collision && !curved_pair) {
                    if (auto proof=polynomial_collision_check(tile,placed); proof.has_value()) {
                        collision_found=*proof;
                        need_exact=false;
                    }
                }
                if (need_exact)
                    collision_found=sweep::overlap(tile.poly(),placed.poly());
                if (collision_found) {
                    if (diagnostics) diagnostics->bump(PlacementRejectReason::FitCollision);
                    return false;
                }
            }
            const bool horizontal_contact=enforce_horizontal_support
                ? touches_horizontal_plane(tile.z,tile.height,placed)
                : tile.z>=placed.top()-geometric_epsilon && tile.z-placed.top()<=contact_tol+geometric_epsilon;
            if (!supported && horizontal_contact) {
                saw_horizontal_contact=true;
                ProfileScope horizontal(profile,ProfilePhase::horizontal_overlap);
                const double covered=sweep::shared_area(tile.poly(),placed.poly());
                const bool enough=(!enforce_horizontal_support || covered>geometric_epsilon) &&
                    covered+geometric_epsilon>=support_ratio*poly_area_abs(tile.poly());
                if (enough) supported=true;
                else saw_insufficient_support=true;
            }
        }
        if (!supported) {
            if (diagnostics) diagnostics->bump(saw_horizontal_contact ?
                PlacementRejectReason::FitInsufficientSupport :
                PlacementRejectReason::FitNoHorizontalContact);
            return false;
        }
        if (diagnostics) diagnostics->bump(PlacementRejectReason::FitPass);
        return true;
    }

    static bool opposite(const SideFace& a, const SideFace& b) {
        return dot2(a.normal,b.normal) < 0 && abs(cross2(a.normal,b.normal)) < 1e-9;
    }

    double preferred_overlap(const Surface& target) const {
        return target.wall ? wall_ratio : ratio;
    }

    bool usable_side_contact(double fraction, const Surface& target) const {
        return fraction>0 && (rank_wide_contacts || fraction+geometric_epsilon>=preferred_overlap(target));
    }

    bool may_overlap_vertically(const Surface& target, double z, double height) const {
        double overlap=min(z+height,target.top)-max(z,target.z);
        return overlap>geometric_epsilon &&
               (rank_wide_contacts || overlap+geometric_epsilon>=preferred_overlap(target)*height);
    }

    bool probe_point_is_blocked(Vec2 point,size_t owner,double z,double height,
                                const Layout& prior) const {
        for(size_t i=0;i<prior.size();++i) {
            if(i==owner) continue;
            const Tile& other=prior[i];
            if(min(z+height,other.top())-max(z,other.z)<=geometric_epsilon) continue;
            if(point_in_poly(point,other.poly(),1e-9)>0) return true;
        }
        return false;
    }

    bool target_point_is_exposed(Vec2 point,Vec2 outward,size_t owner,
                                 double z,double height,const Layout& prior) const {
        // Keep the surface if even a narrow free strip exists in front of it.
        // All probes must be buried before we call the target inaccessible.
        for(double distance : {0.02,0.1,0.25,0.6}) {
            const Vec2 probe=point+outward*distance;
            if(!probe_point_is_blocked(probe,owner,z,height,prior)) return true;
        }
        return false;
    }

    bool target_line_is_exposed(const Vec2& a,const Vec2& b,const Vec2& normal,
                                size_t owner,double z,double height,const Layout& prior) const {
        if(owner==numeric_limits<size_t>::max() || prior.empty()) return true;
        const Vec2 edge=b-a;
        for(double t : {0.0,0.2,0.4,0.5,0.6,0.8,1.0}) {
            const Vec2 point=a+edge*t;
            if(target_point_is_exposed(point,normal,owner,z,height,prior)) return true;
        }
        return false;
    }

    bool target_primitive_is_exposed(const ContactPrimitive& primitive,size_t owner,
                                     double z,double height,const Layout& prior) const {
        if(owner==numeric_limits<size_t>::max() || prior.empty()) return true;
        return visit([&](const auto& contact) {
            using T=decay_t<decltype(contact)>;
            if constexpr(is_same_v<T,LineContact>) {
                return target_line_is_exposed(contact.p0,contact.p1,contact.normal,
                                              owner,z,height,prior);
            } else if constexpr(is_same_v<T,ArcContact>) {
                const int side=contact.side>=0?1:-1;
                for(double t : {0.0,0.2,0.4,0.5,0.6,0.8,1.0}) {
                    const double angle=contact.start_angle+contact.sweep*t;
                    const Vec2 radial{cos(angle),sin(angle)};
                    const Vec2 outward=radial*static_cast<double>(side);
                    const Vec2 point=contact.center+radial*contact.radius;
                    if(target_point_is_exposed(point,outward,owner,z,height,prior)) return true;
                }
                return false;
            } else {
                const int side=contact.side>=0?1:-1;
                for(double angle : {0.0,0.25*PI,0.5*PI,0.75*PI,PI,1.25*PI,1.5*PI,1.75*PI}) {
                    const Vec2 radial{cos(angle),sin(angle)};
                    const Vec2 outward=radial*static_cast<double>(side);
                    const Vec2 point=contact.center+radial*contact.radius;
                    if(target_point_is_exposed(point,outward,owner,z,height,prior)) return true;
                }
                return false;
            }
        },primitive);
    }

    double side_overlap_fraction(const SideFace& moving, const Surface& target, Vec2 offset,
                                 double z, double height, bool fitted=false) const {
        Vec2 delta=moving.b-moving.a;
        double length=len2(delta);
        Vec2 tangent=delta/length;
        Vec2 start=moving.a+offset;
        double gap=abs(dot2(target.normal,start)-target.physical_wall_offset.value_or(target.offset));
        if (gap>contact_tol+geometric_epsilon) return 0;
        if (fitted) {
            const double end_gap=abs(dot2(target.normal,moving.b+offset)-target.offset);
            if (max(gap,end_gap)+moving.fit_error+target.fit_error>contact_tol+geometric_epsilon)
                return 0;
        }
        double a=dot2(tangent,target.a-start), b=dot2(tangent,target.b-start);
        double overlap=min(length,max(a,b))-max(0.0,min(a,b));
        double side_height=min(z+height,target.top)-max(z,target.z);
        if (overlap<=geometric_epsilon || side_height<=geometric_epsilon) return 0;
        return overlap*side_height/(length*height);
    }

    using Interval=pair<double,double>;
    struct Slide {
        Vec2 offset, direction;
        Interval range;
    };

    static bool clip(Interval& domain, double base, double rate, double lower, double upper) {
        if (abs(rate)<geometric_epsilon) return base>=lower-geometric_epsilon && base<=upper+geometric_epsilon;
        auto [lo,hi]=minmax({(lower-base)/rate,(upper-base)/rate});
        domain.first=max(domain.first,lo);
        domain.second=min(domain.second,hi);
        return domain.first<=domain.second+geometric_epsilon;
    }

    bool clip_overlap(Interval& domain, const SideFace& side, const Surface& target,
                      const Slide& slide, double z, double height) const {
        double vertical=min(z+height,target.top)-max(z,target.z);
        if (vertical<=geometric_epsilon) return false;
        double length=len2(side.b-side.a);
        double required=rank_wide_contacts ? 2*geometric_epsilon
                                          : preferred_overlap(target)*height*length/vertical;
        if (required>length+geometric_epsilon || required>len2(target.b-target.a)+geometric_epsilon) return false;
        Vec2 tangent=(side.b-side.a)/length;
        Vec2 start=side.a+slide.offset;
        auto [lo,hi]=minmax({dot2(tangent,target.a-start),dot2(tangent,target.b-start)});
        return clip(domain,0,dot2(tangent,slide.direction),lo+required-length,hi-required);
    }

    optional<Slide> contact_slide(const Poly& shape, const SideFace& side, const Surface& target,
                                  double z, double height, size_t type) const {
        double infinity=numeric_limits<double>::infinity();
        Slide slide{side.normal*dot2(side.normal,target.a-side.a),
                    (side.b-side.a)/len2(side.b-side.a),{-infinity,infinity}};
        if (!clip_overlap(slide.range,side,target,slide,z,height)) return nullopt;
        bool framed=(square.corner_guide || square.wall_band) && square.members[type];
        const Vec2 low=framed ? square.origin : Vec2{0,0};
        const Vec2 high=framed ? square.origin+Vec2{square.side,square.side} : Vec2{width,depth};
        for (Vec2 q : shape.outer) {
            Vec2 point=q+slide.offset;
            if (!clip(slide.range,point.x,slide.direction.x,low.x,high.x) ||
                !clip(slide.range,point.y,slide.direction.y,low.y,high.y)) return nullopt;
        }
        return slide;
    }

    static vector<Interval> collision_free_ranges(const Poly& shape, const Slide& slide,
                                                  double z,double height,const Layout& prior,
                                                  double guard=0.) {
        Vec2 lo{numeric_limits<double>::infinity(),numeric_limits<double>::infinity()};
        Vec2 hi{-lo.x,-lo.y};
        const Vec2 normal=perp_left(slide.direction);
        double normal_lo=lo.x,normal_hi=-lo.x;
        for (Vec2 point : shape.outer) {
            const Vec2 base=point+slide.offset;
            const Vec2 a=base+slide.direction*slide.range.first;
            const Vec2 b=base+slide.direction*slide.range.second;
            lo.x=min({lo.x,a.x,b.x}); lo.y=min({lo.y,a.y,b.y});
            hi.x=max({hi.x,a.x,b.x}); hi.y=max({hi.y,a.y,b.y});
            const double across=dot2(normal,base);
            normal_lo=min(normal_lo,across);
            normal_hi=max(normal_hi,across);
        }
        vector<Interval> blocked;
        for (const auto& placed : prior) {
            if (min(z+height,placed.top())-max(z,placed.z)<=geometric_epsilon ||
                lo.x>=placed.hi.x || hi.x<=placed.lo.x || lo.y>=placed.hi.y || hi.y<=placed.lo.y) continue;
            const Vec2 mid=(placed.lo+placed.hi)*.5,half=(placed.hi-placed.lo)*.5;
            const double center=dot2(normal,mid),radius=abs(normal.x)*half.x+abs(normal.y)*half.y;
            if (center+radius<normal_lo-geometric_epsilon || center-radius>normal_hi+geometric_epsilon)
                continue;
            auto hits=curve_geom::collision_intervals_along(
                effective_curve(shape),effective_curve(placed.poly()),
                slide.direction,slide.offset,slide.range.first,slide.range.second);
            for (auto r : hits) {
                // Keep the requested clearance away from the obstacle: the
                // collision interval is shrunk, not expanded.
                if (guard>0.0) { r.lo+=guard; r.hi-=guard; }
                r.lo=max(r.lo,slide.range.first);
                r.hi=min(r.hi,slide.range.second);
                if (r.hi>r.lo+geometric_epsilon) blocked.push_back({r.lo,r.hi});
            }
        }
        vector<Interval> free;
        auto [start,end]=slide.range;
        for (auto [left,right] : sweep::merge(move(blocked),false)) {
            if (right<=start) continue;
            if (left>=end) break;
            if (start<=left) free.emplace_back(start,left);
            start=right;
            if (start>end) return free;
        }
        free.emplace_back(start,end);
        return free;
    }

    vector<Interval> legal_ranges(const Poly& shape,const Slide& slide,double z,double height,
                                  const Layout& prior) const {
        auto free=collision_free_ranges(shape,slide,z,height,prior);
        if (!require_horizontal_support || z<=geometric_epsilon || free.empty()) return free;
        vector<Interval> supported;
        const double area=support_ratio*poly_area_abs(shape);
        for (const auto& placed : prior) {
            if (z<placed.top()-geometric_epsilon || z-placed.top()>contact_tol+geometric_epsilon ||
                poly_area_abs(placed.poly())+geometric_epsilon<area) continue;
            auto covered=curve_geom::supported_intervals_along(
                effective_curve(shape),effective_curve(placed.poly()),
                slide.direction,slide.offset,slide.range.first,slide.range.second,area);
            for (const auto& r : covered) supported.push_back({r.lo,r.hi});
        }
        auto support=sweep::merge(move(supported),true);
        vector<Interval> result;
        size_t i=0,j=0;
        while (i<free.size() && j<support.size()) {
            double left=max(free[i].first,support[j].first), right=min(free[i].second,support[j].second);
            if (left<=right) result.emplace_back(left,right);
            if (free[i].second<support[j].second) ++i;
            else ++j;
        }
        return result;
    }

    #include "face_contact_event_search.hpp"

    vector<Tile> placements(const Layout& prior,uint64_t& match_count,
                            chrono::steady_clock::time_point deadline=chrono::steady_clock::time_point::max(),
                            bool* interrupted=nullptr,const atomic<bool>* canceled=nullptr,
                            bool exact_only=false,PlacementCursor* cursor=nullptr,
                            CavityMemo* cavity_memo=nullptr,WorkerProfile* profile=nullptr,
                            PlacementDiagnostics* diagnostics=nullptr,
                            bool force_support_candidates=false) const {
        if (use_contact_events && cursor && cursor->single_type)
            return placements_from_contact_events(prior,match_count,deadline,interrupted,canceled,
                                                  *cursor,profile,diagnostics,
                                                  force_support_candidates);
#ifdef PACKER_BENCH_CAPTURE_POLYNOMIAL_BRANCH
        PACKER_BENCH_CAPTURE_POLYNOMIAL_BRANCH(prior);
#endif
        ProfileScope preparation(profile,ProfilePhase::preparation);
        contour_placements_calls.fetch_add(1,memory_order_relaxed);
        const bool use_fitted=fitted_contact_bands && !exact_only;
        if (use_fitted && !cursor && fitted_contact_fallback_only) {
            bool exact_interrupted=false;
            auto exact=placements(prior,match_count,deadline,&exact_interrupted,canceled,true,nullptr,
                                  nullptr,profile,diagnostics);
            if (exact_interrupted && interrupted) *interrupted=true;
            if (!exact.empty() || exact_interrupted) return exact;
        }
        const bool retain=cursor && lazy_reuse_workspace;
        PlacementWorkspace local;
        if (retain && !cursor->workspace) cursor->workspace=make_shared<PlacementWorkspace>();
        auto& workspace=retain ? *cursor->workspace : local;
        auto& [remaining,targets,typed_targets,levels,projection_cache,solid_projections,yaw_list_for,yaw_list,
               prepared_for,cached_yaw,visited_type,emitted]=workspace;
        if (targets.empty()) {
            for (const auto& part : input.parts) remaining.push_back(part.quantity);
            targets=walls;
            const size_t typed_uid_base=numeric_limits<size_t>::max()/2;
            for (size_t prior_index=0;prior_index<prior.size();++prior_index) {
                const auto& tile=prior[prior_index];
                --remaining[tile.type];
                auto sides=target_anchor_faces(tile,use_fitted);
                for (const auto& side : sides)
                    targets.push_back({side,tile.z,tile.top(),false,std::nullopt,prior_index});
                if (use_contour_features) {
                    for (auto& contact : target_contact_primitives(tile)) {
                        if (holds_alternative<LineContact>(contact)) continue;
                        auto bounds=contact_primitive_bounds(contact);
                        typed_targets.push_back({move(contact),tile.z,tile.top(),
                                                 typed_uid_base+typed_targets.size(),
                                                 bounds.first,bounds.second,prior_index});
                    }
                }
                if (layered) levels.push_back(tile.top());
            }
            sort(levels.begin(),levels.end());
            levels.erase(unique(levels.begin(),levels.end()),levels.end());
            if (rectangular_cavity_filter) solid_projections.resize(prior.size());
        }
        int phase=3;
        for (size_t type=0; type<remaining.size(); ++type)
            if (remaining[type]) phase=min(phase,input.parts[type].phase);
        vector<Tile> candidates;
        if (cursor && cursor->finished) return candidates;
        const auto from=cursor && cursor->positioned ? optional(cursor->after) : nullopt;
        const bool single_type=cursor && cursor->single_type;
        const size_t first_slot=cursor && (cursor->at_type_start || single_type)
            ? cursor->after[0] : (from ? (*from)[0] : 0);
        const size_t past_slot=single_type ? first_slot+1 : shapes.size();
        bool paused=false;
        if (cursor) {
            cursor->started=true;
            cursor->at_type_start=false;
        }
        const bool cavity_first=geometric_packing && rectangular_cavity_filter;
        if (cavity_first && cavity_memo) {
            ProfileScope cache(profile,ProfilePhase::cavity_prefix_cache);
            cavity_memo->bind(prior);
        }
        const bool reuse_empty_yaws=cavity_first && cavity_memo && rank_wide_contacts && !allow_endpoint_anchor;
        if (reuse_empty_yaws) cavity_memo->limit_empty_cache();
        auto projections_for=[&](double z,double h) -> const cavity_filter::ActiveProjections& {
            ProfileScope cache(profile,ProfilePhase::cavity_projection_cache);
            auto [cached,added]=projection_cache.try_emplace(pair{z,h});
            auto& [blockers,supports,horizontal]=cached->second;
            if (added) {
                ProfileScope classify(profile,ProfilePhase::cavity_layer_decisions);
                for (size_t i=0;i<prior.size();++i) {
                    const Tile& p=prior[i];
                    if (min(z+h,p.top())-max(z,p.z)>geometric_epsilon)
                        blockers.push_back(i);
                    if (z>=p.top()-geometric_epsilon && z-p.top()<=contact_tol+geometric_epsilon)
                        supports.push_back(i);
                    if (nominal_three_contacts && touches_horizontal_plane(z,h,p))
                        horizontal.push_back(i);
                }
            }
            return cached->second;
        };
        auto solid_for=[&](size_t i) -> const vector<cavity_filter::Window>& {
            auto& cover=solid_projections[i];
            if (!cover) {
                ProfileScope rectangles(profile,ProfilePhase::cavity_fixed_cover);
                cover=cavity_filter::inner_rectangles(prior[i].poly(),{prior[i].lo,prior[i].hi});
            }
            return *cover;
        };
        auto screen_for=[&](double z,double h,cavity_filter::Window footprint,bool axis_aligned) {
            ProfileScope build(profile,ProfilePhase::cavity_screen_build);
            using cavity_filter::Window;
            const auto& projections=projections_for(z,h);
            const auto difference=[&](Window space,double padding) {
                return Window{space.lo-footprint.hi,space.hi-footprint.lo}.padded(padding);
            };
            cavity_filter::Screen screen;
            screen.box=Window{Vec2{}-footprint.lo,Vec2{width,depth}-footprint.hi}
                .padded(cavity_filter::margin);
            screen.floor=geometric_packing || abs(z)<geometric_epsilon;
            for (size_t i : projections.supporting)
                screen.support.push_back(difference({prior[i].lo,prior[i].hi},cavity_filter::margin));
            if (axis_aligned) for (size_t i : projections.blocking) {
                for (Window cell : solid_for(i)) {
                    Window blocked=difference(cell,-cavity_filter::margin);
                    if (!blocked.intersect(screen.box).empty()) screen.forbidden.push_back(blocked);
                }
            }
            return screen;
        };
        auto moving_cover_for=[&](size_t type,size_t fi,double c,double s,const Poly& moving,
                                  cavity_filter::Window footprint,vector<cavity_filter::Window>& uncached)
                                  -> const vector<cavity_filter::Window>& {
            auto calculate_moving_cover=[&] {
                ProfileScope rectangles(profile,ProfilePhase::cavity_moving_cover);
#ifdef PACKER_BENCH_CAPTURE_MOVING_COVER
                PACKER_BENCH_CAPTURE_MOVING_COVER(shapes[type][fi].poly,moving,footprint,c,s);
#endif
                if (local_rect_cover) return cavity_filter::rotate_cover(shapes[type][fi].local_cover,c,s);
                return cavity_filter::inner_rectangles(moving,footprint);
            };
            if (cavity_memo) return cavity_memo->moving_cover(type,fi,c,s,calculate_moving_cover,profile);
            uncached=calculate_moving_cover();
            return uncached;
        };
        auto free_translations=[&](size_t type,size_t fi,double z,double c,double s,
                                   const Poly& moving,cavity_filter::Window footprint) {
            ProfileScope cavity_screen(profile,ProfilePhase::cavity);
            using namespace cavity_filter;
            const auto& blockers=projections_for(z,shapes[type][fi].height).blocking;
            FreeTranslations area(Window{Vec2{}-footprint.lo,Vec2{width,depth}-footprint.hi}.padded(margin));
            if (blockers.empty()) return area;
            vector<Window> uncached;
            auto exclude=[&](size_t i,const vector<Window>& moving_cover) {
                const auto& fixed_cover=solid_for(i);
                ProfileScope subtract(profile,ProfilePhase::cavity_subtraction);
                area.exclude(fixed_cover,moving_cover);
            };
            const CavityMemo::Pose pose{type,fi,z,c,s};
            const bool last_blocks=cavity_memo && blockers.back()+1==prior.size();
            bool reused=false;
            if (cavity_memo) {
                ProfileScope cache(profile,ProfilePhase::cavity_prefix_cache);
                if (auto hit=cavity_memo->domains.find(pose); hit!=cavity_memo->domains.end()) {
                    ++cavity_memo->stats.prefix_hits;
                    area=hit->second;
                    reused=true;
                }
            }
            if (reused) {
                if (last_blocks && !area.empty()) exclude(blockers.back(),moving_cover_for(type,fi,c,s,moving,footprint,uncached));
                return area;
            }
            const auto& moving_cover=moving_cover_for(type,fi,c,s,moving,footprint,uncached);
            const size_t prefix_count=blockers.size()-last_blocks;
            for (size_t i=0;i<prefix_count && !area.empty();++i)
                exclude(blockers[i],moving_cover);
            // The last piece can only remove space from the shared prefix.
            if (cavity_memo) {
                ProfileScope cache(profile,ProfilePhase::cavity_prefix_cache);
                if (cavity_memo->domains.size()<4096) cavity_memo->domains.emplace(pose,area);
            }
            if (last_blocks && !area.empty()) exclude(blockers.back(),moving_cover);
            return area;
        };
        auto constraint_translations=[&](size_t type,size_t fi,double z,double c,double s,const Poly& moving,
                                         cavity_filter::Window footprint,const vector<cavity_filter::Window>* supports) {
            using namespace cavity_filter;
            ProfileScope construction(profile,ProfilePhase::cavity_constraint_build);
            ConstraintTranslations domain(Window{Vec2{}-footprint.lo,Vec2{width,depth}-footprint.hi}.padded(margin),supports);
            const auto& blockers=projections_for(z,shapes[type][fi].height).blocking;
            if (domain.empty() || blockers.empty()) return domain;
            vector<Window> uncached;
            const auto& moving_cover=moving_cover_for(type,fi,c,s,moving,footprint,uncached);
            for (size_t item : blockers) {
                domain.exclude(solid_for(item),moving_cover);
                if (domain.empty()) break;
            }
            return domain;
        };
        auto horizontal_windows=[&](double z,double height,const Poly& moving,cavity_filter::Window footprint) {
            ProfileScope horizontal(profile,ProfilePhase::cavity_horizontal_windows);
            using namespace cavity_filter;
            const auto& supports=projections_for(z,height).horizontal;
            vector<Window> windows;
            windows.reserve(supports.size());
            size_t vertices=moving.outer.size();
            for (const auto& hole : moving.holes) vertices+=hole.size();
            const double x=max({width,abs(footprint.lo.x),abs(footprint.hi.x)});
            const double y=max({depth,abs(footprint.lo.y),abs(footprint.hi.y)});
            const double slack=geometric_epsilon+16*numeric_limits<double>::epsilon()*x*y*vertices;
            const double required=max(0.,support_ratio*poly_area_abs(moving)-slack);
            for (size_t i : supports) {
                const auto& placed=prior[i];
                if (auto window=horizontal_support_window({placed.lo,placed.hi},footprint,required))
                    windows.push_back(*window);
            }
            return windows;
        };
        auto stop=[&] {
            if (cursor && lazy_batch && candidates.size()>=lazy_batch) {
                paused=true;
                return true;
            }
            const auto now=chrono::steady_clock::now();
            if ((!canceled || !canceled->load(memory_order_relaxed)) && now<deadline)
                return false;
            if (interrupted) *interrupted=true;
            paused=true;
            return true;
        };
        auto generate_phase=[&](int current_phase) {
        for (size_t slot=first_slot; slot<past_slot; ++slot) {
            if (batch_by_part && cursor && !candidates.empty()) {
                cursor->after={slot,0,0,0,0,0};
                cursor->positioned=false;
                cursor->at_type_start=true;
                paused=true;
                return;
            }
            const size_t type=cursor || geometric_packing ? lazy_type_order[slot] : slot;
            if (probe_target_type && type!=*probe_target_type) continue;
            if (!remaining[type] || (current_phase>=0 && input.parts[type].phase!=current_phase)) continue;
            if (diagnostics) diagnostics->ensure_forms(shapes[type].size());
            if (retain && visited_type!=type) {
                visited_type=type;
                emitted.clear();
            }
            const bool filter=rectangular_cavity_filter && min_contact_faces==3 &&
                !allow_endpoint_anchor && square.side==0 &&
                input.parts[type].versions.front().shape.kind==ShapeDef::Kind::Box;
            map<vector<int64_t>,size_t> attempted;
            const bool same_slot=from && slot==(*from)[0];
            for (size_t fi=same_slot ? (*from)[1] : 0; fi<shapes[type].size(); ++fi) {
                if (diagnostics) diagnostics->set_form(fi);
                const auto& form=shapes[type][fi];
                vector<double> clearance_levels;
                if (geometric_packing) {
                    clearance_levels=levels;
                    for (const auto& tile : prior) {
                        const double below=tile.z-form.height;
                        if (below>=0 && height_ok(below+form.height)) clearance_levels.push_back(below);
                        if (critical_z_alignments) {
                            if (tile.z>=0 && height_ok(tile.z+form.height)) clearance_levels.push_back(tile.z);
                            const double top_aligned=tile.top()-form.height;
                            if (top_aligned>=0 && height_ok(top_aligned+form.height)) clearance_levels.push_back(top_aligned);
                        }
                    }
                    sort(clearance_levels.begin(),clearance_levels.end());
                    clearance_levels.erase(unique(clearance_levels.begin(),clearance_levels.end()),clearance_levels.end());
                }
                const auto& allowed_levels=geometric_packing ? clearance_levels : levels;
                for (size_t zi=same_slot && fi==(*from)[1] ? (*from)[2] : 0; zi<allowed_levels.size(); ++zi) {
                if (stop()) return;
                const double z=allowed_levels[zi];
                const bool same_level=same_slot && fi==(*from)[1] && zi==(*from)[2];
                if ((at_floor_only[type] && z!=0) || !height_ok(z+form.height)) continue;
                const bool needs_horizontal=nominal_three_contacts &&
                    !probe_ignore_horizontal_support && abs(z)>=geometric_epsilon;
                vector<const Surface*> anchors;
                for (const auto& target : targets) {
                    if (!may_overlap_vertically(target,z,form.height)) continue;
                    if (target.owner!=numeric_limits<size_t>::max() &&
                        !target_line_is_exposed(target.a,target.b,target.normal,target.owner,
                                                z,form.height,prior)) {
                        contour_target_anchors_buried_filtered.fetch_add(1,memory_order_relaxed);
                        continue;
                    }
                    anchors.push_back(&target);
                }
                optional<size_t> slice;
                bool slice_ready=false;
                auto yaw_key_for=[&](double c,double s,bool plain) -> optional<CavityMemo::Yaw> {
                    if (!reuse_empty_yaws) return nullopt;
                    if (!slice_ready) {
                        // With wide-contact ranking, vertical overlap changes
                        // scores. Feasibility depends on each piece's role.
                        CavityMemo::Slice environment;
                        for (size_t wall=0;wall<walls.size();++wall)
                            if (may_overlap_vertically(walls[wall],z,form.height)) environment.first|=1U<<wall;
                        if (nominal_three_contacts && !needs_horizontal) environment.first|=1U<<walls.size();
                        for (const auto& piece : prior) {
                            const double overlap=min(z+form.height,piece.top())-max(z,piece.z);
                            const unsigned side_contact=overlap>geometric_epsilon ? 1U : 0U;
                            const unsigned box_alignment=!nominal_three_contacts && overlap>=-geometric_epsilon ? 2U : 0U;
                            const unsigned horizontal=needs_horizontal && touches_horizontal_plane(z,form.height,piece) ? 4U : 0U;
                            if (const unsigned roles=side_contact|box_alignment|horizontal)
                                environment.second.emplace_back(piece.geometry,roles);
                        }
                        slice=cavity_memo->slice_id(move(environment));
                        slice_ready=true;
                    }
                    if (!slice) return nullopt;
                    return CavityMemo::Yaw{*slice,type,fi,c,s,plain};
                };
                // The two interior sides of the specified group envelope guide
                // only its own tiles. They are not physical walls or supports.
                const double side=square.side;
                const double x0=square.origin.x,y0=square.origin.y;
                const double x1=x0+side,y1=y0+side;
                const array<Surface,4> wall_band{{
                    {{{1,0},{x0,0},{x0,depth},x0},0,input.boxH,true,0},
                    {{{-1,0},{x1,depth},{x1,0},-x1},0,input.boxH,true,-width},
                    {{{0,1},{width,y0},{0,y0},y0},0,input.boxH,true,0},
                    {{{0,-1},{0,y1},{width,y1},-y1},0,input.boxH,true,-depth}
                }};
                if (square.wall_band && square.members[type]) {
                    anchors.clear();
                    for (const auto& anchor : wall_band) {
                        double gap=abs(anchor.offset-anchor.physical_wall_offset.value());
                        if (gap<=contact_tol+geometric_epsilon && may_overlap_vertically(anchor,z,form.height))
                            anchors.push_back(&anchor);
                    }
                    for (const auto& target : targets) {
                        if (target.wall) continue;
                        if (!may_overlap_vertically(target,z,form.height)) continue;
                        if (target.owner!=numeric_limits<size_t>::max() &&
                            !target_line_is_exposed(target.a,target.b,target.normal,target.owner,
                                                    z,form.height,prior)) {
                            contour_target_anchors_buried_filtered.fetch_add(1,memory_order_relaxed);
                            continue;
                        }
                        anchors.push_back(&target);
                    }
                }
                const array<Surface,2> guides{{
                    {{{-1,0},{side,side},{side,0},-side},z,z+form.height,false},
                    {{{0,-1},{0,side},{side,side},-side},z,z+form.height,false}
                }};
                if (square.corner_guide && square.members[type])
                    for (const auto& guide : guides) anchors.push_back(&guide);
                vector<Surface> wall_support_alignments;
                if (min_contact_faces==2 && !square.members[type] && z>geometric_epsilon) {
                    for (const auto& wall : walls) {
                        if (!may_overlap_vertically(wall,z,form.height)) continue;
                        set<int64_t> seen_gaps;
                        for (const auto& stand : prior) {
                            if (abs(stand.top()-z)>geometric_epsilon) continue;
                            for (Vec2 q : stand.poly().outer) {
                                double gap=dot2(wall.normal,q)-wall.offset;
                                if (gap<=geometric_epsilon || gap>contact_tol+geometric_epsilon ||
                                    !seen_gaps.insert(mm2um(gap)).second) continue;
                                Vec2 delta=wall.normal*gap;
                                wall_support_alignments.push_back({
                                    {wall.normal,wall.a+delta,wall.b+delta,wall.offset+gap},
                                    wall.z,wall.top,true,wall.offset
                                });
                            }
                        }
                    }
                    for (const auto& wall : wall_support_alignments) anchors.push_back(&wall);
                }
                vector<const WorldTypedContact*> accessible_typed_targets;
                for (const auto& target : typed_targets) {
                    if (min(z+form.height,target.top)-max(z,target.z)<=geometric_epsilon) continue;
                    if (target.owner!=numeric_limits<size_t>::max() &&
                        !target_primitive_is_exposed(target.primitive,target.owner,
                                                     z,form.height,prior)) {
                        contour_typed_targets_buried_filtered.fetch_add(1,memory_order_relaxed);
                        continue;
                    }
                    accessible_typed_targets.push_back(&target);
                }
                auto target_line_equation=[&](const Surface& target) {
                    Vec2 normal=target.normal;
                    const double length=len2(normal);
                    if(length<=geometric_epsilon) return pair<Vec2,double>{{0,0},0};
                    normal=normal/length;
                    return pair<Vec2,double>{normal,
                        target.physical_wall_offset.value_or(target.offset)};
                };
                struct GroupedTargetLine {
                    Vec2 normal{};
                    double distance=0;
                    vector<pair<Vec2,Vec2>> segments;
                    size_t uid=0;
                    Vec2 lo{1e300,1e300},hi{-1e300,-1e300};
                    double tangent_lo=1e300,tangent_hi=-1e300;
                };
                vector<GroupedTargetLine> grouped_target_lines;
                if (use_contour_features) {
                    map<tuple<int64_t,int64_t,int64_t>,size_t> groups;
                    auto quantize_mm=[](double value) {
                        return static_cast<int64_t>(llround(value*1e6));
                    };
                    const size_t group_uid_base=numeric_limits<size_t>::max()/4;
                    for (const Surface* target : anchors) {
                        if (!target || len2(target->b-target->a)<=geometric_epsilon) continue;
                        auto [normal,distance]=target_line_equation(*target);
                        if (len2(normal)<=geometric_epsilon) continue;
                        const auto key=tuple{quantize_mm(normal.x),quantize_mm(normal.y),
                                             quantize_mm(distance)};
                        auto [it,inserted]=groups.try_emplace(key,grouped_target_lines.size());
                        if (inserted) {
                            GroupedTargetLine group;
                            group.normal=normal;
                            group.distance=distance;
                            group.uid=group_uid_base+grouped_target_lines.size();
                            grouped_target_lines.push_back(move(group));
                        }
                        auto& group=grouped_target_lines[it->second];
                        group.segments.emplace_back(target->a,target->b);
                        group.lo.x=min({group.lo.x,target->a.x,target->b.x});
                        group.lo.y=min({group.lo.y,target->a.y,target->b.y});
                        group.hi.x=max({group.hi.x,target->a.x,target->b.x});
                        group.hi.y=max({group.hi.y,target->a.y,target->b.y});
                        const Vec2 tangent=perp_left(normal);
                        group.tangent_lo=min({group.tangent_lo,dot2(tangent,target->a),
                                              dot2(tangent,target->b)});
                        group.tangent_hi=max({group.tangent_hi,dot2(tangent,target->a),
                                              dot2(tangent,target->b)});
                    }
                }
                const auto base_sides=use_contour_features
                    ? feature_anchor_faces(form,use_fitted)
                    : (use_fitted ? form.fitted : anchor_faces(form.poly));
                const auto moving_contacts=use_contour_features
                    ? feature_contact_primitives(form) : shared_ptr<const FeatureContactSet>{};
                const bool has_typed_moving_contacts=moving_contacts &&
                    (moving_contacts->arc_count>0 || moving_contacts->circle_count>0);
                const ContourFeature* moving_circle=whole_circle_feature(form);
                const array level_key{slot,fi,zi};
                if (yaw_list_for!=level_key) {
                    yaw_list_for=level_key;
                    yaw_list.clear();
                    set<pair<int64_t,int64_t>> distinct;
                    size_t raw_normal_pairs=0;
                    auto add_yaw_from_normals=[&](Vec2 moving,Vec2 target) {
                        const double ml=len2(moving),tl=len2(target);
                        if(ml<=geometric_epsilon||tl<=geometric_epsilon) return;
                        moving=moving/ml; target=target/tl;
                        const double c=-dot2(moving,target),s=-cross2(moving,target);
                        ++raw_normal_pairs;
                        const bool fresh=distinct.emplace(mm2um(c),mm2um(s)).second;
                        if(fresh) yaw_list.emplace_back(c,s);
                    };
                    if (is_box_type(type)) {
                        for (const auto& heading : box_planar_headings) {
                            distinct.emplace(mm2um(heading.first),mm2um(heading.second));
                            yaw_list.push_back(heading);
                        }
                    } else if (moving_circle) {
                        // A full circle is rotationally symmetric.  Run its
                        // exact center-contact equations once; typed line/arc
                        // tangency equations replace the old tangent-face list.
                        yaw_list.emplace_back(1.0,0.0);
                    } else {
                        if (geometric_packing && !nominal_three_contacts) for (const auto direction : array<pair<double,double>,4>{
                            pair{1.,0.},pair{0.,1.},pair{-1.,0.},pair{0.,-1.}}) {
                            distinct.emplace(mm2um(direction.first),mm2um(direction.second));
                            yaw_list.push_back(direction);
                        }
                        vector<Vec2> moving_yaw_normals;
                        moving_yaw_normals.reserve(base_sides.size()+16);
                        for (const auto& moving : base_sides) moving_yaw_normals.push_back(moving.normal);
                        if (moving_contacts) for (const auto& contact : moving_contacts->primitives) {
                            if (const auto* arc=std::get_if<ArcContact>(&contact)) {
                                for (double t : {0.0,0.5,1.0}) {
                                    const double angle=arc->start_angle+arc->sweep*t;
                                    moving_yaw_normals.push_back(
                                        Vec2{cos(angle),sin(angle)}*static_cast<double>(arc->side));
                                }
                            }
                        }
                        vector<Vec2> target_yaw_normals;
                        target_yaw_normals.reserve(anchors.size()+typed_targets.size()*3);
                        for (const auto* target : anchors) target_yaw_normals.push_back(target->normal);
                        for (const auto* target_ptr : accessible_typed_targets) {
                            const auto& target=*target_ptr;
                            if (const auto* arc=std::get_if<ArcContact>(&target.primitive)) {
                                for (double t : {0.0,0.5,1.0}) {
                                    const double angle=arc->start_angle+arc->sweep*t;
                                    target_yaw_normals.push_back(
                                        Vec2{cos(angle),sin(angle)}*static_cast<double>(arc->side));
                                }
                            }
                        }
                        contour_yaw_moving_normals_total.fetch_add(moving_yaw_normals.size(),
                                                                    memory_order_relaxed);
                        contour_yaw_target_normals_total.fetch_add(target_yaw_normals.size(),
                                                                    memory_order_relaxed);
                        {
                            auto unique_dirs=[](const vector<Vec2>& normals) {
                                set<pair<int64_t,int64_t>> unique;
                                for(Vec2 normal : normals) {
                                    const double length=len2(normal);
                                    if(length<=geometric_epsilon) continue;
                                    normal=normal/length;
                                    unique.emplace(llround(normal.x*1e3),llround(normal.y*1e3));
                                }
                                return unique.size();
                            };
                            contour_yaw_moving_directions_unique_total.fetch_add(
                                unique_dirs(moving_yaw_normals),memory_order_relaxed);
                            contour_yaw_target_directions_unique_total.fetch_add(
                                unique_dirs(target_yaw_normals),memory_order_relaxed);
                        }
                        const size_t normal_count=max(moving_yaw_normals.size(),target_yaw_normals.size());
                        uint64_t previous_normal_max=contour_yaw_normal_count_max.load(memory_order_relaxed);
                        while(previous_normal_max<normal_count &&
                              !contour_yaw_normal_count_max.compare_exchange_weak(previous_normal_max,
                                  normal_count,memory_order_relaxed)) {}
                        for (const Vec2& moving : moving_yaw_normals)
                            for (const Vec2& target : target_yaw_normals)
                                add_yaw_from_normals(moving,target);
                        if (yaw_list.empty()) yaw_list.emplace_back(1.0,0.0);
                    }
                    contour_yaw_lists_built.fetch_add(1,memory_order_relaxed);
                    contour_yaw_entries_total.fetch_add(yaw_list.size(),memory_order_relaxed);
                    contour_yaw_normal_pairs_raw.fetch_add(raw_normal_pairs,memory_order_relaxed);
                    contour_yaw_quantized_unique_total.fetch_add(distinct.size(),memory_order_relaxed);
                    if(!moving_circle) {
                        // Filled below for this branch only on the next lines;
                        // recorded here to keep cache-build counters together.
                    }
                    uint64_t previous_max=contour_yaw_entries_max.load(memory_order_relaxed);
                    while(previous_max<yaw_list.size() &&
                          !contour_yaw_entries_max.compare_exchange_weak(previous_max,yaw_list.size(),
                                                                        memory_order_relaxed)) {}
                }
                for (size_t yaw=same_level ? (*from)[3] : 0; yaw<yaw_list.size(); ++yaw) {
                    ProfileScope orientation(profile,ProfilePhase::orientation);
                    if (diagnostics) diagnostics->bump(PlacementRejectReason::YawConsidered);
                    if (use_contour_features) contour_yaw_candidates.fetch_add(1,memory_order_relaxed);
                    const bool same_yaw=same_level && yaw==(*from)[3];
                    // A pair is always i<j. (0,0) marks the start of the yaw.
                    const bool resume_pairs=same_yaw && ((*from)[4] || (*from)[5]);
                    if (single_type && !same_yaw) {
                        cursor->after={slot,fi,zi,yaw,0,0};
                        cursor->positioned=true;
                    }
                    if (stop()) return;
                    const array yaw_key{slot,fi,zi,yaw};
                    const auto [c,s]=yaw_list[yaw];
                    optional<CavityMemo::Yaw> empty_key;
                    bool known_empty=false;
                    if (reuse_empty_yaws) {
                        ProfileScope cache(profile,ProfilePhase::empty_cache);
                        empty_key=yaw_key_for(c,s,!nominal_three_contacts && yaw<4);
                        known_empty=empty_key && cavity_memo->empty_yaws.contains(*empty_key);
                    }
                    if (known_empty) {
                        ++cavity_memo->stats.equivalent_empty_yaws;
                        if (diagnostics) diagnostics->bump(PlacementRejectReason::YawKnownEmpty);
                        continue;
                    }
                    auto remember_empty=[&] {
                        if (empty_key && cavity_memo->empty_yaws.size()<65536) {
                            ProfileScope cache(profile,ProfilePhase::empty_cache);
                            cavity_memo->empty_yaws.insert(*empty_key);
                        }
                    };
                    if (prepared_for!=yaw_key) {
                        prepared_for=yaw_key;
                        auto& [rotated,sides,matches,translation_lo,translation_hi,screen,cavity,constraints,pair_index,origins]=cached_yaw.emplace();
                        rotated=rotate(form.poly,c,s);
                        if (use_fitted || filter || geometric_packing) {
                            Vec2 lo=rotated.outer.front(), hi=lo;
                            for (Vec2 q : rotated.outer) {
                                lo.x=min(lo.x,q.x); lo.y=min(lo.y,q.y);
                                hi.x=max(hi.x,q.x); hi.y=max(hi.y,q.y);
                            }
                            translation_lo={-lo.x,-lo.y};
                            translation_hi={width-hi.x,depth-hi.y};
                            if (translation_lo.x>translation_hi.x+geometric_epsilon ||
                                translation_lo.y>translation_hi.y+geometric_epsilon) {
                                if (diagnostics) diagnostics->bump(PlacementRejectReason::YawTranslationNoFit);
                                cached_yaw.reset();
                                continue;
                            }
                            if (cavity_first) {
                                vector<cavity_filter::Window> supports;
                                if (needs_horizontal) supports=horizontal_windows(z,form.height,rotated,{lo,hi});
                                bool horizontal_empty=needs_horizontal && supports.empty();
                                if (!horizontal_empty && cavity_constraints) {
                                    constraints=constraint_translations(type,fi,z,c,s,rotated,{lo,hi},needs_horizontal ? &supports : nullptr);
                                } else if (!horizontal_empty) {
                                    cavity=free_translations(type,fi,z,c,s,rotated,{lo,hi});
                                    if (needs_horizontal && !cavity->empty()) {
                                        ProfileScope horizontal(profile,ProfilePhase::cavity_horizontal_restriction);
                                        cavity->restrict_to(supports);
                                        horizontal_empty=cavity->empty();
                                    }
                                }
                                if (cavity_memo) ++cavity_memo->stats.yaws;
                                if (horizontal_empty || (constraints ? constraints->empty() : cavity->empty())) {
                                    if (diagnostics) diagnostics->bump(horizontal_empty ?
                                        PlacementRejectReason::YawHorizontalSupportEmpty :
                                        PlacementRejectReason::YawCavityEmpty);
                                    if (cavity_memo) {
                                        ++cavity_memo->stats.rejected_yaws;
                                        cavity_memo->stats.rejected_horizontal_yaws+=horizontal_empty;
                                    }
                                    remember_empty();
                                    cached_yaw.reset();
                                    continue;
                                }
                            }
                            if (filter)
                                screen=screen_for(z,form.height,{lo,hi},abs(c)<1e-10 || abs(s)<1e-10);
                        }
                        ProfileScope index(profile,ProfilePhase::contact_index);
                        sides=base_sides;
                        auto turn=[&](Vec2 q) { return Vec2{c*q.x-s*q.y,s*q.x+c*q.y}; };
                        for (auto& side : sides) {
                            side.a=turn(side.a);
                            side.b=turn(side.b);
                            side.normal=turn(side.normal);
                            side.offset=dot2(side.normal,side.a);
                        }
                        for (size_t i=0; i<sides.size(); ++i) for (size_t j=0; j<anchors.size(); ++j) {
                            const auto& anchor=*anchors[j];
                            const bool direction=use_fitted ?
                                contact_bands::directions_match(sides[i],anchor) : opposite(sides[i],anchor);
                            if (!direction || (!rank_wide_contacts &&
                                len2(anchor.b-anchor.a)+geometric_epsilon <
                                  preferred_overlap(anchor)*len2(sides[i].b-sides[i].a))) continue;
                            cavity_filter::Window window{};
                            if (screen || cavity || constraints)
                                window=cavity_filter::translation_window(sides[i],anchor,
                                    anchor.physical_wall_offset.value_or(anchor.offset),contact_tol);
                            if (screen) {
                                ProfileScope check(profile,ProfilePhase::cavity_screen_checks);
                                window=window.intersect(screen->box);
                                if (!screen->possible(window)) {
                                    if (diagnostics) diagnostics->bump(PlacementRejectReason::MatchScreenReject);
                                    continue;
                                }
                            }
                            // Keep the legacy match indices for saved cursors.
                            uint64_t membership=0;
                            if (cavity || constraints) {
                                ProfileScope check(profile,ProfilePhase::cavity_cell_membership);
                                membership=constraints ? constraints->intersecting_cells(window) : cavity->intersecting_cells(window);
                            }
                            matches.push_back({i,j,window,membership});
                            if (diagnostics) diagnostics->bump(PlacementRejectReason::AnchorMatch);
                        }
                        if ((cavity || constraints) && matches.size()>1)
                            pair_index.emplace(matches.size(),[&](size_t i) { return matches[i].cavity_cells; });
                    }
                    if (!cached_yaw) {
                        if (diagnostics) diagnostics->bump(PlacementRejectReason::YawCacheEmpty);
                        continue;
                    }
                    ProfileScope pairs(profile,ProfilePhase::contact_pairs);
                    auto& [rotated,sides,matches,translation_lo,translation_hi,screen,cavity,constraints,pair_index,origins]=*cached_yaw;
                    constexpr size_t rejected=numeric_limits<size_t>::max();
                    map<pair<double,double>,size_t> tried_origins;
                    bool feasible_origin=false;
                    auto add_pose = [&](Vec2 origin,optional<double> third_gap,int preferred,double side_score) {
                        ProfileScope pose(profile,ProfilePhase::pose_validation);
                        if (diagnostics) diagnostics->bump(PlacementRejectReason::PoseAttempt);
                        auto reuse = [&](size_t index) {
                            if (index==rejected) return false;
                            feasible_origin=true;
                            auto& previous=candidates[index];
                            if (third_gap && (!previous.third_gap || *third_gap<*previous.third_gap))
                                previous.third_gap=third_gap;
                            if (tie(preferred,side_score)>
                                tie(previous.preferred_side_contacts,previous.side_overlap_score)) {
                                previous.preferred_side_contacts=preferred;
                                previous.side_overlap_score=side_score;
                            }
                            return true;
                        };
                        size_t* remembered=nullptr;
                        bool* cached_valid=nullptr;
                        if (use_fitted || geometric_packing) {
                            if (origin.x<translation_lo.x-geometric_epsilon || origin.x>translation_hi.x+geometric_epsilon ||
                                origin.y<translation_lo.y-geometric_epsilon || origin.y>translation_hi.y+geometric_epsilon) {
                                if (diagnostics) diagnostics->bump(PlacementRejectReason::PoseOriginBounds);
                                return false;
                            }
                        }
                        if (cavity || constraints) {
                            ProfileScope check(profile,ProfilePhase::cavity_origin_checks);
                            if (!(constraints ? constraints->possible(origin) : cavity->possible(origin))) {
                                if (diagnostics) diagnostics->bump(PlacementRejectReason::PoseCavityReject);
                                if (cavity_memo) ++cavity_memo->stats.rejected_origins;
                                return false;
                            }
                        }
                        if (retain) {
                            const pair position{origin.x,origin.y};
                            if (auto known=origins.find(position); known!=origins.end()) {
                                if (!known->second && diagnostics)
                                    diagnostics->bump(PlacementRejectReason::PoseDuplicateOrigin);
                                feasible_origin|=known->second;
                                return known->second;
                            }
                            if (origins.size()<8192) cached_valid=&origins.try_emplace(position,false).first->second;
                        } else if (use_fitted) {
                            auto [seen,fresh]=tried_origins.try_emplace(pair{origin.x,origin.y},rejected);
                            if (!fresh) return reuse(seen->second);
                            remembered=&seen->second;
                        }
                        Poly world=translate_poly(rotated,origin);
                        Tile tile{type,move(world),z,form.height,third_gap,preferred,side_score};
                        tile.has_profile_pose=true;
                        tile.profile_form_index=fi;
                        tile.profile_c=c;
                        tile.profile_s=s;
                        tile.profile_origin=origin;
#ifdef PACKER_BENCH_CAPTURE_POLYNOMIAL_POSE
                        PACKER_BENCH_CAPTURE_POLYNOMIAL_POSE(form.poly,origin,c,s);
#endif
                        if (use_fitted && !fits(tile,prior,nominal_three_contacts,profile,diagnostics)) {
                            if (diagnostics) diagnostics->bump(PlacementRejectReason::PoseFitReject);
                            return false;
                        }
                        if (retain) {
                            auto key=make_shared<const HashedTileKey>(tile_key(tile,tile.poly()));
                            if (emitted.contains(key)) {
                                if (diagnostics) diagnostics->bump(PlacementRejectReason::PoseDuplicateGeometry);
                                feasible_origin=true;
                                if (cached_valid) *cached_valid=true;
                                return true;
                            }
                            if (!use_fitted && !fits(tile,prior,nominal_three_contacts,profile,diagnostics)) {
                                if (diagnostics) diagnostics->bump(PlacementRejectReason::PoseFitReject);
                                return false;
                            }
                            feasible_origin=true;
                            if (cached_valid) *cached_valid=true;
                            tile.exact_key=move(key);
                            if (emitted.size()<16384) emitted.insert(tile.exact_key);
                            candidates.push_back(move(tile));
                            if (diagnostics) diagnostics->bump(PlacementRejectReason::CandidateAccepted);
                            return true;
                        }
                        auto [entry,inserted]=attempted.try_emplace(tile_key(tile,tile.poly()),rejected);
                        if (!inserted) {
                            if (diagnostics) diagnostics->bump(PlacementRejectReason::PoseDuplicateGeometry);
                            if (remembered) *remembered=entry->second;
                            return reuse(entry->second);
                        }
                        if (!use_fitted && !fits(tile,prior,nominal_three_contacts,profile,diagnostics)) {
                            if (diagnostics) diagnostics->bump(PlacementRejectReason::PoseFitReject);
                            return false;
                        }
                        feasible_origin=true;
                        tile.exact_key=make_shared<const HashedTileKey>(entry->first);
                        entry->second=candidates.size();
                        if (remembered) *remembered=entry->second;
                        candidates.push_back(move(tile));
                        if (diagnostics) diagnostics->bump(PlacementRejectReason::CandidateAccepted);
                        return true;
                    };
                    auto try_pose = [&](const SideFace& u, const Surface& a, Vec2 origin,
                                        optional<double> third_gap=nullopt,
                                        double second_overlap=0, const Surface* second=nullptr) {
                        const double overlap=side_overlap_fraction(u,a,origin,z,form.height,use_fitted);
                        if (!usable_side_contact(overlap,a)) {
                            if (diagnostics) diagnostics->bump(PlacementRejectReason::PairPrimarySideOverlapFail);
                            return false;
                        }
                        int preferred=0;
                        if (rank_wide_contacts) {
                            preferred=overlap+geometric_epsilon>=preferred_overlap(a);
                            if (second && second_overlap+geometric_epsilon>=preferred_overlap(*second)) ++preferred;
                        }
                        return add_pose(origin,third_gap,preferred,rank_wide_contacts ? overlap+second_overlap : 0);
                    };
                    if (geometric_packing && !nominal_three_contacts && yaw<4 && !resume_pairs) {
                        const Vec2 lo=Vec2{}-translation_lo,hi=Vec2{width,depth}-translation_hi;
                        auto plain=[&](double x,double y) { add_pose({x,y},nullopt,0,0); };
                        for (double x : {translation_lo.x,translation_hi.x})
                            for (double y : {translation_lo.y,translation_hi.y}) plain(x,y);
                        for (const auto& placed : prior) {
                            if (stop()) return;
                            if (min(z+form.height,placed.top())-max(z,placed.z)<-geometric_epsilon) continue;
                            for (double x : {placed.lo.x-hi.x,placed.hi.x-lo.x})
                                for (double y : {placed.lo.y-lo.y,placed.hi.y-hi.y}) plain(x,y);
                            for (double y : {placed.lo.y-hi.y,placed.hi.y-lo.y})
                                for (double x : {placed.lo.x-lo.x,placed.hi.x-hi.x}) plain(x,y);
                        }
                    }
                    if (allow_endpoint_anchor) {
                        // Fix the coordinate along a wide contact by aligning an endpoint.
                        for (auto match : matches) {
                            if (stop()) return;
                            const auto& side=sides[match.moving]; const auto& target=*anchors[match.target];
                            for (Vec2 a : {side.a,side.b}) for (Vec2 b : {target.a,target.b}) {
                                ++match_count;
                                try_pose(side,target,b-a);
                            }
                        }
                    }
                    vector<uint64_t> partners;
                    uint64_t previous_membership=0;
                    for (size_t i=resume_pairs ? (*from)[4] : 0; i+1<matches.size(); ++i) {
                        const size_t first=resume_pairs && i==(*from)[4] ? (*from)[5]+1 : i+1;
                        if (first>=matches.size()) continue;
                        if (pair_index && (i&31)==0 && stop()) return;
                        const auto membership=matches[i].cavity_cells;
                        if (pair_index && membership && membership!=previous_membership) {
                            pair_index->select(membership,partners);
                            previous_membership=membership;
                        }
                        auto next_partner=[&](size_t offset) {
                            if (!pair_index) return offset;
                            return membership ? pair_index->next(partners,offset) : matches.size();
                        };
                        size_t counted=first;
                        for (size_t j=next_partner(first);j<matches.size();j=next_partner(j+1)) {
                            if (((j&255)==0 || (cursor && lazy_batch && candidates.size()>=lazy_batch)) && stop()) return;
                            if (cavity_memo) cavity_memo->stats.rejected_pairs+=j-counted;
                            counted=j+1;
                            if (cavity_memo) ++cavity_memo->stats.visited_pairs;
                            if (cursor) {
                                cursor->after={slot,fi,zi,yaw,i,j};
                                cursor->positioned=true;
                            }
                            const auto& u=sides[matches[i].moving]; const auto& v=sides[matches[j].moving];
                            if (diagnostics) diagnostics->bump(PlacementRejectReason::PairConsidered);
                            double det=cross2(u.normal,v.normal);
                            if (abs(det)<1e-9) {
                                if (diagnostics) diagnostics->bump(PlacementRejectReason::PairParallel);
                                continue;
                            }
                            if (screen) {
                                ProfileScope check(profile,ProfilePhase::cavity_screen_checks);
                                if (!screen->possible(matches[i].window.intersect(matches[j].window))) {
                                    if (diagnostics) diagnostics->bump(PlacementRejectReason::PairScreenReject);
                                    continue;
                                }
                            }
                            const auto& a=*anchors[matches[i].target]; const auto& b=*anchors[matches[j].target];
                            if (nominal_three_contacts) {
                                auto face_rank=[&](const Match& match) {
                                    const auto& side=base_sides[match.moving];
                                    const auto& target=*anchors[match.target];
                                    const Vec2 moving_edge=side.b-side.a,target_edge=target.b-target.a;
                                    return tuple{dot2(moving_edge,moving_edge),dot2(target_edge,target_edge),
                                        match.moving,target.a.x,target.a.y,target.b.x,target.b.y,
                                        target.normal.x,target.normal.y,target.offset};
                                };
                                const auto& primary=face_rank(matches[i])>face_rank(matches[j]) ? matches[i] : matches[j];
                                const auto& side=base_sides[primary.moving];
                                const auto& target=*anchors[primary.target];
                                const double yaw_epsilon=5e-6;
                                if (fabs(c+dot2(side.normal,target.normal))>yaw_epsilon ||
                                    fabs(s+cross2(side.normal,target.normal))>yaw_epsilon) {
                                    if (diagnostics) diagnostics->bump(PlacementRejectReason::PairYawFilter);
                                    continue;
                                }
                                const auto origin=[&] {
                                    ProfileScope solve(profile,ProfilePhase::equations);
                                    return contact_bands::nominal_origin(u,a,v,b);
                                }();
                                if (!origin) {
                                    if (diagnostics) diagnostics->bump(PlacementRejectReason::PairOriginSolveFail);
                                    continue;
                                }
                                ++match_count;
                                const double overlap=side_overlap_fraction(v,b,*origin,z,form.height,use_fitted);
                                if (usable_side_contact(overlap,b)) try_pose(u,a,*origin,nullopt,overlap,&b);
                                else if (diagnostics) diagnostics->bump(PlacementRejectReason::PairSecondSideOverlapFail);
                                continue;
                            }
                            if (use_fitted &&
                                (!opposite(u,a) || !opposite(v,b) ||
                                 u.fit_error+v.fit_error+a.fit_error+b.fit_error>geometric_epsilon)) {
                                if (abs(cross2(a.normal,b.normal)) < 1e-6) {
                                    if (diagnostics) diagnostics->bump(PlacementRejectReason::PairFaceNormalsParallel);
                                    continue;
                                }
                                auto first=contact_bands::offset_band(u,a,contact_tol);
                                auto second=contact_bands::offset_band(v,b,contact_tol);
                                if (!first || !second) {
                                    if (diagnostics) diagnostics->bump(PlacementRejectReason::PairContactBandFail);
                                    continue;
                                }
                                ++match_count;
                                const auto domain=[&] {
                                    ProfileScope solve(profile,ProfilePhase::equations);
                                    return contact_bands::translation_domain(*first,*second,a.normal,b.normal,
                                                                             translation_lo,translation_hi);
                                }();
                                if (domain.empty() && diagnostics)
                                    diagnostics->bump(PlacementRejectReason::PairSolveDomainEmpty);
                                bool any_secondary_overlap=false;
                                for (Vec2 origin : domain) {
                                    const double overlap=side_overlap_fraction(v,b,origin,z,form.height,use_fitted);
                                    if (usable_side_contact(overlap,b)) {
                                        any_secondary_overlap=true;
                                        if (try_pose(u,a,origin,nullopt,overlap,&b)) break;
                                    }
                                }
                                if (!any_secondary_overlap && diagnostics)
                                    diagnostics->bump(PlacementRejectReason::PairSecondSideOverlapFail);
                                continue;
                            }
                            const Vec2 origin=[&] {
                                ProfileScope solve(profile,ProfilePhase::equations);
                                double rhs1=dot2(u.normal,a.a-u.a), rhs2=dot2(v.normal,b.a-v.a);
                                return Vec2{(rhs1*v.normal.y-rhs2*u.normal.y)/det,
                                            (u.normal.x*rhs2-v.normal.x*rhs1)/det};
                            }();
                            ++match_count;
                            double second_overlap=side_overlap_fraction(v,b,origin,z,form.height);
                            if (usable_side_contact(second_overlap,b)) {
                                double plane_gap=max(abs(dot2(a.normal,u.a+origin)-a.physical_wall_offset.value_or(a.offset)),
                                                     abs(dot2(b.normal,v.a+origin)-b.physical_wall_offset.value_or(b.offset)));
                                try_pose(u,a,origin,min_contact_faces==2 ? optional<double>(plane_gap) : nullopt,
                                         second_overlap,&b);
                            } else if (diagnostics) {
                                diagnostics->bump(PlacementRejectReason::PairSecondSideOverlapFail);
                            }
                        }
                        if (pair_index) {
                            if (cavity_memo) cavity_memo->stats.rejected_pairs+=matches.size()-counted;
                            if (cursor) {
                                cursor->after={slot,fi,zi,yaw,i,matches.size()-1};
                                cursor->positioned=true;
                            }
                        }
                    }
                    if (min_contact_faces==2 && !prior.empty()) {
                        for (auto match : matches) {
                            if (stop()) return;
                            const auto& side=sides[match.moving]; const auto& target=*anchors[match.target];
                            auto slide=contact_slide(rotated,side,target,z,form.height,type);
                            if (!slide) {
                                if (diagnostics) diagnostics->bump(PlacementRejectReason::PairContactBandFail);
                                continue;
                            }
                            auto free=legal_ranges(rotated,*slide,z,form.height,prior);
                            for (const auto& other : sides) {
                                if (abs(cross2(side.normal,other.normal))<1e-9) continue;
                                for (const auto& third : targets) {
                                    if (!opposite(other,third)) continue;
                                    double base=dot2(third.normal,other.a+slide->offset)-third.offset;
                                    double rate=dot2(third.normal,slide->direction);
                                    for (auto band : free) {
                                        if (!clip_overlap(band,other,third,*slide,z,form.height) ||
                                            !clip(band,base,rate,0,numeric_limits<double>::infinity())) continue;
                                        double u=rate>=0 ? band.first : band.second;
                                        ++match_count;
                                        Vec2 origin=slide->offset+slide->direction*u;
                                        double overlap=rank_wide_contacts ?
                                            side_overlap_fraction(other,third,origin,z,form.height) : 0;
                                        try_pose(side,target,origin,max(0.0,base+rate*u),overlap,&third);
                                    }
                                }
                            }
                        }
                    }
                    if (single_side_contact_fallback && candidates.empty() &&
                        prior.size()>=single_side_contact_fallback_min_depth) {
                        // Relaxed construction: a normal three-face pose was not
                        // found for this yaw.  Slide along each single lateral
                        // contact.  legal_ranges() already intersects collision-
                        // free intervals with exact coplanar support intervals.
                        // Interval endpoints are obstacle/contact boundaries, not
                        // fixed 1-degree/1-mm sampling.
                        size_t fallback_added=0;
                        constexpr size_t max_fallback_per_yaw=32;
                        for (auto match : matches) {
                            if (stop() || fallback_added>=max_fallback_per_yaw) break;
                            const auto& side=sides[match.moving];
                            const auto& target=*anchors[match.target];
                            auto slide=contact_slide(rotated,side,target,z,form.height,type);
                            if (!slide) continue;
                            auto free=legal_ranges(rotated,*slide,z,form.height,prior);
                            for (const auto& interval : free) {
                                if (stop() || fallback_added>=max_fallback_per_yaw) break;
                                const double lo=interval.first,hi=interval.second;
                                if (hi<lo) continue;
                                vector<double> samples{lo,hi};
                                if (hi-lo>1e-6) samples.push_back((lo+hi)*.5);
                                for (double u : samples) {
                                    if (stop() || fallback_added>=max_fallback_per_yaw) break;
                                    Vec2 origin=slide->offset+slide->direction*u;
                                    if (try_pose(side,target,origin)) ++fallback_added;
                                }
                            }
                        }
                    }
                    // Typed line/arc/circle contact backend.  A single contact
                    // contributes one algebraic constraint on the translation;
                    // every pair of distinct target faces is solved with the
                    // common line-line / line-circle / circle-circle kernel.
                    // Arc span membership and finite-segment membership are
                    // checked directly on the primitives.  No arc is expanded
                    // into tangent SideFaces here.
                    const bool needs_typed_block=has_typed_moving_contacts || !typed_targets.empty();
                    if(use_contour_features && !needs_typed_block)
                        contour_typed_blocks_skipped_no_typed.fetch_add(1,memory_order_relaxed);
                    if (use_contour_features && needs_typed_block) {
                        contour_typed_blocks.fetch_add(1,memory_order_relaxed);
                        struct TypedConstraint {
                            ContactLocus locus;
                            size_t target_uid=0;
                            int moving_type=0; // 1 line, 2 arc, 3 circle
                            int target_type=0;
                            Vec2 target_lo{},target_hi{};
                            Vec2 origin_lo{},origin_hi{};
                            std::function<bool(Vec2)> valid;
                        };
                        vector<TypedConstraint> typed_constraints;
                        Vec2 move_lo=rotated.outer.front(),move_hi=move_lo;
                        for(Vec2 point : rotated.outer) {
                            move_lo.x=min(move_lo.x,point.x); move_lo.y=min(move_lo.y,point.y);
                            move_hi.x=max(move_hi.x,point.x); move_hi.y=max(move_hi.y,point.y);
                        }
                        Vec2 reachable_lo{},reachable_hi{};
                        bool have_reachable=false;
                        Vec2 cavity_lo{},cavity_hi{};
                        if(cavity && cavity->bounding_box(cavity_lo,cavity_hi)) have_reachable=true;
                        else if(constraints && constraints->bounding_box(cavity_lo,cavity_hi)) have_reachable=true;
                        if(have_reachable) {
                            const double reach_margin=20.0+2.0*contact_tol;
                            reachable_lo=cavity_lo+move_lo-Vec2{reach_margin,reach_margin};
                            reachable_hi=cavity_hi+move_hi+Vec2{reach_margin,reach_margin};
                        }
                        auto box_overlap=[&](Vec2 alo,Vec2 ahi,Vec2 blo,Vec2 bhi) {
                            return alo.x<=bhi.x && alo.y<=bhi.y && blo.x<=ahi.x && blo.y<=ahi.y;
                        };
                        vector<const GroupedTargetLine*> local_grouped_target_lines;
                        if(have_reachable) {
                            for(const auto& group : grouped_target_lines)
                                if(box_overlap(group.lo,group.hi,reachable_lo,reachable_hi))
                                    local_grouped_target_lines.push_back(&group);
                        } else {
                            for(const auto& group : grouped_target_lines)
                                local_grouped_target_lines.push_back(&group);
                        }
                        vector<const WorldTypedContact*> local_typed_targets;
                        for(const auto* target_ptr : accessible_typed_targets) {
                            const auto& target=*target_ptr;
                            if(have_reachable &&
                               !box_overlap(target.bounds_lo,target.bounds_hi,
                                            reachable_lo,reachable_hi)) continue;
                            local_typed_targets.push_back(&target);
                        }
                        auto segment_contains=[&](Vec2 point,Vec2 a,Vec2 b,double slack) {
                            const Vec2 edge=b-a;
                            const double edge2=dot2(edge,edge);
                            if(edge2<=geometric_epsilon*geometric_epsilon) return false;
                            const double t=dot2(point-a,edge)/edge2;
                            const double projection_slack=slack/max(sqrt(edge2),geometric_epsilon);
                            return t>=-projection_slack && t<=1.0+projection_slack;
                        };
                        auto primitive_slack=[](const ContactPrimitive& primitive) {
                            return visit([](const auto& contact) {
                                return max(1e-6,contact.max_error+1e-6);
                            },primitive);
                        };
                        auto add_constraint=[&](TypedConstraint constraint) {
                            contour_typed_contact_relations_examined.fetch_add(1,memory_order_relaxed);
                            if(constraint.moving_type==2&&constraint.target_type==1)
                                contour_typed_match_arc_line.fetch_add(1,memory_order_relaxed);
                            else if(constraint.moving_type==1&&constraint.target_type==2)
                                contour_typed_match_line_arc.fetch_add(1,memory_order_relaxed);
                            else if(constraint.moving_type==2&&constraint.target_type==2)
                                contour_typed_match_arc_arc.fetch_add(1,memory_order_relaxed);
                            else if((constraint.moving_type==3&&constraint.target_type==1)||
                                    (constraint.moving_type==1&&constraint.target_type==3))
                                contour_typed_match_circle_line.fetch_add(1,memory_order_relaxed);
                            else if((constraint.moving_type==3&&constraint.target_type==2)||
                                    (constraint.moving_type==2&&constraint.target_type==3))
                                contour_typed_match_circle_arc.fetch_add(1,memory_order_relaxed);
                            else if(constraint.moving_type==3&&constraint.target_type==3)
                                contour_typed_match_circle_circle.fetch_add(1,memory_order_relaxed);
                            constraint.origin_lo.x=max(constraint.origin_lo.x,translation_lo.x);
                            constraint.origin_lo.y=max(constraint.origin_lo.y,translation_lo.y);
                            constraint.origin_hi.x=min(constraint.origin_hi.x,translation_hi.x);
                            constraint.origin_hi.y=min(constraint.origin_hi.y,translation_hi.y);
                            if(constraint.origin_lo.x>constraint.origin_hi.x+geometric_epsilon ||
                               constraint.origin_lo.y>constraint.origin_hi.y+geometric_epsilon) {
                                contour_typed_origin_bounds_rejected.fetch_add(1,memory_order_relaxed);
                                return;
                            }
                            if(cavity || constraints) {
                                cavity_filter::Window window{constraint.origin_lo,constraint.origin_hi};
                                const uint64_t cells=constraints ?
                                    constraints->intersecting_cells(window) :
                                    cavity->intersecting_cells(window);
                                if(!cells) {
                                    contour_typed_matches_cavity_rejected.fetch_add(1,memory_order_relaxed);
                                    return;
                                }
                            }
                            contour_typed_matches_attempted.fetch_add(1,memory_order_relaxed);
                            contour_typed_matches_considered.fetch_add(1,memory_order_relaxed);
                            typed_constraints.push_back(move(constraint));
                        };
                        auto make_contact_locus=[&](Vec2 normal,double rhs) {
                            return ContactLocus::line(normal,rhs);
                        };
                        auto line_origin_bounds=[&](Vec2 normal,double rhs,double tangent_lo,
                                                   double tangent_hi,double slack) {
                            const Vec2 tangent=perp_left(normal);
                            const double normal_lo=rhs-slack,normal_hi=rhs+slack;
                            const double tangent_lo2=tangent_lo-slack,tangent_hi2=tangent_hi+slack;
                            Vec2 lo{1e300,1e300},hi{-1e300,-1e300};
                            for(double nv : {normal_lo,normal_hi}) for(double tv : {tangent_lo2,tangent_hi2}) {
                                const Vec2 origin=normal*nv+tangent*tv;
                                lo.x=min(lo.x,origin.x); lo.y=min(lo.y,origin.y);
                                hi.x=max(hi.x,origin.x); hi.y=max(hi.y,origin.y);
                            }
                            return pair<Vec2,Vec2>{lo,hi};
                        };
                        // Moving arc/circle against a target line segment.
                        if (moving_contacts && !anchors.empty()) {
                            for (const auto& moving_contact : moving_contacts->primitives) {
                                if (holds_alternative<LineContact>(moving_contact)) continue;
                                const ContactPrimitive moved=transform_contact(moving_contact,c,s,Vec2{});
                                const double mslack=primitive_slack(moved);
                                if (const auto* circle=std::get_if<CircleContact>(&moved)) {
                                    const int side=circle->side>=0 ? 1 : -1;
                                    const double radius=circle->radius+mslack;
                                    for (const auto* group_ptr : local_grouped_target_lines) {
                                        const auto& group=*group_ptr;
                                        const Vec2 normal=group.normal;
                                        const double rhs=group.distance-dot2(normal,circle->center)+side*radius;
                                        ContactLocus locus=make_contact_locus(normal,rhs);
                                        auto segments=group.segments;
                                        const double slack=max(mslack,1e-6);
                                        auto valid=[=](Vec2 origin) {
                                            const Vec2 point=origin+circle->center-normal*(side*radius);
                                            for (const auto& [a,b] : segments)
                                                if(segment_contains(point,a,b,slack)) return true;
                                            return false;
                                        };
                                        const Vec2 tangent=perp_left(normal);
                                        const auto [origin_lo,origin_hi]=line_origin_bounds(normal,rhs,
                                            group.tangent_lo-dot2(tangent,circle->center),
                                            group.tangent_hi-dot2(tangent,circle->center),slack);
                                        add_constraint({move(locus),group.uid,3,1,group.lo,group.hi,
                                                        origin_lo,origin_hi,move(valid)});
                                    }
                                } else if (const auto* arc=std::get_if<ArcContact>(&moved)) {
                                    const int side=arc->side>=0 ? 1 : -1;
                                    const double radius=arc->radius+mslack;
                                    const double angular_slack=max(1e-6,mslack/max(arc->radius,1e-6));
                                    for (const auto* group_ptr : local_grouped_target_lines) {
                                        const auto& group=*group_ptr;
                                        const Vec2 normal=group.normal;
                                        const Vec2 local_radial=unrotate_vec2(normal*(-static_cast<double>(side)),c,s);
                                        const double local_angle=atan2(local_radial.y,local_radial.x);
                                        if(!angle_on_arc(local_angle,*arc,angular_slack)) continue;
                                        const double rhs=group.distance-dot2(normal,arc->center)+side*radius;
                                        ContactLocus locus=make_contact_locus(normal,rhs);
                                        auto segments=group.segments;
                                        const double slack=max(mslack,1e-6);
                                        auto valid=[=](Vec2 origin) {
                                            const Vec2 point=origin+arc->center-normal*(side*radius);
                                            for (const auto& [a,b] : segments)
                                                if(segment_contains(point,a,b,slack)) return true;
                                            return false;
                                        };
                                        const Vec2 tangent=perp_left(normal);
                                        const auto [origin_lo,origin_hi]=line_origin_bounds(normal,rhs,
                                            group.tangent_lo-dot2(tangent,arc->center),
                                            group.tangent_hi-dot2(tangent,arc->center),slack);
                                        add_constraint({move(locus),group.uid,2,1,group.lo,group.hi,
                                                        origin_lo,origin_hi,move(valid)});
                                    }
                                }
                            }
                        }
                        // Moving line against a target arc/circle primitive.
                        for (const auto& side : sides) {
                            const Vec2 normal=side.normal;
                            for (const auto* target_ptr : local_typed_targets) {
                                const auto& target=*target_ptr;
                                if (const auto* arc=std::get_if<ArcContact>(&target.primitive)) {
                                    const int target_side=arc->side>=0 ? 1 : -1;
                                    const double tslack=primitive_slack(target.primitive);
                                    const double radius=arc->radius+tslack;
                                    const Vec2 radial=normal*(-static_cast<double>(target_side));
                                    const double angle=atan2(radial.y,radial.x);
                                    const double angular_slack=max(1e-6,tslack/max(arc->radius,1e-6));
                                    if(!angle_on_arc(angle,*arc,angular_slack)) continue;
                                    const Vec2 point=arc->center+radial*radius;
                                    const double rhs=dot2(normal,point)-dot2(normal,side.a);
                                    ContactLocus locus=make_contact_locus(normal,rhs);
                                    Vec2 a=side.a,b=side.b;
                                    const double slack=max(tslack,1e-6);
                                    auto valid=[=](Vec2 origin) {
                                        return segment_contains(point,a+origin,b+origin,slack);
                                    };
                                    const Vec2 tangent=perp_left(normal);
                                    const auto [origin_lo,origin_hi]=line_origin_bounds(normal,rhs,
                                        min(dot2(tangent,point-a),dot2(tangent,point-b)),
                                        max(dot2(tangent,point-a),dot2(tangent,point-b)),slack);
                                    add_constraint({move(locus),target.target_uid,1,2,target.bounds_lo,
                                                    target.bounds_hi,origin_lo,origin_hi,move(valid)});
                                } else if (const auto* circle=std::get_if<CircleContact>(&target.primitive)) {
                                    const int target_side=circle->side>=0 ? 1 : -1;
                                    const double tslack=primitive_slack(target.primitive);
                                    const double radius=circle->radius+tslack;
                                    const Vec2 radial=normal*(-static_cast<double>(target_side));
                                    const Vec2 point=circle->center+radial*radius;
                                    const double rhs=dot2(normal,point)-dot2(normal,side.a);
                                    ContactLocus locus=make_contact_locus(normal,rhs);
                                    Vec2 a=side.a,b=side.b;
                                    const double slack=max(tslack,1e-6);
                                    auto valid=[=](Vec2 origin) {
                                        return segment_contains(point,a+origin,b+origin,slack);
                                    };
                                    const Vec2 tangent=perp_left(normal);
                                    const auto [origin_lo,origin_hi]=line_origin_bounds(normal,rhs,
                                        min(dot2(tangent,point-a),dot2(tangent,point-b)),
                                        max(dot2(tangent,point-a),dot2(tangent,point-b)),slack);
                                    add_constraint({move(locus),target.target_uid,1,3,target.bounds_lo,
                                                    target.bounds_hi,origin_lo,origin_hi,move(valid)});
                                }
                            }
                        }
                        // Moving arc/circle against target arc/circle.  The
                        // relative-centre distance is a circle locus for the
                        // translation origin; side signs select external versus
                        // internal tangency.
                        if (moving_contacts) for (const auto& moving_contact : moving_contacts->primitives) {
                            if (holds_alternative<LineContact>(moving_contact)) continue;
                            const ContactPrimitive moved=transform_contact(moving_contact,c,s,Vec2{});
                            for (const auto* target_ptr : local_typed_targets) {
                                const auto& target=*target_ptr;
                                const int moving_type=holds_alternative<ArcContact>(moved)?2:3;
                                const int target_type=holds_alternative<ArcContact>(target.primitive)?2:3;
                                Vec2 moving_center{},target_center{};
                                double moving_radius=0,target_radius=0;
                                int moving_side=1,target_side=1;
                                const ArcContact* moving_arc=std::get_if<ArcContact>(&moved);
                                const CircleContact* moving_circle=std::get_if<CircleContact>(&moved);
                                const ArcContact* target_arc=std::get_if<ArcContact>(&target.primitive);
                                const CircleContact* target_circle=std::get_if<CircleContact>(&target.primitive);
                                if(moving_arc) {
                                    moving_center=moving_arc->center; moving_radius=moving_arc->radius;
                                    moving_side=moving_arc->side>=0?1:-1;
                                } else if(moving_circle) {
                                    moving_center=moving_circle->center; moving_radius=moving_circle->radius;
                                    moving_side=moving_circle->side>=0?1:-1;
                                } else continue;
                                if(target_arc) {
                                    target_center=target_arc->center; target_radius=target_arc->radius;
                                    target_side=target_arc->side>=0?1:-1;
                                } else if(target_circle) {
                                    target_center=target_circle->center; target_radius=target_circle->radius;
                                    target_side=target_circle->side>=0?1:-1;
                                } else continue;
                                const double mslack=primitive_slack(moved);
                                const double tslack=primitive_slack(target.primitive);
                                if(moving_arc && target_arc) {
                                    const double normal_angular_slack=max(1e-6,
                                        max(mslack/max(moving_arc->radius,1e-6),
                                            tslack/max(target_arc->radius,1e-6)));
                                    if(!arc_normal_spans_can_oppose(*moving_arc,*target_arc,
                                                                   normal_angular_slack)) {
                                        contour_typed_arc_arc_normal_rejected.fetch_add(
                                            1,memory_order_relaxed);
                                        continue;
                                    }
                                }
                                moving_radius+=mslack; target_radius+=tslack;
                                const bool same_side=moving_side==target_side;
                                const double signed_radius=moving_radius+(same_side?target_radius:-target_radius);
                                const double expected=fabs(signed_radius);
                                if(expected<=geometric_epsilon) continue;
                                ContactLocus locus=ContactLocus::circle(target_center-moving_center,expected);
                                const double moving_angular_slack=max(1e-6,mslack/max(moving_radius,1e-6));
                                const double target_angular_slack=max(1e-6,tslack/max(target_radius,1e-6));
                                auto valid=[=](Vec2 origin) {
                                    const Vec2 cm=origin+moving_center;
                                    const Vec2 delta=cm-target_center;
                                    const double distance=len2(delta);
                                    if(fabs(distance-expected)>max(1e-5,1e-7*max(1.0,expected))) return false;
                                    const Vec2 moving_radial=(target_center-cm)/signed_radius;
                                    if(moving_arc) {
                                        const Vec2 local=unrotate_vec2(moving_radial,c,s);
                                        if(!angle_on_arc(atan2(local.y,local.x),*moving_arc,moving_angular_slack)) return false;
                                    }
                                    const Vec2 point=cm+moving_radial*moving_radius;
                                    const Vec2 target_radial=point-target_center;
                                    if(target_arc) {
                                        if(len2(target_radial)<=geometric_epsilon) return false;
                                        if(!angle_on_arc(atan2(target_radial.y,target_radial.x),*target_arc,
                                                         target_angular_slack)) return false;
                                    }
                                    return true;
                                };
                                const double origin_slack=expected+max(1e-5,contact_tol);
                                const Vec2 origin_lo=locus.center-Vec2{origin_slack,origin_slack};
                                const Vec2 origin_hi=locus.center+Vec2{origin_slack,origin_slack};
                                add_constraint({move(locus),target.target_uid,moving_type,target_type,
                                                target.bounds_lo,target.bounds_hi,origin_lo,origin_hi,
                                                move(valid)});
                            }
                        }
                        auto bump_typed_pair=[&](const TypedConstraint& first,
                                                 const TypedConstraint& second) {
                            auto has=[&](int moving_type,int target_type) {
                                return (first.moving_type==moving_type && first.target_type==target_type) ||
                                       (second.moving_type==moving_type && second.target_type==target_type);
                            };
                            if(has(1,2)) contour_typed_line_arc.fetch_add(1,memory_order_relaxed);
                            else if(has(2,1)) contour_typed_arc_line.fetch_add(1,memory_order_relaxed);
                            else if(has(2,2)) contour_typed_arc_arc.fetch_add(1,memory_order_relaxed);
                            else if(has(3,1)||has(1,3))
                                contour_typed_circle_line.fetch_add(1,memory_order_relaxed);
                            else if(has(3,2)||has(2,3))
                                contour_typed_circle_arc.fetch_add(1,memory_order_relaxed);
                            else if(has(3,3))
                                contour_typed_circle_circle.fetch_add(1,memory_order_relaxed);
                        };
                        contour_typed_constraints_total.fetch_add(typed_constraints.size(),memory_order_relaxed);
                        if(!typed_constraints.empty()) {
                            contour_typed_yaws_with_constraints.fetch_add(1,memory_order_relaxed);
                            uint64_t previous_constraints_max=
                                contour_typed_constraints_max.load(memory_order_relaxed);
                            while(previous_constraints_max<typed_constraints.size() &&
                                  !contour_typed_constraints_max.compare_exchange_weak(
                                      previous_constraints_max,typed_constraints.size(),
                                      memory_order_relaxed)) {}
                        }
                        const double move_width=move_hi.x-move_lo.x;
                        const double move_height=move_hi.y-move_lo.y;
                        const double move_diagonal=hypot(move_width,move_height);
                        // Both target contact points must lie on the moving
                        // footprint, so their separation cannot exceed its
                        // diameter, and their axis differences cannot exceed
                        // the moved bounding box.  Fitted-feature error and
                        // contact tolerance only widen these necessary
                        // conditions; they never prune a geometrically possible
                        // two-contact pose.
                        const double contact_reach=move_diagonal+2.0*contact_tol+20.0;
                        size_t typed_pairs_since_stop=0;
                        uint64_t typed_pair_checks_this_yaw=0;
                        for(size_t i=0;i<typed_constraints.size();++i) {
                            for(size_t j=i+1;j<typed_constraints.size();++j) {
                                if(typed_constraints[i].target_uid==typed_constraints[j].target_uid) continue;
                                if((++typed_pairs_since_stop&255)==0 && stop()) return;
                                const auto& first=typed_constraints[i];
                                const auto& second=typed_constraints[j];
                                if(first.locus.kind==ContactLocus::Kind::Line &&
                                   second.locus.kind==ContactLocus::Kind::Line &&
                                   fabs(cross2(first.locus.normal,second.locus.normal))<1e-9)
                                    continue;
                                if(first.locus.kind==ContactLocus::Kind::Circle &&
                                   second.locus.kind==ContactLocus::Kind::Circle &&
                                   dist2(first.locus.center,second.locus.center)<=1e-9 &&
                                   fabs(first.locus.radius-second.locus.radius)<=1e-9)
                                    continue;
                                const double dx=max({0.0,first.target_lo.x-second.target_hi.x,
                                                     second.target_lo.x-first.target_hi.x});
                                const double dy=max({0.0,first.target_lo.y-second.target_hi.y,
                                                     second.target_lo.y-first.target_hi.y});
                                if(hypot(dx,dy)>contact_reach ||
                                   dx>move_width+2.0*contact_tol+20.0 ||
                                   dy>move_height+2.0*contact_tol+20.0 ||
                                   first.origin_lo.x>second.origin_hi.x+1e-6 ||
                                   second.origin_lo.x>first.origin_hi.x+1e-6 ||
                                   first.origin_lo.y>second.origin_hi.y+1e-6 ||
                                   second.origin_lo.y>first.origin_hi.y+1e-6) {
                                    contour_typed_pairs_spatially_rejected.fetch_add(1,memory_order_relaxed);
                                    continue;
                                }
                                contour_typed_pairs_considered.fetch_add(1,memory_order_relaxed);
                                ++typed_pair_checks_this_yaw;
                                contour_typed_pair_checks_total.fetch_add(1,memory_order_relaxed);
                                ++match_count;
                                bump_typed_pair(typed_constraints[i],typed_constraints[j]);
                                auto origins=solve_contact_loci(typed_constraints[i].locus,
                                                                typed_constraints[j].locus);
                                for(Vec2 origin : origins) {
                                    if(!isfinite(origin.x)||!isfinite(origin.y)) continue;
                                    if(!typed_constraints[i].valid(origin)||!typed_constraints[j].valid(origin)) continue;
                                    contour_typed_origins_emitted.fetch_add(1,memory_order_relaxed);
                                    add_pose(origin,nullopt,0,0);
                                }
                            }
                        }
                        if(typed_pair_checks_this_yaw) {
                            uint64_t previous_pairs_max=contour_typed_pair_checks_max.load(memory_order_relaxed);
                            while(previous_pairs_max<typed_pair_checks_this_yaw &&
                                  !contour_typed_pair_checks_max.compare_exchange_weak(
                                      previous_pairs_max,typed_pair_checks_this_yaw,
                                      memory_order_relaxed)) {}
                        }
                    }
                    if (!resume_pairs && !feasible_origin) {
                        if (diagnostics) diagnostics->bump(PlacementRejectReason::YawNoFeasibleOrigin);
                        remember_empty();
                    }
                }
            }
            }
        }
        };
        generate_phase(cursor || geometric_packing ? -1 : phase);
        if (cursor) cursor->finished=!paused;
        if (!cursor && !exact_only && fixed_support_fallback && phase==0 && candidates.empty() && !stop())
            generate_phase(1);
        return candidates;
    }

    Json encode(const Layout& layout) const {
        Json items(Json::Array{});
        for (const auto& t : layout) {
            Json points(Json::Array{});
            for (Vec2 q : t.poly().outer) points.push_back(Json::Array{q.x,q.y});
            Json entry=Json::Object{{"type_id",input.parts[t.type].id},{"outer_mm",move(points)},
                {"z_mm",t.z},{"height_mm",t.height}};
            if (t.poly().curve)
                entry["curve_profile"]=curve_profile_to_json(*t.poly().curve);
            if (!t.poly().holes.empty()) {
                Json holes(Json::Array{});
                for (const auto& ring : t.poly().holes) {
                    Json vertices(Json::Array{});
                    for (Vec2 q : ring) vertices.push_back(Json::Array{q.x,q.y});
                    holes.push_back(move(vertices));
                }
                entry["holes_mm"]=move(holes);
            }
            if (t.third_gap) entry["third_face_gap_mm"]=*t.third_gap;
            if (t.has_profile_pose) {
                entry["form_index"]=static_cast<int64_t>(t.profile_form_index);
                entry["rotation_deg"]=atan2(t.profile_s,t.profile_c)*180.0/PI;
                entry["position_mm"]=Json::Array{t.profile_origin.x,t.profile_origin.y,t.z};
            }
            if (rank_wide_contacts) {
                entry["preferred_side_contacts"]=t.preferred_side_contacts;
                entry["side_overlap_score"]=t.side_overlap_score;
            }
            items.push_back(move(entry));
        }
        return items;
    }

    Tile decode_tile(const Json& item) const {
        auto type=find_if(input.parts.begin(),input.parts.end(),[&](const PartType& p) {
            return p.id==item.at("type_id").s();
        });
        if (type==input.parts.end()) throw runtime_error("CHECKPOINT: unknown face-tiling type");
        Poly poly;
        if (item.at("curve_profile").is_obj()) {
            curve_geom::Profile profile;
            string why;
            if (!curve_profile_from_json(item.at("curve_profile"),profile,why))
                throw runtime_error("CHECKPOINT: invalid curve profile: "+why);
            poly=make_poly_from_curve(profile,g_curve_mesh_tolerance_mm);
        } else {
            // Legacy checkpoints stored only a derived point outline. Rebuild
            // the curve model as explicit line edges.
            vector<Vec2> outer=read_points(item.at("outer_mm"),"checkpoint outline");
            ensure_winding(outer,true);
            vector<vector<Vec2>> holes;
            for (const auto& ring : item.at("holes_mm").a()) {
                auto hole=read_points(ring,"checkpoint hole");
                ensure_winding(hole,false);
                holes.push_back(move(hole));
            }
            auto profile=curve_geom::profile_from_point_rings(outer,holes);
            curve_geom::normalize_profile_winding(profile);
            poly=make_poly_from_curve(profile,g_curve_mesh_tolerance_mm);
        }
        Tile tile{static_cast<size_t>(type-input.parts.begin()),move(poly),
            item.at("z_mm").n(0),item.at("height_mm").n(layered ? -1 : thickness),
            item.at("third_face_gap_mm").is_num() ?
                optional<double>(item.at("third_face_gap_mm").n()) : nullopt,
            static_cast<int>(item.at("preferred_side_contacts").n(0)),item.at("side_overlap_score").n(0)};
        tile.exact_key=make_shared<const HashedTileKey>(tile_key(tile,tile.poly()));
        return tile;
    }

    Layout decode(const Json& j) const {
        if (!j.is_arr()) throw runtime_error("CHECKPOINT: invalid face-tiling layout");
        Layout layout;
        for (const auto& item : j.a()) {
            Tile tile=decode_tile(item);
            if (tile.height<=0 || !fits(tile,layout)) throw runtime_error("CHECKPOINT: invalid face-tiling placement");
            layout.push_back(move(tile));
        }
        return layout;
    }
};

// Selftest hook: exercise the real candidate backend, not just JSON parsing.
// Returns the same {name,passed,detail} rows used by main's selftest harness.
Json candidate_backend_selftest(const Problem& problem) {
    Json results(Json::Array{});
    auto add=[&](const string& name,bool pass,const string& detail) {
        results.push_back(Json(Json::Object{{"name",name},{"passed",pass},{"detail",detail}}));
    };
    try {
        Model model(problem);
        if (model.shapes.empty() || model.shapes[0].empty()) {
            add("typed backend has a form",false,"no shapes built");
            return results;
        }
        const Form& form=model.shapes[0][0];
        auto contacts=model.feature_contact_primitives(form);
        size_t circles=0,arcs=0,lines=0;
        if (contacts) for (const auto& contact : contacts->primitives) {
            if (holds_alternative<LineContact>(contact)) ++lines;
            else if (holds_alternative<ArcContact>(contact)) ++arcs;
            else if (holds_alternative<CircleContact>(contact)) ++circles;
        }
        add("typed contact primitives preserve circle geometry",contacts&&circles==1,
            "lines="+to_string(lines)+", arcs="+to_string(arcs)+", circles="+to_string(circles));
        auto tangent_sides=model.feature_anchor_faces(form);
        add("circle feature does not become tangent SideFaces",tangent_sides.empty(),
            "side_faces="+to_string(tangent_sides.size()));
        Tile placed_tile{0,form.poly,0,form.height};
        placed_tile.has_profile_pose=true;
        placed_tile.profile_form_index=0;
        placed_tile.profile_c=1;
        placed_tile.profile_s=0;
        placed_tile.profile_origin={80,90};
        auto target_sides=model.target_anchor_faces(placed_tile);
        add("circle target does not become tangent SideFaces",target_sides.empty(),
            "target_side_faces="+to_string(target_sides.size()));
        auto target_contacts=model.target_contact_primitives(placed_tile);
        bool target_circle=false;
        if(contacts) for(const auto& source : contacts->primitives) {
            const auto* source_circle=std::get_if<CircleContact>(&source);
            if(!source_circle) continue;
            for(const auto& target : target_contacts) {
                const auto* target_circle_contact=std::get_if<CircleContact>(&target);
                if(target_circle_contact &&
                   fabs(target_circle_contact->center.x-(source_circle->center.x+80))<1e-7 &&
                   fabs(target_circle_contact->center.y-(source_circle->center.y+90))<1e-7)
                    target_circle=true;
            }
        }
        add("circle target primitive is translated without chordification",target_circle,
            "target_contacts="+to_string(target_contacts.size()));
        Layout prior;
        uint64_t matches=0;
        auto candidates=model.placements(prior,matches);
        const auto typed_origins=model.contour_typed_origins_emitted.load(memory_order_relaxed);
        add("typed candidate backend emits a real first-piece pose",!candidates.empty(),
            "candidates="+to_string(candidates.size())+", typed_origins="+to_string(typed_origins)+
            ", equations="+to_string(matches));
    } catch (const exception& e) {
        add("typed backend selftest harness",false,string("exception: ")+e.what());
    }
    return results;
}

#include "face_parallel.hpp"
#include "single_step_layout_index.hpp"
#include "face_layout_graph_v2.hpp"
#include "face_checkpoint.hpp"

static int verify_layout(const Model& model,const CliOptions& opts) {
    const Json file=parse_json_file(opts.verify_layout);
    if (file.at("schema").s()!="face-layout-poses/v1" || !file.at("placements").is_arr())
        throw runtime_error("INVALID: expected a face-layout-poses/v1 placement list");
    const auto& parts=model.input.parts;
    vector<int> remaining;
    for (const auto& part : parts) remaining.push_back(part.quantity);
    Layout placed;
    for (const auto& row : file.at("placements").a()) {
        const string id=row.at("type_id").s();
        const auto entry=find_if(parts.begin(),parts.end(),[&](const auto& part) {return part.id==id;});
        if (entry==parts.end()) throw runtime_error("INVALID: unknown reference part "+id);
        const size_t type=entry-parts.begin();
        const double form_index=row.at("form_index").n(-1);
        const double degrees=row.at("rotation_deg").n(numeric_limits<double>::quiet_NaN());
        const auto& position=row.at("position_mm");
        if (--remaining[type]<0 || !(form_index>=0 && form_index<model.shapes[type].size() &&
            floor(form_index)==form_index) || !isfinite(degrees) || !position.is_arr() || position.a().size()!=3)
            throw runtime_error("INVALID: reference part count, orientation or position for "+id);
        const double missing=numeric_limits<double>::quiet_NaN();
        const Vec2 origin{position[0].n(missing),position[1].n(missing)};
        const double z=position[2].n(missing);
        if (!isfinite(origin.x)||!isfinite(origin.y)||!isfinite(z))
            throw runtime_error("INVALID: nonfinite reference coordinate for "+id);
        const auto& form=model.shapes[type][static_cast<size_t>(form_index)];
        const double angle=remainder(degrees,360.)*PI/180.;
        Poly rotated=Model::rotate(form.poly,cos(angle),sin(angle));
        Poly world=translate_poly(rotated,origin);
        Tile tile(type,move(world),z,form.height);
        tile.exact_key=make_shared<const HashedTileKey>(tile_key(tile,tile.poly()));
        if (!model.fits(tile,placed))
            throw runtime_error("INVALID: geometry or placement constraints failed at reference item "+
                                to_string(placed.size()+1)+" ("+id+")");
        placed.push_back(move(tile));
    }
    if (any_of(remaining.begin(),remaining.end(),[](int count) {return count!=0;}))
        throw runtime_error("INVALID: incomplete reference inventory");
    const double height=layout_height(placed);
    Json check=Json::Object{{"status","verified_reference"},{"parts",placed.size()},
        {"height_mm",height},{"lid_lift_mm",max(0.,height-model.input.boxH)},
        {"geometric_packing",model.geometric_packing},{"placements",model.encode(placed)}};
    write_text_atomic((fs::path(opts.output)/"result.json").string(),json_dump(check,2));
    cout<<"verified_reference parts="<<placed.size()<<" height_mm="<<height
        <<" lid_lift_mm="<<max(0.,height-model.input.boxH)<<endl;
    return 0;
}


static Layout load_partial_seed_layout(const Model& model,const string& path,
                                         vector<int>& remaining,
                                         const string& seed_kind="layout seed") {
    const Json file=parse_json_file(path);
    if (file.at("schema").s()!="face-layout-poses/v1" || !file.at("placements").is_arr())
        throw runtime_error("INVALID: "+seed_kind+" must be a face-layout-poses/v1 placement list");
    remaining.clear();
    for (const auto& part : model.input.parts) remaining.push_back(part.quantity);
    Layout placed;
    size_t item_index=0;
    for (const auto& row : file.at("placements").a()) {
        ++item_index;
        if (!row.is_obj())
            throw runtime_error("INVALID: "+seed_kind+" item "+to_string(item_index)+" must be an object");
        const string id=row.at("type_id").s();
        const auto entry=find_if(model.input.parts.begin(),model.input.parts.end(),
            [&](const auto& part) {return part.id==id;});
        if (entry==model.input.parts.end())
            throw runtime_error("INVALID: "+seed_kind+" item "+to_string(item_index)+
                                " references unknown part '"+id+"'");
        const size_t type=static_cast<size_t>(entry-model.input.parts.begin());
        const double form_index=row.at("form_index").n(-1);
        const double degrees=row.at("rotation_deg").n(numeric_limits<double>::quiet_NaN());
        const auto& position=row.at("position_mm");
        const string where=seed_kind+" item "+to_string(item_index)+" ("+id+")";
        if (--remaining[type]<0)
            throw runtime_error("INVALID: "+where+" exceeds inventory quantity");
        if (!(form_index>=0 && form_index<model.shapes[type].size() &&
              floor(form_index)==form_index))
            throw runtime_error("INVALID: "+where+" has an unknown or non-integer form_index");
        if (!isfinite(degrees) || !position.is_arr() || position.a().size()!=3)
            throw runtime_error("INVALID: "+where+" needs finite rotation_deg and position_mm[3]");
        const double missing=numeric_limits<double>::quiet_NaN();
        const Vec2 origin{position[0].n(missing),position[1].n(missing)};
        const double z=position[2].n(missing);
        if (!isfinite(origin.x)||!isfinite(origin.y)||!isfinite(z))
            throw runtime_error("INVALID: "+where+" has a nonfinite coordinate");
        const auto& form=model.shapes[type][static_cast<size_t>(form_index)];
        if (row.has("height_mm")) {
            const double height=row.at("height_mm").n(missing);
            if (!isfinite(height) || abs(height-form.height)>1e-6)
                throw runtime_error("INVALID: "+where+" height_mm does not match the input geometry");
        }
        const double angle=remainder(degrees,360.)*PI/180.;
        Poly rotated=Model::rotate(form.poly,cos(angle),sin(angle));
        Poly world=translate_poly(rotated,origin);
        if (row.has("outer_mm")) {
            const auto& supplied=row.at("outer_mm");
            if (!supplied.is_arr() || supplied.a().size()!=world.outer.size())
                throw runtime_error("INVALID: "+where+" outer_mm does not match the input geometry");
            vector<Vec2> source;
            for (const auto& point : supplied.a()) {
                if (!point.is_arr() || point.a().size()!=2 ||
                    !point[0].is_num() || !point[1].is_num())
                    throw runtime_error("INVALID: "+where+" outer_mm must contain finite XY pairs");
                source.push_back({point[0].n(),point[1].n()});
            }
            for (Vec2 expected : world.outer) {
                bool matched=false;
                for (Vec2 actual : source) {
                    const double tolerance=1e-5*max({1.0,abs(expected.x),abs(expected.y)});
                    if (dist2(expected,actual)<=tolerance*tolerance) {matched=true;break;}
                }
                if (!matched)
                    throw runtime_error("INVALID: "+where+
                        " outer_mm does not match the current fitted geometry");
            }
        }
        Tile tile(type,move(world),z,form.height);
        tile.exact_key=make_shared<const HashedTileKey>(tile_key(tile,tile.poly()));
        // Preserve the source form/yaw/origin so a loaded seed can be written
        // back out as a valid face-layout-poses/v1 file and independently
        // re-verified.  Without this, seed-loaded tiles lose their profile
        // identity even though their world polygon is correct.
        tile.has_profile_pose=true;
        tile.profile_form_index=static_cast<size_t>(form_index);
        tile.profile_c=cos(angle);
        tile.profile_s=sin(angle);
        tile.profile_origin=origin;
        // Seed layouts may be floating: support is a post-pass for complete
        // layouts, not a validity requirement for an arbitrary partial node.
        if (!model.fits(tile,placed,false,nullptr,nullptr,true))
            throw runtime_error("INVALID: "+where+
                " failed exact bounds/collision/orientation validation");
        placed.push_back(move(tile));
    }
    return placed;
}

static Json probe_tile_json(const Model& model,const Tile& tile) {
    Json out(Json::Object{});
    out["type_id"]=model.input.parts[tile.type].id;
    out["z_mm"]=tile.z;
    out["height_mm"]=tile.height;
    out["top_mm"]=tile.top();
    out["bbox_mm"]=Json::Array{tile.lo.x,tile.lo.y,tile.hi.x,tile.hi.y};
    if (tile.has_profile_pose) {
        out["form_index"]=static_cast<int64_t>(tile.profile_form_index);
        out["rotation_deg"]=atan2(tile.profile_s,tile.profile_c)*180.0/PI;
        out["position_mm"]=Json::Array{tile.profile_origin.x,tile.profile_origin.y,tile.z};
    }
    Json outer(Json::Array{});
    for (Vec2 point : tile.poly().outer) outer.push_back(Json::Array{point.x,point.y});
    out["outer_mm"]=move(outer);
    Json holes(Json::Array{});
    for (const auto& ring : tile.poly().holes) {
        Json h(Json::Array{});
        for (Vec2 point : ring) h.push_back(Json::Array{point.x,point.y});
        holes.push_back(move(h));
    }
    if (!holes.a().empty()) out["holes_mm"]=move(holes);
    return out;
}

static Layout decode_layout_poses_json(const Model& model,const Json& placements,
                                             vector<int>& remaining,const string& where) {
    if (!placements.is_arr()) throw runtime_error("CHECKPOINT: "+where+" must be an array");
    remaining.clear();
    for (const auto& part : model.input.parts) remaining.push_back(part.quantity);
    Layout placed;
    for (const auto& row : placements.a()) {
        const string id=row.at("type_id").s();
        const auto entry=find_if(model.input.parts.begin(),model.input.parts.end(),
            [&](const auto& part) {return part.id==id;});
        if (entry==model.input.parts.end())
            throw runtime_error("CHECKPOINT: unknown part "+id+" in "+where);
        const size_t type=static_cast<size_t>(entry-model.input.parts.begin());
        const double form_index=row.at("form_index").n(-1);
        const double degrees=row.at("rotation_deg").n(numeric_limits<double>::quiet_NaN());
        const auto& position=row.at("position_mm");
        if (--remaining[type]<0 || !(form_index>=0 && form_index<model.shapes[type].size() &&
            floor(form_index)==form_index) || !isfinite(degrees) || !position.is_arr() ||
            position.a().size()!=3)
            throw runtime_error("CHECKPOINT: bad inventory/orientation/position for "+id+
                                " in "+where);
        const double missing=numeric_limits<double>::quiet_NaN();
        const Vec2 origin{position[0].n(missing),position[1].n(missing)};
        const double z=position[2].n(missing);
        if (!isfinite(origin.x)||!isfinite(origin.y)||!isfinite(z))
            throw runtime_error("CHECKPOINT: nonfinite coordinate for "+id+" in "+where);
        const auto& form=model.shapes[type][static_cast<size_t>(form_index)];
        const double angle=remainder(degrees,360.)*PI/180.;
        Poly rotated=Model::rotate(form.poly,cos(angle),sin(angle));
        Poly world=translate_poly(rotated,origin);
        Tile tile(type,move(world),z,form.height);
        tile.exact_key=make_shared<const HashedTileKey>(tile_key(tile,tile.poly()));
        tile.has_profile_pose=true;
        tile.profile_form_index=static_cast<size_t>(form_index);
        tile.profile_c=cos(angle);
        tile.profile_s=sin(angle);
        tile.profile_origin=origin;
        if (!model.fits(tile,placed))
            throw runtime_error("CHECKPOINT: placement failed exact check at item "+
                                to_string(placed.size()+1)+" ("+id+") in "+where);
        placed.push_back(move(tile));
    }
    return placed;
}

static double type_volume(const Model& model,size_t type) {
    double best=0;
    for (const auto& form : model.shapes[type])
        best=max(best,poly_area_abs(form.poly)*form.height);
    return best;
}

static int probe_seed(Model& model,const CliOptions& opts) {
    vector<int> remaining;
    Layout seed=load_partial_seed_layout(model,opts.probe_seed,remaining,"probe seed");
    const double seconds=opts.time_sec.value_or(model.input.cfg.time_budget_sec);
    const auto deadline=search_deadline_after(chrono::steady_clock::now(),seconds);

    vector<size_t> targets;
    if (!opts.probe_type.empty()) {
        const auto entry=find_if(model.input.parts.begin(),model.input.parts.end(),
            [&](const auto& part) {return part.id==opts.probe_type;});
        if (entry==model.input.parts.end())
            throw runtime_error("INVALID: unknown --probe-type "+opts.probe_type);
        const size_t type=static_cast<size_t>(entry-model.input.parts.begin());
        if (remaining[type]<=0) throw runtime_error("INVALID: --probe-type is already fully placed in seed");
        targets.push_back(type);
    } else {
        for (size_t type=0;type<remaining.size();++type) if (remaining[type]>0) targets.push_back(type);
        stable_sort(targets.begin(),targets.end(),[&](size_t a,size_t b) {
            const double va=type_volume(model,a),vb=type_volume(model,b);
            if (va!=vb) return va>vb;
            return model.input.parts[a].id<model.input.parts[b].id;
        });
    }

    Json result(Json::Object{});
    result["schema"]="face-tiling-probe/v1";
    result["seed_file"]=opts.probe_seed;
    result["seed_parts"]=static_cast<int64_t>(seed.size());
    result["time_budget_sec"]=seconds;
    result["support_constraint"]="ignored during candidate generation; exact collision and bounds still enforced";
    result["candidates"]=Json(Json::Array{});
    model.probe_ignore_horizontal_support=true;

    for (size_t type : targets) {
        if (chrono::steady_clock::now()>=deadline) break;
        model.probe_target_type=type;
        const auto started=chrono::steady_clock::now();
        bool interrupted=false;
        uint64_t match_count=0;
        auto found=model.placements(seed,match_count,deadline,&interrupted);
        stable_sort(found.begin(),found.end(),[&](const Tile& a,const Tile& b) {
            return tuple{a.z,a.lo.x,a.lo.y,a.hi.x,a.hi.y}<tuple{b.z,b.lo.x,b.lo.y,b.hi.x,b.hi.y};
        });
        Json entry(Json::Object{});
        entry["type_id"]=model.input.parts[type].id;
        entry["remaining_quantity"]=remaining[type];
        entry["match_count"]=static_cast<int64_t>(match_count);
        entry["candidate_count"]=static_cast<int64_t>(found.size());
        entry["interrupted"]=interrupted;
        entry["elapsed_sec"]=chrono::duration<double>(chrono::steady_clock::now()-started).count();
        Json top(Json::Array{});
        const size_t shown=min<size_t>(found.size(),32);
        for (size_t i=0;i<shown;++i) top.push_back(probe_tile_json(model,found[i]));
        entry["top_candidates"]=move(top);
        if (!found.empty()) {
            Layout after=seed;
            after.push_back(found.front());
            entry["layout_after_first_candidate"]=model.encode(after);
            entry["first_candidate"]=probe_tile_json(model,found.front());
        }
        result["candidates"].push_back(move(entry));
    }
    result["timed_out"]=chrono::steady_clock::now()>=deadline;
    model.probe_target_type.reset();
    model.probe_ignore_horizontal_support=false;
    const string path=(fs::path(opts.output)/"probe_result.json").string();
    write_text_atomic(path,json_dump(result,2));
    cout<<"probe_seed_parts="<<seed.size()<<"\n";
    for (const auto& entry : result.at("candidates").a())
        cout<<"probe_type="<<entry.at("type_id").s()
            <<" remaining="<<(int64_t)entry.at("remaining_quantity").n()
            <<" candidates="<<(int64_t)entry.at("candidate_count").n()
            <<" elapsed_sec="<<entry.at("elapsed_sec").n()<<"\n";
    cout<<"probe_result="<<path<<"\n";
    return 0;
}


static void write_probe_scad(const Model& model,const Layout& layout,const string& path) {
    ostringstream o;
    o<<"// Local layout probe preview. Generated by cavity-packer probe mode.\n";
    o<<"ShowBox = true;\n";
    o<<"if (ShowBox) %color([0.28,0.49,0.64,0.22]) translate([-.7,-.7,-.7]) cube(["
     <<model.width+1.4<<","<<model.depth+1.4<<","
     <<model.input.boxH+0.7<<"]);\n";
    const array<const char*,8> colors={"#ca5c45","#326da2","#db9c30","#459984",
                                      "#805cb1","#e1af62","#79ab49","#a65d8a"};
    for (size_t i=0;i<layout.size();++i) {
        const auto& tile=layout[i];
        Json vertices(Json::Array{}),paths(Json::Array{});
        auto add_ring=[&](const vector<Vec2>& ring) {
            Json indices(Json::Array{});
            for (Vec2 q : ring) {
                indices.push_back(vertices.a().size());
                vertices.push_back(Json::Array{q.x,q.y});
            }
            paths.push_back(move(indices));
        };
        add_ring(tile.poly().outer);
        for (const auto& hole : tile.poly().holes) add_ring(hole);
        o<<"color(\""<<colors[i%colors.size()]<<"\") translate([0,0,"<<tile.z
         <<"]) linear_extrude("<<tile.height<<") polygon("<<json_dump(vertices,0)
         <<","<<json_dump(paths,0)<<");\n";
    }
    write_text_atomic(path,o.str());
}

static vector<Tile> probe_candidates_for_type(Model& model,const Layout& layout,size_t type,
                                              chrono::steady_clock::time_point deadline,
                                              uint64_t& matches,bool& interrupted) {
    model.probe_target_type=type;
    matches=0;
    interrupted=false;
    auto found=model.placements(layout,matches,deadline,&interrupted);
    stable_sort(found.begin(),found.end(),[&](const Tile& a,const Tile& b) {
        return tuple{a.z,a.lo.x,a.lo.y,a.hi.x,a.hi.y}<tuple{b.z,b.lo.x,b.lo.y,b.hi.x,b.hi.y};
    });
    return found;
}


static optional<Layout> try_reinsert_two(Model& model,Layout base,
        const Tile& a,const Tile& b,chrono::steady_clock::time_point deadline,
        size_t max_candidates,Json& detail) {
    array<Tile,2> order{a,b};
    for (int reverse=0;reverse<2 && chrono::steady_clock::now()<deadline;++reverse) {
        const Tile& first=order[reverse];
        const Tile& second=order[1-reverse];
        uint64_t first_matches=0,second_matches=0;
        bool first_interrupted=false,second_interrupted=false;
        auto first_candidates=probe_candidates_for_type(
            model,base,first.type,deadline,first_matches,first_interrupted);
        detail["first_type"]=model.input.parts[first.type].id;
        detail["second_type"]=model.input.parts[second.type].id;
        detail["first_candidate_count"]=static_cast<int64_t>(first_candidates.size());
        detail["first_match_count"]=static_cast<int64_t>(first_matches);
        detail["first_interrupted"]=first_interrupted;
        if (first_candidates.empty()) continue;
        const size_t first_trials=min<size_t>(first_candidates.size(),max_candidates);
        for (size_t fi=0;fi<first_trials && chrono::steady_clock::now()<deadline;++fi) {
            Layout one=base;
            one.push_back(first_candidates[fi]);
            auto second_candidates=probe_candidates_for_type(
                model,one,second.type,deadline,second_matches,second_interrupted);
            detail["second_candidate_count"]=static_cast<int64_t>(second_candidates.size());
            detail["second_match_count"]=static_cast<int64_t>(second_matches);
            detail["second_interrupted"]=second_interrupted;
            if (second_candidates.empty()) continue;
            Layout repaired=one;
            repaired.push_back(second_candidates.front());
            detail["first_placement"]=probe_tile_json(model,first_candidates[fi]);
            detail["second_placement"]=probe_tile_json(model,second_candidates.front());
            return repaired;
        }
    }
    return nullopt;
}


struct ProbeCandidateProducer {
    PlacementCursor cursor;
    bool initialized=false;
    bool finished=false;
    uint64_t batches=0;
    uint64_t matches=0;
    // Diagnostic-only.  Persists with the cursor across candidate batches.
    PlacementDiagnostics diagnostics;
};

static size_t append_probe_candidate_batch(Model& model,const Layout& layout,size_t type,
                                           ProbeCandidateProducer& producer,vector<Tile>& candidates,
                                           chrono::steady_clock::time_point deadline,
                                           bool& interrupted,uint64_t& batch_matches,
                                           size_t max_add=0,const atomic<bool>* canceled=nullptr,
                                           bool force_unlimited=false) {
    if (producer.finished) { interrupted=false; batch_matches=0; return 0; }
    model.probe_target_type=type;
    if (!producer.initialized) {
        producer.cursor=PlacementCursor{};
        producer.cursor.single_type=true;
        producer.cursor.after[0]=model.part_priority[type];
        producer.cursor.at_type_start=true;
        producer.initialized=true;
    }
    const bool saved_batch_by_part=model.batch_by_part;
    const bool saved_lazy_reuse=model.lazy_reuse_workspace;
    const size_t saved_lazy_batch=model.lazy_batch;
    model.batch_by_part=false;
    model.lazy_reuse_workspace=true;
    // A caller-provided cap makes this helper usable for MRV counting: the
    // generator pauses after at most max_add accepted candidates and the
    // persistent cursor can continue later.  max_add=0 keeps the historical
    // unlimited append-only behavior.
    if (max_add) model.lazy_batch=max_add;
    else if (force_unlimited) model.lazy_batch=0;
    interrupted=false;
    batch_matches=0;
    const size_t before=candidates.size();
    auto added=model.placements(layout,batch_matches,deadline,&interrupted,canceled,false,
                                &producer.cursor,nullptr,nullptr,&producer.diagnostics);
    model.batch_by_part=saved_batch_by_part;
    model.lazy_reuse_workspace=saved_lazy_reuse;
    model.lazy_batch=saved_lazy_batch;
    producer.matches+=batch_matches;
    ++producer.batches;
    candidates.insert(candidates.end(),make_move_iterator(added.begin()),make_move_iterator(added.end()));
    if (producer.cursor.finished) producer.finished=true;
    return candidates.size()-before;
}

static int probe_repair(Model& model,const CliOptions& opts) {
    vector<int> remaining;
    Layout seed=load_partial_seed_layout(model,opts.probe_seed,remaining,"probe seed");
    vector<size_t> missing;
    for (size_t type=0;type<remaining.size();++type) if (remaining[type]>0) missing.push_back(type);
    if (missing.empty()) throw runtime_error("INVALID: probe seed already contains the full inventory");
    size_t target=missing.front();
    if (!opts.probe_type.empty()) {
        const auto entry=find_if(model.input.parts.begin(),model.input.parts.end(),
            [&](const auto& part) {return part.id==opts.probe_type;});
        if (entry==model.input.parts.end()) throw runtime_error("INVALID: unknown --probe-type "+opts.probe_type);
        target=static_cast<size_t>(entry-model.input.parts.begin());
        if (remaining[target]<=0) throw runtime_error("INVALID: --probe-type is already fully placed in seed");
    } else {
        stable_sort(missing.begin(),missing.end(),[&](size_t a,size_t b) {
            const double va=type_volume(model,a),vb=type_volume(model,b);
            if (va!=vb) return va>vb;
            return model.input.parts[a].id<model.input.parts[b].id;
        });
        target=missing.front();
    }
    const double seconds=opts.time_sec.value_or(model.input.cfg.time_budget_sec);
    const auto deadline=search_deadline_after(chrono::steady_clock::now(),seconds);
    model.probe_ignore_horizontal_support=true;
    const string target_id=model.input.parts[target].id;
    uint64_t direct_matches=0;
    bool direct_interrupted=false;
    auto direct=probe_candidates_for_type(model,seed,target,deadline,direct_matches,direct_interrupted);
    Json result(Json::Object{});
    result["schema"]="face-tiling-probe-repair/v1";
    result["seed_file"]=opts.probe_seed;
    result["seed_parts"]=static_cast<int64_t>(seed.size());
    result["target_type"]=target_id;
    result["target_remaining"]=remaining[target];
    result["direct_candidate_count"]=static_cast<int64_t>(direct.size());
    result["direct_match_count"]=static_cast<int64_t>(direct_matches);
    result["direct_interrupted"]=direct_interrupted;
    result["support_constraint"]="ignored during candidate generation; exact collision and bounds left in the model";
    result["release_limit"]=static_cast<int64_t>(opts.probe_release.value_or(0));
    result["attempts"]=Json(Json::Array{});

    // Direct placement into the fixed seed.
    if (!direct.empty()) {
        model.probe_target_type.reset();
        model.probe_ignore_horizontal_support=false;
        Json out=result;
        out["repair_kind"]="direct";
        out["target_placement"]=probe_tile_json(model,direct.front());
        Layout after=seed; after.push_back(direct.front());
        out["layout"]=model.encode(after);
        write_text_atomic((fs::path(opts.output)/"probe_repair_result.json").string(),json_dump(out,2));
        write_probe_scad(model,after,(fs::path(opts.output)/"probe_preview.scad").string());
        cout<<"probe_repair=direct target="<<target_id<<" candidates="<<direct.size()<<"\n";
        return 0;
    }

    const size_t release_limit=opts.probe_release.value_or(1);
    if (release_limit<1 || release_limit>8) throw runtime_error("INVALID: --probe-release must be in [1,8]");
    if (release_limit>=2) {
        const size_t max_candidates=4;
        uint64_t pair_index=0;
        for (size_t i=0;i<seed.size() && chrono::steady_clock::now()<deadline;++i)
        for (size_t j=i+1;j<seed.size() && chrono::steady_clock::now()<deadline;++j) {
            ++pair_index;
            Layout reduced=seed;
            Tile a=reduced[j]; reduced.erase(reduced.begin()+static_cast<ptrdiff_t>(j));
            Tile b=reduced[i]; reduced.erase(reduced.begin()+static_cast<ptrdiff_t>(i));
            uint64_t target_matches=0;
            bool target_interrupted=false;
            auto target_candidates=probe_candidates_for_type(
                model,reduced,target,deadline,target_matches,target_interrupted);
            if (pair_index%50==0)
                cout<<"probe_pair_scan="<<pair_index<<" released="<<model.input.parts[a.type].id
                    <<"+"<<model.input.parts[b.type].id
                    <<" target_candidates="<<target_candidates.size()<<endl;
            if (target_candidates.empty()) continue;
            const size_t target_trials=min<size_t>(target_candidates.size(),max_candidates);
            for (size_t ti=0;ti<target_trials && chrono::steady_clock::now()<deadline;++ti) {
                Layout with_target=reduced;
                with_target.push_back(target_candidates[ti]);
                Json detail(Json::Object{});
                detail["released_a"]=model.input.parts[a.type].id;
                detail["released_b"]=model.input.parts[b.type].id;
                detail["target_candidate_count"]=static_cast<int64_t>(target_candidates.size());
                detail["target_match_count"]=static_cast<int64_t>(target_matches);
                detail["target_placement"]=probe_tile_json(model,target_candidates[ti]);
                if (auto repaired=try_reinsert_two(model,with_target,a,b,deadline,max_candidates,detail)) {
                    result["repair_kind"]="pair_release_reinsert";
                    result["released_a"]=model.input.parts[a.type].id;
                    result["released_b"]=model.input.parts[b.type].id;
                    result["target_placement"]=probe_tile_json(model,target_candidates[ti]);
                    result["attempts"].push_back(move(detail));
                    result["layout"]=model.encode(*repaired);
                    model.probe_target_type.reset();
                    model.probe_ignore_horizontal_support=false;
                    write_text_atomic((fs::path(opts.output)/"probe_repair_result.json").string(),json_dump(result,2));
                    write_probe_scad(model,*repaired,(fs::path(opts.output)/"probe_preview.scad").string());
                    cout<<"probe_repair=pair_release_reinsert target="<<target_id
                        <<" moved="<<model.input.parts[a.type].id
                        <<"+"<<model.input.parts[b.type].id<<"\n";
                    return 0;
                }
                result["attempts"].push_back(move(detail));
            }
        }
        model.probe_target_type.reset();
        model.probe_ignore_horizontal_support=false;
        result["repair_kind"]="none";
        result["timed_out"]=chrono::steady_clock::now()>=deadline;
        result["pair_scan_count"]=static_cast<int64_t>(pair_index);
        write_text_atomic((fs::path(opts.output)/"probe_repair_result.json").string(),json_dump(result,2));
        cout<<"probe_repair=none target="<<target_id<<" pair_scan="<<pair_index<<endl;
        return 0;
    }
    // Single-release repair: release one existing placement at a time and ask
    // the contact generator whether the target now has a candidate.  If yes,
    // try to reinsert the released part into the resulting layout.
    for (size_t i=0;i<seed.size() && chrono::steady_clock::now()<deadline;++i) {
        Layout reduced=seed;
        Tile removed=reduced[i];
        reduced.erase(reduced.begin()+static_cast<ptrdiff_t>(i));
        uint64_t target_matches=0;
        bool target_interrupted=false;
        auto target_candidates=probe_candidates_for_type(
            model,reduced,target,deadline,target_matches,target_interrupted);
        Json attempt(Json::Object{});
        attempt["released_index"]=static_cast<int64_t>(i);
        attempt["released_type"]=model.input.parts[removed.type].id;
        attempt["target_match_count"]=static_cast<int64_t>(target_matches);
        attempt["target_interrupted"]=target_interrupted;
        attempt["target_candidate_count"]=static_cast<int64_t>(target_candidates.size());
        if (target_candidates.empty()) {
            result["attempts"].push_back(move(attempt));
            continue;
        }
        const size_t target_trials=min<size_t>(target_candidates.size(),8);
        for (size_t ti=0;ti<target_trials && chrono::steady_clock::now()<deadline;++ti) {
            Layout with_target=reduced;
            with_target.push_back(target_candidates[ti]);
            uint64_t reinsert_matches=0;
            bool reinsert_interrupted=false;
            auto reinserted=probe_candidates_for_type(
                model,with_target,removed.type,deadline,reinsert_matches,reinsert_interrupted);
            attempt["target_trial"]=static_cast<int64_t>(ti);
            attempt["target_placement"]=probe_tile_json(model,target_candidates[ti]);
            attempt["reinsert_match_count"]=static_cast<int64_t>(reinsert_matches);
            attempt["reinsert_interrupted"]=reinsert_interrupted;
            attempt["reinsert_candidate_count"]=static_cast<int64_t>(reinserted.size());
            if (!reinserted.empty()) {
                attempt["released_old_placement"]=probe_tile_json(model,removed);
                attempt["released_new_placement"]=probe_tile_json(model,reinserted.front());
                Layout repaired=with_target;
                repaired.push_back(reinserted.front());
                result["repair_kind"]="single_release_reinsert";
                result["released_index"]=static_cast<int64_t>(i);
                result["released_type"]=model.input.parts[removed.type].id;
                result["target_placement"]=probe_tile_json(model,target_candidates[ti]);
                result["released_new_placement"]=probe_tile_json(model,reinserted.front());
                result["layout"]=model.encode(repaired);
                result["attempts"].push_back(move(attempt));
                model.probe_target_type.reset();
                model.probe_ignore_horizontal_support=false;
                write_text_atomic((fs::path(opts.output)/"probe_repair_result.json").string(),json_dump(result,2));
                write_probe_scad(model,repaired,(fs::path(opts.output)/"probe_preview.scad").string());
                cout<<"probe_repair=single_release_reinsert target="<<target_id
                    <<" moved="<<model.input.parts[removed.type].id
                    <<" target_candidates="<<target_candidates.size()
                    <<" reinserted="<<reinserted.size()<<"\n";
                return 0;
            }
        }
        result["attempts"].push_back(move(attempt));
    }
    model.probe_target_type.reset();
    model.probe_ignore_horizontal_support=false;
    result["repair_kind"]="none";
    result["timed_out"]=chrono::steady_clock::now()>=deadline;
    write_text_atomic((fs::path(opts.output)/"probe_repair_result.json").string(),json_dump(result,2));
    cout<<"probe_repair=none target="<<target_id<<" attempts="
        <<static_cast<int64_t>(result.at("attempts").a().size())<<"\n";
    return 0;
}


static int backtrack_seed_search(Model& model,const CliOptions& opts) {
    vector<int> remaining;
    Layout seed=load_partial_seed_layout(model,opts.backtrack_seed,remaining,"backtrack seed");
    const double total_seconds=opts.time_sec.value_or(model.input.cfg.time_budget_sec);
    const auto started=chrono::steady_clock::now();
    const auto deadline=search_deadline_after(started,total_seconds);

    struct Variable {
        size_t type=0;
        bool released_existing=false;
        string source;
    };
    vector<Variable> variables;
    vector<string> requested_targets=opts.backtrack_targets;
    if (requested_targets.empty()) {
        vector<size_t> missing;
        for (size_t type=0;type<remaining.size();++type) if (remaining[type]>0) missing.push_back(type);
        if (missing.empty()) throw runtime_error("INVALID: backtrack seed already contains full inventory");
        stable_sort(missing.begin(),missing.end(),[&](size_t a,size_t b) {
            const double va=type_volume(model,a),vb=type_volume(model,b);
            if (va!=vb) return va>vb;
            return model.input.parts[a].id<model.input.parts[b].id;
        });
        requested_targets.push_back(model.input.parts[missing.front()].id);
    }
    vector<int> target_planned(remaining.size(),0);
    for (const string& id : requested_targets) {
        const auto entry=find_if(model.input.parts.begin(),model.input.parts.end(),
            [&](const auto& part) {return part.id==id;});
        if (entry==model.input.parts.end()) throw runtime_error("INVALID: unknown --backtrack-target "+id);
        const size_t type=static_cast<size_t>(entry-model.input.parts.begin());
        if (remaining[type]<=target_planned[type])
            throw runtime_error("INVALID: --backtrack-target quantity exceeded in seed: "+id);
        ++target_planned[type];
        variables.push_back({type,false,"target"});
    }

    Layout base=seed;
    vector<Tile> released;
    for (const string& id : opts.backtrack_release) {
        const auto entry=find_if(model.input.parts.begin(),model.input.parts.end(),
            [&](const auto& part) {return part.id==id;});
        if (entry==model.input.parts.end()) throw runtime_error("INVALID: unknown --backtrack-release "+id);
        const size_t type=static_cast<size_t>(entry-model.input.parts.begin());
        auto pos=find_if(base.begin(),base.end(),[&](const Tile& tile) {return tile.type==type;});
        if (pos==base.end()) throw runtime_error("INVALID: --backtrack-release type not present in seed: "+id);
        released.push_back(*pos);
        base.erase(pos);
        variables.push_back({type,true,"released_existing"});
    }
    if (variables.size()>64) throw runtime_error("INVALID: too many backtrack variables");
    if (released.size()>0) {
        // The released part is no longer in the fixed base. Do not decrement
        // remaining here: it is handled by the candidate generator when the
        // variable is assigned.
    }

    struct SearchStats {
        uint64_t nodes=0, candidate_generation_calls=0, candidate_trials=0;
        uint64_t backtracks=0, candidate_generation_interrupted=0;
        uint64_t candidate_lists_created=0, candidate_frames_created=0;
        uint64_t candidate_frames_exhausted=0, candidate_list_entries=0;
        uint64_t candidate_batches=0;
        size_t max_depth=0, max_candidate_list_size=0;
    } stats;
    Layout current=base;
    Layout best_partial=base;
    bool timed_out=false;
    Json trace(Json::Array{});
    const size_t total_candidate_cap=opts.backtrack_max_candidates.value_or(0);

    // One frame is one choice point.  candidates is append-only and next is
    // the tested-pose cursor.  The producer cursor lets us resume generating
    // more candidates later without discarding any already produced poses.
    struct Frame {
        size_t depth=0;
        vector<Tile> candidates;
        size_t next=0;
        ProbeCandidateProducer producer;
        bool initialized=false;
    };
    vector<Frame> frames;
    frames.emplace_back();
    bool found=false;
    auto next_progress=started+chrono::seconds(15);
    model.probe_ignore_horizontal_support=true;
    while (!frames.empty()) {
        const auto now=chrono::steady_clock::now();
        if (now>=deadline) { timed_out=true; break; }
        if (now>=next_progress) {
            cout<<"backtrack_progress seconds="<<chrono::duration<double>(now-started).count()
                <<" variables="<<variables.size()
                <<" current_parts="<<current.size()
                <<" best_partial_parts="<<best_partial.size()
                <<" frames="<<frames.size()
                <<" candidate_trials="<<stats.candidate_trials
                <<" candidate_batches="<<stats.candidate_batches
                <<" backtracks="<<stats.backtracks
                <<" current_depth="<<(frames.empty()?0:frames.back().depth)
                <<"\n"<<flush;
            next_progress=now+chrono::seconds(15);
        }
        Frame& frame=frames.back();
        if (frame.depth>=variables.size()) { found=true; break; }
        const auto& variable=variables[frame.depth];
        if (!frame.initialized) {
            frame.initialized=true;
            ++stats.nodes;
            ++stats.candidate_frames_created;
            ++stats.candidate_lists_created;
            stats.max_depth=max(stats.max_depth,frame.depth);
        }
        if (frame.next>=frame.candidates.size() && !frame.producer.finished) {
            bool interrupted=false;
            uint64_t batch_matches=0;
            ++stats.candidate_generation_calls;
            ++stats.candidate_batches;
            const size_t before=frame.candidates.size();
            append_probe_candidate_batch(model,current,variable.type,frame.producer,
                                         frame.candidates,deadline,interrupted,batch_matches);
            if (interrupted) ++stats.candidate_generation_interrupted;
            stats.candidate_list_entries=frame.candidates.size();
            stats.max_candidate_list_size=max(stats.max_candidate_list_size,frame.candidates.size());
            Json node(Json::Object{});
            node["depth"]=static_cast<int64_t>(frame.depth);
            node["type_id"]=model.input.parts[variable.type].id;
            node["variable_kind"]=variable.source;
            node["batch_index"]=static_cast<int64_t>(frame.producer.batches);
            node["batch_added"]=static_cast<int64_t>(frame.candidates.size()-before);
            node["candidate_count_so_far"]=static_cast<int64_t>(frame.candidates.size());
            node["match_count"]=static_cast<int64_t>(batch_matches);
            node["interrupted"]=interrupted;
            node["producer_finished"]=frame.producer.finished;
            trace.push_back(node);
            if (total_candidate_cap && frame.candidates.size()>total_candidate_cap) {
                frame.candidates.erase(frame.candidates.begin()+static_cast<ptrdiff_t>(total_candidate_cap),
                                       frame.candidates.end());
            }
        }
        if (frame.next<frame.candidates.size()) {
            Tile candidate=frame.candidates[frame.next++];
            current.push_back(move(candidate));
            ++stats.candidate_trials;
            if (current.size()>best_partial.size()) best_partial=current;
            if (frame.depth+1>=variables.size()) { found=true; break; }
            Frame child;
            child.depth=frame.depth+1;
            frames.push_back(move(child));
            continue;
        }
        if (!frame.producer.finished) continue;  // produce another batch
        ++stats.candidate_frames_exhausted;
        const size_t depth=frame.depth;
        frames.pop_back();
        ++stats.backtracks;
        if (!frames.empty() && depth>0) current.pop_back();
    }
    model.probe_target_type.reset();
    model.probe_ignore_horizontal_support=false;

    Json result(Json::Object{});
    result["schema"]="face-tiling-backtrack/v1";
    result["seed_file"]=opts.backtrack_seed;
    result["seed_parts"]=static_cast<int64_t>(seed.size());
    result["fixed_parts"]=static_cast<int64_t>(base.size());
    result["variables"]=Json(Json::Array{});
    for (const auto& variable : variables) {
        Json v(Json::Object{});
        v["type_id"]=model.input.parts[variable.type].id;
        v["kind"]=variable.source;
        result["variables"].push_back(move(v));
    }
    result["found"]=found;
    result["timed_out"]=timed_out;
    result["elapsed_sec"]=chrono::duration<double>(chrono::steady_clock::now()-started).count();
    result["statistics"]=Json(Json::Object{
        {"nodes",static_cast<int64_t>(stats.nodes)},
        {"candidate_generation_calls",static_cast<int64_t>(stats.candidate_generation_calls)},
        {"candidate_trials",static_cast<int64_t>(stats.candidate_trials)},
        {"backtracks",static_cast<int64_t>(stats.backtracks)},
        {"candidate_generation_interrupted",static_cast<int64_t>(stats.candidate_generation_interrupted)},
        {"candidate_lists_created",static_cast<int64_t>(stats.candidate_lists_created)},
        {"candidate_frames_created",static_cast<int64_t>(stats.candidate_frames_created)},
        {"candidate_frames_exhausted",static_cast<int64_t>(stats.candidate_frames_exhausted)},
        {"candidate_list_entries",static_cast<int64_t>(stats.candidate_list_entries)},
        {"candidate_batches",static_cast<int64_t>(stats.candidate_batches)},
        {"total_candidate_cap",static_cast<int64_t>(total_candidate_cap)},
        {"max_candidate_list_size",static_cast<int64_t>(stats.max_candidate_list_size)},
        {"best_partial_parts",static_cast<int64_t>(best_partial.size())},
        {"max_depth",static_cast<int64_t>(stats.max_depth)}});
    result["search_trace"]=move(trace);
    if (found) {
        result["layout"]=model.encode(current);
        write_probe_scad(model,current,(fs::path(opts.output)/"backtrack_preview.scad").string());
    } else {
        result["best_partial_parts"]=static_cast<int64_t>(best_partial.size());
        result["best_partial_layout"]=model.encode(best_partial);
        write_probe_scad(model,best_partial,(fs::path(opts.output)/"backtrack_best_preview.scad").string());
    }
    write_text_atomic((fs::path(opts.output)/"backtrack_result.json").string(),json_dump(result,2));
    cout<<"backtrack_found="<<(found?"yes":"no")
        <<" seed_parts="<<seed.size()
        <<" fixed_parts="<<base.size()
        <<" variables="<<variables.size()
        <<" nodes="<<stats.nodes
        <<" candidate_trials="<<stats.candidate_trials
        <<" backtracks="<<stats.backtracks
        <<" best_partial_parts="<<best_partial.size()
        <<" elapsed_sec="<<result.at("elapsed_sec").n()<<"\n";
    if (found) {
        for (const auto& v : variables)
            cout<<"backtrack_variable="<<v.source<<":"<<model.input.parts[v.type].id<<"\n";
    }
    return 0;
}

static int hardest_first_search(Model& model,const Problem& pb,const CliOptions& opts) {
    if (model.lazy_type_order.empty() || model.part_priority.empty())
        throw runtime_error("UNSUPPORTED: --hardest-first requires input search geometric_packing=true "
                            "(or another mode that initializes the persistent candidate cursor)");
    SearchConfig cfg=pb.cfg;
    apply_runtime_overrides(cfg,opts);
    const double total_seconds=opts.time_sec.value_or(cfg.time_budget_sec);
    const size_t top_k=opts.hardest_first_top_k.value_or(4);
    const size_t probe_cap=max<size_t>(1,opts.hardest_first_probe_candidates.value_or(16));
    const size_t continuation_batch=max<size_t>(1,opts.hardest_first_batch.value_or(probe_cap));
    // 0 keeps the prototype's exhaustive append-only frame semantics.  A
    // positive value is an explicitly heuristic anti-plateau safeguard: after
    // that many child trials at one frame, the frame is treated as exhausted
    // and the DFS returns to an earlier state.  No candidates are deleted.
    const size_t max_trials_per_frame=opts.hardest_first_max_trials_per_frame.value_or(0);
    const bool honor_phases=opts.hardest_first_honor_phases;

    const auto started=chrono::steady_clock::now();
    const auto deadline=search_deadline_after(started,total_seconds);

    size_t total_parts=0;
    for (const auto& part : pb.parts) total_parts+=static_cast<size_t>(part.quantity);

    struct DepthStat {
        uint64_t selections=0,type_probes=0,zero_states=0,incomplete_states=0;
        uint64_t candidate_trials=0,backtracks=0,candidate_batches=0;
        uint64_t verification_failures=0;
    };
    struct TypeStat {
        uint64_t probes=0,with_candidates=0,zero_finished=0,incomplete=0;
        uint64_t cap_hits=0,selected=0;
        uint64_t min_candidates=numeric_limits<uint64_t>::max();
        PlacementDiagnostics diagnostics;
    };
    struct SearchStats {
        uint64_t selections=0,type_probes=0,zero_type_evals=0;
        uint64_t incomplete_selection_backtracks=0;
        uint64_t candidate_trials=0,candidate_batches=0,backtracks=0;
        uint64_t selected_types=0,frames_created=1;
        uint64_t candidate_cap_hits=0,verification_failures=0,frame_trial_caps_hit=0;
        size_t max_depth=0,best_partial_parts=0;
        double probe_wall_sec=0,candidate_continuation_wall_sec=0;
    } stats;
    map<size_t,DepthStat> depth_stats;
    map<size_t,TypeStat> type_stats;
    Json zero_events(Json::Array{});
    // Aggregated for every finished-zero probe, independent of the capped
    // illustrative sample list above.  This is what makes late-depth failure
    // reasons visible even after the first 512 zero events.
    map<size_t,map<size_t,PlacementDiagnostics>> zero_rejections_by_depth_type;
    map<size_t,map<size_t,uint64_t>> zero_probe_count_by_depth_type;
    vector<Layout> best_history;
    auto note_best=[&](const Layout& layout) {
        if (layout.size()<stats.best_partial_parts) return;
        if (layout.size()>stats.best_partial_parts) {
            stats.best_partial_parts=layout.size();
            best_history.clear();
        }
        if (best_history.size()<4) best_history.push_back(layout);
        else best_history.back()=layout;
    };

    auto remaining_counts=[&](const Layout& layout) {
        vector<int> remaining(pb.parts.size());
        for (size_t i=0;i<remaining.size();++i) remaining[i]=pb.parts[i].quantity;
        for (const auto& tile : layout)
            if (tile.type<remaining.size()) --remaining[tile.type];
        return remaining;
    };
    auto remaining_type_json=[&](const Layout& layout) {
        auto remaining=remaining_counts(layout);
        Json out(Json::Object{});
        for (size_t t=0;t<remaining.size();++t) if (remaining[t]>0)
            out[pb.parts[t].id]=static_cast<int64_t>(remaining[t]);
        return out;
    };
    auto static_type_less=[&](size_t a,size_t b) {
        const double va=type_volume(model,a),vb=type_volume(model,b);
        if (abs(va-vb)>1e-9) return va>vb;
        // Larger footprint/height breaks ties without becoming the primary
        // dynamic signal.  The actual next-part choice below is candidate-count
        // based, not static-score based.
        auto longest=[&](size_t type) {
            double value=0;
            for (const auto& form : model.shapes[type])
                for (Vec2 q : form.poly.outer)
                    value=max(value,max(q.x,q.y));
            return value;
        };
        const double la=longest(a),lb=longest(b);
        if (abs(la-lb)>1e-9) return la>lb;
        return pb.parts[a].id<pb.parts[b].id;
    };

    // One type probe keeps the same append-only producer cursor and its
    // already-accepted candidates.  It stops early only at probe_cap; if there
    // are zero candidates it keeps scanning until enumeration finishes or the
    // per-type wall budget is exhausted.
    struct ProbeResult {
        size_t type=0;
        ProbeCandidateProducer producer;
        vector<Tile> candidates;
        bool cap_hit=false;
        bool incomplete=false;
        bool interrupted=false;
        uint64_t batches=0,matches=0;
        double elapsed_sec=0;
        PlacementDiagnostics diagnostics;
    };
    // The active DFS state.  Probes and frame continuations all use this exact
    // layout so a persisted cursor is always resumed against its original state.
    Layout current_layout;
    auto probe_type=[&](size_t type,size_t depth) {
        ProbeResult out;
        out.type=type;
        const auto probe_started=chrono::steady_clock::now();
        while (true) {
            if (out.candidates.size()>=probe_cap) {out.cap_hit=true;break;}
            if (out.producer.finished) break;
            const auto now=chrono::steady_clock::now();
            if (now>=deadline) {out.incomplete=true;break;}
            bool interrupted=false;
            uint64_t batch_matches=0;
            const size_t before=out.candidates.size();
            const size_t cap_left=probe_cap-before;
            const size_t added=append_probe_candidate_batch(
                model,current_layout,type,out.producer,out.candidates,deadline,
                interrupted,batch_matches,cap_left);
            ++out.batches;
            stats.probe_wall_sec+=chrono::duration<double>(
                chrono::steady_clock::now()-now).count();
            out.interrupted|=interrupted;
            out.matches+=batch_matches;
            if (out.candidates.size()>=probe_cap) {out.cap_hit=true;break;}
            if (out.producer.finished) break;
            if (added==0 && !interrupted) {
                // No accepted candidate and no resumable progress in this call.
                // Do not spin; classify the probe as incomplete.
                out.incomplete=true;
                break;
            }
        }
        model.probe_target_type.reset();
        out.elapsed_sec=chrono::duration<double>(
            chrono::steady_clock::now()-probe_started).count();
        auto& ts=type_stats[type];
        ++ts.probes;
        out.diagnostics=out.producer.diagnostics;
        ts.diagnostics.merge(out.diagnostics);
        if (!out.candidates.empty()) {
            ++ts.with_candidates;
            ts.min_candidates=min<uint64_t>(ts.min_candidates,out.candidates.size());
        } else if (out.producer.finished) {
            ++ts.zero_finished;
        } else {
            ++ts.incomplete;
        }
        if (out.cap_hit) {++ts.cap_hits;++stats.candidate_cap_hits;}
        return out;
    };

    struct SelectionResult {
        bool ok=false,dead=false,timed_out=false;
        size_t type=0;
        ProbeCandidateProducer producer;
        vector<Tile> candidates;
        string reason;
        size_t probed_types=0;
    };
    auto choose_next=[&](size_t depth) {
        SelectionResult out;
        ++stats.selections;
        ++depth_stats[depth].selections;
        struct RemainingType { size_t type; int phase; };
        vector<RemainingType> remaining;
        auto counts=remaining_counts(current_layout);
        int current_phase=3;
        for (size_t t=0;t<counts.size();++t) if (counts[t]>0)
            current_phase=min(current_phase,pb.parts[t].phase);
        for (size_t t=0;t<counts.size();++t) {
            if (counts[t]<=0) continue;
            if (honor_phases && pb.parts[t].phase!=current_phase) continue;
            remaining.push_back({t,pb.parts[t].phase});
        }
        if (remaining.empty()) {
            out.dead=true;
            out.reason="all_remaining_empty";
            return out;
        }
        stable_sort(remaining.begin(),remaining.end(),[&](const RemainingType&a,const RemainingType&b) {
            return static_type_less(a.type,b.type);
        });
        size_t start=0;
        struct CandidateProbe { ProbeResult probe; size_t static_index=0; };
        vector<CandidateProbe> truncated_positive;
        auto select_min=[&](vector<CandidateProbe>& candidates,const string& reason) {
            size_t best=0;
            uint64_t best_count=candidates[0].probe.candidates.size();
            for (size_t i=1;i<candidates.size();++i) {
                const uint64_t count=candidates[i].probe.candidates.size();
                if (count<best_count) {best=i;best_count=count;}
            }
            out.ok=true;
            out.type=candidates[best].probe.type;
            ++type_stats[out.type].selected;
            ++stats.selected_types;
            out.candidates=move(candidates[best].probe.candidates);
            out.producer=move(candidates[best].probe.producer);
            out.reason=reason;
        };
        while (start<remaining.size()) {
            if (chrono::steady_clock::now()>=deadline) {
                out.timed_out=true;
                out.reason="deadline_during_type_selection";
                return out;
            }
            const size_t batch=top_k==0 ? remaining.size() : min(remaining.size(),start+top_k);
            vector<CandidateProbe> exact_positive;
            size_t finished_zero_probes=0;
            size_t incomplete_probes=0;
            for (size_t i=start;i<batch;++i) {
                if (chrono::steady_clock::now()>=deadline) {
                    out.timed_out=true;
                    out.reason="deadline_during_type_probe";
                    return out;
                }
                ProbeResult pr=probe_type(remaining[i].type,depth);
                ++out.probed_types;
                ++stats.type_probes;
                ++depth_stats[depth].type_probes;
                if (pr.producer.finished && pr.candidates.empty()) {
                    // This item is zero at the current state, but another
                    // remaining item may be the correct next variable (and may
                    // create the support/contact that this item needs).  Only
                    // select among nonzero domains; a whole-state backtrack
                    // happens when no probed type supplies a nonzero domain.
                    ++finished_zero_probes;
                    ++stats.zero_type_evals;
                    ++depth_stats[depth].zero_states;
                    zero_rejections_by_depth_type[depth][pr.type].merge(pr.diagnostics);
                    ++zero_probe_count_by_depth_type[depth][pr.type];
                    if (zero_events.a().size()<512) {
                        Json ev(Json::Object{});
                        ev["depth"]=static_cast<int64_t>(depth);
                        ev["type_id"]=pb.parts[pr.type].id;
                        ev["batches"]=static_cast<int64_t>(pr.batches);
                        ev["matches"]=static_cast<int64_t>(pr.matches);
                        ev["elapsed_sec"]=pr.elapsed_sec;
                        ev["kind"]="finished_zero";
                        ev["placement_diagnostics"]=placement_diagnostics_json(pr.diagnostics,true);
                        zero_events.push_back(move(ev));
                    }
                    continue;
                }
                if (!pr.candidates.empty()) {
                    // A truncated domain count is only a lower bound.  Prefer
                    // a fully enumerated finite domain as the MRV signal; this
                    // prevents "cap=8" from masquerading as an exact count and
                    // selecting a part with thousands of poses.
                    if (pr.producer.finished) exact_positive.push_back({move(pr),i});
                    else truncated_positive.push_back({move(pr),i});
                } else if (pr.incomplete) ++incomplete_probes;
            }
            if (!exact_positive.empty()) {
                select_min(exact_positive,"selected_min_exact_nonzero_candidates");
                return out;
            }
            if (incomplete_probes) ++stats.incomplete_selection_backtracks;
            start=batch;
        }
        if (!truncated_positive.empty()) {
            select_min(truncated_positive,"selected_min_truncated_nonzero_candidates");
            return out;
        }
        out.dead=true;
        out.reason="no_nonzero_candidate_from_remaining_shortlist";
        ++depth_stats[depth].incomplete_states;
        return out;
    };

    auto exact_validate_layout=[&](const Layout& layout) {
        Json v(Json::Object{});
        bool ok=true;
        string reason;
        auto remaining=remaining_counts(layout);
        for (size_t t=0;t<remaining.size();++t) {
            if (remaining[t]>0) {ok=false;reason="missing type "+pb.parts[t].id;break;}
            if (remaining[t]<0) {ok=false;reason="overused type "+pb.parts[t].id;break;}
        }
        Layout prior;
        if (ok) {
            prior.reserve(layout.size());
            for (size_t i=0;i<layout.size();++i) {
                const Tile& tile=layout[i];
                // Model::fits() is the exact final geometry check: bounds,
                // height, square-group constraints, support contact against
                // earlier parts and exact polygon collision are all rechecked.
                if (!model.fits(tile,prior,true)) {
                    ok=false;
                    reason="exact polygon/bounds/support verification failed at placement "+to_string(i+1)+
                           " ("+pb.parts[tile.type].id+")";
                    break;
                }
                prior.push_back(tile);
            }
        }
        v["passed"]=ok;
        v["reason"]=reason;
        v["parts"]=static_cast<int64_t>(layout.size());
        v["exact_polygon_bounds_and_collision_recheck"]=ok;
        v["exact_horizontal_support_recheck"]=ok && model.require_horizontal_support;
        v["horizontal_support_requirement"]=model.require_horizontal_support
            ? "coplanar_prior_top_support_required"
            : "disabled_by_search_config";
        v["side_contact_constraint"]="enforced while generating each candidate from contact equations";
        v["inventory_complete"]=ok;
        v["height_mm"]=layout_height(layout);
        return v;
    };

    struct Frame {
        size_t depth=0;
        bool initialized=false;
        size_t type=0;
        uint64_t trials=0;
        ProbeCandidateProducer producer;
        vector<Tile> candidates;
        size_t next=0;
    };
    vector<Frame> frames;
    frames.emplace_back();
    Layout best_layout;
    Layout found_layout;
    bool found=false,timed_out=false;
    auto next_progress=started+chrono::seconds(15);
    model.probe_ignore_horizontal_support=true;

    while (!frames.empty()) {
        const auto now=chrono::steady_clock::now();
        if (now>=deadline) {timed_out=true;break;}
        if (now>=next_progress) {
            cout<<"hardest_first_progress elapsed_sec="
                <<chrono::duration<double>(now-started).count()
                <<" placed="<<current_layout.size()
                <<" best_partial="<<stats.best_partial_parts
                <<" depth="<<frames.back().depth
                <<" frames="<<frames.size()
                <<" selections="<<stats.selections
                <<" type_probes="<<stats.type_probes
                <<" candidate_trials="<<stats.candidate_trials
                <<" backtracks="<<stats.backtracks
                <<" zero_evals="<<stats.zero_type_evals
                <<" incomplete_selection_backtracks="<<stats.incomplete_selection_backtracks
                <<"\n"<<flush;
            next_progress=now+chrono::seconds(15);
        }
        if (current_layout.size()==total_parts) {
            Json validation=exact_validate_layout(current_layout);
            if (validation.at("passed").b()) {
                found=true;
                found_layout=current_layout;
                note_best(current_layout);
                best_layout=current_layout;
                break;
            }
            ++stats.verification_failures;
            ++depth_stats[frames.back().depth].verification_failures;
            if (depth_stats[frames.back().depth].verification_failures<4)
                cout<<"hardest_first_verification_failed depth="<<frames.back().depth
                    <<" reason="<<validation.at("reason").s()<<"\n"<<flush;
            // Treat an invalid complete layout as a dead branch and continue.
            const size_t depth=frames.back().depth;
            frames.pop_back();
            ++stats.backtracks;
            ++depth_stats[depth].backtracks;
            if (depth>0) current_layout.pop_back();
            continue;
        }
        Frame& frame=frames.back();
        if (!frame.initialized) {
            frame.depth=frames.size()-1;
            SelectionResult selection=choose_next(frame.depth);
            if (selection.timed_out) {timed_out=true;break;}
            if (!selection.ok) {
                // No candidate at this state.  Fail-first backtrack.
                const size_t depth=frame.depth;
                frames.pop_back();
                ++stats.backtracks;
                ++depth_stats[depth].backtracks;
                if (depth>0) current_layout.pop_back();
                continue;
            }
            frame.initialized=true;
            frame.type=selection.type;
            frame.producer=move(selection.producer);
            frame.candidates=move(selection.candidates);
            frame.next=0;
            ++stats.frames_created;
        }
        if (max_trials_per_frame && frame.trials>=max_trials_per_frame) {
            // Explicit anti-plateau heuristic: this frame has already spent its
            // trial budget.  Return to an earlier candidate pose even though
            // the persistent append-only producer is not exhausted.
            ++stats.frame_trial_caps_hit;
            const size_t depth=frame.depth;
            frames.pop_back();
            ++stats.backtracks;
            ++depth_stats[depth].backtracks;
            if (depth>0) current_layout.pop_back();
            continue;
        }
        if (frame.next<frame.candidates.size()) {
            Tile candidate=move(frame.candidates[frame.next++]);
            ++frame.trials;
            current_layout.push_back(move(candidate));
            ++stats.candidate_trials;
            stats.max_depth=max(stats.max_depth,current_layout.size());
            ++depth_stats[frame.depth].candidate_trials;
            note_best(current_layout);
            Frame child;
            child.depth=frame.depth+1;
            frames.push_back(move(child));
            continue;
        }
        // Candidate list is temporarily exhausted.  Continue the persistent
        // producer rather than declaring the frame dead.  It is dead only when
        // its cursor reports finished.
        if (!frame.producer.finished) {
            const auto batch_started=chrono::steady_clock::now();
            if (batch_started>=deadline) {timed_out=true;break;}
            bool interrupted=false;
            uint64_t batch_matches=0;
            const size_t before=frame.candidates.size();
            const size_t added=append_probe_candidate_batch(
                model,current_layout,frame.type,frame.producer,frame.candidates,
                deadline,interrupted,batch_matches,continuation_batch);
            ++stats.candidate_batches;
            ++depth_stats[frame.depth].candidate_batches;
            stats.candidate_continuation_wall_sec+=chrono::duration<double>(
                chrono::steady_clock::now()-batch_started).count();
            (void)added;
            (void)interrupted;
            if (frame.candidates.size()==before && !frame.producer.finished) {
                // If the producer paused without accepting anything, the next
                // loop iteration resumes from its persisted cursor.  Deadline
                // is checked at the top.
                continue;
            }
            continue;
        }
        const size_t depth=frame.depth;
        frames.pop_back();
        ++stats.backtracks;
        ++depth_stats[depth].backtracks;
        if (depth>0) current_layout.pop_back();
    }
    model.probe_target_type.reset();
    model.probe_ignore_horizontal_support=false;

    if (!found && !best_history.empty()) best_layout=best_history.back();
    if (!found && best_layout.empty() && !current_layout.empty()) best_layout=current_layout;
    const double elapsed=chrono::duration<double>(chrono::steady_clock::now()-started).count();

    Json result(Json::Object{});
    result["schema"]="face-tiling-hardest-first/v1";
    result["mode"]="from_empty_dynamic_mrv_dfs";
    result["input"]=pb.source_path;
    result["found"]=found;
    result["timed_out"]=timed_out;
    result["elapsed_sec"]=elapsed;
    result["total_parts"]=static_cast<int64_t>(total_parts);
    result["best_partial_parts"]=static_cast<int64_t>(stats.best_partial_parts);
    result["best_partial_remaining"]=remaining_type_json(best_layout);
    result["configuration"]=Json(Json::Object{
        {"total_seconds",total_seconds},
        {"static_top_k",static_cast<int64_t>(top_k)},
        {"probe_candidates_cap",static_cast<int64_t>(probe_cap)},
        {"continuation_batch",static_cast<int64_t>(continuation_batch)},
        {"max_trials_per_frame",static_cast<int64_t>(max_trials_per_frame)},
        {"phase_policy",honor_phases?"honor_public_fixed_adjustable_order":"dynamic_across_all_remaining_phases"},
        {"static_rank","volume_desc_then_longest_polygon_extent"},
        {"candidate_source","existing contact-equation generator with append-only PlacementCursor"},
        {"candidate_rejection_diagnostics",true},
        {"exact_cavity_proof_enabled",false}});
    Json ds(Json::Object{});
    for (const auto& [depth,st] : depth_stats) {
        Json d(Json::Object{});
        d["selections"]=static_cast<int64_t>(st.selections);
        d["type_probes"]=static_cast<int64_t>(st.type_probes);
        d["zero_states"]=static_cast<int64_t>(st.zero_states);
        d["incomplete_states"]=static_cast<int64_t>(st.incomplete_states);
        d["candidate_trials"]=static_cast<int64_t>(st.candidate_trials);
        d["candidate_batches"]=static_cast<int64_t>(st.candidate_batches);
        d["backtracks"]=static_cast<int64_t>(st.backtracks);
        d["verification_failures"]=static_cast<int64_t>(st.verification_failures);
        ds[to_string(depth)]=move(d);
    }
    Json ts(Json::Object{});
    for (const auto& [type,st] : type_stats) {
        Json t(Json::Object{});
        t["probes"]=static_cast<int64_t>(st.probes);
        t["with_candidates"]=static_cast<int64_t>(st.with_candidates);
        t["zero_finished"]=static_cast<int64_t>(st.zero_finished);
        t["incomplete"]=static_cast<int64_t>(st.incomplete);
        t["cap_hits"]=static_cast<int64_t>(st.cap_hits);
        t["selected"]=static_cast<int64_t>(st.selected);
        t["min_candidates_seen"]=static_cast<int64_t>(
            st.min_candidates==numeric_limits<uint64_t>::max()?0:st.min_candidates);
        t["placement_diagnostics"]=placement_diagnostics_json(st.diagnostics,true);
        ts[pb.parts[type].id]=move(t);
    }
    result["statistics"]=Json(Json::Object{
        {"selections",static_cast<int64_t>(stats.selections)},
        {"frames_created",static_cast<int64_t>(stats.frames_created)},
        {"type_probes",static_cast<int64_t>(stats.type_probes)},
        {"zero_type_evals",static_cast<int64_t>(stats.zero_type_evals)},
        {"incomplete_selection_backtracks",static_cast<int64_t>(stats.incomplete_selection_backtracks)},
        {"selected_types",static_cast<int64_t>(stats.selected_types)},
        {"candidate_trials",static_cast<int64_t>(stats.candidate_trials)},
        {"candidate_batches",static_cast<int64_t>(stats.candidate_batches)},
        {"candidate_cap_hits",static_cast<int64_t>(stats.candidate_cap_hits)},
        {"backtracks",static_cast<int64_t>(stats.backtracks)},
        {"verification_failures",static_cast<int64_t>(stats.verification_failures)},
        {"frame_trial_caps_hit",static_cast<int64_t>(stats.frame_trial_caps_hit)},
        {"max_depth",static_cast<int64_t>(stats.max_depth)},
        {"best_partial_parts",static_cast<int64_t>(stats.best_partial_parts)},
        {"probe_wall_sec",stats.probe_wall_sec},
        {"candidate_continuation_wall_sec",stats.candidate_continuation_wall_sec}});
    result["depth_stats"]=move(ds);
    Json zero_agg(Json::Array{});
    for (const auto& [depth,by_type] : zero_rejections_by_depth_type) {
        for (const auto& [type,diagnostics] : by_type) {
            Json entry(Json::Object{});
            entry["depth"]=static_cast<int64_t>(depth);
            entry["type_id"]=pb.parts[type].id;
            entry["zero_probe_count"]=static_cast<int64_t>(zero_probe_count_by_depth_type[depth][type]);
            entry["placement_diagnostics"]=placement_diagnostics_json(diagnostics,false);
            zero_agg.push_back(move(entry));
        }
    }
    result["zero_rejections_by_depth_type"]=move(zero_agg);
    result["type_probe_stats"]=move(ts);
    result["zero_event_samples"]=move(zero_events);
    result["best_partial_layout"]=model.encode(best_layout);
    result["limitations"]=Json(Json::Array{
        "Heuristic and incomplete: static top-K shortlist, candidate caps and per-type probe budgets can lose solutions.",
        "A finished-zero candidate probe is used as a fail-first backtrack signal; an unplaced part might in principle be placeable after another part, so this is intentionally not an infeasibility proof.",
        "No exact cavity proof or critical-events global three-line enumeration is used.",
        "Complete layouts are rechecked with exact polygon bounds/collision/support; side-contact conditions are enforced by candidate generation."
    });

    auto poses_json=[&](const Layout& layout) {
        Json poses(Json::Object{});
        poses["schema"]="face-layout-poses/v1";
        Json placements(Json::Array{});
        for (const auto& tile : layout) placements.push_back(probe_tile_json(model,tile));
        poses["placements"]=move(placements);
        return poses;
    };
    const string result_path=(fs::path(opts.output)/"hardest_first_result.json").string();
    if (found) {
        Json validation=exact_validate_layout(found_layout);
        result["validation"]=validation;
        result["layout"]=model.encode(found_layout);
        write_text_atomic((fs::path(opts.output)/"hardest_first_poses.json").string(),
                          json_dump(poses_json(found_layout),2));
        write_probe_scad(model,found_layout,(fs::path(opts.output)/"hardest_first_preview.scad").string());
        result["poses_file"]=(fs::path(opts.output)/"hardest_first_poses.json").string();
    } else {
        result["validation"]=Json(Json::Object{{"passed",false},
            {"reason","no complete verified layout found within this heuristic search budget"}});
        write_text_atomic((fs::path(opts.output)/"hardest_first_best_poses.json").string(),
                          json_dump(poses_json(best_layout),2));
        write_probe_scad(model,best_layout,(fs::path(opts.output)/"hardest_first_best_preview.scad").string());
    }
    write_text_atomic(result_path,json_dump(result,2));
    cout<<"hardest_first_found="<<(found?"yes":"no")
        <<" timed_out="<<(timed_out?"yes":"no")
        <<" placed="<<(found?found_layout.size():best_layout.size())
        <<" total="<<total_parts
        <<" selections="<<stats.selections
        <<" type_probes="<<stats.type_probes
        <<" candidate_trials="<<stats.candidate_trials
        <<" backtracks="<<stats.backtracks
        <<" zero_evals="<<stats.zero_type_evals
        <<" incomplete_backtracks="<<stats.incomplete_selection_backtracks
        <<" elapsed_sec="<<elapsed<<"\n";
    cout<<"hardest_first_result="<<result_path<<"\n";
    return 0;
}


// ---------------------------------------------------------------------------
// Static-order, type-branch hardest-first DFS.
//
// This is the scheduling model requested for the product prototype:
//   * static difficulty is computed once per type and sorted once;
//   * at each state, remaining types are considered in that cached order;
//   * trying a type is the feasibility check; there is no separate "is the
//     remaining cavity big enough" proof phase;
//   * if type P cannot produce a candidate, or all tested P poses lead to dead
//     subtrees, only the P-as-next branch is pruned.  P stays in the inventory
//     and will be seen again in the child state after another type is placed;
//   * when every type branch at a state fails, only then does the state
//     backtrack.
//
// Candidate generation has per-type generation/trial budgets.  A branch that
// hits a budget is still heuristic, not a proof that P or the state is
// geometrically impossible.
static int hardest_first_branching_search(Model& model,const Problem& pb,const CliOptions& opts) {
    if (model.lazy_type_order.empty() || model.part_priority.empty())
        throw runtime_error("UNSUPPORTED: --hardest-first requires input search geometric_packing=true "
                            "(or another mode that initializes the persistent candidate cursor)");
    SearchConfig cfg=pb.cfg;
    apply_runtime_overrides(cfg,opts);
    const double total_seconds=opts.time_sec.value_or(cfg.time_budget_sec);
    const size_t candidate_batch=max<size_t>(1,
        opts.hardest_first_batch.value_or(opts.hardest_first_probe_candidates.value_or(8)));
    const double progress_every_sec=opts.hardest_first_progress_every_sec.value_or(10.0);
    if (!(progress_every_sec>0 && progress_every_sec<=3600.0))
        throw runtime_error("INVALID: --hardest-first-progress-every-sec must be in (0,3600]");
    const size_t max_candidate_trials_per_type=opts.hardest_first_max_trials_per_frame.value_or(0);
    const bool honor_phases=opts.hardest_first_honor_phases;
    const bool dynamic_branch_order=opts.hardest_first_dynamic_branch_order;
    const size_t prefetch_candidate_cap=dynamic_branch_order
        ? max<size_t>(candidate_batch,opts.hardest_first_probe_candidates.value_or(candidate_batch))
        : candidate_batch;
    const uint64_t candidate_order_seed=static_cast<uint64_t>(max(0.0,
        floor(cfg.extra.at("candidate_order_seed").n(0))));
    const auto started=chrono::steady_clock::now();
    const auto deadline=search_deadline_after(started,total_seconds);

    size_t total_parts=0;
    for (const auto& part : pb.parts) total_parts+=static_cast<size_t>(part.quantity);

    // Load the optional warm-start seed.  A seed is only a diagnostic warm
    // start; the product mode still starts from the empty box by default.
    Layout current_layout;
    vector<int> remaining;
    if (!opts.hardest_first_seed.empty()) {
        current_layout=load_partial_seed_layout(model,opts.hardest_first_seed,remaining,"hardest-first seed");
        if (current_layout.size()>=total_parts)
            throw runtime_error("INVALID: --hardest-first-seed already contains a complete inventory");
    } else {
        remaining.resize(pb.parts.size());
        for (size_t t=0;t<remaining.size();++t) remaining[t]=pb.parts[t].quantity;
    }
    size_t initial_seed_parts=current_layout.size();
    Layout best_layout=current_layout;
    Layout found_layout;
    double accumulated_elapsed_sec=0;
    bool resumed=false;

    const auto static_info=score_part_difficulty(pb,model.width*model.depth);
    vector<size_t> static_order(static_info.size());
    iota(static_order.begin(),static_order.end(),0);
    stable_sort(static_order.begin(),static_order.end(),[&](size_t a,size_t b) {
        return more_difficult(static_info,pb,a,b);
    });
    // Optional diagnostic/portfolio order: place the listed type IDs first in
    // exactly that order, followed by types ranked by footprint.
    bool forced_type_order=false;
    const auto& forced=cfg.extra.has("difficulty_type_order") ? cfg.extra.at("difficulty_type_order")
                                                            : cfg.extra.at("priority_types");
    if (forced.is_arr()) {
        map<string,size_t> rank;
        size_t next_rank=0;
        for (const auto& idj : forced.a()) {
            const string id=idj.s();
            if (rank.emplace(id,next_rank).second) ++next_rank;
        }
        if (!rank.empty()) {
            forced_type_order=true;
            stable_sort(static_order.begin(),static_order.end(),[&](size_t a,size_t b) {
                auto ra=rank.find(pb.parts[a].id), rb=rank.find(pb.parts[b].id);
                const size_t va=ra==rank.end()?numeric_limits<size_t>::max():ra->second;
                const size_t vb=rb==rank.end()?numeric_limits<size_t>::max():rb->second;
                if (va!=vb) return va<vb;
                return more_difficult(static_info,pb,a,b);
            });
        }
    }

    struct DepthStat {
        uint64_t states=0,type_branch_attempts=0,type_branch_prunes=0;
        uint64_t candidate_trials=0,candidate_batches=0,backtracks=0;
        uint64_t verification_failures=0;
    };
    struct TypeStat {
        uint64_t branches=0,with_candidates=0,no_candidate_finished=0,no_candidate_incomplete=0;
        uint64_t candidate_trials=0,subtree_failures=0,trial_caps_hit=0,generation_budget_hits=0;
        uint64_t candidate_batches=0;
        PlacementDiagnostics diagnostics;
    };
    struct SearchStats {
        uint64_t states=0,type_branch_attempts=0,type_branch_prunes=0;
        uint64_t branches_with_candidates=0,branches_no_candidate_finished=0;
        uint64_t branches_no_candidate_incomplete=0;
        uint64_t candidate_trials=0,candidate_batches=0,subtree_failures=0;
        uint64_t backtracks=0,trial_caps_hit=0,generation_budget_hits=0,verification_failures=0;
        uint64_t async_started=0,async_merged_batches=0,async_merged_candidates=0,async_no_worker=0;
        size_t max_depth=0,max_backtrack_depth=0,best_partial_parts=0;
        double candidate_generation_sec=0;
        bool timed_out=false,found=false;
    } stats;
    stats.best_partial_parts=current_layout.size();
    map<size_t,DepthStat> depth_stats;
    map<size_t,TypeStat> type_stats;
    Json zero_events(Json::Array{});
    map<size_t,map<size_t,PlacementDiagnostics>> zero_rejections_by_depth_type;
    map<size_t,map<size_t,uint64_t>> zero_probe_count_by_depth_type;
    Json found_validation(Json::Object{});
    auto note_best=[&](const Layout& layout) {
        if (layout.size()>stats.best_partial_parts) {
            stats.best_partial_parts=layout.size();
            best_layout=layout;
        }
    };
    auto exact_validate_layout=[&](const Layout& layout) {
        Json v(Json::Object{});
        bool ok=true;
        string reason;
        vector<int> counts(pb.parts.size());
        for (size_t t=0;t<counts.size();++t) counts[t]=pb.parts[t].quantity;
        for (const auto& tile : layout) {
            if (tile.type>=counts.size()) {ok=false;reason="unknown type";break;}
            if (--counts[tile.type]<0) {ok=false;reason="too many instances of "+pb.parts[tile.type].id;break;}
        }
        if (ok) for (size_t t=0;t<counts.size();++t) if (counts[t]!=0) {
            ok=false; reason="missing type "+pb.parts[t].id; break;
        }
        Layout prior;
        if (ok) {
            prior.reserve(layout.size());
            for (size_t i=0;i<layout.size();++i) {
                const auto& tile=layout[i];
                if (!model.fits(tile,prior,true)) {
                    ok=false;
                    reason="exact polygon/bounds/support verification failed at placement "+
                           to_string(i+1)+" ("+pb.parts[tile.type].id+")";
                    break;
                }
                prior.push_back(tile);
            }
        }
        v["passed"]=ok;
        v["reason"]=reason;
        v["parts"]=static_cast<int64_t>(layout.size());
        v["exact_polygon_bounds_and_collision_recheck"]=ok;
        v["exact_horizontal_support_recheck"]=ok;
        v["side_contact_constraint"]="enforced while generating each candidate from contact equations";
        v["inventory_complete"]=ok;
        v["height_mm"]=layout_height(layout);
        return v;
    };
    auto poses_json=[&](const Layout& layout) {
        Json poses(Json::Object{});
        poses["schema"]="face-layout-poses/v1";
        Json placements(Json::Array{});
        for (const auto& tile : layout) placements.push_back(probe_tile_json(model,tile));
        poses["placements"]=move(placements);
        return poses;
    };

    // -----------------------------------------------------------------------
    // Explicit DFS stack.  Every frame is serializable: it stores the type
    // cursor at this state, the active type branch, the lazy candidate producer
    // cursor, the append-only candidate list and the next candidate index.
    // -----------------------------------------------------------------------
    struct PrefetchedBranch {
        size_t type=0;
        ProbeCandidateProducer producer;
        vector<Tile> candidates;
        uint64_t batches=0;
        double generation_sec=0;
        bool any_candidates=false;
        bool timed_out=false;
        bool cap_hit=false;
    };
    struct AsyncCandidateResult {
        ProbeCandidateProducer producer;
        vector<Tile> candidates;
        uint64_t batches=0;
        double generation_sec=0;
        bool interrupted=false;
        bool timed_out=false;
    };
    struct Frame {
        size_t depth=0;
        size_t type_cursor=0;
        bool state_counted=false;
        bool has_active=false;
        size_t active_type=0;
        ProbeCandidateProducer producer;
        vector<Tile> candidates;
        size_t next=0;
        uint64_t trials=0,batches=0;
        double generation_sec=0;
        bool any_candidates=false;
        bool prefetch_done=false;
        bool branch_order_ready=false;
        vector<size_t> branch_order;
        vector<PrefetchedBranch> prefetched;
        // While the main thread explores a child subtree, at most one batch
        // for this frame can be generated by a worker.  The producer is moved
        // into the future and merged back at the next safe point.
        bool async_running=false;
        std::future<AsyncCandidateResult> async_future;
    };
    vector<Frame> frames;
    size_t root_depth=current_layout.size();

    auto encode_layout_json=[&](const Layout& layout) {
        Json arr(Json::Array{});
        for (const auto& tile : layout) arr.push_back(probe_tile_json(model,tile));
        return arr;
    };
    auto decode_checkpoint_tile=[&](const Json& row,Tile& tile,string& why)->bool {
        if (!row.is_obj()) {why="tile is not an object";return false;}
        const string id=row.at("type_id").s();
        auto entry=find_if(pb.parts.begin(),pb.parts.end(),[&](const auto& part) {return part.id==id;});
        if (entry==pb.parts.end()) {why="unknown type id "+id;return false;}
        const size_t type=static_cast<size_t>(entry-pb.parts.begin());
        const double z=row.at("z_mm").n(numeric_limits<double>::quiet_NaN());
        const double form_index=row.at("form_index").n(-1);
        const double degrees=row.at("rotation_deg").n(numeric_limits<double>::quiet_NaN());
        const auto& position=row.at("position_mm");
        if (form_index>=0 && form_index<model.shapes[type].size() && floor(form_index)==form_index &&
            std::isfinite(degrees) && position.is_arr() && position.a().size()==3 &&
            std::isfinite(z)) {
            const size_t fi=static_cast<size_t>(form_index);
            const auto& form=model.shapes[type][fi];
            const double angle=remainder(degrees,360.0)*PI/180.0;
            Poly rotated=Model::rotate(form.poly,cos(angle),sin(angle));
            const Vec2 origin{position[0].n(),position[1].n()};
            Poly world=translate_poly(rotated,origin);
            tile=Tile(type,move(world),z,row.at("height_mm").n(form.height),
                row.at("third_face_gap_mm").is_num() ? optional<double>(row.at("third_face_gap_mm").n()) : nullopt,
                static_cast<int>(row.at("preferred_side_contacts").n(0)),
                row.at("side_overlap_score").n(0));
            tile.has_profile_pose=true;
            tile.profile_form_index=fi;
            tile.profile_c=cos(angle);
            tile.profile_s=sin(angle);
            tile.profile_origin=origin;
        } else {
            if (!row.at("outer_mm").is_arr()) {why="tile has no form pose or outer outline";return false;}
            Poly poly{read_points(row.at("outer_mm"),"checkpoint tile outer"),{}};
            ensure_winding(poly.outer,true);
            for (const auto& ring : row.at("holes_mm").a()) {
                auto hole=read_points(ring,"checkpoint tile hole");
                ensure_winding(hole,false);
                poly.holes.push_back(move(hole));
            }
            const double height=row.at("height_mm").n(numeric_limits<double>::quiet_NaN());
            if (!std::isfinite(z) || !(height>0)) {why="tile has invalid z/height";return false;}
            tile=Tile(type,move(poly),z,height);
        }
        tile.exact_key=make_shared<const HashedTileKey>(tile_key(tile,tile.poly()));
        return true;
    };
    auto decode_checkpoint_layout=[&](const Json& arr,Layout& out,string& why)->bool {
        if (!arr.is_arr()) {why="layout is not an array";return false;}
        out.clear();
        for (const auto& row : arr.a()) {
            Tile tile(0,Poly{{{0,0},{1,0},{1,1},{0,1}},{}},0,1);
            if (!decode_checkpoint_tile(row,tile,why)) return false;
            if (!model.fits(tile,out)) {why="checkpoint layout placement failed exact geometry check";return false;}
            out.push_back(move(tile));
        }
        return true;
    };
    auto producer_to_json=[&](const ProbeCandidateProducer& producer) {
        Json j(Json::Object{});
        j["initialized"]=producer.initialized;
        j["finished"]=producer.finished;
        j["batches"]=static_cast<int64_t>(producer.batches);
        j["matches"]=static_cast<int64_t>(producer.matches);
        Json cursor(Json::Object{});
        Json after(Json::Array{});
        for (size_t k=0;k<producer.cursor.after.size();++k)
            after.push_back(static_cast<int64_t>(producer.cursor.after[k]));
        cursor["after"]=move(after);
        cursor["started"]=producer.cursor.started;
        cursor["positioned"]=producer.cursor.positioned;
        cursor["finished"]=producer.cursor.finished;
        cursor["at_type_start"]=producer.cursor.at_type_start;
        cursor["single_type"]=producer.cursor.single_type;
        Json circle_origins(Json::Array{});
        for (const auto& [x,y,zv] : producer.cursor.analytic_circle_origins)
            circle_origins.push_back(Json::Array{static_cast<int64_t>(x),
                static_cast<int64_t>(y),static_cast<int64_t>(zv)});
        cursor["analytic_circle_origins"]=move(circle_origins);
        j["cursor"]=move(cursor);
        return j;
    };
    auto producer_from_json=[&](const Json& j,ProbeCandidateProducer& producer,string& why)->bool {
        if (!j.is_obj()) {why="producer is not an object";return false;}
        producer=ProbeCandidateProducer{};
        producer.initialized=j.at("initialized").b(false);
        producer.finished=j.at("finished").b(false);
        producer.batches=static_cast<uint64_t>(max(0.0,j.at("batches").n(0)));
        producer.matches=static_cast<uint64_t>(max(0.0,j.at("matches").n(0)));
        const auto& cursor=j.at("cursor");
        const auto& after=cursor.at("after");
        for (size_t k=0;k<producer.cursor.after.size();++k)
            producer.cursor.after[k]=static_cast<size_t>(max(0.0,after[k].n(0)));
        producer.cursor.started=cursor.at("started").b(false);
        producer.cursor.positioned=cursor.at("positioned").b(false);
        producer.cursor.finished=cursor.at("finished").b(false);
        producer.cursor.at_type_start=cursor.at("at_type_start").b(false);
        producer.cursor.single_type=cursor.at("single_type").b(false);
        const Json& circle_origins=cursor.at("analytic_circle_origins");
        if (circle_origins.is_arr()) {
            for (const auto& row : circle_origins.a()) {
                if (!row.is_arr()||row.a().size()<3) continue;
                producer.cursor.analytic_circle_origins.emplace(
                    static_cast<int64_t>(llround(row.a()[0].n(0))),
                    static_cast<int64_t>(llround(row.a()[1].n(0))),
                    static_cast<int64_t>(llround(row.a()[2].n(0))));
            }
        }
        return true;
    };
    auto frame_to_json=[&](const Frame& frame) {
        Json j(Json::Object{});
        j["depth"]=static_cast<int64_t>(frame.depth);
        j["type_cursor"]=static_cast<int64_t>(frame.type_cursor);
        j["state_counted"]=frame.state_counted;
        j["has_active"]=frame.has_active;
        if (frame.has_active) j["active_type"]=pb.parts[frame.active_type].id;
        j["next"]=0;
        j["trials"]=static_cast<int64_t>(frame.trials);
        j["batches"]=static_cast<int64_t>(frame.batches);
        j["generation_sec"]=frame.generation_sec;
        j["any_candidates"]=frame.any_candidates;
        Json candidates(Json::Array{});
        // Candidates before frame.next have already been moved into placement
        // attempts; their Tile objects are moved-from.  Only the untried suffix
        // is needed to resume this branch.
        for (size_t i=frame.next;i<frame.candidates.size();++i) {
            const Tile& tile=frame.candidates[i];
            Json row=probe_tile_json(model,tile);
            if (tile.third_gap) row["third_face_gap_mm"]=*tile.third_gap;
            row["preferred_side_contacts"]=static_cast<int64_t>(tile.preferred_side_contacts);
            row["side_overlap_score"]=tile.side_overlap_score;
            candidates.push_back(move(row));
        }
        j["candidates"]=move(candidates);
        j["producer"]=producer_to_json(frame.producer);
        j["prefetch_done"]=frame.prefetch_done;
        j["branch_order_ready"]=frame.branch_order_ready;
        Json branch_order(Json::Array{});
        for (size_t type : frame.branch_order) branch_order.push_back(pb.parts[type].id);
        j["branch_order"]=move(branch_order);
        Json prefetched(Json::Array{});
        for (const auto& branch : frame.prefetched) {
            Json b(Json::Object{});
            b["type_id"]=pb.parts[branch.type].id;
            b["batches"]=static_cast<int64_t>(branch.batches);
            b["generation_sec"]=branch.generation_sec;
            b["any_candidates"]=branch.any_candidates;
            b["timed_out"]=branch.timed_out;
            b["cap_hit"]=branch.cap_hit;
            Json branch_candidates(Json::Array{});
            for (const auto& tile : branch.candidates) {
                Json row=probe_tile_json(model,tile);
                if (tile.third_gap) row["third_face_gap_mm"]=*tile.third_gap;
                row["preferred_side_contacts"]=static_cast<int64_t>(tile.preferred_side_contacts);
                row["side_overlap_score"]=tile.side_overlap_score;
                branch_candidates.push_back(move(row));
            }
            b["candidates"]=move(branch_candidates);
            b["producer"]=producer_to_json(branch.producer);
            prefetched.push_back(move(b));
        }
        j["prefetched"]=move(prefetched);
        return j;
    };

    const string checkpoint_path=opts.checkpoint.empty()
        ? (fs::path(opts.output)/"hardest_first_checkpoint.json").string()
        : opts.checkpoint;
    const double checkpoint_interval=opts.checkpoint_every_sec.value_or(30.0);
    auto elapsed_total_now=[&] {
        return accumulated_elapsed_sec + chrono::duration<double>(chrono::steady_clock::now()-started).count();
    };
    function<void()> save_checkpoint;
    save_checkpoint=[&] {
        Json checkpoint(Json::Object{});
        checkpoint["schema"]="face-tiling-hardest-first-checkpoint/v1";
        checkpoint["static_score"]=part_difficulty_metric;
        checkpoint["full_input_hash"]=pb.full_hash;
        checkpoint["fixed_input_hash"]=pb.fixed_hash;
        checkpoint["root_depth"]=static_cast<int64_t>(root_depth);
        checkpoint["seed_parts"]=static_cast<int64_t>(initial_seed_parts);
        checkpoint["elapsed_sec_total"]=elapsed_total_now();
        checkpoint["exhausted"]=frames.empty() && !stats.found;
        Json rem(Json::Array{});
        for (int value : remaining) rem.push_back(static_cast<int64_t>(value));
        checkpoint["remaining"]=move(rem);
        checkpoint["current_layout"]=encode_layout_json(current_layout);
        checkpoint["best_layout"]=encode_layout_json(best_layout);
        checkpoint["statistics"]=Json(Json::Object{
            {"state_expansions",static_cast<int64_t>(stats.states)},
            {"type_branch_attempts",static_cast<int64_t>(stats.type_branch_attempts)},
            {"type_branch_prunes",static_cast<int64_t>(stats.type_branch_prunes)},
            {"branches_with_candidates",static_cast<int64_t>(stats.branches_with_candidates)},
            {"branches_no_candidate_finished",static_cast<int64_t>(stats.branches_no_candidate_finished)},
            {"branches_no_candidate_incomplete",static_cast<int64_t>(stats.branches_no_candidate_incomplete)},
            {"candidate_trials",static_cast<int64_t>(stats.candidate_trials)},
            {"candidate_batches",static_cast<int64_t>(stats.candidate_batches)},
            {"subtree_failures",static_cast<int64_t>(stats.subtree_failures)},
            {"backtracks",static_cast<int64_t>(stats.backtracks)},
            {"trial_caps_hit",static_cast<int64_t>(stats.trial_caps_hit)},
            {"generation_budget_hits",static_cast<int64_t>(stats.generation_budget_hits)},
            {"verification_failures",static_cast<int64_t>(stats.verification_failures)},
            {"max_depth",static_cast<int64_t>(stats.max_depth)},
            {"max_backtrack_depth",static_cast<int64_t>(stats.max_backtrack_depth)},
            {"best_partial_parts",static_cast<int64_t>(stats.best_partial_parts)},
            {"candidate_generation_sec",stats.candidate_generation_sec},
            {"async_started",static_cast<int64_t>(stats.async_started)},
            {"async_merged_batches",static_cast<int64_t>(stats.async_merged_batches)},
            {"async_merged_candidates",static_cast<int64_t>(stats.async_merged_candidates)},
            {"async_no_worker",static_cast<int64_t>(stats.async_no_worker)}});
        Json saved_frames(Json::Array{});
        for (size_t fi=0;fi<frames.size();++fi) {
            saved_frames.push_back(frame_to_json(frames[fi]));
        }
        checkpoint["frames"]=move(saved_frames);
        const string text=json_dump(checkpoint,2);
        write_text_atomic(checkpoint_path,text);
    };

    if (!opts.resume.empty()) {
        Json checkpoint=parse_json_file(opts.resume);
        if (checkpoint.at("schema").s()!="face-tiling-hardest-first-checkpoint/v1")
            throw runtime_error("CHECKPOINT: expected face-tiling-hardest-first-checkpoint/v1");
        if (checkpoint.at("static_score").s()!=part_difficulty_metric)
            throw runtime_error("CHECKPOINT: resume requires the same part difficulty scoring policy");
        if (checkpoint.at("full_input_hash").s()!=pb.full_hash)
            throw runtime_error("CHECKPOINT: full input hash mismatch for hardest-first v2 resume");
        resumed=true;
        accumulated_elapsed_sec=checkpoint.at("elapsed_sec_total").n(0);
        initial_seed_parts=static_cast<size_t>(max(0.0,checkpoint.at("seed_parts").n(0)));
        root_depth=static_cast<size_t>(max(0.0,checkpoint.at("root_depth").n(0)));
        string why;
        if (!decode_checkpoint_layout(checkpoint.at("current_layout"),current_layout,why))
            throw runtime_error("CHECKPOINT: current layout invalid: "+why);
        if (!decode_checkpoint_layout(checkpoint.at("best_layout"),best_layout,why))
            throw runtime_error("CHECKPOINT: best layout invalid: "+why);
        remaining.assign(pb.parts.size(),0);
        const auto& rem=checkpoint.at("remaining");
        if (!rem.is_arr() || rem.a().size()!=remaining.size())
            throw runtime_error("CHECKPOINT: remaining inventory shape mismatch");
        for (size_t t=0;t<remaining.size();++t)
            remaining[t]=(int)llround(rem[t].n(0));
        const auto& s=checkpoint.at("statistics");
        auto getu=[&](const char* key)->uint64_t {
            return static_cast<uint64_t>(max(0.0,s.at(key).n(0)));
        };
        stats.states=getu("state_expansions");
        stats.type_branch_attempts=getu("type_branch_attempts");
        stats.type_branch_prunes=getu("type_branch_prunes");
        stats.branches_with_candidates=getu("branches_with_candidates");
        stats.branches_no_candidate_finished=getu("branches_no_candidate_finished");
        stats.branches_no_candidate_incomplete=getu("branches_no_candidate_incomplete");
        stats.candidate_trials=getu("candidate_trials");
        stats.candidate_batches=getu("candidate_batches");
        stats.subtree_failures=getu("subtree_failures");
        stats.backtracks=getu("backtracks");
        stats.trial_caps_hit=getu("trial_caps_hit");
        stats.generation_budget_hits=getu("generation_budget_hits");
        stats.verification_failures=getu("verification_failures");
        stats.max_depth=static_cast<size_t>(getu("max_depth"));
        stats.max_backtrack_depth=static_cast<size_t>(getu("max_backtrack_depth"));
        stats.best_partial_parts=static_cast<size_t>(getu("best_partial_parts"));
        stats.candidate_generation_sec=s.at("candidate_generation_sec").n(0);
        stats.async_started=getu("async_started");
        stats.async_merged_batches=getu("async_merged_batches");
        stats.async_merged_candidates=getu("async_merged_candidates");
        stats.async_no_worker=getu("async_no_worker");
        stats.timed_out=false;
        stats.found=false;
        const auto& frame_arr=checkpoint.at("frames");
        if (!frame_arr.is_arr()) throw runtime_error("CHECKPOINT: frames must be an array");
        frames.clear();
        for (const auto& fj : frame_arr.a()) {
            Frame frame;
            frame.depth=static_cast<size_t>(max(0.0,fj.at("depth").n(0)));
            frame.type_cursor=static_cast<size_t>(max(0.0,fj.at("type_cursor").n(0)));
            frame.state_counted=fj.at("state_counted").b(false);
            frame.has_active=fj.at("has_active").b(false);
            if (frame.has_active) {
                const string active_id=fj.at("active_type").s();
                auto entry=find_if(pb.parts.begin(),pb.parts.end(),[&](const auto& part) {return part.id==active_id;});
                if (entry==pb.parts.end()) throw runtime_error("CHECKPOINT: unknown active type "+active_id);
                frame.active_type=static_cast<size_t>(entry-pb.parts.begin());
                if (!producer_from_json(fj.at("producer"),frame.producer,why))
                    throw runtime_error("CHECKPOINT: bad candidate producer: "+why);
                const auto& cj=fj.at("candidates");
                if (!cj.is_arr()) throw runtime_error("CHECKPOINT: candidates must be an array");
                for (const auto& row : cj.a()) {
                    Tile tile(0,Poly{{{0,0},{1,0},{1,1},{0,1}},{}},0,1);
                    if (!decode_checkpoint_tile(row,tile,why))
                        throw runtime_error("CHECKPOINT: bad candidate tile: "+why);
                    frame.candidates.push_back(move(tile));
                }
                frame.next=static_cast<size_t>(max(0.0,fj.at("next").n(0)));
                frame.trials=static_cast<uint64_t>(max(0.0,fj.at("trials").n(0)));
                frame.batches=static_cast<uint64_t>(max(0.0,fj.at("batches").n(0)));
                frame.generation_sec=fj.at("generation_sec").n(0);
                frame.any_candidates=fj.at("any_candidates").b(false);
                if (frame.next>frame.candidates.size())
                    throw runtime_error("CHECKPOINT: candidate next index exceeds candidate list");
            }
            frame.prefetch_done=fj.at("prefetch_done").b(false);
            const auto& pfj=fj.at("prefetched");
            if (pfj.is_arr()) {
                for (const auto& bj : pfj.a()) {
                    PrefetchedBranch branch;
                    const string type_id=bj.at("type_id").s();
                    auto entry=find_if(pb.parts.begin(),pb.parts.end(),[&](const auto& part) {return part.id==type_id;});
                    if (entry==pb.parts.end()) throw runtime_error("CHECKPOINT: unknown prefetched type "+type_id);
                    branch.type=static_cast<size_t>(entry-pb.parts.begin());
                    branch.batches=static_cast<uint64_t>(max(0.0,bj.at("batches").n(0)));
                    branch.generation_sec=bj.at("generation_sec").n(0);
                    branch.any_candidates=bj.at("any_candidates").b(false);
                    branch.timed_out=bj.at("timed_out").b(false);
                    branch.cap_hit=bj.at("cap_hit").b(false);
                    if (!producer_from_json(bj.at("producer"),branch.producer,why))
                        throw runtime_error("CHECKPOINT: bad prefetched producer: "+why);
                    const auto& cj=bj.at("candidates");
                    if (!cj.is_arr()) throw runtime_error("CHECKPOINT: prefetched candidates must be an array");
                    for (const auto& row : cj.a()) {
                        Tile tile(0,Poly{{{0,0},{1,0},{1,1},{0,1}},{}},0,1);
                        if (!decode_checkpoint_tile(row,tile,why))
                            throw runtime_error("CHECKPOINT: bad prefetched tile: "+why);
                        branch.candidates.push_back(move(tile));
                    }
                    frame.prefetched.push_back(move(branch));
                }
            }
            frame.branch_order_ready=fj.at("branch_order_ready").b(false);
            const auto& boj=fj.at("branch_order");
            if (boj.is_arr()) {
                for (const auto& idj : boj.a()) {
                    const string type_id=idj.s();
                    auto entry=find_if(pb.parts.begin(),pb.parts.end(),[&](const auto& part) {return part.id==type_id;});
                    if (entry==pb.parts.end()) throw runtime_error("CHECKPOINT: unknown branch-order type "+type_id);
                    frame.branch_order.push_back(static_cast<size_t>(entry-pb.parts.begin()));
                }
            }
            frames.push_back(move(frame));
        }
        if (frames.empty() && !checkpoint.at("exhausted").b(false))
            throw runtime_error("CHECKPOINT: empty frame stack without exhausted marker");
    } else {
        Frame root;
        root.depth=current_layout.size();
        frames.push_back(move(root));
    }

    // Parallel type-probe workers use independent Model instances.  The
    // current Model has legacy mutable generation flags, so sharing one Model
    // across these workers would race.  Each worker model is used by at most
    // one async task at a time; results are joined before the main DFS moves.
    const size_t worker_count=min<size_t>(max<size_t>(1,static_cast<size_t>(cfg.threads)),8);
    vector<unique_ptr<Model>> worker_models;
    if (worker_count>1) {
        worker_models.reserve(worker_count);
        for (size_t i=0;i<worker_count;++i)
            worker_models.push_back(make_unique<Model>(pb,opts.local_rect_cover,opts.cavity_constraints));
    }
    mutex worker_pool_mutex;
    vector<size_t> free_worker_indices;
    for (size_t i=0;i<worker_models.size();++i) free_worker_indices.push_back(i);
    auto acquire_worker=[&]() -> optional<size_t> {
        lock_guard<mutex> lock(worker_pool_mutex);
        if (free_worker_indices.empty()) return nullopt;
        size_t index=free_worker_indices.back();
        free_worker_indices.pop_back();
        return index;
    };
    auto release_worker=[&](size_t index) {
        lock_guard<mutex> lock(worker_pool_mutex);
        free_worker_indices.push_back(index);
    };

    auto join_frame_async=[&](Frame& frame) {
        if (!frame.async_running) return;
        AsyncCandidateResult result=frame.async_future.get();
        frame.async_running=false;
        frame.producer=move(result.producer);
        if (!result.candidates.empty()) {
            frame.any_candidates=true;
            frame.candidates.insert(frame.candidates.end(),
                make_move_iterator(result.candidates.begin()),
                make_move_iterator(result.candidates.end()));
        }
        frame.batches+=result.batches;
        frame.generation_sec+=result.generation_sec;
        stats.candidate_batches+=result.batches;
        stats.candidate_generation_sec+=result.generation_sec;
        if (result.batches) ++stats.async_merged_batches;
        stats.async_merged_candidates+=result.candidates.size();
        if (frame.active_type<type_stats.size())
            type_stats[frame.active_type].candidate_batches+=result.batches;
        if (result.timed_out) stats.timed_out=true;
    };
    auto join_all_async=[&] {
        for (auto& frame : frames)
            if (frame.async_running) join_frame_async(frame);
    };
    auto start_frame_async=[&](Frame& frame) {
        if (frame.async_running || frame.producer.finished) return;
        auto worker_index=acquire_worker();
        if (!worker_index) {++stats.async_no_worker;return;}
        ++stats.async_started;
        const size_t type=frame.active_type;
        const Layout layout_snapshot=current_layout;
        ProbeCandidateProducer producer=move(frame.producer);
        frame.producer=ProbeCandidateProducer{};
        frame.async_running=true;
        const size_t index=*worker_index;
        frame.async_future=async(launch::async,
            [&,index,type,layout_snapshot,producer=move(producer)]() mutable {
                AsyncCandidateResult result;
                Model& worker=*worker_models[index];
                worker.probe_ignore_horizontal_support=true;
                const auto task_started=chrono::steady_clock::now();
                try {
                    bool interrupted=false;
                    uint64_t batch_matches=0;
                    const auto now=chrono::steady_clock::now();
                    if (now>=deadline) {
                        result.timed_out=true;
                    } else {
                        append_probe_candidate_batch(
                            worker,layout_snapshot,type,producer,result.candidates,
                            deadline,interrupted,batch_matches,candidate_batch);
                        result.batches=1;
                        result.interrupted=interrupted;
                    }
                    worker.probe_target_type.reset();
                    result.producer=move(producer);
                    result.generation_sec=chrono::duration<double>(
                        chrono::steady_clock::now()-task_started).count();
                    release_worker(index);
                    return result;
                } catch (...) {
                    worker.probe_target_type.reset();
                    release_worker(index);
                    throw;
                }
            });
    };

    auto next_progress=started+chrono::duration_cast<chrono::steady_clock::duration>(
        chrono::duration<double>(progress_every_sec));
    auto note_progress=[&] {
        const auto now=chrono::steady_clock::now();
        if (now<next_progress) return;
        const Frame* current_frame=frames.empty() ? nullptr : &frames.back();
        size_t current_type_index=0,remaining_typen=0;
        if (current_frame && current_frame->has_active) {
            int phase=3;
            if (honor_phases) {
                for (size_t t=0;t<remaining.size();++t)
                    if (remaining[t]>0) phase=min(phase,pb.parts[t].phase);
            }
            for (size_t t : static_order) {
                if (remaining[t]<=0) continue;
                if (honor_phases && pb.parts[t].phase!=phase) continue;
                ++remaining_typen;
                if (t==current_frame->active_type) current_type_index=remaining_typen;
            }
        }
        size_t pose_known=0,pose_tried=0;
        bool async_running=false,producer_finished=false;
        size_t prefetched_ready=0;
        string active_id="none";
        if (current_frame && current_frame->has_active) {
            pose_known=current_frame->candidates.size();
            pose_tried=current_frame->trials;
            async_running=current_frame->async_running;
            producer_finished=current_frame->producer.finished;
            prefetched_ready=current_frame->prefetched.size();
            active_id=pb.parts[current_frame->active_type].id;
        }
        const auto wall_now=chrono::system_clock::to_time_t(chrono::system_clock::now());
        tm wall_tm{};
#if defined(_WIN32)
        localtime_s(&wall_tm,&wall_now);
#else
        localtime_r(&wall_now,&wall_tm);
#endif
        char wall_text[32]{};
        strftime(wall_text,sizeof(wall_text),"%Y-%m-%d %H:%M:%S",&wall_tm);
        cout<<"["<<wall_text<<"] hardest_first_live"
            <<" elapsed_sec="<<fixed<<setprecision(1)<<chrono::duration<double>(now-started).count()
            <<" accumulated_sec="<<elapsed_total_now()
            <<" parts="<<current_layout.size()<<"/"<<total_parts
            <<" type="<<current_type_index<<"/"<<remaining_typen
            <<" type_id="<<active_id
            <<" pose="<<pose_tried<<"/"<<pose_known<<"known"
            <<" async="<<(async_running?"yes":"no")
            <<" async_started="<<stats.async_started
            <<" async_merged="<<stats.async_merged_batches
            <<" async_candidates="<<stats.async_merged_candidates
            <<" producer_finished="<<(producer_finished?"yes":"no")
            <<" prefetched="<<prefetched_ready
            <<" frames="<<frames.size()
            <<" states="<<stats.states
            <<" branches="<<stats.type_branch_attempts
            <<" candidate_trials="<<stats.candidate_trials
            <<" backtracks="<<stats.backtracks
            <<" max_backtrack_depth="<<stats.max_backtrack_depth
            <<" best="<<stats.best_partial_parts<<"\n"<<flush;
        next_progress=now+chrono::duration_cast<chrono::steady_clock::duration>(
            chrono::duration<double>(progress_every_sec));
    };

    auto candidate_order_key=[&](const Tile& tile) {
        uint64_t h=candidate_order_seed^0x9e3779b97f4a7c15ULL;
        auto mix=[&](uint64_t v) {
            v+=0x9e3779b97f4a7c15ULL; v=(v^(v>>30))*0xbf58476d1ce4e5b9ULL;
            v=(v^(v>>27))*0x94d049bb133111ebULL; return v^(v>>31);
        };
        h=mix(h^(tile.type+1));
        h=mix(h^bit_cast<uint64_t>(tile.z));
        h=mix(h^bit_cast<uint64_t>(tile.height));
        h=mix(h^bit_cast<uint64_t>(tile.lo.x));
        h=mix(h^bit_cast<uint64_t>(tile.lo.y));
        for (size_t i=0;i<tile.poly().outer.size() && i<4;++i) {
            h=mix(h^bit_cast<uint64_t>(tile.poly().outer[i].x));
            h=mix(h^bit_cast<uint64_t>(tile.poly().outer[i].y));
        }
        return h;
    };
    auto reorder_untried_candidates=[&](Frame& frame) {
        if (!candidate_order_seed || frame.next>=frame.candidates.size()) return;
        sort(frame.candidates.begin()+static_cast<ptrdiff_t>(frame.next),frame.candidates.end(),
            [&](const Tile& a,const Tile& b) {
                return candidate_order_key(a)<candidate_order_key(b);
            });
    };
    auto start_next_type=[&](Frame& frame) -> bool {
        const size_t depth=current_layout.size();
        int current_phase=3;
        if (honor_phases) {
            for (size_t t=0;t<remaining.size();++t)
                if (remaining[t]>0) current_phase=min(current_phase,pb.parts[t].phase);
        }
        const vector<size_t>& active_order=(dynamic_branch_order && frame.branch_order_ready)
            ? frame.branch_order : static_order;
        while (frame.type_cursor<active_order.size()) {
            const size_t type=active_order[frame.type_cursor++];
            if (remaining[type]<=0) continue;
            if (honor_phases && pb.parts[type].phase!=current_phase) continue;
            frame.has_active=true;
            frame.active_type=type;
            auto prefetched=find_if(frame.prefetched.begin(),frame.prefetched.end(),
                [&](const PrefetchedBranch& branch) {return branch.type==type;});
            if (prefetched!=frame.prefetched.end()) {
                frame.producer=move(prefetched->producer);
                // The producer workspace belongs to a worker-model instance.
                // Keep the cursor and accepted candidates, but rebuild the
                // workspace against this process's main model on continuation.
                frame.producer.cursor.workspace.reset();
                frame.candidates=move(prefetched->candidates);
                frame.next=0;
                frame.trials=0;
                frame.batches=prefetched->batches;
                frame.generation_sec=prefetched->generation_sec;
                frame.any_candidates=prefetched->any_candidates;
                frame.prefetched.erase(prefetched);
            } else {
                frame.producer=ProbeCandidateProducer{};
                frame.candidates.clear();
                frame.next=0;
                frame.trials=0;
                frame.batches=0;
                frame.generation_sec=0;
                frame.any_candidates=false;
            }
            ++stats.type_branch_attempts;
            ++depth_stats[depth].type_branch_attempts;
            ++type_stats[type].branches;
            reorder_untried_candidates(frame);
            return true;
        }
        return false;
    };
    auto finish_active_branch=[&](Frame& frame,const string& end_reason) {
        // A branch must not be finalized while a worker still owns its producer.
        if (frame.async_running) join_frame_async(frame);
        auto& type_stat=type_stats[frame.active_type];
        const size_t depth=current_layout.size();
        type_stat.diagnostics.merge(frame.producer.diagnostics);
        ++stats.type_branch_prunes;
        ++depth_stats[depth].type_branch_prunes;
        if (frame.any_candidates) {
            ++stats.branches_with_candidates;
            ++type_stat.with_candidates;
        } else {
            if (frame.producer.finished) {
                ++stats.branches_no_candidate_finished;
                ++type_stat.no_candidate_finished;
            } else {
                ++stats.branches_no_candidate_incomplete;
                ++type_stat.no_candidate_incomplete;
            }
            zero_rejections_by_depth_type[depth][frame.active_type].merge(frame.producer.diagnostics);
            ++zero_probe_count_by_depth_type[depth][frame.active_type];
            if (zero_events.a().size()<512) {
                Json ev(Json::Object{});
                ev["depth"]=static_cast<int64_t>(depth);
                ev["type_id"]=pb.parts[frame.active_type].id;
                ev["finished"]=frame.producer.finished;
                ev["generation_sec"]=frame.generation_sec;
                ev["batches"]=static_cast<int64_t>(frame.batches);
                ev["candidate_trials"]=static_cast<int64_t>(frame.trials);
                ev["end_reason"]=end_reason;
                ev["placement_diagnostics"]=placement_diagnostics_json(frame.producer.diagnostics,true);
                zero_events.push_back(move(ev));
            }
        }
        frame.has_active=false;
    };
    auto pop_state=[&] {
        if (frames.empty()) return;
        if (frames.back().async_running) join_frame_async(frames.back());
        const size_t depth=frames.back().depth;
        frames.pop_back();
        ++stats.backtracks;
        ++depth_stats[depth].backtracks;
        stats.max_backtrack_depth=max(stats.max_backtrack_depth,depth);
        if (current_layout.size()>root_depth) {
            const size_t type=current_layout.back().type;
            ++remaining[type];
            current_layout.pop_back();
            if (!frames.empty() && frames.back().has_active) {
                ++stats.subtree_failures;
                ++type_stats[frames.back().active_type].subtree_failures;
            }
        }
    };

    auto prefetch_frame_types=[&](Frame& frame) {
        frame.prefetch_done=true;
        if (worker_models.size()<=1 || stats.timed_out) return;
        vector<size_t> types;
        int current_phase=3;
        if (honor_phases) {
            for (size_t t=0;t<remaining.size();++t)
                if (remaining[t]>0) current_phase=min(current_phase,pb.parts[t].phase);
        }
        for (size_t pos=frame.type_cursor;pos<static_order.size() && types.size()<worker_models.size();++pos) {
            const size_t type=static_order[pos];
            if (remaining[type]<=0) continue;
            if (honor_phases && pb.parts[type].phase!=current_phase) continue;
            types.push_back(type);
        }
        if (types.size()<=1) return;
        const Layout layout_snapshot=current_layout;
        vector<future<PrefetchedBranch>> futures;
        futures.reserve(types.size());
        for (size_t i=0;i<types.size();++i) {
            auto worker_index=acquire_worker();
            if (!worker_index) break;
            const size_t index=*worker_index;
            const size_t type=types[i];
            futures.push_back(async(launch::async,
                [&,index,type,layout_snapshot]() {
                    PrefetchedBranch branch;
                    branch.type=type;
                    Model& worker=*worker_models[index];
                    worker.probe_ignore_horizontal_support=true;
                    const auto task_started=chrono::steady_clock::now();
                    try {
                        const bool keep_probing=dynamic_branch_order
                            ? branch.candidates.size()<prefetch_candidate_cap
                            : branch.candidates.empty();
                        while (!branch.producer.finished && keep_probing) {
                            const auto now=chrono::steady_clock::now();
                            if (now>=deadline) {branch.timed_out=true;break;}
                            bool interrupted=false;
                            uint64_t batch_matches=0;
                            const size_t before=branch.candidates.size();
                            size_t max_add=candidate_batch;
                            if (dynamic_branch_order) {
                                const size_t left_cap=prefetch_candidate_cap-branch.candidates.size();
                                if (left_cap==0) {branch.cap_hit=true;break;}
                                max_add=min(max_add,left_cap);
                            }
                            const size_t added=append_probe_candidate_batch(
                                worker,layout_snapshot,type,branch.producer,branch.candidates,
                                deadline,interrupted,batch_matches,max_add);
                            (void)added;
                            ++branch.batches;
                            branch.generation_sec=chrono::duration<double>(
                                chrono::steady_clock::now()-task_started).count();
                            if (branch.candidates.size()>before) branch.any_candidates=true;
                            if (dynamic_branch_order && branch.candidates.size()>=prefetch_candidate_cap) {
                                branch.cap_hit=true;
                                break;
                            }
                            if (!dynamic_branch_order && !branch.candidates.empty()) break;
                            if (branch.producer.finished) break;
                            if (added==0 && !interrupted) break;
                        }
                        worker.probe_target_type.reset();
                        branch.generation_sec=chrono::duration<double>(
                            chrono::steady_clock::now()-task_started).count();
                        release_worker(index);
                        return branch;
                    } catch (...) {
                        worker.probe_target_type.reset();
                        release_worker(index);
                        throw;
                    }
                }));
        }
        if (futures.empty()) return;
        for (auto& future : futures) {
            PrefetchedBranch branch=future.get();
            stats.candidate_batches+=branch.batches;
            stats.candidate_generation_sec+=branch.generation_sec;
            type_stats[branch.type].candidate_batches+=branch.batches;
            if (branch.timed_out) stats.timed_out=true;
            frame.prefetched.push_back(move(branch));
        }
    };

    auto build_dynamic_branch_order=[&](Frame& frame) {
        frame.branch_order_ready=true;
        frame.branch_order.clear();
        frame.type_cursor=0;
        int current_phase=3;
        if (honor_phases) {
            for (size_t t=0;t<remaining.size();++t)
                if (remaining[t]>0) current_phase=min(current_phase,pb.parts[t].phase);
        }
        vector<pair<tuple<bool,size_t,size_t>,size_t>> positive;
        vector<bool> prefetched_type(pb.parts.size(),false);
        for (const auto& branch : frame.prefetched) {
            if (branch.type>=prefetched_type.size()) continue;
            prefetched_type[branch.type]=true;
            if (branch.any_candidates && !branch.candidates.empty()) {
                // Exact small candidate domains first; capped/truncated domains
                // are lower bounds and therefore sort after exhaustively known
                // small domains.
                positive.push_back({{branch.cap_hit,branch.candidates.size(),
                    static_cast<size_t>(&branch-&frame.prefetched[0])},branch.type});
            }
        }
        sort(positive.begin(),positive.end());
        for (const auto& entry : positive) frame.branch_order.push_back(entry.second);
        // Preserve exhaustive branch semantics: every other remaining type in
        // the cached static order follows the dynamically prioritized probes.
        for (size_t type : static_order) {
            if (remaining[type]<=0) continue;
            if (honor_phases && pb.parts[type].phase!=current_phase) continue;
            if (prefetched_type[type]) {
                auto found=find_if(frame.prefetched.begin(),frame.prefetched.end(),
                    [&](const PrefetchedBranch& branch) {return branch.type==type;});
                if (found!=frame.prefetched.end() && found->any_candidates) continue;
            }
            frame.branch_order.push_back(type);
        }
    };

    const auto run_started=chrono::steady_clock::now();
    auto last_checkpoint=run_started;
    model.probe_ignore_horizontal_support=true;
    while (!frames.empty()) {
        const auto now=chrono::steady_clock::now();
        if (now>=deadline) {stats.timed_out=true;break;}
        if (checkpoint_interval>0 &&
            chrono::duration<double>(now-last_checkpoint).count()>=checkpoint_interval) {
            join_all_async();
            save_checkpoint();
            last_checkpoint=now;
        }
        note_progress();
        Frame& frame=frames.back();
        const size_t depth=current_layout.size();
        if (depth==total_parts) {
            Json validation=exact_validate_layout(current_layout);
            if (validation.at("passed").b()) {
                stats.found=true;
                found_layout=current_layout;
                found_validation=move(validation);
                break;
            }
            ++stats.verification_failures;
            ++depth_stats[depth].verification_failures;
            pop_state();
            continue;
        }
        if (!frame.state_counted) {
            frame.state_counted=true;
            ++stats.states;
            ++depth_stats[depth].states;
            stats.max_depth=max(stats.max_depth,depth);
        }
        if (!frame.has_active) {
            if (!frame.prefetch_done) {
                prefetch_frame_types(frame);
                if (stats.timed_out) break;
            }
            if (dynamic_branch_order && !frame.branch_order_ready)
                build_dynamic_branch_order(frame);
            if (!start_next_type(frame)) {pop_state();continue;}
            continue;
        }
        if (frame.async_running && frame.next>=frame.candidates.size()) {
            join_frame_async(frame);
            if (stats.timed_out) break;
            continue;
        }
        if (frame.next<frame.candidates.size()) {
            if (max_candidate_trials_per_type && frame.trials>=max_candidate_trials_per_type) {
                ++stats.trial_caps_hit;
                ++type_stats[frame.active_type].trial_caps_hit;
                finish_active_branch(frame,"candidate_trial_cap");
                continue;
            }
            Tile candidate=move(frame.candidates[frame.next++]);
            ++frame.trials;
            ++stats.candidate_trials;
            ++depth_stats[depth].candidate_trials;
            ++type_stats[frame.active_type].candidate_trials;
            const size_t placed_type=frame.active_type;
            // Overlap the next candidate batch for this parent state with the
            // child subtree search.  Must be started before current_layout is
            // mutated because the worker enumerates against the parent state.
            start_frame_async(frame);
            current_layout.push_back(move(candidate));
            --remaining[placed_type];
            note_best(current_layout);
            stats.max_depth=max(stats.max_depth,current_layout.size());
            Frame child;
            child.depth=current_layout.size();
            frames.push_back(move(child));
            continue;
        }
        if (frame.producer.finished) {
            finish_active_branch(frame,frame.any_candidates ? "candidate_domain_exhausted" : "no_candidates_finished");
            continue;
        }
        if (max_candidate_trials_per_type && frame.trials>=max_candidate_trials_per_type) {
            ++stats.trial_caps_hit;
            ++type_stats[frame.active_type].trial_caps_hit;
            finish_active_branch(frame,"candidate_trial_cap");
            continue;
        }
        const auto gen_start=chrono::steady_clock::now();
        bool interrupted=false;
        uint64_t batch_matches=0;
        const size_t before=frame.candidates.size();
        const size_t added=append_probe_candidate_batch(
            model,current_layout,frame.active_type,frame.producer,frame.candidates,
            deadline,interrupted,batch_matches,candidate_batch);
        (void)added;
        const double dt=chrono::duration<double>(chrono::steady_clock::now()-gen_start).count();
        frame.generation_sec+=dt;
        stats.candidate_generation_sec+=dt;
        ++frame.batches;
        ++stats.candidate_batches;
        ++depth_stats[depth].candidate_batches;
        ++type_stats[frame.active_type].candidate_batches;
        if (frame.candidates.size()>before) {
            frame.any_candidates=true;
            reorder_untried_candidates(frame);
        }
        if (frame.candidates.size()==before && !frame.producer.finished && !interrupted) {
            ++stats.generation_budget_hits;
            ++type_stats[frame.active_type].generation_budget_hits;
            finish_active_branch(frame,"candidate_generation_stalled");
        }
    }

    join_all_async();
    const double current_run_elapsed=chrono::duration<double>(chrono::steady_clock::now()-started).count();
    accumulated_elapsed_sec+=current_run_elapsed;
    if (stats.found || frames.empty()) {
        std::error_code ec;
        fs::remove(checkpoint_path,ec);
    } else if (stats.timed_out) {
        save_checkpoint();
    }
    model.probe_target_type.reset();
    model.probe_ignore_horizontal_support=false;
    const double elapsed=current_run_elapsed;

    if (stats.found) best_layout=found_layout;
    Json result(Json::Object{});
    result["schema"]="face-tiling-hardest-first-branching/v2";
    result["mode"]=dynamic_branch_order
        ? "dynamic_candidate_count_type_branch_dfs"
        : "static_order_type_branch_dfs";
    result["input"]=pb.source_path;
    result["seed_file"]=opts.hardest_first_seed;
    result["seed_parts"]=static_cast<int64_t>(initial_seed_parts);
    result["found"]=stats.found;
    result["timed_out"]=stats.timed_out;
    result["elapsed_sec"]=elapsed;
    result["elapsed_sec_total"]=accumulated_elapsed_sec;
    result["resumed"]=resumed;
    result["resume_file"]=opts.resume;
    result["checkpoint_file"]=checkpoint_path;
    result["total_parts"]=static_cast<int64_t>(total_parts);
    result["best_partial_parts"]=static_cast<int64_t>(stats.best_partial_parts);
    result["seed_initial_parts"]=static_cast<int64_t>(initial_seed_parts);
    auto remaining_json=[&](const Layout& layout) {
        vector<int> counts(pb.parts.size());
        for (size_t t=0;t<counts.size();++t) counts[t]=pb.parts[t].quantity;
        for (const auto& tile : layout) if (tile.type<counts.size()) --counts[tile.type];
        Json out(Json::Object{});
        for (size_t t=0;t<counts.size();++t) if (counts[t]>0)
            out[pb.parts[t].id]=static_cast<int64_t>(counts[t]);
        return out;
    };
    result["best_partial_remaining"]=remaining_json(best_layout);
    result["configuration"]=Json(Json::Object{
        {"total_seconds",total_seconds},
        {"candidate_batch",static_cast<int64_t>(candidate_batch)},
        {"threads_requested",static_cast<int64_t>(cfg.threads)},
        {"parallel_type_workers",static_cast<int64_t>(worker_models.size())},
        {"parallel_type_prefetch","static_order_lookahead_with_worker_local_models"},
        {"max_candidate_trials_per_type",static_cast<int64_t>(max_candidate_trials_per_type)},
        {"phase_policy",honor_phases?"honor_public_fixed_adjustable_order":"dynamic_across_all_remaining_phases"},
        {"branch_order_policy",dynamic_branch_order?"fewest_probed_candidates_then_static":"static_order"},
        {"prefetch_candidate_cap",static_cast<int64_t>(prefetch_candidate_cap)},
        {"require_horizontal_support",model.require_horizontal_support},
        {"single_side_contact_fallback",model.single_side_contact_fallback},
        {"single_side_contact_fallback_min_depth",static_cast<int64_t>(model.single_side_contact_fallback_min_depth)},
        {"critical_z_alignments",model.critical_z_alignments},
        {"candidate_order_seed",static_cast<int64_t>(candidate_order_seed)},
        {"forced_type_order",forced_type_order},
        {"static_score",part_difficulty_metric},
        {"static_score_precomputed_once",true},
        {"type_branch_semantics","failed type is pruned only for the current layout; remaining count is unchanged"},
        {"exact_cavity_proof_enabled",false},
        {"candidate_rejection_diagnostics",true}});
    Json order_json(Json::Array{});
    for (size_t type : static_order) {
        const auto& info=static_info[type];
        Json e(Json::Object{});
        e["type_id"]=pb.parts[type].id;
        e["score"]=info.score;
        e["area_ratio"]=info.area_ratio;
        e["concavity"]=info.concavity;
        e["slenderness"]=info.slenderness;
        e["height_ratio"]=info.height_ratio;
        e["volume_ratio"]=info.volume_ratio;
        e["quantity"]=static_cast<int64_t>(pb.parts[type].quantity);
        order_json.push_back(move(e));
    }
    result["static_type_order"]=move(order_json);
    Json ds(Json::Object{});
    for (const auto& [depth,st] : depth_stats) {
        Json d(Json::Object{});
        d["states"]=static_cast<int64_t>(st.states);
        d["type_branch_attempts"]=static_cast<int64_t>(st.type_branch_attempts);
        d["type_branch_prunes"]=static_cast<int64_t>(st.type_branch_prunes);
        d["candidate_trials"]=static_cast<int64_t>(st.candidate_trials);
        d["candidate_batches"]=static_cast<int64_t>(st.candidate_batches);
        d["backtracks"]=static_cast<int64_t>(st.backtracks);
        d["verification_failures"]=static_cast<int64_t>(st.verification_failures);
        ds[to_string(depth)]=move(d);
    }
    Json ts(Json::Object{});
    for (const auto& [type,st] : type_stats) {
        Json t(Json::Object{});
        t["branches"]=static_cast<int64_t>(st.branches);
        t["with_candidates"]=static_cast<int64_t>(st.with_candidates);
        t["no_candidate_finished"]=static_cast<int64_t>(st.no_candidate_finished);
        t["no_candidate_incomplete"]=static_cast<int64_t>(st.no_candidate_incomplete);
        t["candidate_trials"]=static_cast<int64_t>(st.candidate_trials);
        t["subtree_failures"]=static_cast<int64_t>(st.subtree_failures);
        t["trial_caps_hit"]=static_cast<int64_t>(st.trial_caps_hit);
        t["generation_budget_hits"]=static_cast<int64_t>(st.generation_budget_hits);
        t["candidate_batches"]=static_cast<int64_t>(st.candidate_batches);
        t["placement_diagnostics"]=placement_diagnostics_json(st.diagnostics,true);
        ts[pb.parts[type].id]=move(t);
    }
    Json zero_agg(Json::Array{});
    for (const auto& [depth,by_type] : zero_rejections_by_depth_type) {
        for (const auto& [type,diagnostics] : by_type) {
            Json e(Json::Object{});
            e["depth"]=static_cast<int64_t>(depth);
            e["type_id"]=pb.parts[type].id;
            e["zero_probe_count"]=static_cast<int64_t>(zero_probe_count_by_depth_type[depth][type]);
            e["placement_diagnostics"]=placement_diagnostics_json(diagnostics,false);
            zero_agg.push_back(move(e));
        }
    }
    result["statistics"]=Json(Json::Object{
        {"state_expansions",static_cast<int64_t>(stats.states)},
        {"type_branch_attempts",static_cast<int64_t>(stats.type_branch_attempts)},
        {"type_branch_prunes",static_cast<int64_t>(stats.type_branch_prunes)},
        {"branches_with_candidates",static_cast<int64_t>(stats.branches_with_candidates)},
        {"branches_no_candidate_finished",static_cast<int64_t>(stats.branches_no_candidate_finished)},
        {"branches_no_candidate_incomplete",static_cast<int64_t>(stats.branches_no_candidate_incomplete)},
        {"candidate_trials",static_cast<int64_t>(stats.candidate_trials)},
        {"candidate_batches",static_cast<int64_t>(stats.candidate_batches)},
        {"subtree_failures",static_cast<int64_t>(stats.subtree_failures)},
        {"backtracks",static_cast<int64_t>(stats.backtracks)},
        {"trial_caps_hit",static_cast<int64_t>(stats.trial_caps_hit)},
        {"generation_budget_hits",static_cast<int64_t>(stats.generation_budget_hits)},
        {"verification_failures",static_cast<int64_t>(stats.verification_failures)},
        {"max_depth",static_cast<int64_t>(stats.max_depth)},
        {"max_backtrack_depth",static_cast<int64_t>(stats.max_backtrack_depth)},
        {"best_partial_parts",static_cast<int64_t>(stats.best_partial_parts)},
        {"candidate_generation_sec",stats.candidate_generation_sec},
        {"async_started",static_cast<int64_t>(stats.async_started)},
        {"async_merged_batches",static_cast<int64_t>(stats.async_merged_batches)},
        {"async_merged_candidates",static_cast<int64_t>(stats.async_merged_candidates)},
        {"async_no_worker",static_cast<int64_t>(stats.async_no_worker)}});
    result["depth_stats"]=move(ds);
    result["type_stats"]=move(ts);
    result["zero_rejections_by_depth_type"]=move(zero_agg);
    result["zero_event_samples"]=move(zero_events);
    result["limitations"]=Json(Json::Array{
        "Heuristic and incomplete: per-type candidate generation/trial budgets may prune a type or state before its true geometric domain is exhausted.",
        "A failed type branch is local to the current layout; the type remains in remaining inventory and is retried in child states.",
        "No exact cavity proof or critical-events global three-line enumeration is used.",
        "Complete layouts are rechecked with exact polygon bounds/collision/support; side contacts are enforced during candidate generation."
    });

    const string result_path=(fs::path(opts.output)/"hardest_first_result.json").string();
    if (stats.found) {
        result["validation"]=found_validation;
        result["layout"]=model.encode(found_layout);
        write_text_atomic((fs::path(opts.output)/"hardest_first_poses.json").string(),
                          json_dump(poses_json(found_layout),2));
        write_probe_scad(model,found_layout,(fs::path(opts.output)/"hardest_first_preview.scad").string());
        result["poses_file"]=(fs::path(opts.output)/"hardest_first_poses.json").string();
    } else {
        result["validation"]=Json(Json::Object{{"passed",false},
            {"reason","no complete verified layout found within this heuristic search budget"}});
        write_text_atomic((fs::path(opts.output)/"hardest_first_best_poses.json").string(),
                          json_dump(poses_json(best_layout),2));
        write_probe_scad(model,best_layout,(fs::path(opts.output)/"hardest_first_best_preview.scad").string());
    }
    write_text_atomic(result_path,json_dump(result,2));
    cout<<"hardest_first_v2_found="<<(stats.found?"yes":"no")
        <<" timed_out="<<(stats.timed_out?"yes":"no")
        <<" seed_parts="<<initial_seed_parts
        <<" placed="<<best_layout.size()
        <<" total="<<total_parts
        <<" states="<<stats.states
        <<" type_branches="<<stats.type_branch_attempts
        <<" candidate_trials="<<stats.candidate_trials
        <<" backtracks="<<stats.backtracks
        <<" max_backtrack_depth="<<stats.max_backtrack_depth
        <<" elapsed_sec="<<elapsed<<"\n";
    cout<<"hardest_first_result="<<result_path<<"\n";
    return 0;
}

// Asynchronous context-switch candidate search.
//
// Design contract:
//   * There is NO per-type wall-clock cutoff that classifies a type as failed.
//   * Candidate generation runs as resumable producer batches in worker threads.
//   * A search context can be suspended at any depth and resumed later.
//   * The scheduler can switch to a candidate produced for an older/deeper
//     context instead of waiting for the subtree it is currently examining.
//   * An unfinished producer is only "waiting"; only producer.finished with an
//     empty candidate queue means a type is truly exhausted at that state.
static int hardest_first_context_switch_search(Model& model,const Problem& pb,const CliOptions& opts) {
    if (model.lazy_type_order.empty() || model.part_priority.empty())
        throw runtime_error("UNSUPPORTED: --hardest-first-context-switch requires geometric_packing input");
    SearchConfig cfg=pb.cfg;
    apply_runtime_overrides(cfg,opts);
    const double requested_seconds=opts.time_sec.value_or(cfg.time_budget_sec);
    const bool unlimited=(requested_seconds<=0.0);
    const auto started=chrono::steady_clock::now();
    const auto deadline=search_deadline_after(started,requested_seconds);
    // A producer is never cut off by wall time or by a truncated domain.  It
    // hands one accepted child edge back to the scheduler at a time so the
    // deepest search context can be reconsidered; the same persistent cursor is
    // resumed immediately afterwards.  This is a scheduling handoff, not a
    // candidate-domain limit.
    const size_t candidate_batch=1;

    size_t total_parts=0;
    for (const auto& part : pb.parts) total_parts+=static_cast<size_t>(part.quantity);

    auto type_area=[&](size_t type) {
        double best=0;
        for (const auto& form : model.shapes[type]) best=max(best,poly_area_abs(form.poly));
        return best;
    };
    vector<size_t> type_order(model.shapes.size());
    iota(type_order.begin(),type_order.end(),0);
    stable_sort(type_order.begin(),type_order.end(),[&](size_t a,size_t b) {
        const double aa=type_area(a),ab=type_area(b);
        if (abs(aa-ab)>1e-9) return aa>ab;
        const double va=model.part_volumes_mm3[a],vb=model.part_volumes_mm3[b];
        if (abs(va-vb)>1e-9) return va>vb;
        return pb.parts[a].id<pb.parts[b].id;
    });
    const size_t max_streams_per_context=8;
    bool forced_type_order=false;
    if (const auto& forced=cfg.extra.at("difficulty_type_order"); forced.is_arr() && !forced.a().empty()) {
        forced_type_order=true;
        map<string,size_t> rank;
        for (size_t i=0;i<forced.a().size();++i) rank.try_emplace(forced.a()[i].s(),i);
        stable_sort(type_order.begin(),type_order.end(),[&](size_t a,size_t b) {
            auto ra=rank.find(pb.parts[a].id),rb=rank.find(pb.parts[b].id);
            const size_t va=ra==rank.end()?numeric_limits<size_t>::max():ra->second;
            const size_t vb=rb==rank.end()?numeric_limits<size_t>::max():rb->second;
            if (va!=vb) return va<vb;
            return type_area(a)>type_area(b);
        });
    }

    struct CandidateStream {
        size_t type=0;
        ProbeCandidateProducer producer;
        bool in_flight=false;
        bool finished=false;
    };
    struct Context {
        uint64_t id=0;
        shared_ptr<const Layout> layout;
        vector<int> remaining;
        vector<char> started;
        vector<CandidateStream> streams;
        size_t next_type_cursor=0;
        size_t depth=0;
        bool dead=false;
    };
    // A worker returns fully materialized child search nodes.  There is no
    // separate packing/placement phase: a candidate pose IS the edge to a child
    // context, and the worker has already applied that edge to the parent state.
    struct ChildState {
        Layout layout;
        vector<int> remaining;
        size_t depth=0;
    };
    struct GenerationJob {
        uint64_t context_id=0;
        size_t stream_index=0;
        size_t type=0;
        size_t depth=0;
        double area=0;
        shared_ptr<const Layout> layout;
        vector<int> remaining;
        ProbeCandidateProducer producer;
    };
    struct GenerationJobLess {
        bool operator()(const GenerationJob& a,const GenerationJob& b) const {
            if (a.depth!=b.depth) return a.depth<b.depth;
            if (abs(a.area-b.area)>1e-9) return a.area<b.area;
            if (a.context_id!=b.context_id) return a.context_id>b.context_id;
            return a.stream_index>b.stream_index;
        }
    };
    struct GenerationResult {
        uint64_t context_id=0;
        size_t stream_index=0;
        size_t type=0;
        ProbeCandidateProducer producer;
        vector<ChildState> children;
        bool interrupted=false;
        bool finished=false;
        uint64_t matches=0;
    };

    unordered_map<uint64_t,Context> contexts;
    contexts.reserve(16384);
    uint64_t next_context_id=1;
    uint64_t contexts_created=0,streams_created=0,streams_finished=0,child_states_created=0;

    size_t worker_count=min<size_t>(16,max<size_t>(1,static_cast<size_t>(cfg.threads)));
    vector<unique_ptr<Model>> worker_models;
    worker_models.reserve(worker_count);
    for (size_t i=0;i<worker_count;++i)
        worker_models.push_back(make_unique<Model>(pb,opts.local_rect_cover,opts.cavity_constraints));

    mutex job_mutex;
    condition_variable job_cv;
    priority_queue<GenerationJob,vector<GenerationJob>,GenerationJobLess> job_queue;
    mutex result_mutex;
    vector<GenerationResult> result_queue;
    atomic<bool> cancel{false};
    atomic<bool> stop_workers{false};
    atomic<bool> generation_interrupt{false};
    atomic<size_t> outstanding{0};
    uint64_t generated_batches=0,generated_candidates=0,generation_yields=0;
    vector<thread> workers;
    workers.reserve(worker_count);
    for (size_t worker_index=0;worker_index<worker_count;++worker_index) {
        workers.emplace_back([&,worker_index] {
            Model& worker=*worker_models[worker_index];
            while (true) {
                GenerationJob job;
                {
                    unique_lock<mutex> lock(job_mutex);
                    job_cv.wait(lock,[&] {return stop_workers.load() || !job_queue.empty();});
                    if (stop_workers.load() && job_queue.empty()) break;
                    job=move(const_cast<GenerationJob&>(job_queue.top()));
                    job_queue.pop();
                }
                GenerationResult result;
                result.context_id=job.context_id;
                result.stream_index=job.stream_index;
                result.type=job.type;
                vector<Tile> candidates;
                worker.probe_target_type=job.type;
                worker.probe_ignore_horizontal_support=true;
                // Keep the producer workspace across handoffs.  It contains
                // only layout-local prepared yaw/target caches; resetting it on
                // every one-child handoff was the main source of repeated work.
                try {
                    append_probe_candidate_batch(worker,*job.layout,job.type,job.producer,
                        candidates,deadline,
                        result.interrupted,result.matches,candidate_batch,&generation_interrupt);
                } catch (...) {
                    worker.probe_target_type.reset();
                    outstanding.fetch_sub(1);
                    throw;
                }
                worker.probe_target_type.reset();
                result.producer=move(job.producer);
                result.finished=result.producer.finished;
                ++generated_batches;
                if (result.interrupted) ++generation_yields;
                generated_candidates+=candidates.size();
                result.children.reserve(candidates.size());
                for (auto& tile : candidates) {
                    Layout child_layout=*job.layout;
                    child_layout.push_back(move(tile));
                    vector<int> child_remaining=job.remaining;
                    --child_remaining[job.type];
                    result.children.push_back(ChildState{move(child_layout),move(child_remaining),
                        job.depth+1});
                }
                {
                    lock_guard<mutex> lock(result_mutex);
                    result_queue.push_back(move(result));
                }
                outstanding.fetch_sub(1);
            }
        });
    }

    auto start_more_streams=[&](Context& ctx) {
        size_t active=0;
        for (const auto& stream : ctx.streams)
            if (!stream.finished || stream.in_flight) ++active;
        while (active<max_streams_per_context) {
            bool started_one=false;
            while (ctx.next_type_cursor<type_order.size()) {
                const size_t type=type_order[ctx.next_type_cursor++];
                if (ctx.remaining[type]<=0 || ctx.started[type]) continue;
                ctx.started[type]=1;
                ctx.streams.push_back(CandidateStream{type,ProbeCandidateProducer{},false,false});
                ++streams_created;
                ++active;
                started_one=true;
                break;
            }
            if (!started_one) break;
        }
    };

    Layout best_layout;
    Layout found_layout;
    Json found_validation(Json::Object{});
    bool found=false,timed_out=false;
    uint64_t max_depth=0;
    auto note_best=[&](const Layout& layout) {
        if (layout.size()>best_layout.size()) {
            best_layout=layout;
            max_depth=max(max_depth,layout.size());
        }
    };
    auto validate_layout=[&](const Layout& layout)->tuple<bool,string> {
        vector<int> counts(pb.parts.size());
        for (size_t t=0;t<counts.size();++t) counts[t]=pb.parts[t].quantity;
        for (const auto& tile : layout) {
            if (tile.type>=counts.size() || --counts[tile.type]<0)
                return {false,"inventory mismatch"};
        }
        for (int value : counts) if (value!=0) return {false,"inventory incomplete"};
        Layout prior;
        prior.reserve(layout.size());
        for (size_t i=0;i<layout.size();++i) {
            const auto& tile=layout[i];
            if (!model.fits(tile,prior,true))
                return {false,"exact bounds/collision/support check failed at placement "+to_string(i+1)};
            prior.push_back(tile);
        }
        return {true,"ok"};
    };

    auto layout_pose_json=[&](const Layout& layout) {
        Json rows(Json::Array{});
        for (const auto& tile : layout) rows.push_back(probe_tile_json(model,tile));
        return rows;
    };
    auto producer_to_json=[&](const ProbeCandidateProducer& producer) {
        Json j(Json::Object{});
        j["initialized"]=producer.initialized;
        j["finished"]=producer.finished;
        j["batches"]=static_cast<int64_t>(producer.batches);
        j["matches"]=static_cast<int64_t>(producer.matches);
        Json cursor(Json::Object{});
        Json after(Json::Array{});
        for (size_t k=0;k<producer.cursor.after.size();++k)
            after.push_back(static_cast<int64_t>(producer.cursor.after[k]));
        cursor["after"]=move(after);
        cursor["started"]=producer.cursor.started;
        cursor["positioned"]=producer.cursor.positioned;
        cursor["finished"]=producer.cursor.finished;
        cursor["at_type_start"]=producer.cursor.at_type_start;
        cursor["single_type"]=producer.cursor.single_type;
        Json circle_origins(Json::Array{});
        for (const auto& [x,y,zv] : producer.cursor.analytic_circle_origins)
            circle_origins.push_back(Json::Array{static_cast<int64_t>(x),
                static_cast<int64_t>(y),static_cast<int64_t>(zv)});
        cursor["analytic_circle_origins"]=move(circle_origins);
        j["cursor"]=move(cursor);
        return j;
    };
    auto producer_from_json=[&](const Json& j) {
        if (!j.is_obj()) throw runtime_error("CHECKPOINT: candidate producer must be an object");
        ProbeCandidateProducer producer;
        producer.initialized=j.at("initialized").b(false);
        producer.finished=j.at("finished").b(false);
        producer.batches=static_cast<uint64_t>(max(0.0,j.at("batches").n(0)));
        producer.matches=static_cast<uint64_t>(max(0.0,j.at("matches").n(0)));
        const Json& cursor=j.at("cursor");
        const Json& after=cursor.at("after");
        if (!after.is_arr()||after.a().size()!=producer.cursor.after.size())
            throw runtime_error("CHECKPOINT: producer cursor.after has wrong size");
        for (size_t k=0;k<producer.cursor.after.size();++k)
            producer.cursor.after[k]=static_cast<size_t>(max(0.0,after[k].n(0)));
        producer.cursor.started=cursor.at("started").b(false);
        producer.cursor.positioned=cursor.at("positioned").b(false);
        producer.cursor.finished=cursor.at("finished").b(false);
        producer.cursor.at_type_start=cursor.at("at_type_start").b(false);
        producer.cursor.single_type=cursor.at("single_type").b(false);
        const Json& circle_origins=cursor.at("analytic_circle_origins");
        if (circle_origins.is_arr()) for (const auto& row : circle_origins.a()) {
            if (!row.is_arr()||row.a().size()!=3) continue;
            producer.cursor.analytic_circle_origins.emplace(
                static_cast<int64_t>(llround(row.a()[0].n(0))),
                static_cast<int64_t>(llround(row.a()[1].n(0))),
                static_cast<int64_t>(llround(row.a()[2].n(0))));
        }
        return producer;
    };

    set<RotationCanonicalHash> seen_rotation_states;
    uint64_t rotation_duplicate_children_dropped=0;
    const string forest_checkpoint_path=opts.checkpoint.empty()
        ? (fs::path(opts.output)/"candidate_forest_checkpoint.json").string()
        : opts.checkpoint;
    const double checkpoint_interval_sec=opts.no_checkpoint ? 0.0 :
        opts.checkpoint_every_sec.value_or(60.0);
    const bool checkpoint_enabled=!opts.no_checkpoint && checkpoint_interval_sec>0.0;
    auto checkpoint_started=chrono::steady_clock::now();
    auto next_checkpoint_at=checkpoint_enabled
        ? checkpoint_started+chrono::duration_cast<chrono::steady_clock::duration>(
              chrono::duration<double>(checkpoint_interval_sec))
        : chrono::steady_clock::time_point::max();
    bool checkpoint_requested=false;
    bool resume_loaded=false;
    uint64_t checkpoint_writes=0;
    double elapsed_sec_prior=0;
    size_t initial_seed_parts=0;
    string initial_seed_file=opts.hardest_first_seed;

    auto snapshot_remaining_json=[&](const Layout& layout) {
        vector<int> counts(pb.parts.size());
        for (size_t t=0;t<counts.size();++t) counts[t]=pb.parts[t].quantity;
        for (const auto& tile : layout)
            if (tile.type<counts.size()) --counts[tile.type];
        Json out(Json::Object{});
        for (size_t t=0;t<counts.size();++t)
            if (counts[t]>0) out[pb.parts[t].id]=static_cast<int64_t>(counts[t]);
        return out;
    };
    auto snapshot_poses_json=[&](const Layout& layout) {
        Json out(Json::Object{});
        out["schema"]="face-layout-poses/v1";
        out["placements"]=layout_pose_json(layout);
        return out;
    };

    function<void()> save_forest_checkpoint;
    save_forest_checkpoint=[&]() {
        if (opts.no_checkpoint) return;
        const double elapsed_total_now=elapsed_sec_prior+
            chrono::duration<double>(chrono::steady_clock::now()-started).count();
        Json checkpoint(Json::Object{});
        checkpoint["schema"]="face-tiling-candidate-forest-checkpoint/v1";
        checkpoint["input"]=pb.source_path;
        checkpoint["full_input_hash"]=pb.full_hash;
        checkpoint["fixed_input_hash"]=pb.fixed_hash;
        checkpoint["elapsed_sec_prior"]=elapsed_sec_prior;
        checkpoint["elapsed_sec_total"]=elapsed_total_now;
        checkpoint["next_context_id"]=static_cast<int64_t>(next_context_id);
        checkpoint["contexts_created"]=static_cast<int64_t>(contexts_created);
        checkpoint["streams_created"]=static_cast<int64_t>(streams_created);
        checkpoint["streams_finished"]=static_cast<int64_t>(streams_finished);
        checkpoint["child_states_created"]=static_cast<int64_t>(child_states_created);
        checkpoint["generated_batches"]=static_cast<int64_t>(generated_batches);
        checkpoint["generated_candidates"]=static_cast<int64_t>(generated_candidates);
        checkpoint["generation_yields"]=static_cast<int64_t>(generation_yields);
        checkpoint["rotation_duplicate_children_dropped"]=
            static_cast<int64_t>(rotation_duplicate_children_dropped);
        checkpoint["checkpoint_writes"]=static_cast<int64_t>(checkpoint_writes);
        checkpoint["initial_seed_parts"]=static_cast<int64_t>(initial_seed_parts);
        checkpoint["initial_seed_file"]=initial_seed_file;
        checkpoint["resume_loaded"]=resume_loaded;
        checkpoint["best_layout"]=layout_pose_json(best_layout);
        checkpoint["best_partial_parts"]=static_cast<int64_t>(best_layout.size());
        Json hashes(Json::Array{});
        for (const auto& hash : seen_rotation_states)
            hashes.push_back(Json::Array{static_cast<int64_t>(hash.first),
                                         static_cast<int64_t>(hash.second)});
        checkpoint["seen_rotation_states"]=move(hashes);
        Json context_rows(Json::Array{});
        vector<uint64_t> ids;
        ids.reserve(contexts.size());
        for (const auto& [id,ctx] : contexts) if (!ctx.dead) ids.push_back(id);
        sort(ids.begin(),ids.end());
        for (uint64_t id : ids) {
            const Context& ctx=contexts.at(id);
            Json row(Json::Object{});
            row["id"]=static_cast<int64_t>(ctx.id);
            row["depth"]=static_cast<int64_t>(ctx.depth);
            row["next_type_cursor"]=static_cast<int64_t>(ctx.next_type_cursor);
            row["layout"]=layout_pose_json(*ctx.layout);
            Json remaining(Json::Array{});
            for (int value : ctx.remaining) remaining.push_back(static_cast<int64_t>(value));
            row["remaining"]=move(remaining);
            Json started(Json::Array{});
            for (char value : ctx.started) started.push_back(static_cast<int64_t>(value?1:0));
            row["started"]=move(started);
            Json streams(Json::Array{});
            for (const auto& stream : ctx.streams) {
                Json srow(Json::Object{});
                srow["type"]=static_cast<int64_t>(stream.type);
                srow["finished"]=stream.finished;
                srow["producer"]=producer_to_json(stream.producer);
                streams.push_back(move(srow));
            }
            row["streams"]=move(streams);
            context_rows.push_back(move(row));
        }
        checkpoint["contexts"]=move(context_rows);
        write_text_atomic(forest_checkpoint_path,json_dump(checkpoint,2));
        ++checkpoint_writes;
        write_text_atomic((fs::path(opts.output)/"candidate_forest_progress.json").string(),
            json_dump(Json(Json::Object{
                {"schema","face-tiling-candidate-forest-progress/v1"},
                {"elapsed_sec_total",elapsed_total_now},
                {"best_partial_parts",static_cast<int64_t>(best_layout.size())},
                {"best_partial_remaining",snapshot_remaining_json(best_layout)},
                {"contexts_live",static_cast<int64_t>(ids.size())},
                {"contexts_created",static_cast<int64_t>(contexts_created)},
                {"child_states_created",static_cast<int64_t>(child_states_created)},
                {"generated_batches",static_cast<int64_t>(generated_batches)},
                {"generated_candidates",static_cast<int64_t>(generated_candidates)},
                {"checkpoint_file",forest_checkpoint_path},
                {"checkpoint_writes",static_cast<int64_t>(checkpoint_writes)}
            }),2));
        write_text_atomic((fs::path(opts.output)/"candidate_forest_best_poses.json").string(),
                          json_dump(snapshot_poses_json(best_layout),2));
    };

    auto load_forest_checkpoint=[&](const string& path) {
        const Json checkpoint=parse_json_file(path);
        if (checkpoint.at("schema").s()!="face-tiling-candidate-forest-checkpoint/v1")
            throw runtime_error("CHECKPOINT: not a candidate forest checkpoint");
        if (checkpoint.at("full_input_hash").s()!=pb.full_hash)
            throw runtime_error("CHECKPOINT: full input hash mismatch for candidate forest resume");
        elapsed_sec_prior=checkpoint.at("elapsed_sec_total").n(0.0);
        next_context_id=static_cast<uint64_t>(max(0.0,checkpoint.at("next_context_id").n(1)));
        contexts_created=static_cast<uint64_t>(max(0.0,checkpoint.at("contexts_created").n(0)));
        streams_created=static_cast<uint64_t>(max(0.0,checkpoint.at("streams_created").n(0)));
        streams_finished=static_cast<uint64_t>(max(0.0,checkpoint.at("streams_finished").n(0)));
        child_states_created=static_cast<uint64_t>(max(0.0,checkpoint.at("child_states_created").n(0)));
        generated_batches=static_cast<uint64_t>(max(0.0,checkpoint.at("generated_batches").n(0)));
        generated_candidates=static_cast<uint64_t>(max(0.0,checkpoint.at("generated_candidates").n(0)));
        generation_yields=static_cast<uint64_t>(max(0.0,checkpoint.at("generation_yields").n(0)));
        rotation_duplicate_children_dropped=static_cast<uint64_t>(max(0.0,
            checkpoint.at("rotation_duplicate_children_dropped").n(0)));
        checkpoint_writes=static_cast<uint64_t>(max(0.0,checkpoint.at("checkpoint_writes").n(0)));
        initial_seed_parts=static_cast<size_t>(max(0.0,checkpoint.at("initial_seed_parts").n(0)));
        initial_seed_file=checkpoint.at("initial_seed_file").s("");
        contexts.clear();
        for (const auto& row : checkpoint.at("contexts").a()) {
            Context ctx;
            ctx.id=static_cast<uint64_t>(max(0.0,row.at("id").n(0)));
            ctx.depth=static_cast<size_t>(max(0.0,row.at("depth").n(0)));
            ctx.next_type_cursor=static_cast<size_t>(max(0.0,row.at("next_type_cursor").n(0)));
            vector<int> decoded_remaining;
            Layout layout=decode_layout_poses_json(model,row.at("layout"),
                                                   decoded_remaining,"candidate forest context");
            ctx.layout=make_shared<const Layout>(move(layout));
            ctx.remaining=decoded_remaining;
            const Json& remaining=row.at("remaining");
            if (remaining.is_arr()&&remaining.a().size()==ctx.remaining.size())
                for (size_t i=0;i<ctx.remaining.size();++i)
                    if (static_cast<int>(llround(remaining[i].n(0)))!=ctx.remaining[i])
                        throw runtime_error("CHECKPOINT: context remaining inventory mismatch");
            ctx.started.assign(pb.parts.size(),0);
            const Json& started=row.at("started");
            if (started.is_arr()) for (size_t i=0;i<min(started.a().size(),ctx.started.size());++i)
                ctx.started[i]=started[i].b(false)?1:0;
            ctx.streams.clear();
            for (const auto& srow : row.at("streams").a()) {
                CandidateStream stream;
                stream.type=static_cast<size_t>(max(0.0,srow.at("type").n(0)));
                if (stream.type>=model.shapes.size())
                    throw runtime_error("CHECKPOINT: context stream has invalid type");
                stream.finished=srow.at("finished").b(false);
                stream.in_flight=false;
                stream.producer=producer_from_json(srow.at("producer"));
                ctx.streams.push_back(move(stream));
            }
            next_context_id=max(next_context_id,ctx.id+1);
            contexts.emplace(ctx.id,move(ctx));
        }
        if (contexts.empty()) throw runtime_error("CHECKPOINT: candidate forest has no live contexts");
        vector<int> best_remaining;
        best_layout=decode_layout_poses_json(model,checkpoint.at("best_layout"),
                                             best_remaining,"candidate forest best layout");
        max_depth=max(max_depth,best_layout.size());
        seen_rotation_states.clear();
        for (const auto& hash_row : checkpoint.at("seen_rotation_states").a()) {
            if (!hash_row.is_arr()||hash_row.a().size()!=2) continue;
            seen_rotation_states.insert({static_cast<uint64_t>(
                llround(hash_row.a()[0].n(0))),static_cast<uint64_t>(
                llround(hash_row.a()[1].n(0)))});
        }
        if (seen_rotation_states.empty())
            for (const auto& [id,ctx] : contexts)
                seen_rotation_states.insert(canonical_rotation_layout_hash(
                    *ctx.layout,model.width,model.depth));
        resume_loaded=true;
    };

    if (!opts.resume.empty()) {
        load_forest_checkpoint(opts.resume);
    }
    if (!resume_loaded) {
        Layout initial_seed_layout;
        vector<int> initial_seed_remaining;
        if (!opts.hardest_first_seed.empty()) {
            initial_seed_layout=load_partial_seed_layout(model,opts.hardest_first_seed,
                                                         initial_seed_remaining);
            initial_seed_parts=initial_seed_layout.size();
            note_best(initial_seed_layout);
        }
        Context root;
        root.id=next_context_id++;
        root.layout=make_shared<const Layout>(initial_seed_layout);
        root.remaining.resize(pb.parts.size());
        root.started.assign(pb.parts.size(),0);
        if (initial_seed_parts>0) {
            root.remaining=initial_seed_remaining;
        } else {
            for (size_t t=0;t<pb.parts.size();++t) root.remaining[t]=pb.parts[t].quantity;
        }
        root.depth=initial_seed_parts;
        contexts.emplace(root.id,move(root));
        ++contexts_created;
        seen_rotation_states.insert(canonical_rotation_layout_hash(
            initial_seed_layout,model.width,model.depth));
    }
    if (!opts.no_checkpoint) save_forest_checkpoint();
    auto next_progress=chrono::steady_clock::now()+chrono::seconds(30);
    bool stop_after_checkpoint=false;

    while (true) {
        const auto loop_now=chrono::steady_clock::now();
        if (!unlimited && loop_now>=deadline) {
            timed_out=true;
            stop_after_checkpoint=true;
            checkpoint_requested=true;
            generation_interrupt.store(true,memory_order_relaxed);
        }
        if (checkpoint_enabled && loop_now>=next_checkpoint_at) {
            checkpoint_requested=true;
            generation_interrupt.store(true,memory_order_relaxed);
        }
        if (loop_now>=next_progress) {
            size_t live_contexts=0,max_live=0,active_streams=0,in_flight_streams=0;
            map<size_t,size_t> depth_hist;
            for (const auto& [id,ctx] : contexts) {
                if (ctx.dead) continue;
                ++live_contexts;
                max_live=max(max_live,ctx.depth);
                ++depth_hist[ctx.depth];
                for (const auto& stream : ctx.streams) {
                    if (stream.in_flight) ++in_flight_streams;
                    if (!stream.finished || stream.in_flight) ++active_streams;
                }
            }
            const double live_sec=chrono::duration<double>(loop_now-started).count();
            const auto wall_now=chrono::system_clock::to_time_t(chrono::system_clock::now());
            tm wall_tm{};
#if defined(_WIN32)
            localtime_s(&wall_tm,&wall_now);
#else
            localtime_r(&wall_now,&wall_tm);
#endif
            char wall_text[32]{};
            strftime(wall_text,sizeof(wall_text),"%Y-%m-%d %H:%M:%S",&wall_tm);
            cout<<"["<<wall_text<<"] candidate_forest_live"
                <<" elapsed_sec="<<fixed<<setprecision(1)<<live_sec
                <<" best="<<best_layout.size()<<"/"<<total_parts
                <<" contexts_total="<<contexts_created
                <<" live_contexts="<<live_contexts
                <<" max_live_depth="<<max_live
                <<" active_streams="<<active_streams
                <<" in_flight_streams="<<in_flight_streams
                <<" outstanding="<<outstanding.load()
                <<" children_created="<<child_states_created
                <<" candidates="<<generated_candidates
                <<" batches="<<generated_batches
                <<" yields="<<generation_yields;
            size_t shown=0;
            for (auto it=depth_hist.rbegin();it!=depth_hist.rend() && shown<6;++it,++shown)
                cout<<" d"<<it->first<<":"<<it->second;
            cout<<"\n"<<flush;
            next_progress=loop_now+chrono::seconds(30);
        }

        vector<GenerationResult> results;
        {
            lock_guard<mutex> lock(result_mutex);
            results.swap(result_queue);
        }
        for (auto& result : results) {
            auto it=contexts.find(result.context_id);
            if (it==contexts.end()) continue;
            Context& ctx=it->second;
            if (result.stream_index>=ctx.streams.size()) continue;
            auto& stream=ctx.streams[result.stream_index];
            stream.in_flight=false;
            const bool was_finished=stream.finished;
            stream.producer=move(result.producer);
            stream.finished=stream.producer.finished;
            if (stream.finished && !was_finished) ++streams_finished;
            for (auto& child_state : result.children) {
                ++child_states_created;
                if (child_state.layout.size()==total_parts) {
                    auto [ok,reason]=validate_layout(child_state.layout);
                    if (ok) {
                        found=true;
                        found_layout=move(child_state.layout);
                        found_validation=Json(Json::Object{{"passed",true},{"reason","ok"},
                            {"parts",static_cast<int64_t>(found_layout.size())},
                            {"horizontal_support_requirement",model.require_horizontal_support?"required":"disabled"}});
                        break;
                    }
                    continue;
                }
                const auto rotation_hash=canonical_rotation_layout_hash(
                    child_state.layout,model.width,model.depth);
                if (!seen_rotation_states.insert(rotation_hash).second) {
                    ++rotation_duplicate_children_dropped;
                    continue;
                }
                Context child;
                child.id=next_context_id++;
                child.layout=make_shared<const Layout>(move(child_state.layout));
                child.remaining=move(child_state.remaining);
                child.started.assign(pb.parts.size(),0);
                child.depth=child_state.depth;
                note_best(*child.layout);
                contexts.emplace(child.id,move(child));
                ++contexts_created;
            }
            if (found) break;
        }
        if (found) break;

        if (checkpoint_requested) {
            bool results_empty=false;
            {
                lock_guard<mutex> lock(result_mutex);
                results_empty=result_queue.empty();
            }
            if (outstanding.load()!=0 || !results_empty) {
                this_thread::sleep_for(chrono::milliseconds(1));
                continue;
            }
            save_forest_checkpoint();
            checkpoint_requested=false;
            if (checkpoint_enabled)
                next_checkpoint_at=chrono::steady_clock::now()+
                    chrono::duration_cast<chrono::steady_clock::duration>(
                        chrono::duration<double>(checkpoint_interval_sec));
            if (stop_after_checkpoint) break;
            generation_interrupt.store(false,memory_order_relaxed);
        }

        vector<GenerationJob> jobs;
        vector<uint64_t> dead_ids;
        for (auto& [id,ctx] : contexts) {
            if (ctx.dead) continue;
            start_more_streams(ctx);
            size_t active=0;
            for (const auto& stream : ctx.streams)
                if (!stream.finished || stream.in_flight) ++active;
            const bool unstarted=ctx.next_type_cursor<type_order.size();
            if (active==0 && !unstarted) {ctx.dead=true;dead_ids.push_back(id);continue;}
            for (size_t si=0;si<ctx.streams.size();++si) {
                auto& stream=ctx.streams[si];
                if (stream.finished || stream.in_flight) continue;
                stream.in_flight=true;
                GenerationJob job;
                job.context_id=ctx.id; job.stream_index=si; job.type=stream.type;
                job.depth=ctx.depth; job.area=type_area(stream.type);
                job.layout=ctx.layout; job.remaining=ctx.remaining; job.producer=stream.producer;
                jobs.push_back(move(job));
            }
        }
        for (uint64_t id : dead_ids) contexts.erase(id);
        sort(jobs.begin(),jobs.end(),[&](const GenerationJob& a,const GenerationJob& b) {
            if (a.depth!=b.depth) return a.depth>b.depth;
            if (abs(a.area-b.area)>1e-9) return a.area>b.area;
            if (a.context_id!=b.context_id) return a.context_id<b.context_id;
            return a.stream_index<b.stream_index;
        });
        const size_t inflight_cap=max<size_t>(worker_count*4,4);
        size_t inflight_now=outstanding.load();
        for (auto& job : jobs) {
            if (inflight_now>=inflight_cap) {
                auto it=contexts.find(job.context_id);
                if (it!=contexts.end() && job.stream_index<it->second.streams.size())
                    it->second.streams[job.stream_index].in_flight=false;
                continue;
            }
            {
                lock_guard<mutex> lock(job_mutex);
                job_queue.push(move(job));
            }
            outstanding.fetch_add(1);
            ++inflight_now;
            job_cv.notify_one();
        }

        bool live=false;
        for (const auto& [id,ctx] : contexts) if (!ctx.dead) {live=true;break;}
        if (!live && outstanding.load()==0) break;
        this_thread::sleep_for(chrono::milliseconds(1));
    }

    if (!found && !checkpoint_requested) save_forest_checkpoint();
    generation_interrupt.store(true,memory_order_relaxed);
    cancel.store(true);
    {
        lock_guard<mutex> lock(job_mutex);
        stop_workers.store(true);
    }
    job_cv.notify_all();
    for (auto& thread : workers) thread.join();
    for (auto& worker : worker_models) model.merge_contour_feature_metrics(*worker);

    const double elapsed=chrono::duration<double>(chrono::steady_clock::now()-started).count();
    if (found) best_layout=found_layout;
    auto remaining_json=[&](const Layout& layout) {
        vector<int> counts(pb.parts.size());
        for (size_t t=0;t<counts.size();++t) counts[t]=pb.parts[t].quantity;
        for (const auto& tile : layout) if (tile.type<counts.size()) --counts[tile.type];
        Json out(Json::Object{});
        for (size_t t=0;t<counts.size();++t) if (counts[t]>0) out[pb.parts[t].id]=static_cast<int64_t>(counts[t]);
        return out;
    };
    auto poses_json=[&](const Layout& layout) {
        Json out(Json::Object{});
        out["schema"]="face-layout-poses/v1";
        Json placements(Json::Array{});
        for (const auto& tile : layout) placements.push_back(probe_tile_json(model,tile));
        out["placements"]=move(placements);
        return out;
    };
    Json result(Json::Object{});
    result["schema"]="face-tiling-candidate-forest/v1";
    result["mode"]="candidate_list_is_the_search_tree";
    result["input"]=pb.source_path;
    result["found"]=found;
    result["timed_out"]=timed_out;
    result["elapsed_sec"]=elapsed;
    result["elapsed_sec_total"]=elapsed_sec_prior+elapsed;
    result["resumed"]=resume_loaded;
    result["resume_file"]=opts.resume;
    result["checkpoint_file"]=forest_checkpoint_path;
    result["checkpoint_writes"]=static_cast<int64_t>(checkpoint_writes);
    result["total_parts"]=static_cast<int64_t>(total_parts);
    result["seed_file"]=initial_seed_file;
    result["seed_parts"]=static_cast<int64_t>(initial_seed_parts);
    result["best_partial_parts"]=static_cast<int64_t>(best_layout.size());
    result["best_partial_remaining"]=remaining_json(best_layout);
    result["configuration"]=Json(Json::Object{
        {"candidate_batch",static_cast<int64_t>(candidate_batch)},
        {"candidate_domain_limits","none"},
        {"worker_threads",static_cast<int64_t>(worker_count)},
        {"max_streams_per_context",static_cast<int64_t>(max_streams_per_context)},
        {"per_type_candidate_time_budget","none"},
        {"cooperative_preemption_quantum_sec",0.0},
        {"preemption_semantics","no wall-clock candidate slice; every accepted child is an immediate resumable handoff; producer cursor/domain is never truncated"},
        {"candidate_timeout_prunes",0},
        {"packing_stage","none; worker-generated candidates directly become child search nodes"},
        {"warm_start","load exact face-layout-poses/v1 seed; search only remaining inventory"},
        {"seed_parts",static_cast<int64_t>(initial_seed_parts)},
        {"checkpoint_interval_sec",checkpoint_interval_sec},
        {"checkpoint_schema","face-tiling-candidate-forest-checkpoint/v1"},
        {"resumable","frontier contexts + producer cursors + rotation hashes + best layout"},
        {"type_order",forced_type_order?"forced_difficulty_order_then_area":"footprint_area_desc"},
        {"child_state_canonicalization",
            fabs(model.width-model.depth)<=geometric_epsilon ?
                "rotation_0_90_180_270_square" : "rotation_0_180_rectangle"},
        {"use_contour_features",model.use_contour_features},
        {"curve_geometry",curve_geometry_stats(model.input)},
        {"contour_anchor_min_length_mm",model.contour_anchor_min_length_mm},
        {"contour_arc_candidate_min_length_mm",model.contour_arc_candidate_min_length_mm},
        {"contour_arc_candidate_min_radius_mm",model.contour_arc_candidate_min_radius_mm},
        {"contour_arc_tangent_samples",static_cast<int64_t>(model.contour_arc_tangent_samples)},
        {"contour_circle_tangent_samples",static_cast<int64_t>(model.contour_circle_tangent_samples)},
        {"contour_circle_contact_equations",model.contour_circle_contacts},
        {"contour_feature_metrics",model.contour_feature_stats()},
        {"collision_geometry_source","authoritative line/arc CurveProfile; derived point rings are acceleration only"},
        {"global_run_wall_limit_sec",unlimited?0.0:requested_seconds},
        {"global_run_limit_semantics","whole-run stop only; it does not classify a candidate/type as exhausted"}
    });
    result["statistics"]=Json(Json::Object{
        {"contexts_created",static_cast<int64_t>(contexts_created)},
        {"candidate_streams_created",static_cast<int64_t>(streams_created)},
        {"candidate_streams_finished",static_cast<int64_t>(streams_finished)},
        {"child_states_created",static_cast<int64_t>(child_states_created)},
        {"candidate_batches_generated",static_cast<int64_t>(generated_batches)},
        {"candidates_generated",static_cast<int64_t>(generated_candidates)},
        {"max_depth",static_cast<int64_t>(max_depth)},
        {"best_partial_parts",static_cast<int64_t>(best_layout.size())},
        {"initial_seed_parts",static_cast<int64_t>(initial_seed_parts)},
        {"candidate_timeout_prunes",0},
        {"rotation_duplicate_child_states_dropped",
            static_cast<int64_t>(rotation_duplicate_children_dropped)},
        {"cooperative_generation_yields",static_cast<int64_t>(generation_yields)},
        {"checkpoint_writes",static_cast<int64_t>(checkpoint_writes)},
        {"resumed",resume_loaded}
    });
    if (found) result["validation"]=found_validation;
    else result["validation"]=Json(Json::Object{{"passed",false},
        {"reason",timed_out?"global run limit reached; candidate forest remains resumable":"candidate forest exhausted"}});
    const string result_path=(fs::path(opts.output)/"candidate_forest_result.json").string();
    if (found) {
        write_text_atomic((fs::path(opts.output)/"candidate_forest_poses.json").string(),
                          json_dump(poses_json(found_layout),2));
        write_probe_scad(model,found_layout,(fs::path(opts.output)/"candidate_forest_preview.scad").string());
    } else {
        write_text_atomic((fs::path(opts.output)/"candidate_forest_best_poses.json").string(),
                          json_dump(poses_json(best_layout),2));
        write_probe_scad(model,best_layout,(fs::path(opts.output)/"candidate_forest_best_preview.scad").string());
    }
    write_text_atomic(result_path,json_dump(result,2));
    cout<<"candidate_forest_found="<<(found?"yes":"no")
        <<" timed_out="<<(timed_out?"yes":"no")
        <<" placed="<<best_layout.size()<<"/"<<total_parts
        <<" contexts="<<contexts_created
        <<" streams="<<streams_created
        <<" children="<<child_states_created
        <<" candidates="<<generated_candidates
        <<" candidate_timeout_prunes=0"
        <<" elapsed_sec="<<elapsed<<"\n";
    cout<<"candidate_forest_result="<<result_path<<"\n";
    return 0;
}

static int run(const Problem& pb, const CliOptions& opts, const string& checkpoint) {
    if (!opts.ignore_types.empty() || opts.reuse_adjusted_checkpoint)
        throw runtime_error("UNSUPPORTED: face-tiling requires the same complete input");
    Model model(pb,opts.local_rect_cover,opts.cavity_constraints,opts.contact_groups);
    bool has_arc_profiles=false;
    for (const auto& forms : model.shapes)
        for (const auto& form : forms)
            if (form.poly.curve && form.poly.curve->has_arcs()) has_arc_profiles=true;
    if (has_arc_profiles) {
        // These optional backends still use monotone polygon sections. Reject
        // them for arc profiles rather than silently mixing representations.
        if (opts.largest_remaining_cavity_exact_prune)
            throw runtime_error("UNSUPPORTED: exact no-fit cavity pruning has not yet been ported to circular-arc profiles; disable --largest-remaining-cavity-exact-prune");
        if (opts.box_aabb_lookahead_prune)
            throw runtime_error("UNSUPPORTED: box AABB lookahead pruning is line-only; disable --box-aabb-lookahead-prune for circular-arc profiles");
        // Polynomial collision profiles are polygon-based acceleration. Exact
        // curve collision remains active, so simply disable the redundant path.
        model.polynomial_collision=false;
    }
#ifdef PACKER_ENABLE_GPU_VALIDATION
    if (opts.gpu_validation) {
        for (const auto& forms : model.shapes)
            for (const auto& form : forms)
                if (form.poly.curve && form.poly.curve->has_arcs())
                    throw runtime_error("UNSUPPORTED: GPU validation currently supports line-only profiles; circular-arc profiles use the exact CPU curve kernel");
    }
    model.gpu_validation_enabled=opts.gpu_validation;
#endif
    vector<StaticTypeInfo> contact_group_difficulty;
    if (opts.contact_events) {
        if (!model.nominal_three_contacts || !model.batch_by_part)
            throw runtime_error("INVALID: --contact-events requires nominal three-contact part batching");
        for (size_t t=0;t<pb.parts.size();++t) {
            if (pb.parts[t].versions.front().shape.kind==ShapeDef::Kind::Box) continue;
            if (any_of(model.shapes[t].begin(),model.shapes[t].end(),[](const Form& form) {
                    return !form.contour_features;
                }))
                throw runtime_error("INVALID: --contact-events needs fitted contour features for "+pb.parts[t].id);
        }
        model.use_contact_events=true;
        model.use_contact_groups=opts.contact_groups;
        // Production contact-group search has one graph entry point.  The
        // archived add-only/v1 implementations are not selectable here.
        model.layout_graph_search=opts.contact_groups;
        model.layout_graph_v2=model.layout_graph_search;
        model.floating_candidates=model.layout_graph_v2;
        model.improve_after_solution=model.improve_after_solution || opts.improve_after_solution;
        if (model.layout_graph_v2) {
            // New graph nodes are discovered on demand; keep each producer
            // batch small and retain the cursor for restart.
            model.lazy_batch=model.lazy_batch ? min<size_t>(model.lazy_batch,8) : 8;
        }
        if (model.use_contact_groups) {
            contact_group_difficulty=score_part_difficulty(pb,model.width*model.depth);
            map<string,size_t> preferred;
            for (const auto& id : pb.cfg.extra.at("priority_types").a())
                preferred.try_emplace(id.s(),preferred.size());
            const auto preference=[&](size_t type) {
                const auto found=preferred.find(pb.parts[type].id);
                return found==preferred.end() ? preferred.size() : found->second;
            };
            stable_sort(model.lazy_type_order.begin(),model.lazy_type_order.end(),[&](size_t a,size_t b) {
                const auto rank_a=preference(a),rank_b=preference(b);
                if (rank_a!=rank_b) return rank_a<rank_b;
                return more_difficult(contact_group_difficulty,pb,a,b);
            });
            for (size_t slot=0;slot<model.lazy_type_order.size();++slot)
                model.part_priority[model.lazy_type_order[slot]]=slot;
        }
        // The polynomial collision path builds a fitted profile per new
        // heading. For the contact-event backend that is both expensive and
        // redundant: exact polygon collision is authoritative and faster for
        // the one-off candidate poses. Keep it available when explicitly
        // requested in the input.
        if (!pb.cfg.extra.has("polynomial_collision"))
            model.polynomial_collision=false;
    }
    if (opts.hardest_first) {
        if (opts.hardest_first_context_switch)
            return hardest_first_context_switch_search(model,pb,opts);
        return opts.hardest_first_mrv
            ? hardest_first_search(model,pb,opts)
            : hardest_first_branching_search(model,pb,opts);
    }
    if (!opts.backtrack_seed.empty()) return backtrack_seed_search(model,opts);
    if (!opts.probe_seed.empty())
        return opts.probe_release ? probe_repair(model,opts) : probe_seed(model,opts);
    model.cavity_metrics=opts.cavity_metrics;
    model.cavity_line_localization=opts.cavity_line_localization;
    model.cavity_source_prescreen=opts.cavity_source_prescreen;
    if (opts.largest_remaining_cavity_prune) model.largest_remaining_cavity_prune=true;
    if (opts.largest_remaining_cavity_exact_prune) {
        model.enable_cavity_exact_prune();
    }
    else if (opts.largest_remaining_cavity_shape_prune) model.enable_cavity_dimension_prune();
    DeferredParts deferred;
    if (!opts.defer_types.empty()) {
        if (!model.batch_by_part || !opts.verify_layout.empty() || opts.convert_checkpoint)
            throw runtime_error("INVALID: --defer-type requires a geometric batch-by-part search");
        deferred.types.resize(pb.parts.size());
        for (const string& id : opts.defer_types) {
            const auto part=find_if(pb.parts.begin(),pb.parts.end(),[&](const auto& type) {return type.id==id;});
            if (part==pb.parts.end()) throw runtime_error("INVALID: unknown deferred type "+id);
            const size_t type=static_cast<size_t>(part-pb.parts.begin());
            if (deferred.types[type]) continue;
            deferred.types[type]=true;
            deferred.quantity+=part->quantity;
        }
    }
    if (model.use_contact_groups && deferred.quantity) {
        // An explicit deferral is part of the order for all branches.
        stable_partition(model.lazy_type_order.begin(),model.lazy_type_order.end(),
                         [&](size_t type) {return !deferred.contains(type);});
        for (size_t slot=0;slot<model.lazy_type_order.size();++slot)
            model.part_priority[model.lazy_type_order[slot]]=slot;
    }
    const bool first_only=pb.cfg.extra.at("first_solution_only").b(false) || opts.improve_after_solution;
    if (opts.debug_profile && (!first_only || !opts.verify_layout.empty() || opts.convert_checkpoint))
        throw runtime_error("INVALID: --debug-profile requires face-tiling depth-first search");
    if (!opts.verify_layout.empty()) return verify_layout(model,opts);
    using Clock=chrono::steady_clock;
    double checkpoint_read_seconds=0, checkpoint_write_seconds=0;
    size_t checkpoint_write_count=0;
    face_checkpoint::State state;
    auto& [pending,next,deepest_partial,discovered,expanded,duplicate,match_count,max_placed,prior_seconds,cursors]=state;
    DfsResult dfs;
    optional<LayoutGraphSearchResult> graph_search_result;
    Layout layout_seed;
    const bool has_layout_seed=model.layout_graph_search && !opts.layout_seed.empty();
    if (has_layout_seed) {
        vector<int> seed_remaining;
        layout_seed=load_partial_seed_layout(model,opts.layout_seed,seed_remaining,"layout seed");
        cout<<"layout_seed_loaded file="<<opts.layout_seed
            <<" parts="<<layout_seed.size()<<" remaining="<<accumulate(seed_remaining.begin(),
                seed_remaining.end(),size_t{0})<<endl;
    }
    if (!opts.resume.empty()) {
        if (opts.convert_checkpoint) {
            error_code error;
            if (fs::equivalent(opts.resume,checkpoint,error))
                throw runtime_error("CHECKPOINT: conversion requires a separate output path");
        }
        const auto read_started=Clock::now();
        face_checkpoint::read(opts.resume,model,state);
        if (opts.debug_profile) checkpoint_read_seconds=chrono::duration<double>(Clock::now()-read_started).count();
        cout<<"checkpoint_restored pending="<<pending.size()<<" visited="<<discovered.size()
            <<" max_placed="<<max_placed<<" next="<<next.size()
            <<" expanded="<<expanded<<" duplicates="<<duplicate
            <<" equations="<<match_count<<" elapsed="<<setprecision(15)<<prior_seconds;
        if (model.uses_cursor()) cout<<" cursors="<<cursors.size();
        cout<<endl;
    } else if (first_only) {
        discovered.insert(model.key({}));
    }
    if (opts.convert_checkpoint) {
        write_file_atomic(checkpoint,[&](ostream& out) {
            face_checkpoint::write(out,pb.full_hash,state,prior_seconds,model.uses_cursor(),model.batch_by_part);
        });
        const auto [frontier_digest,visited_digest]=face_checkpoint::fingerprint(state);
        cout<<"checkpoint_digest frontier="<<frontier_digest<<" visited="<<visited_digest<<endl;
        cout<<"checkpoint_converted="<<checkpoint<<endl;
        return 0;
    }
    const double seconds=opts.time_sec.value_or(pb.cfg.time_budget_sec);
    const int threads=max(1,opts.threads.value_or(pb.cfg.threads));
    const auto start=Clock::now();
    const auto deadline=search_deadline_after(start,seconds);
    const double checkpoint_seconds=checkpoint.empty() ? 0.0 : opts.checkpoint_every_sec.value_or(300.0);
    const auto checkpoint_interval=chrono::duration_cast<Clock::duration>(chrono::duration<double>(checkpoint_seconds));
    auto elapsed=[&] { return prior_seconds+chrono::duration<double>(Clock::now()-start).count(); };
    auto debug_report=[&](const DfsResult& search,double search_seconds) {
        auto report=collect_profiles(search).report();
        report["search_wall_seconds"]=search_seconds;
        report["checkpoint_read_wall_seconds"]=checkpoint_read_seconds;
        report["checkpoint_write_wall_seconds"]=checkpoint_write_seconds;
        report["checkpoint_write_count"]=checkpoint_write_count;
        return report;
    };
    if (opts.debug_profile) cout<<"debug_profile_enabled exclusive_worker_timings=1"<<endl;
    auto save=[&](const face_checkpoint::LiveFrontier* live=nullptr) {
        if (checkpoint.empty()) return;
        const double spent=elapsed();
        const auto write_started=Clock::now();
        write_file_atomic(checkpoint,[&](ostream& out) {
            face_checkpoint::write(out,pb.full_hash,state,spent,model.uses_cursor(),model.batch_by_part,live);
        });
        if (opts.debug_profile) {
            checkpoint_write_seconds+=chrono::duration<double>(Clock::now()-write_started).count();
            ++checkpoint_write_count;
        }
        if (live) cout<<"checkpoint_autosaved elapsed="<<spent<<endl;
    };

    auto boundary_score=[&](const Tile& tile) {
        double sum=0;
        int sides=0;
        if (model.square.side>0 && model.square.members[tile.type]) {
            for (const auto& f : build_side_faces(tile.poly())) {
                Vec2 a=f.a-model.square.origin,b=f.b-model.square.origin;
                auto at_wall=[&](double u,double v) {
                    return abs(u-v)<geometric_epsilon &&
                           (abs(u)<geometric_epsilon || abs(u-model.square.side)<geometric_epsilon);
                };
                if (at_wall(a.x,b.x) || at_wall(a.y,b.y)) {
                    ++sides;
                    sum+=len2(a-b);
                }
            }
        }
        bool near=tile.third_gap && *tile.third_gap<=model.contact_tol+geometric_epsilon;
        double near_gap=near ? 0 : tile.third_gap.value_or(0);
        const auto type_rank=model.geometric_packing && !model.batch_by_part
            ? -static_cast<int64_t>(model.part_priority[tile.type]) : 0;
        const auto group_contacts=model.use_contact_groups ? tile.preferred_side_contacts : 0;
        const auto group_gap=model.use_contact_groups
            ? tile.third_gap.value_or(numeric_limits<double>::infinity()) : 0.;
        return tuple{group_contacts,-group_gap,type_rank,near,-near_gap,tile.preferred_side_contacts,sides,sum,-tile.z,
                     poly_area_abs(tile.poly()),tile.side_overlap_score};
    };
    if (model.layout_graph_search) {
        // The contact-group main search is a layout graph. It starts from the
        // empty box, keeps generator cursors for unfinished nodes, and can
        // re-open any placed part (including the first one).
        graph_search_result=layout_graph_search_v2(model,discovered,deadline,threads,
            max_placed,deepest_partial,Clock::now(),
            has_layout_seed ? &layout_seed : nullptr,opts.output);
        if (has_layout_seed) {
            graph_search_result->explicit_seed=true;
            graph_search_result->seed_file=opts.layout_seed;
            graph_search_result->seed_parts=layout_seed.size();
        }
        expanded+=graph_search_result->expanded;
        duplicate+=graph_search_result->duplicate_edges;
        match_count+=graph_search_result->equations;
        max_placed=max(max_placed,graph_search_result->max_placed);
        if (graph_search_result->best_layout.size()>deepest_partial.size())
            deepest_partial=graph_search_result->best_layout;
        if (graph_search_result->found) {
            Key key=model.key(graph_search_result->solution);
            next.emplace(move(key),graph_search_result->solution);
        }
    } else if (first_only && (next.empty() || model.improve_after_solution) && !pending.empty()) {
        double incumbent=numeric_limits<double>::infinity();
        if (model.improve_after_solution)
            for (const auto& [key,layout] : next) incumbent=min(incumbent,layout_height(layout));
        auto save_progress=[&](const PendingTasks& queue,const DfsResult& progress) {
            const face_checkpoint::LiveFrontier live{queue,progress.workers};
            save(&live);
            if (opts.debug_profile)
                cout<<"debug_profile_checkpoint "<<json_dump(debug_report(progress,elapsed()-prior_seconds),0)<<endl;
        };
        dfs=search_first(model,discovered,pending,cursors,max_placed,threads,deadline,boundary_score,incumbent,
                         checkpoint_interval,deferred,opts.debug_profile,save_progress);
        for (auto& worker : dfs.workers) {
            expanded+=worker.expanded;
            duplicate+=worker.duplicates;
            match_count+=worker.equations;
            max_placed=max(max_placed,worker.deepest.size());
            if (worker.deepest.size()>deepest_partial.size()) deepest_partial=move(worker.deepest);
            if (worker.solution) {
                Key key=model.key(*worker.solution);
                next.emplace(move(key),move(*worker.solution));
            }
        }
    }
    if (!first_only && !model.layout_graph_search) while (!pending.empty() && Clock::now()<deadline) {
        const auto checkpoint_at=checkpoint_interval==Clock::duration::zero()
            ? Clock::time_point::max() : Clock::now()+checkpoint_interval;
        atomic<size_t> work{0};
        vector<unsigned char> finished(pending.size(),0);
        mutex output;
        auto worker=[&] {
            uint64_t matches=0;
            while (Clock::now()<deadline && Clock::now()<checkpoint_at) {
                size_t i=work.fetch_add(1);
                if (i>=pending.size()) break;
                const auto& parent=pending[i];
                if (model.largest_remaining_cavity_prune && !model.cavity_allows_layout(parent,deadline)) {
                    finished[i]=1;
                    continue;
                }
                if (Clock::now()>=deadline) break;
                bool interrupted=false;
                auto placements=model.placements(parent,matches,deadline,&interrupted);
                vector<pair<Key,Layout>> children;
                for (auto& tile : placements) {
                    Layout layout=parent;
                    layout.push_back(move(tile));
                    children.emplace_back(model.key(layout),move(layout));
                }
                lock_guard lock(output);
                for (auto& [key,layout] : children)
                    if (!next.try_emplace(move(key),move(layout)).second) ++duplicate;
                finished[i]=!interrupted;
            }
            lock_guard lock(output);
            match_count+=matches;
        };
        vector<jthread> pool;
        for (size_t i=1; i<min(static_cast<size_t>(threads),pending.size()); ++i) pool.emplace_back(worker);
        worker();
        pool.clear();
        size_t remaining=0;
        for (size_t i=0;i<pending.size();++i) {
            if (finished[i]) { ++expanded; continue; }
            if (remaining!=i) pending[remaining]=move(pending[i]);
            ++remaining;
        }
        pending.resize(remaining);
        if (!next.empty()) max_placed=max(max_placed,next.begin()->second.size());
        if (pending.empty() && !next.empty() && next.begin()->second.size()<model.quantity) {
            pending.reserve(next.size());
            for (auto& [key,layout] : next) pending.push_back(move(layout));
            next.clear();
            if (model.rank_wide_contacts)
                stable_sort(pending.begin(),pending.end(),[&](const Layout& a,const Layout& b) {
                    return boundary_score(a.back())>boundary_score(b.back());
                });
        }
        cout<<"max_placed="<<max_placed<<" pending="<<pending.size()<<" expanded="<<expanded<<"\n"<<flush;
        try {
            save();
        } catch (const exception& error) {
            cerr<<"checkpoint_autosave_failed: "<<error.what()<<endl;
        }
    }
    if (pending.empty() && !next.empty() && next.begin()->second.size()<model.quantity)
        throw runtime_error("CHECKPOINT: an unfinished layer is missing its pending states");
    double runtime=elapsed();
    save();
    const bool complete=model.layout_graph_search
        ? (graph_search_result && graph_search_result->exhausted)
        : pending.empty();
    Json solutions(Json::Array{});
    ostringstream preview;
    preview<<"Show = 1;\n";
    preview<<"color([.6,.7,.85,.35]) translate([0,0,-.4]) cube(["
           <<model.width<<","<<model.depth<<",.4]);\n";
    const array<const char*,7> colors={"#ca5c45","#326da2","#db9c30","#459984","#805cb1","#e1af62","#79ab49"};
    double lowest_top=numeric_limits<double>::infinity();
    size_t closed_count=0;
    Json layout_heights(Json::Array{});
    const auto emit_solution=[&](const Layout& layout) {
        if (layout.size()!=model.quantity) return;
        double top=0;
        for (const auto& tile : layout) top=max(top,tile.top());
        lowest_top=min(lowest_top,top);
        if (top<=pb.boxH+geometric_epsilon) ++closed_count;
        layout_heights.push_back(top);
        solutions.push_back(model.encode(layout));
        if (opts.no_scad || !pb.cfg.produce_scad) return;
        preview<<"if (Show == "<<solutions.a().size()<<") {\n";
        for (size_t i=0; i<layout.size(); ++i) {
            const auto& tile=layout[i];
            Json vertices(Json::Array{}), paths(Json::Array{});
            auto add_ring=[&](const vector<Vec2>& ring) {
                Json indices(Json::Array{});
                for (Vec2 q : ring) {
                    indices.push_back(vertices.a().size());
                    vertices.push_back(Json::Array{q.x,q.y});
                }
                paths.push_back(move(indices));
            };
            add_ring(tile.poly().outer);
            for (const auto& hole : tile.poly().holes) add_ring(hole);
            preview<<"  color(\""<<colors[i%colors.size()]<<"\") translate([0,0,"<<tile.z
                   <<"]) linear_extrude("<<tile.height<<") polygon("<<json_dump(vertices,0)
                   <<","<<json_dump(paths,0)<<");\n";
        }
        preview<<"}\n";
    };
    if (model.layout_graph_v2 && model.improve_after_solution && graph_search_result) {
        for (const auto& improvement : graph_search_result->improvements)
            emit_solution(improvement.layout);
    } else {
        for (const auto& [key,layout] : next) emit_solution(layout);
    }
    const string status=[&] {
        if (graph_search_result) {
            const auto& graph=*graph_search_result;
            if (graph.found && !model.improve_after_solution) return "solution_limit_reached";
            if (graph.zero_lid_reached) return "zero_lid_reached";
            if (graph.exhausted) return "contact_groups_exhausted";
            if (graph.resource_limit_hit) return "resource_limit_reached";
            if (graph.timed_out) return "time_limit_reached";
            if (graph.dropped_tasks) return "resource_limit_reached";
            return "frontier_incomplete";
        }
        if (first_only && !model.improve_after_solution && !solutions.a().empty()) return "solution_limit_reached";
        if (!complete) return "time_limit_reached";
        if (model.use_contact_events) return "contact_events_exhausted";
        if (model.min_contact_faces==2 || model.fitted_contact_bands ||
            model.fixed_support_fallback || model.geometric_packing) return "representatives_exhausted";
        return solutions.a().empty() ? "exhausted_no_solution" : "exhausted";
    }();
    const size_t found=solutions.a().size();
    Json result=Json::Object{{"schema","face-tiling/v1"},{"status",status},
        {"complete_under_contact_model",complete && model.min_contact_faces==3 && !model.max_anchor_faces
            && !model.fitted_contact_bands && !model.fixed_support_fallback && !model.geometric_packing},
        {"representative_search_exhausted",complete && !model.use_contact_events},{"min_contact_faces",model.min_contact_faces},
        {"fitted_contact_bands",model.fitted_contact_bands},
        {"fitted_contact_fallback_only",model.fitted_contact_fallback_only},
        {"fixed_support_fallback",model.fixed_support_fallback},
        {"rectangular_cavity_filter",model.rectangular_cavity_filter},
        {"moving_cover_method",model.local_rect_cover ? "precomputed_local_rectangles" : "rotated_outline_sweep"},
        {"cavity_method",model.cavity_constraints ? "forbidden_region_queries" : "subtract_rectangles"},
        {"lazy_candidate_batch",model.lazy_batch},
        {"lazy_reuse_workspace",model.lazy_batch!=0 && model.lazy_reuse_workspace},
        {"geometric_packing",model.geometric_packing},{"improve_after_solution",model.improve_after_solution},
        {"nominal_three_contacts",model.nominal_three_contacts},
        {"batch_by_part",model.batch_by_part},
        {"phase_order",model.use_contact_groups ? "strict_difficulty_order" :
            model.batch_by_part ? "rotating_types" :
            model.lazy_batch || model.geometric_packing ? "part_priority" : "staged"},
        {"prefer_nearest_third_face",model.min_contact_faces==2},
        {"scope",model.use_contact_groups ? "One representative per physical contact group with bottom support. Clip fixed-heading slides and analytic two-contact paths before testing further contacts."
                : model.nominal_three_contacts ? "One nominal pose per horizontal anchor and pair of nonparallel side anchors. Contact tolerances validate, and do not generate poses."
            : model.geometric_packing ? "Nonoverlapping input solids at representative geometry-derived poses. Contacts rank candidates."
            : model.min_contact_faces==2
            ? "Three faces determine a pose. With two, solve the continuous collision and support intervals and minimize distance to a real third face."
            : model.layered
            ? "Polygonal prisms with bottom support at floor or a prior top face and two nonparallel lateral face contacts."
            : (model.allow_endpoint_anchor
               ? "Pieces on the floor with one lateral contact plus an endpoint or second edge."
               : "Pieces on the floor with two nonparallel finite edge contacts per insertion.")},
        {"allow_endpoint_anchor",model.allow_endpoint_anchor},{"max_placed",max_placed},
        {"rank_wide_side_contacts",model.rank_wide_contacts},
        {"preferred_side_overlap_ratio",model.ratio},{"preferred_wall_overlap_ratio",model.wall_ratio},
        {"min_side_overlap_ratio",model.rank_wide_contacts ? 0.0 : model.ratio},
        {"min_wall_overlap_ratio",model.rank_wide_contacts ? 0.0 : model.wall_ratio},
        {"min_support_overlap_ratio",model.support_ratio},
        {"max_anchor_faces_per_part",model.max_anchor_faces},
        {"use_contour_features",model.use_contour_features},
        {"contour_anchor_min_length_mm",model.contour_anchor_min_length_mm},
        {"contour_arc_candidate_min_length_mm",model.contour_arc_candidate_min_length_mm},
        {"contour_arc_candidate_min_radius_mm",model.contour_arc_candidate_min_radius_mm},
        {"contour_arc_tangent_samples",static_cast<int64_t>(model.contour_arc_tangent_samples)},
        {"contour_circle_tangent_samples",static_cast<int64_t>(model.contour_circle_tangent_samples)},
        {"contour_circle_contact_equations",model.contour_circle_contacts},
        {"curve_geometry",curve_geometry_stats(model.input)},
        {"contour_feature_metrics",model.contour_feature_stats()},
        {"collision_geometry_source","authoritative line/arc CurveProfile; derived point rings are acceleration only"},
        {"exact_concave_and_hole_geometry",true},
        {"polynomial_collision",model.polynomial_collision_stats()},
        {"cavity_metrics",model.cavity_metrics_stats()},
        {"largest_remaining_cavity_prune",model.cavity_prune_stats()},
        {"box_aabb_lookahead_prune",model.box_aabb_lookahead_stats()},
        {"candidate_reuse_probe",model.candidate_reuse_stats()},
        {"nearest_third_position_samples",0},
        {"layout_symmetry_dedup",model.symmetry},
        {"face_equation_checks",static_cast<int64_t>(match_count)},
        {"coordinate_grid_samples",0},{"angle_grid_samples",0},{"threads",threads},
        {"time_budget_sec",seconds},{"elapsed_sec",runtime},{"expanded_states",static_cast<int64_t>(expanded)},
        {"duplicates",static_cast<int64_t>(duplicate)},{"distinct_layouts",found},
        {"allow_layers",model.layered},{"room_inner_mm",Json::Array{pb.boxL,pb.boxW,pb.boxH}},
        {"absolute_max_height_mm",pb.zmax},{"closed_lid_layout_count",closed_count},
        {"solution_heights_mm",move(layout_heights)},{"solutions",move(solutions)}};
    if (!model.fixed_floor_support.empty()) {
        result["fixed_floor_frame"]=Json::Object{
            {"world_z_offset_mm",model.fixed_floor_z},
            {"world_box_height_mm",model.fixed_floor_z+pb.boxH},
            {"world_max_height_mm",model.fixed_floor_z+pb.zmax}
        };
    }
    if (model.root_face_first)
        result["root_face_first_poses"]=static_cast<int64_t>(model.root_face_first_poses.load(memory_order_relaxed));
    if (graph_search_result) {
        auto remaining_json=[&](const Layout& layout) {
            Json out(Json::Object{});
            vector<int> counts(pb.parts.size());
            for (size_t t=0;t<counts.size();++t) counts[t]=pb.parts[t].quantity;
            for (const auto& tile : layout)
                if (tile.type<counts.size()) --counts[tile.type];
            for (size_t t=0;t<counts.size();++t)
                if (counts[t]>0) out[pb.parts[t].id]=static_cast<int64_t>(counts[t]);
            return out;
        };
        Json graphics_events(Json::Array{});
        size_t accepted_layouts_shown=0;
        for (size_t ei=0;ei<graph_search_result->arrangement_audits.size();++ei) {
            const auto& audit=graph_search_result->arrangement_audits[ei];
            Json event(Json::Object{});
            event["kind"]=audit.kind;
            event["new_layout"]=audit.new_layout;
            event["elapsed_sec"]=audit.elapsed_sec;
            event["before_parts"]=static_cast<int64_t>(audit.before.size());
            event["after_parts"]=static_cast<int64_t>(audit.after.size());
            event["preserved_unrelated_parts"]=static_cast<int64_t>(audit.preserved);
            event["target_added_count"]=static_cast<int64_t>(audit.target_added);
            event["changed_pose_part_count"]=static_cast<int64_t>(audit.changed_from.size());
            event["requested_release_count"]=static_cast<int64_t>(audit.requested_release.size());
            event["release_closure_count"]=static_cast<int64_t>(audit.release_closure.size());
            event["support_closure_added"]=static_cast<int64_t>(
                audit.release_closure.size()>audit.requested_release.size() ?
                audit.release_closure.size()-audit.requested_release.size() : 0);
            Json requested(Json::Array{}),closure(Json::Array{}),sequence(Json::Array{});
            for (size_t index : audit.requested_release)
                if (index<audit.before.size()) requested.push_back(pb.parts[audit.before[index].type].id);
            for (size_t index : audit.release_closure)
                if (index<audit.before.size()) closure.push_back(pb.parts[audit.before[index].type].id);
            for (size_t type : audit.release_sequence_types)
                if (type<pb.parts.size()) sequence.push_back(pb.parts[type].id);
            event["requested_release_parts"]=move(requested);
            event["release_closure_parts"]=move(closure);
            event["release_sequence_types"]=move(sequence);
            if (audit.target_type<pb.parts.size())
                event["target_type_id"]=pb.parts[audit.target_type].id;
            Json changed(Json::Array{});
            map<size_t,deque<size_t>> available_after;
            for (size_t idx : audit.changed_to)
                if (idx<audit.after.size()) available_after[audit.after[idx].type].push_back(idx);
            for (size_t from_idx : audit.changed_from) {
                if (from_idx>=audit.before.size()) continue;
                Json row(Json::Object{});
                row["before_index"]=static_cast<int64_t>(from_idx);
                row["before"]=probe_tile_json(model,audit.before[from_idx]);
                auto found=available_after.find(audit.before[from_idx].type);
                if (found!=available_after.end() && !found->second.empty()) {
                    const size_t to_idx=found->second.front();
                    found->second.pop_front();
                    row["after_index"]=static_cast<int64_t>(to_idx);
                    row["after"]=probe_tile_json(model,audit.after[to_idx]);
                }
                changed.push_back(move(row));
            }
            event["changed_pose_parts"]=move(changed);
            const bool show_layout=ei<4 ||
                (audit.new_layout && accepted_layouts_shown<12);
            if (show_layout) {
                Json before(Json::Array{}),after(Json::Array{});
                for (const auto& tile : audit.before) before.push_back(probe_tile_json(model,tile));
                for (const auto& tile : audit.after) after.push_back(probe_tile_json(model,tile));
                event["before_layout"]=move(before);
                event["after_layout"]=move(after);
                if (audit.new_layout) ++accepted_layouts_shown;
            }
            graphics_events.push_back(move(event));
        }
        Json batches(Json::Object{});
        for (size_t t=0;t<graph_search_result->type_batches.size();++t)
            if (graph_search_result->type_batches[t])
                batches[pb.parts[t].id]=static_cast<int64_t>(graph_search_result->type_batches[t]);
        auto node_event_json=[&](const LayoutGraphNodeEvent& event) {
            Json row(Json::Object{});
            row["node_id"]=static_cast<int64_t>(event.id);
            row["parent_id"]=event.parent_id==numeric_limits<size_t>::max() ?
                Json(nullptr) : Json(static_cast<int64_t>(event.parent_id));
            row["operation"]=event.operation;
            if (event.target_type<pb.parts.size())
                row["target_type_id"]=pb.parts[event.target_type].id;
            row["parts"]=static_cast<int64_t>(event.parts);
            row["elapsed_sec"]=event.elapsed_sec;
            Json placements(Json::Array{});
            for (const auto& tile : event.layout) placements.push_back(probe_tile_json(model,tile));
            row["layout"]=move(placements);
            return row;
        };
        Json example_chain(Json::Array{});
        for (const auto& event : graph_search_result->example_chain)
            example_chain.push_back(node_event_json(event));
        Json graph(Json::Object{});
        graph["schema"]="face-layout-graph-search/v2";
        graph["mode"]="single_step_floating_layout_graph";
        graph["start"]=graph_search_result->seed_parts==0
            ? (graph_search_result->explicit_seed ? "explicit_empty_layout" : "empty_box")
            : "layout_seed";
        graph["start_parts"]=static_cast<int64_t>(graph_search_result->seed_parts);
        graph["explicit_seed"]=graph_search_result->explicit_seed;
        if (!graph_search_result->seed_file.empty())
            graph["seed_file"]=graph_search_result->seed_file;
        graph["node"]="valid_partial_box_layout";
        graph["edges"]=Json(Json::Array{"add_one_part","remove_one_part","change_one_part_pose"});
        graph["queue_policy"]="depth_ranked_round_robin_with_freed_space_boost_and_blocker_scan_share";
        graph["node_ownership"]="single_shared_layout_graph";
        graph["producer_state"]="one_shared_producer_per_node_operation";
        graph["candidate_staging"]="bounded_immediate_graph_insertion";
        graph["queue_capacity"]=static_cast<int64_t>(graph_search_result->queue_capacity);
        graph["memory_guard_mb"]=graph_search_result->memory_guard_mb;
        graph["memory_guard_hit"]=graph_search_result->memory_guard_hit;
        graph["graph_diagnostics"]=graph_search_result->graph_diagnostics;
        if(graph_search_result->internal_lns_enabled)
            graph["internal_lns"]=graph_search_result->internal_lns_diagnostics;
        graph["found"]=graph_search_result->found;
        graph["zero_lid_reached"]=graph_search_result->zero_lid_reached;
        graph["timed_out"]=graph_search_result->timed_out;
        graph["exhausted"]=graph_search_result->exhausted;
        graph["interrupted_generations"]=graph_search_result->interrupted_generations;
        graph["max_placed"]=static_cast<int64_t>(graph_search_result->max_placed);
        graph["max_placed_remaining"]=remaining_json(
            graph_search_result->max_placed_layout);
        graph["best_partial_parts"]=static_cast<int64_t>(graph_search_result->best_layout.size());
        graph["best_partial_remaining"]=remaining_json(graph_search_result->best_layout);
        graph["first_advance_sec"]=graph_search_result->first_advance_sec;
        graph["unique_layouts"]=static_cast<int64_t>(graph_search_result->unique_layouts);
        graph["expanded_tasks"]=static_cast<int64_t>(graph_search_result->expanded);
        graph["generated_children"]=static_cast<int64_t>(graph_search_result->generated);
        graph["add_edges"]=static_cast<int64_t>(graph_search_result->add_edges);
        graph["single_release_add_edges"]=static_cast<int64_t>(graph_search_result->single_release_edges);
        graph["joint_release_add_edges"]=static_cast<int64_t>(graph_search_result->joint_release_edges);
        graph["validated_rearrangements"]=static_cast<int64_t>(graph_search_result->validated_rearrangements);
        graph["accepted_rearrangement_layouts"]=static_cast<int64_t>(graph_search_result->accepted_rearrangements);
        graph["duplicate_edges"]=static_cast<int64_t>(graph_search_result->duplicate_edges);
        graph["unfinished_candidate_generations"]=static_cast<int64_t>(graph_search_result->unfinished_candidate_generations);
        graph["unfinished_rearrangements"]=static_cast<int64_t>(graph_search_result->unfinished_rearrangements);
        graph["candidate_cache_hits"]=static_cast<int64_t>(graph_search_result->candidate_cache_hits);
        graph["candidate_cache_misses"]=static_cast<int64_t>(graph_search_result->candidate_cache_misses);
        graph["recovery_trials"]=static_cast<int64_t>(graph_search_result->recovery_trials);
        graph["pending_tasks_at_exit"]=static_cast<int64_t>(graph_search_result->pending_tasks);
        graph["queue_dropped_tasks"]=static_cast<int64_t>(graph_search_result->queue_dropped);
        graph["equations_auxiliary"]=static_cast<int64_t>(graph_search_result->equations);
        graph["target_cavity_probe_calls"]=static_cast<int64_t>(graph_search_result->target_probe_calls);
        graph["target_cavity_probe_hits"]=static_cast<int64_t>(graph_search_result->target_probe_hits);
        graph["target_cavity_probe_interrupted"]=static_cast<int64_t>(graph_search_result->target_probe_interrupted);
        graph["support_closure_additions"]=static_cast<int64_t>(graph_search_result->support_closure_additions);
        {
            graph["floating_search_nodes"]=true;
            graph["support_required_during_search"]=false;
            graph["auto_drop_during_search"]=false;
            graph["gravity_drop_after_complete"]=true;
            Json progress(Json::Array{});
            for (const auto& [parts,seconds] : graph_search_result->first_part_count_sec)
                progress.push_back(Json::Object{
                    {"parts",static_cast<int64_t>(parts)},{"first_seen_sec",seconds}});
            graph["progress_by_part_count"]=move(progress);
            if (model.improve_after_solution) {
                Json::Array improvements;
                for (const auto& improvement : graph_search_result->improvements) {
                    improvements.push_back(Json::Object{
                        {"elapsed_sec",improvement.elapsed_sec},
                        {"lid_lift_mm",improvement.lid_lift_mm},
                        {"world_height_mm",model.fixed_floor_z+layout_height(improvement.layout)}
                    });
                }
                graph["lid_improvements"]=move(improvements);
            }
            graph["single_step_add_edges"]=static_cast<int64_t>(graph_search_result->single_step_add_edges);
            graph["single_step_remove_edges"]=static_cast<int64_t>(graph_search_result->single_step_remove_edges);
            graph["single_step_move_edges"]=static_cast<int64_t>(graph_search_result->single_step_move_edges);
            graph["executed_move_edges"]=static_cast<int64_t>(graph_search_result->executed_move_edges);
            graph["move_tasks_scheduled"]=static_cast<int64_t>(graph_search_result->move_tasks);
            graph["neighbor_scans"]=static_cast<int64_t>(graph_search_result->neighbor_scans);
            graph["neighbor_pages_read"]=static_cast<int64_t>(graph_search_result->neighbor_pages);
            graph["neighbor_target_tasks"]=static_cast<int64_t>(graph_search_result->neighbor_target_tasks);
            graph["neighbor_continuation_started"]=static_cast<int64_t>(graph_search_result->neighbor_continuation_started);
            graph["neighbor_continuation_children"]=static_cast<int64_t>(graph_search_result->neighbor_continuation_children);
            graph["neighbor_continuation_enabled"]=graph_search_result->neighbor_continuation_enabled;
            graph["neighbor_continuation_mode"]=graph_search_result->neighbor_continuation_enabled
                ? "link_and_add_continuation" : "link_only";
            graph["neighbor_matches"]=static_cast<int64_t>(graph_search_result->neighbor_matches);
            graph["neighbor_new_links"]=static_cast<int64_t>(graph_search_result->neighbor_new_links);
            graph["candidate_order_randomized"]=graph_search_result->candidate_order_randomized;
            graph["candidate_random_seed"]=static_cast<int64_t>(graph_search_result->candidate_random_seed);
            graph["hard_height_prune"]=Json(Json::Object{
                {"enabled",graph_search_result->hard_height_prune_enabled},
                {"policy","reject_new_nodes_above_live_incumbent_and_skip_obsolete_queued_nodes"},
                {"final_height_limit_mm",graph_search_result->final_height_limit_mm},
                {"pruned_children",static_cast<int64_t>(graph_search_result->height_pruned_children)},
                {"complete_candidates_rejected_at_threshold",static_cast<int64_t>(
                    graph_search_result->complete_layouts_rejected_at_threshold)},
                {"incumbent_rediscoveries",static_cast<int64_t>(
                    graph_search_result->incumbent_rediscoveries)},
                {"skipped_obsolete_tasks",static_cast<int64_t>(graph_search_result->obsolete_tasks_skipped)},
                {"purged_obsolete_tasks",static_cast<int64_t>(graph_search_result->obsolete_tasks_purged)},
                {"final_active_nodes",static_cast<int64_t>(graph_search_result->final_active_nodes)},
                {"final_obsolete_nodes",static_cast<int64_t>(graph_search_result->final_obsolete_nodes)},
                {"incumbent_files_written",static_cast<int64_t>(graph_search_result->incumbent_files_written)}});
            graph["wall_escape"]=Json(Json::Object{
                {"enabled",graph_search_result->wall_escape_enabled},
                {"policy","stagnation_triggered_macro_remove_and_focused_readd"},
                {"completeness","heuristic_not_global_proof"},
                {"stagnation_expansions",static_cast<int64_t>(graph_search_result->wall_stagnation_expansions)},
                {"wall_events",static_cast<int64_t>(graph_search_result->wall_events)},
                {"escape_trials",static_cast<int64_t>(graph_search_result->escape_trials)},
                {"removed_parts",static_cast<int64_t>(graph_search_result->escape_removed_parts)},
                {"focused_add_tasks",static_cast<int64_t>(graph_search_result->escape_add_tasks)},
                {"escape_improvements",static_cast<int64_t>(graph_search_result->escape_improvements)},
                {"max_escape_level",static_cast<int64_t>(graph_search_result->wall_max_escape_level)},
                {"full_restarts",static_cast<int64_t>(graph_search_result->wall_full_restarts)},
                {"repair_lateral_limit",static_cast<int64_t>(graph_search_result->repair_lateral_limit)},
                {"repair_lateral_rejections",static_cast<int64_t>(graph_search_result->repair_lateral_rejections)}});
            graph["graph_node_limit_hit"]=graph_search_result->resource_limit_hit;
            graph["validated_single_step_adjustments"]=static_cast<int64_t>(
                graph_search_result->single_step_add_edges+
                graph_search_result->single_step_remove_edges+
                graph_search_result->executed_move_edges);
            graph["blocker_scans"]=static_cast<int64_t>(graph_search_result->blocker_scans);
            graph["index_full_lookups"]=static_cast<int64_t>(graph_search_result->index_full_lookups);
            graph["index_drop_lookups"]=static_cast<int64_t>(graph_search_result->index_drop_lookups);
            graph["index_full_hits"]=static_cast<int64_t>(graph_search_result->index_full_hits);
            graph["index_drop_hits"]=static_cast<int64_t>(graph_search_result->index_drop_hits);
            graph["index_bucket_nodes_visited"]=static_cast<int64_t>(graph_search_result->index_bucket_nodes_visited);
            graph["index_neighbor_queries"]=static_cast<int64_t>(graph_search_result->index_neighbor_queries);
            graph["index_explicit_edges"]=static_cast<int64_t>(graph_search_result->index_explicit_edges);
            graph["index_peak_drop_bucket"]=static_cast<int64_t>(graph_search_result->index_peak_bucket);
            graph["candidate_generation_sec"]=graph_search_result->candidate_generation_sec;
            const auto& phase_totals=graph_search_result->candidate_phase_totals;
            const auto phase_ns=[&](ProfilePhase phase) {
                return phase_totals.ns[static_cast<size_t>(phase)];
            };
            const uint64_t feature_exposure_ns=phase_ns(ProfilePhase::feature_exposure);
            const uint64_t catalog_index_ns=phase_ns(ProfilePhase::contact_index);
            const uint64_t contact_pair_scan_ns=phase_ns(ProfilePhase::contact_pairs);
            const uint64_t slide_collision_ns=phase_ns(ProfilePhase::slide_collision_sweep);
            const uint64_t equation_solve_ns=phase_ns(ProfilePhase::equations);
            const uint64_t vertical_interval_ns=phase_ns(ProfilePhase::vertical_intervals);
            const uint64_t pose_validation_ns=phase_ns(ProfilePhase::pose_validation)+
                phase_ns(ProfilePhase::fit_bounds)+phase_ns(ProfilePhase::polygon_collision)+
                phase_ns(ProfilePhase::horizontal_overlap);
            const uint64_t candidate_dedup_ns=phase_ns(ProfilePhase::candidate_dedup);
            const uint64_t attributed_ns=feature_exposure_ns+catalog_index_ns+
                contact_pair_scan_ns+slide_collision_ns+equation_solve_ns+
                vertical_interval_ns+pose_validation_ns+candidate_dedup_ns;
            uint64_t profiled_total_ns=0;
            for (const auto ns : phase_totals.ns) profiled_total_ns+=ns;
            const uint64_t measured_total_ns=static_cast<uint64_t>(
                max(0.,graph_search_result->candidate_generation_sec)*1e9);
            const uint64_t unattributed_ns=measured_total_ns>attributed_ns
                ? measured_total_ns-attributed_ns : 0;
            Json exclusive_phases(Json::Object{});
            exclusive_phases["feature_exposure_checks"]=feature_exposure_ns/1e9;
            exclusive_phases["catalog_index"]=catalog_index_ns/1e9;
            exclusive_phases["contact_pair_scan"]=contact_pair_scan_ns/1e9;
            exclusive_phases["slide_trim_and_collision_sweep"]=slide_collision_ns/1e9;
            exclusive_phases["equation_solving"]=equation_solve_ns/1e9;
            exclusive_phases["vertical_interval_solving"]=vertical_interval_ns/1e9;
            exclusive_phases["pose_validation"]=pose_validation_ns/1e9;
            exclusive_phases["candidate_dedup"]=candidate_dedup_ns/1e9;
            exclusive_phases["attributed_sum"]=attributed_ns/1e9;
            exclusive_phases["unattributed"]=unattributed_ns/1e9;
            exclusive_phases["attributed_plus_unattributed"]=
                (attributed_ns+unattributed_ns)/1e9;
            exclusive_phases["profiled_total"]=profiled_total_ns/1e9;
            exclusive_phases["profiler_measurement_gap"]=
                max(0.,graph_search_result->candidate_generation_sec-
                    profiled_total_ns/1e9);
            exclusive_phases["measured_candidate_generation"]=
                graph_search_result->candidate_generation_sec;
            Json candidate_timing(Json::Object{});
            candidate_timing["catalog_builds"]=static_cast<int64_t>(graph_search_result->catalog_builds);
            candidate_timing["catalog_reuses"]=static_cast<int64_t>(graph_search_result->catalog_reuses);
            candidate_timing["catalog_build_sec"]=graph_search_result->catalog_build_sec;
            candidate_timing["planar_solves"]=static_cast<int64_t>(graph_search_result->planar_solves);
            candidate_timing["planar_solve_sec"]=graph_search_result->planar_solve_sec;
            candidate_timing["z_interval_queries"]=static_cast<int64_t>(graph_search_result->z_interval_queries);
            candidate_timing["z_interval_cache_hits"]=static_cast<int64_t>(graph_search_result->z_interval_cache_hits);
            candidate_timing["z_interval_sec"]=graph_search_result->z_interval_sec;
            candidate_timing["candidate_validation_checks"]=static_cast<int64_t>(graph_search_result->validation_checks);
            candidate_timing["candidate_validation_sec"]=graph_search_result->validation_sec;
            candidate_timing["catalog_resumes"]=static_cast<int64_t>(graph_search_result->catalog_resumes);
            candidate_timing["completed_segment_skips"]=static_cast<int64_t>(graph_search_result->completed_segment_skips);
            candidate_timing["dropped_tasks"]=static_cast<int64_t>(graph_search_result->dropped_tasks);
            candidate_timing["exclusive_phase_seconds"]=move(exclusive_phases);
            graph["candidate_timing_breakdown"]=move(candidate_timing);
            graph["beam_search"]=Json(Json::Object{
                {"enabled",graph_search_result->beam_enabled},
                {"mode",graph_search_result->beam_mode},
                {"policy",graph_search_result->strict_layer_barrier
                    ? "strict_add_only_layer_barrier_iterative_widening"
                    : "per_depth_online_beam_iterative_widening"},
                {"start_width",static_cast<int64_t>(graph_search_result->beam_width_start)},
                {"final_width",static_cast<int64_t>(graph_search_result->beam_width_final)},
                {"passes",static_cast<int64_t>(graph_search_result->beam_passes)},
                {"deferred_nodes",static_cast<int64_t>(graph_search_result->beam_deferred_nodes)},
                {"promoted_nodes",static_cast<int64_t>(graph_search_result->beam_promoted_nodes)},
                {"frontier_exhausted",graph_search_result->beam_frontier_exhausted},
                {"width_cap_hit",graph_search_result->beam_width_cap_hit},
                {"strict_layer_barrier",graph_search_result->strict_layer_barrier},
                {"strict_layers_processed",static_cast<int64_t>(graph_search_result->strict_layers_processed)},
                {"strict_new_nodes_expanded",static_cast<int64_t>(graph_search_result->strict_new_nodes_expanded)},
                {"strict_suppressed_local_tasks",static_cast<int64_t>(graph_search_result->strict_suppressed_local_tasks)},
                {"strict_height_pruned_nodes",static_cast<int64_t>(graph_search_result->strict_height_pruned_nodes)},
                {"post_beam_repair_ran",graph_search_result->post_beam_repair_ran},
                {"post_beam_repair_seeded_tasks",static_cast<int64_t>(graph_search_result->post_beam_repair_seeded_tasks)},
                {"post_beam_repair_expanded_tasks",static_cast<int64_t>(graph_search_result->post_beam_repair_expanded_tasks)}});
            graph["height_repair"]=Json(Json::Object{
                {"enabled",graph_search_result->height_repair_enabled},
                {"policy","after_incumbent_over_limit_moves_only_non_increasing_top"},
                {"completeness","heuristic_not_global_proof"},
                {"nodes_started",static_cast<int64_t>(graph_search_result->height_repair_nodes_started)},
                {"moves_scheduled",static_cast<int64_t>(graph_search_result->height_repair_moves_scheduled)},
                {"children_kept",static_cast<int64_t>(graph_search_result->height_repair_children)},
                {"lateral_children",static_cast<int64_t>(graph_search_result->height_repair_lateral_children)},
                {"lateral_rejections",static_cast<int64_t>(graph_search_result->repair_lateral_rejections)},
                {"lateral_limit",static_cast<int64_t>(graph_search_result->repair_lateral_limit)},
                {"down_children",static_cast<int64_t>(graph_search_result->height_repair_down_children)},
                {"upward_rejections",static_cast<int64_t>(graph_search_result->height_repair_upward_rejections)},
                {"failed_nodes",static_cast<int64_t>(graph_search_result->height_repair_failed_nodes)},
                {"limit_updates",static_cast<int64_t>(graph_search_result->height_limit_updates)},
                {"final_height_limit_mm",graph_search_result->final_height_limit_mm}});
            Json axis_box_routing=Json(Json::Object{
                {"precheck_calls",static_cast<int64_t>(graph_search_result->axis_box_precheck_calls)},
                {"precheck_rejections",static_cast<int64_t>(graph_search_result->axis_box_precheck_rejections)},
                {"precheck_accepts",static_cast<int64_t>(graph_search_result->axis_box_precheck_accepts)},
                {"exact_aabb_fallback_calls",static_cast<int64_t>(graph_search_result->axis_box_fallback_calls)},
                {"exact_aabb_fallback_poses",static_cast<int64_t>(graph_search_result->axis_box_fallback_poses)},
                {"blocker_single_removal_checks",static_cast<int64_t>(graph_search_result->axis_box_blocker_checks)},
                {"single_removal_openers",static_cast<int64_t>(graph_search_result->axis_box_single_opening_blockers)},
                {"unique_opening_layouts",static_cast<int64_t>(graph_search_result->axis_box_opening_layouts)},
                {"pair_release_scans",static_cast<int64_t>(graph_search_result->axis_box_pair_release_scans)},
                {"pair_release_nodes",static_cast<int64_t>(graph_search_result->axis_box_pair_release_nodes)},
                {"targeted_pair_attempts",static_cast<int64_t>(graph_search_result->axis_box_targeted_pair_attempts)},
                {"targeted_pair_success",static_cast<int64_t>(graph_search_result->axis_box_targeted_pair_success)}});
            Json axis_box_openers(Json::Array{});
            for (const size_t type : graph_search_result->axis_box_single_opener_types)
                if (type<pb.parts.size()) axis_box_openers.push_back(pb.parts[type].id);
            axis_box_routing["single_removal_opener_type_ids"]=move(axis_box_openers);
            graph["axis_box_target_routing"]=move(axis_box_routing);
            // Backward-compatible alias for the previous technology-only run.
            graph["technology_target_routing"]=graph["axis_box_target_routing"];
            graph["queue_peak"]=static_cast<int64_t>(graph_search_result->queue_peak);
            graph["queue_dropped_tasks"]=static_cast<int64_t>(graph_search_result->dropped_tasks);
            graph["truncated_tasks"]=static_cast<int64_t>(graph_search_result->truncated_tasks);
            graph["failure_reason"]=graph_search_result->failure_reason;
            graph["root_first_candidates"]=static_cast<int64_t>(graph_search_result->root_first_candidates);
            graph["root_first_contact_equations"]=static_cast<int64_t>(graph_search_result->root_first_equations);
            graph["node_events_recorded"]=static_cast<int64_t>(graph_search_result->node_events.size());
            graph["example_node_chain"]=move(example_chain);
            Json move_chain(Json::Array{});
            for (const auto& event : graph_search_result->move_then_add_chain)
                move_chain.push_back(node_event_json(event));
            graph["move_then_add_chain"]=move(move_chain);
            Json move_examples(Json::Array{});
            for (const auto& audit : graph_search_result->move_examples) {
                Json row(Json::Object{});
                row["kind"]=audit.kind;
                row["moved_type_id"]=audit.target_type<pb.parts.size() ?
                    Json(pb.parts[audit.target_type].id) : Json(nullptr);
                row["before_parts"]=static_cast<int64_t>(audit.before.size());
                row["after_parts"]=static_cast<int64_t>(audit.after.size());
                row["preserved_unrelated_parts"]=static_cast<int64_t>(audit.preserved);
                row["changed_pose_part_count"]=static_cast<int64_t>(audit.changed_from.size());
                row["elapsed_sec"]=audit.elapsed_sec;
                Json changed(Json::Array{});
                map<size_t,deque<size_t>> available_after;
                for (size_t index : audit.changed_to)
                    if (index<audit.after.size())
                        available_after[audit.after[index].type].push_back(index);
                for (size_t from_index : audit.changed_from) {
                    if (from_index>=audit.before.size()) continue;
                    Json item(Json::Object{});
                    item["before_index"]=static_cast<int64_t>(from_index);
                    item["before"]=probe_tile_json(model,audit.before[from_index]);
                    auto found=available_after.find(audit.before[from_index].type);
                    if (found!=available_after.end() && !found->second.empty()) {
                        const size_t to_index=found->second.front();
                        found->second.pop_front();
                        item["after_index"]=static_cast<int64_t>(to_index);
                        item["after"]=probe_tile_json(model,audit.after[to_index]);
                    }
                    changed.push_back(move(item));
                }
                row["changed_pose_parts"]=move(changed);
                Json before(Json::Array{}),after(Json::Array{});
                for (const auto& tile : audit.before) before.push_back(probe_tile_json(model,tile));
                for (const auto& tile : audit.after) after.push_back(probe_tile_json(model,tile));
                row["before_layout"]=move(before);
                row["after_layout"]=move(after);
                move_examples.push_back(move(row));
            }
            graph["move_examples"]=move(move_examples);
            Json neighbor_resume(Json::Array{});
            for (const auto& example : graph_search_result->neighbor_resume_examples) {
                Json row(Json::Object{});
                row["source_node_id"]=static_cast<int64_t>(example.source_node_id);
                row["neighbor_node_id"]=static_cast<int64_t>(example.neighbor_node_id);
                if (example.target_type<pb.parts.size())
                    row["target_type_id"]=pb.parts[example.target_type].id;
                row["drop_bucket_offset"]=static_cast<int64_t>(example.bucket_offset);
                row["reused_existing_progress"]=example.reused_existing_progress;
                row["neighbor_parts"]=static_cast<int64_t>(example.parts);
                row["elapsed_sec"]=example.elapsed_sec;
                neighbor_resume.push_back(move(row));
            }
            graph["neighbor_resume_examples"]=move(neighbor_resume);
            Json floating_examples(Json::Array{});
            for (const auto& event : graph_search_result->floating_node_examples)
                floating_examples.push_back(node_event_json(event));
            graph["floating_node_examples"]=move(floating_examples);
            Json remove_examples(Json::Array{});
            for (const auto& audit : graph_search_result->remove_preservation_examples) {
                Json row(Json::Object{});
                row["kind"]=audit.kind;
                row["removed_type_id"]=audit.target_type<pb.parts.size() ?
                    Json(pb.parts[audit.target_type].id) : Json(nullptr);
                row["before_parts"]=static_cast<int64_t>(audit.before.size());
                row["after_parts"]=static_cast<int64_t>(audit.after.size());
                row["preserved_unrelated_parts"]=static_cast<int64_t>(audit.preserved);
                row["elapsed_sec"]=audit.elapsed_sec;
                Json before(Json::Array{}), after(Json::Array{});
                for (const auto& tile : audit.before) before.push_back(probe_tile_json(model,tile));
                for (const auto& tile : audit.after) after.push_back(probe_tile_json(model,tile));
                row["before_layout"]=move(before);
                row["after_layout"]=move(after);
                remove_examples.push_back(move(row));
            }
            graph["remove_preservation_examples"]=move(remove_examples);
            if (graph_search_result->found) {
                Json floating(Json::Array{});
                for (const auto& tile : graph_search_result->floating_solution)
                    floating.push_back(probe_tile_json(model,tile));
                graph["floating_solution_before_gravity_drop"]=move(floating);
            }
        }
        graph["type_candidate_child_counts"]=move(batches);
        Json attempts(Json::Object{});
        for (size_t t=0;t<graph_search_result->type_attempts.size();++t)
            if (graph_search_result->type_attempts[t])
                attempts[pb.parts[t].id]=static_cast<int64_t>(graph_search_result->type_attempts[t]);
        graph["type_candidate_generation_attempts"]=move(attempts);
        graph["rearrangement_events"]=move(graphics_events);
        result["layout_graph_search"]=move(graph);
        result["search_start"]=Json::Object{
            {"mode",graph_search_result->seed_parts==0
                ? (graph_search_result->explicit_seed ? "explicit_empty_layout" : "empty_box")
                : "layout_seed"},
            {"parts",static_cast<int64_t>(graph_search_result->seed_parts)},
            {"seed_file",graph_search_result->explicit_seed
                ? Json(graph_search_result->seed_file) : Json(nullptr)}};
        result["result_record_policy"]=
            "first complete solution, then only complete layouts with strictly lower gravity-dropped top height";
        result["max_placed"]=static_cast<int64_t>(max_placed);
        result["max_placed_layout"]=model.encode(
            graph_search_result->max_placed_layout);
        result["max_placed_remaining"]=remaining_json(
            graph_search_result->max_placed_layout);
        result["best_partial_parts"]=static_cast<int64_t>(graph_search_result->best_layout.size());
        result["best_partial_remaining"]=remaining_json(graph_search_result->best_layout);
        result["first_advance_sec"]=graph_search_result->first_advance_sec;
        if (!graph_search_result->type_attempts.empty()) {
            Json batches_alias(Json::Object{});
            for (size_t t=0;t<graph_search_result->type_attempts.size();++t)
                if (graph_search_result->type_attempts[t])
                    batches_alias[pb.parts[t].id]=static_cast<int64_t>(graph_search_result->type_attempts[t]);
            result["part_batches"]=move(batches_alias);
        }
        Json workers(Json::Array{});
        workers.push_back(Json::Object{{"expanded",static_cast<int64_t>(graph_search_result->expanded)},
            {"registered",static_cast<int64_t>(graph_search_result->generated)},
            {"duplicates",static_cast<int64_t>(graph_search_result->duplicate_edges)},
            {"batches",static_cast<int64_t>(graph_search_result->expanded)},
            {"backtracks",0},{"same_depth_switches",0},{"yielded_batches",0}});
        result["worker_stats"]=move(workers);
        result["peak_active_workers"]=static_cast<int64_t>(threads);
    }
    if (first_only) {
        result["unique_states"]=discovered.size();
        if (model.use_contact_events)
            result["contact_events"]=Json::Object{
                {"fixed_angle_pairs",model.contact_event_pairs.load(memory_order_relaxed)},
                {"exact_slide_sweeps",model.exact_contact_slides.load(memory_order_relaxed)},
                {"surviving_exact_slides",model.surviving_contact_slides.load(memory_order_relaxed)},
                {"inner_cover_slide_checks",static_cast<int64_t>(model.inner_cover_slide_checks.load(memory_order_relaxed))},
                {"inner_cover_slide_prunes",static_cast<int64_t>(model.inner_cover_slide_prunes.load(memory_order_relaxed))},
                {"circle_center_pairs",model.contact_event_circle_pairs.load(memory_order_relaxed)},
                {"angular_triples",model.contact_event_triples.load(memory_order_relaxed)},
                {"accepted_poses",model.contact_event_candidates.load(memory_order_relaxed)}};
        if (model.use_contact_groups) {
            Json::Array difficulty_order;
            for (size_t type : model.lazy_type_order)
                difficulty_order.emplace_back(Json::Object{
                    {"type_id",pb.parts[type].id},{"score",contact_group_difficulty[type].score},
                    {"area_ratio",contact_group_difficulty[type].area_ratio},
                    {"volume_ratio",contact_group_difficulty[type].volume_ratio},
                    {"slenderness",contact_group_difficulty[type].slenderness},
                    {"deferred",deferred.contains(type)}});
            result["part_difficulty_score"]=part_difficulty_metric;
            result["part_difficulty_order"]=move(difficulty_order);
            result["contact_face_roles"]=model.contact_face_roles();
            Json::Array equivalent_flip_types;
            for (size_t type=0;type<model.shapes.size();++type)
                if (any_of(model.shapes[type].begin(),model.shapes[type].end(),
                           [](const Form& form){return form.covers_equivalent_flip;}))
                    equivalent_flip_types.emplace_back(pb.parts[type].id);
            result["contact_groups"]=Json::Object{
                {"physical_groups",model.contact_group_count.load(memory_order_relaxed)},
                {"pose_proposals",model.contact_pose_proposals.load(memory_order_relaxed)},
                {"poses_proved_blocked",model.contact_pose_screened.load(memory_order_relaxed)},
                {"full_fit_checks",model.contact_pose_fits.load(memory_order_relaxed)},
                {"exact_pose_fit_reuses",model.contact_pose_fit_reuses.load(memory_order_relaxed)},
                {"paths_proved_blocked",model.contact_path_collision_prunes.load(memory_order_relaxed)},
                {"fallback_poses",model.contact_group_fallbacks.load(memory_order_relaxed)},
                {"two_contact_paths",model.contact_paths_started.load(memory_order_relaxed)},
                {"surviving_two_contact_paths",model.contact_paths_survived.load(memory_order_relaxed)},
                {"path_scalar_roots",model.contact_path_roots.load(memory_order_relaxed)},
                {"mixed_paths",model.mixed_paths_started.load(memory_order_relaxed)},
                {"surviving_mixed_paths",model.mixed_paths_survived.load(memory_order_relaxed)},
                {"equivalent_flip_types",move(equivalent_flip_types)}};
        }
        if (!graph_search_result) result["peak_active_workers"]=dfs.peak_active;
        if (opts.debug_profile) {
            result["debug_profile"]=debug_report(dfs,runtime-prior_seconds);
            cout<<"debug_profile_final "<<json_dump(result.at("debug_profile"),0)<<endl;
        }
        if (deferred.quantity) {
            Json ids(Json::Array{});
            for (size_t type=0;type<pb.parts.size();++type)
                if (deferred.contains(type)) ids.push_back(pb.parts[type].id);
            result["deferred_types"]=move(ids);
            result["non_deferred_total"]=model.quantity-deferred.quantity;
            size_t max_non_deferred=dfs.max_non_deferred;
            if (found) max_non_deferred=model.quantity-deferred.quantity;
            result["max_non_deferred_placed"]=max(max_non_deferred,deepest_partial.size()-deferred.count(deepest_partial));
        }
        vector<uint64_t> part_batches(model.shapes.size());
        CavityStats cavity;
        Json workers(Json::Array{});
        for (const auto& w : dfs.workers) {
            workers.push_back(Json::Object{{"expanded",static_cast<int64_t>(w.expanded)},
                {"registered",static_cast<int64_t>(w.registered)},{"duplicates",static_cast<int64_t>(w.duplicates)},
                {"batches",static_cast<int64_t>(w.batches)},{"backtracks",static_cast<int64_t>(w.backtracks)},
                {"same_depth_switches",static_cast<int64_t>(w.same_depth_switches)},
                {"yielded_batches",static_cast<int64_t>(w.yielded_batches)}});
            for (size_t type=0;type<w.part_batches.size();++type) part_batches[type]+=w.part_batches[type];
            cavity.yaws+=w.cavity.yaws;
            cavity.rejected_yaws+=w.cavity.rejected_yaws;
            cavity.rejected_horizontal_yaws+=w.cavity.rejected_horizontal_yaws;
            cavity.rejected_pairs+=w.cavity.rejected_pairs;
            cavity.visited_pairs+=w.cavity.visited_pairs;
            cavity.rejected_origins+=w.cavity.rejected_origins;
            cavity.prefix_hits+=w.cavity.prefix_hits;
            cavity.equivalent_empty_yaws+=w.cavity.equivalent_empty_yaws;
            cavity.moving_cover_cache_hits+=w.cavity.moving_cover_cache_hits;
            cavity.moving_cover_cache_misses+=w.cavity.moving_cover_cache_misses;
        }
        if (!graph_search_result) result["worker_stats"]=move(workers);
        if (model.geometric_packing && model.rectangular_cavity_filter)
            result["cavity_screen"]=Json::Object{
                {"yaw_checks",static_cast<int64_t>(cavity.yaws)},
                {"rejected_yaw_checks",static_cast<int64_t>(cavity.rejected_yaws)},
                {"rejected_horizontal_checks",static_cast<int64_t>(cavity.rejected_horizontal_yaws)},
                {"rejected_contact_pairs",static_cast<int64_t>(cavity.rejected_pairs)},
                {"visited_contact_pairs",static_cast<int64_t>(cavity.visited_pairs)},
                {"rejected_origins",static_cast<int64_t>(cavity.rejected_origins)},
                {"prefix_cache_hits",static_cast<int64_t>(cavity.prefix_hits)},
                {"equivalent_empty_yaws",static_cast<int64_t>(cavity.equivalent_empty_yaws)},
                {"moving_cover_cache_hits",static_cast<int64_t>(cavity.moving_cover_cache_hits)},
                {"moving_cover_cache_misses",static_cast<int64_t>(cavity.moving_cover_cache_misses)}};
        if (model.batch_by_part && !graph_search_result) {
            Json counts(Json::Object{});
            for (size_t type=0;type<part_batches.size();++type)
                if (part_batches[type]) counts[pb.parts[type].id]=static_cast<int64_t>(part_batches[type]);
            result["part_batches"]=move(counts);
        }
    }
    if (model.square.side>0) result["square_group_side_mm"]=model.square.side;
    result["square_group_corner_guide"]=model.square.corner_guide;
    result["square_group_wall_band"]=model.square.wall_band;
    result["contact_tolerance_mm"]=model.contact_tol;
    if (model.square.wall_band) {
        result["square_group_origin_mm"]=Json::Array{model.square.origin.x,model.square.origin.y};
        result["square_group_wall_band_policy"]=model.square.adjacent_wall_band ?
            "near_wall_intervals" : "opposite_wall_intersection";
    }
    if (found) {
        // Coordinates stored in placements use the solver's local Z frame.
        // Report the world-frame result explicitly as well: fixed floor
        // assemblies shift the entire layout by fixed_floor_z.
        const double world_height=model.fixed_floor_z+lowest_top;
        const double world_box_height=model.fixed_floor_z+pb.boxH;
        result["local_height_mm"]=lowest_top;
        result["height_mm"]=lowest_top;
        result["world_height_mm"]=world_height;
        result["world_box_height_mm"]=world_box_height;
        const double lid_lift=graph_search_result && graph_search_result->zero_lid_reached
            ? 0. : max(0.,lowest_top-pb.boxH);
        result["lid_lift_mm"]=lid_lift;
        result["world_lid_lift_mm"]=lid_lift;
        Json world_heights(Json::Array{});
        for (const auto& row : result.at("solution_heights_mm").a())
            world_heights.push_back(model.fixed_floor_z+row.n());
        result["solution_world_heights_mm"]=move(world_heights);
    }
    result["stop_reason"]=status;
    if (!found && !deepest_partial.empty()) result["deepest_partial"]=model.encode(deepest_partial);
#ifdef PACKER_ENABLE_GPU_VALIDATION
    if (opts.gpu_validation)
        result["gpu_validation"]=JsonParser(gpu_validation::stats_json(false)).parse();
#endif
    write_text_atomic((fs::path(opts.output)/"result.json").string(),json_dump(result,2));
    if (!opts.no_scad && pb.cfg.produce_scad)
        write_text_atomic((fs::path(opts.output)/"preview.scad").string(),preview.str());
    cout<<"status="<<status<<"\nlayouts="<<found<<"\nface_equation_checks="<<match_count<<"\nruntime_sec="<<runtime<<"\n";
    return 0;
}
} // namespace face_tiling
#include "face_localization.hpp"
