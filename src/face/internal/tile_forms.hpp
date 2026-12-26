#pragma once

// tile_forms.hpp - included inside the face_tiling namespace context.
// Tile/Form geometry and prepared contact surfaces.
struct Tile {
    size_t type;
    shared_ptr<const Poly> geometry;
    SharedTileKey exact_key;
    double z, height;
    optional<double> third_gap;
    int preferred_side_contacts = 0;
    double side_overlap_score = 0;
    Vec2 lo, hi;
    double footprint_area = 0;
    // Optional source pose for the cached polynomial collision proof.
    bool has_profile_pose = false;
    size_t profile_form_index = 0;
    double profile_c = 0, profile_s = 0;
    Vec2 profile_origin{};
    shared_ptr<const CandidateDependencies> dependencies;

    Tile(size_t type_, Poly poly, double z_, double height_, optional<double> gap = nullopt,
         int preferred = 0, double overlap = 0)
        : type(type_), geometry(make_shared<const Poly>(move(poly))), z(z_), height(height_), third_gap(gap),
          preferred_side_contacts(preferred), side_overlap_score(overlap) {
        lo = hi = geometry->outer.front();
        for (Vec2 point : geometry->outer) {
            lo.x = min(lo.x, point.x);
            lo.y = min(lo.y, point.y);
            hi.x = max(hi.x, point.x);
            hi.y = max(hi.y, point.y);
        }
        footprint_area = poly_area_abs(*geometry);
    }

    const Poly& poly() const {
        return *geometry;
    }
    double top() const {
        return z + height;
    }
};
inline bool tile_poly_exactly_equal(const Poly& a, const Poly& b) {
    auto ring_equal = [](const vector<Vec2>& x, const vector<Vec2>& y) {
        if (x.size() != y.size())
            return false;
        for (size_t i = 0; i < x.size(); ++i)
            if (x[i].x != y[i].x || x[i].y != y[i].y)
                return false;
        return true;
    };
    if (!ring_equal(a.outer, b.outer) || a.holes.size() != b.holes.size())
        return false;
    for (size_t i = 0; i < a.holes.size(); ++i)
        if (!ring_equal(a.holes[i], b.holes[i]))
            return false;
    return true;
}

// Logical tile identity used by caches and continuation heuristics.  Cold
// hydration rebuilds Poly objects from an exact profile recipe, so geometry
// shared_ptr addresses are not stable.  A changed address is accepted only
// when the canonical exact_key and the complete polygon are bit-identical;
// this avoids treating sub-micron key collisions as the same object.
inline bool tile_identity_equal(const Tile& a, const Tile& b) {
    if (a.geometry == b.geometry)
        return true;
    if (!a.exact_key || !b.exact_key || !a.geometry || !b.geometry)
        return false;
    const bool same_key = a.exact_key == b.exact_key || (a.exact_key->hash == b.exact_key->hash &&
                                                         a.exact_key->values == b.exact_key->values);
    return same_key && tile_poly_exactly_equal(a.poly(), b.poly());
}

inline uint64_t tile_pose_version(const Tile& tile) {
    if (tile.exact_key)
        return tile.exact_key->hash;
    uint64_t h = 1469598103934665603ULL;
    auto mix = [&](uint64_t v) {
        h = (h ^ v) * 1099511628211ULL;
    };
    mix(static_cast<uint64_t>(tile.type));
    mix(static_cast<uint64_t>(mm2um(tile.z)));
    mix(static_cast<uint64_t>(mm2um(tile.height)));
    mix(static_cast<uint64_t>(tile.profile_form_index));
    mix(static_cast<uint64_t>(llround(tile.profile_c * 1e12)));
    mix(static_cast<uint64_t>(llround(tile.profile_s * 1e12)));
    mix(static_cast<uint64_t>(mm2um(tile.profile_origin.x)));
    mix(static_cast<uint64_t>(mm2um(tile.profile_origin.y)));
    mix(static_cast<uint64_t>(mm2um(tile.lo.x)));
    mix(static_cast<uint64_t>(mm2um(tile.lo.y)));
    mix(static_cast<uint64_t>(mm2um(tile.hi.x)));
    mix(static_cast<uint64_t>(mm2um(tile.hi.y)));
    h ^= h >> 33;
    h *= 0xff51afd7ed558ccdULL;
    h ^= h >> 33;
    return h;
}
inline ContactEndpointId tile_contact_endpoint(const Tile& tile) {
    return ContactEndpointId{static_cast<uint16_t>(tile.type), tile_pose_version(tile)};
}

struct PreparedContactFaces {
    vector<ContactPrimitive> lateral;
    vector<size_t> lateral_ids;
    bool top_support;
};

struct Form {
    Poly poly;
    double height;
    vector<SideFace> fitted{};
    vector<cavity_filter::Window> local_cover{};
    cavity_shape::Dimensions cavity_dimensions{};
    optional<cavity_nofit::Pieces> nofit_pieces{};
    double nofit_inner_radius = 0;
    // Candidate-generation features in the same local frame as poly.  Null
    // means fall back to raw contour edges.
    shared_ptr<const ContourFeatureSet> contour_features{};
    bool covers_equivalent_flip = false;
    vector<Vec2> support_hull{}; // convex outer vertices for support-function clips
    optional<PreparedContactFaces> contact_faces{};
};
struct FeatureContactSet {
    vector<ContactPrimitive> primitives;
    size_t line_count = 0, arc_count = 0, circle_count = 0;
};
struct WorldTypedContact {
    ContactPrimitive primitive;
    double z = 0, top = 0;
    size_t target_uid = 0;
    Vec2 bounds_lo{}, bounds_hi{};
    size_t owner = std::numeric_limits<size_t>::max();
};
struct Surface : SideFace {
    double z, top;
    bool wall;
    optional<double> physical_wall_offset{};
    size_t owner = std::numeric_limits<size_t>::max();
};
using Layout = vector<Tile>;
inline vector<ContactEndpointId> layout_contact_endpoints(const Layout& layout) {
    vector<ContactEndpointId> endpoints;
    endpoints.reserve(layout.size());
    for (const auto& tile : layout)
        endpoints.push_back(tile_contact_endpoint(tile));
    sort(endpoints.begin(), endpoints.end(), contact_endpoint_less);
    endpoints.erase(unique(endpoints.begin(), endpoints.end()), endpoints.end());
    return endpoints;
}
inline bool contact_endpoint_in_sorted(const vector<ContactEndpointId>& endpoints,
                                       const ContactEndpointId& endpoint) {
    if (endpoint.type == numeric_limits<uint16_t>::max())
        return true;
    auto found = lower_bound(endpoints.begin(), endpoints.end(), endpoint, contact_endpoint_less);
    return found != endpoints.end() && *found == endpoint;
}

// ---------------------------------------------------------------------------
// Phase B: node-local clearance / free-interface index.
//
// The index is intentionally transient: it is rebuilt from a node's immutable
// exact contact graph for one candidate-generation batch and then destroyed.
// It never participates in node identity and it cannot physically delete or
// rewrite graph data.
// ---------------------------------------------------------------------------
