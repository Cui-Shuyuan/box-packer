#pragma once

// layout_keys.hpp - included inside the face_tiling namespace context.
// Canonical layout keys and rotation hashing.
struct Key {
    vector<SharedTileKey> tiles;
    uint64_t hash = 1469598103934665603ULL;
    void prepare_hash() {
        hash = 1469598103934665603ULL;
        for (const auto& tile : tiles)
            hash = (hash ^ tile->hash) * 1099511628211ULL;
        hash ^= hash >> 33;
        hash *= 0xff51afd7ed558ccdULL;
        hash ^= hash >> 33;
    }
    bool operator<(const Key& other) const {
        return lexicographical_compare(tiles.begin(), tiles.end(), other.tiles.begin(), other.tiles.end(),
                                       tile_key_less);
    }
    bool operator==(const Key& other) const {
        return hash == other.hash && tiles.size() == other.tiles.size() &&
               equal(tiles.begin(), tiles.end(), other.tiles.begin(), [](const auto& a, const auto& b) {
                   return a == b || (a->hash == b->hash && a->values == b->values);
               });
    }
};

inline TileKey tile_key(const Tile& tile, const Poly& shape) {
    TileKey key{static_cast<int64_t>(tile.type), mm2um(tile.z), mm2um(tile.height)};
    auto ring_key = [](const vector<Vec2>& ring) {
        vector<pair<int64_t, int64_t>> ordered;
        for (auto v : ring)
            ordered.emplace_back(mm2um(v.x), mm2um(v.y));
        const auto smallest = *min_element(ordered.begin(), ordered.end());
        vector<pair<int64_t, int64_t>> best;
        for (int reversed = 0; reversed < 2; ++reversed) {
            for (auto start = ordered.begin(); start != ordered.end(); ++start) {
                if (*start != smallest)
                    continue;
                vector<pair<int64_t, int64_t>> candidate(start, ordered.end());
                candidate.insert(candidate.end(), ordered.begin(), start);
                if (best.empty() || candidate < best)
                    best = move(candidate);
            }
            reverse(ordered.begin(), ordered.end());
        }
        return best;
    };
    for (auto [x, y] : ring_key(shape.outer)) {
        key.push_back(x);
        key.push_back(y);
    }
    vector<vector<pair<int64_t, int64_t>>> holes;
    for (const auto& hole : shape.holes)
        holes.push_back(ring_key(hole));
    sort(holes.begin(), holes.end());
    for (const auto& hole : holes) {
        key.push_back(numeric_limits<int64_t>::min());
        for (auto [x, y] : hole) {
            key.push_back(x);
            key.push_back(y);
        }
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
    uint64_t lo = 0, hi = 0;
    bool operator==(const TileTransformKey128& other) const {
        return lo == other.lo && hi == other.hi;
    }
};
struct TileTransformKey128Hash {
    size_t operator()(const TileTransformKey128& key) const {
        uint64_t x = key.lo ^ (key.hi + 0x9e3779b97f4a7c15ULL + (key.lo << 6) + (key.lo >> 2));
        x ^= x >> 33;
        x *= 0xff51afd7ed558ccdULL;
        x ^= x >> 33;
        return static_cast<size_t>(x);
    }
};

inline SharedTileKey cached_transformed_tile_key(const Tile& tile, double width, double depth, int transpose,
                                                 int mask) {
    uint64_t lo = 1469598103934665603ULL;
    uint64_t hi = 1099511628211ULL;
    auto mix = [&](uint64_t value, uint64_t salt) {
        lo ^= value + salt + (lo << 6) + (lo >> 2);
        lo *= 1099511628211ULL;
        lo ^= lo >> 29;
        hi ^= value + (salt * 0x9e3779b97f4a7c15ULL) + (hi << 7) + (hi >> 3);
        hi *= 0xc2b2ae3d27d4eb4fULL;
        hi ^= hi >> 31;
    };
    mix(static_cast<uint64_t>(tile.type), 1);
    mix(bit_cast<uint64_t>(tile.z), 2);
    mix(bit_cast<uint64_t>(tile.height), 3);
    mix(bit_cast<uint64_t>(width), 4);
    mix(bit_cast<uint64_t>(depth), 5);
    mix(static_cast<uint64_t>(transpose), 6);
    mix(static_cast<uint64_t>(mask), 7);
    const Poly& poly = tile.poly();
    mix(static_cast<uint64_t>(poly.outer.size()), 8);
    for (const auto& p : poly.outer) {
        mix(bit_cast<uint64_t>(p.x), 9);
        mix(bit_cast<uint64_t>(p.y), 10);
    }
    mix(static_cast<uint64_t>(poly.holes.size()), 11);
    for (const auto& hole : poly.holes) {
        mix(static_cast<uint64_t>(hole.size()), 12);
        for (const auto& p : hole) {
            mix(bit_cast<uint64_t>(p.x), 13);
            mix(bit_cast<uint64_t>(p.y), 14);
        }
    }
    const TileTransformKey128 cache_key{lo, hi};

    static mutex cache_mu;
    static unordered_map<TileTransformKey128, weak_ptr<const HashedTileKey>, TileTransformKey128Hash> cache;
    {
        lock_guard lock(cache_mu);
        auto found = cache.find(cache_key);
        if (found != cache.end()) {
            if (auto key = found->second.lock())
                return key;
            cache.erase(found);
        }
    }

    Poly shape = tile.poly();
    auto reflect = [&](Vec2& p) {
        if (transpose)
            swap(p.x, p.y);
        if (mask & 1)
            p.x = width - p.x;
        if (mask & 2)
            p.y = depth - p.y;
    };
    for (auto& p : shape.outer)
        reflect(p);
    for (auto& hole : shape.holes)
        for (auto& p : hole)
            reflect(p);
    auto computed = make_shared<const HashedTileKey>(tile_key(tile, shape));
    {
        lock_guard lock(cache_mu);
        if (auto found = cache.find(cache_key); found != cache.end())
            if (auto existing = found->second.lock())
                return existing;
        if (cache.size() > 2000000)
            cache.clear();
        cache.emplace(cache_key, computed);
    }
    return computed;
}

inline Key layout_key(const Layout& laid, double width, double depth, bool symmetries) {
    Key smallest;
    for (int transpose = 0; transpose <= (symmetries && width == depth); ++transpose) {
        for (int mask = 0; mask < (symmetries ? 4 : 1); ++mask) {
            Key candidate;
            for (const auto& t : laid) {
                if (!transpose && !mask && t.exact_key) {
                    candidate.tiles.push_back(t.exact_key);
                    continue;
                }
                if (auto cached = cached_transformed_tile_key(t, width, depth, transpose, mask))
                    candidate.tiles.push_back(move(cached));
                else {
                    Poly shape = t.poly();
                    auto reflect = [&](Vec2& p) {
                        if (transpose)
                            swap(p.x, p.y);
                        if (mask & 1)
                            p.x = width - p.x;
                        if (mask & 2)
                            p.y = depth - p.y;
                    };
                    for (auto& p : shape.outer)
                        reflect(p);
                    for (auto& hole : shape.holes)
                        for (auto& q : hole)
                            reflect(q);
                    candidate.tiles.push_back(make_shared<const HashedTileKey>(tile_key(t, shape)));
                }
            }
            sort(candidate.tiles.begin(), candidate.tiles.end(), tile_key_less);
            if (smallest.tiles.empty() || candidate < smallest)
                smallest = move(candidate);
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
    uint64_t first = 0, second = 0;
    bool operator<(const RotationCanonicalHash& other) const {
        return first != other.first ? first < other.first : second < other.second;
    }
    bool operator==(const RotationCanonicalHash& other) const {
        return first == other.first && second == other.second;
    }
};
inline RotationCanonicalHash canonical_rotation_layout_hash(const Layout& layout, double width,
                                                            double depth) {
    auto mix = [&](uint64_t& hash, uint64_t value) {
        hash ^= value + 0x9e3779b97f4a7c15ULL + (hash << 6) + (hash >> 2);
        hash *= 1099511628211ULL;
        hash ^= hash >> 29;
    };
    auto transform_for_rotation = [&](const Poly& in, int quarter_turns) {
        if (quarter_turns == 0)
            return in;
        const Vec2 center{width * .5, depth * .5};
        if (quarter_turns == 1)
            return rotate_poly_about(in, center, 0., 1.);
        if (quarter_turns == 2)
            return rotate_poly_about(in, center, -1., 0.);
        return rotate_poly_about(in, center, 0., -1.);
    };
    const bool square = fabs(width - depth) <= geometric_epsilon;
    const int rotation_count = square ? 4 : 2;
    RotationCanonicalHash best{numeric_limits<uint64_t>::max(), numeric_limits<uint64_t>::max()};
    for (int rotation = 0; rotation < rotation_count; ++rotation) {
        const int quarter_turns = rotation == 0 ? 0 : (square ? rotation : 2);
        vector<TileKey> keys;
        keys.reserve(layout.size());
        for (const auto& tile : layout) {
            Poly shape = transform_for_rotation(tile.poly(), quarter_turns);
            keys.push_back(tile_key(tile, shape));
        }
        sort(keys.begin(), keys.end());
        RotationCanonicalHash candidate{1469598103934665603ULL, 1099511628211ULL};
        for (const auto& key : keys) {
            mix(candidate.first, static_cast<uint64_t>(key.size()));
            for (int64_t value : key)
                mix(candidate.first, static_cast<uint64_t>(value));
            mix(candidate.first, 0xd6e8feb86659fd93ULL);
            mix(candidate.second, static_cast<uint64_t>(key.size()));
            for (int64_t value : key)
                mix(candidate.second, static_cast<uint64_t>(value) ^ 0xa5a5a5a5a5a5a5a5ULL);
            mix(candidate.second, 0x94d049bb133111ebULL);
        }
        if (candidate < best)
            best = candidate;
    }
    return best;
}

// Footprint comes first, with a penalty for narrow shapes. Volume also
// accounts for the vertical space needed by similarly sized footprints.
