#pragma once

// cavity_memo.hpp - included inside the face_tiling namespace context.
// Cavity memoization and prepared-yaw workspaces.
struct CavityMemo {
    using Pose = tuple<size_t, size_t, double, double, double>;
    using Slice = pair<unsigned, vector<pair<shared_ptr<const Poly>, unsigned>>>;
    using Yaw = tuple<size_t, size_t, size_t, double, double, bool>;
    using CoverKey = array<uint64_t, 4>;
    static constexpr size_t moving_cover_capacity = 8192;
    Layout prefix;
    map<Pose, cavity_filter::FreeTranslations> domains;
    map<Slice, size_t> slice_ids;
    set<Yaw> empty_yaws;
    vector<optional<pair<CoverKey, vector<cavity_filter::Window>>>> moving_covers;
    CavityStats stats;

    template <class Calculate>
    const vector<cavity_filter::Window>& moving_cover(size_t type, size_t form, double c, double s,
                                                      Calculate calculate, WorkerProfile* profile) {
        ProfileScope cache(profile, ProfilePhase::cavity_moving_cover_cache);
        // These rectangles are local to the rotated form and independent of placement height and layout.
        const CoverKey key{type, form, bit_cast<uint64_t>(c), bit_cast<uint64_t>(s)};
        uint64_t hash = 1469598103934665603ULL;
        for (uint64_t value : key)
            hash = (hash ^ value) * 1099511628211ULL;
        if (moving_covers.empty())
            moving_covers.resize(moving_cover_capacity);
        auto& slot = moving_covers[(hash ^ (hash >> 32) ^ (hash >> 16)) % moving_cover_capacity];
        if (slot && slot->first == key) {
            ++stats.moving_cover_cache_hits;
        } else {
            ++stats.moving_cover_cache_misses;
            slot.emplace(key, calculate());
        }
        return slot->second;
    }

    void bind(const Layout& layout) {
        const size_t shared_size = layout.empty() ? 0 : layout.size() - 1;
        const auto end = layout.begin() + static_cast<ptrdiff_t>(shared_size);
        if (prefix.size() == shared_size &&
            equal(prefix.begin(), prefix.end(), layout.begin(), [](const Tile& a, const Tile& b) {
                return tile_identity_equal(a, b) && a.z == b.z && a.height == b.height;
            }))
            return;
        prefix.assign(layout.begin(), end);
        domains.clear();
    }

    void limit_empty_cache() {
        if (slice_ids.size() < 2048 && empty_yaws.size() < 65536)
            return;
        slice_ids.clear();
        empty_yaws.clear();
    }

    optional<size_t> slice_id(Slice slice) {
        const auto found = slice_ids.find(slice);
        if (found != slice_ids.end())
            return found->second;
        if (slice_ids.size() >= 2048)
            return nullopt;
        return slice_ids.emplace(move(slice), slice_ids.size()).first->second;
    }
};

inline bool tile_key_less(const SharedTileKey& a, const SharedTileKey& b);
struct Match {
    size_t moving, target;
    cavity_filter::Window window{};
    uint64_t cavity_cells = 0;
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
    map<pair<double, double>, bool> checked_origins;
};
