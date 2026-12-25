// Cavity localization with a thread-local, bounded, collision-safe two-level
// cache.  This is a formal module: it does not depend on the layout gate, its
// statistics object, or its logging globals.  Diagnostics are delivered via an
// optional callback, and all cache state is reported through snapshots.
//
// This header is included after the face_tiling namespace has been fully
// defined (at the end of face_tiling.hpp), so all geometry types are available
// while the module itself remains outside the gate/benchmark namespace.
#pragma once

#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "core/bounded_lru_cache.hpp"

namespace face_tiling::localization {

using packing_tools::BoundedLruCache;
using GeometryCacheKey = std::string;

struct AxisBox {
    double lo_x, hi_x, lo_y, hi_y;
};

// The geometry cache owns every byte needed to redo line filtering without
// repeating octagon inflation and conservative free-space erosion.
struct CavityLocalizationPreparation {
    bool complete = false;
    cavity_nofit::InscribedDisk inscribed{};
    double inscribed_radius = 0;
    std::size_t eroded_cells = 0;
    Vec2 center_local{};
    double center_radius = 0;
    AxisBox center_bbox{};
    bool has_center_bbox = false;
    std::vector<AxisBox> cell_boxes;
    cavity_nofit::Pieces eroded_free_cells;
};

struct LineLocalizationResult {
    std::vector<cavity_nofit::Line> lines;
    bool used = false;
    std::size_t eroded_cells = 0;
    double inscribed_radius = 0;
    Vec2 center_local{};
    double center_radius = 0;
    AxisBox center_bbox{};
    bool has_center_bbox = false;
};

struct CacheOptions {
    // The cache is enabled unless an explicit caller option says otherwise.
    // The capacity fields document/report the fixed module capacities used by
    // the thread-local two-level caches.  GateOptions only selects enabled or
    // disabled; it does not reconfigure capacities.
    bool enabled = true;
    std::size_t geometry_max_entries = 16;
    std::size_t geometry_max_bytes = 24u * 1024u * 1024u;
    std::size_t full_line_max_entries = 8;
    std::size_t full_line_max_bytes = 32u * 1024u * 1024u;
};

inline CacheOptions default_cache_options() {
    return {};
}

// Cache algorithm version is part of the exact geometry key.
inline constexpr std::uint32_t cavity_localization_cache_algorithm_version = 2;

inline void cache_append_u8(std::string& out, std::uint8_t value) {
    out.push_back(static_cast<char>(value));
}

inline void cache_append_u64(std::string& out, std::uint64_t value) {
    out.append(reinterpret_cast<const char*>(&value), sizeof(value));
}

inline void cache_append_f64(std::string& out, double value) {
    cache_append_u64(out, std::bit_cast<std::uint64_t>(value));
}

inline void cache_append_geometry(std::string& key, const cavity_nofit::Pieces& pieces) {
    cache_append_u64(key, static_cast<std::uint64_t>(pieces.size()));
    for (const auto& piece : pieces) {
        cache_append_u64(key, static_cast<std::uint64_t>(piece.size()));
        for (Vec2 point : piece) {
            cache_append_f64(key, point.x);
            cache_append_f64(key, point.y);
        }
    }
}

// Encode the complete ordered geometry.  Hashes are never used for equality;
// this byte string is compared exactly by std::string's equality operator.
inline GeometryCacheKey make_cavity_geometry_cache_key(const cavity_nofit::Pieces& solids,
                                                       const cavity_nofit::Pieces& moving,
                                                       cavity_filter::Window room) {
    GeometryCacheKey key;
    std::size_t point_count = 0;
    for (const auto& piece : solids)
        point_count += piece.size();
    for (const auto& piece : moving)
        point_count += piece.size();
    key.reserve(128 + point_count * 16);
    cache_append_u64(key, cavity_localization_cache_algorithm_version);
    cache_append_f64(key, cavity_filter::margin);
    cache_append_f64(key, room.lo.x);
    cache_append_f64(key, room.lo.y);
    cache_append_f64(key, room.hi.x);
    cache_append_f64(key, room.hi.y);
    // The localizer's erosion uses the solids in this exact order, so the key
    // preserves input order rather than canonicalising piece order.
    cache_append_geometry(key, moving);
    cache_append_geometry(key, solids);
    return key;
}

inline GeometryCacheKey make_sorted_cavity_geometry_key(const cavity_nofit::Pieces& solids,
                                                        const cavity_nofit::Pieces& moving,
                                                        cavity_filter::Window room) {
    auto piece_records = [](const cavity_nofit::Pieces& pieces) {
        std::vector<std::string> records;
        records.reserve(pieces.size());
        for (const auto& piece : pieces) {
            std::string record;
            cache_append_geometry(record, cavity_nofit::Pieces{piece});
            records.push_back(std::move(record));
        }
        std::sort(records.begin(), records.end());
        return records;
    };
    auto moving_records = piece_records(moving);
    auto solid_records = piece_records(solids);
    GeometryCacheKey key;
    cache_append_u64(key, cavity_localization_cache_algorithm_version);
    cache_append_f64(key, cavity_filter::margin);
    cache_append_f64(key, room.lo.x);
    cache_append_f64(key, room.lo.y);
    cache_append_f64(key, room.hi.x);
    cache_append_f64(key, room.hi.y);
    cache_append_u64(key, moving_records.size());
    for (const auto& record : moving_records) {
        cache_append_u64(key, record.size());
        key.append(record);
    }
    cache_append_u64(key, solid_records.size());
    for (const auto& record : solid_records) {
        cache_append_u64(key, record.size());
        key.append(record);
    }
    return key;
}

inline bool same_f64_bits(double a, double b) {
    return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b);
}

inline bool same_line_exact(const cavity_nofit::Line& a, const cavity_nofit::Line& b) {
    return same_f64_bits(a.normal.x, b.normal.x) && same_f64_bits(a.normal.y, b.normal.y) &&
           same_f64_bits(a.point.x, b.point.x) && same_f64_bits(a.point.y, b.point.y) &&
           same_f64_bits(a.base, b.base) && a.rotating == b.rotating && a.kind == b.kind &&
           a.domain_state == b.domain_state && same_f64_bits(a.domain_begin, b.domain_begin) &&
           same_f64_bits(a.domain_length, b.domain_length) && a.has_feature == b.has_feature &&
           a.feature_is_segment == b.feature_is_segment && same_f64_bits(a.feature_a.x, b.feature_a.x) &&
           same_f64_bits(a.feature_a.y, b.feature_a.y) && same_f64_bits(a.feature_b.x, b.feature_b.x) &&
           same_f64_bits(a.feature_b.y, b.feature_b.y) && a.has_moving_feature == b.has_moving_feature &&
           a.moving_feature_is_segment == b.moving_feature_is_segment &&
           same_f64_bits(a.moving_feature_a.x, b.moving_feature_a.x) &&
           same_f64_bits(a.moving_feature_a.y, b.moving_feature_a.y) &&
           same_f64_bits(a.moving_feature_b.x, b.moving_feature_b.x) &&
           same_f64_bits(a.moving_feature_b.y, b.moving_feature_b.y);
}

inline bool same_lines_exact(const std::vector<cavity_nofit::Line>& a,
                             const std::vector<cavity_nofit::Line>& b) {
    if (a.size() != b.size())
        return false;
    for (std::size_t i = 0; i < a.size(); ++i)
        if (!same_line_exact(a[i], b[i]))
            return false;
    return true;
}

inline std::uint64_t cache_mix64(std::uint64_t value) {
    value += 0x9e3779b97f4a7c15ull;
    value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ull;
    value = (value ^ (value >> 27)) * 0x94d049bb133111ebull;
    return value ^ (value >> 31);
}

inline void cache_hash_combine(std::uint64_t& hash, std::uint64_t value) {
    hash ^= cache_mix64(value + 0x9e3779b97f4a7c15ull + (hash << 6) + (hash >> 2));
}

inline std::uint64_t cache_lines_hash(const std::vector<cavity_nofit::Line>& lines) {
    std::uint64_t hash = 0x243f6a8885a308d3ull;
    cache_hash_combine(hash, static_cast<std::uint64_t>(lines.size()));
    for (const auto& line : lines) {
        cache_hash_combine(hash, std::bit_cast<std::uint64_t>(line.normal.x));
        cache_hash_combine(hash, std::bit_cast<std::uint64_t>(line.normal.y));
        cache_hash_combine(hash, std::bit_cast<std::uint64_t>(line.point.x));
        cache_hash_combine(hash, std::bit_cast<std::uint64_t>(line.point.y));
        cache_hash_combine(hash, std::bit_cast<std::uint64_t>(line.base));
        cache_hash_combine(hash, line.rotating ? 1u : 0u);
        cache_hash_combine(hash, static_cast<std::uint8_t>(line.kind));
        cache_hash_combine(hash, static_cast<std::uint8_t>(line.domain_state));
        cache_hash_combine(hash, std::bit_cast<std::uint64_t>(line.domain_begin));
        cache_hash_combine(hash, std::bit_cast<std::uint64_t>(line.domain_length));
        cache_hash_combine(hash, line.has_feature ? 1u : 0u);
        cache_hash_combine(hash, line.feature_is_segment ? 1u : 0u);
        cache_hash_combine(hash, std::bit_cast<std::uint64_t>(line.feature_a.x));
        cache_hash_combine(hash, std::bit_cast<std::uint64_t>(line.feature_a.y));
        cache_hash_combine(hash, std::bit_cast<std::uint64_t>(line.feature_b.x));
        cache_hash_combine(hash, std::bit_cast<std::uint64_t>(line.feature_b.y));
        cache_hash_combine(hash, line.has_moving_feature ? 1u : 0u);
        cache_hash_combine(hash, line.moving_feature_is_segment ? 1u : 0u);
        cache_hash_combine(hash, std::bit_cast<std::uint64_t>(line.moving_feature_a.x));
        cache_hash_combine(hash, std::bit_cast<std::uint64_t>(line.moving_feature_a.y));
        cache_hash_combine(hash, std::bit_cast<std::uint64_t>(line.moving_feature_b.x));
        cache_hash_combine(hash, std::bit_cast<std::uint64_t>(line.moving_feature_b.y));
    }
    return hash;
}

// Full-line cache stores an owning key: geometry key plus the complete ordered
// support-line sequence.  A lookup probe refers to the caller's live objects;
// equality below always compares all fields, never just the hash.
struct FullLineCacheKey {
    GeometryCacheKey geometry_key;
    std::vector<cavity_nofit::Line> source_lines;
};

struct FullLineCacheLookupKey {
    const GeometryCacheKey& geometry_key;
    const std::vector<cavity_nofit::Line>& source_lines;
};

struct FullLineCacheHash {
    using is_transparent = void;
    std::uint64_t operator()(const FullLineCacheKey& key) const {
        std::uint64_t hash = std::hash<GeometryCacheKey>{}(key.geometry_key);
        cache_hash_combine(hash, cache_lines_hash(key.source_lines));
        return hash;
    }
    std::uint64_t operator()(const FullLineCacheLookupKey& key) const {
        std::uint64_t hash = std::hash<GeometryCacheKey>{}(key.geometry_key);
        cache_hash_combine(hash, cache_lines_hash(key.source_lines));
        return hash;
    }
};

inline bool same_full_line_key(const FullLineCacheKey& a, const FullLineCacheKey& b) {
    return a.geometry_key == b.geometry_key && same_lines_exact(a.source_lines, b.source_lines);
}

inline bool same_full_line_key(const FullLineCacheKey& a, const FullLineCacheLookupKey& b) {
    return a.geometry_key == b.geometry_key && same_lines_exact(a.source_lines, b.source_lines);
}

struct FullLineCacheEqual {
    using is_transparent = void;
    bool operator()(const FullLineCacheKey& a, const FullLineCacheKey& b) const {
        return same_full_line_key(a, b);
    }
    bool operator()(const FullLineCacheKey& a, const FullLineCacheLookupKey& b) const {
        return same_full_line_key(a, b);
    }
};

// Payload policies reproduce the previous cache accounting exactly.  The
// generic LRU adds sizeof(Entry) to each estimate.
struct GeometryCachePayloadBytes {
    static std::size_t bytes(const GeometryCacheKey& key, const CavityLocalizationPreparation& value) {
        std::size_t bytes = key.size() + sizeof(CavityLocalizationPreparation);
        for (const auto& cell : value.eroded_free_cells)
            bytes += sizeof(cavity_nofit::Polygon) + cell.capacity() * sizeof(Vec2);
        bytes += value.cell_boxes.capacity() * sizeof(AxisBox);
        return bytes;
    }
};

struct FullLineCachePayloadBytes {
    static std::size_t bytes(const FullLineCacheKey& key, const LineLocalizationResult& value) {
        return key.geometry_key.size() + key.source_lines.capacity() * sizeof(cavity_nofit::Line) +
               sizeof(LineLocalizationResult) + value.lines.capacity() * sizeof(cavity_nofit::Line);
    }
};

using GeometryLru =
    BoundedLruCache<GeometryCacheKey, CavityLocalizationPreparation, std::hash<GeometryCacheKey>,
                    std::equal_to<GeometryCacheKey>, GeometryCachePayloadBytes>;
using FullLineLru = BoundedLruCache<FullLineCacheKey, LineLocalizationResult, FullLineCacheHash,
                                    FullLineCacheEqual, FullLineCachePayloadBytes>;

struct LocalizationCacheStats {
    std::uint64_t hits = 0, misses = 0, bypasses = 0, geometry_hits = 0, full_hits = 0;
    double lookup_ms = 0, compute_ms = 0, store_ms = 0, localization_ms = 0;
};

struct LocalizationCacheSnapshot {
    std::uint64_t hits = 0, misses = 0, bypasses = 0, geometry_hits = 0, full_hits = 0;
    std::uint64_t geometry_inserts = 0, geometry_evictions = 0;
    std::uint64_t line_inserts = 0, line_evictions = 0;
    double lookup_ms = 0, compute_ms = 0, store_ms = 0, localization_ms = 0;
    std::size_t geometry_entries = 0, geometry_bytes = 0;
    std::size_t line_entries = 0, line_bytes = 0;
    std::size_t entries = 0, bytes = 0;
};

namespace detail {
inline constexpr std::size_t geometry_cache_max_entries = 16;
inline constexpr std::size_t geometry_cache_max_bytes = 24u * 1024u * 1024u;
inline constexpr std::size_t full_line_cache_max_entries = 8;
inline constexpr std::size_t full_line_cache_max_bytes = 32u * 1024u * 1024u;

// Function-local initialization avoids duplicate TLS initializers on MinGW.
inline GeometryLru& geometry_cache() {
    static thread_local GeometryLru cache(geometry_cache_max_entries, geometry_cache_max_bytes);
    return cache;
}
inline FullLineLru& full_line_cache() {
    static thread_local FullLineLru cache(full_line_cache_max_entries, full_line_cache_max_bytes);
    return cache;
}
inline thread_local LocalizationCacheStats g_cavity_localization_cache_stats;

inline double elapsed_ms(std::chrono::steady_clock::time_point start) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

inline void record_hit(double lookup_ms, double compute_ms, double store_ms, double localization_ms,
                       bool full_hit) {
    ++g_cavity_localization_cache_stats.hits;
    ++g_cavity_localization_cache_stats.geometry_hits;
    if (full_hit)
        ++g_cavity_localization_cache_stats.full_hits;
    g_cavity_localization_cache_stats.lookup_ms += lookup_ms;
    g_cavity_localization_cache_stats.compute_ms += compute_ms;
    g_cavity_localization_cache_stats.store_ms += store_ms;
    g_cavity_localization_cache_stats.localization_ms += localization_ms;
}

inline void record_miss(double lookup_ms, double compute_ms, double store_ms, double localization_ms) {
    ++g_cavity_localization_cache_stats.misses;
    g_cavity_localization_cache_stats.lookup_ms += lookup_ms;
    g_cavity_localization_cache_stats.compute_ms += compute_ms;
    g_cavity_localization_cache_stats.store_ms += store_ms;
    g_cavity_localization_cache_stats.localization_ms += localization_ms;
}

inline void record_bypass(double compute_ms, double localization_ms) {
    ++g_cavity_localization_cache_stats.bypasses;
    g_cavity_localization_cache_stats.compute_ms += compute_ms;
    g_cavity_localization_cache_stats.localization_ms += localization_ms;
}
} // namespace detail

inline LocalizationCacheSnapshot cavity_localization_cache_snapshot() {
    const auto geometry = detail::geometry_cache().snapshot();
    const auto lines = detail::full_line_cache().snapshot();
    LocalizationCacheSnapshot value;
    value.hits = detail::g_cavity_localization_cache_stats.hits;
    value.misses = detail::g_cavity_localization_cache_stats.misses;
    value.bypasses = detail::g_cavity_localization_cache_stats.bypasses;
    value.geometry_hits = detail::g_cavity_localization_cache_stats.geometry_hits;
    value.full_hits = detail::g_cavity_localization_cache_stats.full_hits;
    value.geometry_inserts = geometry.inserts;
    value.geometry_evictions = geometry.evictions;
    value.line_inserts = lines.inserts;
    value.line_evictions = lines.evictions;
    value.lookup_ms = detail::g_cavity_localization_cache_stats.lookup_ms;
    value.compute_ms = detail::g_cavity_localization_cache_stats.compute_ms;
    value.store_ms = detail::g_cavity_localization_cache_stats.store_ms;
    value.localization_ms = detail::g_cavity_localization_cache_stats.localization_ms;
    value.geometry_entries = geometry.entries;
    value.geometry_bytes = geometry.bytes;
    value.line_entries = lines.entries;
    value.line_bytes = lines.bytes;
    value.entries = value.geometry_entries + value.line_entries;
    value.bytes = value.geometry_bytes + value.line_bytes;
    return value;
}

inline void cavity_localization_cache_clear() {
    detail::geometry_cache().clear();
    detail::full_line_cache().clear();
    detail::g_cavity_localization_cache_stats = LocalizationCacheStats{};
}

// Restrict support lines to those that can possibly contact the moving part
// when its inscribed-disk centre lies in the conservatively eroded free space.
// The returned set is a superset of every support line that can participate in
// a valid pose. If the test is inconclusive or gives no useful reduction, the
// original line set is returned.
inline CavityLocalizationPreparation prepare_cavity_localization(const cavity_nofit::Pieces& solids,
                                                                 const cavity_nofit::Pieces& moving,
                                                                 cavity_filter::Window room,
                                                                 cavity_nofit::Budget& budget) {
    CavityLocalizationPreparation result;
    if (solids.empty() || moving.empty())
        return result;
    const auto inscribed = cavity_nofit::moving_inscribed_disk(moving);
    result.inscribed = inscribed;
    result.inscribed_radius = inscribed.radius;
    if (!(inscribed.radius > 0))
        return result;

    const double radius = inscribed.radius;
    const double diagonal = radius * std::sqrt(.5);
    const cavity_nofit::Polygon octagon{{radius, 0},           {diagonal, diagonal}, {0, radius},
                                        {-diagonal, diagonal}, {-radius, 0},         {-diagonal, -diagonal},
                                        {0, -radius},          {diagonal, -diagonal}};
    cavity_nofit::Pieces inflated;
    inflated.reserve(solids.size());
    for (const auto& solid : solids) {
        cavity_nofit::Polygon sums;
        sums.reserve(solid.size() * octagon.size());
        for (Vec2 a : solid)
            for (Vec2 b : octagon)
                sums.push_back({a.x + b.x, a.y + b.y});
        auto hull = cavity_shape::convex_hull(sums);
        if (hull.size() >= 3)
            inflated.push_back(std::move(hull));
    }
    cavity_nofit::Budget local_budget = budget;
    auto eroded = cavity_nofit::free_space(room, inflated, 2 * cavity_filter::margin, &local_budget);
    if (!eroded || eroded->empty())
        return result;
    result.eroded_cells = eroded->size();

    double center_radius = 0;
    for (const auto& piece : moving)
        for (Vec2 point : piece)
            center_radius =
                std::max(center_radius, std::sqrt(dot2(point - inscribed.center, point - inscribed.center)));
    result.cell_boxes.reserve(eroded->size());
    for (const auto& cell : *eroded) {
        AxisBox box{cell.front().x, cell.front().x, cell.front().y, cell.front().y};
        for (Vec2 point : cell) {
            box.lo_x = std::min(box.lo_x, point.x);
            box.hi_x = std::max(box.hi_x, point.x);
            box.lo_y = std::min(box.lo_y, point.y);
            box.hi_y = std::max(box.hi_y, point.y);
        }
        result.cell_boxes.push_back(box);
    }
    result.center_local = inscribed.center;
    result.center_radius = center_radius;
    result.center_bbox = result.cell_boxes.front();
    for (const auto& box : result.cell_boxes) {
        result.center_bbox.lo_x = std::min(result.center_bbox.lo_x, box.lo_x);
        result.center_bbox.hi_x = std::max(result.center_bbox.hi_x, box.hi_x);
        result.center_bbox.lo_y = std::min(result.center_bbox.lo_y, box.lo_y);
        result.center_bbox.hi_y = std::max(result.center_bbox.hi_y, box.hi_y);
    }
    result.has_center_bbox = true;
    result.eroded_free_cells = std::move(*eroded);
    result.complete = true;
    return result;
}

// This deliberately uses the localization path's established 1e-9 AxisBox
// tolerance.  It must not be replaced with cavity_nofit::boxes_intersect(1e-6).
inline bool localization_axis_boxes_intersect(const AxisBox& a, const AxisBox& b) {
    return std::max(a.lo_x, b.lo_x) <= std::min(a.hi_x, b.hi_x) + 1e-9 &&
           std::max(a.lo_y, b.lo_y) <= std::min(a.hi_y, b.hi_y) + 1e-9;
}

inline LineLocalizationResult
filter_support_lines_by_cavity(const std::vector<cavity_nofit::Line>& all_lines,
                               const CavityLocalizationPreparation& preparation) {
    LineLocalizationResult result;
    result.lines = all_lines;
    result.inscribed_radius = preparation.inscribed_radius;
    if (!preparation.complete)
        return result;
    result.eroded_cells = preparation.eroded_cells;
    result.center_local = preparation.center_local;
    result.center_radius = preparation.center_radius;
    result.center_bbox = preparation.center_bbox;
    result.has_center_bbox = preparation.has_center_bbox;
    std::vector<cavity_nofit::Line> localized;
    localized.reserve(all_lines.size());
    for (const auto& line : all_lines) {
        bool keep = line.kind == cavity_nofit::LineKind::wall ||
                    line.kind == cavity_nofit::LineKind::unknown || !line.has_feature;
        if (!keep) {
            Vec2 source_a{}, source_b{};
            if (line.kind == cavity_nofit::LineKind::obstacle_rotating) {
                source_a = source_b = line.point;
            } else {
                source_a = line.feature_a;
                source_b = line.feature_b;
            }
            const AxisBox source_box{std::min(source_a.x, source_b.x) - preparation.center_radius,
                                     std::max(source_a.x, source_b.x) + preparation.center_radius,
                                     std::min(source_a.y, source_b.y) - preparation.center_radius,
                                     std::max(source_a.y, source_b.y) + preparation.center_radius};
            for (const auto& cell_box : preparation.cell_boxes) {
                if (localization_axis_boxes_intersect(source_box, cell_box)) {
                    keep = true;
                    break;
                }
            }
        }
        if (keep)
            localized.push_back(line);
    }
    if (localized.size() < 3 || localized.size() >= all_lines.size())
        return result;
    result.lines = std::move(localized);
    result.used = true;
    return result;
}

struct LocalizationDiagnostics {
    // Optional gate/debug adapter callback.  The localization module never
    // reads gate globals or writes logs itself.
    using GeometryDigestCallback = void (*)(std::uint64_t, std::uint64_t, std::size_t, std::size_t);
    GeometryDigestCallback on_geometry_key = nullptr;
};

inline LineLocalizationResult localize_support_lines_by_inscribed_cavity(
    const std::vector<cavity_nofit::Line>& all_lines, const cavity_nofit::Pieces& solids,
    const cavity_nofit::Pieces& moving, cavity_filter::Window room, cavity_nofit::Budget& budget,
    const LocalizationDiagnostics* diagnostics = nullptr, const CacheOptions* cache_options = nullptr) {
    const auto call_start = std::chrono::steady_clock::now();
    auto compute_without_cache = [&] {
        if (all_lines.empty()) {
            LineLocalizationResult result;
            result.lines = all_lines;
            detail::record_bypass(0, detail::elapsed_ms(call_start));
            return result;
        }
        const auto compute_start = std::chrono::steady_clock::now();
        const auto preparation = prepare_cavity_localization(solids, moving, room, budget);
        auto result = filter_support_lines_by_cavity(all_lines, preparation);
        const double compute_ms = detail::elapsed_ms(compute_start);
        detail::record_bypass(compute_ms, detail::elapsed_ms(call_start));
        return result;
    };
    // A null options pointer means the module default (enabled).  An explicit
    // disabled option follows the same complete-computation path as the cache
    // bypass cases and is counted as a bypass.
    const bool cache_enabled = !cache_options || cache_options->enabled;
    if (!cache_enabled || budget.expired() || all_lines.empty() || solids.empty() || moving.empty())
        return compute_without_cache();

    GeometryCacheKey geometry_key;
    std::optional<CavityLocalizationPreparation> preparation;
    double lookup_ms = 0;
    try {
        const auto lookup_start = std::chrono::steady_clock::now();
        geometry_key = make_cavity_geometry_cache_key(solids, moving, room);
        if (diagnostics && diagnostics->on_geometry_key) {
            const auto sorted_key = make_sorted_cavity_geometry_key(solids, moving, room);
            diagnostics->on_geometry_key(std::hash<GeometryCacheKey>{}(geometry_key),
                                         std::hash<GeometryCacheKey>{}(sorted_key), solids.size(),
                                         moving.size());
        }
        preparation = detail::geometry_cache().get(geometry_key);
        lookup_ms = detail::elapsed_ms(lookup_start);
    } catch (...) {
        // Cache key construction/lookup failure falls back to the complete
        // existing localization path.  It never changes the geometry result.
        return compute_without_cache();
    }
    if (budget.expired())
        return compute_without_cache();

    if (preparation) {
        // Expensive erosion geometry hit.  Try the full-line cache first;
        // otherwise repeat only the cheap deterministic line filter.
        std::optional<LineLocalizationResult> full_line_result;
        try {
            const auto full_lookup_start = std::chrono::steady_clock::now();
            const FullLineCacheLookupKey lookup_key{geometry_key, all_lines};
            full_line_result = detail::full_line_cache().get(lookup_key);
            lookup_ms += detail::elapsed_ms(full_lookup_start);
        } catch (...) {
            full_line_result.reset();
        }
        if (full_line_result) {
            detail::record_hit(lookup_ms, 0, 0, detail::elapsed_ms(call_start), true);
            return std::move(*full_line_result);
        }

        const auto filter_start = std::chrono::steady_clock::now();
        auto result = filter_support_lines_by_cavity(all_lines, *preparation);
        const double filter_ms = detail::elapsed_ms(filter_start);
        double store_ms = 0;
        if (result.used && !budget.expired()) {
            const auto store_start = std::chrono::steady_clock::now();
            try {
                detail::full_line_cache().put(FullLineCacheKey{geometry_key, all_lines}, result);
            } catch (...) {
                // Cache insertion is best-effort and never changes the result.
            }
            store_ms = detail::elapsed_ms(store_start);
        }
        detail::record_hit(lookup_ms, filter_ms, store_ms, detail::elapsed_ms(call_start), false);
        return result;
    }

    // Geometry cache miss: run the complete localization computation once.
    // Only a fully successful, non-expired localization is inserted.
    const auto compute_start = std::chrono::steady_clock::now();
    auto computed_preparation = prepare_cavity_localization(solids, moving, room, budget);
    auto result = filter_support_lines_by_cavity(all_lines, computed_preparation);
    const double compute_ms = detail::elapsed_ms(compute_start);
    double store_ms = 0;
    const bool cacheable = result.used && !budget.expired();
    if (cacheable) {
        const auto store_start = std::chrono::steady_clock::now();
        try {
            detail::full_line_cache().put(FullLineCacheKey{geometry_key, all_lines}, result);
            detail::geometry_cache().put(std::move(geometry_key), std::move(computed_preparation));
        } catch (...) {
            // Cache insertion is best-effort and never changes the result.
        }
        store_ms = detail::elapsed_ms(store_start);
    }
    detail::record_miss(lookup_ms, compute_ms, store_ms, detail::elapsed_ms(call_start));
    return result;
}

} // namespace face_tiling::localization

namespace face_tiling::cavity_nofit {
// The single production adapter for exact-prune support-line localization.
// Geometry, erosion, line filtering, exact keys and cache behavior all live in
// face_tiling::localization above; this wrapper only maps the result back into
// the mutable production line vector and records Budget accounting.
inline bool localize_support_lines_for_exact_prune(std::vector<Line>& lines, const Pieces& solids,
                                                   const Pieces& moving, cavity_filter::Window room,
                                                   Budget& budget) {
    if (!budget.line_localization_enabled)
        return false;
    ++budget.line_localization_calls;
    face_tiling::localization::CacheOptions cache_options;
    cache_options.enabled = budget.line_localization_cache_enabled;
    auto localized = face_tiling::localization::localize_support_lines_by_inscribed_cavity(
        lines, solids, moving, room, budget, nullptr, &cache_options);
    if (localized.used) {
        lines = std::move(localized.lines);
        ++budget.line_localization_used;
        return true;
    }
    // Failures, empty erosions, no useful reduction and expired budgets all
    // keep the complete screened line set unchanged.
    ++budget.line_localization_fallback;
    return false;
}

// Conservative source-solid pre-screen for obstacle support-line generation.
// The caller supplies the center-free cells that excludes_core() already
// computed for this z projection. Those cells are a conservative superset of
// every legal inscribed-centre position. If a solid AABB expanded by
// center_radius misses every center-cell AABB, that solid cannot touch the
// moving part in a legal pose, so its obstacle support lines can be skipped.
//
// This function never reruns octagon inflation or free-space erosion and never
// touches the localization cache. It only builds a keep mask. Any missing or
// incomplete center domain, invalid radius, expired budget, allocation failure,
// or lack of a useful reduction falls back to the complete solid set. Exact
// at_angle()/critical_events() inputs are not affected by the mask.
inline SourceSolidScreenResult screen_source_solids_for_exact_prune(const Pieces& solids,
                                                                    const Pieces& moving,
                                                                    const Pieces* center_free_cells,
                                                                    Budget& budget) {
    SourceSolidScreenResult result;
    result.solids_before = solids.size();
    result.solids_after = solids.size();
    result.keep.assign(solids.size(), 1);
    if (!budget.source_prescreen_enabled) {
        ++budget.source_prescreen_fallback_disabled;
        return result;
    }

    ++budget.source_prescreen_calls;
    auto fallback = [&](size_t& reason) {
        result.used = false;
        result.keep.assign(solids.size(), 1);
        result.solids_after = solids.size();
        ++budget.source_prescreen_fallback;
        ++reason;
        budget.source_solids_before += result.solids_before;
        budget.source_solids_after += result.solids_after;
        return result;
    };
    if (budget.expired())
        return fallback(budget.source_prescreen_fallback_budget_expired);
    if (!center_free_cells || center_free_cells->empty())
        return fallback(budget.source_prescreen_fallback_no_center_domain);
    if (solids.empty() || moving.empty())
        return fallback(budget.source_prescreen_fallback_no_reduction);

    try {
        const auto inscribed = moving_inscribed_disk(moving);
        if (!(inscribed.radius > 0))
            return fallback(budget.source_prescreen_fallback_radius_invalid);

        double center_radius = 0;
        for (const auto& piece : moving)
            for (Vec2 point : piece)
                center_radius = std::max(center_radius,
                                         std::sqrt(dot2(point - inscribed.center, point - inscribed.center)));
        if (!(center_radius > 0) || !std::isfinite(center_radius))
            return fallback(budget.source_prescreen_fallback_radius_invalid);

        ++budget.source_center_domain_available;
        const size_t cell_count = center_free_cells->size();
        ++budget.source_center_cells_samples;
        budget.source_center_cells_total += cell_count;
        budget.source_center_cells_min = std::min(budget.source_center_cells_min, cell_count);
        budget.source_center_cells_max = std::max(budget.source_center_cells_max, cell_count);
        budget.source_center_cells_sum += static_cast<long double>(cell_count);

        vector<face_tiling::localization::AxisBox> cell_boxes;
        cell_boxes.reserve(cell_count);
        for (const auto& cell : *center_free_cells) {
            if (budget.expired())
                return fallback(budget.source_prescreen_fallback_budget_expired);
            if (cell.empty())
                continue;
            face_tiling::localization::AxisBox box{cell.front().x, cell.front().x, cell.front().y,
                                                   cell.front().y};
            for (Vec2 point : cell) {
                box.lo_x = std::min(box.lo_x, point.x);
                box.hi_x = std::max(box.hi_x, point.x);
                box.lo_y = std::min(box.lo_y, point.y);
                box.hi_y = std::max(box.hi_y, point.y);
            }
            cell_boxes.push_back(box);
        }
        if (cell_boxes.empty())
            return fallback(budget.source_prescreen_fallback_no_center_domain);

        vector<uint8_t> keep(solids.size(), 0);
        size_t kept = 0;
        for (size_t si = 0; si < solids.size(); ++si) {
            if (budget.expired())
                return fallback(budget.source_prescreen_fallback_budget_expired);
            const auto solid_bounds = bounds_of(solids[si]);
            const face_tiling::localization::AxisBox expanded{
                solid_bounds.lo_x - center_radius, solid_bounds.hi_x + center_radius,
                solid_bounds.lo_y - center_radius, solid_bounds.hi_y + center_radius};
            for (const auto& cell_box : cell_boxes) {
                if (face_tiling::localization::localization_axis_boxes_intersect(expanded, cell_box)) {
                    keep[si] = 1;
                    ++kept;
                    break;
                }
            }
        }

        if (kept == 0)
            return fallback(budget.source_prescreen_fallback_all_solids_skipped);
        if (kept >= solids.size())
            return fallback(budget.source_prescreen_fallback_no_reduction);

        result.used = true;
        result.keep = std::move(keep);
        result.solids_after = kept;
        ++budget.source_prescreen_used;
        budget.source_solids_before += result.solids_before;
        budget.source_solids_after += result.solids_after;
        budget.source_solids_skipped += result.solids_before - result.solids_after;
        return result;
    } catch (...) {
        // Allocation and geometry failures are inconclusive, never a prune.
        return fallback(budget.source_prescreen_fallback_exception_or_failure);
    }
}
} // namespace face_tiling::cavity_nofit
