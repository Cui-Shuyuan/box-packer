// Lightweight cold/warm regression for the formal cavity localization module.
// Runs without the layout gate: it includes the production translation unit
// only to obtain the geometry types, then exercises the localization API and
// its thread-local caches directly.
#include "face_engine_harness.hpp"
#include "../src/face/face_localization.hpp"

using namespace face_tiling;

static void check(bool condition, const char* message) {
    if (!condition)
        throw runtime_error(message);
}

static bool same_f64(double a, double b) {
    return std::bit_cast<uint64_t>(a) == std::bit_cast<uint64_t>(b);
}

static void require_same_result(const localization::LineLocalizationResult& a,
                                const localization::LineLocalizationResult& b) {
    check(a.used == b.used, "used changed");
    check(a.eroded_cells == b.eroded_cells, "eroded_cells changed");
    check(same_f64(a.inscribed_radius, b.inscribed_radius), "inscribed_radius changed");
    check(same_f64(a.center_local.x, b.center_local.x), "center_local.x changed");
    check(same_f64(a.center_local.y, b.center_local.y), "center_local.y changed");
    check(same_f64(a.center_radius, b.center_radius), "center_radius changed");
    check(a.has_center_bbox == b.has_center_bbox, "has_center_bbox changed");
    check(same_f64(a.center_bbox.lo_x, b.center_bbox.lo_x), "center_bbox.lo_x changed");
    check(same_f64(a.center_bbox.hi_x, b.center_bbox.hi_x), "center_bbox.hi_x changed");
    check(same_f64(a.center_bbox.lo_y, b.center_bbox.lo_y), "center_bbox.lo_y changed");
    check(same_f64(a.center_bbox.hi_y, b.center_bbox.hi_y), "center_bbox.hi_y changed");
    check(a.lines.size() == b.lines.size(), "line count changed");
    for (size_t i = 0; i < a.lines.size(); ++i)
        check(localization::same_line_exact(a.lines[i], b.lines[i]), "support line changed");
}

int main() try {
    const cavity_filter::Window room{{0, 0}, {20, 20}};
    cavity_nofit::Pieces solids{
        cavity_nofit::rectangle({{0, 0}, {8, 20}}), cavity_nofit::rectangle({{12, 0}, {20, 20}}),
        cavity_nofit::rectangle({{8, 0}, {12, 8}}), cavity_nofit::rectangle({{8, 12}, {12, 20}})};
    const cavity_nofit::Pieces moving{cavity_nofit::rectangle({{-1, -1}, {1, 1}})};
    auto make_line = [](Vec2 feature, cavity_nofit::LineKind kind) {
        cavity_nofit::Line line;
        line.normal = {1, 0};
        line.point = {0, 0};
        line.base = 0;
        line.rotating = false;
        line.kind = kind;
        line.domain_state = cavity_nofit::DomainState::full;
        line.has_feature = true;
        line.feature_is_segment = false;
        line.feature_a = feature;
        line.feature_b = feature;
        return line;
    };
    std::vector<cavity_nofit::Line> lines;
    for (Vec2 point : {Vec2{9, 9}, Vec2{9, 10}, Vec2{10, 9}, Vec2{10, 10}})
        lines.push_back(make_line(point, cavity_nofit::LineKind::obstacle_fixed));
    for (Vec2 point : {Vec2{1, 1}, Vec2{1, 2}, Vec2{2, 1}, Vec2{2, 2}})
        lines.push_back(make_line(point, cavity_nofit::LineKind::obstacle_fixed));
    lines.push_back(make_line({0, 0}, cavity_nofit::LineKind::wall));
    lines.push_back(make_line({20, 20}, cavity_nofit::LineKind::wall));

    localization::cavity_localization_cache_clear();
    const auto before = localization::cavity_localization_cache_snapshot();
    cavity_nofit::Budget cold_budget{chrono::steady_clock::time_point::max()};
    const auto cold =
        localization::localize_support_lines_by_inscribed_cavity(lines, solids, moving, room, cold_budget);
    const auto after_cold = localization::cavity_localization_cache_snapshot();
    check(cold.used, "cold localization did not succeed");
    check(after_cold.hits == before.hits, "cold call unexpectedly hit");
    check(after_cold.misses == before.misses + 1, "cold call did not miss");
    check(after_cold.geometry_inserts == before.geometry_inserts + 1,
          "cold call did not insert geometry cache");
    check(after_cold.line_inserts == before.line_inserts + 1, "cold call did not insert full-line cache");

    cavity_nofit::Budget warm_budget{chrono::steady_clock::time_point::max()};
    const auto warm =
        localization::localize_support_lines_by_inscribed_cavity(lines, solids, moving, room, warm_budget);
    const auto after_warm = localization::cavity_localization_cache_snapshot();
    check(after_warm.hits == after_cold.hits + 1, "warm call did not hit");
    check(after_warm.misses == after_cold.misses, "warm call unexpectedly missed");
    check(after_warm.geometry_hits == after_cold.geometry_hits + 1, "warm call missed geometry cache");
    check(after_warm.full_hits == after_cold.full_hits + 1, "warm call missed full-line cache");
    require_same_result(cold, warm);

    // A changed support-line field must not hit the full-line cache even
    // though the geometry cache key is unchanged.
    auto changed_lines = lines;
    changed_lines[0].domain_begin += 1e-3;
    cavity_nofit::Budget changed_budget{chrono::steady_clock::time_point::max()};
    const auto changed = localization::localize_support_lines_by_inscribed_cavity(
        changed_lines, solids, moving, room, changed_budget);
    const auto after_changed = localization::cavity_localization_cache_snapshot();
    check(changed.used, "changed-line localization did not succeed");
    check(after_changed.hits == after_warm.hits + 1, "changed-line call did not hit geometry cache");
    check(after_changed.geometry_hits == after_warm.geometry_hits + 1,
          "changed-line call did not hit geometry cache");
    check(after_changed.full_hits == after_warm.full_hits, "full-line cache ignored a support-line field");
    check(after_changed.misses == after_warm.misses, "changed-line call unexpectedly missed geometry cache");

    // Explicitly disabled cache: two consecutive calls must bypass both cache
    // levels, leave hits/misses and entries/bytes untouched, and return the
    // same localization result as the enabled path.
    const auto before_disabled = localization::cavity_localization_cache_snapshot();
    localization::CacheOptions disabled_options;
    disabled_options.enabled = false;
    cavity_nofit::Budget disabled_budget_one{chrono::steady_clock::time_point::max()};
    const auto disabled_one = localization::localize_support_lines_by_inscribed_cavity(
        lines, solids, moving, room, disabled_budget_one, nullptr, &disabled_options);
    cavity_nofit::Budget disabled_budget_two{chrono::steady_clock::time_point::max()};
    const auto disabled_two = localization::localize_support_lines_by_inscribed_cavity(
        lines, solids, moving, room, disabled_budget_two, nullptr, &disabled_options);
    const auto after_disabled = localization::cavity_localization_cache_snapshot();
    check(after_disabled.hits == before_disabled.hits, "disabled cache unexpectedly changed hits");
    check(after_disabled.misses == before_disabled.misses, "disabled cache unexpectedly changed misses");
    check(after_disabled.bypasses == before_disabled.bypasses + 2,
          "disabled cache calls were not both counted as bypasses");
    check(after_disabled.entries == before_disabled.entries && after_disabled.bytes == before_disabled.bytes,
          "disabled cache changed cache entries/bytes");
    require_same_result(cold, disabled_one);
    require_same_result(disabled_one, disabled_two);

    // Exact key construction is deterministic and changes when any geometry
    // field changes.  Equality is byte-wise; no hash-only shortcut is used.
    const auto key_a = localization::make_cavity_geometry_cache_key(solids, moving, room);
    const auto key_b = localization::make_cavity_geometry_cache_key(solids, moving, room);
    auto changed_moving = moving;
    changed_moving[0][0].x += 1.0;
    const auto key_c = localization::make_cavity_geometry_cache_key(solids, changed_moving, room);
    check(key_a == key_b, "geometry key is not deterministic");
    check(key_a != key_c, "geometry key ignored a field change");

    localization::cavity_localization_cache_clear();
    cout
        << "PASS: cold miss, warm two-level hit, exact-key line invalidation, disabled bypass, bit-exact localization\n";
    return 0;
} catch (const exception& error) {
    cerr << "FAIL: " << error.what() << "\n";
    return 1;
}
