// Production exact-prune line-localization regression.
//
// This test includes the real production translation unit and drives the
// same any_yaw()/Budget path used by Model::has_geometric_cavity_room(). It
// checks semantic equivalence, wall preservation, fallback safety, the
// explicit bypass flag, unresolved preservation and cache-only performance.
#include "face_engine_harness.hpp"

using namespace face_tiling;
using namespace face_tiling::cavity_nofit;

static void check(bool condition, const char* message) {
    if (!condition)
        throw runtime_error(message);
}
static Poly rect(double x0, double y0, double x1, double y1) {
    return Poly{{{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}, {}};
}
static Pieces decompose_required(const Poly& poly) {
    auto pieces = decompose(poly);
    check(pieces.has_value(), "decompose failed");
    return *pieces;
}
static Result run_any_yaw(const Poly& moving, const Pieces& moving_pieces, const Pieces& solids,
                          cavity_filter::Window room, bool line_localization, Budget& budget) {
    budget.line_localization_enabled = line_localization;
    budget.metrics_enabled = true;
    return any_yaw(moving.outer, moving_pieces, solids, room, budget);
}
static Line make_line(Vec2 feature, LineKind kind) {
    Line line;
    line.normal = {1, 0};
    line.point = {0, 0};
    line.base = 0;
    line.rotating = false;
    line.kind = kind;
    line.domain_state = DomainState::full;
    line.has_feature = true;
    line.feature_is_segment = false;
    line.feature_a = feature;
    line.feature_b = feature;
    return line;
}

static void test_semantic_equivalence() {
    const auto no_deadline = chrono::steady_clock::time_point::max();
    // Positive fixture: a plug fits in an exact-contact hole. It is possible
    // at yaw zero, so localization is bypassed by the existing early return;
    // this checks that enabling the switch cannot create a false excluded.
    Poly frame = rect(0, 0, 12, 12);
    frame.holes = {{{3, 3}, {3, 9}, {9, 9}, {9, 3}}};
    const Pieces frame_pieces = decompose_required(frame);
    const Poly plug = rect(4.1, 4.1, 7.9, 7.9);
    const Pieces plug_pieces = decompose_required(plug);
    Budget positive_off{no_deadline}, positive_on{no_deadline};
    const auto positive_control =
        run_any_yaw(plug, plug_pieces, frame_pieces, {{0, 0}, {12, 12}}, false, positive_off);
    const auto positive_treatment =
        run_any_yaw(plug, plug_pieces, frame_pieces, {{0, 0}, {12, 12}}, true, positive_on);
    check(positive_control == Result::possible, "positive control fixture did not fit");
    check(positive_treatment == positive_control, "line localization changed a possible positive fixture");
    check(positive_off.line_localization_calls == 0, "disabled line localization was still called");
    check(positive_on.line_localization_used <= positive_on.line_localization_calls,
          "localization accounting is inconsistent");

    // Negative fixture: a narrow vertical divider splits the room and the
    // moving rectangle cannot cross it. Both paths must remain excluded.
    const Poly moving = rect(0, 0, 6, 6);
    const Pieces moving_pieces = decompose_required(moving);
    const Pieces split_solids = decompose_required(rect(4.95, 0, 5.05, 10));
    Budget negative_off{no_deadline}, negative_on{no_deadline};
    const auto negative_control =
        run_any_yaw(moving, moving_pieces, split_solids, {{0, 0}, {10, 10}}, false, negative_off);
    const auto negative_treatment =
        run_any_yaw(moving, moving_pieces, split_solids, {{0, 0}, {10, 10}}, true, negative_on);
    check(negative_control == Result::excluded, "negative control fixture was not excluded");
    check(negative_treatment == negative_control, "line localization changed an excluded negative fixture");
    check(negative_off.line_localization_calls == 0, "disabled negative-fixture localization was called");

    cout << "PASS: possible/excluded semantics identical with localization off/on; disabled path bypassed\n";
}

static void test_wall_preservation_and_used_filter() {
    const cavity_filter::Window room{{0, 0}, {20, 20}};
    Pieces solids{rectangle({{0, 0}, {8, 20}}), rectangle({{12, 0}, {20, 20}}), rectangle({{8, 0}, {12, 8}}),
                  rectangle({{8, 12}, {12, 20}})};
    const Pieces moving{rectangle({{-1, -1}, {1, 1}})};
    vector<Line> lines;
    for (Vec2 point : {Vec2{9, 9}, Vec2{9, 10}, Vec2{10, 9}, Vec2{10, 10}})
        lines.push_back(make_line(point, LineKind::obstacle_fixed));
    for (Vec2 point : {Vec2{1, 1}, Vec2{1, 2}, Vec2{2, 1}, Vec2{2, 2}})
        lines.push_back(make_line(point, LineKind::obstacle_fixed));
    lines.push_back(make_line({0, 0}, LineKind::wall));
    lines.push_back(make_line({20, 20}, LineKind::wall));

    Budget budget{chrono::steady_clock::time_point::max()};
    budget.line_localization_enabled = true;
    const bool used = localize_support_lines_for_exact_prune(lines, solids, moving, room, budget);
    check(used, "production wrapper did not use the localization fixture");
    check(budget.line_localization_calls == 1 && budget.line_localization_used == 1 &&
              budget.line_localization_fallback == 0,
          "production wrapper accounting mismatch");
    size_t near = 0, far = 0, walls = 0;
    for (const auto& line : lines) {
        if (line.kind == LineKind::wall)
            ++walls;
        else if (line.feature_a.x <= 5)
            ++far;
        else
            ++near;
    }
    check(near == 4 && far == 0 && walls == 2,
          "localization removed a wall line or retained an impossible far line");
    cout << "PASS: used localization preserves all wall lines and removes impossible source features\n";
}

static void test_fallback_and_disabled_bypass() {
    const cavity_filter::Window room{{0, 0}, {20, 20}};
    const Pieces moving{rectangle({{-1, -1}, {1, 1}})};
    vector<Line> original;
    original.push_back(make_line({1, 1}, LineKind::obstacle_fixed));
    original.push_back(make_line({2, 2}, LineKind::obstacle_fixed));
    original.push_back(make_line({0, 0}, LineKind::wall));
    auto unchanged = [&](const vector<Line>& lines) {
        return localization::same_lines_exact(lines, original);
    };

    Budget fallback_budget{chrono::steady_clock::time_point::max()};
    fallback_budget.line_localization_enabled = true;
    auto fallback_lines = original;
    const bool used =
        localize_support_lines_for_exact_prune(fallback_lines, {}, moving, room, fallback_budget);
    check(!used && unchanged(fallback_lines), "fallback deleted or changed the complete line set");
    check(fallback_budget.line_localization_calls == 1 && fallback_budget.line_localization_fallback == 1 &&
              fallback_budget.line_localization_used == 0,
          "fallback accounting mismatch");

    Budget disabled_budget{chrono::steady_clock::time_point::max()};
    disabled_budget.line_localization_enabled = false;
    auto disabled_lines = original;
    const bool disabled_used =
        localize_support_lines_for_exact_prune(disabled_lines, {}, moving, room, disabled_budget);
    check(!disabled_used && unchanged(disabled_lines), "disabled localization changed the complete line set");
    check(disabled_budget.line_localization_calls == 0 && disabled_budget.line_localization_used == 0 &&
              disabled_budget.line_localization_fallback == 0,
          "disabled localization still touched production counters");
    cout << "PASS: fallback keeps the complete line set; disabled switch bypasses localization\n";
}

static void test_unresolved_is_never_excluded() {
    const cavity_filter::Window room{{0, 0}, {10, 10}};
    const Poly moving = rect(0, 0, 6, 6);
    const Pieces moving_pieces = decompose_required(moving);
    const Pieces solids = decompose_required(rect(4.95, 0, 5.05, 10));
    Budget expired{chrono::steady_clock::time_point::min()};
    expired.line_localization_enabled = true;
    expired.metrics_enabled = true;
    const auto result = any_yaw(moving.outer, moving_pieces, solids, room, expired);
    check(result == Result::unresolved, "expired exact proof was converted to excluded by localization");
    cout << "PASS: expired/unresolved exact proof remains unresolved\n";
}

static void test_cache_is_performance_only() {
    const cavity_filter::Window room{{0, 0}, {20, 20}};
    Pieces solids{rectangle({{0, 0}, {8, 20}}), rectangle({{12, 0}, {20, 20}}), rectangle({{8, 0}, {12, 8}}),
                  rectangle({{8, 12}, {12, 20}})};
    const Pieces moving{rectangle({{-1, -1}, {1, 1}})};
    vector<Line> lines;
    for (Vec2 point : {Vec2{9, 9}, Vec2{9, 10}, Vec2{10, 9}, Vec2{10, 10}})
        lines.push_back(make_line(point, LineKind::obstacle_fixed));
    for (Vec2 point : {Vec2{1, 1}, Vec2{1, 2}, Vec2{2, 1}, Vec2{2, 2}})
        lines.push_back(make_line(point, LineKind::obstacle_fixed));
    lines.push_back(make_line({0, 0}, LineKind::wall));

    localization::cavity_localization_cache_clear();
    Budget cold_budget{chrono::steady_clock::time_point::max()};
    cold_budget.line_localization_enabled = true;
    auto cold_lines = lines;
    const bool cold_used =
        localize_support_lines_for_exact_prune(cold_lines, solids, moving, room, cold_budget);
    const auto after_cold = localization::cavity_localization_cache_snapshot();

    Budget warm_budget{chrono::steady_clock::time_point::max()};
    warm_budget.line_localization_enabled = true;
    auto warm_lines = lines;
    const bool warm_used =
        localize_support_lines_for_exact_prune(warm_lines, solids, moving, room, warm_budget);
    const auto after_warm = localization::cavity_localization_cache_snapshot();
    check(cold_used && warm_used, "cache fixture localization did not succeed");
    check(localization::same_lines_exact(cold_lines, warm_lines),
          "warm exact-key cache changed the localization result");
    check(after_warm.hits == after_cold.hits + 1 &&
              after_warm.geometry_hits == after_cold.geometry_hits + 1 &&
              after_warm.full_hits == after_cold.full_hits + 1,
          "warm production wrapper did not hit both cache levels");

    Budget no_cache_budget{chrono::steady_clock::time_point::max()};
    no_cache_budget.line_localization_enabled = true;
    no_cache_budget.line_localization_cache_enabled = false;
    auto no_cache_lines = lines;
    const bool no_cache_used =
        localize_support_lines_for_exact_prune(no_cache_lines, solids, moving, room, no_cache_budget);
    check(no_cache_used && localization::same_lines_exact(cold_lines, no_cache_lines),
          "cache bypass changed the exact localization result");
    cout << "PASS: exact-key cache changes hits only, never the localized proof input\n";
    localization::cavity_localization_cache_clear();
}

int main() try {
    test_semantic_equivalence();
    test_wall_preservation_and_used_filter();
    test_fallback_and_disabled_bypass();
    test_unresolved_is_never_excluded();
    test_cache_is_performance_only();
    cout << "PASS: production cavity line-localization regression complete\n";
    return 0;
} catch (const exception& error) {
    cerr << "FAIL: " << error.what() << "\n";
    return 1;
}
