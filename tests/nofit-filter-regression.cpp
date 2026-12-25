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
static bool contains_angle(const vector<double>& angles, double wanted, double tolerance = 1e-8) {
    for (double angle : angles)
        if (abs(remainder(angle - wanted, 2 * acos(-1.))) <= tolerance)
            return true;
    return false;
}
static void test_pair_event_equivalence() {
    mt19937 engine(1234567);
    uniform_real_distribution<double> coordinate(-10, 10), angle(0, 2 * acos(-1.));
    for (int trial = 0; trial < 40; ++trial) {
        vector<Line> lines;
        for (int i = 0; i < 20; ++i) {
            Vec2 normal{cos(angle(engine)), sin(angle(engine))};
            Vec2 point{coordinate(engine), coordinate(engine)};
            lines.push_back(
                {normal, point, coordinate(engine), uniform_int_distribution<int>(0, 1)(engine) != 0});
        }
        Budget old_budget{chrono::steady_clock::time_point::max()};
        vector<double> old_angles;
        constexpr double tolerance = 1e-9;
        for (size_t i = 0; i < lines.size(); ++i)
            for (size_t j = i + 1; j < lines.size(); ++j) {
                const auto a = lines[i], b = lines[j];
                const double det = cross2(a.normal, b.normal);
                const double dot = dot2(a.normal, b.normal);
                if (a.rotating != b.rotating) {
                    add_events({0, det, a.rotating ? -dot : dot, 0, 0, 0}, false, old_angles);
                } else if (det == 0) {
                    const auto u = offset(a), v = offset(b);
                    const int sign = dot > 0 ? 1 : -1;
                    add_events({u[0] - sign * v[0], u[1] - sign * v[1], u[2] - sign * v[2], 0, 0, 0}, false,
                               old_angles);
                }
            }
        merge_coincident_events(old_angles);
        Budget new_budget{chrono::steady_clock::time_point::max()};
        vector<double> new_angles;
        check(add_pair_event_angles(lines, new_angles, new_budget), "new pair event generation failed");
        merge_coincident_events(new_angles);
        for (double old_angle : old_angles)
            check(contains_angle(new_angles, old_angle),
                  "fast pair-event generator missed an exhaustive-pair angle");
    }
    cout << "PASS: fast pair-event generator covers exhaustive pair equations\n";
}
static void test_nofit_regressions() {
    const cavity_filter::Window room{{0, 0}, {10, 10}};
    const auto no_deadline = chrono::steady_clock::time_point::max();
    auto test_yaw = [&](const char* name, const Poly& shape, const Pieces& blockers, Result expected) {
        const auto parts = decompose(shape);
        check(parts.has_value(), "decompose failed");
        Budget budget{no_deadline};
        check(at_angle(shape.outer, *parts, blockers, room, 0, 4e-5) == Result::excluded,
              "fixture unexpectedly fits at zero yaw");
        const auto result = any_yaw(shape.outer, *parts, blockers, room, budget);
        if (result != expected)
            throw runtime_error(string(name) + " expected=" + to_string((int)expected) + " got=" +
                                to_string((int)result) + " angles=" + to_string(budget.critical_angles));
    };
    test_yaw("diagonal fit", rect(0, 0, 13, 1), {}, Result::possible);
    test_yaw("diagonal near miss", rect(0, 0, 12, 3), {}, Result::excluded);
    const double theta = .47;
    const auto tight = rect(0, 0, 13, 1);
cave:;
    cavity_filter::Window tight_room{{0, 0}, {13 * cos(theta) + sin(theta), 13 * sin(theta) + cos(theta)}};
    const auto tight_parts = decompose(tight);
    Budget tight_budget{no_deadline};
    check(at_angle(tight.outer, *tight_parts, {}, tight_room, 0, 4e-5) == Result::excluded &&
              any_yaw(tight.outer, *tight_parts, {}, tight_room, tight_budget) == Result::possible &&
              tight_budget.critical_angles > 0,
          "non-cardinal tangent lost");
    test_yaw("split cavity", rect(0, 0, 6, 6), *decompose(rect(4.95, 0, 5.05, 10)), Result::excluded);
    const double skew = .27;
    auto diagonal = rect(-9, -.35, 9, .35);
    for (auto& p : diagonal.outer)
        p = rotate(p, cos(skew), sin(skew)) + Vec2{5, 5};
    test_yaw("skew divider", rect(0, 0, 6, 6), *decompose(diagonal), Result::excluded);
    // Hole fixture: exact-contact fit is possible, an oversized part excluded.
    Poly frame = rect(0, 0, 10, 10);
    frame.holes = {{{2, 2}, {2, 8}, {8, 8}, {8, 2}}};
    const auto obstacle = decompose(frame);
    check(obstacle.has_value(), "frame decomposition failed");
    const auto free = free_space(room, *obstacle);
    check(free.has_value(), "frame free space failed");
    double area = 0;
    for (const auto& cell : *free)
        area += abs(signed_area(cell));
    check(abs(area - 36) < 1e-8, "free space lost the hole");
    const auto plug = rect(0, 0, 6, 6);
    const auto enlarged = rect(0, 0, 6.1, 6);
    check(at_angle(plug.outer, *decompose(plug), *obstacle, room, 0, 1e-5) == Result::possible,
          "exact contact in hole lost");
    check(at_angle(enlarged.outer, *decompose(enlarged), *obstacle, room, 0, 1e-5) == Result::excluded,
          "hole overlap was not excluded");
    Budget hole_budget{no_deadline};
    check(any_yaw(plug.outer, *decompose(plug), *obstacle, room, hole_budget) == Result::possible,
          "any-yaw lost a placement inside the hole");
    cout << "PASS: concave, diagonal, tangent, split-cavity and hole fixtures\n";
}

static void test_boundary_feature_filter_equivalence() {
    struct Fixture {
        Poly moving;
        vector<Poly> blockers;
        cavity_filter::Window room;
    };
    Poly frame = rect(0, 0, 12, 12);
    frame.holes = {{{3, 3}, {3, 9}, {9, 9}, {9, 3}}};
    Poly u_shape{{{0, 0}, {12, 0}, {12, 12}, {9, 12}, {9, 3}, {3, 3}, {3, 12}, {0, 12}}, {}};
    Poly l_shape{{{0, 0}, {10, 0}, {10, 3}, {3, 3}, {3, 10}, {0, 10}}, {}};
    vector<Fixture> fixtures{{rect(0, 0, 6, 6), {rect(4.5, 0, 5.5, 12)}, {{0, 0}, {12, 12}}},
                             {rect(0, 0, 5, 5), {frame}, {{0, 0}, {12, 12}}},
                             {u_shape, {rect(4, 4, 6, 6)}, {{0, 0}, {12, 12}}},
                             {l_shape, {rect(4, 4, 5, 8)}, {{0, 0}, {12, 12}}},
                             {u_shape, {rect(1, 7, 11, 8)}, {{0, 0}, {12, 12}}}};
    const auto no_deadline = chrono::steady_clock::time_point::max();
    for (size_t index = 0; index < fixtures.size(); ++index) {
        auto& fixture = fixtures[index];
        const auto moving = decompose(fixture.moving);
        check(moving.has_value(), "moving decomposition failed");
        Pieces solids;
        vector<const Poly*> solid_sources;
        for (const auto& blocker : fixture.blockers) {
            auto pieces = decompose(blocker);
            check(pieces.has_value(), "blocker decomposition failed");
            solids.insert(solids.end(), pieces->begin(), pieces->end());
            solid_sources.push_back(&blocker);
        }
        Budget plain_budget{no_deadline}, filtered_budget{no_deadline};
        const auto plain = any_yaw(fixture.moving.outer, *moving, solids, fixture.room, plain_budget);
        const auto filtered = any_yaw(fixture.moving.outer, *moving, solids, fixture.room, filtered_budget,
                                      {&fixture.moving}, solid_sources);
        if (plain == Result::unresolved || filtered == Result::unresolved)
            throw runtime_error("boundary fixture did not finish");
        if (plain != filtered)
            throw runtime_error("boundary-feature filter changed fixture result " + to_string((int)plain) +
                                " vs " + to_string((int)filtered) + " index=" + to_string(index));
    }
    cout << "PASS: boundary-feature filtering agrees with unfiltered fixtures\n";
}

static void test_local_cell_at_angle_equivalence() {
    struct Fixture {
        Poly moving;
        vector<Poly> blockers;
        cavity_filter::Window room;
    };
    Poly frame = rect(0, 0, 12, 12);
    frame.holes = {{{3, 3}, {3, 9}, {9, 9}, {9, 3}}};
    Poly l_shape{{{0, 0}, {10, 0}, {10, 3}, {3, 3}, {3, 10}, {0, 10}}, {}};
    vector<Fixture> fixtures{
        {rect(0, 0, 5.8, 5.8), {frame}, {{0, 0}, {12, 12}}},
        {rect(0, 0, 3.2, 8.7), {rect(4.9, 0, 5.1, 12), rect(8, 2, 10, 11)}, {{0, 0}, {12, 12}}},
        {l_shape, {rect(3.9, 3.9, 6.1, 6.1), rect(7, 0.5, 9, 1.5)}, {{0, 0}, {12, 12}}},
        {rect(0, 0, 1.7, 13.2),
         {rect(2, 0, 3, 12), rect(5, 1, 6, 11), rect(8, 2, 9, 10)},
         {{0, 0}, {12, 12}}}};
    const auto no_deadline = chrono::steady_clock::time_point::max();
    size_t comparisons = 0, local_unresolved = 0, legacy_unresolved = 0;
    mt19937 engine(424242);
    uniform_real_distribution<double> angle_dist(0, 2 * acos(-1.));
    for (const auto& fixture : fixtures) {
        const auto moving = decompose(fixture.moving);
        check(moving.has_value(), "cell-local moving decomposition failed");
        Pieces solids;
        for (const auto& blocker : fixture.blockers) {
            auto pieces = decompose(blocker);
            check(pieces.has_value(), "cell-local blocker decomposition failed");
            solids.insert(solids.end(), pieces->begin(), pieces->end());
        }
        vector<Bounds> prepared;
        for (const auto& solid : solids)
            prepared.push_back(bounds_of(solid));
        const SolidBoxIndex index(solids);
        const auto exact_geometry = prepare_exact_geometry(solids);
        vector<double> angles{0, 1e-9, 0.013, 0.17, acos(-1.) / 4, 0.9, 2.1, 5.7};
        for (int i = 0; i < 80; ++i)
            angles.push_back(angle_dist(engine));
        for (double angle : angles) {
            Budget legacy_budget{no_deadline}, local_budget{no_deadline};
            const auto legacy = at_angle(fixture.moving.outer, *moving, solids, fixture.room, angle, 4e-5,
                                         &legacy_budget, &prepared);
            const auto local = at_angle(fixture.moving.outer, *moving, solids, fixture.room, angle, 4e-5,
                                        &local_budget, &prepared, &index, &exact_geometry);
            if (legacy == Result::unresolved)
                ++legacy_unresolved;
            if (local == Result::unresolved)
                ++local_unresolved;
            if (legacy != Result::unresolved && local != Result::unresolved && legacy != local)
                throw runtime_error("cell-local at_angle disagrees with full-solid path");
            ++comparisons;
        }
    }
    if (local_unresolved != 0 || legacy_unresolved != 0)
        throw runtime_error("cell-local equivalence fixture became unresolved");
    cout << "PASS: cell-local at_angle agrees with full-solid path (" << comparisons
         << " angle/fixture comparisons)\n";
}

int main() try {
    test_pair_event_equivalence();
    test_nofit_regressions();
    test_boundary_feature_filter_equivalence();
    test_local_cell_at_angle_equivalence();
    return 0;
} catch (const exception& e) {
    cerr << "FAIL: " << e.what() << "\n";
    return 1;
}
