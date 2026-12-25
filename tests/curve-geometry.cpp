#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>
using namespace std;

#include "../src/core/geometry_types.hpp"
#include "../src/curve_geometry.hpp"

static int failures = 0;
static void check(bool ok, const char* name, double value = 0, double expected = 0) {
    if (!ok) {
        ++failures;
        fprintf(stderr, "FAIL %s value=%.12f expected=%.12f\n", name, value, expected);
    }
}
static void close(double a, double b, double tol, const char* name) {
    check(fabs(a - b) <= tol, name, a, b);
}

int main() {
    using namespace curve_geom;
    auto circle_of = [](Vec2 c, double r) {
        Profile p;
        p.outer.edges.push_back(Edge::arc(c, r, 0., 2.0 * cg_pi));
        p.source_has_arcs = true;
        return p;
    };
    auto square_of = [](double lo, double hi) {
        return profile_from_point_rings({{lo, lo}, {hi, lo}, {hi, hi}, {lo, hi}}, {});
    };

    auto circle = circle_of({0, 0}, 10);
    close(circle.area(), 100 * PI, 1e-6, "circle area");
    auto cb = circle.bounds();
    close(cb.lo.x, -10, 1e-9, "circle bbox lo x");
    close(cb.lo.y, -10, 1e-9, "circle bbox lo y");
    close(cb.hi.x, 10, 1e-9, "circle bbox hi x");
    close(cb.hi.y, 10, 1e-9, "circle bbox hi y");
    check(point_in_profile(circle, {0, 0}) > 0, "circle centre inside");
    check(point_in_profile(circle, {10, 0}) == 0, "circle boundary");
    check(point_in_profile(circle, {11, 0}) < 0, "circle outside");

    auto big_square = square_of(-10, 10);
    close(shared_area(circle, big_square, 1e-8), 100 * PI, 2e-3, "circle in square area");
    auto small_square = square_of(-5, 5);
    close(shared_area(circle, small_square, 1e-8), 100, 2e-3, "square in circle area");
    check(profiles_overlap(circle, small_square, 1e-8), "containment overlap");

    auto c2 = circle_of({10, 0}, 10);
    const double lens = 200 * acos(0.5) - 5 * sqrt(300.0);
    close(shared_area(circle, c2, 1e-8), lens, 3e-2, "two-circle lens area");
    check(profiles_overlap(circle, c2, 1e-8), "two-circle overlap");

    auto far = circle_of({30, 0}, 10);
    check(!profiles_overlap(circle, far, 1e-8), "disjoint circles");

    auto tess = circle.outer.tessellate(0.01);
    check(tess.size() >= 8, "circle tessellated");
    for (Vec2 p : tess)
        close(len2(p), 10, 0.011, "circle tessellation radius");

    auto moving = circle_of({0, 0}, 5);
    auto obstacle = circle_of({20, 0}, 5);
    auto intervals = collision_intervals_along(moving, obstacle, {1, 0}, {0, 0}, 0, 20);
    check(!intervals.empty(), "translation collision interval exists");
    if (!intervals.empty()) {
        check(intervals.front().lo >= 10 - 1e-5, "translation collision starts at tangency",
              intervals.front().lo);
        check(intervals.back().hi >= 20 - 1e-5, "translation collision reaches domain end",
              intervals.back().hi);
    }

    auto round_rect = Profile{};
    round_rect.outer.edges.push_back(Edge::line({10, 0}, {30, 0}));
    round_rect.outer.edges.push_back(Edge::arc({30, 10}, 10, -cg_pi / 2, cg_pi));
    round_rect.outer.edges.push_back(Edge::line({30, 20}, {10, 20}));
    round_rect.outer.edges.push_back(Edge::arc({10, 10}, 10, cg_pi / 2, cg_pi));
    close(round_rect.area(), 400 + 100 * PI, 2e-3, "rounded rectangle area");
    auto rb = round_rect.bounds();
    close(rb.lo.x, 0, 1e-9, "rounded bbox lo x");
    close(rb.hi.x, 40, 1e-9, "rounded bbox hi x");
    close(rb.lo.y, 0, 1e-9, "rounded bbox lo y");
    close(rb.hi.y, 20, 1e-9, "rounded bbox hi y");

    {
        Vec2 p;
        // contact_tol_mm is a metric tolerance.  Two segments with a 0.27 mm
        // gap must not intersect merely because 5% of a 6 mm segment would
        // exceed that gap.
        check(!line_intersection({0, 0}, {6, 0}, {3, 0.27}, {3, 6.27}, &p, 0.05),
              "line intersection rejects metric gap");
        check(line_intersection({0, 0}, {6, 0}, {3, 0.02}, {3, 6.02}, &p, 0.05),
              "line intersection accepts metric tolerance");
        if (fabs(p.x - 3.0) > 1e-9 || fabs(p.y) > 1e-9)
            check(false, "line intersection metric witness", p.y, 0.0);

        auto circle_ring = circle_of({0, 0}, 10).outer.edges.front();
        auto miss = line_arc_intersections({0, 0}, {9.8, 0}, circle_ring, 0.05);
        check(miss.empty(), "line-arc rejects endpoint overshoot beyond tolerance");
        auto near = line_arc_intersections({0, 0}, {9.98, 0}, circle_ring, 0.05);
        check(near.size() == 1, "line-arc accepts endpoint within tolerance");
        if (near.size() == 1)
            close(near[0].x, 10.0, 1e-9, "line-arc near-tolerance x");
    }

    if (failures) {
        fprintf(stderr, "curve geometry tests failed: %d\n", failures);
        return 1;
    }
    printf(
        "curve geometry tests passed: line/arc area, exact bbox, point predicates, curved collision and translation intervals, metric intersection tolerances\n");
    return 0;
}
