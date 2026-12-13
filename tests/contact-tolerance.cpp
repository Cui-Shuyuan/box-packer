// Regression tests for metric contact tolerances in the curve-aware kernel.
#include "core/geometry_ops.hpp"
#include "core/json.hpp"
#include "input/model.hpp"
#include "solver/contact_fast.hpp"
#include "solver/search_types.hpp"
#include "solver/state.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

using namespace std;

static Poly unit_square() {
    return make_poly_from_curve(
        curve_geom::profile_from_point_rings(
            {{0,0},{10,0},{10,10},{0,10}}, {}),
        0.05);
}

static void test_line_poly_contact_tolerance() {
    const Poly square = unit_square();
    // Both candidate intersections with the square edges are 0.08 mm outside
    // the finite edges.  At contact_tol=0.05 this is not a contact.
    auto miss = line_poly_contact_points({9.8,10.27},{10.27,9.8},square,0.05);
    assert(miss.empty());

    // The same geometry moved to a 0.04 mm edge overshoot is within tolerance.
    auto near = line_poly_contact_points({9.8,10.24},{10.24,9.8},square,0.05);
    assert(!near.empty());
    for (const Vec2& p : near) {
        assert(p.x >= 10.0 - 0.05 - 1e-9);
        assert(p.y >= 10.0 - 0.05 - 1e-9);
    }
}

static void test_contact_paths_agree() {
    const char* input = R"({
      "schema":"cavity-packer-packing-input/v1",
      "game":"contact-tolerance",
      "units":"mm",
      "box":{"inner_size_mm":[100,100,30],"max_lid_mm":0},
      "search":{"contact_tol_mm":0.05,"collision_eps_mm":1e-6,
                "point_distinct_eps_mm":0.001},
      "parts":[
        {"id":"a","role":"board","quantity":1,"phase":"public_board",
         "simplify":{"mode":"box"},
         "geometry":{"type":"box","size_mm":[10,10,10]}},
        {"id":"b","role":"board","quantity":1,"phase":"public_board",
         "simplify":{"mode":"box"},
         "geometry":{"type":"box","size_mm":[10,10,10]}}
      ]
    })";
    Problem problem = parse_problem(JsonParser(input).parse(), "<contact-tolerance>", true);

    Placement prior;
    prior.type = 0; prior.version = 0; prior.orient = 0;
    prior.x_um = mm2um(10.0); prior.y_um = mm2um(10.0); prior.z_um = mm2um(2.0);

    Placement candidate;
    candidate.type = 1; candidate.version = 0; candidate.orient = 0;
    candidate.x_um = mm2um(20.02);
    candidate.y_um = mm2um(9.89);
    candidate.z_um = mm2um(2.0);

    assert(!placements_collide(problem, candidate, prior, problem.cfg.collision_eps_mm));
    ContactReport slow = evaluate_contacts(problem, candidate, {prior}, problem.cfg);
    State state;
    state.placements = {prior};
    CollisionAabbGrid grid;
    grid.build(problem, state);
    ContactFastResult fast_details;
    bool fast = evaluate_contacts_fast(problem, candidate, {prior}, problem.cfg,
                                       &grid, &fast_details);
    assert(slow.satisfied == fast);
    assert(slow.satisfied);
    assert(fast_details.eventsConsidered >= 2);
}

int main() {
    test_line_poly_contact_tolerance();
    test_contact_paths_agree();
    cout << "PASS: contact tolerances are metric and fast/slow contact paths agree\n";
    return 0;
}
