#include "face_engine_harness.hpp"

int main() {
    using namespace face_tiling;
    auto check = [](bool condition, const char* message) {
        if (!condition)
            throw runtime_error(message);
    };
    const Poly frame{{{0, 0}, {30, 0}, {30, 30}, {0, 30}}, {{{10, 10}, {10, 20}, {20, 20}, {20, 10}}}};
    const Poly moving{{{0, 0}, {2, 0}, {2, 4}, {0, 4}}, {}};
    const Poly inset{{{10, 11}, {12, 11}, {12, 15}, {10, 15}}, {}};
    const Poly intruding{{{9, 11}, {11, 11}, {11, 15}, {9, 15}}, {}};
    check(!sweep::overlap(frame, inset) && sweep::shared_area(frame, inset) == 0,
          "hole does not remain open");
    check(sweep::overlap(frame, intruding) && abs(sweep::shared_area(frame, intruding) - 4) < 1e-8,
          "hole boundary overlap incorrect");
    Layout set{Tile(0, frame, 0, 10)};
    Model::Slide axis{{0, 11}, {1, 0}, {0, 28}};
    auto free = Model::collision_free_ranges(moving, axis, 0, 10, set);
    check(free.size() == 1 && abs(free[0].first - 10) < 1e-8 && abs(free[0].second - 18) < 1e-8,
          "hole between two blocked intervals missing");
    const Poly square{{{0, 0}, {4, 0}, {4, 4}, {0, 4}}, {}};
    const Poly stand{{{0, 0}, {10, 0}, {0, 10}}, {}};
    auto support = sweep::merge(sweep::covered_support(square, stand, {1, 0}, {0, 0}, {6, 10}, 2.5), true);
    const double nearest = 10 - sqrt(5.);
    check(support.size() == 1 && abs(support[0].first - 6) < 1e-8 && abs(support[0].second - nearest) < 1e-8,
          "support quadratic boundary was not solved");
    const Poly u{{{0, 0}, {10, 0}, {10, 10}, {8, 10}, {8, 2}, {2, 2}, {2, 10}, {0, 10}}, {}};
    auto domains = sweep::merge(sweep::covered_support(moving, u, {1, 0}, {0, 3}, {0, 8}, 4), true);
    check(domains.size() == 2 && abs(domains[0].second - 1) < 1e-8 && abs(domains[1].first - 7) < 1e-8,
          "disconnected support intervals were lost");
    const Problem problem = parse_problem_text(R"({
        "box":{"inner_size_mm":[20,20,20],"max_lid_mm":0},
        "search":{"allow_layers":true,"min_contact_faces":2,"min_support_overlap_ratio":0.15625},
        "parts":[
            {"id":"stand","quantity":1,"phase":"public_board","geometry":{
              "type":"polygon_extrusion","height_mm":10,"outer":[[0,0],[10,0],[0,10]]}},
            {"id":"target","quantity":1,"phase":"fixed_box","geometry":{
              "type":"polygon_extrusion","height_mm":10,"outer":[[0,0],[4,0],[4,4],[0,4]]}}
        ]
    })");
    Model model(problem);
    uint64_t equations = 0;
    auto candidates = model.placements({Tile(0, stand, 0, 10)}, equations);
    check(any_of(candidates.begin(), candidates.end(),
                 [&](const Tile& tile) {
                     double x = numeric_limits<double>::infinity(), y = x;
                     for (auto q : tile.poly().outer) {
                         x = min(x, q.x);
                         y = min(y, q.y);
                     }
                     return abs(tile.z - 10) < 1e-8 && abs(x - nearest) < 1e-7 && abs(y) < 1e-8;
                 }),
          "nearest support coordinate missing from actual search");
    cout << "hole area, separated collision intervals, quadratic support x=" << setprecision(12) << nearest
         << ", and disconnected support intervals verified\n";
}
