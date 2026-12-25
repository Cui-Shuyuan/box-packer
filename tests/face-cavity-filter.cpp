#include "face_engine_harness.hpp"

using namespace face_tiling;

static void check(bool condition, const char* message) {
    if (!condition)
        throw runtime_error(message);
}

static void test_hole() {
    const Poly frame{{{0, 0}, {30, 0}, {30, 30}, {0, 30}}, {{{10, 10}, {10, 20}, {20, 20}, {20, 10}}}};
    auto inside = cavity_filter::inner_rectangles(frame, {{0, 0}, {30, 30}});
    check(!inside.empty(), "empty frame cover");
    for (auto cell : inside) {
        check(cell.intersect({{10, 10}, {20, 20}}).empty() || min(cell.hi.x, 20.) <= max(cell.lo.x, 10.) ||
                  min(cell.hi.y, 20.) <= max(cell.lo.y, 10.),
              "inner approximation covers a hole");
    }
    cavity_filter::Screen screen;
    screen.box = {{0, 0}, {26, 26}};
    screen.floor = true;
    for (auto cell : inside)
        screen.forbidden.push_back(
            cavity_filter::Window{cell.lo - Vec2{4, 4}, cell.hi}.padded(-cavity_filter::margin));
    check(screen.possible({{13, 13}, {13, 13}}), "rectangle inside a hole was rejected");
    check(!screen.possible({{3, 3}, {3, 3}}), "rectangle coincident with the frame was retained");
    check(screen.possible({{0, 0}, {0, 0}}) == false, "solid overlaps a rectangle placed at the room corner");

    cavity_filter::FreeTranslations open({{0, 0}, {26, 26}});
    open.exclude(inside, {{{0, 0}, {4, 4}}});
    check(open.possible({13, 13}), "translation domain removed a valid position in the hole");
    check(!open.possible({3, 3}), "translation domain kept a known collision");
    check(open.possible({10, 10}), "translation domain removed valid boundary contact");
}

static void test_blocker_union() {
    const vector<cavity_filter::Window> moving{{{0, 0}, {2, 2}}};
    cavity_filter::FreeTranslations open({{0, 0}, {8, 2}});
    open.exclude({{{0.5, -1}, {4.5, 5}}}, moving);
    check(!open.empty(), "one blocker removed free space in the other half");
    open.exclude({{{5.5, -1}, {10.5, 5}}}, moving);
    check(open.empty(), "two blocked regions did not cover the translation domain");
}

static Poly rect(double x0, double y0, double x1, double y1) {
    return {{{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}, {}};
}

static void test_cavity_components() {
    const auto problem = parse_problem(JsonParser(R"JSON({
        "box":{"inner_size_mm":[10,10,10],"max_lid_mm":0},
        "search":{"allow_layers":true,"min_down_face_area_mm2":0},
        "parts":[{"id":"part","phase":"fixed_box","quantity":1,
                  "geometry":{"type":"box","size_mm":[8,8,8]}}]
    })JSON")
                                           .parse(),
                                       "component-tests", false);
    Model model(problem);
    check(!model.shapes.front().empty(), "fixture has no allowed form");
    auto room = [&](Layout obstacles) {
        return model.has_geometric_cavity_room(0, obstacles);
    };
    check(room({}), "empty box was pruned");
    check(!room({{0, rect(0, 0, 10, 10), 0, 6}}), "insufficient space was retained");
    check(room({{0, rect(0, 0, 10, 10), 0, 2}, {0, rect(0, 0, 2, 10), 2, 8}, {0, rect(2, 0, 10, 2), 2, 8}}),
          "exact-volume cavity was pruned");
    check(room({{0, rect(0, 0, 1, 10), 0, 5}}), "component volume was lost across slabs");
    check(!room({{0, rect(4, 0, 6, 10), 0, 10}}), "volumes of disjoint cavities were added");
    check(!room({{0, rect(5, 0, 10, 10), 0, 5}, {0, rect(0, 0, 5, 10), 5, 5}}),
          "z slabs touching only along an edge were joined");
    check(room({{0, rect(5.5, 0, 10, 10), 0, 5}, {0, rect(0, 0, 4.5, 10), 5, 5}}),
          "connected z slabs were not joined");
    check(!room({{0, rect(5, 0, 10, 10), 0, 5}, {0, rect(0, 0, 5 + 1e-8, 10), 5, 5}}),
          "thin wall footprint was rounded into a connection");
    check(room({{0, rect(6.5, 0, 10, 10), 0, 7},
                {0, rect(0, 0, 6.5 - 1e-8, 10), 7, 3},
                {0, rect(0, 0, 1, 1), 8, 2}}),
          "thin but positive slab overlap was erased");
    Poly frame = rect(0, 0, 10, 10);
    frame.holes = {{{1, 1}, {1, 9}, {9, 9}, {9, 1}}};
    check(room({{0, frame, 0, 10}}), "frame cover filled an exact-volume hole");
}

static void test_cavity_dimensions() {
    const auto problem = parse_problem(JsonParser(R"JSON({
        "box":{"inner_size_mm":[10,10,5],"max_lid_mm":0},
        "search":{"allow_layers":true,"allow_flip":false},
        "parts":[
          {"id":"long","phase":"fixed_box","quantity":1,"geometry":{"type":"polygon_extrusion",
            "height_mm":5,"outer":[[0,0],[16,0],[16,1],[0,1]]}},
          {"id":"diagonal","phase":"fixed_box","quantity":1,"geometry":{"type":"polygon_extrusion",
            "height_mm":5,"outer":[[0,0],[12,0],[12,1],[0,1]]}},
          {"id":"exact","phase":"fixed_box","quantity":1,"geometry":{"type":"polygon_extrusion",
            "height_mm":5,"outer":[[0,0],[10,0],[10,10],[0,10]]}},
          {"id":"square","phase":"fixed_box","quantity":1,"geometry":{"type":"polygon_extrusion",
            "height_mm":5,"outer":[[0,0],[6,0],[6,6],[0,6]]}},
          {"id":"low","phase":"fixed_box","quantity":1,"geometry":{"type":"polygon_extrusion",
            "height_mm":2,"outer":[[0,0],[6,0],[6,6],[0,6]]}},
          {"id":"medium","phase":"fixed_box","quantity":1,"geometry":{"type":"polygon_extrusion",
            "height_mm":3,"outer":[[0,0],[6,0],[6,6],[0,6]]}}
        ]
    })JSON")
                                           .parse(),
                                       "cavity-dimensions", false);
    Model model(problem);
    auto room = [&](string_view id, const Layout& obstacles) {
        const auto type =
            find_if(problem.parts.begin(), problem.parts.end(), [&](const auto& p) { return p.id == id; });
        const auto index = static_cast<size_t>(type - problem.parts.begin());
        check(!model.shapes.at(index).empty(), "fixture has no allowed form");
        return model.has_geometric_cavity_room(index, obstacles);
    };
    const Poly divider = rect(4.9, 0, 5.1, 10);
    const Layout split{{0, divider, 0, 5}};
    const Layout interrupted{{0, rect(0, 0, 5.5, 10), 2, 1}};
    check(room("square", split) && room("medium", interrupted), "fixtures did not pass volume filtering");
    model.enable_cavity_dimension_prune();
    check(!room("long", {}), "maximum span did not rule out an impossible piece");
    check(room("diagonal", {}), "diagonal-only fit was pruned");
    check(room("exact", {}), "exact fit against four walls was pruned");
    check(!room("square", split), "large-volume cavities that are too narrow were retained");
    check(!room("medium", interrupted), "nonconsecutive compatible heights were added");
    check(room("low", {{0, divider, 0, 3}}), "legal placement exactly above the divider was pruned");
    Poly frame = rect(0, 0, 10, 10);
    frame.holes = {{{2, 2}, {2, 8}, {8, 8}, {8, 2}}};
    check(room("square", {{0, frame, 0, 5}}), "exact fit inside hole was pruned");
}

static void test_polygon_cavity() {
    using namespace cavity_nofit;
    const cavity_filter::Window room{{0, 0}, {10, 10}};
    Poly frame = rect(0, 0, 10, 10);
    frame.holes = {{{2, 2}, {2, 8}, {8, 8}, {8, 2}}};
    const auto obstacle = decompose(frame);
    check(obstacle.has_value(), "frame decomposition failed");
    const auto free = free_space(room, *obstacle);
    check(free.has_value(), "frame Boolean difference failed");
    double area = 0;
    for (const auto& cell : *free)
        area += abs(signed_area(cell));
    check(abs(area - 36) < 1e-8, "physical free-space Boolean difference did not preserve the hole");
    const auto plug = rect(0, 0, 6, 6);
    const auto enlarged = rect(0, 0, 6.1, 6);
    check(at_angle(plug.outer, *decompose(plug), *obstacle, room, 0, 1e-5) == Result::possible,
          "no-fit region erased an exact contact in the hole");
    check(at_angle(enlarged.outer, *decompose(enlarged), *obstacle, room, 0, 1e-5) == Result::excluded,
          "no-fit region missed an overlap with the frame");

    const auto no_deadline = chrono::steady_clock::time_point::max();
    auto test_yaw = [&](const char* name, const Poly& shape, const Pieces& blockers, Result expected) {
        const auto parts = decompose(shape);
        cavity_nofit::Budget budget{no_deadline};
        check(at_angle(shape.outer, *parts, blockers, room, 0, 4e-5) == Result::excluded,
              "fixture unexpectedly fits without rotation");
        const auto result = any_yaw(shape.outer, *parts, blockers, room, budget);
        if (result != expected)
            throw runtime_error(string(name) + " result=" + to_string(static_cast<int>(result)) +
                                " critical_angles=" + to_string(budget.critical_angles));
        check(budget.critical_angles > 0, "critical-angle proof did not run");
    };
    test_yaw("diagonal fit", rect(0, 0, 13, 1), {}, Result::possible);
    test_yaw("diagonal near miss", rect(0, 0, 12, 3), {}, Result::excluded);
    const auto tight = rect(0, 0, 13, 1);
    const double angle = .47;
    const cavity_filter::Window tight_room{{0, 0},
                                           {13 * cos(angle) + sin(angle), 13 * sin(angle) + cos(angle)}};
    Budget tight_budget{no_deadline};
    check(at_angle(tight.outer, *decompose(tight), {}, tight_room, 0, 4e-5) == Result::excluded &&
              any_yaw(tight.outer, *decompose(tight), {}, tight_room, tight_budget) == Result::possible &&
              tight_budget.critical_angles > 0,
          "touching at a non-cardinal angle was lost");
    test_yaw("split cavity", rect(0, 0, 6, 6), *decompose(rect(4.95, 0, 5.05, 10)), Result::excluded);
    // A rotated obstacle supplies line orientations from both moving frames.
    const double theta = 0.27;
    auto diagonal = rect(-9, -.35, 9, .35);
    for (auto& p : diagonal.outer)
        p = rotate(p, cos(theta), sin(theta)) + Vec2{5, 5};
    test_yaw("skew divider", rect(0, 0, 6, 6), *decompose(diagonal), Result::excluded);
    const auto divider = rect(4.95, 0, 5.05, 10);
    Budget vertical{no_deadline};
    check(cavity_nofit::check(plug, *decompose(plug), 2, room, 5, {{&divider, 0, 3}}, false, vertical) ==
              Result::possible,
          "a part can touch the top of the divider without overlapping");
    Budget expired{chrono::steady_clock::time_point::min()};
    check(any_yaw(plug.outer, *decompose(plug), *obstacle, room, expired) == Result::unresolved,
          "expired budget was treated as a geometric proof");

    // Preserve more contour vertices than the former 128-vertex input gate.
    Poly dense;
    for (int direction = 0; direction < 4; ++direction) {
        const Vec2 a = divider.outer[direction], b = divider.outer[(direction + 1) % 4];
        for (int i = 0; i < 60; ++i)
            dense.outer.push_back(a + (b - a) * (i / 60.));
    }
    Budget large{no_deadline};
    const auto plug_pieces = decompose(plug);
    check(cavity_nofit::check(plug, *plug_pieces, 5, room, 5, {{&dense, 0, 5}}, false, large,
                              inscribed_radius(*plug_pieces)) == Result::excluded &&
              large.projections > 0 && large.core_exclusions > 0,
          "a large contour never reached the no-fit proof");
}

static void test_horizontal_windows() {
    using cavity_filter::Window;
    const Window moving{{0, 0}, {6, 4}};
    check(!cavity_filter::horizontal_support_window({{0, 0}, {1, 1}}, moving, 2),
          "a small horizontal face cannot meet the required overlap");
    const auto support = cavity_filter::horizontal_support_window({{3, 2}, {8, 6}}, moving, 4);
    check(support && support->contains({{7, 2}, {7, 2}}) && !support->contains({{7.1, 2}, {7.1, 2}}),
          "a threshold contact must survive, but a weaker contact can be rejected");

    cavity_filter::FreeTranslations open({{0, 0}, {20, 20}});
    open.restrict_to({{{0, 0}, {4, 4}}, {{10, 10}, {14, 14}}});
    check(open.possible({2, 2}) && open.possible({12, 12}) && !open.possible({6, 6}),
          "intersection must keep both possible support regions and remove the gap");
}

static void test_cell_match_index() {
    vector<uint64_t> masks(145);
    for (size_t i = 0; i < masks.size(); ++i) {
        if (i % 7)
            masks[i] |= uint64_t{1} << (i % 4);
        if (i % 3 == 0)
            masks[i] |= uint64_t{1} << 63;
        if (i % 5 == 0)
            masks[i] |= 3;
    }
    const cavity_filter::CellMatchIndex index(masks.size(), [&](size_t i) { return masks[i]; });
    vector<uint64_t> partners;
    for (size_t left = 0; left < masks.size(); ++left) {
        index.select(masks[left], partners);
        for (size_t first : {left + 1, max(left + 1, size_t{64}), max(left + 1, size_t{128})}) {
            size_t found = index.next(partners, first);
            for (size_t right = first; right < masks.size(); ++right)
                if (masks[left] & masks[right]) {
                    check(found == right, "indexed pairs differ from exhaustive membership test");
                    found = index.next(partners, found + 1);
                }
            check(found == masks.size(), "indexed pairs contain a duplicate or an unrelated pair");
        }
    }
}

static void test_moving_cover_cache() {
    using cavity_filter::Window;
    CavityMemo cache;
    int calculations = 0;
    auto request = [&](size_t form, double c, double s) {
        return cache
            .moving_cover(
                0, form, c, s,
                [&] {
                    ++calculations;
                    return vector<Window>{{{0, 0}, {static_cast<double>(calculations), 1}}};
                },
                nullptr)
            .front()
            .hi.x;
    };
    check(request(0, 1, 0) == 1 && request(0, 1, 0) == 1, "identical moving cover was recomputed");
    check(request(0, 0, 1) == 2, "different angle used the old moving cover");
    check(request(0, nextafter(1., 2.), 0) == 3, "nearby angles were merged");
    check(request(1, 1, 0) == 4, "different form used the old moving cover");
    check(calculations == 4 && cache.stats.moving_cover_cache_hits == 1, "moving cover counters disagree");
}

static void test_local_cover() {
    using namespace cavity_filter;
    const Poly frame{{{0, 0}, {36, 0}, {36, 38}, {0, 38}}, {{{7, 8}, {7, 33}, {19, 33}, {19, 8}}}};
    const auto local = local_rectangles(frame, false);
    check(!local.empty(), "frame had no reusable interior rectangles");
    for (double angle :
         {0., .0000000000001, .17, .7853981633974483, 1.4, 1.5707963267948966, 2.6, 3.5, 5.9}) {
        const CoverRotation transform(cos(angle), sin(angle));
        for (Window source : local) {
            const Window result = transform.rectangle(source);
            if (result.empty())
                continue;
            for (double x : {result.lo.x, result.hi.x})
                for (double y : {result.lo.y, result.hi.y}) {
                    const double u = (transform.c * x + transform.s * y) / transform.norm_squared;
                    const double v = (-transform.s * x + transform.c * y) / transform.norm_squared;
                    check(source.contains({{u, v}, {u, v}}),
                          "transformed rectangle escaped its source material");
                }
        }
    }
    check(local_rectangles(Poly{frame.outer, {}}, true).size() == 1, "rectangle used more than one formula");
}

static void test_constraint_queries() {
    using namespace cavity_filter;
    const Window room{{0, 0}, {16, 16}};
    ConstraintTranslations domain(room, nullptr);
    domain.exclude({{{3, 3}, {9, 9}}}, {{{0, 0}, {2, 2}}});
    check(!domain.possible({4, 4}) && domain.possible({12, 12}), "constraint point query failed");
    check(domain.intersecting_cells({{4, 4}, {6, 6}}) == 0, "covered contact window survived");
    for (Vec2 p : {Vec2{0, 0}, Vec2{16, 16}, Vec2{8, 16}}) {
        const auto first = domain.intersecting_cells({p - Vec2{1, 0}, p});
        const auto second = domain.intersecting_cells({p, p + Vec2{1, 0}});
        check((first & second) != 0, "boundary contact lost its common index cell");
    }
    const vector<Window> supports{{{4, 4}, {4, 12}}};
    ConstraintTranslations with_support(room, &supports);
    check(with_support.possible({4, 8}) && !with_support.possible({4.5, 8}),
          "thin support was not preserved");
    with_support.exclude({{{2, 2}, {8, 10}}}, {{{0, 0}, {2, 2}}});
    check(!with_support.possible({4, 8}) && with_support.possible({4, 11}),
          "support clipping misplaced a barrier");
    ConstraintTranslations covered(room, nullptr);
    const vector<Window> moving{{{0, 0}, {2, 2}}};
    covered.exclude({{{-1, -1}, {8.5, 17}}}, moving);
    covered.exclude({{{9.5, -1}, {17, 17}}}, moving);
    check(covered.empty(), "two blocked regions should clear all index cells");
}

struct Measurement {
    uint64_t equations = 0;
    double seconds = 0;
    vector<Tile> placements;
};

static Measurement measure(Problem problem, const Json& seed, bool filter) {
    problem.cfg.extra["rectangular_cavity_filter"] = filter;
    Model model(problem);
    const auto prior = model.decode(seed);
    Measurement measurement;
    const auto start = chrono::steady_clock::now();
    measurement.placements = model.placements(prior, measurement.equations);
    measurement.seconds = chrono::duration<double>(chrono::steady_clock::now() - start).count();
    cout << (filter ? "screened" : "baseline") << " poses=" << measurement.placements.size()
         << " equations=" << measurement.equations << " seconds=" << measurement.seconds << endl;
    return measurement;
}

static vector<TileKey> pose_keys(const vector<Tile>& tiles) {
    vector<TileKey> keys;
    for (const auto& tile : tiles)
        keys.push_back(tile.exact_key->values);
    sort(keys.begin(), keys.end());
    return keys;
}

static void test_geometric_candidates() {
    const string input = R"JSON({
        "box":{"inner_size_mm":[30,30,6],"max_lid_mm":0},
        "search":{"allow_layers":true,"min_contact_faces":3,"contact_tol_mm":2,
                  "geometric_packing":true,"fitted_contact_bands":true},
        "parts":[
            {"id":"frame","phase":"fixed_box","quantity":1,"geometry":{
                "type":"polygon_extrusion","height_mm":6,
                "outer":[[0,0],[30,0],[30,30],[0,30]],
                "holes":[[[8,8],[8,22],[22,22],[22,8]]]}},
            {"id":"box","phase":"fixed_box","quantity":1,"geometry":{"type":"box","size_mm":[4,6,6]}},
            {"id":"slanted","phase":"fixed_box","quantity":1,"geometry":{
                "type":"polygon_extrusion","height_mm":6,"outer":[[0,0],[4,1],[3,5],[0,3]]}}
        ]
    })JSON";
    const string seed_text = R"JSON([
        {"type_id":"frame","z_mm":0,"height_mm":6,
         "outer_mm":[[0,0],[30,0],[30,30],[0,30]],
         "holes_mm":[[[8,8],[8,22],[22,22],[22,8]]]}
    ])JSON";
    const auto problem = parse_problem(JsonParser(input).parse(), "cavity-filter-test", false);
    const auto seed = JsonParser(seed_text).parse();
    auto baseline = measure(problem, seed, false);
    auto screened = measure(problem, seed, true);
    check(!baseline.placements.empty(), "fixture has no candidates inside its hole");
    check(pose_keys(baseline.placements) == pose_keys(screened.placements),
          "screen changed geometric candidates");

    auto enabled = problem;
    enabled.cfg.extra["rectangular_cavity_filter"] = true;
    enabled.cfg.extra["rank_wide_side_contacts"] = true;
    const Model model(enabled);
    const auto shared = model.decode(seed);
    const auto encoded = model.encode(shared);
    check(json_dump(encoded.a().at(0).at("holes_mm"), 0) == json_dump(seed.a().at(0).at("holes_mm"), 0),
          "checkpoint round trip changed the hole vertices");
    const auto box = find_if(enabled.parts.begin(), enabled.parts.end(),
                             [](const PartType& part) { return part.id == "box"; });
    const auto type = static_cast<size_t>(box - enabled.parts.begin());
    auto sibling = [&](double x, double y) {
        auto placed = shared;
        placed.emplace_back(type, Poly{{{x, y}, {x + 4, y}, {x + 4, y + 6}, {x, y + 6}}, {}}, 0, 6);
        return placed;
    };
    CavityMemo memo;
    auto enumerate = [&](const Layout& placed, CavityMemo* cache) {
        const auto no_deadline = chrono::steady_clock::time_point::max();
        uint64_t equations = 0;
        return model.placements(placed, equations, no_deadline, nullptr, nullptr, false, nullptr, cache);
    };
    const auto first = enumerate(sibling(8, 8), &memo);
    const auto hits = memo.stats.prefix_hits;
    const auto right = sibling(18, 16);
    const auto cached = enumerate(right, &memo);
    check(memo.stats.prefix_hits > hits, "no reuse across siblings");
    check(!first.empty() && !cached.empty(), "sibling fixture lost all candidates");
    check(pose_keys(cached) == pose_keys(enumerate(right, nullptr)),
          "last piece was ignored after prefix reuse");
}

static void test_empty_yaw_reuse() {
    const string input = R"JSON({
        "box":{"inner_size_mm":[12,12,6],"max_lid_mm":0},
        "search":{"allow_layers":true,"min_contact_faces":3,"contact_tol_mm":2,
                  "geometric_packing":true,"fitted_contact_bands":true,
                  "rectangular_cavity_filter":true,"rank_wide_side_contacts":true},
        "parts":[
            {"id":"plug","phase":"fixed_box","quantity":2,"geometry":{"type":"box","size_mm":[12,12,4]}},
            {"id":"card","phase":"fixed_box","quantity":1,"geometry":{"type":"box","size_mm":[2,2,0.01]}}
        ]
    })JSON";
    const auto problem = parse_problem(JsonParser(input).parse(), "empty-yaw-test", false);
    const Model model(problem);
    const size_t plug = model.input.parts[0].id == "plug" ? 0 : 1;
    const size_t card = 1 - plug;
    auto plan = [](double size) {
        return Poly{{{0, 0}, {size, 0}, {size, size}, {0, size}}, {}};
    };
    const Layout base{Tile(plug, plan(12), 0, 4)};
    auto below = [&](double height) {
        auto placed = base;
        placed.emplace_back(card, plan(2), height, .01);
        return placed;
    };
    auto enumerate = [&](const Layout& placed, CavityMemo* cache) {
        const auto limit = chrono::steady_clock::time_point::max();
        uint64_t equations = 0;
        PlacementCursor cursor;
        cursor.single_type = true;
        cursor.after[0] = model.part_priority[plug];
        return model.placements(placed, equations, limit, nullptr, nullptr, false, &cursor, cache);
    };
    CavityMemo memo;
    check(enumerate(below(4.01), &memo).empty(), "box unexpectedly fit through solid plug");
    const auto hits = memo.stats.equivalent_empty_yaws;
    check(enumerate(below(4.02), &memo).empty(), "changed card produced a box candidate");
    check(memo.stats.equivalent_empty_yaws > hits, "no empty orientation was shared across layouts");

    const Layout open{Tile(card, plan(2), 4.02, .01)};
    const auto available = enumerate(open, nullptr);
    check(!available.empty() && pose_keys(enumerate(open, &memo)) == pose_keys(available),
          "changed obstacle footprint reused an invalid proof");
}

static void test_nominal_horizontal_roles() {
    const string input = R"JSON({
        "box":{"inner_size_mm":[24,24,10],"max_lid_mm":0},
        "search":{"allow_layers":true,"min_contact_faces":3,"contact_tol_mm":2,
                  "geometric_packing":true,"nominal_three_contacts":true,
                  "rectangular_cavity_filter":true,"rank_wide_side_contacts":true,
                  "min_down_face_area_mm2":20},
        "parts":[
            {"id":"payload","phase":"fixed_box","quantity":1,"geometry":{"type":"box","size_mm":[8,9,2]}},
            {"id":"shelf","phase":"fixed_box","quantity":1,"geometry":{"type":"box","size_mm":[6,6,1]}}
        ]
    })JSON";
    const auto problem = parse_problem(JsonParser(input).parse(), "nominal-horizontal-test", false);
    const Model model(problem);
    const size_t payload = model.input.parts[0].id == "payload" ? 0 : 1;
    auto shelf = [&](double x, double y) {
        return Layout{Tile(1 - payload, Poly{{{x, y}, {x + 6, y}, {x + 6, y + 6}, {x, y + 6}}, {}}, 3, 1)};
    };
    auto enumerate = [&](const Layout& placed, CavityMemo* cache, const Model& selected) {
        const auto limit = chrono::steady_clock::time_point::max();
        uint64_t equations = 0;
        PlacementCursor cursor;
        cursor.single_type = true;
        cursor.after[0] = selected.part_priority[payload];
        return selected.placements(placed, equations, limit, nullptr, nullptr, false, &cursor, cache);
    };
    const auto middle = shelf(9, 9);
    const auto corner = shelf(0, 0);
    CavityMemo memo;
    auto at_height = [](const vector<Tile>& poses, double z) {
        return any_of(poses.begin(), poses.end(), [&](const Tile& tile) { return tile.z == z; });
    };
    const auto first = enumerate(middle, &memo, model);
    check(!at_height(first, 4), "unreachable shelf produced an upper-layer candidate");
    const auto hits = memo.stats.equivalent_empty_yaws;
    const auto repeated = enumerate(middle, &memo, model);
    check(memo.stats.equivalent_empty_yaws > hits && pose_keys(first) == pose_keys(repeated),
          "equal nominal contact conditions must reuse empty checks without losing poses");
    const auto supported = enumerate(corner, &memo, model);
    check(at_height(supported, 4) && at_height(supported, 1),
          "real upper and lower shelf contacts were lost");
    auto unscreened_problem = problem;
    unscreened_problem.cfg.extra["rectangular_cavity_filter"] = false;
    const Model unscreened(unscreened_problem);
    check(pose_keys(supported) == pose_keys(enumerate(corner, nullptr, unscreened)),
          "horizontal prefilter or cached empty check changed the legal pose set");
    const Model local_cover(problem, true);
    CavityMemo local_memo;
    check(pose_keys(first) == pose_keys(enumerate(middle, &local_memo, local_cover)) &&
              pose_keys(supported) == pose_keys(enumerate(corner, &local_memo, local_cover)),
          "reusable interior rectangles changed nominal legal poses");
    const Model constrained(problem, true, true);
    CavityMemo constraint_memo;
    check(pose_keys(first) == pose_keys(enumerate(middle, &constraint_memo, constrained)) &&
              pose_keys(supported) == pose_keys(enumerate(corner, &constraint_memo, constrained)),
          "constraint queries changed nominal legal poses");
}

static int compare_constraints(const Problem& problem, const Json& seed) {
    const Model baseline(problem, true), constrained(problem, true, true);
    const auto prior = baseline.decode(seed);
    vector<size_t> remaining;
    for (const auto& part : problem.parts)
        remaining.push_back(part.quantity);
    for (const auto& tile : prior)
        --remaining[tile.type];
    auto enumerate = [&](const Model& model, size_t type) {
        Measurement out;
        CavityMemo memo;
        PlacementCursor cursor;
        cursor.single_type = true;
        cursor.after[0] = model.part_priority[type];
        const auto start = chrono::steady_clock::now();
        const auto deadline = start + chrono::seconds(8);
        out.placements =
            model.placements(prior, out.equations, deadline, nullptr, nullptr, false, &cursor, &memo);
        out.seconds = chrono::duration<double>(chrono::steady_clock::now() - start).count();
        return pair{move(out), cursor.finished};
    };
    size_t completed = 0, poses = 0;
    for (size_t type : baseline.lazy_type_order)
        if (remaining[type]) {
            auto [a, done_a] = enumerate(baseline, type);
            auto [b, done_b] = enumerate(constrained, type);
            cout << problem.parts[type].id << " complete=" << done_a << "," << done_b
                 << " poses=" << a.placements.size() << "," << b.placements.size()
                 << " equations=" << a.equations << "," << b.equations << " seconds=" << a.seconds << ","
                 << b.seconds << endl;
            if (!done_a || !done_b)
                continue;
            check(pose_keys(a.placements) == pose_keys(b.placements),
                  "constraint queries changed the real legal pose set");
            ++completed;
            poses += a.placements.size();
            if (completed >= 8 && poses >= 10)
                break;
        }
    cout << "completed_types=" << completed << " equal_legal_poses=" << poses << endl;
    return completed && poses ? 0 : 1;
}

static void test_verified_layout(const char* input, const char* result) {
    const auto problem = parse_problem(parse_json_file(input), input, false);
    Model model(problem);
    model.enable_cavity_exact_prune();
    const auto reference = parse_json_file(result);
    check(reference.at("status").s() == "verified_reference", "expected a verified reference");
    const Layout complete = model.decode(reference.at("placements"));
    check(complete.size() == model.quantity, "expected a complete reference");
    Layout prefix;
    for (const auto& tile : complete) {
        const auto largest = model.largest_remaining_type(prefix);
        check(largest < model.shapes.size(), "missing remaining part in reference");
        if (!model.has_geometric_cavity_room(largest, prefix))
            throw runtime_error("known layout pruned at prefix " + to_string(prefix.size()) +
                                " while checking " + problem.parts[largest].id);
        prefix.push_back(tile);
    }
    cout << "PASS: all " << prefix.size()
         << " prefixes of verified layout retain the largest remaining part\n";
    cout << "cavity_stats=" << json_dump(model.cavity_prune_stats(), 0) << '\n';
}

int main(int argc, char** argv) {
    test_hole();
    test_blocker_union();
    test_cavity_components();
    test_cavity_dimensions();
    test_polygon_cavity();
    test_horizontal_windows();
    test_cell_match_index();
    test_moving_cover_cache();
    test_local_cover();
    test_constraint_queries();
    if (argc == 4 && string_view(argv[1]) == "--verified-layout") {
        test_verified_layout(argv[2], argv[3]);
        return 0;
    }
    if (argc == 1) {
        test_geometric_candidates();
        test_empty_yaw_reuse();
        test_nominal_horizontal_roles();
        cout << "PASS: cavity screen preserves holes and touching, and rejects fully blocked domains\n";
        return 0;
    }
    if (argc != 5)
        return 2;
    auto problem = parse_problem(parse_json_file(argv[1]), argv[1], false);
    const auto result = parse_json_file(argv[2]);
    Json seed = result.at("deepest_partial");
    const size_t depth = stoul(argv[3]);
    check(depth <= seed.a().size(), "missing snapshot depth");
    seed.a().resize(depth);
    const string scope = argv[4];
    if (scope == "constraints")
        return compare_constraints(problem, seed);
    if (scope == "fitted-fixed" || scope == "exact-fixed") {
        for (auto& part : problem.parts)
            if (part.phase == 0)
                part.phase = 2;
        problem.cfg.extra["fitted_contact_fallback_only"] = false;
        problem.cfg.extra["fitted_contact_bands"] = scope == "fitted-fixed";
    }
    cout << "scope=" << scope << " depth=" << depth << endl;
    auto baseline = measure(problem, seed, false);
    auto screened = measure(problem, seed, true);
    check(baseline.placements.size() == screened.placements.size(), "different candidate totals");
    for (size_t i = 0; i < baseline.placements.size(); ++i) {
        const auto& a = baseline.placements[i];
        const auto& b = screened.placements[i];
        check(a.exact_key->values == b.exact_key->values &&
                  a.preferred_side_contacts == b.preferred_side_contacts &&
                  a.side_overlap_score == b.side_overlap_score,
              "different candidate or contact score");
    }
    cout << "PASS: same poses, scores and order\n";
}
