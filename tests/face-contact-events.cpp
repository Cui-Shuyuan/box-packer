#include <cassert>

#include "face_engine_harness.hpp"

namespace face_tiling {
static void test_contact_events() {
    using namespace contact_events;
    const LineContact x_axis{{0, -20}, {0, 20}, {1, 0}, 0., 0.};
    assert(arc_line_gap({1005, 0}, 1000, 1, x_axis) == 5.);
    assert(arc_line_gap({1010, 0}, 1000, 1, x_axis) == 10.);
    assert(arc_line_gap({-995, 0}, 1000, -1, x_axis) == 5.);
    assert(arc_line_gap({-990, 0}, 1000, -1, x_axis) == 10.);
    assert(radial_gap(995, -1000., 1) == 5.);
    assert(radial_gap(985, -1000., 1) == 15.);

    const vector<ContactPrimitive> moving{CircleContact{{0, 0}, 1}, CircleContact{{4, 0}, 1},
                                          CircleContact{{0, 3}, 1}};
    const vector<ContactPrimitive> fixed{x_axis, LineContact{{-20, 0}, {20, 0}, {0, 1}, 0., 0.},
                                         LineContact{{1.5, -20}, {1.5, 20}, {1, 0}, 1.5, 0.}};
    const Catalog catalog(moving, fixed);
    const array set{&catalog.relations[0], &catalog.relations[4], &catalog.relations[8]};
    size_t found = 0;
    for (const auto turn : triple_rotations(set, catalog.moving, catalog.fixed))
        catalog.at_rotation(set, 3, turn, [&](Rotation r, Vec2 t) {
            assert(abs(r.s + .5) < 1e-8);
            assert(len2(t - Vec2{1, 3}) < 1e-7);
            ++found;
        });
    assert(found == 2); // Same feature IDs, two distinct mathematical roots.

    const Rotation goal{cos(.43), sin(.43)};
    const Vec2 origin{4, 6};
    const Vec2 a = origin + goal.apply({0, 0}), b = origin + goal.apply({4, 0});
    const Vec2 c = origin + goal.apply({0, 3});
    const vector<ContactPrimitive> mixed_targets{
        CircleContact{a - Vec2{3, 0}, 2}, CircleContact{b - Vec2{0, 3}, 2},
        LineContact{{-20, c.y - 1}, {20, c.y - 1}, {0, 1}, c.y - 1, 0.}};
    const Catalog mixed(moving, mixed_targets);
    const array mixed_set{&mixed.relations[0], &mixed.relations[4], &mixed.relations[8]};
    bool reached = false;
    for (const auto turn : triple_rotations(mixed_set, mixed.moving, mixed.fixed))
        mixed.at_rotation(mixed_set, 3, turn, [&](Rotation r, Vec2 t) {
            reached |= abs(r.s - goal.s) < 1e-8 && abs(r.c - goal.c) < 1e-8 && len2(t - origin) < 1e-7;
        });
    assert(reached);

    // A Catalog may outlive the caller's primitive vectors (the layout graph
    // caches catalogs by feature signature).  It must own the primitive
    // storage used by its Feature pointers.
    vector<ContactPrimitive> owner_moving{LineContact{{0, 0}, {4, 0}, {0, -1}, 0., 0.}};
    vector<ContactPrimitive> owner_fixed{LineContact{{0, -5}, {0, 5}, {1, 0}, 0., 0.}};
    auto owned = make_unique<Catalog>(owner_moving, owner_fixed);
    owner_moving.assign(4096, LineContact{{9, 9}, {10, 10}, {1, 0}, 0., 0.});
    owner_fixed.assign(4096, LineContact{{-9, -9}, {-10, -10}, {1, 0}, 0., 0.});
    assert(owned->moving.size() == 1 && owned->fixed.size() == 1);
    assert(owned->relations.size() == 1);
    assert(len2(owned->moving.front().line->p1 - Vec2{4, 0}) < 1e-12);
    assert(len2(owned->fixed.front().line->p1 - Vec2{0, 5}) < 1e-12);
}

static void test_contact_groups() {
    using namespace contact_events;
    const vector<ContactPrimitive> moving{ArcContact{{0, 0}, 1000., PI - .2, PI + .2, .4, true, 1},
                                          ArcContact{{0, 0}, 1000., -.2, .2, .4, true, -1},
                                          LineContact{{0, -1}, {0, 1}, {-1, 0}, 0., 0.}};
    const vector<ContactPrimitive> fixed{LineContact{{0, -10}, {0, 10}, {1, 0}, 0., 0.},
                                         LineContact{{0, 12}, {0, 18}, {1, 0}, 0., 0.}};
    assert((contact_groups::feature_ids(moving) == vector<size_t>{0, 0, 2}));
    const Catalog catalog(moving, fixed);
    const auto convex = catalog.relations[0];
    const auto concave = catalog.relations[2];
    const auto gap = [&](const Relation& r, Vec2 origin) {
        return contact_groups::gap(r, catalog.moving[r.moving], catalog.fixed[r.fixed], {}, origin);
    };
    assert(gap(convex, {1005, 0}) == 5.);
    assert(gap(convex, {1010, 0}) == 10.);
    assert(gap(concave, {-995, 0}) == 5.);
    assert(gap(concave, {-990, 0}) == 10.);
    assert(!gap(convex, {1005, 11}));
    assert(gap(catalog.relations[1], {1005, 13}) == 5.);

    // Keep the nearest feasible concave position: the exact root is outside
    // the allowed slide, so the open gap is minimal at its legal end.
    const Vec2 origin{-1000, 0}, direction{1, 0};
    vector<double> events{3., 11.};
    contact_groups::slide_events(concave, catalog.moving[1], catalog.fixed[0], {}, origin, direction, events);
    assert(find(events.begin(), events.end(), 0.) != events.end());
    double nearest = numeric_limits<double>::infinity();
    for (const double t : events)
        if (t >= 3. && t <= 11.)
            nearest = min(nearest, *gap(concave, origin + direction * t));
    assert(nearest == 3.);
}

static Form reflected_form(const Form& front) {
    Form back = front;
    const auto reflect = [](auto& ring) {
        for (auto& p : ring)
            p.x = -p.x;
        reverse(ring.begin(), ring.end());
    };
    reflect(back.poly.outer);
    for (auto& hole : back.poly.holes)
        reflect(hole);
    back.contour_features =
        make_shared<ContourFeatureSet>(mirrored_contour_features(*front.contour_features));
    return back;
}

static void test_flip_equivalence() {
    using Kind = ContourFeature::Kind;
    using contact_groups::same_fitted_form;
    const auto line = [](Vec2 a, Vec2 b) {
        ContourFeature f;
        f.kind = Kind::Line;
        f.p0 = a;
        f.p1 = b;
        return f;
    };
    const auto ring_features = [&](const vector<Vec2>& p) {
        vector<ContourFeature> lines;
        for (size_t i = 0; i < p.size(); ++i)
            lines.push_back(line(p[i], p[(i + 1) % p.size()]));
        return lines;
    };
    Form rectangle{Poly{{{0, 0}, {20, 0}, {20, 9}, {0, 9}}, {}}, 5.};
    for (auto& p : rectangle.poly.outer)
        p = rotate_vec2(p, cos(.37), sin(.37)) + Vec2{32, 8};
    auto features = make_shared<ContourFeatureSet>();
    features->present = true;
    features->outer = ring_features(rectangle.poly.outer);
    rectangle.contour_features = features;
    assert(same_fitted_form(rectangle, reflected_form(rectangle)));

    rectangle.poly.outer[2].x += 1e-8;
    features->outer = ring_features(rectangle.poly.outer);
    assert(!same_fitted_form(rectangle, reflected_form(rectangle)));

    Form board{Poly{{{0, 0}, {20, 0}, {20, 10}, {0, 10}},
                    {{{2, 1}, {2, 3}, {4, 3}, {4, 1}}, {{16, 1}, {16, 3}, {18, 3}, {18, 1}}}},
               5.};
    auto holes = make_shared<ContourFeatureSet>();
    holes->present = true;
    holes->outer = ring_features(board.poly.outer);
    for (const auto& hole : board.poly.holes)
        holes->holes.push_back(ring_features(hole));
    board.contour_features = holes;
    assert(same_fitted_form(board, reflected_form(board)));
    board.poly.holes[1].front().x += 1e-8;
    holes->holes[1] = ring_features(board.poly.holes[1]);
    assert(!same_fitted_form(board, reflected_form(board)));

    Form rounded{Poly{{{0, -2}, {2, 0}, {0, 2}}, {}}, 1.};
    auto curves = make_shared<ContourFeatureSet>();
    curves->present = true;
    ContourFeature arc;
    arc.kind = Kind::Arc;
    arc.radius = 2.;
    arc.start_angle_deg = -90.;
    arc.sweep_deg = 180.;
    arc.arc_start = {0, -2};
    arc.arc_end = {0, 2};
    curves->outer = {arc, line({0, 2}, {0, -2})};
    rounded.contour_features = curves;
    const auto mirrored = reflected_form(rounded);
    assert(same_fitted_form(rounded, mirrored));
    // Same fitted-poly proxy but a different continuous arc.
    curves->outer.front().sweep_deg -= 1e-8;
    assert(!same_fitted_form(rounded, mirrored));
}

static void test_angular_collision_proof() {
    using namespace contact_paths;
    const vector<Vec2> witnesses{{0., 0.}};
    const vector<Window> solid{{{2., 2.}, {4., 4.}}};
    const InteriorBlockers blockers(solid, {10., 10.});
    const Path wholly_blocked{Wave{3., .2, 0.}, Wave{3., 0., .2}};
    assert(blockers.possible_angles({{0., pi2}}, wholly_blocked, witnesses).empty());

    const Path partial{Wave{3., 1.1, 0.}, Wave{3., 0., 0.}};
    const auto remaining = blockers.possible_angles({{0., PI}}, partial, witnesses);
    assert(!remaining.empty());
    assert(contains_angle(remaining, 0.) && contains_angle(remaining, PI));
    assert(!contains_angle(remaining, PI * .5));
    for (int i = 0; i <= 360; ++i) {
        const double angle = i * PI / 360.;
        if (!blockers.blocks_pose({}, partial.at(angle), witnesses))
            assert(contains_angle(remaining, angle));
    }

    // A window can prove a moving point is inside a solid but not inside
    // the hole of a fitted polygon.
    const Poly ring{{{1, 1}, {9, 1}, {9, 9}, {1, 9}}, {{{3, 3}, {3, 7}, {7, 7}, {7, 3}}}};
    auto cover = cavity_filter::local_rectangles(ring, false);
    for (auto& window : cover)
        window = window.padded(-cavity_filter::margin);
    const InteriorBlockers perforated(cover, {10., 10.});
    assert(!perforated.blocks_pose({}, Vec2{5., 5.}, witnesses));
    assert(perforated.blocks_pose({}, Vec2{2., 5.}, witnesses));
}

static void test_contact_paths() {
    using namespace contact_paths;
    auto angles = intersection(interval(-.4, .4), {{0., .7}, {pi2 - .2, pi2}});
    assert(angles.size() == 2);
    assert(contains_angle(angles, -.15) && !contains_angle(angles, -.3));
    clip(angles, Wave{0., 1., 0.}, .96, .999);
    assert(contains_angle(angles, .2) && !contains_angle(angles, 0.));

    const vector<ContactPrimitive> moving{CircleContact{{0, 0}, 1.}, CircleContact{{4, 0}, 1.}};
    const vector<ContactPrimitive> fixed{LineContact{{0, -20}, {0, 20}, {1, 0}, 0., 0.},
                                         LineContact{{-20, 0}, {20, 0}, {0, 1}, 0., 0.},
                                         LineContact{{5, -20}, {5, 20}, {1, 0}, 5., 0.}};
    const Catalog catalog(moving, fixed);
    assert(fixes_translation(catalog, 0, 4));
    const auto path = between(catalog, 0, 4);
    const double angle = .2;
    const contact_events::Rotation turn{cos(angle), sin(angle)};
    const auto [a, b] = pair{catalog.relations[0], catalog.relations[4]};
    const Vec2 origin = path.at(angle);
    for (const auto& r : {a, b})
        assert(
            contact_events::valid_contact(r, catalog.moving[r.moving], catalog.fixed[r.fixed], turn, origin));
    const auto& third = catalog.relations[5];
    vector<double> roots;
    arc_clearance(path, third, catalog.moving[third.moving], catalog.fixed[third.fixed]).roots(0., roots);
    assert(roots.empty()); // radius 4 falls short of the third plane at every heading
    Angles open{{0., 1.}};
    remove_rectangle(open, Path{Wave{0., 0., 1.}, Wave{}}, Window{{.1, -.1}, {.6, .1}});
    assert(contains_angle(open, .02) && !contains_angle(open, .4) && contains_angle(open, .9));
    const vector<ContactPrimitive> remote{fixed.front(), CircleContact{{50, 0}, 2.}};
    const Catalog mixed(moving, remote);
    auto same_pose = interval(0., pi2);
    intersect_loci(same_pose, mixed, 0, 3);
    assert(same_pose.empty());
}

static void test_support_hull_preserves_extrema() {
    const vector<Vec2> square{{0., 0.}, {1., 0.}, {1., 1.}, {0., 1.}};
    auto points = square;
    points.insert(points.end(), {{.5, .5}, {.7, .6}, {.5, 0.}, {1., 1.}});
    const auto hull = convex_hull_vertices(points);
    assert(hull.size() < points.size());
    for (const auto corner : square)
        assert(any_of(hull.begin(), hull.end(), [&](Vec2 p) { return p.x == corner.x && p.y == corner.y; }));
    points = {{0., 0.}, {1., -1e-13}, {2., 0.}, {2., 1.}, {0., 1.}, {1., .5}};
    const auto nearly_flat = convex_hull_vertices(points);
    for (int i = 0; i < 128; ++i) {
        const double yaw = 2. * PI * i / 128.;
        const Vec2 axis{cos(yaw), sin(yaw)};
        const auto support = [&](const vector<Vec2>& vertices) {
            double maximum = -numeric_limits<double>::infinity();
            for (auto p : vertices)
                maximum = max(maximum, dot2(p, axis));
            return maximum;
        };
        assert(support(nearly_flat) == support(points));
    }
}

static void test_mixed_contact_envelopes() {
    using namespace contact_paths;
    const vector<ContactPrimitive> moving{CircleContact{{0., 0.}, 2.}, CircleContact{{3., 1.}, 3.},
                                          LineContact{{-3., 1.}, {4., 1.}, {0., -1.}, -1., 0.}};
    const vector<ContactPrimitive> fixed{LineContact{{0., -20.}, {0., 20.}, {1., 0.}, 0., 0.},
                                         LineContact{{-20., 0.}, {20., 0.}, {0., 1.}, 0., 0.},
                                         CircleContact{{2., 4.}, 4.}, CircleContact{{6., 3.}, 3.}};
    const Catalog catalog(moving, fixed);
    const Window fallback{{-100., -100.}, {100., 100.}};
    array<size_t, 3> intersections{};
    for (size_t i = 0; i < catalog.curved.size(); ++i)
        for (size_t j = i + 1; j < catalog.curved.size(); ++j) {
            const auto a = motion_locus(catalog, catalog.curved[i]),
                       b = motion_locus(catalog, catalog.curved[j]);
            const auto& ra = catalog.relations[catalog.curved[i]];
            const auto& rb = catalog.relations[catalog.curved[j]];
            for (const double angle : {.17, .41, .72, 1.4, 3.1, 5.8}) {
                const Rotation turn{cos(angle), sin(angle)};
                const auto p =
                    contact_events::locus(ra, catalog.moving[ra.moving], catalog.fixed[ra.fixed], turn);
                const auto q =
                    contact_events::locus(rb, catalog.moving[rb.moving], catalog.fixed[rb.fixed], turn);
                const auto boxes = pair_bounds(a, b, {angle - .021, angle + .039}, fallback);
                for (const auto t : solve_contact_loci(p, q)) {
                    ++intersections[static_cast<size_t>(a.circle) + static_cast<size_t>(b.circle)];
                    assert(any_of(boxes.boxes.begin(), boxes.boxes.begin() + boxes.count,
                                  [&](const Window& w) { return w.padded(margin).contains({t, t}); }));
                }
            }
        }
    assert(all_of(intersections.begin(), intersections.end(), [](size_t n) { return n > 0; }));

    const Poly square{{{0, 0}, {4, 0}, {4, 4}, {0, 4}}, {}};
    const vector<Vec2> witnesses{{2, 2}};
    const vector<Window> occupied{{{-.1, -.1}, {20.1, 20.1}}}, no_support;
    const InteriorBlockers interior(occupied, {20., 20.});
    Reachable blocked(catalog, square.outer, {20., 20.}, witnesses, interior, no_support, 0.);

    assert(blocked.pair_regions(0, 5, {{0., 2 * PI}}).empty());
    assert(blocked.center_region(0).empty());
    CenterRegion left{}, right{};
    left.mask = 1;
    right.mask = 2;
    left.windows[0] = right.windows[1] = {{0., 0.}, {20., 20.}};
    assert(blocked.shared_centers(0, 5, left, right).empty());
    assert(Reachable::center_possible(left, {4., 4.}, .1));
    assert(!Reachable::center_possible(left, {4., 4.}, .7));
}

static void test_guarded_slide_sweep() {
    const Poly piece{{{0., 0.}, {2., 0.}, {2., 2.}, {0., 2.}}, {}};
    const Poly obstacle{{{4., 0.}, {6., 0.}, {6., 2.}, {4., 2.}}, {}};
    const Layout prior{Tile(0, obstacle, 0., 2.)};
    const Model::Slide slide{{0., 0.}, {1., 0.}, {0., 8.}};
    constexpr double guard = 4e-6;
    const auto free = Model::collision_free_ranges(piece, slide, 0., 2., prior, guard);
    assert(free.size() == 2);
    assert(abs(free[0].second - (2. + guard)) < 1e-9);
    assert(abs(free[1].first - (6. - guard)) < 1e-9);
}

static void test_finite_second_contact() {
    using namespace contact_paths;
    const vector<ContactPrimitive> moving{CircleContact{{0., 0.}, 1.}};
    const vector<ContactPrimitive> fixed{LineContact{{5., 0.}, {5., 4.}, {-1., 0.}, -5., 0.}};
    const Catalog catalog(moving, fixed);
    const auto& relation = catalog.relations.front();
    Range inside{0., 10.};
    assert(finite_slide(inside, relation, catalog.moving[0], catalog.fixed[0], {}, {0., 2.}, {1., 0.}));
    Range outside{0., 10.};
    assert(!finite_slide(outside, relation, catalog.moving[0], catalog.fixed[0], {}, {0., 6.}, {1., 0.}));
}

static void test_axis_aligned_box_headings() {
    using namespace contact_events;
    const vector<ContactPrimitive> side{LineContact{{0., 0.}, {20., 0.}, {0., -1.}, 0., 0.}};
    const Vec2 diagonal{sqrt(.5), sqrt(.5)};
    const vector<ContactPrimitive> targets{LineContact{{-10., 10.}, {10., -10.}, diagonal, 0., 0.},
                                           CircleContact{{20., 20.}, 5.}};
    const Catalog box_contacts(side, targets, true);
    assert(box_contacts.curved.empty());
    assert(box_contacts.locks.size() == 3);
    for (const auto& lock : box_contacts.locks)
        assert((lock.turn.c == 1. && lock.turn.s == 0.) || (lock.turn.c == 0. && lock.turn.s == 1.));
    assert(valid_contact(box_contacts.relations[0], box_contacts.moving[0], box_contacts.fixed[0], {}, {}));

    auto problem = parse_problem(JsonParser(R"({
        "box":{"inner_size_mm":[60,60,20],"max_lid_mm":0},
        "search":{"allow_layers":true,"angles_deg":[45]},
        "parts":[
            {"id":"box","phase":"fixed_box","quantity":1,
             "geometry":{"type":"box","size_mm":[20,12,10]}},
            {"id":"panel","phase":"public_board","quantity":1,
             "geometry":{"type":"polygon_extrusion","outer":[[0,0],[20,0],[0,12]],"height_mm":2}}
        ]
    })")
                                     .parse(),
                                 "<box-heading-test>", true);
    const auto& orientations = problem.parts[0].versions[0].orientations;
    assert(orientations.size() == 6);
    for (const auto& orientation : orientations)
        assert(abs(poly_area_abs(orientation.footprint) - orientation.bboxW * orientation.bboxD) < 1e-7);

    Model model(problem);
    for (const auto& [c, s] : box_planar_headings) {
        auto world = Model::rotate(model.shapes[0].front().poly, c, s);
        for (auto& p : world.outer)
            p = p + Vec2{25., 25.};
        assert(model.fits(Tile(0, move(world), 0., model.shapes[0].front().height), {}));
    }
    for (size_t type = 0; type < 2; ++type) {
        const auto& form = model.shapes[type].front();
        auto world = Model::rotate(form.poly, sqrt(.5), sqrt(.5));
        for (auto& p : world.outer)
            p = p + Vec2{25., 25.};
        assert(model.fits(Tile(type, move(world), 0., form.height), {}) == (type == 1));
    }
}

static void test_exact_flip_creates_one_search_form() {
    auto problem = parse_problem(JsonParser(R"({
        "box":{"inner_size_mm":[50,40,10],"max_lid_mm":0},
        "search":{"allow_layers":true,"use_contour_features":true},
        "parts":[
            {"id":"symmetric","phase":"public_board","quantity":1,"geometry":{
                "type":"polygon_extrusion","outer":[[0,0],[20,0],[20,10],[0,10]],"height_mm":2}},
            {"id":"asymmetric","phase":"public_board","quantity":1,"geometry":{
                "type":"polygon_extrusion","outer":[[0,0],[20,0],[20,10],[0.001,10]],"height_mm":2}}
        ]
    })")
                                     .parse(),
                                 "<exact-flip-search-forms>", false);
    for (auto& part : problem.parts) {
        auto& shape = part.versions.front().shape;
        auto& features = shape.contour_features;
        features.present = true;
        const auto& outer = shape.base_poly.outer;
        for (size_t i = 0; i < outer.size(); ++i) {
            ContourFeature line;
            line.kind = ContourFeature::Kind::Line;
            line.p0 = outer[i];
            line.p1 = outer[(i + 1) % outer.size()];
            features.outer.push_back(line);
        }
    }
    Model groups(problem, false, false, true);
    assert(groups.shapes[0].size() == 1 && groups.shapes[0][0].covers_equivalent_flip);
    assert(groups.shapes[1].size() == 2 && !groups.shapes[1][0].covers_equivalent_flip);
    const auto& form = groups.shapes[0][0];
    assert(form.contact_faces && form.contact_faces->top_support);
    assert(form.contact_faces->lateral.size() == 4 && form.contact_faces->lateral_ids.size() == 4);
    Tile placed(0, form.poly, 0., form.height);
    placed.has_profile_pose = true;
    placed.profile_c = 1.;
    assert(groups.accepts_top_contact(placed) && groups.target_contact_primitives(placed).size() == 4);
    const Json roles = groups.contact_face_roles();
    assert(roles[0].at("forms")[0].at("placed_support_face").s() == "top");
    assert(roles[0].at("forms")[0].at("moving_support_face").s() == "bottom");

    Model legacy(problem);
    assert(legacy.shapes[0].size() == 2); // Legacy form indices are unchanged.
}

static void test_single_contact_placement() {
    auto pb = parse_problem(JsonParser(R"({
        "box":{"inner_size_mm":[30,30,10],"max_lid_mm":0},
        "search":{"allow_layers":true,"geometric_packing":true,"min_contact_faces":3,
                  "nominal_three_contacts":true,"batch_by_part":true,"first_solution_only":true},
        "parts":[
            {"id":"stand","phase":"fixed_box","quantity":1,
             "geometry":{"type":"box","size_mm":[9,5,5]}},
            {"id":"probe","phase":"fixed_box","quantity":1,
             "geometry":{"type":"box","size_mm":[5,5,5]}}
        ]
    })")
                                .parse(),
                            "<contact-groups>", false);
    Model model(pb, false, false);
    model.use_contact_events = model.use_contact_groups = true;
    const Tile stand(0, Poly{{{3, 12}, {12, 12}, {12, 17}, {3, 17}}, {}}, 0., 5.);
    PlacementCursor cursor;
    cursor.single_type = true;
    cursor.after[0] = model.part_priority[1];
    uint64_t equations = 0;
    const auto deadline = chrono::steady_clock::now() + chrono::seconds(2);
    vector<Tile> candidates;
    bool published_before_finish = false;
    do {
        auto batch = model.placements_from_contact_events({stand}, equations, deadline, nullptr, nullptr,
                                                          cursor, nullptr, nullptr);
        published_before_finish |= !cursor.finished && !batch.empty();
        candidates.insert(candidates.end(), make_move_iterator(batch.begin()),
                          make_move_iterator(batch.end()));
    } while (!cursor.finished && chrono::steady_clock::now() < deadline);
    assert(cursor.finished);
    assert(published_before_finish);
    const auto upper = count_if(candidates.begin(), candidates.end(),
                                [](const Tile& tile) { return abs(tile.z - 5.) < 1e-9; });
    assert(upper == 1);
    const auto& closest = *find_if(candidates.begin(), candidates.end(),
                                   [](const Tile& tile) { return abs(tile.z - 5.) < 1e-9; });
    assert(closest.preferred_side_contacts == 1);
    assert(abs(closest.lo.x) < 1e-6 && abs(closest.lo.y - 8.25) < 1e-6);
    assert(closest.third_gap && abs(*closest.third_gap - 8.25) < 1e-6);
}
}

int main() {
    face_tiling::test_contact_events();
    face_tiling::test_contact_groups();
    face_tiling::test_flip_equivalence();
    face_tiling::test_contact_paths();
    face_tiling::test_angular_collision_proof();
    face_tiling::test_support_hull_preserves_extrema();
    face_tiling::test_mixed_contact_envelopes();
    face_tiling::test_guarded_slide_sweep();
    face_tiling::test_finite_second_contact();
    face_tiling::test_axis_aligned_box_headings();
    face_tiling::test_exact_flip_creates_one_search_form();
    face_tiling::test_single_contact_placement();
}
