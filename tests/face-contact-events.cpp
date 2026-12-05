#include <cassert>

#define main packer_cli_main
#include "../src/main.cpp"
#undef main

namespace face_tiling {
static void test_contact_events() {
    using namespace contact_events;
    const LineContact x_axis{{0,-20},{0,20},{1,0},0.,0.};
    assert(arc_line_gap({1005,0},1000,1,x_axis)==5.);
    assert(arc_line_gap({1010,0},1000,1,x_axis)==10.);
    assert(arc_line_gap({-995,0},1000,-1,x_axis)==5.);
    assert(arc_line_gap({-990,0},1000,-1,x_axis)==10.);
    assert(radial_gap(995,-1000.,1)==5.);
    assert(radial_gap(985,-1000.,1)==15.);

    const vector<ContactPrimitive> moving{
        CircleContact{{0,0},1},CircleContact{{4,0},1},CircleContact{{0,3},1}};
    const vector<ContactPrimitive> fixed{
        x_axis,LineContact{{-20,0},{20,0},{0,1},0.,0.},
        LineContact{{1.5,-20},{1.5,20},{1,0},1.5,0.}};
    const Catalog catalog(moving,fixed);
    const array set{&catalog.relations[0],&catalog.relations[4],&catalog.relations[8]};
    size_t found=0;
    for (const auto turn : triple_rotations(set,catalog.moving,catalog.fixed))
        catalog.at_rotation(set,3,turn,[&](Rotation r,Vec2 t) {
            assert(abs(r.s+.5)<1e-8);
            assert(len2(t-Vec2{1,3})<1e-7);
            ++found;
        });
    assert(found==2); // Same feature IDs, two distinct mathematical roots.

    const Rotation goal{cos(.43),sin(.43)};
    const Vec2 origin{4,6};
    const Vec2 a=origin+goal.apply({0,0}), b=origin+goal.apply({4,0});
    const Vec2 c=origin+goal.apply({0,3});
    const vector<ContactPrimitive> mixed_targets{
        CircleContact{a-Vec2{3,0},2},CircleContact{b-Vec2{0,3},2},
        LineContact{{-20,c.y-1},{20,c.y-1},{0,1},c.y-1,0.}};
    const Catalog mixed(moving,mixed_targets);
    const array mixed_set{&mixed.relations[0],&mixed.relations[4],&mixed.relations[8]};
    bool reached=false;
    for (const auto turn : triple_rotations(mixed_set,mixed.moving,mixed.fixed))
        mixed.at_rotation(mixed_set,3,turn,[&](Rotation r,Vec2 t) {
            reached|=abs(r.s-goal.s)<1e-8 && abs(r.c-goal.c)<1e-8 && len2(t-origin)<1e-7;
        });
    assert(reached);
}
}

int main() {
    face_tiling::test_contact_events();
}
