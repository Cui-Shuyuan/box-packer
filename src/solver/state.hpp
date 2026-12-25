// Placements, contact reports and canonical search states.
#pragma once

#include "core/geometry_model.hpp"
#include "input/model.hpp"

#include <cstdint>
#include <string>
#include <vector>

struct Placement {
    int type = -1, version = -1, orient = -1;
    int64_t x_um = 0, y_um = 0, z_um = 0;

    bool operator==(const Placement& other) const {
        return type == other.type && version == other.version && orient == other.orient &&
               x_um == other.x_um && y_um == other.y_um && z_um == other.z_um;
    }
    bool operator<(const Placement& other) const {
        if (type != other.type)
            return type < other.type;
        if (version != other.version)
            return version < other.version;
        if (orient != other.orient)
            return orient < other.orient;
        if (x_um != other.x_um)
            return x_um < other.x_um;
        if (y_um != other.y_um)
            return y_um < other.y_um;
        return z_um < other.z_um;
    }
};

struct ContactEvent {
    std::string faceA, faceB;
    std::vector<Vec3> points;
};

struct ContactReport {
    std::vector<ContactEvent> events;
    int uniqueFaces = 0;
    int uniquePoints = 0;
    bool satisfied = false;
};

struct BoxWall {
    Vec2 inward; // normal of the game-box wall pointing into the usable interior
    Vec2 point;  // a point on the face line
    std::string id;
};

// Canonical graph node. Placements are sorted for the key; witness keeps one
// valid insertion order for final contact validation.
struct State {
    std::vector<Placement> placements;
    std::vector<Placement> witness;
    std::vector<int> remaining;
    int phase = 0;
    std::string key;
    uint64_t hash = 0;
    double max_top = 0;
    double placed_volume = 0;
    double score = 0;
};

double um2mm(int64_t value);
int64_t mm2um(double value);
const OrientedShape& oriented_of(const Problem& problem, const Placement& placement);
Poly world_footprint(const OrientedShape& shape, const Placement& placement);
double oriented_volume(const OrientedShape& shape);
std::vector<Vec2> sample_inside_footprint(const Poly& poly, int maxn = 8);
std::vector<BoxWall> box_walls(const Problem& problem);
std::vector<Vec3> points_on_vertical_overlap(const Vec2& nA, const Vec2& segA0, const Vec2& segA1,
                                             const Vec2& segB0, const Vec2& segB1, double zA0, double zA1,
                                             double zB0, double zB1, const Vec2& posA, const Vec2& posB,
                                             double tol);
ContactReport evaluate_contacts(const Problem& problem, const Placement& placement,
                                const std::vector<Placement>& prior, const SearchConfig& config);
bool placements_collide(const Problem& problem, const Placement& a, const Placement& b, double eps);
bool placement_in_bounds(const Problem& problem, const Placement& placement, double tol);
bool height_allowed(const Problem& problem, double top_z);
std::string pack_i32(int32_t value);
void rebuild_state_key(const Problem& problem, State& state);
State state_from_witness(const Problem& problem, const std::vector<Placement>& witness);
State make_start_state(const Problem& problem);
State make_child_state(const Problem& problem, const State& parent, const Placement& placement);
bool state_complete(const State& state);
