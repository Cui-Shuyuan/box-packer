// Typed line/arc contact primitives, side faces and planar contact loci.
#pragma once

#include "core/geometry_model.hpp"

#include <utility>
#include <variant>
#include <vector>

inline constexpr double GEOM_EPS = 1e-9;

struct SideFace {
    Vec2 normal;      // outward normal in footprint XY
    Vec2 a, b;        // finite segment of the face in footprint coordinates
    double offset = 0; // normal dot x = offset
    double fit_error = 0;
};

// Typed candidate-generation contacts. These are deliberately independent of
// Poly: fitted line/arc/circle primitives steer candidate generation, while
// every final bounds/collision/support check continues to use the exact
// outer/holes polygon geometry.
struct LineContact {
    Vec2 p0{}, p1{};
    Vec2 normal{};
    double offset = 0;
    double max_error = 0;
};

struct ArcContact {
    Vec2 center{};
    double radius = 0;
    double start_angle = 0; // radians, same convention as atan2(y,x)
    double end_angle = 0;
    double sweep = 0;       // signed radians
    bool ccw = true;
    int side = 1;
    double max_error = 0;
};

struct CircleContact {
    Vec2 center{};
    double radius = 0;
    int side = 1;
    double max_error = 0;
};

using ContactPrimitive = std::variant<LineContact, ArcContact, CircleContact>;

double wrap_angle_0_2pi(double angle);
bool angle_on_arc(double angle, const ArcContact& arc, double angular_slack = 1e-7);
std::pair<Vec2, Vec2> contact_primitive_bounds(const ContactPrimitive& primitive);
ArcContact arc_normal_span(ArcContact arc);
bool arc_normal_spans_can_oppose(const ArcContact& first, const ArcContact& second,
                                 double angular_slack);
Vec2 rotate_vec2(Vec2 point, double c, double s);
Vec2 unrotate_vec2(Vec2 point, double c, double s);
ContactPrimitive transform_contact(const ContactPrimitive& primitive,
                                   double c, double s, Vec2 origin);

// A single algebraic contact constraint on the unknown translation t.
//
//   Line:   normal dot t = offset
//   Circle: |t - center| = radius
//
// Pair solving is the common kernel for line-line, line-arc, arc-line,
// arc-arc, circle-line, circle-arc and circle-circle candidates.
struct ContactLocus {
    enum class Kind { Line, Circle };
    Kind kind = Kind::Line;
    Vec2 normal{};
    double offset = 0;
    Vec2 center{};
    double radius = 0;

    static ContactLocus line(Vec2 normal, double offset) {
        ContactLocus out;
        out.kind = Kind::Line;
        const double length = len2(normal);
        if (length > GEOM_EPS) {
            normal = normal / length;
            offset /= length;
        }
        out.normal = normal;
        out.offset = offset;
        return out;
    }
    static ContactLocus circle(Vec2 center, double radius) {
        ContactLocus out;
        out.kind = Kind::Circle;
        out.center = center;
        out.radius = radius;
        return out;
    }
};

std::vector<Vec2> solve_contact_loci(const ContactLocus& first,
                                     const ContactLocus& second);
std::vector<SideFace> build_side_faces(const Poly& poly);
