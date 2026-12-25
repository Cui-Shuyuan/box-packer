// Shared scalar/vector geometry types used by the packing kernel.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <utility>

inline constexpr double PI = 3.141592653589793238462643383279502884;
inline constexpr int64_t UM_PER_MM = 1000000; // integer coordinates: 1e-6 mm

struct Vec2 {
    double x = 0, y = 0;
    Vec2() = default;
    Vec2(double a, double b) : x(a), y(b) {}
    Vec2 operator+(const Vec2& o) const {
        return {x + o.x, y + o.y};
    }
    Vec2 operator-(const Vec2& o) const {
        return {x - o.x, y - o.y};
    }
    Vec2 operator*(double s) const {
        return {x * s, y * s};
    }
    Vec2 operator/(double s) const {
        return {x / s, y / s};
    }
};

inline double dot2(const Vec2& a, const Vec2& b) {
    return a.x * b.x + a.y * b.y;
}
inline double cross2(const Vec2& a, const Vec2& b) {
    return a.x * b.y - a.y * b.x;
}
inline double len2(const Vec2& a) {
    return std::sqrt(dot2(a, a));
}
inline double dist2(const Vec2& a, const Vec2& b) {
    return len2(a - b);
}
inline Vec2 perp_left(const Vec2& a) {
    return {-a.y, a.x};
}
inline Vec2 perp_right(const Vec2& a) {
    return {a.y, -a.x};
}

struct Vec3 {
    double x = 0, y = 0, z = 0;
    Vec3() = default;
    Vec3(double a, double b, double c) : x(a), y(b), z(c) {}
    Vec3 operator+(const Vec3& o) const {
        return {x + o.x, y + o.y, z + o.z};
    }
    Vec3 operator-(const Vec3& o) const {
        return {x - o.x, y - o.y, z - o.z};
    }
    Vec3 operator*(double s) const {
        return {x * s, y * s, z * s};
    }
};

inline double dot3(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
inline double len3(const Vec3& a) {
    return std::sqrt(dot3(a, a));
}
inline double dist3(const Vec3& a, const Vec3& b) {
    return len3(a - b);
}

// Opposite headings have the same rectangular footprint.
inline constexpr std::array<std::pair<double, double>, 2> box_planar_headings{{{1., 0.}, {0., 1.}}};
