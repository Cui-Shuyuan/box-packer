#include "geometry_io.hpp"

#include <cmath>
#include <stdexcept>

using namespace std;

Vec3 read_size3(const Json& j, const string& where) {
    if (!j.is_arr() || j.a().size() != 3)
        throw runtime_error("INVALID: " + where + " must be [x,y,z]");
    Vec3 v(j.a()[0].n(), j.a()[1].n(), j.a()[2].n());
    if (v.x <= 0 || v.y <= 0 || v.z <= 0 ||
        !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z))
        throw runtime_error("INVALID: " + where + " dimensions must be finite and >0");
    return v;
}

vector<Vec2> read_points(const Json& j, const string& where) {
    if (!j.is_arr())
        throw runtime_error("INVALID: " + where + " must be array of [x,y]");
    vector<Vec2> points;
    for (const auto& q : j.a()) {
        if (!q.is_arr() || q.a().size() != 2)
            throw runtime_error("INVALID: " + where + " point must be [x,y]");
        points.push_back({q.a()[0].n(), q.a()[1].n()});
    }
    return points;
}
