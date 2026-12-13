// Parsing helpers between the JSON DOM and shared geometry value types.
#pragma once

#include "core/geometry_types.hpp"
#include "core/json.hpp"

#include <string>
#include <vector>

Vec3 read_size3(const Json& value, const std::string& where);
std::vector<Vec2> read_points(const Json& value, const std::string& where);
