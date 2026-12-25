// Small deterministic formatting helpers shared by model and output code.
#pragma once

#include "core/geometry_model.hpp"

#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>

inline std::string fmt_num(double value) {
    if (std::fabs(value) < 5e-13)
        value = 0;
    std::ostringstream out;
    out << std::setprecision(12) << value;
    return out.str();
}

inline std::string poly_key(const Poly& poly, double height) {
    std::ostringstream out;
    out << "h" << fmt_num(height) << ";o";
    for (const auto& point : poly.outer)
        out << fmt_num(point.x) << "," << fmt_num(point.y) << ";";
    out << "H";
    for (const auto& hole : poly.holes) {
        out << "[";
        for (const auto& point : hole)
            out << fmt_num(point.x) << "," << fmt_num(point.y) << ";";
        out << "]";
    }
    return out.str();
}
