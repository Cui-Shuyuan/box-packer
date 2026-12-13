// Fitted line/arc contour annotations, JSON I/O and curve-profile conversion.
#pragma once

#include "core/geometry_model.hpp"
#include "core/geometry_io.hpp"
#include "core/json.hpp"

#include <cstddef>
#include <string>
#include <vector>

inline constexpr std::size_t MAX_FITTED_PRIMITIVES_PER_PART = 15;

struct ContourFeature {
    enum class Kind { Line, Arc, Circle, Polyline };
    Kind kind = Kind::Polyline;
    std::vector<Vec2> points;
    Vec2 p0{}, p1{};
    Vec2 center{};
    Vec2 arc_start{}, arc_end{};
    double radius = 0;
    double start_angle_deg = 0, end_angle_deg = 0, sweep_deg = 0;
    bool ccw = true;
    double length_mm = 0;
    double max_error_mm = 0;
    bool candidate_anchor = true;
};

struct ContourFeatureSet {
    bool present = false;
    std::string source_schema;
    double tolerance_mm = 0;
    std::vector<ContourFeature> outer;
    std::vector<std::vector<ContourFeature>> holes;
};

bool profile_from_contour_features(const ContourFeatureSet& features,
                                   curve_geom::Profile& profile,
                                   std::string& why);
Json curve_profile_to_json(const curve_geom::Profile& profile);
bool curve_profile_from_json(const Json& value,
                             curve_geom::Profile& profile,
                             std::string& why);
ContourFeatureSet contour_features_from_curve(const curve_geom::Profile& profile);
ContourFeatureSet parse_contour_feature_set(const Json& value,
                                            const std::string& where);
std::size_t contour_feature_primitive_count(const ContourFeatureSet& set);
ContourFeatureSet translated_contour_features(ContourFeatureSet set,
                                              double dx, double dy);
ContourFeatureSet mirrored_contour_features(const ContourFeatureSet& set);
