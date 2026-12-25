// Fitted line/arc contour annotations and curve-profile conversion.
#include "contour_geometry.hpp"

#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

using namespace std;

// Optional source annotations for polygon extrusions. They are used to build
// the authoritative line/arc CurveProfile, not as hints over a polygon model.
// The point cache in Poly is derived from the profile for acceleration only.

// Convert one fitted feature ring into authoritative line/arc edges. The source
// polygon is still retained as a derived point cache, but the fitted features
// become the boundary representation used by the exact curve predicates.
static bool feature_ring_to_curve(const vector<ContourFeature>& features, curve_geom::Ring& ring,
                                  double connection_tolerance, string& why) {
    ring.edges.clear();
    if (features.empty()) {
        why = "empty feature ring";
        return false;
    }
    auto append_edge = [&](curve_geom::Edge e) -> bool {
        if (e.is_line() && dist2(e.a, e.b) <= 1e-10)
            return true;
        if (!ring.edges.empty()) {
            const double gap = dist2(ring.edges.back().b, e.a);
            if (gap > connection_tolerance + 1e-7) {
                why = "non-contiguous fitted features (gap " + to_string(gap) + " mm)";
                return false;
            }
            if (gap > 1e-9)
                ring.edges.push_back(curve_geom::Edge::line(ring.edges.back().b, e.a));
        }
        ring.edges.push_back(e);
        return true;
    };
    for (const auto& f : features) {
        if (f.kind == ContourFeature::Kind::Line) {
            if (!append_edge(curve_geom::Edge::line(f.p0, f.p1)))
                return false;
        } else if (f.kind == ContourFeature::Kind::Polyline) {
            for (size_t i = 1; i < f.points.size(); ++i)
                if (!append_edge(curve_geom::Edge::line(f.points[i - 1], f.points[i])))
                    return false;
        } else if (f.kind == ContourFeature::Kind::Arc || f.kind == ContourFeature::Kind::Circle) {
            double sweep = f.sweep_deg * curve_geom::cg_pi / 180.0;
            if (f.kind == ContourFeature::Kind::Circle && fabs(sweep) < 2.0 * curve_geom::cg_pi - 1e-8)
                sweep = (f.ccw ? 1.0 : -1.0) * 2.0 * curve_geom::cg_pi;
            if (!(f.radius > 0) || !isfinite(f.radius) || !isfinite(sweep) || fabs(sweep) <= 1e-10) {
                why = "degenerate fitted arc";
                return false;
            }
            curve_geom::Edge e = curve_geom::Edge::arc(f.center, f.radius,
                                                       f.start_angle_deg * curve_geom::cg_pi / 180.0, sweep);
            if (!append_edge(e))
                return false;
        } else {
            why = "unsupported feature kind";
            return false;
        }
    }
    if (ring.edges.empty()) {
        why = "no non-degenerate fitted edges";
        return false;
    }
    const double gap = dist2(ring.edges.back().b, ring.edges.front().a);
    if (gap > connection_tolerance + 1e-7) {
        why = "fitted ring is not closed (gap " + to_string(gap) + " mm)";
        return false;
    }
    if (gap > 1e-9)
        ring.edges.push_back(curve_geom::Edge::line(ring.edges.back().b, ring.edges.front().a));
    if (ring.edges.size() < 1 || fabs(ring.signed_area()) <= 1e-8) {
        why = "fitted ring has zero area";
        return false;
    }
    return true;
}

bool profile_from_contour_features(const ContourFeatureSet& features, curve_geom::Profile& profile,
                                   string& why) {
    if (!features.present) {
        why = "no fitted features";
        return false;
    }
    const double tol = max(1e-5, features.tolerance_mm * 1.5 + 1e-5);
    profile = curve_geom::Profile{};
    profile.fit_tolerance_mm = features.tolerance_mm;
    profile.source_has_arcs = false;
    if (!feature_ring_to_curve(features.outer, profile.outer, tol, why))
        return false;
    for (const auto& h : features.holes) {
        curve_geom::Ring ring;
        string hwhy;
        if (!feature_ring_to_curve(h, ring, tol, hwhy)) {
            why = hwhy;
            return false;
        }
        profile.holes.push_back(move(ring));
    }
    for (const auto& e : profile.outer.edges)
        if (e.is_arc())
            profile.source_has_arcs = true;
    for (const auto& h : profile.holes)
        for (const auto& e : h.edges)
            if (e.is_arc())
                profile.source_has_arcs = true;
    return true;
}

static ContourFeature feature_from_curve_edge(const curve_geom::Edge& e, double max_error = 0.0) {
    ContourFeature f;
    f.max_error_mm = max_error;
    f.candidate_anchor = true;
    if (e.is_line()) {
        f.kind = ContourFeature::Kind::Line;
        f.p0 = e.a;
        f.p1 = e.b;
        f.length_mm = dist2(e.a, e.b);
        f.points = {e.a, e.b};
    } else if (e.full_circle()) {
        f.kind = ContourFeature::Kind::Circle;
        f.center = e.center;
        f.radius = e.radius;
        f.start_angle_deg = 0.0;
        f.end_angle_deg = 360.0;
        f.sweep_deg = 360.0;
        f.ccw = e.sweep >= 0;
        f.length_mm = 2.0 * curve_geom::cg_pi * e.radius;
        f.arc_start = e.a;
        f.arc_end = e.b;
    } else {
        f.kind = ContourFeature::Kind::Arc;
        f.center = e.center;
        f.radius = e.radius;
        f.start_angle_deg = e.start_angle * 180.0 / curve_geom::cg_pi;
        f.sweep_deg = e.sweep * 180.0 / curve_geom::cg_pi;
        f.end_angle_deg = f.start_angle_deg + f.sweep_deg;
        f.ccw = e.sweep >= 0;
        f.arc_start = e.a;
        f.arc_end = e.b;
        f.length_mm = e.radius * fabs(e.sweep);
    }
    return f;
}

static Json curve_edge_to_json(const curve_geom::Edge& e) {
    if (e.is_line())
        return Json(Json::Object{
            {"kind", "line"}, {"p0", Json::Array{e.a.x, e.a.y}}, {"p1", Json::Array{e.b.x, e.b.y}}});
    return Json(Json::Object{{"kind", "arc"},
                             {"center", Json::Array{e.center.x, e.center.y}},
                             {"radius_mm", e.radius},
                             {"start_angle_deg", e.start_angle * 180.0 / curve_geom::cg_pi},
                             {"sweep_deg", e.sweep * 180.0 / curve_geom::cg_pi}});
}

static Json curve_ring_to_json(const curve_geom::Ring& ring) {
    Json out(Json::Array{});
    for (const auto& e : ring.edges)
        out.push_back(curve_edge_to_json(e));
    return out;
}

Json curve_profile_to_json(const curve_geom::Profile& profile) {
    Json holes(Json::Array{});
    for (const auto& h : profile.holes)
        holes.push_back(curve_ring_to_json(h));
    return Json(Json::Object{{"schema", "curve-profile/v1"},
                             {"fit_tolerance_mm", profile.fit_tolerance_mm},
                             {"max_error_mm", profile.max_error_mm},
                             {"outer", curve_ring_to_json(profile.outer)},
                             {"holes", move(holes)}});
}

static bool curve_edge_from_json(const Json& j, curve_geom::Edge& edge, string& why) {
    const string kind = j.at("kind").s();
    if (kind == "line") {
        const auto& a = j.at("p0").a();
        const auto& b = j.at("p1").a();
        if (a.size() != 2 || b.size() != 2) {
            why = "bad line edge";
            return false;
        }
        edge = curve_geom::Edge::line({a[0].n(), a[1].n()}, {b[0].n(), b[1].n()});
        return true;
    }
    if (kind == "arc") {
        const auto& c = j.at("center").a();
        if (c.size() != 2) {
            why = "bad arc center";
            return false;
        }
        const double r = j.at("radius_mm").n(-1);
        const double start = j.at("start_angle_deg").n(nan(""));
        const double sweep = j.at("sweep_deg").n(nan(""));
        if (!(r > 0) || !isfinite(start) || !isfinite(sweep) || fabs(sweep) <= 1e-12) {
            why = "bad arc parameters";
            return false;
        }
        edge = curve_geom::Edge::arc({c[0].n(), c[1].n()}, r, start * curve_geom::cg_pi / 180.0,
                                     sweep * curve_geom::cg_pi / 180.0);
        return true;
    }
    why = "unknown edge kind '" + kind + "'";
    return false;
}

static bool curve_ring_from_json(const Json& j, curve_geom::Ring& ring, string& why) {
    if (!j.is_arr()) {
        why = "curve ring is not an array";
        return false;
    }
    for (const auto& item : j.a()) {
        curve_geom::Edge e;
        if (!curve_edge_from_json(item, e, why))
            return false;
        ring.edges.push_back(e);
    }
    if (ring.edges.empty() || !ring.closed(1e-6)) {
        why = "curve ring is empty or not closed";
        return false;
    }
    return true;
}

bool curve_profile_from_json(const Json& j, curve_geom::Profile& profile, string& why) {
    if (!j.is_obj()) {
        why = "curve profile is not an object";
        return false;
    }
    profile = curve_geom::Profile{};
    profile.fit_tolerance_mm = j.at("fit_tolerance_mm").n(0);
    profile.max_error_mm = j.at("max_error_mm").n(0);
    if (!curve_ring_from_json(j.at("outer"), profile.outer, why))
        return false;
    for (const auto& h : j.at("holes").a()) {
        curve_geom::Ring ring;
        if (!curve_ring_from_json(h, ring, why))
            return false;
        profile.holes.push_back(move(ring));
    }
    curve_geom::normalize_profile_winding(profile);
    profile.source_has_arcs = profile.has_arcs();
    return true;
}

ContourFeatureSet contour_features_from_curve(const curve_geom::Profile& profile) {
    ContourFeatureSet out;
    out.present = true;
    out.source_schema = "curve-line-geometry/v1";
    out.tolerance_mm = profile.fit_tolerance_mm;
    for (const auto& e : profile.outer.edges)
        out.outer.push_back(feature_from_curve_edge(e, profile.max_error_mm));
    for (const auto& h : profile.holes) {
        vector<ContourFeature> row;
        for (const auto& e : h.edges)
            row.push_back(feature_from_curve_edge(e, profile.max_error_mm));
        out.holes.push_back(move(row));
    }
    return out;
}

static double contour_polyline_length(const vector<Vec2>& points) {
    double length = 0;
    for (size_t i = 1; i < points.size(); ++i)
        length += dist2(points[i - 1], points[i]);
    return length;
}
static ContourFeature parse_contour_feature(const Json& j, const string& where) {
    if (!j.is_obj())
        throw runtime_error("INVALID: " + where + " must be an object");
    ContourFeature f;
    string kind = j.at("type").s();
    if (kind == "line") {
        f.kind = ContourFeature::Kind::Line;
        f.p0 = {j.at("p0").a()[0].n(), j.at("p0").a()[1].n()};
        f.p1 = {j.at("p1").a()[0].n(), j.at("p1").a()[1].n()};
        if (!isfinite(f.p0.x) || !isfinite(f.p0.y) || !isfinite(f.p1.x) || !isfinite(f.p1.y))
            throw runtime_error("INVALID: nonfinite line feature in " + where);
        f.length_mm = dist2(f.p0, f.p1);
        if (f.length_mm <= 1e-12)
            throw runtime_error("INVALID: zero-length line feature in " + where);
        f.points = {f.p0, f.p1};
    } else if (kind == "arc" || kind == "circle") {
        f.kind = kind == "arc" ? ContourFeature::Kind::Arc : ContourFeature::Kind::Circle;
        const Json& cj = j.at("center");
        if (!cj.is_arr() || cj.a().size() != 2)
            throw runtime_error("INVALID: " + where + " feature center must be [x,y]");
        f.center = {cj.a()[0].n(), cj.a()[1].n()};
        f.radius = j.at("radius_mm").n();
        f.start_angle_deg = j.at("start_angle_deg").n(0.0);
        f.end_angle_deg = j.at("end_angle_deg")
                              .n(f.start_angle_deg + (f.kind == ContourFeature::Kind::Circle ? 360.0 : 0.0));
        f.sweep_deg = j.at("sweep_deg").n(f.end_angle_deg - f.start_angle_deg);
        f.ccw = j.at("ccw").b(true);
        if (j.has("start") && j.at("start").is_arr() && j.at("start").a().size() == 2)
            f.arc_start = {j.at("start").a()[0].n(), j.at("start").a()[1].n()};
        else
            f.arc_start = {f.center.x + f.radius * cos(f.start_angle_deg * PI / 180.0),
                           f.center.y + f.radius * sin(f.start_angle_deg * PI / 180.0)};
        if (j.has("end") && j.at("end").is_arr() && j.at("end").a().size() == 2)
            f.arc_end = {j.at("end").a()[0].n(), j.at("end").a()[1].n()};
        else
            f.arc_end = {f.center.x + f.radius * cos(f.end_angle_deg * PI / 180.0),
                         f.center.y + f.radius * sin(f.end_angle_deg * PI / 180.0)};
        if (!isfinite(f.center.x) || !isfinite(f.center.y) || !isfinite(f.radius) || f.radius <= 0 ||
            !isfinite(f.sweep_deg) || fabs(f.sweep_deg) <= 1e-9)
            throw runtime_error(
                "INVALID: arc/circle feature needs finite positive radius and nonzero sweep in " + where);
        double radians = fabs(f.sweep_deg) * PI / 180.0;
        f.length_mm = f.radius * radians;
    } else if (kind == "polyline") {
        f.kind = ContourFeature::Kind::Polyline;
        f.points = read_points(j.at("polyline"), where + ".polyline");
        f.length_mm = contour_polyline_length(f.points);
        if (f.points.size() < 2 || f.length_mm <= 1e-12)
            throw runtime_error("INVALID: degenerate polyline feature in " + where);
    } else {
        throw runtime_error("INVALID: unsupported contour feature type '" + kind + "' in " + where);
    }
    f.max_error_mm = j.at("max_error_mm").n(0.0);
    if (!isfinite(f.max_error_mm) || f.max_error_mm < 0)
        throw runtime_error("INVALID: bad contour feature max_error_mm in " + where);
    f.candidate_anchor = j.at("candidate_anchor").b(true);
    return f;
}
ContourFeatureSet parse_contour_feature_set(const Json& j, const string& where) {
    ContourFeatureSet out;
    if (j.is_null())
        return out;
    if (!j.is_obj())
        throw runtime_error("INVALID: " + where + " contour_features must be an object");
    out.present = true;
    out.source_schema = j.at("schema").s("");
    out.tolerance_mm = j.at("tolerance_mm").n(0.0);
    const Json& rings = j.at("rings");
    if (!rings.is_arr())
        throw runtime_error("INVALID: " + where + " contour_features.rings must be an array");
    bool saw_outer = false;
    for (const auto& ringj : rings.a()) {
        if (!ringj.is_obj())
            throw runtime_error("INVALID: " + where + " contour_features ring must be an object");
        string ring = ringj.at("ring").s();
        const Json& fs = ringj.at("features");
        if (!fs.is_arr())
            throw runtime_error("INVALID: " + where + " contour_features ring features must be an array");
        vector<ContourFeature> parsed;
        for (size_t i = 0; i < fs.a().size(); ++i)
            parsed.push_back(parse_contour_feature(fs.a()[i], where + " contour feature " + ring + "[" +
                                                                  to_string(i) + "]"));
        if (ring == "outer") {
            if (saw_outer)
                throw runtime_error("INVALID: duplicate outer contour feature ring in " + where);
            out.outer = move(parsed);
            saw_outer = true;
        } else if (ring.rfind("hole", 0) == 0) {
            string suffix = ring.substr(4);
            if (suffix.empty() || suffix.find_first_not_of("0123456789") != string::npos)
                throw runtime_error("INVALID: bad hole ring name '" + ring + "' in " + where);
            size_t index = static_cast<size_t>(stoull(suffix));
            if (out.holes.size() <= index)
                out.holes.resize(index + 1);
            if (!out.holes[index].empty())
                throw runtime_error("INVALID: duplicate " + ring + " features in " + where);
            out.holes[index] = move(parsed);
        } else {
            throw runtime_error("INVALID: unsupported feature ring name '" + ring + "' in " + where);
        }
    }
    if (!saw_outer)
        throw runtime_error("INVALID: contour_features is missing the outer ring in " + where);
    return out;
}
size_t contour_feature_primitive_count(const ContourFeatureSet& set) {
    size_t count = 0;
    auto add_ring = [&](const vector<ContourFeature>& ring) {
        for (const auto& f : ring) {
            if (f.kind == ContourFeature::Kind::Polyline)
                count += f.points.size() > 1 ? f.points.size() - 1 : 1;
            else
                ++count;
        }
    };
    add_ring(set.outer);
    for (const auto& hole : set.holes)
        add_ring(hole);
    return count;
}
ContourFeatureSet translated_contour_features(ContourFeatureSet set, double dx, double dy) {
    if (!set.present)
        return set;
    auto shift = [](Vec2& q, double x, double y) {
        q.x -= x;
        q.y -= y;
    };
    auto shift_feature = [&](ContourFeature& f) {
        shift(f.p0, dx, dy);
        shift(f.p1, dx, dy);
        shift(f.center, dx, dy);
        shift(f.arc_start, dx, dy);
        shift(f.arc_end, dx, dy);
        for (auto& q : f.points)
            shift(q, dx, dy);
    };
    for (auto& f : set.outer)
        shift_feature(f);
    for (auto& h : set.holes)
        for (auto& f : h)
            shift_feature(f);
    return set;
}
ContourFeatureSet mirrored_contour_features(const ContourFeatureSet& set) {
    if (!set.present)
        return set;
    ContourFeatureSet out = set;
    auto mirror = [](Vec2& q) {
        q.x = -q.x;
    };
    auto mirror_feature = [&](ContourFeature& f) {
        mirror(f.p0);
        mirror(f.p1);
        mirror(f.center);
        mirror(f.arc_start);
        mirror(f.arc_end);
        for (auto& q : f.points)
            mirror(q);
        if (f.kind == ContourFeature::Kind::Arc || f.kind == ContourFeature::Kind::Circle) {
            // Reflection changes the traversal direction.  Recompute angles
            // from the mirrored endpoints and flip the signed sweep so anchor
            // sampling stays on the mirrored arc.
            if (f.kind == ContourFeature::Kind::Arc) {
                f.start_angle_deg =
                    atan2(f.arc_start.y - f.center.y, f.arc_start.x - f.center.x) * 180.0 / PI;
                f.sweep_deg = -f.sweep_deg;
                f.end_angle_deg = f.start_angle_deg + f.sweep_deg;
            }
            f.ccw = !f.ccw;
        }
    };
    for (auto& f : out.outer)
        mirror_feature(f);
    for (auto& h : out.holes)
        for (auto& f : h)
            mirror_feature(f);
    return out;
}
