// Preprocessing stage: convert raw mesh boxes and polyline outlines into the
// packer's primitive geometry. This is intentionally independent from the
// search solver and can be tested by itself.
#pragma once

namespace packing_preprocess {

struct Options {
    double tolerance_mm = 0.10;
    double box_fill_ratio = 0.85;
    string reference_path;
};

struct FitPrimitive {
    enum class Kind { Line, Arc };
    Kind kind = Kind::Line;
    Vec2 p0{}, p1{};
    Vec2 center{};
    double radius = 0.0;
    double start_angle = 0.0;
    double sweep = 0.0;
    double max_error = 0.0;
};

static vector<Vec2> preprocess_clean_ring(const vector<Vec2>& input) {
    vector<Vec2> out;
    for (Vec2 p : input)
        if (out.empty() || dist2(out.back(), p) > 1e-9) out.push_back(p);
    if (out.size() > 1 && dist2(out.front(), out.back()) <= 1e-9) out.pop_back();
    bool changed = true;
    while (changed && out.size() >= 3) {
        changed = false;
        vector<Vec2> next;
        for (size_t i = 0; i < out.size(); ++i) {
            const Vec2 a = out[(i + out.size() - 1) % out.size()];
            const Vec2 b = out[i];
            const Vec2 c = out[(i + 1) % out.size()];
            const Vec2 ab = b - a, bc = c - b;
            if (fabs(cross2(ab, bc)) <= 1e-10 && dot2(ab, bc) >= 0.0) {
                changed = true;
                continue;
            }
            next.push_back(b);
        }
        if (next.size() < 3) break;
        out = move(next);
    }
    return out;
}

static bool solve_3x3(double a[3][3], double b[3], double x[3]) {
    for (int col = 0; col < 3; ++col) {
        int pivot = col;
        for (int row = col + 1; row < 3; ++row)
            if (fabs(a[row][col]) > fabs(a[pivot][col])) pivot = row;
        if (fabs(a[pivot][col]) <= 1e-14) return false;
        if (pivot != col) {
            for (int j = 0; j < 3; ++j) swap(a[pivot][j], a[col][j]);
            swap(b[pivot], b[col]);
        }
        const double diag = a[col][col];
        for (int j = col; j < 3; ++j) a[col][j] /= diag;
        b[col] /= diag;
        for (int row = 0; row < 3; ++row) {
            if (row == col) continue;
            const double factor = a[row][col];
            for (int j = col; j < 3; ++j) a[row][j] -= factor * a[col][j];
            b[row] -= factor * b[col];
        }
    }
    for (int i = 0; i < 3; ++i) x[i] = b[i];
    return true;
}

static optional<FitPrimitive> fit_line(const vector<Vec2>& pts, size_t first, size_t last) {
    if (last <= first) return nullopt;
    FitPrimitive out;
    out.kind = FitPrimitive::Kind::Line;
    out.p0 = pts[first];
    out.p1 = pts[last];
    const Vec2 d = out.p1 - out.p0;
    const double len = len2(d);
    if (len <= 1e-12) return nullopt;
    out.max_error = 0.0;
    for (size_t i = first; i <= last; ++i)
        out.max_error = max(out.max_error, fabs(cross2(d, pts[i] - out.p0)) / len);
    return out;
}

static optional<FitPrimitive> fit_arc(const vector<Vec2>& pts, size_t first, size_t last) {
    if (last < first + 2) return nullopt;
    double a[3][3]{}, b[3]{}, x[3]{};
    for (size_t i = first; i <= last; ++i) {
        const double X = pts[i].x, Y = pts[i].y;
        const double row[3] = {X, Y, 1.0};
        const double rhs = -(X * X + Y * Y);
        for (int r = 0; r < 3; ++r) {
            b[r] += row[r] * rhs;
            for (int c = 0; c < 3; ++c) a[r][c] += row[r] * row[c];
        }
    }
    if (!solve_3x3(a, b, x)) return nullopt;
    FitPrimitive out;
    out.kind = FitPrimitive::Kind::Arc;
    out.center = {-0.5 * x[0], -0.5 * x[1]};
    const double r2 = dot2(out.center, out.center) - x[2];
    if (!(r2 > 1e-12) || !isfinite(r2)) return nullopt;
    out.radius = sqrt(r2);
    out.p0 = pts[first];
    out.p1 = pts[last];
    out.start_angle = atan2(pts[first].y - out.center.y, pts[first].x - out.center.x);
    double sweep = 0.0;
    double previous = out.start_angle;
    out.max_error = 0.0;
    for (size_t i = first; i <= last; ++i) {
        const Vec2 v = pts[i] - out.center;
        out.max_error = max(out.max_error, fabs(len2(v) - out.radius));
        const double angle = atan2(v.y, v.x);
        if (i > first) sweep += remainder(angle - previous, 2.0 * PI);
        previous = angle;
    }
    if (fabs(sweep) <= 1e-7) return nullopt;
    out.sweep = sweep;
    return out;
}

static double primitive_error(const FitPrimitive& p) { return p.max_error; }

static void fit_sequence_recursive(const vector<Vec2>& pts, size_t first, size_t last,
                                   double tolerance, vector<FitPrimitive>& out, int depth = 0) {
    if (last <= first || depth > 64) return;
    // Split at sharp corners before attempting an arc. Any three non-collinear
    // points define a circle, so allowing arcs across polygon corners would turn
    // a triangle edge-pair into a bogus exact arc.
    constexpr double corner_angle_deg = 40.0;
    for (size_t i = first + 1; i < last; ++i) {
        const Vec2 u = pts[i] - pts[i - 1];
        const Vec2 v = pts[i + 1] - pts[i];
        if (len2(u) <= 1e-12 || len2(v) <= 1e-12) continue;
        const double turn = fabs(atan2(cross2(u, v), dot2(u, v))) * 180.0 / PI;
        if (turn > corner_angle_deg) {
            fit_sequence_recursive(pts, first, i, tolerance, out, depth + 1);
            fit_sequence_recursive(pts, i, last, tolerance, out, depth + 1);
            return;
        }
    }
    auto line = fit_line(pts, first, last);
    auto arc = fit_arc(pts, first, last);
    optional<FitPrimitive> best;
    if (line) best = line;
    if (arc && (!best || arc->max_error < best->max_error - 1e-12)) best = arc;
    if (!best) return;
    if (best->max_error <= tolerance) {
        out.push_back(*best);
        return;
    }
    // Split at the point with the largest deviation from the current best fit.
    size_t split = (first + last) / 2;
    double worst = -1.0;
    for (size_t i = first + 1; i < last; ++i) {
        double error = 0.0;
        if (best->kind == FitPrimitive::Kind::Line) {
            const Vec2 d = best->p1 - best->p0;
            error = fabs(cross2(d, pts[i] - best->p0)) / max(len2(d), 1e-12);
        } else {
            error = fabs(dist2(pts[i], best->center) - best->radius);
        }
        if (error > worst) { worst = error; split = i; }
    }
    if (split <= first || split >= last) split = (first + last) / 2;
    if (split <= first || split >= last) return;
    fit_sequence_recursive(pts, first, split, tolerance, out, depth + 1);
    fit_sequence_recursive(pts, split, last, tolerance, out, depth + 1);
}

static vector<Vec2> extract_forward_sequence(const vector<Vec2>& ring, size_t start, size_t end) {
    vector<Vec2> out;
    if (ring.empty()) return out;
    size_t i = start;
    out.push_back(ring[i]);
    while (i != end) {
        i = (i + 1) % ring.size();
        out.push_back(ring[i]);
    }
    return out;
}

static size_t sharpest_vertex(const vector<Vec2>& ring) {
    size_t best = 0;
    double best_turn = -1.0;
    for (size_t i = 0; i < ring.size(); ++i) {
        const Vec2 a = ring[(i + ring.size() - 1) % ring.size()];
        const Vec2 b = ring[i];
        const Vec2 c = ring[(i + 1) % ring.size()];
        const Vec2 u = b - a, v = c - b;
        const double lu = len2(u), lv = len2(v);
        if (lu <= 1e-12 || lv <= 1e-12) continue;
        const double angle = fabs(atan2(cross2(u, v), dot2(u, v)));
        if (angle > best_turn) { best_turn = angle; best = i; }
    }
    return best;
}

static vector<FitPrimitive> fit_ring(const vector<Vec2>& raw, double tolerance) {
    vector<FitPrimitive> out;
    vector<Vec2> ring = preprocess_clean_ring(raw);
    if (ring.size() < 2) return out;
    if (ring.size() >= 8) {
        auto circle = fit_arc(ring, 0, ring.size() - 1);
        if (circle && circle->max_error <= tolerance && fabs(circle->sweep) >= 1.5 * PI) {
            out.push_back(*circle);
            return out;
        }
    }
    if (ring.size() == 2) {
        auto line = fit_line(ring, 0, 1);
        if (line) out.push_back(*line);
        return out;
    }
    const size_t start = sharpest_vertex(ring);
    size_t opposite = start;
    double farthest = -1.0;
    for (size_t i = 0; i < ring.size(); ++i) {
        const double d = dist2(ring[start], ring[i]);
        if (d > farthest) { farthest = d; opposite = i; }
    }
    if (opposite == start) opposite = (start + ring.size() / 2) % ring.size();
    vector<Vec2> first_half = extract_forward_sequence(ring, start, opposite);
    vector<Vec2> second_half = extract_forward_sequence(ring, opposite, start);
    if (first_half.size() >= 2)
        fit_sequence_recursive(first_half, 0, first_half.size() - 1, tolerance, out);
    if (second_half.size() >= 2)
        fit_sequence_recursive(second_half, 0, second_half.size() - 1, tolerance, out);
    return out;
}

static Json ring_features_json(const vector<FitPrimitive>& features) {
    Json rows(Json::Array{});
    for (const auto& f : features) {
        if (f.kind == FitPrimitive::Kind::Line) {
            if (dist2(f.p0, f.p1) <= 1e-10) continue;
            rows.push_back(Json::Object{
                {"type", "line"},
                {"p0", Json::Array{f.p0.x, f.p0.y}},
                {"p1", Json::Array{f.p1.x, f.p1.y}},
                {"length_mm", dist2(f.p0, f.p1)},
                {"max_error_mm", f.max_error},
                {"candidate_anchor", true}});
        } else {
            double sweep_deg = f.sweep * 180.0 / PI;
            Json row(Json::Object{
                {"type", "arc"},
                {"center", Json::Array{f.center.x, f.center.y}},
                {"radius_mm", f.radius},
                {"start_angle_deg", f.start_angle * 180.0 / PI},
                {"end_angle_deg", (f.start_angle + f.sweep) * 180.0 / PI},
                {"sweep_deg", sweep_deg},
                {"ccw", f.sweep >= 0.0},
                {"length_mm", f.radius * fabs(f.sweep)},
                {"max_error_mm", f.max_error},
                {"candidate_anchor", true},
                {"arc_start", Json::Array{f.p0.x, f.p0.y}},
                {"arc_end", Json::Array{f.p1.x, f.p1.y}}});
            rows.push_back(move(row));
        }
    }
    return rows;
}

static double point_to_profile_distance(const Vec2& p, const curve_geom::Profile& profile) {
    double best = numeric_limits<double>::infinity();
    for (const auto& e : profile.outer.edges) best = min(best, e.distance_to(p));
    return best;
}

static Json fit_geom_to_features(const Json& geometry, double tolerance, Json& report) {
    Json out = geometry;
    if (!geometry.at("outer").is_arr()) {
        report["status"] = "unsupported";
        report["reason"] = "polygon_extrusion has no outer ring";
        return out;
    }
    auto outer_points = read_points(geometry.at("outer"), "preprocess outer");
    vector<vector<Vec2>> hole_points;
    for (const auto& h : geometry.at("holes").a())
        hole_points.push_back(read_points(h, "preprocess hole"));

    Json feature_rings(Json::Array{});
    size_t feature_count = 0, line_count = 0, arc_count = 0;
    double max_error = 0.0;
    size_t original_vertices = outer_points.size();
    for (const auto& h : hole_points) original_vertices += h.size();
    auto add_ring = [&](const vector<Vec2>& ring, const string& name) {
        auto features = fit_ring(ring, tolerance);
        for (const auto& f : features) {
            ++feature_count;
            if (f.kind == FitPrimitive::Kind::Line) ++line_count; else ++arc_count;
            max_error = max(max_error, f.max_error);
        }
        feature_rings.push_back(Json::Object{
            {"ring", name},
            {"raw_vertices", static_cast<int64_t>(ring.size())},
            {"features", ring_features_json(features)}});
    };
    add_ring(outer_points, "outer");
    for (size_t i = 0; i < hole_points.size(); ++i)
        add_ring(hole_points[i], "hole" + to_string(i));

    out["contour_features"] = Json::Object{
        {"schema", "packing-contour-fit/v1"},
        {"tolerance_mm", tolerance},
        {"rings", move(feature_rings)},
        {"source", "cavity-packer-preprocess"}};

    report["status"] = "fitted";
    report["geometry_type"] = "polygon_extrusion";
    report["original_vertices"] = static_cast<int64_t>(original_vertices);
    report["features"] = static_cast<int64_t>(feature_count);
    report["line_features"] = static_cast<int64_t>(line_count);
    report["arc_features"] = static_cast<int64_t>(arc_count);
    report["primitive_reduction"] = feature_count ? double(original_vertices) / feature_count : 0.0;
    report["max_curve_fit_error_mm"] = max_error;

    // Validate that the fitted profile stays close to the source polyline.
    string why;
    auto parsed_features = parse_contour_feature_set(out.at("contour_features"), "preprocess");
    curve_geom::Profile profile;
    if (profile_from_contour_features(parsed_features, profile, why)) {
        double max_deviation = 0.0;
        for (Vec2 p : outer_points) max_deviation = max(max_deviation, point_to_profile_distance(p, profile));
        for (const auto& h : hole_points) for (Vec2 p : h) {
            double best = numeric_limits<double>::infinity();
            for (const auto& e : profile.outer.edges) best = min(best, e.distance_to(p));
            max_deviation = max(max_deviation, best);
        }
        report["max_source_to_fitted_deviation_mm"] = max_deviation;
    } else {
        report["profile_validation"] = "failed: " + why;
    }
    return out;
}

static Json preprocess_mesh_to_box(const Json& geometry, const Options& options, Json& report) {
    Json out = Json::Object{};
    out["type"] = "box";
    Json vertices = geometry.at("vertices");
    if (!vertices.is_arr() || vertices.a().empty()) {
        if (geometry.at("size_mm").is_arr()) {
            out["size_mm"] = geometry.at("size_mm");
            report["status"] = "box_from_size_mm";
            report["source_triangles"] = 0;
            report["semantic_faces_after"] = 6;
            return out;
        }
        report["status"] = "unsupported";
        report["reason"] = "mesh has no vertices or size_mm";
        return out;
    }
    Vec3 lo{1e300, 1e300, 1e300}, hi{-1e300, -1e300, -1e300};
    vector<Vec3> points;
    points.reserve(vertices.a().size());
    for (const auto& v : vertices.a()) {
        if (!v.is_arr() || v.a().size() != 3) continue;
        const Vec3 p{v.a()[0].n(), v.a()[1].n(), v.a()[2].n()};
        if (!isfinite(p.x) || !isfinite(p.y) || !isfinite(p.z)) continue;
        points.push_back(p);
        lo.x = min(lo.x, p.x); lo.y = min(lo.y, p.y); lo.z = min(lo.z, p.z);
        hi.x = max(hi.x, p.x); hi.y = max(hi.y, p.y); hi.z = max(hi.z, p.z);
    }
    if (points.empty()) {
        report["status"] = "unsupported";
        report["reason"] = "mesh has no finite vertices";
        return out;
    }
    const double dx = hi.x - lo.x, dy = hi.y - lo.y, dz = hi.z - lo.z;
    out["size_mm"] = Json::Array{dx, dy, dz};
    report["geometry_type"] = "box";
    report["source_vertices"] = static_cast<int64_t>(points.size());
    report["source_triangles"] = static_cast<int64_t>(geometry.at("triangles").a().size());
    report["bbox_size_mm"] = Json::Array{dx, dy, dz};
    report["semantic_faces_after"] = 6;

    // Estimate how box-like the mesh is. A closed mesh's signed volume should
    // be close to the bbox volume when small surface details are ignored.
    const Json& faces = geometry.at("triangles").is_arr()
        ? geometry.at("triangles") : geometry.at("faces");
    double signed_volume = 0.0;
    size_t valid_faces = 0;
    if (faces.is_arr()) {
        for (const auto& f : faces.a()) {
            if (!f.is_arr() || f.a().size() != 3) continue;
            const int a = (int)llround(f.a()[0].n(-1));
            const int b = (int)llround(f.a()[1].n(-1));
            const int c = (int)llround(f.a()[2].n(-1));
            if (a < 0 || b < 0 || c < 0 ||
                (size_t)a >= points.size() || (size_t)b >= points.size() || (size_t)c >= points.size())
                continue;
            const Vec3& A = points[(size_t)a];
            const Vec3& B = points[(size_t)b];
            const Vec3& C = points[(size_t)c];
            signed_volume += dot3(A, Vec3{B.y*C.z-B.z*C.y, B.z*C.x-B.x*C.z, B.x*C.y-B.y*C.x}) / 6.0;
            ++valid_faces;
        }
    }
    const double bbox_volume = max(1e-12, dx * dy * dz);
    const double volume_ratio = valid_faces ? fabs(signed_volume) / bbox_volume : 0.0;
    report["valid_triangles"] = static_cast<int64_t>(valid_faces);
    report["mesh_volume_mm3"] = fabs(signed_volume);
    report["bbox_volume_mm3"] = bbox_volume;
    report["volume_fill_ratio"] = volume_ratio;
    const bool accepted = !valid_faces || volume_ratio >= options.box_fill_ratio;
    report["accepted_as_box"] = accepted;
    report["status"] = accepted ? "box_fitted" : "bbox_fallback";
    if (!accepted)
        report["warning"] = "mesh volume is far from its bbox; output is an AABB fallback, not a verified six-face box";
    report["ignored_surface_features"] = "chamfers, holes, engravings and mesh tessellation are not represented as solver faces";
    return out;
}

static Json preprocess_geometry(const Json& geometry, const Options& options, Json& report) {
    const string type = geometry.at("type").s();
    if (type == "mesh" || type == "triangle_mesh") {
        Json box = preprocess_mesh_to_box(geometry, options, report);
        report["input_geometry_type"] = "mesh";
        report["output_geometry_type"] = box.at("type").s();
        report["primitive_count_after"] = 1;
        return box;
    }
    if (type == "box" || type == "cuboid") {
        report["status"] = "unchanged_box";
        report["input_geometry_type"] = "box";
        report["output_geometry_type"] = "box";
        report["primitive_count_after"] = 1;
        report["semantic_faces_after"] = 6;
        return geometry;
    }
    if (type == "polygon_extrusion" || type == "extrusion" || type == "polygon") {
        Json out = fit_geom_to_features(geometry, options.tolerance_mm, report);
        report["input_geometry_type"] = "polygon_extrusion";
        report["output_geometry_type"] = "polygon_extrusion";
        return out;
    }
    report["status"] = "unsupported";
    report["reason"] = "unsupported geometry type '" + type + "'";
    return geometry;
}

static Json process_part(const Json& part, const Options& options, Json& report) {
    Json out = part;
    Json geometry_report(Json::Object{});
    if (part.at("geometry").is_obj()) {
        out["geometry"] = preprocess_geometry(part.at("geometry"), options, geometry_report);
    } else if (part.at("versions").is_arr()) {
        Json versions(Json::Array{});
        for (const auto& version : part.at("versions").a()) {
            Json vo = version;
            if (version.at("geometry").is_obj()) {
                Json version_report(Json::Object{});
                vo["geometry"] = preprocess_geometry(version.at("geometry"), options, version_report);
                version_report["version_id"] = version.at("id").s("");
                geometry_report["versions"].push_back(move(version_report));
            }
            versions.push_back(move(vo));
        }
        out["versions"] = move(versions);
    }
    report["id"] = part.at("id").s("");
    report["name"] = part.at("name").s(part.at("id").s());
    report["geometry"] = move(geometry_report);
    return out;
}

static optional<double> json_bbox_area_diff(const Json& a, const Json& b, double& area_diff,
                                            double& bbox_diff) {
    if (!a.at("outer").is_arr() || !b.at("outer").is_arr()) return nullopt;
    auto pa = read_points(a.at("outer"), "compare a");
    auto pb = read_points(b.at("outer"), "compare b");
    if (pa.empty() || pb.empty()) return nullopt;
    auto bounds=[](const vector<Vec2>& p) {
        Vec2 lo{1e300,1e300}, hi{-1e300,-1e300};
        for (Vec2 q : p) { lo.x=min(lo.x,q.x); lo.y=min(lo.y,q.y); hi.x=max(hi.x,q.x); hi.y=max(hi.y,q.y); }
        return pair{lo,hi};
    };
    auto [alo,ahi]=bounds(pa); auto [blo,bhi]=bounds(pb);
    bbox_diff=max({fabs(alo.x-blo.x),fabs(alo.y-blo.y),fabs(ahi.x-bhi.x),fabs(ahi.y-bhi.y)});
    Poly A; A.outer=pa; Poly B; B.outer=pb;
    area_diff=fabs(poly_area_abs(A)-poly_area_abs(B));
    return bbox_diff;
}

static optional<curve_geom::Profile> fitted_profile_of(const Json& geometry, string& why) {
    if (!geometry.at("contour_features").is_obj()) return nullopt;
    auto features=parse_contour_feature_set(geometry.at("contour_features"),"preprocess compare");
    curve_geom::Profile profile;
    if (!profile_from_contour_features(features,profile,why)) return nullopt;
    return profile;
}

static optional<curve_geom::Profile> reference_profile_of(const Json& geometry) {
    if (!geometry.at("outer").is_arr()) return nullopt;
    vector<Vec2> outer=read_points(geometry.at("outer"),"reference outer");
    vector<vector<Vec2>> holes;
    for (const auto& h : geometry.at("holes").a())
        holes.push_back(read_points(h,"reference hole"));
    return curve_geom::profile_from_point_rings(outer,holes);
}

static Json compare_to_reference(const Json& generated_part, const Json& reference_part) {
    Json out(Json::Object{});
    const Json& ga = generated_part.at("geometry");
    const Json& ra = reference_part.at("geometry");
    out["generated_type"] = ga.at("type").s();
    out["reference_type"] = ra.at("type").s();
    if (ga.at("type").s() == "box" && ra.at("type").s() == "box" &&
        ga.at("size_mm").is_arr() && ra.at("size_mm").is_arr()) {
        double diff=0.0;
        for (size_t i=0;i<3;++i) diff=max(diff,fabs(ga.at("size_mm").a()[i].n()-ra.at("size_mm").a()[i].n()));
        out["max_box_dimension_diff_mm"] = diff;
    }
    if (ga.at("type").s() == "polygon_extrusion" && ra.at("type").s() == "polygon_extrusion") {
        string why;
        auto fitted=fitted_profile_of(ga,why);
        auto reference=reference_profile_of(ra);
        if (fitted && reference) {
            const auto fb=fitted->bounds(), rb=reference->bounds();
            const double bbox_diff=max({fabs(fb.lo.x-rb.lo.x),fabs(fb.lo.y-rb.lo.y),
                                        fabs(fb.hi.x-rb.hi.x),fabs(fb.hi.y-rb.hi.y)});
            out["fitted_polygon_bbox_diff_mm"] = bbox_diff;
            out["fitted_polygon_area_diff_mm2"] = fabs(fitted->area()-reference->area());
            out["reference_area_mm2"] = reference->area();
            out["fitted_area_mm2"] = fitted->area();
        } else {
            out["comparison_error"] = why.empty() ? "missing fitted/reference profile" : why;
        }
        auto count_features=[](const Json& g) {
            size_t lines=0,arcs=0;
            for (const auto& ring : g.at("contour_features").at("rings").a())
                for (const auto& f : ring.at("features").a()) {
                    if (f.at("type").s()=="line") ++lines;
                    else ++arcs;
                }
            return pair{lines,arcs};
        };
        auto [gl,ga2]=count_features(ga);
        auto [rl,ra2]=count_features(ra);
        out["generated_features"] = Json::Object{{"lines",(int64_t)gl},{"arcs",(int64_t)ga2}};
        out["reference_features"] = Json::Object{{"lines",(int64_t)rl},{"arcs",(int64_t)ra2}};
    }
    return out;
}

static Json run(const Json& raw_input, const CliOptions& cli, const string& outdir) {
    Options options;
    if (cli.preprocess_tolerance) options.tolerance_mm = *cli.preprocess_tolerance;
    if (cli.preprocess_box_fill_ratio) options.box_fill_ratio = *cli.preprocess_box_fill_ratio;
    options.reference_path = cli.preprocess_reference;
    if (!(options.tolerance_mm > 0.0) || !isfinite(options.tolerance_mm))
        throw runtime_error("INVALID: --preprocess-tolerance must be positive");
    if (!(options.box_fill_ratio > 0.0 && options.box_fill_ratio <= 1.0))
        throw runtime_error("INVALID: --preprocess-box-fill-ratio must be in (0,1]");

    Json input = raw_input;
    Json reference;
    unordered_map<string,Json> reference_parts;
    if (!options.reference_path.empty()) {
        reference = parse_json_file(options.reference_path);
        for (const auto& p : reference.at("parts").a()) reference_parts[p.at("id").s()] = p;
    }

    Json generated = input;
    Json report(Json::Object{});
    report["schema"] = "cavity-packer-preprocess-report/v1";
    report["input"] = cli.input;
    report["reference"] = options.reference_path;
    report["options"] = Json::Object{
        {"tolerance_mm", options.tolerance_mm},
        {"box_fill_ratio", options.box_fill_ratio}};
    Json generated_parts(Json::Array{});
    Json part_reports(Json::Array{});
    size_t box_count=0, polygon_count=0, mesh_count=0, unsupported=0;
    size_t total_input_vertices=0, total_features=0;
    double max_box_diff=0.0, max_polygon_bbox_diff=0.0, max_area_diff=0.0, max_curve_error=0.0;
    for (const auto& part : input.at("parts").a()) {
        Json part_report(Json::Object{});
        Json processed = process_part(part, options, part_report);
        const string id = part.at("id").s();
        const Json& g = processed.at("geometry");
        const string type = g.at("type").s();
        if (type == "box") ++box_count;
        else if (type == "polygon_extrusion") ++polygon_count;
        if (part.at("geometry").at("type").s() == "mesh") ++mesh_count;
        if (part_report.at("geometry").at("status").s() == "unsupported") ++unsupported;
        const Json& geom_report = part_report.at("geometry");
        if (geom_report.has("original_vertices"))
            total_input_vertices += (size_t)geom_report.at("original_vertices").n();
        if (geom_report.has("features"))
            total_features += (size_t)geom_report.at("features").n();
        if (geom_report.has("max_curve_fit_error_mm"))
            max_curve_error=max(max_curve_error,geom_report.at("max_curve_fit_error_mm").n());
        if (reference_parts.count(id)) {
            part_report["comparison"] = compare_to_reference(processed, reference_parts.at(id));
            const auto& cmp = part_report.at("comparison");
            if (cmp.has("max_box_dimension_diff_mm"))
                max_box_diff=max(max_box_diff,cmp.at("max_box_dimension_diff_mm").n());
            if (cmp.has("fitted_polygon_bbox_diff_mm"))
                max_polygon_bbox_diff=max(max_polygon_bbox_diff,cmp.at("fitted_polygon_bbox_diff_mm").n());
            if (cmp.has("fitted_polygon_area_diff_mm2"))
                max_area_diff=max(max_area_diff,cmp.at("fitted_polygon_area_diff_mm2").n());
        }
        generated_parts.push_back(processed);
        part_reports.push_back(move(part_report));
    }
    generated["parts"] = move(generated_parts);
    generated["preprocess"] = Json::Object{
        {"schema", "cavity-packer-preprocess/v1"},
        {"tolerance_mm", options.tolerance_mm},
        {"primitive_geometry_only", true}};
    report["summary"] = Json::Object{
        {"parts", static_cast<int64_t>(input.at("parts").a().size())},
        {"boxes", static_cast<int64_t>(box_count)},
        {"polygon_extrusions", static_cast<int64_t>(polygon_count)},
        {"mesh_inputs", static_cast<int64_t>(mesh_count)},
        {"unsupported_parts", static_cast<int64_t>(unsupported)},
        {"input_vertices_fitted", static_cast<int64_t>(total_input_vertices)},
        {"output_features", static_cast<int64_t>(total_features)},
        {"max_curve_fit_error_mm", max_curve_error},
        {"max_box_dimension_diff_mm", max_box_diff},
        {"max_polygon_bbox_diff_mm", max_polygon_bbox_diff},
        {"max_polygon_area_diff_mm2", max_area_diff}};
    report["parts"] = move(part_reports);

    fs::create_directories(outdir);
    write_text_atomic((fs::path(outdir)/"preprocessed_input.json").string(), json_dump(generated,2));
    write_text_atomic((fs::path(outdir)/"preprocess_report.json").string(), json_dump(report,2));
    cout << "preprocess_parts=" << input.at("parts").a().size()
         << " boxes=" << box_count
         << " polygons=" << polygon_count
         << " mesh_inputs=" << mesh_count
         << " unsupported=" << unsupported << "\n";
    cout << "max_curve_fit_error_mm=" << max_curve_error
         << " max_box_dimension_diff_mm=" << max_box_diff
         << " max_polygon_bbox_diff_mm=" << max_polygon_bbox_diff
         << " max_polygon_area_diff_mm2=" << max_area_diff << "\n";
    cout << "preprocessed_input=" << (fs::path(outdir)/"preprocessed_input.json").string() << "\n";
    cout << "preprocess_report=" << (fs::path(outdir)/"preprocess_report.json").string() << "\n";
    return report;
}

} // namespace packing_preprocess
