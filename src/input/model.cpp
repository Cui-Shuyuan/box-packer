// Input model, shape versions, orientation generation and problem parsing.
#include "model.hpp"

#include "core/geometry_ops.hpp"
#include "core/format.hpp"
#include "core/hash.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

using namespace std;

int normal_bucket_index(const Vec2& n) {
    double a = atan2(n.y, n.x);
    if (a < 0)
        a += 2 * PI;
    int k = (int)floor(a * (double)NORMAL_BUCKETS / (2 * PI));
    k %= NORMAL_BUCKETS;
    if (k < 0)
        k += NORMAL_BUCKETS;
    return k;
}
static void build_normal_buckets(OrientedShape& o) {
    o.side_normal_buckets.clear();
    for (size_t i = 0; i < o.sides.size(); ++i)
        o.side_normal_buckets[normal_bucket_index(o.sides[i].normal)].push_back(i);
}

static ShapeDef parse_shape(const Json& g, const string& version_id) {
    ShapeDef s;
    s.version_id = version_id;
    s.original_geometry = g;
    string typ = g.at("type").s();
    if (typ == "mesh" || typ == "triangle_mesh") {
        throw runtime_error("UNSUPPORTED: triangle mesh geometry is not implemented in v1 (version " +
                            version_id + "); refusing to approximate it as a box");
    }
    if (typ == "box" || typ == "cuboid") {
        s.kind = ShapeDef::Kind::Box;
        Vec3 sz = read_size3(g.at("size_mm"), "box.size_mm for " + version_id);
        s.base_box_size = sz;
        s.height = sz.z;
        s.base_poly.outer = {{0, 0}, {sz.x, 0}, {sz.x, sz.y}, {0, sz.y}};
        s.base_poly.holes.clear();
        normalize_poly(s.base_poly);
        {
            auto profile = curve_geom::profile_from_point_rings(s.base_poly.outer, s.base_poly.holes);
            s.base_poly.curve = make_shared<const curve_geom::Profile>(profile);
        }
        return s;
    }
    if (typ == "polygon_extrusion" || typ == "extrusion" || typ == "polygon") {
        s.kind = ShapeDef::Kind::PolygonExtrusion;
        Json outerj = g.at("outer");
        if (outerj.is_null())
            outerj = g.at("polygon");
        if (outerj.is_null())
            throw runtime_error("INVALID: polygon_extrusion version " + version_id + " needs outer");
        s.base_poly.outer = read_points(outerj, "outer for " + version_id);
        if (g.at("holes").is_arr())
            for (auto& h : g.at("holes").a())
                s.base_poly.holes.push_back(read_points(h, "hole for " + version_id));
        s.height = g.at("height_mm").n(-1);
        if (!(s.height > 0))
            throw runtime_error("INVALID: polygon_extrusion version " + version_id + " needs height_mm>0");
        if (g.has("contour_features") && !g.at("contour_features").is_null())
            s.contour_features = parse_contour_feature_set(g.at("contour_features"), version_id);
        if (s.contour_features.present) {
            const size_t primitive_count = contour_feature_primitive_count(s.contour_features);
            if (primitive_count > MAX_FITTED_PRIMITIVES_PER_PART)
                throw runtime_error("INVALID: fitted contour has " + to_string(primitive_count) +
                                    " primitives for " + version_id + "; maximum is " +
                                    to_string(MAX_FITTED_PRIMITIVES_PER_PART));
        }
        const bool fitted_geometry_only =
            g.at("collision_geometry_source").s("").find("fitted") != string::npos;
        // Features are expressed in the same raw coordinates as outer/holes.
        // normalize_poly() translates the exact polygon; remember that shift
        // so features remain geometrically aligned while never replacing the
        // exact collision contour.
        double feature_shift_x = 0, feature_shift_y = 0;
        bool have_bounds = false;
        if (!s.contour_features.present) {
            feature_shift_x = 0;
            feature_shift_y = 0;
        } else {
            auto extend = [&](const vector<Vec2>& ring) {
                for (Vec2 q : ring) {
                    if (!have_bounds) {
                        feature_shift_x = q.x;
                        feature_shift_y = q.y;
                        have_bounds = true;
                    } else {
                        feature_shift_x = min(feature_shift_x, q.x);
                        feature_shift_y = min(feature_shift_y, q.y);
                    }
                }
            };
            extend(s.base_poly.outer);
            for (const auto& h : s.base_poly.holes)
                extend(h);
        }
        // Validate simple contours before normalizing.
        auto valid_contour = [&](vector<Vec2> c, const string& what) {
            c = clean_contour(c);
            if (c.size() < 3)
                throw runtime_error("INVALID: degenerate " + what + " for " + version_id);
            for (size_t i = 0; i < c.size(); ++i)
                for (size_t j = i + 1; j < c.size(); ++j) {
                    if (j == i + 1 || (i == 0 && j + 1 == c.size()))
                        continue;
                    Vec2 out;
                    if (segments_proper_intersection(c[i], c[(i + 1) % c.size()], c[j], c[(j + 1) % c.size()],
                                                     &out))
                        throw runtime_error("INVALID: self-intersecting " + what + " for " + version_id);
                }
        };
        valid_contour(s.base_poly.outer, "outer");
        for (auto& h : s.base_poly.holes)
            valid_contour(h, "hole");
        normalize_poly(s.base_poly);
        if (poly_area_abs(s.base_poly) <= 1e-6)
            throw runtime_error("INVALID: zero-area polygon for " + version_id);
        if (s.contour_features.present && have_bounds)
            s.contour_features =
                translated_contour_features(move(s.contour_features), feature_shift_x, feature_shift_y);
        // Build the authoritative curve profile. Prefer fitted features when
        // they describe a closed ring; otherwise every source edge is still a
        // line segment in the curve model, so collision is never polygon-only.
        {
            curve_geom::Profile profile;
            string why;
            bool fitted =
                s.contour_features.present && profile_from_contour_features(s.contour_features, profile, why);
            if (!fitted) {
                if (s.contour_features.present)
                    why = "fitted contour fallback: " + why;
                profile = curve_geom::profile_from_point_rings(s.base_poly.outer, s.base_poly.holes);
                profile.fit_tolerance_mm = 0.0;
                profile.source_has_arcs = false;
            }
            profile.max_error_mm = s.contour_features.present ? s.contour_features.tolerance_mm : 0.0;
            s.base_poly = make_poly_from_curve(profile, g_curve_mesh_tolerance_mm);
            if (!fitted)
                s.contour_features = ContourFeatureSet{};
        }
        // Fitted geometry may contain open notches whose arc approximation
        // slightly crosses the source outer boundary.  Such a ring is still a
        // valid subtraction region for point_in_poly(); only source geometry
        // must satisfy the strict hole-inside-outer invariant.
        if (!fitted_geometry_only)
            for (auto& h : s.base_poly.holes) {
                for (auto& q : h) {
                    int b = 0;
                    bool in = point_in_contour(q, s.base_poly.outer, 1e-6, &b);
                    if (!in && !b)
                        throw runtime_error("INVALID: hole not inside outer for " + version_id);
                }
                for (auto& h2 : s.base_poly.holes) {
                    if (&h == &h2)
                        continue;
                    for (auto& q : h) {
                        int b2 = 0;
                        if (point_in_contour(q, h2, 1e-6, &b2) && !b2)
                            throw runtime_error("INVALID: nested/overlapping holes for " + version_id);
                    }
                    for (auto& [a, b] : all_edges(Poly{h, {}}))
                        for (auto& [c, d] : all_edges(Poly{h2, {}})) {
                            Vec2 ip;
                            if (segments_proper_intersection(a, b, c, d, &ip))
                                throw runtime_error("INVALID: intersecting holes for " + version_id);
                        }
                }
            }
        return s;
    }
    throw runtime_error("UNSUPPORTED: geometry type '" + typ + "' for version " + version_id +
                        "; supported types are box and polygon_extrusion");
}
static array<double, 16> mat_identity() {
    return {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
}
static array<double, 16> mat_mul(const array<double, 16>& A, const array<double, 16>& B) {
    array<double, 16> C{};
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) {
            double s = 0;
            for (int k = 0; k < 4; ++k)
                s += A[r * 4 + k] * B[k * 4 + c];
            C[r * 4 + c] = s;
        }
    return C;
}
Vec3 mat_apply(const array<double, 16>& A, const Vec3& p) {
    return {A[0] * p.x + A[1] * p.y + A[2] * p.z + A[3], A[4] * p.x + A[5] * p.y + A[6] * p.z + A[7],
            A[8] * p.x + A[9] * p.y + A[10] * p.z + A[11]};
}
static array<double, 16> mat_rot_z(double deg) {
    double r = deg * PI / 180.0, c = cos(r), s = sin(r);
    return {c, -s, 0, 0, s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
}
static array<double, 16> mat_rot_x(double deg) {
    double r = deg * PI / 180.0, c = cos(r), s = sin(r);
    return {1, 0, 0, 0, 0, c, -s, 0, 0, s, c, 0, 0, 0, 0, 1};
}
static OrientedShape finish_orientation(const ShapeDef& shape, const vector<array<double, 16>>& transforms) {
    // Transform all boundary vertices (bottom and top) and find bounds.
    vector<Vec3> verts;
    auto add_contour = [&](const vector<Vec2>& c, double z) {
        for (auto& q : c)
            verts.push_back({q.x, q.y, z});
    };
    add_contour(shape.base_poly.outer, 0);
    add_contour(shape.base_poly.outer, shape.height);
    for (auto& h : shape.base_poly.holes) {
        add_contour(h, 0);
        add_contour(h, shape.height);
    }
    double minx = 1e300, miny = 1e300, minz = 1e300, maxz = -1e300;
    vector<Vec3> tv;
    for (auto& T : transforms) {
        tv.clear();
        minx = 1e300;
        miny = 1e300;
        minz = 1e300;
        maxz = -1e300;
        for (auto& p : verts) {
            Vec3 q = mat_apply(T, p);
            tv.push_back(q);
            minx = min(minx, q.x);
            miny = min(miny, q.y);
            minz = min(minz, q.z);
            maxz = max(maxz, q.z);
        }
        if (maxz - minz < 1e-8)
            continue;
        OrientedShape o;
        o.height = maxz - minz;
        // footprint is the projection of all points at z=minz; for vertical prisms this is one face.
        vector<Vec2> outer;
        for (auto& q : tv)
            if (fabs(q.z - minz) <= 1e-7)
                outer.push_back({q.x - minx, q.y - miny});
        // dedupe and order by angle around centroid (box case) or preserve polygon order (prism case)
        // Prism: try to recover outer order by matching transformed base contour orientation. Generic angular sort works only for convex.
        // Build from original contour instead, which preserves concavity.
        auto transformed_at_min = [&](const vector<Vec2>& c, double z0) {
            vector<Vec2> out;
            for (auto& p : c) {
                Vec3 q = mat_apply(T, {p.x, p.y, z0});
                if (fabs(q.z - minz) <= 1e-7)
                    out.push_back({q.x - minx, q.y - miny});
            }
            return out;
        };
        vector<Vec2> outer2 = transformed_at_min(shape.base_poly.outer, 0);
        if (outer2.size() < 3)
            outer2 = transformed_at_min(shape.base_poly.outer, shape.height);
        vector<vector<Vec2>> holes2;
        for (auto& h : shape.base_poly.holes) {
            auto hh = transformed_at_min(h, 0);
            if (hh.size() < 3)
                hh = transformed_at_min(h, shape.height);
            if (hh.size() >= 3)
                holes2.push_back(hh);
        }
        if (outer2.size() < 3) {
            // For a box rotated onto a side, the bottom face is an edge/rectangle; derive its footprint
            // from transformed bottom vertices using a convex hull.
            outer2 = outer;
            sort(outer2.begin(), outer2.end(), [](const Vec2& a, const Vec2& b) {
                return a.x < b.x - 1e-10 || (fabs(a.x - b.x) <= 1e-10 && a.y < b.y);
            });
            outer2.erase(unique(outer2.begin(), outer2.end(),
                                [](const Vec2& a, const Vec2& b) { return dist2(a, b) < 1e-7; }),
                         outer2.end());
            if (outer2.size() >= 3) {
                vector<Vec2> hull;
                for (auto& q : outer2) {
                    while (hull.size() >= 2 &&
                           cross2(hull.back() - hull[hull.size() - 2], q - hull.back()) <= 1e-10)
                        hull.pop_back();
                    hull.push_back(q);
                }
                size_t lower = hull.size();
                for (int i = (int)outer2.size() - 1; i >= 0; --i) {
                    auto q = outer2[i];
                    while (hull.size() > lower &&
                           cross2(hull.back() - hull[hull.size() - 2], q - hull.back()) <= 1e-10)
                        hull.pop_back();
                    hull.push_back(q);
                }
                hull.pop_back();
                outer2 = hull;
            }
        }
        o.footprint.outer = outer2;
        o.footprint.holes = holes2;
        // Normalize XY, making a copy of transform adjusted after knowing bounds.
        double fminx = 1e300, fminy = 1e300;
        for (auto& q : o.footprint.outer) {
            fminx = min(fminx, q.x);
            fminy = min(fminy, q.y);
        }
        for (auto& h : o.footprint.holes)
            for (auto& q : h) {
                fminx = min(fminx, q.x);
                fminy = min(fminy, q.y);
            }
        if (o.footprint.outer.empty())
            continue;
        for (auto& q : o.footprint.outer) {
            q.x -= fminx;
            q.y -= fminy;
        }
        for (auto& h : o.footprint.holes)
            for (auto& q : h) {
                q.x -= fminx;
                q.y -= fminy;
            }
        try {
            normalize_poly(o.footprint);
        } catch (...) {
            continue;
        }
        // Recover the authoritative line/arc profile in oriented coordinates.
        // Extruded polygons preserve the source XY transform; boxes are always
        // line-only rectangles and use the final footprint ring.
        if (shape.kind == ShapeDef::Kind::PolygonExtrusion && shape.base_poly.curve) {
            const double z0 =
                fabs(T[8] * 0.0 + T[9] * 0.0 + T[10] * 0.0 + T[11] - minz) <= 1e-7 ? 0.0 : shape.height;
            const Vec2 x_axis{T[0], T[4]};
            const Vec2 y_axis{T[1], T[5]};
            const Vec2 origin{T[2] * z0 + T[3] - minx - fminx, T[6] * z0 + T[7] - miny - fminy};
            auto oriented_curve =
                curve_geom::transform_profile(*shape.base_poly.curve, x_axis, y_axis, origin);
            curve_geom::normalize_profile_winding(oriented_curve);
            o.footprint = make_poly_from_curve(oriented_curve, g_curve_mesh_tolerance_mm);
        } else {
            auto profile = curve_geom::profile_from_point_rings(o.footprint.outer, o.footprint.holes);
            curve_geom::normalize_profile_winding(profile);
            o.footprint = make_poly_from_curve(profile, g_curve_mesh_tolerance_mm);
        }
        o.bboxW = 0;
        o.bboxD = 0;
        for (auto& q : o.footprint.outer) {
            o.bboxW = max(o.bboxW, q.x);
            o.bboxD = max(o.bboxD, q.y);
        }
        if (o.bboxW < 1e-8 || o.bboxD < 1e-8)
            continue;
        o.sides = build_side_faces(o.footprint);
        build_normal_buckets(o);
        // The footprint was already translated by -(minx,miny) when the transformed
        // bottom contour was extracted, then normalized again by -(fminx,fminy).
        // The exported affine must contain BOTH translations so SCAD/JSON and the
        // solver footprint describe the same world geometry.
        array<double, 16> norm = mat_identity();
        norm[3] = -(minx + fminx);
        norm[7] = -(miny + fminy);
        norm[11] = -minz;
        o.transform = mat_mul(norm, T);
        o.orient_key = poly_key(o.footprint, o.height);
        return o;
    }
    throw runtime_error("INVALID: no valid orientation produced for version " + shape.version_id);
}
static double box_down_face_area(const ShapeDef& shape, const array<double, 16>& T) {
    // T maps local box axes to the global frame.  Find the local axis whose
    // image is the global vertical axis, then the down face is perpendicular
    // to that axis and its area is the product of the other two dimensions.
    Vec3 sz = shape.base_box_size;
    double dims[3] = {sz.x, sz.y, sz.z};
    int axis = 0;
    for (int a = 1; a < 3; ++a)
        if (fabs(T[8 + a]) > fabs(T[8 + axis]))
            axis = a;
    if (fabs(fabs(T[8 + axis]) - 1.0) > 1e-7)
        return 0.0;
    double area = 1.0;
    for (int a = 0; a < 3; ++a)
        if (a != axis)
            area *= dims[a];
    return area;
}
static vector<OrientedShape> build_orientations(const ShapeDef& shape, const Json& partj,
                                                const SearchConfig& cfg, vector<string>& limitations) {
    const double min_down_area = cfg.extra.at("min_down_face_area_mm2").n(0.0);
    if (!std::isfinite(min_down_area) || min_down_area < 0.0)
        throw runtime_error("INVALID: min_down_face_area_mm2 must be finite and nonnegative");
    vector<double> angles;
    if (partj.at("angles_deg").is_arr())
        for (auto& x : partj.at("angles_deg").a())
            angles.push_back(x.n());
    else if (cfg.extra.at("angles_deg").is_arr())
        for (auto& x : cfg.extra.at("angles_deg").a())
            angles.push_back(x.n());
    else {
        double step = cfg.extra.at("angle_step_deg").n(90.0);
        if (step <= 0 || step > 360)
            throw runtime_error("INVALID: angle_step_deg must be in (0,360]");
        for (double a = 0; a < 360 - 1e-9; a += step)
            angles.push_back(a);
    }
    if (angles.empty())
        angles.push_back(0);
    for (auto& a : angles)
        if (!std::isfinite(a))
            throw runtime_error("INVALID: non-finite angle");
    vector<array<double, 16>> bases;
    if (shape.kind == ShapeDef::Kind::PolygonExtrusion) {
        string mode = partj.at("orientation_mode").s(cfg.extra.at("orientation_mode").s("top_bottom"));
        if (mode != "top_bottom" && mode != "top_bottom_down")
            throw runtime_error("UNSUPPORTED: orientation_mode '" + mode + "' for polygonal extrusion " +
                                shape.version_id +
                                "; v1 supports only top/bottom faces as down faces for extruded polygons");
        limitations.push_back(
            "Polygonal extrusions: only top/bottom logical faces may be down in v1; side-face-down orientations are rejected/not generated (explicit limitation).");
        bases.push_back(mat_identity());
        // Per-part constraints override the global search default.  Do not use
        // `part.b(true) || global.b(true)` here: either side defaulting to true
        // would make an explicit `false` on the other side ineffective.
        const bool allow_flip =
            partj.has("allow_flip") ? partj.at("allow_flip").b() : cfg.extra.at("allow_flip").b(true);
        if (allow_flip)
            bases.push_back(mat_rot_x(180.0));
    } else {
        string down = partj.at("down_faces").s(cfg.extra.at("down_faces").s("all"));
        if (down != "all")
            throw runtime_error("UNSUPPORTED: box down_faces='" + down +
                                "' in v1; only 'all' (all six box faces) is implemented");
        // The signed-permutation rotations already cover all axis-aligned box poses.
        angles = {0.};
        vector<int> perm = {0, 1, 2};
        do {
            for (int signs = 0; signs < 8; ++signs) {
                double R[3][3]{};
                for (int r = 0; r < 3; ++r) {
                    int c = perm[r];
                    R[r][c] = (signs & (1 << r)) ? -1.0 : 1.0;
                }
                double det = R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1]) -
                             R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0]) +
                             R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]);
                if (det > 0) {
                    array<double, 16> T = mat_identity();
                    for (int r = 0; r < 3; ++r)
                        for (int c = 0; c < 3; ++c)
                            T[r * 4 + c] = R[r][c];
                    bases.push_back(T);
                }
            }
        } while (next_permutation(perm.begin(), perm.end()));
        limitations.push_back(
            "Boxes: all six local faces are considered as down orientations; boxes remain parallel to the container axes.");
    }
    vector<OrientedShape> out;
    unordered_set<string> seen;
    bool anySupportedFace = false;
    for (auto& base : bases)
        for (double a : angles) {
            array<double, 16> T = mat_mul(mat_rot_z(a), base);
            // The area threshold is opt-in and defaults to zero, i.e. every
            // non-degenerate logical face is allowed.  If configured, it remains a
            // strict lower bound for compatibility with existing inputs.
            if (min_down_area > 0.0) {
                const double downArea = (shape.kind == ShapeDef::Kind::Box) ? box_down_face_area(shape, T)
                                                                            : poly_area_abs(shape.base_poly);
                if (!(downArea > min_down_area + 1e-9))
                    continue;
            }
            anySupportedFace = true;
            try {
                auto o = finish_orientation(shape, {T});
                if (seen.insert(o.orient_key).second)
                    out.push_back(move(o));
            } catch (const runtime_error&) { /* degenerate orientation for symmetric shape; skip */
            }
        }
    if (!anySupportedFace || out.empty()) {
        const string policy =
            min_down_area > 0.0
                ? "no logical down face has area strictly greater than configured min_down_face_area_mm2=" +
                      fmt_num(min_down_area)
                : "no usable logical down face orientation";
        limitations.push_back(
            "Part version " + shape.version_id + ": " + policy +
            "; zero orientations were generated and this version cannot be placed under the declared rules.");
        return out;
    }
    return out;
}
void effective_version_inner_capacity(const PartType& pt, const Version& v, double& ix, double& iy,
                                      double& iz, double& cap_ml) {
    const auto& A = pt.adjustable;
    if (v.shape.kind == ShapeDef::Kind::Box) {
        Vec3 outer = v.shape.base_box_size;
        if (v.has_declared_inner) {
            ix = v.declared_inner.x;
            iy = v.declared_inner.y;
            iz = v.declared_inner.z;
        } else {
            ix = outer.x - 2 * A.wall_mm;
            iy = outer.y - 2 * A.wall_mm;
            iz = outer.z - A.bottom_mm - (A.lid_mm > 0 ? A.lid_mm : 0.0);
        }
    } else {
        ix = iy = iz = 0;
    }
    if (v.declared_capacity_ml >= 0)
        cap_ml = v.declared_capacity_ml;
    else
        cap_ml = (ix > 0 && iy > 0 && iz > 0) ? ix * iy * iz / 1000.0 : 0.0;
}
static bool validate_adjustable_version(const PartType& pt, const Version& v, string& reason) {
    const auto& A = pt.adjustable;
    if (!A.present)
        return true;
    if (v.shape.kind != ShapeDef::Kind::Box) {
        reason = "adjustable container version is not a box; capacity check not defined";
        return false;
    }
    double ix = 0, iy = 0, iz = 0, cap_ml = 0;
    effective_version_inner_capacity(pt, v, ix, iy, iz, cap_ml);
    if (ix <= 0 || iy <= 0 || iz <= 0) {
        reason = "non-positive inner space";
        return false;
    }
    if (ix + 1e-9 < A.min_inner.x || iy + 1e-9 < A.min_inner.y || iz + 1e-9 < A.min_inner.z) {
        reason = "inner dimensions below minimum";
        return false;
    }
    if (cap_ml + 1e-7 < A.required_volume_ml) {
        reason = string(v.declared_capacity_ml >= 0 ? "declared " : "") + "inner capacity " +
                 fmt_num(cap_ml) + " mL < required " + fmt_num(A.required_volume_ml) + " mL";
        return false;
    }
    return true;
}

static int parse_phase(const Json& j, const string& id) {
    if (j.is_num()) {
        int p = (int)llround(j.n());
        if (p >= 1 && p <= 3)
            return p - 1;
    }
    if (j.is_str()) {
        string s = j.s();
        for (auto& c : s)
            c = (char)tolower((unsigned char)c);
        if (s == "public" || s == "public_board" || s == "common_board" || s == "common" || s == "1")
            return 0;
        if (s == "fixed" || s == "fixed_box" || s == "fixed_container" || s == "phase1" || s == "2")
            return 1;
        if (s == "adjustable" || s == "adjustable_box" || s == "adjustable_container" || s == "phase2" ||
            s == "3")
            return 2;
    }
    throw runtime_error("INVALID: part '" + id +
                        "' has unknown phase; use 1/2/3 or public_board/fixed_box/adjustable_box");
}
double read_box_max_lid_mm(const Json& boxj) {
    if (!boxj.is_obj() || !boxj.has("max_lid_mm"))
        return 10.0;
    const Json& lid = boxj.at("max_lid_mm");
    if (!lid.is_num())
        throw runtime_error("INVALID: max_lid_mm must be a finite nonnegative number");
    const double value = lid.n();
    if (!std::isfinite(value) || value < 0.0)
        throw runtime_error("INVALID: max_lid_mm must be finite and nonnegative");
    return value;
}
namespace {

enum class SearchOptionKind { Bool, Integer, Number, String, StringArray, Object };

struct LayeredSearchOptionSpec {
    const char* key;
    SearchOptionKind kind;
};

// Single source of truth for layered/contact search options.  The same table
// drives both input validation and engine selection, so a newly added option
// cannot be accepted by the parser while silently leaving the standard beam
// engine selected.
constexpr LayeredSearchOptionSpec kLayeredSearchOptionSpecs[] = {
    {"allow_layers", SearchOptionKind::Bool},
    {"allow_endpoint_anchor", SearchOptionKind::Bool},
    {"first_solution_only", SearchOptionKind::Bool},
    {"geometric_packing", SearchOptionKind::Bool},
    {"nominal_three_contacts", SearchOptionKind::Bool},
    {"batch_by_part", SearchOptionKind::Bool},
    {"fitted_contact_bands", SearchOptionKind::Bool},
    {"fitted_contact_fallback_only", SearchOptionKind::Bool},
    {"fixed_support_fallback", SearchOptionKind::Bool},
    {"improve_after_solution", SearchOptionKind::Bool},
    {"rectangular_cavity_filter", SearchOptionKind::Bool},
    {"root_face_first", SearchOptionKind::Bool},
    {"single_side_contact_fallback", SearchOptionKind::Bool},
    {"critical_z_alignments", SearchOptionKind::Bool},
    {"lazy_reuse_workspace", SearchOptionKind::Bool},
    {"candidate_reuse_probe", SearchOptionKind::Bool},
    {"box_aabb_lookahead_prune", SearchOptionKind::Bool},
    {"layout_graph_clearance_prune", SearchOptionKind::Bool},
    {"layout_graph_clearance_target_prune", SearchOptionKind::Bool},
    {"layout_graph_contact_provenance", SearchOptionKind::Bool},
    {"layout_graph_internal_lns", SearchOptionKind::Bool},
    {"require_horizontal_support", SearchOptionKind::Bool},
    {"strict_lid_limit", SearchOptionKind::Bool},
    {"rank_wide_side_contacts", SearchOptionKind::Bool},
    {"polynomial_collision", SearchOptionKind::Bool},
    {"largest_remaining_cavity_prune", SearchOptionKind::Bool},
    {"largest_remaining_cavity_shape_prune", SearchOptionKind::Bool},
    {"largest_remaining_cavity_exact_prune", SearchOptionKind::Bool},
    {"contour_circle_contacts", SearchOptionKind::Bool},
    {"layout_graph_cold_state", SearchOptionKind::Bool},
    {"layout_graph_compact_pending_candidates", SearchOptionKind::Bool},
    {"layout_graph_height_repair", SearchOptionKind::Bool},
    {"layout_graph_remove_small_first", SearchOptionKind::Bool},
    {"layout_graph_depth_priority_enabled", SearchOptionKind::Bool},
    {"layout_graph_post_beam_repair", SearchOptionKind::Bool},
    {"layout_graph_hard_height_prune", SearchOptionKind::Bool},
    {"layout_graph_internal_solver_quality", SearchOptionKind::Bool},
    {"layout_graph_internal_node_frontier", SearchOptionKind::Bool},
    {"layout_graph_internal_bootstrap_enabled", SearchOptionKind::Bool},
    {"layout_graph_neighbor_continuation", SearchOptionKind::Bool},
    {"layout_graph_queue_retry_nodes", SearchOptionKind::Bool},

    {"min_contact_faces", SearchOptionKind::Integer},
    {"max_anchor_faces_per_part", SearchOptionKind::Integer},
    {"lazy_candidate_batch", SearchOptionKind::Integer},
    {"polynomial_max_degree", SearchOptionKind::Integer},
    {"contour_arc_tangent_samples", SearchOptionKind::Integer},
    {"contour_circle_tangent_samples", SearchOptionKind::Integer},
    {"candidate_order_seed", SearchOptionKind::Integer},
    {"single_side_contact_fallback_min_depth", SearchOptionKind::Integer},
    {"box_aabb_lookahead_horizon", SearchOptionKind::Integer},
    {"layout_graph_catalog_cache_capacity", SearchOptionKind::Integer},
    {"layout_graph_beam_width", SearchOptionKind::Integer},
    {"layout_graph_max_nodes", SearchOptionKind::Integer},
    {"layout_graph_beam_max_width", SearchOptionKind::Integer},
    {"layout_graph_beam_growth_factor", SearchOptionKind::Integer},
    {"layout_graph_blocker_max_targets_per_node", SearchOptionKind::Integer},
    {"layout_graph_cold_state_start_nodes", SearchOptionKind::Integer},
    {"layout_graph_cold_state_interval_nodes", SearchOptionKind::Integer},
    {"layout_graph_deferred_task_cap", SearchOptionKind::Integer},
    {"layout_graph_depth_window", SearchOptionKind::Integer},
    {"layout_graph_height_repair_max_moves", SearchOptionKind::Integer},
    {"layout_graph_internal_elite_source_percent", SearchOptionKind::Integer},
    {"layout_graph_internal_protected_priority_prefix", SearchOptionKind::Integer},
    {"layout_graph_node_event_limit", SearchOptionKind::Integer},
    {"layout_graph_node_frontier_width", SearchOptionKind::Integer},
    {"layout_graph_queue_capacity", SearchOptionKind::Integer},
    {"layout_graph_repair_lateral_limit", SearchOptionKind::Integer},
    {"layout_graph_retry_node_task_budget", SearchOptionKind::Integer},
    {"layout_graph_type_branch_limit", SearchOptionKind::Integer},
    {"layout_graph_wall_max_trials", SearchOptionKind::Integer},
    {"layout_graph_wall_remove_count", SearchOptionKind::Integer},
    {"layout_graph_worker_local_task_budget", SearchOptionKind::Integer},

    {"incumbent_lid_mm", SearchOptionKind::Number},
    {"min_face_overlap_ratio", SearchOptionKind::Number},
    {"min_support_overlap_ratio", SearchOptionKind::Number},
    {"polynomial_tolerance_mm", SearchOptionKind::Number},
    {"contour_anchor_min_length_mm", SearchOptionKind::Number},
    {"contour_arc_candidate_min_length_mm", SearchOptionKind::Number},
    {"contour_arc_candidate_min_radius_mm", SearchOptionKind::Number},
    {"layout_graph_memory_guard_mb", SearchOptionKind::Number},
    {"layout_graph_candidate_slice_ms", SearchOptionKind::Number},
    {"layout_graph_internal_direction_sec", SearchOptionKind::Number},
    {"layout_graph_internal_direction_absolute_cap_sec", SearchOptionKind::Number},
    {"layout_graph_internal_min_direction_sec", SearchOptionKind::Number},
    {"layout_graph_internal_add_child_yield_threshold", SearchOptionKind::Number},
    {"layout_graph_internal_wall_cooldown_sec", SearchOptionKind::Number},
    {"layout_graph_depth_pressure_high_ratio", SearchOptionKind::Number},
    {"layout_graph_depth_pressure_low_ratio", SearchOptionKind::Number},
    {"layout_graph_wall_escape_cooldown_sec", SearchOptionKind::Number},
    {"layout_graph_wall_remove_growth_factor", SearchOptionKind::Number},
    {"layout_graph_memory_accounting_every_sec", SearchOptionKind::Number},

    {"layout_graph_beam_mode", SearchOptionKind::String},
    {"layout_graph_internal_scheduler_mode", SearchOptionKind::String},

    {"priority_types", SearchOptionKind::StringArray},
    {"difficulty_type_order", SearchOptionKind::StringArray},

    {"fixed_floor_support", SearchOptionKind::Object},
};

bool starts_with_layout_graph(const std::string& key) {
    return key.rfind("layout_graph_", 0) == 0;
}

} // namespace

bool input_requests_layered_engine(const Json& raw) {
    const Json& search = raw.at("search");
    if (search.is_obj()) {
        for (const auto& spec : kLayeredSearchOptionSpecs) {
            if (!search.has(spec.key))
                continue;
            const Json& value = search.at(spec.key);
            if (spec.kind == SearchOptionKind::Bool) {
                if (value.is_bool() && value.b())
                    return true;
            } else {
                return true;
            }
        }
        // Unknown future layout_graph_* options are accepted for forward
        // compatibility and still select the layered/contact engine.
        for (const auto& [key, value] : search.o()) {
            if (!starts_with_layout_graph(key))
                continue;
            if (value.is_bool()) {
                if (value.b())
                    return true;
            } else {
                return true;
            }
        }
    }
    const Json& parts = raw.at("parts");
    if (parts.is_arr()) {
        for (const auto& part : parts.a()) {
            if (part.is_obj() && part.at("floor_only").is_bool() && part.at("floor_only").b())
                return true;
        }
    }
    return false;
}

bool search_requests_layout_graph(const Json& search) {
    if (!search.is_obj())
        return false;
    for (const auto& [key, value] : search.o()) {
        if (!starts_with_layout_graph(key))
            continue;
        if (value.is_bool()) {
            if (value.b())
                return true;
        } else {
            return true;
        }
    }
    return false;
}

SearchConfig parse_search_config(const Json& j) {
    SearchConfig c;
    if (!j.is_obj())
        return c;
    auto invalid = [&](const char* k, const string& why) -> void {
        throw runtime_error("INVALID: search." + string(k) + " " + why);
    };
    auto getb = [&](const char* k, bool def) -> bool {
        if (!j.has(k))
            return def;
        const Json& v = j.at(k);
        if (!v.is_bool())
            invalid(k, "must be a boolean");
        return v.b();
    };
    auto getn = [&](const char* k, double def) -> double {
        if (!j.has(k))
            return def;
        const Json& v = j.at(k);
        if (!v.is_num() || !std::isfinite(v.n()))
            invalid(k, "must be a finite number");
        return v.n();
    };
    auto geti = [&](const char* k, long long def) -> long long {
        if (!j.has(k))
            return def;
        const Json& v = j.at(k);
        if (!v.is_num() || !std::isfinite(v.n()) || std::floor(v.n()) != v.n() ||
            std::fabs(v.n()) > 9007199254740991.0)
            invalid(k, "must be a finite integer");
        return static_cast<long long>(v.n());
    };
    auto getsize = [&](const char* k, long long def, long long lower) -> size_t {
        const long long raw = geti(k, def);
        if (raw < lower)
            invalid(k, "must be >= " + to_string(lower));
        if (static_cast<unsigned long long>(raw) > numeric_limits<size_t>::max())
            invalid(k, "is out of range");
        return static_cast<size_t>(raw);
    };

    const long long threads = geti("threads", 8);
    if (threads < 1 || threads > numeric_limits<int>::max())
        invalid("threads", "must be >= 1 and fit in a 32-bit signed integer");
    c.threads = static_cast<int>(threads);
    c.time_budget_sec = getn("time_budget_sec", 0.0);
    if (!(c.time_budget_sec >= 0.0))
        invalid("time_budget_sec", "must be >= 0");
    c.beam_width = getsize("beam_width", 64, 1);
    c.max_candidates_per_state = getsize("max_candidates_per_state", 512, 1);
    c.probe_candidates = getsize("probe_candidates", 64, 1);
    c.probe_shortlist = getsize("probe_shortlist", 4, 0);
    c.probe_attempt_budget = getsize("probe_attempt_budget", 16384, 1);
    c.expansion_attempt_budget = getsize("expansion_attempt_budget", 32768, 1);
    c.multi_type_branch = getb("multi_type_branch", false);
    c.max_type_branches = getsize("max_type_branches", 1, 1);
    c.max_expansions = getsize("max_expansions", 0, 0);
    c.max_local_states = getsize("max_local_states", 24, 0);
    c.sample_step_mm = getn("sample_step_mm", 1.0);
    if (!(c.sample_step_mm > 0.0))
        invalid("sample_step_mm", "must be > 0");
    c.contact_tol_mm = getn("contact_tol_mm", 0.05);
    if (c.contact_tol_mm < 0.0)
        invalid("contact_tol_mm", "must be >= 0");
    c.collision_eps_mm = getn("collision_eps_mm", 1e-6);
    if (c.collision_eps_mm < 0.0)
        invalid("collision_eps_mm", "must be >= 0");
    c.point_distinct_eps_mm = getn("point_distinct_eps_mm", 1e-3);
    if (c.point_distinct_eps_mm < 0.0)
        invalid("point_distinct_eps_mm", "must be >= 0");
    c.memory_budget_mb = getsize("memory_budget_mb", 512, 1);
    c.checkpoint_every_layers = getsize("checkpoint_every_layers", 1, 1);
    c.max_states_per_height_bucket = getsize("max_states_per_height_bucket", 2, 1);
    c.produce_scad = getb("produce_scad", true);
    const long long seed = geti("seed", 1);
    if (seed < 0 || static_cast<unsigned long long>(seed) > numeric_limits<unsigned>::max())
        invalid("seed", "must be in unsigned integer range");
    c.seed = static_cast<unsigned>(seed);
    c.retry_on_exhaustion = getb("retry_on_exhaustion", false);
    c.retry_restart_from_root = getb("retry_restart_from_root", false);
    c.retry_limit = getsize("retry_limit", 32, 0);
    c.retry_scale = getn("retry_scale", 2.0);
    if (!(c.retry_scale > 1.0))
        invalid("retry_scale", "must be > 1");
    c.extra = j;

    // Geometry/orientation options in the same search object are part of the
    // documented schema too.  Validate their types and enums here so malformed
    // values cannot silently fall back to defaults deeper in pose generation.
    if (j.has("angle_step_deg")) {
        const double value = getn("angle_step_deg", 90.0);
        if (!(value > 0.0 && value <= 360.0))
            invalid("angle_step_deg", "must be in (0,360]");
    }
    if (j.has("min_down_face_area_mm2")) {
        const double value = getn("min_down_face_area_mm2", 0.0);
        if (value < 0.0)
            invalid("min_down_face_area_mm2", "must be >= 0");
    }
    if (j.has("angles_deg")) {
        const Json& values = j.at("angles_deg");
        if (!values.is_arr())
            invalid("angles_deg", "must be an array of finite numbers");
        for (const auto& value : values.a())
            if (!value.is_num() || !std::isfinite(value.n()))
                invalid("angles_deg", "must be an array of finite numbers");
    }
    if (j.has("allow_flip"))
        (void)getb("allow_flip", true);
    if (j.has("orientation_mode")) {
        const Json& value = j.at("orientation_mode");
        if (!value.is_str() || (value.s() != "top_bottom" && value.s() != "top_bottom_down"))
            invalid("orientation_mode", "must be 'top_bottom' or 'top_bottom_down'");
    }
    if (j.has("down_faces")) {
        const Json& value = j.at("down_faces");
        if (!value.is_str() || value.s() != "all")
            invalid("down_faces", "must be 'all'");
    }

    // Layered/contact options share one specification table with engine
    // selection.  Validate their JSON types at the canonical boundary; range
    // checks that depend on a particular option follow below.
    if (j.has("floor_only"))
        invalid("floor_only", "must be specified on a part, not inside search");
    for (const auto& spec : kLayeredSearchOptionSpecs) {
        if (!j.has(spec.key))
            continue;
        const Json& value = j.at(spec.key);
        switch (spec.kind) {
            case SearchOptionKind::Bool:
                (void)getb(spec.key, false);
                break;
            case SearchOptionKind::Integer:
                (void)geti(spec.key, 0);
                break;
            case SearchOptionKind::Number:
                (void)getn(spec.key, 0.0);
                break;
            case SearchOptionKind::String:
                if (!value.is_str())
                    invalid(spec.key, "must be a string");
                break;
            case SearchOptionKind::StringArray:
                if (!value.is_arr())
                    invalid(spec.key, "must be an array of strings");
                for (const auto& item : value.a())
                    if (!item.is_str())
                        invalid(spec.key, "must be an array of strings");
                break;
            case SearchOptionKind::Object:
                if (!value.is_obj())
                    invalid(spec.key, "must be an object");
                break;
        }
    }

    if (j.has("min_contact_faces")) {
        const long long faces = geti("min_contact_faces", 3);
        if (faces != 2 && faces != 3)
            invalid("min_contact_faces", "must be 2 or 3");
    }
    if (j.has("lazy_candidate_batch")) {
        const long long batch = geti("lazy_candidate_batch", 0);
        if (batch < 0 || batch > 32)
            invalid("lazy_candidate_batch", "must be in [0,32]");
    }
    if (j.has("max_anchor_faces_per_part")) {
        const long long faces = geti("max_anchor_faces_per_part", 0);
        if (faces < 0 || faces > 100000)
            invalid("max_anchor_faces_per_part", "must be in [0,100000]");
    }
    if (j.has("polynomial_max_degree")) {
        const long long degree = geti("polynomial_max_degree", 4);
        if (degree < 1 || degree > 5)
            invalid("polynomial_max_degree", "must be in [1,5]");
    }
    for (const char* k : {"contour_arc_tangent_samples", "contour_circle_tangent_samples"}) {
        if (j.has(k) && geti(k, 8) < 1)
            invalid(k, "must be >= 1");
    }
    if (j.has("candidate_order_seed") && geti("candidate_order_seed", 0) < 0)
        invalid("candidate_order_seed", "must be >= 0");
    if (j.has("single_side_contact_fallback_min_depth") &&
        geti("single_side_contact_fallback_min_depth", 0) < 0)
        invalid("single_side_contact_fallback_min_depth", "must be >= 0");
    if (j.has("box_aabb_lookahead_horizon") && geti("box_aabb_lookahead_horizon", 6) < 0)
        invalid("box_aabb_lookahead_horizon", "must be >= 0");
    if (j.has("layout_graph_catalog_cache_capacity")) {
        const long long capacity = geti("layout_graph_catalog_cache_capacity", 512);
        if (capacity < 0 || capacity > 8192)
            invalid("layout_graph_catalog_cache_capacity", "must be in [0,8192]");
    }
    if (j.has("layout_graph_beam_mode")) {
        const Json& value = j.at("layout_graph_beam_mode");
        if (!value.is_str() || (value.s() != "online" && value.s() != "layer_barrier"))
            invalid("layout_graph_beam_mode", "must be 'online' or 'layer_barrier'");
    }
    if (j.has("layout_graph_internal_scheduler_mode")) {
        const Json& value = j.at("layout_graph_internal_scheduler_mode");
        if (!value.is_str() || (value.s() != "solver_quality" && value.s() != "memory_experiment"))
            invalid("layout_graph_internal_scheduler_mode",
                    "must be 'solver_quality' or 'memory_experiment'");
    }
    return c;
}
static string make_fixed_hash_json(const Json& raw, const string& input_version) {
    Json fx(Json::Object{});
    fx["input_version"] = input_version;
    if (raw.has("box"))
        fx["box"] = raw.at("box");
    if (raw.has("container"))
        fx["container"] = raw.at("container");
    if (raw.has("box_inner_size_mm"))
        fx["box_inner_size_mm"] = raw.at("box_inner_size_mm");
    if (raw.has("geometry_defaults"))
        fx["geometry_defaults"] = raw.at("geometry_defaults");
    if (raw.at("search").is_obj()) {
        Json s(Json::Object{});
        for (const char* k : {"angle_step_deg", "angles_deg", "orientation_mode", "allow_flip", "down_faces",
                              "contact_tol_mm", "collision_eps_mm", "point_distinct_eps_mm"})
            if (raw.at("search").has(k))
                s[k] = raw.at("search").at(k);
        fx["geometry_search"] = s;
    }
    Json fixedParts(Json::Array{});
    for (auto& p : raw.at("parts").a()) {
        bool adjustable = p.has("adjustable") && !p.at("adjustable").is_null();
        if (!adjustable)
            fixedParts.push_back(p);
    }
    fx["fixed_parts"] = fixedParts;
    return json_dump(fx, 0);
}
static void validate_input_document(const Json& raw) {
    if (!raw.is_obj())
        throw runtime_error("INVALID: packing input must be a JSON object");

    const string canonical_schema = "cavity-packer-packing-input/v1";
    bool canonical = false;
    if (raw.has("schema")) {
        if (!raw.at("schema").is_str() || raw.at("schema").s().empty())
            throw runtime_error("INVALID: schema must be a non-empty string");
        if (raw.at("schema").s() != canonical_schema)
            throw runtime_error("INVALID: unsupported input schema '" + raw.at("schema").s() + "'");
        canonical = true;
    }
    if (raw.has("units")) {
        if (!raw.at("units").is_str() || raw.at("units").s() != "mm")
            throw runtime_error("INVALID: units must be 'mm'");
    } else if (canonical) {
        throw runtime_error("INVALID: " + canonical_schema + " requires units='mm'");
    }
    if (canonical) {
        if (!raw.has("game") || !raw.at("game").is_str() || raw.at("game").s().empty())
            throw runtime_error("INVALID: " + canonical_schema + " requires a non-empty game string");
        if (!raw.has("box") || !raw.at("box").is_obj())
            throw runtime_error("INVALID: " + canonical_schema + " requires a box object");
    }
    if (raw.has("search") && !raw.at("search").is_obj())
        throw runtime_error("INVALID: search must be an object");
    if (raw.at("search").has("max_solutions"))
        throw runtime_error(
            "UNSUPPORTED: search option 'max_solutions' has been removed; all found improvements are retained");

    if (!raw.has("parts") || !raw.at("parts").is_arr())
        throw runtime_error("INVALID: missing parts array");
    const auto& parts = raw.at("parts").a();
    if (parts.empty())
        throw runtime_error("INVALID: parts must contain at least one part");
    if (!canonical)
        return;

    static const unordered_set<string> roles = {"container",       "adjustable_container", "board",
                                                "loose_component", "flat_component",       "fixed_group",
                                                "spacer"};
    static const unordered_set<string> simplify_modes = {"box", "outline",  "auto",     "aabb",
                                                         "obb", "cylinder", "primitive"};
    static const unordered_set<string> phases = {"public_board", "fixed_box", "adjustable_box"};
    for (size_t i = 0; i < parts.size(); ++i) {
        const Json& part = parts[i];
        if (!part.is_obj())
            throw runtime_error("INVALID: parts[" + to_string(i) + "] must be an object");
        string id = part.at("id").s();
        if (!part.at("id").is_str() || id.empty())
            throw runtime_error("INVALID: parts[" + to_string(i) + "] must have a non-empty id");
        if (!part.has("role") || !part.at("role").is_str() || roles.find(part.at("role").s()) == roles.end())
            throw runtime_error("INVALID: part '" + id + "' has invalid or missing role");
        if (!part.has("quantity") || !part.at("quantity").is_num() || !isfinite(part.at("quantity").n()) ||
            part.at("quantity").n() < 1.0 || floor(part.at("quantity").n()) != part.at("quantity").n())
            throw runtime_error("INVALID: part '" + id + "' quantity must be a positive integer");
        if (!part.has("phase") || !part.at("phase").is_str() ||
            phases.find(part.at("phase").s()) == phases.end())
            throw runtime_error("INVALID: part '" + id + "' has invalid or missing phase");
        if (!part.has("simplify") || !part.at("simplify").is_obj())
            throw runtime_error("INVALID: part '" + id + "' must have a simplify object");
        const Json& simplify = part.at("simplify");
        if (!simplify.has("mode") || !simplify.at("mode").is_str() ||
            simplify_modes.find(simplify.at("mode").s()) == simplify_modes.end())
            throw runtime_error("INVALID: part '" + id + "' has invalid or missing simplify.mode");
    }
}

Problem parse_problem(const Json& raw, const string& source_path, bool build_poses) {
    validate_input_document(raw);
    Problem pb;
    pb.raw_input = raw;
    pb.source_path = source_path;
    pb.input_version = raw.at("input_version").s(raw.at("version").s("1"));
    Json boxj = raw.at("box");
    if (boxj.is_null())
        boxj = raw.at("container");
    Vec3 bsz;
    if (boxj.is_obj() && boxj.at("inner_size_mm").is_arr())
        bsz = read_size3(boxj.at("inner_size_mm"), "box.inner_size_mm");
    else if (raw.at("box_inner_size_mm").is_arr())
        bsz = read_size3(raw.at("box_inner_size_mm"), "box_inner_size_mm");
    else
        throw runtime_error("INVALID: missing box.inner_size_mm [L,W,H]");
    pb.boxL = bsz.x;
    pb.boxW = bsz.y;
    pb.boxH = bsz.z;
    double requestedLid = read_box_max_lid_mm(boxj);
    if (requestedLid > 10.0 + 1e-12) {
        pb.limitations.push_back(
            "Input requested max_lid_mm >10; the hard v1 limit is 10 mm, so it was clamped to 10 mm.");
        requestedLid = 10.0;
    }
    pb.max_lid_mm = requestedLid;
    pb.zmax = pb.boxH + requestedLid;
    pb.cfg = parse_search_config(raw.at("search"));
    unordered_set<string> ids;
    for (auto& pj : raw.at("parts").a()) {
        PartType pt;
        pt.original_part = pj;
        pt.id = pj.at("id").s();
        if (pt.id.empty())
            throw runtime_error("INVALID: part missing id");
        if (!ids.insert(pt.id).second)
            throw runtime_error("INVALID: duplicate part id '" + pt.id + "'");
        pt.name = pj.at("name").s(pt.id);
        pt.group = pj.at("group").s("");
        long long qty = llround(pj.at("quantity").n(0));
        if (qty <= 0)
            throw runtime_error("INVALID: part '" + pt.id + "' quantity must be positive");
        pt.quantity = (int)qty;
        pt.phase = parse_phase(pj.has("phase") ? pj.at("phase") : Json(1), pt.id);
        if (pj.has("allow_flip") && !pj.at("allow_flip").is_bool())
            throw runtime_error("INVALID: part '" + pt.id + "' allow_flip must be a boolean");
        if (pj.has("floor_only") && !pj.at("floor_only").is_bool())
            throw runtime_error("INVALID: part '" + pt.id + "' floor_only must be a boolean");
        if (pj.has("down_faces")) {
            const Json& value = pj.at("down_faces");
            if (!value.is_str() || value.s() != "all")
                throw runtime_error("INVALID: part '" + pt.id + "' down_faces must be 'all'");
        }
        if (pj.has("orientation_mode")) {
            const Json& value = pj.at("orientation_mode");
            if (!value.is_str() || (value.s() != "top_bottom" && value.s() != "top_bottom_down"))
                throw runtime_error("INVALID: part '" + pt.id +
                                    "' orientation_mode must be 'top_bottom' or 'top_bottom_down'");
        }
        if (pj.has("angles_deg")) {
            const Json& values = pj.at("angles_deg");
            if (!values.is_arr())
                throw runtime_error("INVALID: part '" + pt.id +
                                    "' angles_deg must be an array of finite numbers");
            for (const auto& value : values.a())
                if (!value.is_num() || !std::isfinite(value.n()))
                    throw runtime_error("INVALID: part '" + pt.id +
                                        "' angles_deg must be an array of finite numbers");
        }
        if (pj.has("adjustable") && pj.at("adjustable").is_obj()) {
            pt.adjustable.present = true;
            const Json& A = pj.at("adjustable");
            pt.adjustable.required_volume_ml = A.at("required_volume_ml").n(0);
            if (pt.adjustable.required_volume_ml < 0)
                throw runtime_error("INVALID: negative required_volume_ml for " + pt.id);
            if (A.at("min_inner_mm").is_arr())
                pt.adjustable.min_inner = read_size3(A.at("min_inner_mm"), "adjustable.min_inner_mm");
            pt.adjustable.wall_mm = A.at("wall_mm").n(0);
            pt.adjustable.bottom_mm = A.at("bottom_mm").n(0);
            pt.adjustable.lid_mm = A.at("lid_mm").n(0);
            pt.adjustable.container_note = A.at("note").s("");
            if (pt.adjustable.wall_mm < 0 || pt.adjustable.bottom_mm < 0 || pt.adjustable.lid_mm < 0)
                throw runtime_error("INVALID: negative wall/bottom/lid thickness for " + pt.id);
        }
        vector<Json> versionJsons;
        if (pj.at("versions").is_arr() && !pj.at("versions").a().empty()) {
            for (auto& v : pj.at("versions").a())
                versionJsons.push_back(v);
        } else if (pj.at("geometry").is_obj()) {
            Json v(Json::Object{});
            v["id"] = "default";
            v["geometry"] = pj.at("geometry");
            versionJsons.push_back(v);
        } else if (pj.at("size_versions_mm").is_arr() && !pj.at("size_versions_mm").a().empty()) {
            int idx = 0;
            for (auto& szj : pj.at("size_versions_mm").a()) {
                Json v(Json::Object{});
                v["id"] = "size-" + to_string(++idx);
                Json g(Json::Object{});
                g["type"] = "box";
                g["size_mm"] = szj;
                v["geometry"] = g;
                versionJsons.push_back(v);
            }
        } else {
            throw runtime_error("INVALID: part '" + pt.id + "' has no geometry/versions/size_versions_mm");
        }
        for (size_t vi = 0; vi < versionJsons.size(); ++vi) {
            Json vj = versionJsons[vi];
            string vid = vj.at("id").s("v" + to_string(vi + 1));
            Json gj = vj.at("geometry");
            if (gj.is_null())
                gj = vj; // allow version itself to be geometry
            Version ver;
            ver.shape = parse_shape(gj, pt.id + ":" + vid);
            ver.shape.version_id = vid;
            if (vj.has("declared_capacity_ml"))
                ver.declared_capacity_ml = vj.at("declared_capacity_ml").n(-1.0);
            if (vj.has("declared_inner_size_mm")) {
                ver.has_declared_inner = true;
                ver.declared_inner = read_size3(vj.at("declared_inner_size_mm"),
                                                "declared_inner_size_mm for " + pt.id + ":" + vid);
            }
            ver.capacity_source = vj.at("capacity_source").s("");
            if (build_poses)
                ver.orientations = build_orientations(ver.shape, pj, pb.cfg, pb.limitations);
            ver.capacity_valid = validate_adjustable_version(pt, ver, ver.capacity_reason);
            if (pt.adjustable.present)
                pb.first_adjustable_phase = min(pb.first_adjustable_phase, pt.phase);
            pt.versions.push_back(move(ver));
        }
        if (pt.versions.empty())
            throw runtime_error("INVALID: part '" + pt.id + "' has no versions");
        for (auto& v : pt.versions) {
            if (!v.capacity_valid)
                continue;
            if (!v.orientations.empty())
                ++pt.placeable_version_count;
            for (auto& o : v.orientations) {
                ++pt.static_total_orientation_count;
                double vol = o.bboxW * o.bboxD * o.height;
                if (o.bboxW <= pb.boxL + 1e-6 && o.bboxD <= pb.boxW + 1e-6 && o.height <= pb.zmax + 1e-6) {
                    ++pt.static_fit_orientation_count;
                    pt.static_max_bbox_volume = max(pt.static_max_bbox_volume, vol);
                    if (pt.static_min_bbox_volume <= 0 || vol < pt.static_min_bbox_volume)
                        pt.static_min_bbox_volume = vol;
                }
            }
        }
        pb.parts.push_back(move(pt));
    }
    // Part indices and keys are local to one input.  phase 0/1/2 are the only phases.
    for (auto& pt : pb.parts)
        if (pt.phase < 0 || pt.phase > 2)
            throw runtime_error("INVALID: part " + pt.id + " has unsupported phase");
    // Explicitly report the large-side-face limitation for extruded polygons.
    size_t largeSideFaces = 0;
    bool has_boxes = false;
    for (auto& pt : pb.parts)
        for (auto& v : pt.versions) {
            has_boxes |= v.shape.kind == ShapeDef::Kind::Box;
            if (v.shape.kind == ShapeDef::Kind::PolygonExtrusion) {
                for (auto& sf : v.shape.base_poly.outer) {
                    (void)sf;
                }
                auto sides = build_side_faces(v.shape.base_poly);
                for (auto& f : sides)
                    if (len2(f.b - f.a) * v.shape.height > 100.0 + 1e-9)
                        ++largeSideFaces;
            }
        }
    if (largeSideFaces) {
        pb.limitations.push_back(
            to_string(largeSideFaces) +
            " polygonal-extrusion side faces have area >100 mm^2 but are not offered as down orientations in v1. This is an explicit unsupported orientation class, not a silent box approximation.");
    }
    if (raw.at("limitations").is_arr())
        for (auto& x : raw.at("limitations").a())
            if (x.is_str())
                pb.limitations.push_back("INPUT: " + x.s());
    // Saved states can contain oblique boxes, and saved cursor/orientation
    // indices describe the old candidate order.
    const string box_policy = has_boxes ? "|axis-aligned-boxes-v1" : "";
    pb.full_hash = to_string(fnv1a64(json_dump(raw, 0) + box_policy));
    pb.fixed_hash = to_string(fnv1a64(make_fixed_hash_json(raw, pb.input_version) + box_policy));
    return pb;
}

// ---------------------------------------------------------------------------
// Placements, contacts, canonical states
// ---------------------------------------------------------------------------

Problem parse_problem_text(const string& txt) {
    Json j = JsonParser(txt).parse();
    return parse_problem(j, "<selftest>");
}

int find_orientation(const Problem& pb, int ti, double w, double d, double h) {
    const auto& pt = pb.parts[ti];
    for (size_t vi = 0; vi < pt.versions.size(); ++vi) {
        if (!pt.versions[vi].capacity_valid)
            continue;
        for (size_t oi = 0; oi < pt.versions[vi].orientations.size(); ++oi) {
            const auto& o = pt.versions[vi].orientations[oi];
            if (fabs(o.bboxW - w) < 1e-5 && fabs(o.bboxD - d) < 1e-5 && fabs(o.height - h) < 1e-5)
                return (int)oi;
        }
    }
    return -1;
}
