// Shared polygon predicates and segment/contact geometry operations.
#pragma once

#include "core/geometry_model.hpp"

#include <string>
#include <utility>
#include <vector>

void ensure_winding(std::vector<Vec2>& points, bool ccw);
std::vector<Vec2> clean_contour(const std::vector<Vec2>& input);
void normalize_poly(Poly& poly);

bool point_in_contour(const Vec2& point, const std::vector<Vec2>& contour,
                      double tol = 1e-8, int* boundary = nullptr);
// -1 outside, 0 on boundary, +1 strictly inside the filled footprint.
int point_in_poly(const Vec2& point, const Poly& poly, double tol = 1e-8);

std::vector<Vec2> line_poly_contact_points(Vec2 a, Vec2 b, const Poly& poly,
                                           double tol);
std::vector<Vec2> curve_face_overlap_witnesses(const Poly& a, const Poly& b,
                                               double tol);

bool segments_proper_intersection(const Vec2& a, const Vec2& b,
                                  const Vec2& c, const Vec2& d,
                                  Vec2* out = nullptr);
bool segments_touch(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d,
                    double tol, Vec2* out = nullptr);
std::vector<std::pair<Vec2, Vec2>> all_edges(const Poly& poly);
bool bbox_overlap2(const Poly& a, const Poly& b, double tol);
bool footprint_overlap_positive(const Poly& a, const Poly& b, double tol);
