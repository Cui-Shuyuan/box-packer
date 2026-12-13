// Fast contact proof path used by candidate generation and validation tests.
#pragma once

#include "core/geometry_model.hpp"
#include "input/model.hpp"
#include "solver/search_types.hpp"
#include "solver/state.hpp"

#include <cstddef>
#include <vector>

struct ContactFastResult {
    bool satisfied = false;
    bool usedFallback = false;
    std::size_t eventsConsidered = 0;
    std::size_t pointsExamined = 0;
};


// Incremental proof accumulator exposed for fast-path regression tests.
struct ContactProofAccumulator {
    double point_distinct_eps = 1e-3;
    std::size_t events = 0;
    std::size_t points_examined = 0;
    bool has_first = false, has_second = false;
    std::uint64_t first_face = 0, second_face = 0;
    std::vector<Vec3> points;
    explicit ContactProofAccumulator(double eps) : point_distinct_eps(eps) {}
    bool add(std::uint64_t target_face, const std::vector<Vec3>& raw_points);
    bool satisfied() const { return has_first && has_second && points.size() >= 2; }
};

bool candidate_collides_cached(const OrientedShape& shape, double z0,
                               const Poly& candidate_footprint,
                               const CollisionAabbGrid& grid, int prior_index,
                               double eps);
bool evaluate_contacts_fast(const Problem& problem, const Placement& placement,
                            const std::vector<Placement>& prior,
                            const SearchConfig& config,
                            const CollisionAabbGrid* grid = nullptr,
                            ContactFastResult* out = nullptr);
