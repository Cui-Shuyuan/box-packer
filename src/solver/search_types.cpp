// Non-trivial shared search-type helpers.
#include "search_types.hpp"

#include "core/geometry_ops.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

using namespace std;

chrono::steady_clock::time_point search_deadline_after(chrono::steady_clock::time_point start,
                                                       double seconds) {
    using Clock = chrono::steady_clock;
    if (!isfinite(seconds) || seconds < 0)
        throw runtime_error("INVALID: time budget must be finite and nonnegative (0 is unlimited)");
    if (seconds == 0)
        return Clock::time_point::max();
    const auto max_seconds = chrono::duration<double>(Clock::time_point::max().time_since_epoch()).count() -
                             chrono::duration<double>(start.time_since_epoch()).count();
    if (seconds >= max_seconds)
        throw runtime_error("INVALID: time budget exceeds the clock range");
    return start + chrono::duration_cast<Clock::duration>(chrono::duration<double>(seconds));
}

void CollisionAabbGrid::build(const Problem& pb, const State& state) {
    nx = max(1, (int)ceil(pb.boxL / cell) + 1);
    ny = max(1, (int)ceil(pb.boxW / cell) + 1);
    cells.assign((size_t)nx * ny, {});
    stamp.assign(state.placements.size(), -1);
    priorWorld.resize(state.placements.size());
    priorEdges.resize(state.placements.size());
    priorBounds.resize(state.placements.size());
    priorZ0.resize(state.placements.size());
    priorZ1.resize(state.placements.size());
    for (size_t i = 0; i < state.placements.size(); ++i) {
        const auto& q = state.placements[i];
        const auto& qo = oriented_of(pb, q);
        priorWorld[i] = world_footprint(qo, q);
        priorEdges[i] = all_edges(priorWorld[i]);
        priorZ0[i] = um2mm(q.z_um);
        priorZ1[i] = priorZ0[i] + qo.height;
        double x0 = um2mm(q.x_um), y0 = um2mm(q.y_um);
        double x1 = x0 + qo.bboxW, y1 = y0 + qo.bboxD;
        priorBounds[i] = {x0, y0, x1, y1};
        int ix0 = max(0, min(nx - 1, (int)floor(x0 / cell)));
        int ix1 = max(0, min(nx - 1, (int)floor(x1 / cell)));
        int iy0 = max(0, min(ny - 1, (int)floor(y0 / cell)));
        int iy1 = max(0, min(ny - 1, (int)floor(y1 / cell)));
        for (int ix = ix0; ix <= ix1; ++ix)
            for (int iy = iy0; iy <= iy1; ++iy)
                cells[(size_t)ix * ny + iy].push_back((int)i);
    }
}

void CollisionAabbGrid::query(double x0, double y0, double x1, double y1, std::vector<int>& out) {
    out.clear();
    ++queryStamp;
    int ix0 = max(0, min(nx - 1, (int)floor(x0 / cell)));
    int ix1 = max(0, min(nx - 1, (int)floor(x1 / cell)));
    int iy0 = max(0, min(ny - 1, (int)floor(y0 / cell)));
    int iy1 = max(0, min(ny - 1, (int)floor(y1 / cell)));
    for (int ix = ix0; ix <= ix1; ++ix)
        for (int iy = iy0; iy <= iy1; ++iy) {
            for (int qi : cells[(size_t)ix * ny + iy])
                if (stamp[(size_t)qi] != queryStamp) {
                    stamp[(size_t)qi] = queryStamp;
                    out.push_back(qi);
                }
        }
}
