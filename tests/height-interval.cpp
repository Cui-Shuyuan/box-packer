#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <utility>
#include <vector>
namespace face_tiling {
#include "../src/face/floating_height_intervals.hpp"
}

int main() {
    using namespace face_tiling;
    {
        // Obstacles occupy z=0..2 and z=4..6; a height-2 part has open
        // forbidden intervals (-2,2) and (2,4).  The only contact-legal
        // height between them is the shared endpoint z=2.
        const auto reps = floating_representative_heights(0., 10., {{-2., 2.}, {2., 4.}});
        assert(std::any_of(reps.begin(), reps.end(), [](double z) { return std::abs(z - 2.) < 1e-9; }));
    }
    {
        // A positive-width free interval must produce representatives inside it.
        const auto reps = floating_representative_heights(0., 10., {{-2., 2.}});
        bool has_width = false;
        for (double z : reps)
            if (z > 2. && z < 10.)
                has_width = true;
        assert(has_width);
        assert(std::any_of(reps.begin(), reps.end(), [](double z) { return std::abs(z - 10.) < 1e-9; }));
    }
    {
        // The closed top boundary z=zmax-h is legal when it is not in an open
        // blocked interval.
        const auto reps = floating_representative_heights(0., 8., {{-2., 2.}});
        assert(std::any_of(reps.begin(), reps.end(), [](double z) { return std::abs(z - 8.) < 1e-9; }));
    }
    {
        // Touching open blocked intervals still preserve their shared endpoint.
        const auto free = floating_free_height_intervals(0., 6., {{0., 2.}, {2., 4.}});
        assert(std::any_of(free.begin(), free.end(), [](const auto& range) {
            return range.first - 1e-9 <= 2. && 2. <= range.second + 1e-9;
        }));
    }
    {
        // A probe/seed height can be inside an obstacle while the same legal
        // planar pose has legal representative heights in the free intervals.
        const auto reps = floating_representative_heights(0., 10., {{-2., 2.}});
        const bool seed_inside = floating_height_is_blocked(1., {{-2., 2.}});
        assert(seed_inside);
        assert(std::any_of(reps.begin(), reps.end(), [](double z) { return std::abs(z - 2.) < 1e-9; }));
        assert(std::any_of(reps.begin(), reps.end(), [](double z) { return std::abs(z - 10.) < 1e-9; }));
    }
    std::cout
        << "height interval tests passed: open-interval union, positive width, top endpoint, blocked seed probe\n";
}
