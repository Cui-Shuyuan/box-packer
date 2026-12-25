#pragma once

// Exact 1-D interval arithmetic for floating placement heights.
// Included inside namespace face_tiling.
struct FloatingOpenInterval {
    double lo = 0.;
    double hi = 0.;
};

static std::vector<std::pair<double, double>>
floating_free_height_intervals(double domain_lo, double domain_hi,
                               const std::vector<FloatingOpenInterval>& blocked) {
    constexpr double epsilon = 1e-9;
    if (domain_hi < domain_lo - epsilon)
        return {};
    std::vector<std::pair<double, double>> free{{domain_lo, domain_hi}};
    for (const auto& block : blocked) {
        if (block.hi <= block.lo + epsilon)
            continue;
        std::vector<std::pair<double, double>> next;
        for (const auto& [a, b] : free) {
            if (block.hi <= a + epsilon || block.lo >= b - epsilon) {
                next.emplace_back(a, b);
                continue;
            }
            if (block.lo > a + epsilon)
                next.emplace_back(a, std::min(b, block.lo));
            else if (std::abs(block.lo - a) <= epsilon)
                next.emplace_back(a, a);
            if (block.hi < b - epsilon)
                next.emplace_back(std::max(a, block.hi), b);
            else if (std::abs(block.hi - b) <= epsilon)
                next.emplace_back(b, b);
        }
        std::sort(next.begin(), next.end());
        std::vector<std::pair<double, double>> merged;
        for (const auto& range : next) {
            if (merged.empty() || range.first > merged.back().second + epsilon)
                merged.push_back(range);
            else
                merged.back().second = std::max(merged.back().second, range.second);
        }
        free = move(merged);
    }
    return free;
}

static std::vector<double> floating_representative_heights(double domain_lo, double domain_hi,
                                                           const std::vector<FloatingOpenInterval>& blocked) {
    constexpr double epsilon = 1e-9;
    const auto free = floating_free_height_intervals(domain_lo, domain_hi, blocked);
    std::vector<double> reps;
    for (const auto& [lo, hi] : free) {
        reps.push_back(lo);
        if (hi - lo > epsilon) {
            reps.push_back((lo + hi) * .5);
            reps.push_back(hi);
        }
    }
    std::sort(reps.begin(), reps.end());
    reps.erase(
        std::unique(reps.begin(), reps.end(), [](double a, double b) { return std::abs(a - b) <= epsilon; }),
        reps.end());
    return reps;
}

static bool floating_height_is_blocked(double value, const std::vector<FloatingOpenInterval>& blocked) {
    constexpr double epsilon = 1e-9;
    for (const auto& range : blocked)
        if (value > range.lo + epsilon && value < range.hi - epsilon)
            return true;
    return false;
}
