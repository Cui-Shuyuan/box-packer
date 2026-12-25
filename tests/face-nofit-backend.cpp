// Lightweight regression for the explicit no-fit backend injection point.
// It does not depend on D3D or on the layout gate.
#include "face_engine_harness.hpp"

using namespace face_tiling;

static void check(bool condition, const char* message) {
    if (!condition)
        throw runtime_error(message);
}

struct RecordingBackend final : public cavity_nofit::Backend {
    std::optional<cavity_nofit::Result> response;
    size_t calls = 0;
    std::vector<cavity_nofit::Line> caught_lines;
    cavity_filter::Window caught_room{};
    size_t caught_moving = 0, caught_solids = 0;
    bool caught_support_payload = false;

    std::optional<cavity_nofit::Result>
    try_any_yaw(const cavity_nofit::Polygon&, const cavity_nofit::Pieces& moving,
                const cavity_nofit::Pieces& solids, cavity_filter::Window room,
                const std::vector<cavity_nofit::Line>& lines, cavity_nofit::Budget& budget) override {
        ++calls;
        caught_lines = lines;
        caught_room = room;
        caught_moving = moving.size();
        caught_solids = solids.size();
        check(!lines.empty(), "backend received no support lines");
        check(budget.support_lines_kept == lines.size(),
              "backend was invoked before support-line screening completed");
        for (const auto& line : lines) {
            check(std::isfinite(line.normal.x) && std::isfinite(line.normal.y) &&
                      std::isfinite(line.point.x) && std::isfinite(line.point.y) && std::isfinite(line.base),
                  "backend received a nonfinite support line");
            caught_support_payload |= line.has_feature && line.has_moving_feature;
        }
        check(caught_support_payload, "backend line set contains no support-line data");
        return response;
    }
};

struct ThrowingBackend final : public cavity_nofit::Backend {
    std::optional<cavity_nofit::Result> try_any_yaw(const cavity_nofit::Polygon&, const cavity_nofit::Pieces&,
                                                    const cavity_nofit::Pieces&, cavity_filter::Window,
                                                    const std::vector<cavity_nofit::Line>&,
                                                    cavity_nofit::Budget&) override {
        throw runtime_error("backend sentinel exception");
    }
};

struct Fixture {
    Poly part;
    cavity_nofit::Pieces moving;
    cavity_filter::Window room;
};

static Fixture make_fixture() {
    Fixture fixture;
    fixture.part = {{{0, 0}, {13, 0}, {13, 1}, {0, 1}}, {}};
    const auto moving = cavity_nofit::decompose(fixture.part);
    check(moving.has_value(), "fixture decomposition failed");
    fixture.moving = *moving;
    fixture.room = {{0, 0}, {10, 10}};
    return fixture;
}

static cavity_nofit::Result run_any_yaw(const Fixture& fixture, cavity_nofit::Budget& budget) {
    return cavity_nofit::any_yaw(fixture.part.outer, fixture.moving, {}, fixture.room, budget);
}

static void check_cpu_counts_equal(const cavity_nofit::Budget& a, const cavity_nofit::Budget& b) {
    check(a.critical_angles == b.critical_angles, "critical_angles changed");
    check(a.projections == b.projections, "projections changed");
    check(a.core_exclusions == b.core_exclusions, "core_exclusions changed");
    check(a.minkowski_bbox_skips == b.minkowski_bbox_skips, "minkowski_bbox_skips changed");
    check(a.arrangements_started == b.arrangements_started, "arrangements_started changed");
    check(a.arrangements_completed == b.arrangements_completed, "arrangements_completed changed");
    check(a.event_equations == b.event_equations, "event_equations changed");
    check(a.raw_support_line_candidates == b.raw_support_line_candidates,
          "raw_support_line_candidates changed");
    check(a.boundary_support_line_candidates == b.boundary_support_line_candidates,
          "boundary_support_line_candidates changed");
    check(a.support_lines_generated == b.support_lines_generated, "support_lines_generated changed");
    check(a.support_lines_kept == b.support_lines_kept, "support_lines_kept changed");
    check(a.support_lines_empty_removed == b.support_lines_empty_removed,
          "support_lines_empty_removed changed");
    check(a.support_groups == b.support_groups, "support_groups changed");
    check(a.wall_lines_kept == b.wall_lines_kept, "wall_lines_kept changed");
    check(a.fixed_lines_kept == b.fixed_lines_kept, "fixed_lines_kept changed");
    check(a.rotating_lines_kept == b.rotating_lines_kept, "rotating_lines_kept changed");
    check(a.point_domain_lines == b.point_domain_lines, "point_domain_lines changed");
    check(a.pair_combinations == b.pair_combinations, "pair_combinations changed");
    check(a.triple_combinations == b.triple_combinations, "triple_combinations changed");
    check(a.triple_equations == b.triple_equations, "triple_equations changed");
    check(a.free_space_cells == b.free_space_cells, "free_space_cells changed");
    check(std::bit_cast<uint64_t>(a.free_space_bbox_area) == std::bit_cast<uint64_t>(b.free_space_bbox_area),
          "free_space_bbox_area changed");
    check(std::bit_cast<uint64_t>(a.moving_contact_diameter) ==
              std::bit_cast<uint64_t>(b.moving_contact_diameter),
          "moving_contact_diameter changed");
    check(std::bit_cast<uint64_t>(a.moving_spatial_radius) ==
              std::bit_cast<uint64_t>(b.moving_spatial_radius),
          "moving_spatial_radius changed");
}

int main() try {
    const auto no_deadline = chrono::steady_clock::time_point::max();
    const Fixture fixture = make_fixture();

    // 1. No backend: original CPU any_yaw path must run to completion.
    cavity_nofit::Budget plain_budget{no_deadline};
    check(plain_budget.backend == nullptr, "new Budget backend member did not default to null");
    const auto plain = run_any_yaw(fixture, plain_budget);
    check(plain == cavity_nofit::Result::possible, "CPU-only fixture did not produce its baseline result");
    check(plain_budget.arrangements_started == 1 && plain_budget.arrangements_completed == 1,
          "CPU-only fixture did not complete the critical-angle arrangement");
    check(plain_budget.critical_angles > 0, "CPU-only fixture did not check critical angles");

    // 2. An explicit backend Result replaces the complete subsequent CPU flow.
    RecordingBackend possible_backend;
    possible_backend.response = cavity_nofit::Result::possible;
    cavity_nofit::Budget injected_budget{no_deadline};
    injected_budget.backend = &possible_backend;
    const auto injected = run_any_yaw(fixture, injected_budget);
    check(injected == cavity_nofit::Result::possible, "backend Result::possible was not returned");
    check(possible_backend.calls == 1, "backend was not called exactly once");
    check(injected_budget.arrangements_started == 0 && injected_budget.arrangements_completed == 0,
          "CPU arrangement ran after backend supplied a complete Result");
    check(!possible_backend.caught_lines.empty(), "backend did not receive support lines");
    check(possible_backend.caught_lines.size() == injected_budget.support_lines_kept,
          "backend received an unscreened support-line sequence");
    check(possible_backend.caught_moving == fixture.moving.size() && possible_backend.caught_solids == 0,
          "backend received inconsistent fixture geometry");
    check(possible_backend.caught_room.lo.x == fixture.room.lo.x &&
              possible_backend.caught_room.lo.y == fixture.room.lo.y &&
              possible_backend.caught_room.hi.x == fixture.room.hi.x &&
              possible_backend.caught_room.hi.y == fixture.room.hi.y,
          "backend received an altered room");

    // 3. std::nullopt must fall through to the byte-for-byte CPU algorithm and
    // produce the same result and deterministic algorithm counters.
    RecordingBackend fallback_backend;
    cavity_nofit::Budget fallback_budget{no_deadline};
    fallback_budget.backend = &fallback_backend;
    const auto fallback = run_any_yaw(fixture, fallback_budget);
    check(fallback_backend.calls == 1, "fallback backend was not called");
    check(fallback == plain, "std::nullopt fallback changed the any_yaw result");
    check_cpu_counts_equal(plain_budget, fallback_budget);

    // 4. Budget copies keep the non-owning backend pointer and remain usable.
    RecordingBackend copied_backend;
    copied_backend.response = cavity_nofit::Result::excluded;
    cavity_nofit::Budget original{no_deadline};
    original.backend = &copied_backend;
    cavity_nofit::Budget copied = original;
    check(copied.backend == &copied_backend, "Budget copy lost the backend pointer");
    const auto copied_result = run_any_yaw(fixture, copied);
    check(copied_result == cavity_nofit::Result::excluded,
          "backend injected through a Budget copy was not used");
    check(copied_backend.calls == 1, "Budget-copy backend was not called");

    // 5. Support-line fields are observable by the backend, and a local copy
    // mutation cannot alter the core result or the caller's support lines.
    const auto original_lines = possible_backend.caught_lines;
    auto changed_lines = original_lines;
    changed_lines[0].domain_begin += 1e-3;
    check(!localization::same_line_exact(original_lines[0], changed_lines[0]),
          "support-line field change was not observable by exact comparison");
    check(localization::same_lines_exact(original_lines, possible_backend.caught_lines),
          "backend support-line capture was unexpectedly mutated");
    RecordingBackend repeat_backend;
    repeat_backend.response = cavity_nofit::Result::possible;
    cavity_nofit::Budget repeat_budget{no_deadline};
    repeat_budget.backend = &repeat_backend;
    check(run_any_yaw(fixture, repeat_budget) == cavity_nofit::Result::possible && repeat_backend.calls == 1,
          "repeated backend injection changed invocation semantics");

    // 6. Result::unresolved is also a complete backend result, and backend
    // exceptions are not swallowed by the injection point.
    RecordingBackend unresolved_backend;
    unresolved_backend.response = cavity_nofit::Result::unresolved;
    cavity_nofit::Budget unresolved_budget{no_deadline};
    unresolved_budget.backend = &unresolved_backend;
    check(run_any_yaw(fixture, unresolved_budget) == cavity_nofit::Result::unresolved &&
              unresolved_budget.arrangements_started == 0,
          "backend Result::unresolved was not returned directly");
    ThrowingBackend throwing_backend;
    cavity_nofit::Budget throwing_budget{no_deadline};
    throwing_budget.backend = &throwing_backend;
    bool propagated = false;
    try {
        run_any_yaw(fixture, throwing_budget);
    } catch (const runtime_error& error) {
        propagated = string(error.what()) == "backend sentinel exception";
    }
    check(propagated, "backend exception did not propagate unchanged");

    cout
        << "PASS: default CPU path, explicit Result, nullopt fallback, support lines, Budget copy, exception\n";
    return 0;
} catch (const exception& error) {
    cerr << "FAIL: " << error.what() << "\n";
    return 1;
}
