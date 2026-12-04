// Regression for the opt-in conservative source-solid pre-screen used before
// obstacle support-line generation in the production exact cavity proof.
#define main cavity_packer_cli_main
#include "../src/main.cpp"
#undef main

using namespace face_tiling;
using namespace face_tiling::cavity_nofit;

static void check(bool condition,const char* message) {
    if (!condition) throw runtime_error(message);
}
static Poly rect(double x0,double y0,double x1,double y1) {
    return Poly{{{x0,y0},{x1,y0},{x1,y1},{x0,y1}},{}};
}
static Pieces decompose_required(const Poly& poly) {
    auto pieces=decompose(poly);
    check(pieces.has_value(),"decompose failed");
    return *pieces;
}

// Two solids: one large accessible obstacle and one small piece fully buried
// inside it. The small piece's expanded bbox cannot reach the center-free
// domain, so it is the deterministic skipped source in these fixtures.
// The long moving rectangle cannot fit at yaw zero in the 10x10 room, so the
// production any_yaw path reaches the pre-screen after at-zero exclusion. The
// large blocker leaves several conservative center-free cells, while the tiny
// buried solid's expanded bbox cannot reach any of them.
struct PrescreenFixture {
    cavity_filter::Window room{{0,0},{10,10}};
    Poly moving=rect(0,0,13,1);
    Pieces moving_pieces=decompose_required(moving);
    Pieces solids;
    PrescreenFixture() {
        auto big=decompose_required(rect(0,0,7,7));
        auto inner=decompose_required(rect(0.1,0.1,0.2,0.2));
        solids.insert(solids.end(),big.begin(),big.end());
        solids.insert(solids.end(),inner.begin(),inner.end());
    }
};

struct CenterDomain {
    Pieces cells;
    bool complete=false;
    bool excluded=false;
};

static CenterDomain center_domain_for(const PrescreenFixture& fixture,
                                      Budget& budget) {
    CenterDomain domain;
    const auto disk=moving_inscribed_disk(fixture.moving_pieces);
    domain.excluded=excludes_core(fixture.solids,fixture.room,disk.radius,budget,
                                  &domain.cells,&domain.complete);
    return domain;
}

static Result run_any_yaw(const PrescreenFixture& fixture,bool source_prescreen,
                          Budget& budget,Backend* backend=nullptr,
                          const Pieces* center_free_cells=nullptr) {
    budget.source_prescreen_enabled=source_prescreen;
    budget.metrics_enabled=true;
    budget.backend=backend;
    return any_yaw(fixture.moving.outer,fixture.moving_pieces,fixture.solids,
                   fixture.room,budget,{}, {}, center_free_cells);
}

struct CaptureBackend : Backend {
    Pieces solids;
    std::vector<Line> lines;
    size_t calls=0;
    std::optional<Result> try_any_yaw(
            const Polygon&,const Pieces& moving,const Pieces& all_solids,
            cavity_filter::Window,const std::vector<Line>& support_lines,
            Budget&) override {
        ++calls;
        solids=all_solids;
        lines=support_lines;
        return Result::unresolved;
    }
};

static void test_cli_default_and_opt_in() {
    CliOptions defaults;
    check(!defaults.cavity_source_prescreen,
          "source pre-screen CLI switch is not default-off");
    std::vector<std::string> words{"cavity-packer.exe","--cavity-source-prescreen"};
    std::vector<char*> argv;
    for (auto& word : words) argv.push_back(word.data());
    const auto parsed=parse_cli(static_cast<int>(argv.size()),argv.data());
    check(parsed.cavity_source_prescreen,
          "explicit --cavity-source-prescreen was not parsed");
    cout<<"PASS: --cavity-source-prescreen is explicit opt-in and default-off\n";
}

static void test_disabled_and_semantics() {
    const auto no_deadline=chrono::steady_clock::time_point::max();
    PrescreenFixture fixture;

    Budget off{no_deadline};
    Budget off_core_budget{no_deadline};
    const auto off_domain=center_domain_for(fixture,off_core_budget);
    check(!off_domain.excluded && off_domain.complete &&
          !off_domain.cells.empty(),
          "control fixture did not produce a complete center-free domain");
    const auto control=run_any_yaw(fixture,false,off,nullptr,&off_domain.cells);
    check(control==Result::excluded,"control fixture was not excluded");
    check(off.source_prescreen_calls==0 &&
          off.source_prescreen_used==0 &&
          off.source_prescreen_fallback==0 &&
          off.source_solids_before==0 &&
          off.source_solids_after==0 &&
          off.source_solids_skipped==0,
          "disabled source pre-screen touched production counters");

    Budget on{no_deadline};
    Budget on_core_budget{no_deadline};
    const auto on_domain=center_domain_for(fixture,on_core_budget);
    check(on_domain.complete && !on_domain.cells.empty(),
          "treatment center-free domain is unavailable");
    const auto treatment=run_any_yaw(fixture,true,on,nullptr,&on_domain.cells);
    check(treatment==control,"source pre-screen changed excluded semantics");
    check(on.source_prescreen_calls==1 &&
          on.source_prescreen_used==1 &&
          on.source_prescreen_fallback==0,
          "source pre-screen accounting did not record a used reduction");
    check(on.source_center_domain_available==1 &&
          on.source_center_cells_samples==1 &&
          on.source_center_cells_total==on_domain.cells.size() &&
          on.source_center_cells_min==on_domain.cells.size() &&
          on.source_center_cells_max==on_domain.cells.size(),
          "center-domain reuse metrics are wrong");
    check(on.source_solids_before==fixture.solids.size() &&
          on.source_solids_after==1 &&
          on.source_solids_skipped==fixture.solids.size()-1,
          "source pre-screen aggregate solid counts are wrong");
    check(on.source_prescreen_before_free_space==1,
          "pre-screen was not recorded before free-space");

    // A positive fixture that must rotate to fit reaches the pre-screen only
    // after zero-yaw exclusion. It has no obstacle solids, so the conservative
    // fallback must keep the complete (empty) source set and remain possible.
    Poly diagonal=rect(0,0,13,1);
    const Pieces diagonal_pieces=decompose_required(diagonal);
    Budget positive_off{no_deadline},positive_on{no_deadline};
    const auto positive_control=any_yaw(diagonal.outer,diagonal_pieces,{},
                                        {{0,0},{10,10}},positive_off);
    positive_on.source_prescreen_enabled=true;
    positive_on.metrics_enabled=true;
    const auto positive_treatment=any_yaw(diagonal.outer,diagonal_pieces,{},
                                           {{0,0},{10,10}},positive_on,
                                           {},{},nullptr);
    check(positive_control==Result::possible,
          "positive control fixture did not fit");
    check(positive_treatment==positive_control,
          "source pre-screen changed a possible fixture");
    check(positive_on.source_prescreen_calls==1 &&
          positive_on.source_prescreen_used==0 &&
          positive_on.source_prescreen_fallback==1,
          "empty-solid source pre-screen did not fallback");
    check(positive_on.source_prescreen_fallback_no_center_domain==1,
          "missing center domain fallback reason was not counted");
    cout<<"PASS: disabled behavior unchanged; excluded/possible semantics preserved\n";
}

static void test_keep_mask_and_wall_preservation() {
    PrescreenFixture fixture;
    const auto no_deadline=chrono::steady_clock::time_point::max();
    Budget direct{no_deadline};
    direct.source_prescreen_enabled=true;
    const auto domain=center_domain_for(fixture,direct);
    check(domain.complete && !domain.excluded && !domain.cells.empty(),
          "direct center-free fixture unavailable");
    const auto screen=screen_source_solids_for_exact_prune(
        fixture.solids,fixture.moving_pieces,&domain.cells,direct);
    check(screen.used,"deterministic source pre-screen did not reduce");
    check(screen.keep.size()==fixture.solids.size(),
          "source keep mask size changed");
    check(screen.keep[0]==1,"accessible obstacle solid was incorrectly skipped");
    check(screen.keep[1]==0,"buried obstacle solid was not skipped");
    check(screen.solids_before==2 && screen.solids_after==1,
          "source screen result counts are wrong");
    check(direct.source_prescreen_used==1 &&
          direct.source_solids_skipped==1,
          "source screen result was not counted as used");

    CaptureBackend control_capture,treatment_capture;
    Budget control_budget{no_deadline},observed{no_deadline};
    Budget control_core{no_deadline},treatment_core{no_deadline};
    const auto control_domain=center_domain_for(fixture,control_core);
    const auto treatment_domain=center_domain_for(fixture,treatment_core);
    const auto control_result=run_any_yaw(fixture,false,control_budget,
                                          &control_capture,&control_domain.cells);
    const auto result=run_any_yaw(fixture,true,observed,
                                  &treatment_capture,&treatment_domain.cells);
    check(control_result==Result::unresolved && result==Result::unresolved,
          "capture backend did not stop after support-line generation");
    check(control_capture.calls==1 && treatment_capture.calls==1,
          "capture backend was not called");
    check(treatment_capture.solids.size()==fixture.solids.size(),
          "exact validation backend received filtered solids");
    check(observed.source_prescreen_used==1,
          "capture fixture did not exercise the source pre-screen");
    std::vector<Line> control_walls,treatment_walls;
    for (const auto& line : control_capture.lines)
        if (line.kind==LineKind::wall) control_walls.push_back(line);
    for (const auto& line : treatment_capture.lines)
        if (line.kind==LineKind::wall) treatment_walls.push_back(line);
    check(!control_walls.empty() && treatment_walls.size()==control_walls.size(),
          "source pre-screen removed wall support lines");
    for (size_t i=0;i<control_walls.size();++i)
        check(localization::same_line_exact(control_walls[i],treatment_walls[i]),
              "source pre-screen changed a wall support line");

    // Exact collision still receives the complete solid set and remains
    // excluded for this fixture.
    const auto exact=at_angle(fixture.moving.outer,fixture.moving_pieces,
                              fixture.solids,fixture.room,0,4e-5);
    check(exact==Result::excluded,
          "full-solid exact at_angle unexpectedly changed");
    cout<<"PASS: far/buried solid skipped; possible-contact solid and walls retained; exact uses full solids\n";
}

static void test_fallback_and_unresolved_safety() {
    PrescreenFixture fixture;
    const auto no_deadline=chrono::steady_clock::time_point::max();

    // Expired budget: return keep-all and count a fallback, never "used".
    Budget expired{chrono::steady_clock::time_point::min()};
    expired.source_prescreen_enabled=true;
    Pieces placeholder{rectangle({{0,0},{1,1}})};
    const auto expired_screen=screen_source_solids_for_exact_prune(
        fixture.solids,fixture.moving_pieces,&placeholder,expired);
    check(!expired_screen.used,"expired source pre-screen was marked used");
    check(expired_screen.keep.size()==fixture.solids.size() &&
          std::all_of(expired_screen.keep.begin(),expired_screen.keep.end(),
                      [](uint8_t keep){return keep!=0;}),
          "expired source pre-screen did not keep all solids");
    check(expired.source_prescreen_calls==1 &&
          expired.source_prescreen_used==0 &&
          expired.source_prescreen_fallback==1 &&
          expired.source_prescreen_fallback_budget_expired==1,
          "expired source pre-screen accounting is wrong");

    // Missing center domain: no erosion result was published.
    Budget no_domain{no_deadline};
    no_domain.source_prescreen_enabled=true;
    const auto no_domain_screen=screen_source_solids_for_exact_prune(
        fixture.solids,fixture.moving_pieces,nullptr,no_domain);
    check(!no_domain_screen.used &&
          no_domain_screen.keep.size()==fixture.solids.size() &&
          no_domain.source_prescreen_fallback_no_center_domain==1,
          "missing center-domain fallback was not counted");

    // An incomplete excludes_core() output must never be published as a
    // conservative domain.
    Budget incomplete_budget{chrono::steady_clock::time_point::min()};
    Pieces incomplete_cells;
    bool incomplete=false;
    const auto disk=moving_inscribed_disk(fixture.moving_pieces);
    const bool incomplete_excluded=excludes_core(
        fixture.solids,fixture.room,disk.radius,incomplete_budget,
        &incomplete_cells,&incomplete);
    check(!incomplete_excluded && !incomplete && incomplete_cells.empty(),
          "incomplete excludes_core published a partial center domain");

    // All solids skipped is deliberately a fallback, not a used reduction.
    Pieces far_cells{rectangle({{100,100},{101,101}})};
    Budget all_skipped{no_deadline};
    all_skipped.source_prescreen_enabled=true;
    const auto all_skipped_screen=screen_source_solids_for_exact_prune(
        fixture.solids,fixture.moving_pieces,&far_cells,all_skipped);
    check(!all_skipped_screen.used &&
          all_skipped.source_prescreen_fallback_all_solids_skipped==1,
          "all-solids-skipped fallback was not counted");

    // One accessible solid means no effective reduction, so the complete set
    // must be used and the call counted as fallback.
    const Pieces one_solid{rectangle({{0,0},{7,7}})};
    Budget no_reduction{no_deadline};
    no_reduction.source_prescreen_enabled=true;
    Budget core_budget{no_deadline};
    Pieces center_cells;
    bool complete=false;
    const bool core_excluded=excludes_core(one_solid,fixture.room,disk.radius,
                                           core_budget,&center_cells,&complete);
    check(!core_excluded && complete && !center_cells.empty(),
          "no-reduction fixture center domain unavailable");
    const auto no_reduction_screen=screen_source_solids_for_exact_prune(
        one_solid,fixture.moving_pieces,&center_cells,no_reduction);
    check(!no_reduction_screen.used,
          "no-reduction source pre-screen reported used");
    check(std::all_of(no_reduction_screen.keep.begin(),no_reduction_screen.keep.end(),
                      [](uint8_t keep){return keep!=0;}),
          "no-reduction fallback did not keep the complete solid set");
    check(no_reduction.source_prescreen_fallback==1 &&
          no_reduction.source_prescreen_fallback_no_reduction==1,
          "no-reduction fallback was not counted");

    // An expired exact proof remains unresolved, not excluded.
    Budget exact_expired{chrono::steady_clock::time_point::min()};
    exact_expired.source_prescreen_enabled=true;
    exact_expired.metrics_enabled=true;
    const auto exact_result=any_yaw(fixture.moving.outer,fixture.moving_pieces,
                                    fixture.solids,fixture.room,exact_expired);
    check(exact_result==Result::unresolved,
          "expired exact proof was converted to excluded");

    // The pre-screen never consults or populates the localization caches; a
    // fallback cannot create a partial/unresolved cache proof entry.
    localization::cavity_localization_cache_clear();
    const auto before=localization::cavity_localization_cache_snapshot();
    Budget cache_check{chrono::steady_clock::time_point::min()};
    cache_check.source_prescreen_enabled=true;
    (void)screen_source_solids_for_exact_prune(
        fixture.solids,fixture.moving_pieces,&placeholder,cache_check);
    const auto after=localization::cavity_localization_cache_snapshot();
    check(before.entries==after.entries && before.bytes==after.bytes &&
          before.hits==after.hits && before.misses==after.misses &&
          before.bypasses==after.bypasses,
          "source pre-screen fallback touched the localization cache");
    cout<<"PASS: expired/no-domain/all-skipped/no-reduction fallbacks, unresolved preservation and no partial cache proof\n";
}

int main() try {
    test_cli_default_and_opt_in();
    test_disabled_and_semantics();
    test_keep_mask_and_wall_preservation();
    test_fallback_and_unresolved_safety();
    cout<<"PASS: cavity source-solid pre-screen regression complete\n";
    return 0;
} catch (const exception& error) {
    cerr<<"FAIL: "<<error.what()<<"\n";
    return 1;
}
