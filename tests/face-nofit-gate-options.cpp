// Focused regression for the centralized layout-gate environment parser.
// The test includes the production translation unit only to obtain Json and
// the common geometry types; no GPU or checkpoint data is required.
#define main cavity_packer_cli_main
#include "../src/main.cpp"
#undef main
#include "face-nofit-gate-options.hpp"

#include <array>
#include <optional>

using namespace std;
using nofit_bench::GateOptions;

static void check(bool condition,const char* message) {
    if (!condition) throw runtime_error(message);
}

static constexpr array<const char*,6> gate_environment_names{{
    "NOFIT_COMPONENT_DIAG",
    "NOFIT_DISABLE_VERIFY_POOL",
    "NOFIT_READBACK_GROUP",
    "NOFIT_ENABLE_SMALL_BATCH_FAST_PATH",
    "NOFIT_DISABLE_CAVITY_LOCALIZATION_CACHE",
    "NOFIT_CAVITY_CACHE_WARM_PROBE"
}};

static void set_environment_value(const char* name,const char* value) {
#ifdef _WIN32
    const int result=_putenv_s(name,value ? value : "");
    check(result==0,"_putenv_s failed");
#else
    const int result=value ? setenv(name,value,1) : unsetenv(name);
    check(result==0,"setenv/unsetenv failed");
#endif
}

static void clear_gate_environment() {
    for (const char* name : gate_environment_names) set_environment_value(name,nullptr);
}

struct EnvironmentGuard {
    struct Saved {
        string name;
        optional<string> value;
    };
    vector<Saved> saved;

    EnvironmentGuard() {
        for (const char* name : gate_environment_names) {
            const char* value=getenv(name);
            saved.push_back({name,value ? optional<string>(value) : nullopt});
        }
        clear_gate_environment();
    }

    ~EnvironmentGuard() {
        for (const auto& entry : saved)
            set_environment_value(entry.name.c_str(),
                                  entry.value ? entry.value->c_str() : nullptr);
    }
};

static void check_json_consistency(const GateOptions& options) {
    const Json json=options.to_json();
    check(json.at("debug").b()==options.debug,"debug JSON mismatch");
    check(json.at("component_diag").b()==options.component_diag,
          "component_diag JSON mismatch");
    check(json.at("verify_worker_pool").b()==options.verify_worker_pool,
          "verify_worker_pool JSON mismatch");
    check(static_cast<size_t>(json.at("readback_group").n())==options.readback_group,
          "readback_group JSON mismatch");
    check(json.at("readback_group_invalid").b()==options.readback_group_invalid,
          "readback_group_invalid JSON mismatch");
    check(json.at("small_batch_fast_path").b()==options.enable_small_batch_fast_path,
          "small_batch_fast_path JSON mismatch");
    check(json.at("localization_cache_enabled").b()==options.localization_cache.enabled,
          "localization_cache_enabled JSON mismatch");
    check(json.at("localization_cache_warm_probe").b()==options.cavity_cache_warm_probe,
          "localization_cache_warm_probe JSON mismatch");
    const auto& cache=json.at("localization_cache");
    check(static_cast<size_t>(cache.at("geometry_max_entries").n())==
              options.localization_cache.geometry_max_entries,
          "geometry_max_entries JSON mismatch");
    check(static_cast<size_t>(cache.at("geometry_max_bytes").n())==
              options.localization_cache.geometry_max_bytes,
          "geometry_max_bytes JSON mismatch");
    check(static_cast<size_t>(cache.at("full_line_max_entries").n())==
              options.localization_cache.full_line_max_entries,
          "full_line_max_entries JSON mismatch");
    check(static_cast<size_t>(cache.at("full_line_max_bytes").n())==
              options.localization_cache.full_line_max_bytes,
          "full_line_max_bytes JSON mismatch");
    check(cache.at("capacity_policy").s()=="module_defaults_fixed",
          "cache capacity policy JSON mismatch");
    check(json.at("warnings").a().size()==options.warnings.size(),
          "warnings JSON mismatch");
    const auto& overrides=json.at("environment_overrides");
    check(overrides.at("component_diag").b()==options.component_diag_env_present,
          "component_diag override JSON mismatch");
    check(overrides.at("verify_worker_pool").b()==options.verify_worker_pool_env_present,
          "verify_worker_pool override JSON mismatch");
    check(overrides.at("readback_group").b()==options.readback_group_env_present,
          "readback_group override JSON mismatch");
    check(overrides.at("small_batch_fast_path").b()==
              options.small_batch_fast_path_env_present,
          "small_batch_fast_path override JSON mismatch");
    check(overrides.at("localization_cache").b()==options.localization_cache_env_present,
          "localization_cache override JSON mismatch");
    check(overrides.at("cavity_cache_warm_probe").b()==
              options.cavity_cache_warm_probe_env_present,
          "cavity_cache_warm_probe override JSON mismatch");
}

int main() try {
    EnvironmentGuard environment_guard;

    // 1. Defaults.
    {
        clear_gate_environment();
        const auto options=GateOptions::from_environment();
        check(!options.debug,"default debug changed");
        check(!options.component_diag,"default component_diag changed");
        check(options.verify_worker_pool,"default verify_worker_pool changed");
        check(options.readback_group==14,"default readback_group changed");
        check(!options.enable_small_batch_fast_path,
              "default small-batch fast path changed");
        check(options.localization_cache.enabled,
              "default localization cache changed");
        check(!options.cavity_cache_warm_probe,"default warm probe changed");
        check(options.warnings.empty(),"default options produced warnings");
        check_json_consistency(options);
    }

    // 2. Verify worker pool disable.
    {
        clear_gate_environment();
        set_environment_value("NOFIT_DISABLE_VERIFY_POOL","1");
        const auto options=GateOptions::from_environment();
        check(!options.verify_worker_pool,"NOFIT_DISABLE_VERIFY_POOL=1 was ignored");
        check(options.verify_worker_pool_env_present,
              "verify-pool env presence was not recorded");
        check_json_consistency(options);
    }

    // 3. Valid readback group.
    {
        clear_gate_environment();
        set_environment_value("NOFIT_READBACK_GROUP","7");
        const auto options=GateOptions::from_environment();
        check(options.readback_group==7,"NOFIT_READBACK_GROUP=7 was ignored");
        check(!options.readback_group_invalid,"valid readback group marked invalid");
        check(options.warnings.empty(),"valid readback group produced a warning");
        check_json_consistency(options);
    }

    // 4. Invalid/out-of-range readback groups fall back to 14 with a warning.
    for (const char* invalid : {"0","15","not-a-number","+7","7x"," 7","7 "}) {
        clear_gate_environment();
        set_environment_value("NOFIT_READBACK_GROUP",invalid);
        const auto options=GateOptions::from_environment();
        check(options.readback_group==14,
              "invalid readback group did not fall back to 14");
        check(options.readback_group_invalid,
              "invalid readback group was not marked invalid");
        check(!options.warnings.empty(),
              "invalid readback group did not produce a warning");
        check_json_consistency(options);
    }

    // 5. Small-batch fast path opt-in.
    {
        clear_gate_environment();
        set_environment_value("NOFIT_ENABLE_SMALL_BATCH_FAST_PATH","1");
        const auto options=GateOptions::from_environment();
        check(options.enable_small_batch_fast_path,
              "NOFIT_ENABLE_SMALL_BATCH_FAST_PATH=1 was ignored");
        check_json_consistency(options);
    }

    // 6. Component diagnostics preserve presence-only semantics.
    {
        clear_gate_environment();
        set_environment_value("NOFIT_COMPONENT_DIAG","anything");
        const auto options=GateOptions::from_environment();
        check(options.component_diag,
              "NOFIT_COMPONENT_DIAG presence did not enable diagnostics");
        check(options.component_diag_env_present,
              "component diagnostic env presence was not recorded");
        check_json_consistency(options);
    }

    // 7. Localization cache disable.
    {
        clear_gate_environment();
        set_environment_value("NOFIT_DISABLE_CAVITY_LOCALIZATION_CACHE","1");
        const auto options=GateOptions::from_environment();
        check(!options.localization_cache.enabled,
              "NOFIT_DISABLE_CAVITY_LOCALIZATION_CACHE=1 was ignored");
        check_json_consistency(options);
    }

    // 8. Warm probe.
    {
        clear_gate_environment();
        set_environment_value("NOFIT_CAVITY_CACHE_WARM_PROBE","1");
        const auto options=GateOptions::from_environment();
        check(options.cavity_cache_warm_probe,
              "NOFIT_CAVITY_CACHE_WARM_PROBE=1 was ignored");
        check_json_consistency(options);
    }

    // 9. Combined effective options and exact JSON agreement.
    {
        clear_gate_environment();
        set_environment_value("NOFIT_DISABLE_VERIFY_POOL","1");
        set_environment_value("NOFIT_READBACK_GROUP","7");
        set_environment_value("NOFIT_ENABLE_SMALL_BATCH_FAST_PATH","1");
        set_environment_value("NOFIT_COMPONENT_DIAG","1");
        set_environment_value("NOFIT_CAVITY_CACHE_WARM_PROBE","1");
        const auto options=GateOptions::from_environment();
        check(!options.verify_worker_pool,"combined verify pool mismatch");
        check(options.readback_group==7,"combined readback group mismatch");
        check(options.enable_small_batch_fast_path,
              "combined small-batch fast path mismatch");
        check(options.component_diag,"combined component diag mismatch");
        check(options.localization_cache.enabled,
              "combined localization cache unexpectedly disabled");
        check(options.cavity_cache_warm_probe,"combined warm probe mismatch");
        check(options.warnings.empty(),"combined valid options produced warnings");
        check_json_consistency(options);
    }

    cout<<"PASS: defaults, verify pool, readback group/fallback, fast path, component diag, "
          "cache disable, warm probe, effective_options JSON\n";
    return 0;
} catch (const exception& error) {
    cerr<<"FAIL: "<<error.what()<<"\n";
    return 1;
}
