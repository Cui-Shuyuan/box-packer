// Centralized, one-shot parsing of the layout-gate configuration.
//
// This is the only place in the GPU gate where NOFIT_* environment variables
// are read.  The parsed GateOptions object is owned by layout_gate() and is
// passed explicitly into the backend and the arrangement verification path.
//
// The header deliberately uses the shared Json DOM from
// src/core/json.hpp. It is included by gate translation units and by the
// focused GateOptions regression test, so no second JSON implementation is
// needed.
#pragma once

#include <cstdlib>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

#include "../src/face/face_localization.hpp"

namespace nofit_bench {

inline bool gate_env_exactly_one(const char* value) {
    return value && std::string_view(value) == "1";
}

// Strict complete-decimal parser.  Leading zeroes are accepted because they
// still denote a complete decimal integer; signs, whitespace, suffixes and
// empty strings are rejected.
inline bool parse_gate_readback_group(const char* value, size_t& parsed) {
    if (!value || !*value)
        return false;
    size_t result = 0;
    for (const char* p = value; *p; ++p) {
        if (*p < '0' || *p > '9')
            return false;
        const size_t digit = static_cast<size_t>(*p - '0');
        if (result > 1000)
            return false;
        result = result * 10 + digit;
    }
    parsed = result;
    return result >= 1 && result <= 14;
}

struct GateOptions {
    // CLI/debug mode is filled by layout_gate() after from_environment().
    bool debug = false;

    bool component_diag = false;
    bool verify_worker_pool = true;
    size_t readback_group = 14;
    bool enable_small_batch_fast_path = false;
    face_tiling::localization::CacheOptions localization_cache{};
    bool cavity_cache_warm_probe = false;

    // Diagnostic provenance.  These do not change any execution path; they
    // let result.json distinguish "default" from "env was present".
    bool component_diag_env_present = false;
    bool verify_worker_pool_env_present = false;
    bool readback_group_env_present = false;
    bool small_batch_fast_path_env_present = false;
    bool localization_cache_env_present = false;
    bool cavity_cache_warm_probe_env_present = false;
    bool readback_group_invalid = false;

    // Non-fatal parse diagnostics.  They are emitted by layout_gate() through
    // gate_log() and are also serialized into effective_options.warnings.
    std::vector<std::string> warnings;

    static GateOptions from_environment() {
        GateOptions options;
        options.localization_cache = face_tiling::localization::default_cache_options();

        const char* component_diag_value = std::getenv("NOFIT_COMPONENT_DIAG");
        if (component_diag_value) {
            options.component_diag_env_present = true;
            // Preserve the original semantics: presence, even an empty value,
            // enables component diagnostics.
            options.component_diag = true;
        }

        const char* disable_verify_pool = std::getenv("NOFIT_DISABLE_VERIFY_POOL");
        if (disable_verify_pool) {
            options.verify_worker_pool_env_present = true;
            if (gate_env_exactly_one(disable_verify_pool)) {
                options.verify_worker_pool = false;
            } else {
                options.warnings.push_back(std::string("ignoring NOFIT_DISABLE_VERIFY_POOL='") +
                                           disable_verify_pool +
                                           "' (only '1' disables the verify worker pool)");
            }
        }

        const char* readback_group = std::getenv("NOFIT_READBACK_GROUP");
        if (readback_group) {
            options.readback_group_env_present = true;
            size_t parsed = 0;
            if (parse_gate_readback_group(readback_group, parsed)) {
                options.readback_group = parsed;
            } else {
                options.readback_group = 14;
                options.readback_group_invalid = true;
                options.warnings.push_back(std::string("ignoring invalid NOFIT_READBACK_GROUP='") +
                                           readback_group + "' (valid complete decimal 1..14; using 14)");
            }
        }

        const char* enable_small_batch = std::getenv("NOFIT_ENABLE_SMALL_BATCH_FAST_PATH");
        if (enable_small_batch) {
            options.small_batch_fast_path_env_present = true;
            if (gate_env_exactly_one(enable_small_batch)) {
                options.enable_small_batch_fast_path = true;
            } else {
                options.warnings.push_back(std::string("ignoring NOFIT_ENABLE_SMALL_BATCH_FAST_PATH='") +
                                           enable_small_batch + "' (only '1' enables the fast path)");
            }
        }

        const char* disable_localization_cache = std::getenv("NOFIT_DISABLE_CAVITY_LOCALIZATION_CACHE");
        if (disable_localization_cache) {
            options.localization_cache_env_present = true;
            if (gate_env_exactly_one(disable_localization_cache)) {
                options.localization_cache.enabled = false;
            } else {
                options.warnings.push_back(std::string("ignoring NOFIT_DISABLE_CAVITY_LOCALIZATION_CACHE='") +
                                           disable_localization_cache + "' (only '1' disables the cache)");
            }
        }

        const char* warm_probe = std::getenv("NOFIT_CAVITY_CACHE_WARM_PROBE");
        if (warm_probe) {
            options.cavity_cache_warm_probe_env_present = true;
            if (gate_env_exactly_one(warm_probe)) {
                options.cavity_cache_warm_probe = true;
            } else {
                options.warnings.push_back(std::string("ignoring NOFIT_CAVITY_CACHE_WARM_PROBE='") +
                                           warm_probe + "' (only '1' enables the warm probe)");
            }
        }

        return options;
    }

    Json to_json() const {
        Json warnings_json(Json::Array{});
        for (const auto& warning : warnings)
            warnings_json.push_back(warning);
        const auto& cache = localization_cache;
        return Json::Object{
            {"debug", debug},
            {"component_diag", component_diag},
            {"verify_worker_pool", verify_worker_pool},
            {"readback_group", readback_group},
            {"readback_group_invalid", readback_group_invalid},
            {"small_batch_fast_path", enable_small_batch_fast_path},
            {"localization_cache_enabled", cache.enabled},
            {"localization_cache_warm_probe", cavity_cache_warm_probe},
            // Capacity fields are the fixed module defaults actually used by
            // the thread-local caches.  They are recorded for reproducibility,
            // not dynamically reconfigured by this refactor.
            {"localization_cache", Json::Object{{"geometry_max_entries", cache.geometry_max_entries},
                                                {"geometry_max_bytes", cache.geometry_max_bytes},
                                                {"full_line_max_entries", cache.full_line_max_entries},
                                                {"full_line_max_bytes", cache.full_line_max_bytes},
                                                {"capacity_policy", "module_defaults_fixed"}}},
            {"environment_overrides",
             Json::Object{{"component_diag", component_diag_env_present},
                          {"verify_worker_pool", verify_worker_pool_env_present},
                          {"readback_group", readback_group_env_present},
                          {"small_batch_fast_path", small_batch_fast_path_env_present},
                          {"localization_cache", localization_cache_env_present},
                          {"cavity_cache_warm_probe", cavity_cache_warm_probe_env_present}}},
            {"warnings", std::move(warnings_json)}};
    }
};

} // namespace nofit_bench
