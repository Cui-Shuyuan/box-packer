#pragma once

// Optional batched GPU collision validation for floating layout-graph
// candidates.  This header intentionally uses only plain-old-data views so the
// CPU-only build does not need CUDA headers and the CUDA translation unit does
// not need the packer's geometry headers.
//
// A PolygonView refers to caller-owned, interleaved (x,y) double arrays.  The
// caller blocks until validate_candidate() returns, so those arrays remain
// valid while a request is queued and executed.
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace gpu_validation {

struct RingView {
    const double* points=nullptr;  // interleaved x,y
    uint32_t vertex_count=0;
};

struct PolygonView {
    const double* outer_points=nullptr;
    uint32_t outer_count=0;
    RingView holes[4];
    uint32_t hole_count=0;
    bool complex=false;
    double min_x=0, max_x=0, min_y=0, max_y=0;
};

enum class Outcome : uint8_t {
    accepted=0,   // no positive-area collision
    collision=1,  // at least one obstacle collides
    unsupported=2, // caller must use its exact CPU fallback
    error=3,
};

struct Stats {
    bool initialized=false;
    std::string device_name;
    int capability_major=0;
    int capability_minor=0;
    int driver_version=0;
    int runtime_version=0;
    uint64_t checks=0;
    uint64_t accepted=0;
    uint64_t collisions=0;
    uint64_t unsupported=0;
    uint64_t errors=0;
    uint64_t batches=0;
    uint64_t batch_jobs_total=0;
    uint64_t pair_checks=0;
    uint64_t polygons_total=0;
    uint64_t h2d_bytes=0;
    uint64_t d2h_bytes=0;
    double host_pack_sec=0.0;
    double h2d_sec=0.0;
    double kernel_sec=0.0;
    double d2h_sec=0.0;
    double wait_sec=0.0;
    uint64_t max_batch_jobs=0;
    uint64_t max_batch_pairs=0;
    uint64_t fallback_cpu_checks=0;
    uint64_t small_batch_fallbacks=0;
    uint64_t fallback_batches=0;
    bool batch_attempts_enabled=false;
    uint64_t min_batch_jobs=0;
    uint64_t min_batch_pairs=0;
    uint64_t expected_max_batch_jobs=0;
    uint64_t expected_max_batch_pairs=0;
};

// Initializes CUDA once.  Thread-safe.  Returns false with a diagnostic on
// failure; callers must then use the exact CPU fallback.
bool initialize(std::string& error);
bool available();
// False when the configured break-even batch size cannot be reached by the
// available solver concurrency.  The caller then takes its zero-overhead CPU
// path without building GPU request views.
bool should_attempt_batch();

// Validate one floating candidate against a compact set of obstacles that the
// caller already filtered by XY/vertical AABB overlap.  The request is batched
// with requests from other solver threads.  Small/unsupported/error requests
// are reported as unsupported so the caller can run the unchanged CPU path.
Outcome validate_candidate(const PolygonView& candidate,
                           const PolygonView* obstacles,
                           size_t obstacle_count,
                           std::string* error=nullptr);

Stats stats();

// Called when the caller must take its exact CPU path after a GPU
// unsupported/error outcome.  Public so the result can report fallbacks.
void record_cpu_fallback();

// A compact, dependency-free JSON summary used in result.json.
std::string stats_json(bool pretty=false);

} // namespace gpu_validation
