#include "face_tiling_internal.hpp"
#include "face_tiling_modes.hpp"

namespace face_tiling {
#include "face/internal/face_tiling_engine_includes.inc"

int run(const Problem& pb, const CliOptions& opts, const string& checkpoint) {
    // The runner body is split into bounded textual segments because the result
    // side and search side share a large amount of local state.  Each segment
    // is included in this function scope and is not a standalone header.
#include "face/internal/face_tiling_run_01_setup.inc"
#include "face/internal/face_tiling_run_02_search.inc"
#include "face/internal/face_tiling_run_03_result_base.inc"
#include "face/internal/face_tiling_run_04_result_graph.inc"
#include "face/internal/face_tiling_run_05_result_final.inc"
}
} // namespace face_tiling

#include "face/face_localization.hpp"
