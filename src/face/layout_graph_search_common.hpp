#pragma once
// Shared include context for the split layout-graph search implementation.
#include "face_tiling_internal.hpp"
#include "face_tiling_modes.hpp"

namespace face_tiling {
// These implementation headers are intentionally included in the face_tiling
// namespace, matching the engine's existing unity-include contract.
#include "face/face_parallel.hpp"
#include "face/single_step_layout_index.hpp"
#include "face/face_layout_graph.hpp"
#include "face/face_checkpoint.hpp"
} // namespace face_tiling
