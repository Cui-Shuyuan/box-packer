#pragma once
// Internal shared definitions for the layered/contact engine.
// Prismatic face/layer contact search implementation.
#include "face_tiling.hpp"

#include "core/contour_geometry.hpp"
#include "core/format.hpp"
#include "core/geometry_io.hpp"
#include "core/geometry_model.hpp"
#include "core/geometry_ops.hpp"
#include "core/hash.hpp"
#include "core/json.hpp"
#include "core/system_info.hpp"
#include "input/cli.hpp"
#include "input/contact_model.hpp"
#include "input/model.hpp"
#include "solver/runtime_config.hpp"
#include "solver/search_types.hpp"
#include "solver/state.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <queue>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

using namespace std;

// Prismatic packing from a bottom contact and two lateral face contacts.
// The bottom fixes Z; lateral supporting lines determine XY and yaw.
namespace face_tiling {
namespace contact_events { class Catalog; }

inline constexpr double geometric_epsilon = 1e-7;
inline constexpr const char* legacy_checkpoint_schema = "face-tiling-checkpoint/v17";
#include "face/face_sweep.hpp"
#include "face/floating_height_intervals.hpp"
#include "face/face_polynomial.hpp"
#include "face/face_contact_bands.hpp"
#include "face/face_cavity_filter.hpp"
#include "face/face_cavity_shape.hpp"
#include "face/face_cavity_nofit.hpp"
#include "face/face_contact_events.hpp"
#include "face/face_profile.hpp"

// The engine's internal declarations are kept in namespace face_tiling and are
// split into bounded include segments.  These .inc files are not standalone.
#include "face/internal/face_internal_01_tile_core.inc"
#include "face/internal/face_internal_02_tile_forms.inc"
#include "face/internal/face_internal_03_clearance.inc"
#include "face/internal/face_internal_04_cavity_memo.inc"
#include "face/internal/face_internal_05_placement.inc"
#include "face/internal/face_internal_06_keys.inc"
#include "face/internal/face_internal_07_difficulty.inc"
#include "face/internal/face_internal_08_model.inc"

} // namespace face_tiling
