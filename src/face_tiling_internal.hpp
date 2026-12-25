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
namespace contact_events {
class Catalog;
}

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

// Engine internal declarations are normal headers included inside the
// face_tiling namespace; each header expects that include context.
#include "face/internal/tile_core.hpp"
#include "face/internal/tile_forms.hpp"
#include "face/internal/clearance.hpp"
#include "face/internal/cavity_memo.hpp"
#include "face/internal/placement_state.hpp"
#include "face/internal/layout_keys.hpp"
#include "face/internal/difficulty.hpp"
#include "face/internal/face_model.hpp"

// Minimal placement serializer shared by result diagnostics and graph audits.
Json probe_tile_json(const Model& model, const Tile& tile);

} // namespace face_tiling
