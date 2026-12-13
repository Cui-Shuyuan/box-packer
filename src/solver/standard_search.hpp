// Public orchestration entry point for the standard search mode.
#pragma once

#include "core/json.hpp"
#include "input/cli.hpp"
#include "input/model.hpp"
#include "solver/search_types.hpp"
#include "solver/state.hpp"
#include "solver/beam_search.hpp"
#include "solver/result_output.hpp"
#include "solver/contact_fast.hpp"
#include "solver/serialization.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

int run_standard_search(Problem& problem, const CliOptions& options,
                        const std::string& checkpoint_path);
