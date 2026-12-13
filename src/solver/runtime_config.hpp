// Shared runtime configuration and geometry diagnostics used by mode engines.
#pragma once

#include "core/json.hpp"
#include "input/cli.hpp"
#include "input/model.hpp"

void apply_runtime_overrides(SearchConfig& config, const CliOptions& options);
Json curve_geometry_stats(const Problem& problem);
