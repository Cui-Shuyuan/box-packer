// Public entry point for prismatic face/layer contact search.
#pragma once

#include "input/cli.hpp"
#include "input/model.hpp"

#include <string>

namespace face_tiling {
int run(const Problem& problem, const CliOptions& options,
        const std::string& checkpoint_path);
}
