// Command-line options shared by the CLI and search frontends.
#pragma once

#include <cstddef>
#include <optional>
#include <string>

struct CliOptions {
    std::string input, output, resume, checkpoint;
    std::optional<int> threads;
    std::optional<double> time_sec, checkpoint_every_sec;
    std::optional<std::size_t> beam_width, max_candidates, memory_mb;
    std::optional<unsigned> seed;
    bool no_checkpoint = false;
    bool debug_profile = false;
    bool no_scad = false;
    bool help = false;
};

CliOptions parse_cli(int argc, char** argv);
void print_help();
