// Human-readable summaries, result JSON and OpenSCAD output.
#pragma once

#include "core/json.hpp"
#include "input/model.hpp"
#include "solver/search_types.hpp"

#include <string>

Json make_run_summary(const std::string& engine, const std::string& status,
                      double elapsed, double first_solution, std::size_t max_placed,
                      std::size_t solutions, std::size_t best_id, double height, double lift);
void publish_scad(const std::string& dir, const std::string& scene);

Json make_result_json(const Problem& problem, const SearchConfig& config,
                      const Stats& stats, const SearchRunState& run,
                      double runtime, const std::string& checkpoint_path,
                      const Json& resume_info);
void write_scad_outputs(const Problem& problem, const SearchRunState& run,
                        const std::string& dir);
void write_human_summary(const Problem& problem, const SearchConfig& config,
                         const Stats& stats, const SearchRunState& run,
                         double runtime, const std::string& dir,
                         const std::string& checkpoint_path,
                         const Json& resume_info);
