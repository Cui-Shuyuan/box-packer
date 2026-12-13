// JSON result, state and checkpoint serialization.
#pragma once

#include "core/json.hpp"
#include "solver/search_types.hpp"
#include "solver/state.hpp"
#include "solver/visited_registry.hpp"

#include <string>
#include <vector>

std::vector<Placement> parse_placements(const Problem& problem, const Json& array,
                                        std::string& why);
Json state_to_json(const Problem& problem, const State& state, bool detailed = false);
bool state_from_json(const Problem& problem, const Json& value, State& state,
                     std::string& why);
Json solution_to_json(const Problem& problem, const Solution& solution, int index);
bool solution_from_json(const Problem& problem, const Json& value,
                        const SearchConfig& config, Solution& solution, std::string& why);
Json config_to_json(const SearchConfig& config);
Json dead_end_to_json(const DeadEndRecord& record);
Json stats_to_json(const Stats& stats);
void load_stats(const Json& value, Stats& stats);
bool decode_visited_bytes(const std::string& encoded, std::vector<std::string>& keys,
                          std::string& why);
void save_checkpoint_file(const std::string& filename, const Problem& problem,
                          const SearchConfig& config, const Stats& stats,
                          VisitedRegistry& registry, const SearchRunState& run,
                          double run_elapsed_sec);
std::vector<State> parse_state_array(const Problem& problem, const Json& array,
                                     std::string& why);
