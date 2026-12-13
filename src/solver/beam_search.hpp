// Standard beam expansion, solution verification and search driver.
#pragma once

#include "input/model.hpp"
#include "solver/search_types.hpp"
#include "solver/state.hpp"
#include "solver/visited_registry.hpp"

#include <string>
#include <vector>

struct ExpansionResult {
    bool completed = true;
    std::vector<State> children;
};

bool verify_solution(const Problem& problem, const std::vector<Placement>& witness,
                     const SearchConfig& config, Solution& solution, std::string& why);
ExpansionResult expand_one_state(const Problem& problem, const State& parent,
                                 const SearchConfig& config,
                                 const SearchBudget& budget,
                                 VisitedRegistry& registry, Stats& stats);
void run_search(Problem& problem, SearchConfig& config, SearchBudget& budget,
                VisitedRegistry& visited, Stats& stats, SearchRunState& run,
                const std::string& checkpoint_path, bool checkpoint_enabled);
void update_final_peak(SearchRunState& run, const VisitedRegistry& visited,
                       Stats& stats);
