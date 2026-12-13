// Candidate generation for the standard finite-candidate beam search.
#pragma once

#include "input/model.hpp"
#include "solver/contact_fast.hpp"
#include "solver/search_types.hpp"
#include "solver/state.hpp"

#include <cstddef>
#include <memory>

std::shared_ptr<CandidateGenerationContext> make_context(
    const Problem& problem, const State& state, int type);
XYSet make_xy_candidates(const Problem& problem, const State& state,
                         const OrientedShape& shape, const SearchConfig& config,
                         const SearchBudget& budget, std::size_t output_limit,
                         GenCounters& counters);
void advance_context(CandidateGenerationContext& context, const Problem& problem,
                     const State& state, const PartType& part,
                     std::size_t target_accepted, std::size_t attempt_budget,
                     const SearchConfig& config, const SearchBudget& budget);
GenResult generate_candidates(const Problem& problem, const State& state,
                              int chosen_type, std::size_t limit,
                              const SearchConfig& config, const SearchBudget& budget,
                              Stats& stats, bool probe);
void continue_selected_context(CandidateGenerationContext& context,
                               const Problem& problem, const State& state,
                               const PartType& part, std::size_t target_candidates,
                               const SearchConfig& config, const SearchBudget& budget,
                               Stats& stats);
TypeChoice choose_type_heuristic(const Problem& problem, const State& state,
                                 const SearchConfig& config,
                                 const SearchBudget& budget, Stats& stats);
void record_failure_state(const Problem& problem, const State& parent,
                          const TypeChoice& choice, const SearchBudget& budget,
                          Stats& stats);
