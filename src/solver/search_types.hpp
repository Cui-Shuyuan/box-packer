// Shared standard-search state, statistics and candidate-generation types.
#pragma once

#include "core/geometry_model.hpp"
#include "input/model.hpp"
#include "solver/state.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

std::chrono::steady_clock::time_point search_deadline_after(std::chrono::steady_clock::time_point start,
                                                            double seconds);

struct SearchBudget {
    std::chrono::steady_clock::time_point start;
    std::chrono::steady_clock::time_point deadline;
    std::atomic<bool> canceled{false};
    std::atomic<std::size_t> expansion_slots{0};
    std::size_t max_expansions = 0;
    SearchBudget(double seconds, std::size_t maxexp)
        : start(std::chrono::steady_clock::now()), deadline(search_deadline_after(start, seconds)),
          max_expansions(maxexp) {}
    bool time_expired() const {
        return std::chrono::steady_clock::now() >= deadline;
    }
    bool expired() const {
        return canceled.load(std::memory_order_relaxed) || time_expired();
    }
    bool acquire_expansion_slot() {
        std::size_t n = expansion_slots.fetch_add(1, std::memory_order_relaxed);
        if (max_expansions > 0 && n >= max_expansions) {
            canceled.store(true, std::memory_order_relaxed);
            return false;
        }
        return true;
    }
    double elapsed() const {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    }
};

struct DeadEndGroupInfo {
    int version = -1, orient = -1;
    std::size_t attempts = 0, accepted = 0;
    std::size_t z_exact_generated = 0, z_sample_generated = 0, xy_generated = 0;
    std::size_t bounds_rejects = 0, height_rejects = 0, collision_rejects = 0, contact_rejects = 0;
    bool initialized = false, exhausted = false, plan_empty = false, no_accept = false;
    bool truncated = false, budget_uncovered = false;
};

struct DeadEndTypeInfo {
    std::string type_id;
    int remaining = 0;
    std::size_t static_fit_orientation_count = 0;
    std::size_t placeable_version_count = 0;
    std::size_t attempts = 0, accepted = 0;
    // Per-type expensive-test outcomes.  They let a saved failure distinguish
    // "all tested candidates were rejected" from "the group was not covered".
    std::size_t generated_candidates = 0, bounds_rejects = 0, height_rejects = 0, collision_rejects = 0,
                contact_rejects = 0;
    std::size_t groups = 0, groups_attempted = 0, groups_exhausted = 0, groups_no_accept = 0,
                groups_budget_uncovered = 0, groups_plan_empty = 0;
    bool probed = false, static_unfit = false, canceled = false, truncated = false, target_reached = false,
         all_exhausted = false;
    std::vector<DeadEndGroupInfo> group_details;
};

struct DeadEndRecord {
    std::size_t depth = 0;
    int phase = 0;
    std::string state_key_b64;
    std::vector<std::string> placements;
    std::vector<DeadEndTypeInfo> remaining_types;
    std::string reason;
};

struct LayerRunStat {
    std::size_t layer_index = 0;
    int parent_depth = 0;
    int phase = 0;
    std::size_t parents = 0;
    std::size_t children_generated = 0;
    std::size_t pending_parents = 0;
    std::size_t open_children = 0;
    std::size_t expanded_nodes_delta = 0;
    std::size_t beam_input = 0;
    std::size_t beam_kept = 0;
    std::size_t beam_discards = 0;
    bool layer_completed = false;
    double start_elapsed_sec = 0;
    double wall_sec = 0;
};

struct Stats {
    std::atomic<std::size_t> nodesExpanded{0};
    std::atomic<std::size_t> expansionCalls{0};
    std::atomic<std::size_t> uniqueStates{0};
    std::atomic<std::size_t> duplicateHits{0};
    std::atomic<std::size_t> collisionRejects{0};
    std::atomic<std::size_t> contactRejects{0};
    std::atomic<std::size_t> boundsRejects{0};
    std::atomic<std::size_t> heightRejects{0};
    std::atomic<std::size_t> candidateAttempts{0};
    std::atomic<std::size_t> candidatesAccepted{0};
    std::atomic<std::size_t> candidateTruncations{0};
    std::atomic<std::size_t> beamDiscards{0};
    std::atomic<std::size_t> probeAttempts{0};
    std::atomic<std::size_t> probeAccepted{0};
    std::atomic<std::size_t> probeGenerationCalls{0};
    std::atomic<std::size_t> fullGenerationCalls{0};
    std::atomic<std::size_t> generatedChildren{0};
    std::atomic<std::size_t> probeShortlistCalls{0};
    std::atomic<std::size_t> probeTypesSkippedByShortlist{0};
    std::atomic<std::size_t> probeTypesStaticUnfit{0};
    std::atomic<std::size_t> reusedProbeAttempts{0};
    std::atomic<std::size_t> reusedProbeCandidates{0};
    std::atomic<std::size_t> continuationAttempts{0};
    std::atomic<std::size_t> continuationAccepted{0};
    std::atomic<std::size_t> typeBranchesSelected{0};
    std::atomic<std::size_t> solutionCandidates{0};
    std::atomic<std::size_t> solutionVerificationFailures{0};
    std::atomic<std::size_t> peakFrontier{0};
    std::atomic<std::size_t> peakMemoryBytes{0};
    std::atomic<std::size_t> canceledExpansions{0};
    std::atomic<std::size_t> coverageIncompleteFailures{0};
    // Detailed diagnostics (guarded because worker threads can update them).
    mutable std::mutex detailMutex;
    std::map<std::size_t, std::size_t> expandedByDepth;
    std::map<std::size_t, std::size_t> expandedByPhase;
    std::map<int, std::size_t> expandedByType;
    std::map<int, std::size_t> truncationsByType;
    std::map<int, std::size_t> probeTruncationsByType;
    std::map<int, std::size_t> attemptsByType;
    std::map<int, std::size_t> acceptedByType;
    std::map<std::string, std::size_t> orientationAttempts;
    std::map<std::string, std::size_t> orientationAccepted;
    std::map<std::string, std::size_t> orientationTruncations;
    std::map<std::string, std::size_t> orientationBudgetUncovered;
    std::map<std::string, std::size_t> orientationExhaustedNoAccept;
    std::map<std::string, std::size_t> xySourceAttempts;
    std::map<std::string, std::size_t> xySourceGenerated;
    std::map<std::string, std::size_t> xySourceTruncated;
    std::vector<DeadEndRecord> deadEnds;
    std::vector<LayerRunStat> layerStats;
    std::atomic<std::size_t> contactFastCalls{0};
    std::atomic<std::size_t> contactFastEarlySuccess{0};
    std::atomic<std::size_t> contactFastFallbacks{0};
    std::atomic<std::size_t> zExactAttempts{0};
    std::atomic<std::size_t> zSampleAttempts{0};
    std::atomic<std::size_t> zExactGenerated{0};
    std::atomic<std::size_t> zSampleGenerated{0};
    std::atomic<std::size_t> maxPlacedCount{0};
    std::atomic<std::uint64_t> candidateGenNs{0};
    std::atomic<std::uint64_t> probeGenNs{0};
    std::atomic<std::uint64_t> continuationGenNs{0};
    std::atomic<std::uint64_t> collisionNs{0};
    std::atomic<std::uint64_t> contactNs{0};
    std::atomic<std::uint64_t> stateKeyNs{0};
    std::atomic<std::uint64_t> dedupNs{0};
    std::atomic<std::uint64_t> beamSelectionNs{0};
    std::atomic<std::uint64_t> checkpointIoNs{0};
    void bumpMaxPlaced(std::size_t d) {
        std::size_t p = maxPlacedCount.load(std::memory_order_relaxed);
        while (d > p && !maxPlacedCount.compare_exchange_weak(p, d, std::memory_order_relaxed)) {
        }
    }
    void recordExpansion(std::size_t depth, int phase, int type) {
        bumpMaxPlaced(depth);
        std::lock_guard<std::mutex> lk(detailMutex);
        ++expandedByDepth[depth];
        ++expandedByPhase[(std::size_t)phase];
        ++expandedByType[type];
    }
    void recordGeneration(int type, int attempts, int accepted, bool probe, bool truncated) {
        std::lock_guard<std::mutex> lk(detailMutex);
        attemptsByType[type] += attempts;
        acceptedByType[type] += accepted;
        if (truncated)
            (probe ? probeTruncationsByType : truncationsByType)[type]++;
    }
    void recordOrientationGroup(int type, int version, int orient, int attempts, int accepted,
                                bool truncated) {
        std::string key = std::to_string(type) + "|" + std::to_string(version) + "|" + std::to_string(orient);
        std::lock_guard<std::mutex> lk(detailMutex);
        orientationAttempts[key] += attempts;
        orientationAccepted[key] += accepted;
        if (truncated)
            orientationTruncations[key]++;
    }
    void recordDeadEnd(DeadEndRecord rec) {
        std::lock_guard<std::mutex> lk(detailMutex);
        for (auto& r : deadEnds)
            if (r.state_key_b64 == rec.state_key_b64)
                return;
        deadEnds.push_back(std::move(rec));
        std::sort(deadEnds.begin(), deadEnds.end(), [](const DeadEndRecord& a, const DeadEndRecord& b) {
            if (a.depth != b.depth)
                return a.depth > b.depth;
            return a.state_key_b64 < b.state_key_b64;
        });
        if (deadEnds.size() > 32)
            deadEnds.resize(32);
    }
    void recordLayerStat(const LayerRunStat& st) {
        std::lock_guard<std::mutex> lk(detailMutex);
        if (layerStats.size() >= 4096)
            return;
        layerStats.push_back(st);
    }
};

struct ScopedNsTimer {
    std::atomic<std::uint64_t>& dst;
    std::chrono::steady_clock::time_point start;
    explicit ScopedNsTimer(std::atomic<std::uint64_t>& d) : dst(d), start(std::chrono::steady_clock::now()) {}
    ~ScopedNsTimer() {
        dst.fetch_add((std::uint64_t)std::chrono::duration_cast<std::chrono::nanoseconds>(
                          std::chrono::steady_clock::now() - start)
                          .count(),
                      std::memory_order_relaxed);
    }
};

struct GenCounters {
    std::size_t attempts = 0, boundsRejects = 0, heightRejects = 0, collisionRejects = 0, contactRejects = 0;
    std::size_t accepted = 0, duplicatesSkipped = 0;
    bool truncated = false, canceled = false;
};

struct XYPoint {
    double x = 0, y = 0;
    std::uint8_t source = 0;
};

struct XYSet {
    std::vector<XYPoint> points;
    std::array<std::size_t, 4> generated{};
    std::array<std::size_t, 4> truncated{};
    bool overallTruncated = false;
};

struct ZCandidate {
    double z = 0;
    bool exactContact = false;
};

struct CandidateGroup {
    int vi = -1, oi = -1;
    bool initialized = false, exhausted = false, planEmpty = false, noAccept = false;
    bool truncated = false, budgetUncovered = false;
    bool reportedTruncated = false, reportedBudgetUncovered = false, reportedNoAccept = false;
    std::vector<ZCandidate> zExact, zSample;
    std::vector<XYPoint> xys;
    // Exact and sampled Z use independent cursors.  They are interleaved one
    // expensive attempt at a time, and neither queue is discarded when the
    // other is scheduled.  A group is exhausted only when both retained
    // queues have no remaining (Z,XY) std::pair.
    std::size_t exactZIndex = 0, sampleZIndex = 0;
    std::size_t exactXYIndex = 0, sampleXYIndex = 0;
    bool preferExact = true;
    std::size_t attempts = 0, accepted = 0;
    std::size_t boundsRejects = 0, heightRejects = 0, collisionRejects = 0, contactRejects = 0;
    std::size_t reportedAttempts = 0, reportedAccepted = 0;
};

enum class XYSource : std::uint8_t { Corner = 0, Exact = 1, AlignedGrid = 2, SampleGrid = 3 };

inline const char* xy_source_name(int s) {
    switch (s) {
        case 0:
            return "corner";
        case 1:
            return "exact_alignment";
        case 2:
            return "aligned_grid";
        default:
            return "sample_grid";
    }
}

enum class GroupAttemptResult { Accepted, Rejected, Exhausted, Canceled };

struct CollisionAabbGrid {
    double cell = 16.0;
    int nx = 1, ny = 1;
    std::vector<std::vector<int>> cells;
    std::vector<int> stamp;
    std::vector<Poly> priorWorld;
    std::vector<std::vector<std::pair<Vec2, Vec2>>> priorEdges;
    std::vector<std::array<double, 4>> priorBounds;
    std::vector<double> priorZ0, priorZ1;
    int queryStamp = 0;

    void build(const Problem& problem, const State& state);
    void query(double x0, double y0, double x1, double y1, std::vector<int>& out);
};

struct CandidateGenerationContext {
    int type = -1;
    std::vector<CandidateGroup> groups;
    std::unordered_set<std::string> tried;
    std::vector<Placement> candidates;
    GenCounters cnt;
    CollisionAabbGrid collisionGrid;
    std::uint64_t collisionNs = 0, contactNs = 0;
    std::size_t reportedAttempts = 0, reportedAccepted = 0, reportedBounds = 0, reportedHeight = 0,
                reportedCollision = 0, reportedContact = 0;
    std::uint64_t reportedCollisionNs = 0, reportedContactNs = 0;
    std::array<std::size_t, 4> xyAttempts{};
    std::array<std::size_t, 4> xyGenerated{};
    std::array<std::size_t, 4> xyTruncated{};
    std::array<std::size_t, 4> reportedXYAttempts{};
    std::array<std::size_t, 4> reportedXYGenerated{};
    std::array<std::size_t, 4> reportedXYTruncated{};
    std::size_t zExactAttempts = 0, zSampleAttempts = 0, zExactGenerated = 0, zSampleGenerated = 0;
    std::size_t reportedZExactAttempts = 0, reportedZSampleAttempts = 0, reportedZExactGenerated = 0,
                reportedZSampleGenerated = 0;
    std::size_t fastContactCalls = 0, fastContactEarlySuccess = 0, fastContactFallbacks = 0;
    std::size_t reportedFastContactCalls = 0, reportedFastContactEarlySuccess = 0,
                reportedFastContactFallbacks = 0;
    // Historical coverage flags are set with |= and never gate a later call.
    // lastCallBudgetExhausted describes only the current advance_context call.
    bool truncated = false, canceled = false, budgetExhausted = false, allExhausted = false,
         targetReached = false;
    bool lastCallBudgetExhausted = false;
};

struct GenResult {
    std::vector<Placement> candidates;
    GenCounters cnt;
    std::shared_ptr<CandidateGenerationContext> context;
};

struct TypeBranch {
    int type = -1;
    GenResult gen;
};

struct TypeChoice {
    std::vector<TypeBranch> branches;
    std::vector<DeadEndTypeInfo> probeInfo;
    bool canceled = false;
    std::size_t feasible_types = 0;
    std::size_t shortlisted_types = 0;
    std::size_t skipped_by_shortlist = 0;
    std::size_t static_unfit = 0;
};

inline constexpr const char* CANDIDATE_POLICY_VERSION =
    "candidate-policy-v5-authoritative-curve-line-arc-20261213";

struct Solution {
    std::vector<Placement> witness;
    double total_height = 0, lid_height = 0;
    bool geometric_fit = false, content_fit = false, contacts_valid = false;
    std::string key;
    Json validation;
    Json selected_versions;
};

struct SearchRunState {
    std::vector<State> frontier;
    bool open_active = false;
    std::vector<State> open_parents;
    std::vector<State> open_children;
    std::array<std::vector<State>, 3> phase_boundaries;
    std::vector<State> local_states;
    std::vector<Solution> solutions;
    std::string status = "running";
    bool search_complete = false;
    bool frontier_exhausted = false;
    bool coverage_incomplete = false;
    std::size_t retry_rounds = 0;
    double accumulated_time_sec = 0;
    double first_solution_sec = -1;
};
