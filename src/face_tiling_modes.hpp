#pragma once
// Internal entry points used by the layered/contact engine dispatcher.
#include "face_tiling_internal.hpp"

#include <string>
#include <vector>

namespace face_tiling {

struct ProbeCandidateProducer {
    PlacementCursor cursor;
    bool initialized=false;
    bool finished=false;
    uint64_t batches=0;
    uint64_t matches=0;
    PlacementDiagnostics diagnostics;
};

Layout load_partial_seed_layout(const Model& model,const std::string& path,
                                std::vector<int>& remaining,
                                const std::string& seed_kind="layout seed");
Json probe_tile_json(const Model& model,const Tile& tile);
double type_volume(const Model& model,size_t type);
void write_probe_scad(const Model& model,const Layout& layout,const std::string& path);
Layout decode_layout_poses_json(const Model& model,const Json& placements,
                                std::vector<int>& remaining,const std::string& where);
size_t append_probe_candidate_batch(Model& model,const Layout& layout,size_t type,
                                    ProbeCandidateProducer& producer,std::vector<Tile>& candidates,
                                    std::chrono::steady_clock::time_point deadline,
                                    bool& interrupted,uint64_t& batch_matches,
                                    size_t max_add=0,const std::atomic<bool>* canceled=nullptr,
                                    bool force_unlimited=false);
int probe_seed(Model& model,const CliOptions& opts);
int probe_repair(Model& model,const CliOptions& opts);
int backtrack_seed_search(Model& model,const CliOptions& opts);
int hardest_first_search(Model& model,const Problem& pb,const CliOptions& opts);
int hardest_first_branching_search(Model& model,const Problem& pb,const CliOptions& opts);
int hardest_first_context_switch_search(Model& model,const Problem& pb,const CliOptions& opts);

} // namespace face_tiling
