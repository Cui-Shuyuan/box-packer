#include "face/layout_graph_search_common.hpp"

namespace face_tiling {

LayoutGraphSearchResult layout_graph_search(const Model& model, GlobalVisited& visited,
                                            chrono::steady_clock::time_point deadline, int threads,
                                            size_t initial_placed, const Layout& initial_best,
                                            chrono::steady_clock::time_point started,
                                            const Layout* seed_layout, const string& output_dir,
                                            GraphProgress on_progress) {
    layout_graph_detail::LayoutGraphSearchState state(model, visited, deadline, threads, initial_placed,
                                                      initial_best, started, seed_layout, output_dir);
    return state.run(move(on_progress));
}

} // namespace face_tiling
