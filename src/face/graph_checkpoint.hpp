#pragma once

// Included inside face_tiling. The graph rebuilds its producers from a
// validated floating layout. DFS cursors cannot represent this scheduler.
namespace graph_checkpoint {

static constexpr string_view schema = "face-layout-graph-seed/v1";

static void write(const string& path, const Model& model, const LayoutGraphSearchResult& graph,
                  double elapsed, double first_solution) {
    const Layout& seed = graph.found ? graph.floating_solution : graph.best_layout;
    Json snapshot = Json::Object{{"schema", string(schema)},
                                 {"input_hash", model.input.full_hash},
                                 {"elapsed_sec", elapsed},
                                 {"first_solution_sec", first_solution},
                                 {"placements", model.encode(seed)}};
    write_text_atomic(path, json_dump(snapshot, 0, numeric_limits<double>::max_digits10));
}

static Layout read(const string& path, const Model& model, double& elapsed, double& first_solution) {
    try {
        const Json snapshot = parse_json_file(path);
        face_checkpoint::require(snapshot.at("schema").s() == schema, "expected layout graph seed v1");
        face_checkpoint::require(snapshot.at("input_hash").s() == model.input.full_hash,
                                 "input hash mismatch");
        elapsed = snapshot.at("elapsed_sec").n(-1);
        first_solution = snapshot.at("first_solution_sec").n(-1);
        face_checkpoint::require(elapsed >= 0 && first_solution <= elapsed, "invalid graph timing");
        const auto& items = snapshot.at("placements");
        face_checkpoint::require(items.is_arr() && items.a().size() <= model.quantity, "invalid graph seed");
        Layout seed;
        for (const auto& item : items.a()) {
            auto tile = model.decode_tile(item);
            face_checkpoint::valid_pose(model, tile);
            seed.push_back(move(tile));
        }
        face_checkpoint::require(layout_graph_detail::validate_floating_layout(model, seed),
                                 "invalid floating layout");
        return seed;
    } catch (const exception& e) {
        if (string_view(e.what()).starts_with("CHECKPOINT:"))
            throw;
        throw runtime_error(string("CHECKPOINT: cannot read graph seed: ") + e.what());
    }
}

} // namespace graph_checkpoint
