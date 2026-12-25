// Input model, shape versions, orientation generation and problem parsing.
#pragma once

#include "core/contour_geometry.hpp"
#include "core/geometry_model.hpp"
#include "core/json.hpp"
#include "input/contact_model.hpp"

#include <array>
#include <cstddef>
#include <string>
#include <unordered_map>
#include <vector>

inline constexpr int NORMAL_BUCKETS = 4096;

int normal_bucket_index(const Vec2& normal);

struct OrientedShape {
    Poly footprint; // translated so bbox min is (0,0)
    std::vector<SideFace> sides;
    std::unordered_map<int, std::vector<std::size_t>> side_normal_buckets; // angle bucket -> side indices
    double height = 0;
    double bboxW = 0, bboxD = 0;
    std::array<double, 16> transform{}; // maps original local shape coords -> oriented local coords
    std::string orient_key;
};

struct ShapeDef {
    enum class Kind { Box, PolygonExtrusion } kind = Kind::PolygonExtrusion;
    std::string version_id;
    // Local normalized polygon; for Box this is the rectangle footprint.
    Poly base_poly;
    double height = 0;
    Vec3 base_box_size{};
    Json original_geometry;
    // Optional line/arc/circle annotations.  Never used as collision geometry.
    ContourFeatureSet contour_features;
};

struct Version {
    ShapeDef shape;
    std::vector<OrientedShape> orientations;
    bool capacity_valid = true;
    std::string capacity_reason;
    // Some input containers provide precomputed conservative cavity capacity
    // and/or measured inner dimensions.  When supplied, these override the
    // generic wall/bottom/lid formula for content-capacity validation.
    double declared_capacity_ml = -1.0;
    bool has_declared_inner = false;
    Vec3 declared_inner{0, 0, 0};
    std::string capacity_source;
};

struct AdjustableSpec {
    bool present = false;
    double required_volume_ml = 0;
    Vec3 min_inner{0, 0, 0};
    double wall_mm = 0;
    double bottom_mm = 0;
    double lid_mm = 0;
    std::string container_note;
};

struct PartType {
    std::string id, name, group;
    int quantity = 0;
    int phase = 0; // 0 public boards, 1 fixed containers, 2 adjustable containers
    std::vector<Version> versions;
    AdjustableSpec adjustable;
    Json original_part;
    Vec3 volume_bbox_per_version;
    // Cheap deterministic type-order metrics (computed after orientations and
    // fixed-box dimensions are known).  These are heuristic only.
    std::size_t placeable_version_count = 0;
    std::size_t static_fit_orientation_count = 0;
    std::size_t static_total_orientation_count = 0;
    double static_max_bbox_volume = 0;
    double static_min_bbox_volume = 0;
};

struct SearchConfig {
    int threads = 8;
    double time_budget_sec = 0.0;
    std::size_t beam_width = 64;
    std::size_t max_candidates_per_state = 512;
    std::size_t probe_candidates = 64;
    std::size_t probe_shortlist = 4;
    std::size_t probe_attempt_budget = 16384;
    std::size_t expansion_attempt_budget = 32768;
    bool multi_type_branch = false;
    std::size_t max_type_branches = 1;
    std::size_t max_expansions = 0; // 0 unlimited
    std::size_t max_local_states = 24;
    double sample_step_mm = 1.0;
    double contact_tol_mm = 0.05;
    double collision_eps_mm = 1e-6;
    double point_distinct_eps_mm = 1e-3;
    std::size_t memory_budget_mb = 512;
    std::size_t checkpoint_every_layers = 1;
    std::size_t max_states_per_height_bucket = 2;
    bool produce_scad = true;
    unsigned seed = 1;
    // Optional bounded retry: when the survivor beam empties after truncated
    // candidate/probe coverage, re-expand the same parent layer with larger
    // coverage budgets instead of silently treating the run as exhaustive.
    bool retry_on_exhaustion = false;
    bool retry_restart_from_root = false;
    std::size_t retry_limit = 32;
    double retry_scale = 2.0;
    Json extra;
};

struct Problem {
    std::string input_version = "1";
    double boxL = 0, boxW = 0, boxH = 0;
    double max_lid_mm = 10.0;
    double zmax = 0;
    std::vector<PartType> parts;
    SearchConfig cfg;
    std::string source_path;
    std::string full_hash, fixed_hash;
    Json raw_input;
    std::vector<std::string> limitations;
    std::vector<std::string> ignored_type_ids;
    int first_adjustable_phase = 2;
};

Vec3 mat_apply(const std::array<double, 16>& matrix, const Vec3& point);
void effective_version_inner_capacity(const PartType& part, const Version& version, double& inner_x,
                                      double& inner_y, double& inner_z, double& capacity_ml);
SearchConfig parse_search_config(const Json& search);
// True when the raw input enables the layered/contact engine through a
// documented search option or a part-level floor_only flag.
bool input_requests_layered_engine(const Json& raw);
// True when any layout_graph_* option requests the single-step layout-graph
// backend inside the layered/contact engine.
bool search_requests_layout_graph(const Json& search);
// Validate and read box.max_lid_mm, defaulting to 10 mm when absent.
double read_box_max_lid_mm(const Json& box_json);
Problem parse_problem(const Json& raw, const std::string& source_path, bool build_poses = true);
Problem parse_problem_text(const std::string& text);
int find_orientation(const Problem& problem, int type, double width, double depth, double height);
