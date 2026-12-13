// Process entry point orchestration for the default packing mode.
#include "app/cli_runner.hpp"

#include "core/json.hpp"
#include "input/cli.hpp"
#include "input/model.hpp"
#include "solver/standard_search.hpp"

#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>

#include "face_tiling.hpp"

namespace fs = std::filesystem;
using namespace std;

static int exit_code_for_error(const string& message) {
    if (message.rfind("UNSUPPORTED", 0) == 0) return 3;
    if (message.rfind("CHECKPOINT", 0) == 0) return 4;
    if (message.rfind("INVALID", 0) == 0) return 2;
    return 1;
}

static int finalize_scad_result(int result_code, const string& outdir) {
    if (result_code != 0) return result_code;
    const auto preview = fs::path(outdir) / "preview.scad";
    const auto result_scad = fs::path(outdir) / "result.scad";
    error_code error;
    if (fs::exists(preview, error)) {
        fs::copy_file(preview, result_scad, fs::copy_options::overwrite_existing);
        cout << "scad=" << result_scad.string() << "\n";
    }
    return result_code;
}

static void write_error_json(const string& dir, const string& message,
                             const string& input) {
    try {
        fs::create_directories(dir);
        Json j(Json::Object{});
        j["schema"] = "cavity-packer-error/v1";
        j["status"] = "error";
        j["input_path"] = input;
        j["message"] = message;
        j["exit_code"] = exit_code_for_error(message);
        write_text_atomic((fs::path(dir) / "error.json").string(), json_dump(j, 2));
    } catch (...) {
    }
}

static bool input_requests_layered_engine(const Json& raw) {
    const Json& search=raw.at("search");
    if(search.is_obj()) {
        for(const char* key : {"allow_layers","allow_endpoint_anchor",
                "first_solution_only","geometric_packing","nominal_three_contacts",
                "batch_by_part","fitted_contact_bands","fitted_contact_fallback_only",
                "fixed_support_fallback","improve_after_solution",
                "rectangular_cavity_filter","root_face_first",
                "single_side_contact_fallback","critical_z_alignments",
                "lazy_reuse_workspace","candidate_reuse_probe",
                "box_aabb_lookahead_prune","layout_graph_clearance_prune",
                "layout_graph_clearance_target_prune","layout_graph_contact_provenance",
                "layout_graph_internal_lns","require_horizontal_support",
                "strict_lid_limit"}) {
            if(search.has(key)&&search.at(key).b(false)) return true;
        }
        for(const char* key : {"min_contact_faces","min_face_overlap_ratio",
                "min_support_overlap_ratio",
                "max_anchor_faces_per_part","priority_types",
                "rank_wide_side_contacts","lazy_candidate_batch",
                "fixed_floor_support","polynomial_collision",
                "polynomial_max_degree","polynomial_tolerance_mm",
                "contour_anchor_min_length_mm","contour_arc_candidate_min_length_mm",
                "contour_arc_candidate_min_radius_mm","contour_arc_tangent_samples",
                "contour_circle_contacts","contour_circle_tangent_samples",
                "largest_remaining_cavity_prune","largest_remaining_cavity_shape_prune",
                "largest_remaining_cavity_exact_prune","difficulty_type_order",
                "candidate_order_seed","single_side_contact_fallback_min_depth",
                "box_aabb_lookahead_horizon","layout_graph_catalog_cache_capacity",
                "layout_graph_beam_width","layout_graph_max_nodes",
                "layout_graph_memory_guard_mb","layout_graph_cold_state"}) {
            if(search.has(key)) return true;
        }
    }
    for(const auto& part : raw.at("parts").a())
        if(part.at("floor_only").b(false)) return true;
    return false;
}

int run_cli(int argc,char**argv){
    CliOptions opts;
    try{opts=parse_cli(argc,argv);}catch(const exception&e){cerr<<e.what()<<"\n";return 2;}
    if(opts.help){print_help();return 0;}
    if(opts.input.empty()||opts.output.empty()){
        cerr<<"INVALID: --input FILE and --output DIR are required (use --help)\n";return 2;
    }
    const string outdir=opts.output;
    try{
        fs::create_directories(outdir);
        const Json raw=parse_json_file(opts.input);
        Json box_for_validation=raw.at("box");
        if(box_for_validation.is_null()) box_for_validation=raw.at("container");
        (void)read_box_max_lid_mm(box_for_validation);

        const bool use_layered_engine=input_requests_layered_engine(raw);
        const string checkpointPath=opts.no_checkpoint?string{}:(opts.checkpoint.empty()?
            (fs::path(outdir)/(use_layered_engine ? "checkpoint.bin" : "checkpoint.json")).string():
            opts.checkpoint);

        Problem pb=parse_problem(raw,opts.input,!use_layered_engine);
        if(use_layered_engine) {
            const int result_code=face_tiling::run(pb,opts,checkpointPath);
            return finalize_scad_result(result_code,outdir);
        }
        return finalize_scad_result(run_standard_search(pb,opts,checkpointPath),outdir);
    }catch(const exception&e){
        const string msg=e.what();
        write_error_json(outdir,msg,opts.input);
        cerr<<msg<<"\n";
        return exit_code_for_error(msg);
    }
}
