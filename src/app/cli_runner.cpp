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
    if (message.rfind("UNSUPPORTED", 0) == 0)
        return 3;
    if (message.rfind("CHECKPOINT", 0) == 0)
        return 4;
    if (message.rfind("INVALID", 0) == 0)
        return 2;
    return 1;
}

static void clear_previous_error(const fs::path& path) {
    if (!fs::is_regular_file(path))
        return;
    Json error;
    try {
        error = parse_json_file(path.string());
    } catch (const runtime_error&) {
        return;
    }
    if (error.at("schema").s() == "cavity-packer-error/v1")
        fs::remove(path);
}

static void write_error_json(const string& dir, const string& message, const string& input) {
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

int run_cli(int argc, char** argv) {
    CliOptions opts;
    try {
        opts = parse_cli(argc, argv);
    } catch (const exception& e) {
        cerr << e.what() << "\n";
        return 2;
    }
    if (opts.help) {
        print_help();
        return 0;
    }
    if (opts.input.empty() || opts.output.empty()) {
        cerr << "INVALID: --input FILE and --output DIR are required (use --help)\n";
        return 2;
    }
    const string outdir = opts.output;
    try {
        fs::create_directories(outdir);
        const Json raw = parse_json_file(opts.input);
        Json box_for_validation = raw.at("box");
        if (box_for_validation.is_null())
            box_for_validation = raw.at("container");
        (void)read_box_max_lid_mm(box_for_validation);

        const bool use_layered_engine = input_requests_layered_engine(raw);
        const string checkpointPath =
            opts.no_checkpoint
                ? string{}
                : (opts.checkpoint.empty()
                       ? (fs::path(outdir) / (use_layered_engine ? "checkpoint.bin" : "checkpoint.json"))
                             .string()
                       : opts.checkpoint);

        Problem pb = parse_problem(raw, opts.input, !use_layered_engine);
        const int result_code = use_layered_engine ? face_tiling::run(pb, opts, checkpointPath)
                                                   : run_standard_search(pb, opts, checkpointPath);
        if (result_code == 0)
            clear_previous_error(fs::path(outdir) / "error.json");
        return result_code;
    } catch (const exception& e) {
        const string msg = e.what();
        write_error_json(outdir, msg, opts.input);
        cerr << msg << "\n";
        return exit_code_for_error(msg);
    }
}
