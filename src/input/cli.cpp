// Public command-line options.  The packing engine is selected internally from
// input features; users configure only the default search entry point.
#include "cli.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace std;

static long long parse_ll_arg(const string& s, const string& flag) {
    try {
        size_t p = 0;
        long long v = stoll(s, &p);
        if (p != s.size())
            throw invalid_argument(flag);
        return v;
    } catch (...) {
        throw runtime_error("INVALID: bad numeric value for " + flag + ": " + s);
    }
}
static double parse_double_arg(const string& s, const string& flag) {
    try {
        size_t p = 0;
        double v = stod(s, &p);
        if (p != s.size() || !std::isfinite(v))
            throw invalid_argument(flag);
        return v;
    } catch (...) {
        throw runtime_error("INVALID: bad numeric value for " + flag + ": " + s);
    }
}

CliOptions parse_cli(int argc, char** argv) {
    CliOptions o;
    auto need = [&](int& i, const string& flag) -> string {
        if (i + 1 >= argc)
            throw runtime_error("INVALID: missing value after " + flag);
        return argv[++i];
    };
    for (int i = 1; i < argc; ++i) {
        const string a = argv[i];
        if (a == "--input")
            o.input = need(i, a);
        else if (a == "--output")
            o.output = need(i, a);
        else if (a == "--resume")
            o.resume = need(i, a);
        else if (a == "--checkpoint")
            o.checkpoint = need(i, a);
        else if (a == "--checkpoint-every-sec") {
            const double value = parse_double_arg(need(i, a), a);
            if (value < 0.0)
                throw runtime_error("INVALID: --checkpoint-every-sec must be nonnegative");
            o.checkpoint_every_sec = value;
        } else if (a == "--threads")
            o.threads = (int)max(1LL, parse_ll_arg(need(i, a), a));
        else if (a == "--time") {
            const double value = parse_double_arg(need(i, a), a);
            if (value < 0.0)
                throw runtime_error("INVALID: --time must be nonnegative");
            o.time_sec = value;
        } else if (a == "--beam-width")
            o.beam_width = (size_t)max(1LL, parse_ll_arg(need(i, a), a));
        else if (a == "--max-candidates")
            o.max_candidates = (size_t)max(1LL, parse_ll_arg(need(i, a), a));
        else if (a == "--memory-mb")
            o.memory_mb = (size_t)max(1LL, parse_ll_arg(need(i, a), a));
        else if (a == "--seed") {
            const long long value = parse_ll_arg(need(i, a), a);
            if (value < 0)
                throw runtime_error("INVALID: --seed must be nonnegative");
            o.seed = static_cast<unsigned>(value);
        } else if (a == "--debug-profile")
            o.debug_profile = true;
        else if (a == "--no-checkpoint")
            o.no_checkpoint = true;
        else if (a == "--no-scad")
            o.no_scad = true;
        else if (a == "--help" || a == "-h")
            o.help = true;
        else
            throw runtime_error("INVALID: unknown argument '" + a + "'");
    }
    return o;
}

void print_help() {
    cout << "cavity-packer C++20 packing solver\n"
         << "Usage: cavity-packer --input FILE --output DIR [options]\n"
         << "  --threads N        worker threads (default 8; use 1 for reproducible order)\n"
         << "  --time SECONDS     total search time budget (0 means unlimited)\n"
         << "  --beam-width N     beam width\n"
         << "  --max-candidates N accepted candidates per expanded state\n"
         << "  --memory-mb N      estimated state/key memory budget\n"
         << "  --seed N           deterministic search seed\n"
         << "  --checkpoint-every-sec SECONDS\n"
         << "                     automatic checkpoint interval (layered engine)\n"
         << "  --checkpoint FILE  checkpoint output path\n"
         << "  --resume FILE      resume a compatible checkpoint\n"
         << "  --no-checkpoint    disable checkpoint writes\n"
         << "  --no-scad          disable SCAD output\n"
         << "  --debug-profile    layered-engine profiling diagnostics\n"
         << "  --help             show this help\n";
}
