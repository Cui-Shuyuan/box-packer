namespace nofit_bench {
struct DeviceRoots {
    uint32_t flags, padding;
    array<double, 8> t;
};
using RootBlock = array<DeviceRoots, 32>;
static_assert(sizeof(DeviceRoots) == 72 && offsetof(DeviceRoots, t) == 8);

struct Angles {
    array<double, 12> values{};
    uint8_t count = 0;
};

static Angles canonical_angles(vector<double>& angles) {
    merge_coincident_events(angles);
    if (angles.size() > 1 && angles.front() + 2 * acos(-1.) - angles.back() <= 1e-12)
        angles.pop_back();
    Angles result;
    result.count = static_cast<uint8_t>(min(angles.size(), result.values.size()));
    copy_n(angles.begin(), result.count, result.values.begin());
    return result;
}

static Angles decode(const DeviceRoots& raw, vector<double>& angles) {
    angles.clear();
    const double pi = acos(-1.);
    const double sign = (raw.flags & 256) ? -1. : 1.;
    for (unsigned chart = 0; chart < 2; ++chart) {
        const unsigned count = (raw.flags >> (chart * 4)) & 15;
        if (count > 4)
            throw runtime_error("Unexpected GPU root count");
        for (unsigned i = 0; i < count; ++i) {
            const double t = raw.t[chart * 4 + i];
            if (!isfinite(t) || abs(t) > 1.000000000001)
                throw runtime_error("Unexpected GPU root coordinate");
            angles.push_back(sign * (2 * atan(t) + chart * pi));
        }
    }
    return canonical_angles(angles);
}

struct AngleComparison {
    size_t missing = 0, extra = 0;
    double max_distance = 0;
};

static AngleComparison compare(const Angles& reference, const Angles& found) {
    constexpr double tolerance = 1e-8;
    const double turn = 2 * acos(-1.);
    AngleComparison result;
    array<bool, 12> matched{};
    for (size_t i = 0; i < reference.count; ++i) {
        double nearest = tolerance;
        size_t candidate = found.count;
        for (size_t j = 0; j < found.count; ++j) {
            if (matched[j])
                continue;
            const double distance = abs(remainder(reference.values[i] - found.values[j], turn));
            if (distance <= nearest) {
                nearest = distance;
                candidate = j;
            }
        }
        if (candidate == found.count)
            ++result.missing;
        else {
            matched[candidate] = true;
            result.max_distance = max(result.max_distance, nearest);
        }
    }
    result.extra = found.count - (reference.count - result.missing);
    return result;
}

static void check_root_fixtures(const Compute& gpu) {
    const vector<Line> lines{{{1, 0}, {0, 0}, 0, false},  {{0, 1}, {0, 0}, 0, false},
                             {{1, 0}, {1, 0}, 1, false},  {{1, 0}, {1, 0}, 1 + 1e-13, false},
                             {{1, 0}, {0, 0}, .1, false}, {{1, 0}, {1, 0}, 0, false},
                             {{0, 1}, {-1, 0}, 0, false}, {{1, 0}, {0, 0}, 0, true}};
    const auto geometry = gpu.upload_geometry(uploadable(lines));
    double upload = 0, read = 0, kernel = 0;
    const auto roots =
        gpu.run_with_geometry<RootBlock>(geometry.get(), vector<uint32_t>{0},
                                         vector<Job>{{0, 1, 2, 3}, {5, 6, 7, 1}}, upload, read, kernel, 32);
    vector<double> work;
    const auto tangent = decode(roots[0][0], work), quartic = decode(roots[1][0], work);
    if (tangent.count == 0 || abs(abs(tangent.values[0]) - acos(-1.)) > 1e-8 || !(roots[0][1].flags & 512) ||
        decode(roots[0][2], work).count != 0 || quartic.count != 4)
        throw runtime_error("GPU root fixture failed");
}

static int run_roots(const string& shader, const string& input, const string& checkpoint, int threads) {
    if (threads < 1 || threads > 64)
        throw runtime_error("Number of benchmark threads must be 1..64");
    const auto problem = parse_problem(parse_json_file(input), input, false);
    Model model(problem, true, true);
    model.enable_cavity_exact_prune();
    const auto setup = Clock::now();
    Compute gpu(shader);
    const double setup_ms = elapsed(setup);
    check_root_fixtures(gpu);
    collect(model, checkpoint);
    Json::Array details;
    size_t confident_mismatches = 0;
    for (const auto& sample : samples) {
        const auto packed = uploadable(sample.lines);
        const auto jobs = sample_jobs(static_cast<uint32_t>(sample.lines.size()));
        const size_t combinations = accumulate(jobs.begin(), jobs.end(), size_t{0},
                                               [](size_t total, Job job) { return total + job[3]; });
        vector<array<Angles, 32>> reference(jobs.size());
        auto timer = Clock::now();
        parallel_groups(jobs.size(), threads, [&](size_t row) {
            const auto [i, j, k0, n] = jobs[row];
            vector<double> angles;
            for (uint32_t lane = 0; lane < n; ++lane) {
                angles.clear();
                if (const auto equation =
                        triple_equation(sample.lines[i], sample.lines[j], sample.lines[k0 + lane]))
                    add_events(equation->first, equation->second, angles);
                reference[row][lane] = canonical_angles(angles);
            }
        });
        const double cpu_ms = elapsed(timer);

        timer = Clock::now();
        const auto geometry = gpu.upload_geometry(packed);
        const double geometry_ms = elapsed(timer);
        double submit = 0, readback = 0, kernel = 0;
        const auto raw = gpu.run_with_geometry<RootBlock>(geometry.get(), vector<uint32_t>{0}, jobs, submit,
                                                          readback, kernel, 32);
        const double gpu_read_ms = elapsed(timer);
        vector<array<Angles, 32>> found(jobs.size());
        const auto decode_start = Clock::now();
        parallel_groups(jobs.size(), threads, [&](size_t row) {
            vector<double> angles;
            for (uint32_t lane = 0; lane < jobs[row][3]; ++lane)
                found[row][lane] = decode(raw[row][lane], angles);
        });
        const double decode_ms = elapsed(decode_start);

        size_t uncertain = 0, confident = 0, uncertain_mismatches = 0, missing = 0, extra = 0,
               reference_roots = 0;
        double max_distance = 0;
        for (size_t row = 0; row < jobs.size(); ++row)
            for (uint32_t lane = 0; lane < jobs[row][3]; ++lane) {
                const bool unresolved = raw[row][lane].flags & 512;
                uncertain += unresolved;
                reference_roots += reference[row][lane].count;
                const auto check = compare(reference[row][lane], found[row][lane]);
                if (check.missing || check.extra) {
                    if (unresolved)
                        ++uncertain_mismatches;
                    else
                        ++confident;
                }
                missing += check.missing;
                extra += check.extra;
                max_distance = max(max_distance, check.max_distance);
            }
        confident_mismatches += confident;
        details.emplace_back(Json::Object{{"layout_depth", sample.depth},
                                          {"part", problem.parts[sample.type].id},
                                          {"support_lines", sample.lines.size()},
                                          {"sampled_combinations", combinations},
                                          {"cpu_ms", cpu_ms},
                                          {"gpu_total_ms", gpu_read_ms + decode_ms},
                                          {"gpu_kernel_ms", kernel},
                                          {"gpu_geometry_upload_ms", geometry_ms},
                                          {"gpu_upload_submit_ms", submit},
                                          {"gpu_readback_wait_ms", readback},
                                          {"cpu_decode_ms", decode_ms},
                                          {"readback_bytes", raw.size() * sizeof(RootBlock)},
                                          {"reference_root_count", reference_roots},
                                          {"unresolved_equations", uncertain},
                                          {"mismatches_on_unresolved", uncertain_mismatches},
                                          {"mismatches_on_confident", confident},
                                          {"missing_roots", missing},
                                          {"extra_roots", extra},
                                          {"max_matched_error_rad", max_distance}});
    }
    cout << json_dump(Json::Object{{"cpu_threads", threads},
                                   {"gpu_device_shader_setup_ms", setup_ms},
                                   {"captured_line_tables", samples.size()},
                                   {"edge_cases_passed", true},
                                   {"mismatches_on_confident", confident_mismatches},
                                   {"layouts", move(details)}},
                      2)
         << endl;
    return confident_mismatches ? 1 : 0;
}
}
