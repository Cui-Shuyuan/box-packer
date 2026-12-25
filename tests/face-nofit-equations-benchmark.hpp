namespace nofit_bench {
using namespace face_tiling::cavity_nofit;

struct LineSample {
    vector<Line> lines;
    size_t depth, type;
    Layout layout;
};

static vector<LineSample> samples;
static bool capturing = false;
static size_t current_depth, current_type;
static const Layout* current_layout = nullptr;

struct DeviceLine {
    double x, y, base, cosine, fixed_sine;
    uint32_t rotates, padding = 0;
};
using Job = array<uint32_t, 4>;
static_assert(sizeof(DeviceLine) == 48 && sizeof(Job) == 16);

static vector<DeviceLine> uploadable(const vector<Line>& lines) {
    vector<DeviceLine> result;
    result.reserve(lines.size());
    for (auto line : lines) {
        const bool rotates = line.rotating;
        line.rotating = false;
        const auto c = offset(line);
        result.push_back({line.normal.x, line.normal.y, line.base, static_cast<double>(c[1]),
                          static_cast<double>(c[2]), rotates});
    }
    return result;
}

static vector<Job> sample_jobs(uint32_t size) {
    constexpr size_t blocks = 4096;
    mt19937 engine(10871);
    set<array<uint32_t, 3>> selected;
    vector<Job> result;
    for (size_t attempt = 0; attempt < 16 * blocks && result.size() < blocks; ++attempt) {
        const uint32_t i = uniform_int_distribution<uint32_t>(0, size - 3)(engine);
        const uint32_t j = uniform_int_distribution<uint32_t>(i + 1, size - 2)(engine);
        const uint32_t blocks_for_pair = (size - j + 30) / 32;
        const uint32_t k = j + 1 + 32 * uniform_int_distribution<uint32_t>(0, blocks_for_pair - 1)(engine);
        if (selected.insert({i, j, k}).second)
            result.push_back({i, j, k, min(size - k, 32u)});
    }
    return result;
}

static bool signed_half_bernstein(double p0, double p1, double p2, double p3, double p4, double guard) {
    const auto [lo, hi] = minmax({p0, p0 + .25 * p1, p0 + .5 * p1 + p2 / 6,
                                  p0 + .75 * p1 + .5 * p2 + .25 * p3, p0 + p1 + p2 + p3 + p4});
    return lo > guard || hi < -guard;
}

static bool signed_bernstein(double a, double b, double c, double d, double e, double f, double guard) {
    const double p0 = a + b + d, p1 = 2 * (c + e), p2 = 2 * a - 2 * d + 4 * f, p3 = 2 * (c - e),
                 p4 = a - b + d;
    return signed_half_bernstein(p0, p1, p2, p3, p4, guard) &&
           signed_half_bernstein(p0, -p1, p2, -p3, p4, guard);
}

static bool cpu_possible(const Quadratic& q, const vector<DeviceLine>& packed, size_t i, size_t j, size_t k) {
    double scale = 1;
    for (size_t id : {i, j, k}) {
        const auto& line = packed[id];
        scale += abs(line.base) + abs(line.cosine) + abs(line.fixed_sine);
    }
    const double guard = scale * 1e-11;
    const auto [a, b, c, d, e, f] = q;
    return !(signed_bernstein(a, b, c, d, e, f, guard) && signed_bernstein(a, -b, -c, d, e, f, guard));
}

template <class Work> static void parallel_groups(size_t count, int threads, Work work) {
    const auto span = (count + threads - 1) / threads;
    vector<jthread> workers;
    for (size_t first = span; first < count; first += span)
        workers.emplace_back([&, first] {
            for (size_t i = first; i < min(first + span, count); ++i)
                work(i);
        });
    for (size_t i = 0; i < min(count, span); ++i)
        work(i);
}

struct RootPass {
    vector<uint8_t> root_counts;
    vector<uint32_t> keep_masks;
};

static void verify_roots(const vector<Line>& lines, const vector<DeviceLine>& packed, const vector<Job>& jobs,
                         size_t first, size_t count, int threads, RootPass& result, bool filter_on_cpu,
                         const vector<uint32_t>* gpu_masks = nullptr) {
    parallel_groups(count, threads, [&](size_t relative) {
        const size_t row = first + relative;
        const auto [i, j, k0, n] = jobs[row];
        uint32_t mask = gpu_masks ? (*gpu_masks)[relative] : 0;
        vector<double> angles;
        for (uint32_t lane = 0; lane < n; ++lane) {
            const uint32_t bit = uint32_t{1} << lane;
            if (gpu_masks && !(mask & bit))
                continue;
            const auto k = k0 + lane;
            const auto equation = triple_equation(lines[i], lines[j], lines[k]);
            if (!gpu_masks) {
                if (filter_on_cpu && equation && !cpu_possible(equation->first, packed, i, j, k))
                    continue;
                mask |= bit;
            }
            if (!equation)
                continue;
            angles.clear();
            add_events(equation->first, equation->second, angles);
            result.root_counts[row * 32 + lane] = static_cast<uint8_t>(angles.size());
        }
        result.keep_masks[row] = mask;
    });
}

static RootPass empty_pass(size_t jobs) {
    return {vector<uint8_t>(jobs * 32), vector<uint32_t>(jobs)};
}

static void collect(const Model& model, const string& checkpoint) {
    face_checkpoint::State state;
    face_checkpoint::read(checkpoint, model, state);
    vector<size_t> order(state.pending.size());
    iota(order.begin(), order.end(), 0);
    stable_sort(order.begin(), order.end(),
                [&](size_t a, size_t b) { return state.pending[a].size() > state.pending[b].size(); });
    set<Key> seen;
    capturing = true;
    for (size_t i : order) {
        const auto& layout = state.pending[i];
        if (!seen.insert(model.key(layout)).second)
            continue;
        current_depth = layout.size();
        current_layout = &layout;
        current_type = model.largest_remaining_type(layout);
        if (current_type < model.shapes.size())
            model.has_geometric_cavity_room(current_type, layout);
        if (samples.size() >= 4 || seen.size() >= 1200)
            break;
    }
    capturing = false;
    current_layout = nullptr;
    if (samples.empty())
        throw runtime_error("No critical-angle line tables captured");
}

static size_t differences(const RootPass& expected, const RootPass& found) {
    const auto mismatch = inner_product(expected.root_counts.begin(), expected.root_counts.end(),
                                        found.root_counts.begin(), size_t{0}, plus<>{}, not_equal_to<>{});
    return mismatch;
}

static size_t kept(const RootPass& result) {
    return accumulate(result.keep_masks.begin(), result.keep_masks.end(), size_t{0},
                      [](size_t total, uint32_t mask) { return total + popcount(mask); });
}

static int run(const string& shader, const string& input, const string& checkpoint, int threads) {
    if (threads < 1 || threads > 64)
        throw runtime_error("Number of benchmark threads must be 1..64");
    const auto problem = parse_problem(parse_json_file(input), input, false);
    Model model(problem, true, true);
    model.enable_cavity_exact_prune();
    const auto setup = Clock::now();
    Compute gpu(shader);
    const double setup_ms = elapsed(setup);
    // x=y=0 intersects the tangent event 1+cos(theta)=0, with nearby
    // numerical uncertainty. A constant nonzero offset has no event.
    const vector<Line> edge_cases{{{1, 0}, {0, 0}, 0, false},
                                  {{0, 1}, {0, 0}, 0, false},
                                  {{1, 0}, {1, 0}, 1, false},
                                  {{1, 0}, {1, 0}, 1 + 1e-13, false},
                                  {{1, 0}, {0, 0}, .1, false}};
    const auto edge_lines = gpu.upload_geometry(uploadable(edge_cases));
    double edge_submit = 0, edge_read = 0, edge_kernel = 0;
    const auto edge_masks =
        gpu.run_with_geometry<uint32_t>(edge_lines.get(), vector<uint32_t>{0}, vector<Job>{{0, 1, 2, 3}},
                                        edge_submit, edge_read, edge_kernel, 32);
    if (edge_masks[0] != 3)
        throw runtime_error("GPU screen failed the tangent and no-root checks");
    collect(model, checkpoint);
    Json::Array details;
    size_t rejected_with_roots = 0;
    for (const auto& sample : samples) {
        const auto& lines = sample.lines;
        const auto packed = uploadable(lines);
        const auto jobs = sample_jobs(static_cast<uint32_t>(lines.size()));
        const size_t combinations = accumulate(jobs.begin(), jobs.end(), size_t{0},
                                               [](size_t total, Job job) { return total + job[3]; });
        auto reference = empty_pass(jobs.size());
        auto timer = Clock::now();
        verify_roots(lines, packed, jobs, 0, jobs.size(), threads, reference, false);
        const double reference_ms = elapsed(timer);
        auto cpu = empty_pass(jobs.size());
        timer = Clock::now();
        verify_roots(lines, packed, jobs, 0, jobs.size(), threads, cpu, true);
        const double cpu_ms = elapsed(timer);
        const size_t cpu_mismatch = differences(reference, cpu);
        rejected_with_roots += cpu_mismatch;

        Json::Array gpu_trials;
        for (size_t packet : {size_t{512}, size_t{4096}}) {
            auto combined = empty_pass(jobs.size());
            double submit = 0, readback = 0, kernel = 0;
            timer = Clock::now();
            const auto device_lines = gpu.upload_geometry(packed);
            submit += elapsed(timer);
            jthread finish_previous;
            for (size_t first = 0; first < jobs.size(); first += packet) {
                const size_t count = min(packet, jobs.size() - first);
                const vector<Job> batch(jobs.begin() + first, jobs.begin() + first + count);
                double send = 0, read = 0, compute = 0;
                auto masks = gpu.run_with_geometry<uint32_t>(device_lines.get(), vector<uint32_t>{0}, batch,
                                                             send, read, compute, 32);
                submit += send;
                readback += read;
                kernel += compute;
                if (finish_previous.joinable())
                    finish_previous.join();
                finish_previous = jthread([&, first, count, masks = move(masks)] {
                    verify_roots(lines, packed, jobs, first, count, threads, combined, false, &masks);
                });
            }
            if (finish_previous.joinable())
                finish_previous.join();
            const double total_ms = elapsed(timer);
            const size_t mismatch = differences(reference, combined);
            rejected_with_roots += mismatch;
            gpu_trials.emplace_back(Json::Object{{"packet_combinations", packet * 32},
                                                 {"total_ms", total_ms},
                                                 {"upload_submit_ms", submit},
                                                 {"readback_wait_ms", readback},
                                                 {"kernel_ms", kernel},
                                                 {"retained", kept(combined)},
                                                 {"equation_root_mismatches", mismatch}});
        }
        details.emplace_back(Json::Object{
            {"layout_depth", sample.depth},
            {"part", problem.parts[sample.type].id},
            {"support_lines", lines.size()},
            {"sampled_combinations", combinations},
            {"cpu_reference_ms", reference_ms},
            {"equations_with_roots", count_if(reference.root_counts.begin(), reference.root_counts.end(),
                                              [](uint8_t count) { return count > 0; })},
            {"cpu_screened_ms", cpu_ms},
            {"cpu_retained", kept(cpu)},
            {"cpu_equation_root_mismatches", cpu_mismatch},
            {"gpu", move(gpu_trials)}});
    }
    cout << json_dump(Json::Object{{"cpu_threads", threads},
                                   {"gpu_device_shader_setup_ms", setup_ms},
                                   {"captured_line_tables", samples.size()},
                                   {"edge_cases_passed", true},
                                   {"equation_root_mismatches", rejected_with_roots},
                                   {"layouts", move(details)}},
                      2)
         << endl;
    return rejected_with_roots ? 1 : 0;
}
}

static void capture_nofit_lines(const vector<face_tiling::cavity_nofit::Line>& lines) {
    using namespace nofit_bench;
    if (capturing && samples.size() < 4 && lines.size() >= 32)
        samples.push_back({lines, current_depth, current_type, *current_layout});
}
