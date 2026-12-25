// Replay the polygon checks actually reached by a nominal face-tiling search.
namespace polynomial_overlap_bench {
using namespace face_tiling::polynomial_fit;

struct Pose {
    const Poly* form = nullptr;
    Vec2 origin;
    double c = 0, s = 0;
};
struct CollisionPair {
    Pose pose;
    shared_ptr<const Poly> moving, fixed;
    bool complex;
};
static thread_local Pose pose;
static vector<CollisionPair> requests;
static bool collecting = false;
static size_t limit = 0, seen = 0;

struct TimedPair {
    CollisionPair pair;
    Clock::time_point arrival;
};
struct CaptureLane {
    vector<TimedPair> saved;
    vector<size_t> time_bins;
    vector<uint32_t> call_sizes;
    size_t checks = 0, checked_calls = 0, in_call = 0, current_call_checks = 0;
    bool new_call = true;
};
struct LiveCapture {
    static constexpr size_t threads = 8, limit_per_thread = 768, limit_per_call = 192;
    static constexpr chrono::milliseconds bin_width{10};
    array<CaptureLane, threads> lanes;
    atomic<size_t> allocated = 0;
    Clock::time_point started;
};
static LiveCapture* live = nullptr;
static thread_local CaptureLane* lane = nullptr;

static void collect(const Model& model, const Layout& prior) {
    vector<size_t> filled(model.shapes.size());
    for (const auto& tile : prior)
        ++filled[tile.type];
    collecting = true;
    for (size_t type : model.lazy_type_order) {
        if (filled[type] >= static_cast<size_t>(model.input.parts[type].quantity))
            continue;
        limit = requests.size() + 160;
        seen = 0;
        CavityMemo memo;
        PlacementCursor cursor;
        cursor.single_type = true;
        cursor.after[0] = model.part_priority[type];
        const auto deadline = Clock::now() + chrono::milliseconds(650);
        uint64_t equations = 0;
        while (requests.size() < limit && !cursor.finished && Clock::now() < deadline)
            model.placements(prior, equations, deadline, nullptr, nullptr, false, &cursor, &memo);
    }
    collecting = false;
}

static void collect(const Model& model, const Json& snapshot) {
    auto prior = model.decode(snapshot.at("deepest_partial"));
    collect(model, prior);
    if (prior.size() > 5) {
        prior.erase(prior.end() - 3, prior.end());
        collect(model, prior);
    }
}

enum Verdict : uint32_t { separated = 0, overlapping = 1, unresolved = 2 };

struct Fit {
    uint32_t start, count;
};
struct PackedBand {
    double lo, hi, inv_height;
    uint32_t first_curve, count;
    array<uint64_t, 4> reserved{};
};
using Record = array<uint64_t, 8>;
static_assert(sizeof(PackedBand) == 64 && sizeof(Curve) == 64);

static Fit pack(vector<Record>& binary, const Profile& fit) {
    const auto start = static_cast<uint32_t>(binary.size());
    binary.resize(start + fit.bands.size());
    for (size_t j = 0; j < fit.bands.size(); ++j) {
        const auto& band = fit.bands[j];
        const PackedBand bits{band.lo, band.hi, band.inv_height, static_cast<uint32_t>(binary.size()),
                              static_cast<uint32_t>(band.intervals.size())};
        binary[start + j] = bit_cast<Record>(bits);
        for (const auto& [left, right] : band.intervals)
            for (const Curve* original : {&left, &right}) {
                Curve curve = *original;
                double derivative_bound = 0;
                for (unsigned degree = 1; degree <= curve.degree; ++degree)
                    derivative_bound += degree * abs(curve.coefficients[degree]);
                // These are also read by the CPU replay, using the GPU record layout.
                auto packed = bit_cast<Record>(curve);
                packed[7] = static_cast<uint64_t>(curve.degree) |
                            (static_cast<uint64_t>(bit_cast<uint32_t>(
                                 nextafterf(static_cast<float>(derivative_bound * band.inv_height),
                                            numeric_limits<float>::infinity())))
                             << 32);
                binary.push_back(packed);
            }
    }
    return {start, static_cast<uint32_t>(fit.bands.size())};
}

static double slope_bound(const Curve& curve) {
    return bit_cast<float>(curve.padding);
}

static Verdict interval_pair(const Curve& a_left, const Curve& a_right, const Curve& b_left,
                             const Curve& b_right, const PackedBand& a, const PackedBand& b, Vec2 offset,
                             double lo, double hi) {
    struct Task {
        double lo, hi;
        unsigned depth;
    };
    array<Task, 4> stack{};
    stack[0] = {lo, hi, 0};
    unsigned todo = 1;
    bool uncertain = false;
    const double gap_ab = slope_bound(a_right) + slope_bound(b_left);
    const double gap_ba = slope_bound(b_right) + slope_bound(a_left);
    while (todo) {
        const Task task = stack[--todo];
        const double mid = (task.lo + task.hi) * .5, radius = (task.hi - task.lo) * .5;
        const double u = (mid - offset.y - a.lo) * a.inv_height, v = (mid - b.lo) * b.inv_height;
        const double al = a_left.at(u) + offset.x, ar = a_right.at(u) + offset.x;
        const double bl = b_left.at(v), br = b_right.at(v);
        if (ar - bl + a_right.error + b_left.error + gap_ab * radius < -boundary_guard ||
            br - al + b_right.error + a_left.error + gap_ba * radius < -boundary_guard)
            continue;
        const double inner_lo = max(al + a_left.error, bl + b_left.error);
        const double inner_hi = min(ar - a_right.error, br - b_right.error);
        if (inner_hi - inner_lo > boundary_guard)
            return overlapping;
        if (task.depth == 2) {
            uncertain = true;
            continue;
        }
        stack[todo++] = {mid, task.hi, task.depth + 1};
        stack[todo++] = {task.lo, mid, task.depth + 1};
    }
    return uncertain ? unresolved : separated;
}

static Verdict evaluate(const vector<Record>& binary, const array<uint32_t, 4>& job, Vec2 offset) {
    uint32_t ai = 0, bi = 0;
    bool uncertain = false;
    while (ai < job[1] && bi < job[3]) {
        const auto a = bit_cast<PackedBand>(binary[job[0] + ai]);
        const auto b = bit_cast<PackedBand>(binary[job[2] + bi]);
        const double lo = max(a.lo + offset.y, b.lo), hi = min(a.hi + offset.y, b.hi);
        if (hi > lo)
            for (uint32_t i = 0; i < a.count; ++i)
                for (uint32_t j = 0; j < b.count; ++j) {
                    const auto al = bit_cast<Curve>(binary[a.first_curve + i * 2]);
                    const auto ar = bit_cast<Curve>(binary[a.first_curve + i * 2 + 1]);
                    const auto bl = bit_cast<Curve>(binary[b.first_curve + j * 2]);
                    const auto br = bit_cast<Curve>(binary[b.first_curve + j * 2 + 1]);
                    const auto result = interval_pair(al, ar, bl, br, a, b, offset, lo, hi);
                    if (result == overlapping)
                        return result;
                    uncertain |= result == unresolved;
                }
        if (a.hi + offset.y <= b.hi)
            ++ai;
        else
            ++bi;
    }
    return uncertain ? unresolved : separated;
}

static bool exact(size_t i) {
    const auto& pair = requests[i % requests.size()];
    return pair.complex ? sweep::overlap(*pair.moving, *pair.fixed)
                        : Model::convex_overlap(*pair.moving, *pair.fixed);
}

class ReplayWorkers {
    size_t count;
    const size_t threads;
    barrier<> round;
    function<void(size_t)> work;
    bool done = false;
    vector<jthread> workers;

public:
    explicit ReplayWorkers(size_t jobs, size_t thread_count = 8)
        : count(jobs), threads(max<size_t>(1, thread_count)), round(threads + 1) {
        for (size_t i = 0; i < threads; ++i)
            workers.emplace_back([this, i] {
                for (;;) {
                    round.arrive_and_wait();
                    if (done)
                        return;
                    for (size_t j = count * i / threads; j < count * (i + 1) / threads; ++j)
                        work(j);
                    round.arrive_and_wait();
                }
            });
    }
    template <class Work> void run_count(size_t active, Work job) {
        count = active;
        work = move(job);
        round.arrive_and_wait();
        round.arrive_and_wait();
    }
    template <class Work> void run(Work job) {
        run_count(count, move(job));
    }
    ~ReplayWorkers() {
        done = true;
        round.arrive_and_wait();
    }
};

static Json run_batch(const Compute& gpu, const vector<Record>& binary,
                      ID3D11ShaderResourceView* device_geometry, const vector<array<uint32_t, 4>>& jobs,
                      const vector<Vec2>& positions, double seconds, unsigned copies, bool compare_original) {
    ReplayWorkers workers(jobs.size());
    vector<uint8_t> reference(jobs.size());
    workers.run([&](size_t i) { reference[i] = exact(i); });
    vector<uint32_t> cpu_proof(jobs.size());
    workers.run([&](size_t i) { cpu_proof[i] = evaluate(binary, jobs[i], positions[i]); });
    double upload = 0, read = 0, kernel = -1;
    const auto gpu_proof =
        gpu.run_with_geometry<uint32_t>(device_geometry, positions, jobs, upload, read, kernel);
    size_t proof_mismatches = 0, cpu_wrong = 0, gpu_wrong = 0, needs_exact = 0, needs_exact_gpu = 0;
    for (size_t i = 0; i < jobs.size(); ++i) {
        proof_mismatches += cpu_proof[i] != gpu_proof[i];
        needs_exact += cpu_proof[i] == unresolved;
        needs_exact_gpu += gpu_proof[i] == unresolved;
        cpu_wrong += cpu_proof[i] != unresolved && cpu_proof[i] != reference[i];
        gpu_wrong += gpu_proof[i] != unresolved && gpu_proof[i] != reference[i];
    }
    auto measure = [&](string mode) {
        const auto unix_ms = [] {
            return chrono::duration_cast<chrono::milliseconds>(chrono::system_clock::now().time_since_epoch())
                .count();
        };
        const auto begin_epoch = unix_ms();
        if (!compare_original)
            cerr << "begin " << copies << " " << mode << " " << begin_epoch << endl;
        const auto start = Clock::now();
        vector<uint8_t> outcome(jobs.size());
        double total_upload = 0, total_read = 0, total_kernel = 0, total_fallback = 0;
        size_t batches = 0, wrong = 0;
        do {
            if (mode == "gpu_polynomial") {
                const auto proof =
                    gpu.run_with_geometry<uint32_t>(device_geometry, positions, jobs, upload, read, kernel);
                total_upload += upload;
                total_read += read;
                if (kernel >= 0)
                    total_kernel += kernel;
                const auto fallback_start = Clock::now();
                workers.run([&](size_t i) { outcome[i] = proof[i] == unresolved ? exact(i) : proof[i]; });
                total_fallback += elapsed(fallback_start);
            } else if (mode == "cpu_polynomial") {
                workers.run([&](size_t i) {
                    const auto proof = evaluate(binary, jobs[i], positions[i]);
                    outcome[i] = proof == unresolved ? exact(i) : proof;
                });
            } else
                workers.run([&](size_t i) { outcome[i] = exact(i); });
            wrong += static_cast<size_t>(inner_product(outcome.begin(), outcome.end(), reference.begin(),
                                                       uint64_t{0}, plus<>{}, not_equal_to<>{}));
            ++batches;
        } while (elapsed(start) < seconds * 1000);
        const double measured = elapsed(start);
        const auto end_epoch = unix_ms();
        if (!compare_original)
            cerr << "end " << copies << " " << mode << " " << end_epoch << endl;
        return Json::Object{{"mode", mode},
                            {"batches", batches},
                            {"wall_seconds", measured / 1000},
                            {"start_unix_ms", static_cast<int64_t>(begin_epoch)},
                            {"end_unix_ms", static_cast<int64_t>(end_epoch)},
                            {"checks_per_second", batches * jobs.size() * 1000. / measured},
                            {"incorrect_results", wrong},
                            {"gpu_upload_submit_ms", total_upload},
                            {"gpu_compute_wait_readback_ms", total_read},
                            {"gpu_kernel_ms", total_kernel},
                            {"gpu_path_cpu_fallback_ms", total_fallback}};
    };
    Json::Array results;
    size_t timed_wrong = 0;
    if (!cpu_wrong && !gpu_wrong)
        for (const string mode : {"cpu_polynomial", "gpu_polynomial", "cpu_original_polygon"}) {
            if (!compare_original && mode == "cpu_original_polygon")
                continue;
            auto measured = measure(mode);
            timed_wrong += static_cast<size_t>(measured.at("incorrect_results").n());
            results.push_back(move(measured));
        }
    return Json::Object{
        {"pairs", jobs.size()},
        {"batch_copies", static_cast<size_t>(copies)},
        {"gpu_thread_groups", (jobs.size() + 63) / 64},
        {"complex_pairs", copies * static_cast<size_t>(count_if(requests.begin(), requests.end(),
                                                                [](const auto& p) { return p.complex; }))},
        {"actual_collisions", static_cast<size_t>(count(reference.begin(), reference.end(), 1))},
        {"cpu_and_gpu_proof_mismatches", proof_mismatches},
        {"cpu_definite_wrong", cpu_wrong},
        {"gpu_definite_wrong", gpu_wrong},
        {"cpu_fallback_pairs", needs_exact},
        {"gpu_fallback_pairs", needs_exact_gpu},
        {"timed_wrong", timed_wrong},
        {"runs", move(results)}};
}

struct ReplayData {
    vector<Record> binary;
    vector<array<uint32_t, 4>> jobs;
    vector<Vec2> positions;
    size_t moving_profiles = 0, fixed_profiles = 0;
    double fit_ms = 0;
};

static ReplayData prepare_replay(double tolerance = .1, unsigned degree = 5) {
    if (requests.size() < 50)
        throw runtime_error("Insufficient actual candidate collision checks");
    const auto fit_start = Clock::now();
    ReplayData data;
    map<tuple<const Poly*, double, double>, Fit> moving;
    map<const Poly*, Fit> fixed;
    for (const auto& request : requests) {
        const auto& pose = request.pose;
        auto [a, fresh_a] = moving.try_emplace(tuple{pose.form, pose.c, pose.s});
        if (fresh_a)
            a->second =
                pack(data.binary, build(Model::rotate(*pose.form, pose.c, pose.s), tolerance, degree));
        auto [b, fresh_b] = fixed.try_emplace(request.fixed.get());
        if (fresh_b)
            b->second = pack(data.binary, build(*request.fixed, tolerance, degree));
        data.jobs.push_back({a->second.start, a->second.count, b->second.start, b->second.count});
        data.positions.push_back(pose.origin);
    }
    data.fit_ms = elapsed(fit_start);
    data.moving_profiles = moving.size();
    data.fixed_profiles = fixed.size();
    return data;
}

static int check_cpu_proofs(const Model& model, const vector<Json>& snapshots) {
    for (const auto& snapshot : snapshots)
        polynomial_overlap_bench::collect(model, snapshot);
    if (requests.empty())
        throw runtime_error("No collision requests captured");
    const double tolerance = .005;
    const unsigned degree = 4;
    map<tuple<const Poly*, double, double>, shared_ptr<const Profile>> moving;
    map<const Poly*, shared_ptr<const Profile>> fixed;
    auto fit = [](const Poly& poly, double tolerance, unsigned degree) {
        auto profile = make_shared<Profile>(build(poly, tolerance, degree));
        prepare_derivative_bounds(*profile);
        return profile;
    };
    size_t definite = 0, unresolved = 0, mismatch = 0, complex = 0;
    try {
        for (const auto& request : requests) {
            const auto& pose = request.pose;
            auto [a, fresh_a] = moving.try_emplace(tuple{pose.form, pose.c, pose.s});
            if (fresh_a)
                a->second = fit(Model::rotate(*pose.form, pose.c, pose.s), tolerance, degree);
            auto [b, fresh_b] = fixed.try_emplace(request.fixed.get());
            if (fresh_b)
                b->second = fit(*request.fixed, tolerance, degree);
            const auto verdict = polynomial_fit::overlap(*a->second, *b->second, pose.origin);
            if (verdict == polynomial_fit::pair_unresolved) {
                ++unresolved;
                continue;
            }
            ++definite;
            const bool truth = request.complex ? sweep::overlap(*request.moving, *request.fixed)
                                               : Model::convex_overlap(*request.moving, *request.fixed);
            const bool proof = verdict == polynomial_fit::pair_overlapping;
            if (proof != truth)
                ++mismatch;
            complex += request.complex;
        }
    } catch (const exception& error) {
        cout << json_dump(Json::Object{{"status", "error"},
                                       {"error", error.what()},
                                       {"requests", requests.size()},
                                       {"definite", definite},
                                       {"unresolved", unresolved},
                                       {"mismatches", mismatch}},
                          2)
             << endl;
        return 1;
    }
    cout << json_dump(Json::Object{{"status", mismatch ? "mismatch" : "ok"},
                                   {"requests", requests.size()},
                                   {"definite", definite},
                                   {"unresolved", unresolved},
                                   {"complex_requests", complex},
                                   {"mismatches", mismatch},
                                   {"moving_profiles", moving.size()},
                                   {"fixed_profiles", fixed.size()},
                                   {"tolerance_mm", tolerance},
                                   {"maximum_degree", static_cast<int64_t>(degree)}},
                      2)
         << endl;
    return mismatch ? 1 : 0;
}

static int run(const Compute& gpu, double seconds, bool scale_batches = false) {
    const auto [binary, jobs, positions, moving, fixed, fit_ms] = prepare_replay();
    const auto upload_start = Clock::now();
    const auto device_geometry = gpu.upload_geometry(binary);
    const double geometry_upload_ms = elapsed(upload_start);
    Json report(Json::Object{{"source_pairs", jobs.size()},
                             {"unique_rotated_moving_profiles", moving},
                             {"fixed_profiles", fixed},
                             {"fit_pack_ms", fit_ms},
                             {"one_time_gpu_geometry_upload_ms", geometry_upload_ms},
                             {"polynomial_input_bytes", binary.size() * sizeof(Record)},
                             {"tolerance_mm", .1},
                             {"maximum_degree", 5}});
    Json::Array cases;
    bool wrong = false;
    if (scale_batches)
        for (unsigned copies : {1U, 16U, 64U}) {
            vector<array<uint32_t, 4>> expanded_jobs;
            vector<Vec2> expanded_positions;
            expanded_jobs.reserve(jobs.size() * copies);
            expanded_positions.reserve(positions.size() * copies);
            for (unsigned i = 0; i < copies; ++i) {
                expanded_jobs.insert(expanded_jobs.end(), jobs.begin(), jobs.end());
                expanded_positions.insert(expanded_positions.end(), positions.begin(), positions.end());
            }
            auto row = run_batch(gpu, binary, device_geometry.get(), expanded_jobs, expanded_positions,
                                 seconds, copies, false);
            wrong |= row.at("cpu_definite_wrong").n() || row.at("gpu_definite_wrong").n() ||
                     row.at("timed_wrong").n();
            cases.push_back(move(row));
        }
    else {
        const auto row = run_batch(gpu, binary, device_geometry.get(), jobs, positions, seconds, 1, true);
        for (const auto& [key, value] : row.o())
            report[key] = value;
        wrong =
            row.at("cpu_definite_wrong").n() || row.at("gpu_definite_wrong").n() || row.at("timed_wrong").n();
    }
    if (scale_batches)
        report["batch_cases"] = move(cases);
    cout << json_dump(report, 2) << endl;
    return wrong ? 1 : 0;
}
} // namespace polynomial_overlap_bench

static void capture_polynomial_pose(const Poly& local, const Vec2& origin, double c, double s) {
    using namespace polynomial_overlap_bench;
    if (collecting || live)
        pose = {&local, origin, c, s};
}

static void capture_polynomial_branch(const Layout&) {
    using namespace polynomial_overlap_bench;
    if (!live)
        return;
    if (!lane) {
        const size_t index = live->allocated.fetch_add(1, memory_order_relaxed);
        if (index >= live->lanes.size())
            throw runtime_error("Unexpected capture worker");
        lane = &live->lanes[index];
    }
    if (lane->current_call_checks) {
        lane->call_sizes.push_back(static_cast<uint32_t>(lane->current_call_checks));
        lane->current_call_checks = 0;
    }
    lane->in_call = 0;
    lane->new_call = true;
}

static void capture_collision_pair(const Tile& moving, const Tile& fixed, bool complex) {
    using namespace polynomial_overlap_bench;
    if (live && lane) {
        ++lane->current_call_checks;
        if (!pose.form)
            return;
        const auto arrival = Clock::now();
        const auto bucket = (arrival - live->started) / LiveCapture::bin_width;
        if (bucket >= 0 && static_cast<size_t>(bucket) < lane->time_bins.size())
            ++lane->time_bins[bucket];
        ++lane->checks;
        if (lane->new_call) {
            ++lane->checked_calls;
            lane->new_call = false;
        }
        if (lane->saved.size() < LiveCapture::limit_per_thread &&
            lane->in_call < LiveCapture::limit_per_call) {
            lane->saved.push_back({{pose, moving.geometry, fixed.geometry, complex}, arrival});
            ++lane->in_call;
        }
        return;
    }
    if (collecting && requests.size() < limit && seen++ % 3 == 0)
        requests.push_back({pose, moving.geometry, fixed.geometry, complex});
}
