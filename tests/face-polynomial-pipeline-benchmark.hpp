namespace polynomial_overlap_bench {

struct SearchCapture {
    double wall_ms = 0;
    size_t total = 0, workers = 0, calls = 0, expanded = 0, new_states = 0;
    size_t median_per_10ms = 0, p95_per_10ms = 0, max_per_10ms = 0;
    size_t calls_with_checks = 0;
    double mean_checks_per_call = 0;
    size_t median_checks_per_call = 0, p95_checks_per_call = 0, max_checks_per_call = 0;
};

static SearchCapture capture_search(const Model& model, const string& checkpoint) {
    face_checkpoint::State state;
    face_checkpoint::read(checkpoint, model, state);
    constexpr chrono::seconds budget{8};
    LiveCapture capture;
    const auto buckets = static_cast<size_t>(budget / LiveCapture::bin_width);
    for (auto& lane : capture.lanes) {
        lane.time_bins.resize(buckets);
        lane.saved.reserve(LiveCapture::limit_per_thread);
    }
    const auto prior_unique = state.discovered.size();
    auto score = [&](const Tile& tile) {
        const bool near = tile.third_gap && *tile.third_gap <= model.contact_tol + geometric_epsilon;
        const double gap = near ? 0 : tile.third_gap.value_or(0);
        return tuple{near,
                     -gap,
                     tile.preferred_side_contacts,
                     -tile.z,
                     poly_area_abs(tile.poly()),
                     tile.side_overlap_score};
    };
    capture.started = Clock::now();
    live = &capture;
    DfsResult result;
    try {
        result = search_first(model, state.discovered, state.pending, state.cursors, state.max_placed,
                              LiveCapture::threads, capture.started + budget, score,
                              numeric_limits<double>::infinity(), {}, {}, false,
                              [](const PendingTasks&, const DfsResult&) {});
    } catch (...) {
        live = nullptr;
        throw;
    }
    live = nullptr;
    SearchCapture summary;
    summary.wall_ms = elapsed(capture.started);
    summary.new_states = state.discovered.size() - prior_unique;
    for (const auto& worker : result.workers)
        summary.expanded += worker.expanded;

    vector<TimedPair> jobs;
    vector<size_t> clock_bins(buckets);
    vector<uint32_t> call_sizes;
    for (auto& lane : capture.lanes) {
        if (lane.current_call_checks)
            lane.call_sizes.push_back(static_cast<uint32_t>(lane.current_call_checks));
        summary.workers += lane.checks > 0;
        summary.total += lane.checks;
        summary.calls += lane.checked_calls;
        summary.calls_with_checks += lane.call_sizes.size();
        call_sizes.insert(call_sizes.end(), lane.call_sizes.begin(), lane.call_sizes.end());
        jobs.insert(jobs.end(), make_move_iterator(lane.saved.begin()), make_move_iterator(lane.saved.end()));
        transform(clock_bins.begin(), clock_bins.end(), lane.time_bins.begin(), clock_bins.begin(), plus<>{});
    }
    const auto complete_bins =
        min(buckets, static_cast<size_t>(summary.wall_ms / LiveCapture::bin_width.count()));
    clock_bins.resize(complete_bins);
    if (!clock_bins.empty()) {
        sort(clock_bins.begin(), clock_bins.end());
        summary.median_per_10ms = clock_bins[clock_bins.size() / 2];
        summary.p95_per_10ms = clock_bins[(clock_bins.size() - 1) * 95 / 100];
        summary.max_per_10ms = clock_bins.back();
    }
    if (!call_sizes.empty()) {
        sort(call_sizes.begin(), call_sizes.end());
        size_t sum = 0;
        for (uint32_t value : call_sizes)
            sum += value;
        summary.mean_checks_per_call = static_cast<double>(sum) / call_sizes.size();
        summary.median_checks_per_call = call_sizes[call_sizes.size() / 2];
        summary.p95_checks_per_call = call_sizes[(call_sizes.size() - 1) * 95 / 100];
        summary.max_checks_per_call = call_sizes.back();
    }
    sort(jobs.begin(), jobs.end(), [](const auto& a, const auto& b) { return a.arrival < b.arrival; });
    for (auto& job : jobs)
        requests.push_back(move(job.pair));
    return summary;
}

struct JobPacket {
    size_t first;
    vector<array<uint32_t, 4>> jobs;
    vector<Vec2> positions;
};
struct CompletedPacket {
    const JobPacket* input;
    vector<uint32_t> proof;
};
using StageTime = pair<Clock::time_point, Clock::time_point>;

static double concurrent_ms(const vector<StageTime>& a, const vector<StageTime>& b) {
    double overlap = 0;
    size_t i = 0, j = 0;
    while (i < a.size() && j < b.size()) {
        const auto start = max(a[i].first, b[j].first), end = min(a[i].second, b[j].second);
        if (start < end)
            overlap += chrono::duration<double, milli>(end - start).count();
        if (a[i].second < b[j].second)
            ++i;
        else
            ++j;
    }
    return overlap;
}

static int run_pipeline(const Compute& gpu, const Model& model, const string& checkpoint, double seconds,
                        double tolerance = .1, unsigned maximum_degree = 5, size_t cpu_threads = 8,
                        size_t requested_packet_size = 0, size_t work_copies = 1) {
    const auto capture = capture_search(model, checkpoint);
    auto data = prepare_replay(tolerance, maximum_degree);
    if (work_copies > 1) {
        const auto jobs = data.jobs;
        const auto positions = data.positions;
        data.jobs.reserve(jobs.size() * work_copies);
        data.positions.reserve(positions.size() * work_copies);
        for (size_t copy = 1; copy < work_copies; ++copy) {
            data.jobs.insert(data.jobs.end(), jobs.begin(), jobs.end());
            data.positions.insert(data.positions.end(), positions.begin(), positions.end());
        }
    }
    const auto upload_start = Clock::now();
    const auto resident = gpu.upload_geometry(data.binary);
    const double upload_ms = elapsed(upload_start);
    const size_t packet_size = requested_packet_size
                                   ? min(requested_packet_size, data.jobs.size())
                                   : min<size_t>(2048, max<size_t>(1, data.jobs.size() / 3));
    vector<JobPacket> packets;
    for (size_t from = 0; from < data.jobs.size(); from += packet_size) {
        const auto to = min(from + packet_size, data.jobs.size());
        packets.push_back({from,
                           {data.jobs.begin() + from, data.jobs.begin() + to},
                           {data.positions.begin() + from, data.positions.begin() + to}});
    }
    ReplayWorkers workers(data.jobs.size(), cpu_threads);
    vector<uint8_t> reference(data.jobs.size());
    workers.run([&](size_t i) { reference[i] = exact(i); });

    auto measure = [&](string mode) {
        const bool use_gpu = mode != "cpu", pipeline = mode == "gpu_pipeline";
        size_t checked = 0, wrong = 0, fallback = 0, peak_ready = 0;
        double kernel_ms = 0, submit_ms = 0, read_ms = 0;
        vector<StageTime> submissions, refinements;
        vector<uint8_t> outcome(packet_size);
        const auto start = Clock::now();
        const auto deadline =
            start + chrono::duration_cast<Clock::duration>(chrono::duration<double>(seconds));
        auto dispatch = [&](const JobPacket& packet) {
            double submit = 0, read = 0, kernel = -1;
            const auto begin = Clock::now();
            auto proof = gpu.run_with_geometry<uint32_t>(resident.get(), packet.positions, packet.jobs,
                                                         submit, read, kernel);
            submissions.emplace_back(begin, Clock::now());
            submit_ms += submit;
            read_ms += read;
            kernel_ms += max(0., kernel);
            return proof;
        };
        auto refine = [&](const JobPacket& packet, const vector<uint32_t>* proof) {
            const auto begin = Clock::now();
            workers.run_count(packet.jobs.size(), [&](size_t slot) {
                const uint32_t value =
                    proof ? (*proof)[slot] : evaluate(data.binary, packet.jobs[slot], packet.positions[slot]);
                outcome[slot] = value == unresolved ? exact(packet.first + slot) : value;
            });
            refinements.emplace_back(begin, Clock::now());
            if (proof)
                fallback += count(proof->begin(), proof->end(), unresolved);
            for (size_t i = 0; i < packet.jobs.size(); ++i)
                wrong += outcome[i] != reference[packet.first + i];
            checked += packet.jobs.size();
        };

        if (!pipeline) {
            do
                for (const auto& packet : packets) {
                    if (use_gpu) {
                        const auto proof = dispatch(packet);
                        refine(packet, &proof);
                    } else
                        refine(packet, nullptr);
                }
            while (Clock::now() < deadline);
        } else {
            mutex lock;
            condition_variable ready;
            deque<CompletedPacket> completed;
            bool finished = false, canceled = false;
            exception_ptr async_error;
            jthread gpu_worker([&] {
                try {
                    do
                        for (const auto& packet : packets) {
                            {
                                unique_lock guard(lock);
                                ready.wait(guard, [&] { return canceled || completed.size() < 2; });
                                if (canceled)
                                    return;
                            }
                            auto proof = dispatch(packet);
                            {
                                lock_guard guard(lock);
                                completed.push_back({&packet, move(proof)});
                                peak_ready = max(peak_ready, completed.size());
                            }
                            ready.notify_all();
                        }
                    while (Clock::now() < deadline);
                } catch (...) {
                    async_error = current_exception();
                }
                {
                    lock_guard guard(lock);
                    finished = true;
                }
                ready.notify_all();
            });
            try {
                for (;;) {
                    CompletedPacket packet;
                    {
                        unique_lock guard(lock);
                        ready.wait(guard, [&] { return finished || !completed.empty(); });
                        if (completed.empty())
                            break;
                        packet = move(completed.front());
                        completed.pop_front();
                    }
                    ready.notify_all();
                    refine(*packet.input, &packet.proof);
                }
            } catch (...) {
                {
                    lock_guard guard(lock);
                    canceled = true;
                }
                ready.notify_all();
                throw;
            }
            gpu_worker.join();
            if (async_error)
                rethrow_exception(async_error);
        }
        const double ms = elapsed(start);
        return Json(Json::Object{
            {"mode", mode},
            {"seconds", ms / 1000},
            {"checks", checked},
            {"checks_per_second", checked * 1000. / ms},
            {"incorrect_results", wrong},
            {"fallback_checks", fallback},
            {"gpu_kernel_ms", kernel_ms},
            {"gpu_submit_ms", submit_ms},
            {"gpu_wait_read_ms", read_ms},
            {"cpu_refinement_overlapped_gpu_dispatch_ms", concurrent_ms(submissions, refinements)},
            {"peak_ready_for_cpu", peak_ready}});
    };

    Json::Array runs;
    size_t incorrect = 0;
    map<string, double> checks_per_second, overlap_ms, measure_seconds;
    for (const string mode : {"cpu", "gpu_serial", "gpu_pipeline"}) {
        auto result = measure(mode);
        incorrect += static_cast<size_t>(result.at("incorrect_results").n());
        checks_per_second[mode] = result.at("checks_per_second").n();
        overlap_ms[mode] = result.at("cpu_refinement_overlapped_gpu_dispatch_ms").n();
        measure_seconds[mode] = result.at("seconds").n();
        runs.push_back(move(result));
    }
    const double cpu_cps = checks_per_second["cpu"];
    const double serial_cps = checks_per_second["gpu_serial"];
    const double pipeline_cps = checks_per_second["gpu_pipeline"];
    cout << json_dump(
                Json::Object{
                    {"capture",
                     Json::Object{
                         {"wall_seconds", capture.wall_ms / 1000},
                         {"all_checks", capture.total},
                         {"captured_checks", requests.size()},
                         {"workers_with_checks", capture.workers},
                         {"placement_calls_with_checks", capture.calls},
                         {"expanded", capture.expanded},
                         {"new_states", capture.new_states},
                         {"median_per_10ms", capture.median_per_10ms},
                         {"p95_per_10ms", capture.p95_per_10ms},
                         {"max_per_10ms", capture.max_per_10ms},
                         {"call_size_samples", capture.calls_with_checks},
                         {"mean_checks_per_call", capture.mean_checks_per_call},
                         {"median_checks_per_call", capture.median_checks_per_call},
                         {"p95_checks_per_call", capture.p95_checks_per_call},
                         {"max_checks_per_call", capture.max_checks_per_call},
                         {"captured_fraction",
                          capture.total ? static_cast<double>(requests.size()) / capture.total : 0.0}}},
                    {"batch_target", packet_size},
                    {"packets_per_replay", packets.size()},
                    {"jobs_per_replay", data.jobs.size()},
                    {"work_copies", work_copies},
                    {"fit_pack_ms", data.fit_ms},
                    {"tolerance_mm", tolerance},
                    {"maximum_degree", static_cast<size_t>(maximum_degree)},
                    {"cpu_replay_threads", cpu_threads},
                    {"gpu_geometry_upload_ms", upload_ms},
                    {"polynomial_input_bytes", data.binary.size() * sizeof(Record)},
                    {"throughput",
                     Json::Object{
                         {"cpu_checks_per_second", cpu_cps},
                         {"gpu_serial_checks_per_second", serial_cps},
                         {"gpu_pipeline_checks_per_second", pipeline_cps},
                         {"pipeline_speedup_vs_cpu", cpu_cps ? pipeline_cps / cpu_cps : 0.0},
                         {"pipeline_speedup_vs_gpu_serial", serial_cps ? pipeline_cps / serial_cps : 0.0},
                         {"pipeline_gpu_cpu_overlap_fraction",
                          overlap_ms["gpu_pipeline"] / 1000.0 / measure_seconds["gpu_pipeline"]}}},
                    {"runs", move(runs)}},
                2)
         << endl;
    return incorrect ? 1 : 0;
}

} // namespace polynomial_overlap_bench
