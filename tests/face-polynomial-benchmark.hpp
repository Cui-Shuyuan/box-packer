// polynomial_fit is included by src/face_tiling.cpp through src/face/face_polynomial.hpp.
static int benchmark_polynomials(const Compute& gpu, const Model& model, double tolerance, unsigned ceiling) {
    using namespace polynomial_fit;
    using Record = array<uint64_t, 8>;
    struct GpuBand {
        double lo, hi, inv_height;
        uint32_t first_curve, intervals;
        array<uint64_t, 4> reserved{};
    };
    static_assert(sizeof(Curve) == sizeof(Record) && sizeof(GpuBand) == sizeof(Record) && sizeof(Vec2) == 16);

    const auto build_start = Clock::now();
    vector<Profile> profiles;
    vector<const Poly*> shapes;
    vector<pair<uint32_t, uint32_t>> ranges;
    vector<Record> records;
    size_t box_forms = 0, box_curves_above_one = 0, original_sections = 0, total_bands = 0;
    array<size_t, 6> degrees{};
    double max_error = 0;
    Json::Array per_form;
    for (size_t type = 0; type < model.shapes.size(); ++type)
        for (const auto& form : model.shapes[type]) {
            const bool box = model.input.parts[type].versions[0].shape.kind == ShapeDef::Kind::Box;
            auto& profile = profiles.emplace_back(build(form.poly, tolerance, ceiling));
            if (profile.bands.empty())
                throw runtime_error("Empty polynomial profile");
            shapes.push_back(&form.poly);
            box_forms += box;
            original_sections += profile.original_sections;
            total_bands += profile.bands.size();
            const auto start = static_cast<uint32_t>(records.size());
            records.resize(start + profile.bands.size());
            ranges.emplace_back(start, profile.bands.size());
            double error = 0;
            unsigned highest = 0;
            for (size_t i = 0; i < profile.bands.size(); ++i) {
                const auto& band = profile.bands[i];
                const GpuBand packed{band.lo, band.hi, band.inv_height, static_cast<uint32_t>(records.size()),
                                     static_cast<uint32_t>(band.intervals.size())};
                records[start + i] = bit_cast<Record>(packed);
                for (const auto& [left, right] : band.intervals)
                    for (const Curve* curve : {&left, &right}) {
                        records.push_back(bit_cast<Record>(*curve));
                        ++degrees[curve->degree];
                        highest = max(highest, curve->degree);
                        error = max(error, curve->error);
                        if (box && curve->degree > 1)
                            ++box_curves_above_one;
                    }
            }
            max_error = max(max_error, error);
            per_form.emplace_back(Json::Object{{"part", model.input.parts[type].id},
                                               {"is_box", box},
                                               {"source_sections", profile.original_sections},
                                               {"bands", profile.bands.size()},
                                               {"highest_degree", static_cast<size_t>(highest)},
                                               {"max_bound_mm", error}});
        }
    const double build_ms = elapsed(build_start);

    vector<Vec2> points;
    vector<size_t> forms;
    vector<array<uint32_t, 4>> jobs;
    mt19937_64 rng(21471);
    uniform_real_distribution<double> unit(0, 1);
    for (size_t i = 0; i < shapes.size(); ++i) {
        const auto& poly = *shapes[i];
        auto add = [&](Vec2 point) {
            const auto [first, count] = ranges[i];
            jobs.push_back({first, count, static_cast<uint32_t>(points.size()), 0});
            forms.push_back(i);
            points.push_back(point);
        };
        Window bounds{poly.outer.front(), poly.outer.front()};
        for (Vec2 point : poly.outer) {
            bounds.lo = {min(bounds.lo.x, point.x), min(bounds.lo.y, point.y)};
            bounds.hi = {max(bounds.hi.x, point.x), max(bounds.hi.y, point.y)};
        }
        bounds = bounds.padded(.25);
        for (unsigned repeat = 0; repeat < 1024; ++repeat)
            add({lerp(bounds.lo.x, bounds.hi.x, unit(rng)), lerp(bounds.lo.y, bounds.hi.y, unit(rng))});
        for (auto [a, b] : all_edges(poly))
            for (double t : {.183, .517, .839}) {
                const Vec2 on = a + (b - a) * t;
                for (double dx : {-2 * tolerance, -.25 * tolerance, 0., .25 * tolerance, 2 * tolerance})
                    add({on.x + dx, on.y});
            }
    }

    vector<int> exact(points.size());
    auto start = Clock::now();
    for (size_t i = 0; i < points.size(); ++i)
        exact[i] = point_in_poly(points[i], *shapes[forms[i]], 1e-10);
    const double exact_ms = elapsed(start);
    vector<uint32_t> cpu(points.size());
    Json::Array timings;
    size_t gpu_mismatches = 0, wrong = 0, unresolved = 0, boundary = 0;
    for (unsigned repeat = 0; repeat < 5; ++repeat) {
        start = Clock::now();
        for (size_t i = 0; i < points.size(); ++i)
            cpu[i] = classify(profiles[forms[i]], points[i]);
        const double cpu_ms = elapsed(start);
        double upload = 0, read = 0, kernel = -1;
        start = Clock::now();
        const auto accelerated = gpu.run<uint32_t>(records, points, jobs, upload, read, kernel);
        const double gpu_ms = elapsed(start);
        gpu_mismatches += static_cast<size_t>(inner_product(cpu.begin(), cpu.end(), accelerated.begin(),
                                                            uint64_t{0}, plus<>{}, not_equal_to<>{}));
        if (!repeat)
            for (size_t i = 0; i < points.size(); ++i) {
                if (cpu[i] == uncertain) {
                    ++unresolved;
                    continue;
                }
                if (exact[i] == 0) {
                    ++boundary;
                    continue;
                }
                if ((cpu[i] == inside) != (exact[i] > 0)) {
                    if (wrong < 3)
                        cerr << "Definite label disagrees with source geometry at form " << forms[i]
                             << " point " << points[i].x << "," << points[i].y << endl;
                    ++wrong;
                }
            }
        timings.emplace_back(Json::Object{{"cpu_fitted_ms", cpu_ms},
                                          {"gpu_end_to_end_ms", gpu_ms},
                                          {"gpu_kernel_ms", kernel},
                                          {"upload_submit_ms", upload},
                                          {"completion_read_ms", read}});
    }
    Json::Array histogram;
    for (size_t degree : degrees)
        histogram.emplace_back(degree);
    cout << json_dump(Json::Object{{"maximum_degree", static_cast<size_t>(ceiling)},
                                   {"tolerance_mm", tolerance},
                                   {"forms", shapes.size()},
                                   {"box_forms", box_forms},
                                   {"box_curves_above_degree_one", box_curves_above_one},
                                   {"source_sections", original_sections},
                                   {"fitted_bands", total_bands},
                                   {"degree_histogram_0_to_5", move(histogram)},
                                   {"max_horizontal_error_bound_mm", max_error},
                                   {"fit_and_pack_ms", build_ms},
                                   {"query_points", points.size()},
                                   {"uncertain_points", unresolved},
                                   {"source_boundary_points_in_definite_labels", boundary},
                                   {"definite_classification_mismatches", wrong},
                                   {"gpu_cpu_mismatches", gpu_mismatches},
                                   {"cpu_reference_polygon_ms", exact_ms},
                                   {"runs", move(timings)},
                                   {"per_form", move(per_form)}},
                      2)
         << endl;
    return wrong || gpu_mismatches || box_curves_above_one ? 1 : 0;
}
