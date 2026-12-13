// Rectangular packing by one horizontal and two perpendicular vertical face contacts.
namespace three_face {
using Coord = int64_t;
using Axes = array<Coord, 3>;

struct Box {
    size_t type, version;
    Axes size, pos;
    auto operator<=>(const Box&) const = default;
    Coord end(int axis) const { return pos[axis] + size[axis]; }
};

using Layout = vector<Box>; // Insertion witness. The sorted key ignores insertion order.
struct Node {
    Layout boxes;
    size_t orientation = 0, combination = 0;
};

static Json encode_axes(const Axes& v) {
    return Json::Array{um2mm(v[0]), um2mm(v[1]), um2mm(v[2])};
}

static Coord fixed_coord(double value) {
    if (!isfinite(value) || abs(value) > 1e9)
        throw runtime_error("INVALID: three-face coordinates must lie within ±1e9 mm");
    Coord converted = mm2um(value);
    if (abs(um2mm(converted) - value) > 1e-10)
        throw runtime_error("INVALID: three-face dimensions must be representable at 0.000001 mm");
    return converted;
}

static Axes dimensions(const Vec3& v) {
    Axes result = {fixed_coord(v.x), fixed_coord(v.y), fixed_coord(v.z)};
    if (any_of(result.begin(), result.end(), [](Coord a) { return a <= 0; }))
        throw runtime_error("INVALID: positive dimensions required in three-face packing");
    return result;
}

struct Model {
    const Problem& input;
    Axes room;
    Coord top_limit;
    double ratio, min_down_area;
    bool strict;
    size_t quantity = 0;
    vector<Box> orientations;

    explicit Model(const Problem& pb)
        : input(pb), room(dimensions({pb.boxL, pb.boxW, pb.boxH})),
          top_limit(fixed_coord(pb.zmax)),
          ratio(pb.cfg.extra.at("min_face_overlap_ratio").n(.5)),
          min_down_area(pb.cfg.extra.at("min_down_face_area_mm2").n(0)),
          strict(pb.cfg.extra.at("strict_lid_limit").b(false)) {
        if (!(ratio > 0 && ratio <= 1) || !(min_down_area >= 0))
            throw runtime_error("INVALID: require 0 < min_face_overlap_ratio <= 1 and nonnegative min_down_face_area_mm2");
        if (top_limit <= 0)
            throw runtime_error("INVALID: three-face packing requires positive total height allowance");
        auto orthogonal = [](const Json& angles) {
            for (const auto& angle : angles.a()) {
                if (!angle.is_num() || abs(remainder(angle.n(), 90.0)) > 1e-9)
                    throw runtime_error("UNSUPPORTED: three-face packing uses orthogonal box orientations");
            }
        };
        orthogonal(pb.cfg.extra.at("angles_deg"));
        if (abs(remainder(pb.cfg.extra.at("angle_step_deg").n(90), 90.0)) > 1e-9)
            throw runtime_error("UNSUPPORTED: three-face packing uses orthogonal box orientations");
        for (size_t type = 0; type < pb.parts.size(); ++type) {
            const auto& part = pb.parts[type];
            quantity += part.quantity;
            orthogonal(part.original_part.at("angles_deg"));
            if (part.original_part.at("down_faces").s(pb.cfg.extra.at("down_faces").s("all")) != "all")
                throw runtime_error("UNSUPPORTED: three-face packing requires unrestricted box down faces");
            for (size_t version = 0; version < part.versions.size(); ++version) {
                const auto& v = part.versions[version];
                if (v.shape.kind != ShapeDef::Kind::Box)
                    throw runtime_error("UNSUPPORTED: three-face packing currently supports rectangular boxes only");
                if (!v.capacity_valid) continue;
                Axes size = dimensions(v.shape.base_box_size);
                sort(size.begin(), size.end());
                do {
                    if (um2mm(size[0]) * um2mm(size[1]) <= min_down_area ||
                        size[0] > room[0] || size[1] > room[1] || !height_ok(size[2])) continue;
                    orientations.push_back({type, version, size, {}});
                } while (next_permutation(size.begin(), size.end()));
            }
        }
    }

    bool height_ok(Coord top) const { return strict ? top < top_limit : top <= top_limit; }

    Layout key(const Layout& boxes) const {
        Layout best;
        for (int swap_xy = 0; swap_xy <= (room[0] == room[1]); ++swap_xy) {
            for (int reflects = 0; reflects < 4; ++reflects) {
                Layout copy = boxes;
                for (Box& b : copy) {
                    if (swap_xy) {
                        swap(b.size[0], b.size[1]);
                        swap(b.pos[0], b.pos[1]);
                    }
                    for (int axis = 0; axis < 2; ++axis)
                        if (reflects & (1 << axis)) b.pos[axis] = room[axis] - b.end(axis);
                }
                sort(copy.begin(), copy.end());
                if (best.empty() || copy < best) best = move(copy);
            }
        }
        return best;
    }

    bool fits(const Box& b) const {
        return b.pos[0] >= 0 && b.pos[1] >= 0 && b.pos[2] >= 0 &&
               b.end(0) <= room[0] && b.end(1) <= room[1] && height_ok(b.end(2));
    }

    static Coord overlap(const Box& a, const Box& b, int axis) {
        return max<Coord>(0, min(a.end(axis), b.end(axis)) - max(a.pos[axis], b.pos[axis]));
    }

    bool wide_enough(const Box& b, int normal, Coord u, Coord v) const {
        if (u <= 0 || v <= 0) return false;
        long double actual = static_cast<long double>(u) * v;
        long double whole = static_cast<long double>(b.size[(normal+1)%3]) * b.size[(normal+2)%3];
        return actual >= static_cast<long double>(ratio) * whole;
    }

    bool valid_contact(const Box& b, const Layout& prior) const {
        Coord wall_height = max<Coord>(0, min(room[2], b.end(2)) - b.pos[2]);
        array<bool, 3> contacts = {
            (b.pos[0] == 0 || b.end(0) == room[0]) && wide_enough(b, 0, b.size[1], wall_height),
            (b.pos[1] == 0 || b.end(1) == room[1]) && wide_enough(b, 1, b.size[0], wall_height),
            b.pos[2] == 0
        };
        for (const Box& a : prior) {
            Axes overlay = {overlap(a,b,0), overlap(a,b,1), overlap(a,b,2)};
            if (all_of(overlay.begin(), overlay.end(), [](Coord x) { return x > 0; })) return false;
            for (int axis = 0; axis < 3; ++axis) {
                bool matched_planes = b.pos[axis] == a.end(axis) ||
                                      (axis != 2 && b.end(axis) == a.pos[axis]);
                if (matched_planes && wide_enough(b, axis, overlay[(axis+1)%3], overlay[(axis+2)%3]))
                    contacts[axis] = true;
            }
        }
        return contacts[0] && contacts[1] && contacts[2];
    }

    array<vector<Coord>, 3> plane_locations(const Box& b, const Layout& prior) const {
        array<vector<Coord>, 3> values;
        for (int axis = 0; axis < 3; ++axis) {
            values[axis].push_back(0);
            if (axis != 2) values[axis].push_back(room[axis] - b.size[axis]);
            for (const Box& a : prior) {
                values[axis].push_back(a.end(axis));
                if (axis != 2) values[axis].push_back(a.pos[axis] - b.size[axis]);
            }
            auto& coords = values[axis];
            erase_if(coords, [&](Coord v) {
                if (v < 0) return true;
                if (axis == 2) return !height_ok(v + b.size[axis]);
                return v + b.size[axis] > room[axis];
            });
            sort(coords.begin(), coords.end());
            coords.erase(unique(coords.begin(), coords.end()), coords.end());
        }
        return values;
    }

    Json encode_layout(const Layout& entries) const {
        Json items(Json::Array{});
        for (const auto& b : entries) {
            const auto& part = input.parts[b.type];
            items.push_back(Json::Object{
                {"type_id", part.id}, {"version_id", part.versions[b.version].shape.version_id},
                {"size_mm", encode_axes(b.size)}, {"position_mm", encode_axes(b.pos)}
            });
        }
        return items;
    }

    Layout decode_layout(const Json& data) const {
        if (!data.is_arr()) throw runtime_error("CHECKPOINT: missing layout");
        Layout entries;
        vector<int> remaining;
        for (const auto& part : input.parts) remaining.push_back(part.quantity);
        for (const auto& j : data.a()) {
            Axes size = dimensions(read_size3(j.at("size_mm"), "checkpoint box size"));
            const auto& p = j.at("position_mm").a();
            if (p.size() != 3 || !p[0].is_num() || !p[1].is_num() || !p[2].is_num())
                throw runtime_error("CHECKPOINT: invalid placement position");
            auto match = find_if(orientations.begin(), orientations.end(), [&](const Box& b) {
                const auto& part = input.parts[b.type];
                return size == b.size && j.at("type_id").s() == part.id &&
                       j.at("version_id").s() == part.versions[b.version].shape.version_id;
            });
            if (match == orientations.end()) throw runtime_error("CHECKPOINT: invalid box orientation");
            Box b = *match;
            for (size_t type = 0; type < input.parts.size(); ++type)
                if (remaining[type] && input.parts[type].phase < input.parts[b.type].phase)
                    throw runtime_error("CHECKPOINT: invalid insertion phase");
            for (int axis = 0; axis < 3; ++axis) b.pos[axis] = fixed_coord(p[axis].n());
            if (--remaining[b.type] < 0 || !fits(b) || !valid_contact(b, entries))
                throw runtime_error("CHECKPOINT: invalid placement");
            entries.push_back(b);
        }
        return entries;
    }
};

struct Search {
    const Model& model;
    vector<Node> pending{{}};
    map<Layout, Layout> next;
    uint64_t tested = 0, duplicates = 0, expanded = 0;
    double previous_seconds = 0;
    static constexpr const char* schema = "three-face-checkpoint/v1";

    explicit Search(const Model& m) : model(m) {}

    // A candidate's three coordinates are equations of selected contact planes,
    // including a box's size offset when its far face is the mating face.
    bool expand(Node& node, const chrono::steady_clock::time_point& deadline,
                const function<void(const Layout&, const Box&)>& accept, uint64_t& attempts) const {
        vector<int> remaining;
        for (const auto& part : model.input.parts) remaining.push_back(part.quantity);
        for (const Box& a : node.boxes) --remaining[a.type];
        int phase = 3;
        for (size_t i = 0; i < remaining.size(); ++i)
            if (remaining[i]) phase = min(phase, model.input.parts[i].phase);
        for (; node.orientation < model.orientations.size(); ++node.orientation, node.combination = 0) {
            Box b = model.orientations[node.orientation];
            if (!remaining[b.type] || model.input.parts[b.type].phase != phase) continue;
            const auto [x,y,z] = model.plane_locations(b, node.boxes);
            const size_t count = x.size() * y.size() * z.size();
            for (; node.combination < count; ++node.combination) {
                if (chrono::steady_clock::now() >= deadline) return false;
                size_t index = node.combination;
                b.pos = {x[index % x.size()], y[(index / x.size()) % y.size()],
                         z[index / (x.size() * y.size())]};
                ++attempts;
                if (model.valid_contact(b, node.boxes)) accept(node.boxes, b);
            }
        }
        return true;
    }

    void run_layer(int threads, const chrono::steady_clock::time_point& deadline) {
        atomic<size_t> work{0};
        mutex merge;
        vector<char> done(pending.size(), false);
        auto worker = [&] {
            uint64_t attempts = 0;
            auto accept = [&](const Layout& prior, const Box& new_box) {
                Layout child = prior;
                child.push_back(new_box);
                Layout key = model.key(child);
                lock_guard lock(merge);
                if (!next.try_emplace(move(key), move(child)).second) ++duplicates;
            };
            while (chrono::steady_clock::now() < deadline) {
                size_t index = work.fetch_add(1);
                if (index >= pending.size()) break;
                done[index] = expand(pending[index], deadline, accept, attempts);
            }
            lock_guard lock(merge);
            tested += attempts;
        };
        vector<jthread> pool;
        for (size_t i = 1; i < min(static_cast<size_t>(threads), pending.size()); ++i)
            pool.emplace_back(worker);
        worker();
        pool.clear();
        size_t remaining = 0;
        for (size_t i = 0; i < pending.size(); ++i) {
            if (done[i]) ++expanded;
            else {
                if (remaining != i) pending[remaining] = move(pending[i]);
                ++remaining;
            }
        }
        pending.resize(remaining);
        if (pending.empty() && !next.empty() && next.begin()->second.size() < model.quantity) {
            pending.reserve(next.size());
            for (auto& [key, layout] : next) pending.push_back({move(layout)});
            next.clear();
        }
    }

    void save(const string& path, double elapsed) const {
        if (path.empty()) return;
        Json backlog(Json::Array{}), children(Json::Array{});
        for (const auto& n : pending) backlog.push_back(Json::Object{
            {"boxes", model.encode_layout(n.boxes)}, {"orientation", n.orientation}, {"combination", n.combination}
        });
        for (const auto& [key, layout] : next) children.push_back(model.encode_layout(layout));
        Json data = Json::Object{{"schema", schema}, {"input_hash", model.input.full_hash},
            {"pending", move(backlog)}, {"next", move(children)}, {"tested", static_cast<int64_t>(tested)},
            {"duplicates", static_cast<int64_t>(duplicates)}, {"expanded", static_cast<int64_t>(expanded)},
            {"elapsed_sec", elapsed}};
        write_text_atomic(path, json_dump(data, 0));
    }

    void load(const string& path) {
        const Json data = parse_json_file(path);
        if (data.at("schema").s() != schema || data.at("input_hash").s() != model.input.full_hash)
            throw runtime_error("CHECKPOINT: three-face schema or input mismatch");
        auto index = [](const Json& value) {
            double number = value.n(-1);
            if (number < 0 || number != floor(number) || number > 9e15)
                throw runtime_error("CHECKPOINT: invalid three-face cursor or counter");
            return static_cast<size_t>(number);
        };
        if (!data.at("pending").is_arr() || !data.at("next").is_arr())
            throw runtime_error("CHECKPOINT: missing three-face search states");
        pending.clear();
        for (const auto& n : data.at("pending").a())
            pending.push_back({model.decode_layout(n.at("boxes")), index(n.at("orientation")), index(n.at("combination"))});
        for (const auto& n : data.at("next").a()) {
            Layout layout = model.decode_layout(n);
            Layout key = model.key(layout);
            next.try_emplace(move(key), move(layout));
        }
        tested = index(data.at("tested"));
        duplicates = index(data.at("duplicates"));
        expanded = index(data.at("expanded"));
        previous_seconds = data.at("elapsed_sec").n();
    }
};

static Coord top_of(const Layout& layout) {
    Coord top = 0;
    for (const Box& b : layout) top = max(top, b.end(2));
    return top;
}

static int run(const Problem& pb, const CliOptions& opts, const string& checkpoint) {
    if (!opts.ignore_types.empty() || opts.reuse_adjusted_checkpoint)
        throw runtime_error("UNSUPPORTED: three-face packing requires the same complete input on resume");
    Model model(pb);
    Search search(model);
    if (!opts.resume.empty()) search.load(opts.resume);
    double seconds = opts.time_sec.value_or(pb.cfg.time_budget_sec);
    int threads = max(1, opts.threads.value_or(pb.cfg.threads));
    auto start = chrono::steady_clock::now();
    auto deadline = search_deadline_after(start,seconds);
    auto elapsed = [&] {
        return search.previous_seconds + chrono::duration<double>(chrono::steady_clock::now()-start).count();
    };
    while (!search.pending.empty() && chrono::steady_clock::now() < deadline) {
        search.run_layer(threads, deadline);
        search.save(checkpoint, elapsed());
    }
    double runtime = elapsed();
    search.save(checkpoint, runtime);
    vector<const Layout*> layouts;
    for (const auto& [key, layout] : search.next)
        if (layout.size() == model.quantity) layouts.push_back(&layout);
    stable_sort(layouts.begin(), layouts.end(), [](const Layout* a, const Layout* b) {
        return top_of(*a) < top_of(*b);
    });
    bool complete = search.pending.empty();
    const string status = complete ? (layouts.empty() ? "exhausted_no_solution" : "exhausted")
                                   : "time_limit_reached";
    Json solutions(Json::Array{});
    size_t flat = 0;
    map<Coord, size_t> by_height;
    ostringstream preview;
    preview << "Show = 1;\n";
    Axes room = model.room;
    preview << "W=" << um2mm(room[0]) << "; D=" << um2mm(room[1]) << "; H=" << um2mm(room[2]) << ";\n"
            << "color([0.7,0.8,0.9,0.25]) translate([0,0,-0.12]) cube([W,D,0.12]);\n"
            << "color([0.4,0.6,0.8,0.3]) for(x=[0,W],y=[0,D]) translate([x,y,0]) cylinder(d=0.15,h=H,$fn=12);\n";
    for (const auto* layout : layouts) {
        Coord top = top_of(*layout);
        ++by_height[top];
        if (top <= room[2]) ++flat;
        solutions.push_back(Json::Object{{"total_height_mm", um2mm(top)},
            {"lid_lift_mm", um2mm(max<Coord>(0, top-room[2]))},
            {"placements_in_valid_insertion_order", model.encode_layout(*layout)}});
        if (!opts.no_scad && pb.cfg.produce_scad) {
            preview << "if (Show == " << solutions.a().size() << ") {\n";
            for (size_t i = 0; i < layout->size(); ++i) {
                const Box& b = (*layout)[i];
                preview << "  color([" << .22 + .16 * (i % 4) << ",.62,.77]) translate("
                        << json_dump(encode_axes(b.pos), 0) << ") cube("
                        << json_dump(encode_axes(b.size), 0) << ");\n";
            }
            preview << "}\n";
        }
    }
    Json heights(Json::Array{});
    for (const auto& [height, count] : by_height) heights.push_back(Json::Object{
        {"total_height_mm", um2mm(height)}, {"distinct_layouts", count}});
    Json result = Json::Object{{"schema", "three-face-packing/v1"}, {"status", status},
        {"search_complete_under_face_contact_model", complete},
        {"scope", "Orthogonal rectangular boxes with exact plane contact, one contact below and one along each lateral axis. No coordinate grid, arbitrary rotations or convex-hull approximation."},
        {"equivalence", "Equal poses ignoring insertion order, identical instances, and reflections/rotations of the horizontal game box."},
        {"time_budget_sec", seconds}, {"elapsed_sec", runtime}, {"threads", threads},
        {"room_inner_mm", encode_axes(room)}, {"max_total_height_mm", um2mm(model.top_limit)},
        {"strict_lid_limit", model.strict}, {"min_face_overlap_ratio", model.ratio},
        {"min_down_face_area_mm2", model.min_down_area}, {"coordinate_samples", 0},
        {"face_anchored_pose_checks", static_cast<int64_t>(search.tested)},
        {"duplicate_children", static_cast<int64_t>(search.duplicates)},
        {"expanded_states", static_cast<int64_t>(search.expanded)}, {"pending_states", search.pending.size()},
        {"distinct_layouts", layouts.size()}, {"layouts_with_closed_lid", flat},
        {"counts_by_total_height", move(heights)}, {"solutions", move(solutions)}};
    if (!layouts.empty()) {
        Coord best = top_of(*layouts.front());
        result["minimum_found_total_height_mm"] = um2mm(best);
        result["minimum_found_lid_lift_mm"] = um2mm(max<Coord>(0,best-room[2]));
    }
    write_text_atomic((fs::path(opts.output)/"result.json").string(), json_dump(result, 2));
    if (!opts.no_scad && pb.cfg.produce_scad)
        write_text_atomic((fs::path(opts.output)/"preview.scad").string(), preview.str());
    cout << "status=" << status << "\nlayout_count=" << layouts.size()
         << "\nclosed_lid_layout_count=" << flat << "\nface_anchored_pose_checks=" << search.tested
         << "\nexpanded_states=" << search.expanded << "\nduplicate_children=" << search.duplicates
         << "\nruntime_sec=" << runtime << "\n";
    return 0;
}
} // namespace three_face

