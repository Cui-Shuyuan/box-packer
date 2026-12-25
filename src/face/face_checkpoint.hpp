#pragma once

// Included inside namespace face_tiling.
namespace face_checkpoint {

static constexpr string_view magic = "FACECP18";
static constexpr string_view cursor_magic = "FACECP19";
static constexpr string_view split_cursor_magic = "FACECP20";

struct State {
    vector<Layout> pending{{}};
    map<Key, Layout> next;
    Layout deepest;
    GlobalVisited discovered;
    uint64_t expanded = 0, duplicates = 0, equations = 0, max_placed = 0;
    double elapsed = 0;
    vector<PlacementCursor> cursors;
};

struct LiveFrontier {
    const PendingTasks& queue;
    const vector<DfsWorker>& workers;
};

static void require(bool condition, string_view reason) {
    if (!condition)
        throw runtime_error("CHECKPOINT: " + string(reason));
}

struct KeyHash {
    size_t operator()(const SharedTileKey& key) const {
        return static_cast<size_t>(key->hash);
    }
};
struct KeyEqual {
    bool operator()(const SharedTileKey& a, const SharedTileKey& b) const {
        return a == b || (a->hash == b->hash && a->values == b->values);
    }
};
using KeyPool = unordered_set<SharedTileKey, KeyHash, KeyEqual>;

static pair<uint64_t, uint64_t> fingerprint(const State& state) {
    auto add = [](uint64_t& hash, uint64_t value) {
        hash = (hash ^ value) * 1099511628211ULL;
    };
    unordered_map<const Poly*, uint64_t> geometry;
    uint64_t frontier = 1469598103934665603ULL;
    auto layout = [&](const Layout& row) {
        add(frontier, row.size());
        for (const Tile& tile : row) {
            auto [entry, fresh] = geometry.try_emplace(tile.geometry.get(), 1469598103934665603ULL);
            if (fresh) {
                auto ring = [&](const vector<Vec2>& points) {
                    add(entry->second, points.size());
                    for (Vec2 p : points) {
                        add(entry->second, bit_cast<uint64_t>(p.x));
                        add(entry->second, bit_cast<uint64_t>(p.y));
                    }
                };
                ring(tile.poly().outer);
                add(entry->second, tile.poly().holes.size());
                for (const auto& hole : tile.poly().holes)
                    ring(hole);
            }
            add(frontier, entry->second);
            add(frontier, tile.type);
            add(frontier, bit_cast<uint64_t>(tile.z));
            add(frontier, bit_cast<uint64_t>(tile.height));
            add(frontier, tile.preferred_side_contacts);
            add(frontier, bit_cast<uint64_t>(tile.side_overlap_score));
            add(frontier, bit_cast<uint64_t>(tile.third_gap.value_or(-1)));
        }
    };
    add(frontier, state.pending.size());
    for (const auto& row : state.pending)
        layout(row);
    for (const auto& cursor : state.cursors) {
        add(frontier, cursor.started);
        add(frontier, cursor.positioned);
        add(frontier, cursor.at_type_start);
        if (cursor.single_type)
            add(frontier, 1);
        for (size_t index : cursor.after)
            add(frontier, index);
    }
    add(frontier, state.next.size());
    for (const auto& [key, row] : state.next)
        layout(row);
    layout(state.deepest);
    uint64_t visited = 0;
    state.discovered.visit([&](const Key& key) { visited += key.hash; });
    return {frontier, visited};
}

template <class T> static void put(ostream& out, const T& value) {
    static_assert(endian::native == endian::little && is_trivially_copyable_v<T>);
    out.write(reinterpret_cast<const char*>(&value), sizeof(T));
}

template <class T> static T get(istream& in) {
    static_assert(endian::native == endian::little && is_trivially_copyable_v<T>);
    T value{};
    require(bool(in.read(reinterpret_cast<char*>(&value), sizeof(T))), "truncated binary checkpoint");
    return value;
}

static uint32_t count32(size_t size) {
    require(size <= numeric_limits<uint32_t>::max(), "dictionary or record exceeds format limits");
    return static_cast<uint32_t>(size);
}

static void valid_pose(const Model& model, const Tile& tile) {
    require(tile.type < model.shapes.size() && isfinite(tile.z) && isfinite(tile.height) && tile.height > 0 &&
                tile.z >= -geometric_epsilon && model.height_ok(tile.top()) &&
                tile.lo.x >= -geometric_epsilon && tile.hi.x <= model.width + geometric_epsilon &&
                tile.lo.y >= -geometric_epsilon && tile.hi.y <= model.depth + geometric_epsilon,
            "invalid stored pose");
}

static void write(ostream& out, const string& input_hash, const State& state, double elapsed, bool lazy,
                  bool split_types, const LiveFrontier* live = nullptr) {
    const auto tag = split_types ? split_cursor_magic : lazy ? cursor_magic : magic;
    require(!lazy || state.pending.size() == state.cursors.size(), "invalid cursor frontier");
    uint64_t expanded = state.expanded, duplicates = state.duplicates, equations = state.equations;
    uint64_t pending_count = state.pending.size(), solution_count = state.next.size();
    const Layout* deepest = &state.deepest;
    if (live) {
        pending_count += live->queue.size();
        for (const auto& worker : live->workers) {
            pending_count += worker.local.size();
            solution_count += worker.solution.has_value();
            expanded += worker.expanded;
            duplicates += worker.duplicates;
            equations += worker.equations;
            if (worker.deepest.size() > deepest->size())
                deepest = &worker.deepest;
        }
    }
    auto visit_live_tasks = [&](auto visit) {
        if (!live)
            return;
        live->queue.visit(visit);
        for (const auto& worker : live->workers)
            for (const auto& task : worker.local)
                visit(task);
    };
    out.write(tag.data(), tag.size());
    put(out, count32(input_hash.size()));
    out.write(input_hash.data(), input_hash.size());
    put(out, expanded);
    put(out, duplicates);
    put(out, equations);
    put(out, max(state.max_placed, static_cast<uint64_t>(deepest->size())));
    put(out, elapsed);

    // A placed Tile is immutable when shared. Store its exact geometry once
    // per shared occurrence and reference it from the ordered frontier.
    unordered_map<const Poly*, uint32_t> poses;
    auto ring = [&](const vector<Vec2>& vertices) {
        put(out, count32(vertices.size()));
        for (Vec2 p : vertices) {
            put(out, p.x);
            put(out, p.y);
        }
    };
    auto layout = [&](const Layout& laid) {
        put(out, count32(laid.size()));
        for (const Tile& tile : laid) {
            auto [entry, fresh] = poses.try_emplace(tile.geometry.get(), count32(poses.size() + 1));
            put(out, fresh ? uint32_t{0} : entry->second);
            if (!fresh)
                continue;
            put(out, count32(tile.type));
            put(out, tile.z);
            put(out, tile.height);
            put(out, static_cast<int32_t>(tile.preferred_side_contacts));
            put(out, tile.side_overlap_score);
            put(out, tile.third_gap.value_or(-1));
            ring(tile.poly().outer);
            put(out, count32(tile.poly().holes.size()));
            for (const auto& hole : tile.poly().holes)
                ring(hole);
        }
    };
    put(out, pending_count);
    for (const auto& row : state.pending)
        layout(row);
    visit_live_tasks([&](const SearchTask& task) { layout(task.state->layout); });
    put(out, solution_count);
    for (const auto& [key, row] : state.next)
        layout(row);
    if (live)
        for (const auto& worker : live->workers)
            if (worker.solution)
                layout(*worker.solution);
    layout(*deepest);

    unordered_map<SharedTileKey, uint32_t, KeyHash, KeyEqual> keys;
    put(out, static_cast<uint64_t>(state.discovered.size()));
    state.discovered.visit([&](const Key& key) {
        put(out, count32(key.tiles.size()));
        for (const auto& tile : key.tiles) {
            auto [entry, fresh] = keys.try_emplace(tile, count32(keys.size() + 1));
            put(out, fresh ? uint32_t{0} : entry->second);
            if (!fresh)
                continue;
            put(out, count32(tile->values.size()));
            out.write(reinterpret_cast<const char*>(tile->values.data()),
                      static_cast<streamsize>(tile->values.size() * sizeof(int64_t)));
        }
    });
    if (lazy) {
        auto write_cursor = [&](const PlacementCursor& cursor) {
            require(!cursor.finished, "exhausted cursor in checkpoint frontier");
            require(split_types || !cursor.single_type, "per-type job in old checkpoint mode");
            put(out, static_cast<uint8_t>(cursor.started | (cursor.positioned << 1) |
                                          (cursor.at_type_start << 2) | (cursor.single_type << 3)));
            for (size_t index : cursor.after)
                put(out, static_cast<uint64_t>(index));
        };
        for (const auto& cursor : state.cursors)
            write_cursor(cursor);
        visit_live_tasks([&](const SearchTask& task) { write_cursor(task.cursor); });
    }
}

static void verify_header(const Model& model, const State& state) {
    require(state.max_placed <= model.quantity && isfinite(state.elapsed) && state.elapsed >= 0,
            "invalid checkpoint statistics");
}

static void read_binary(istream& in, const Model& model, State& state, bool lazy, bool split_types) {
    in.ignore(magic.size());
    const uint32_t hash_size = get<uint32_t>(in);
    require(hash_size == model.input.full_hash.size(), "input hash length mismatch");
    string hash(hash_size, '\0');
    require(bool(in.read(hash.data(), hash.size())) && hash == model.input.full_hash, "input hash mismatch");
    state.expanded = get<uint64_t>(in);
    state.duplicates = get<uint64_t>(in);
    state.equations = get<uint64_t>(in);
    state.max_placed = get<uint64_t>(in);
    state.elapsed = get<double>(in);
    verify_header(model, state);

    KeyPool pool;
    vector<Tile> poses;
    auto ring = [&] {
        const uint32_t size = get<uint32_t>(in);
        require(size >= 3 && size <= 10'000'000, "invalid polygon vertex count");
        vector<Vec2> points;
        points.reserve(size);
        for (uint32_t i = 0; i < size; ++i) {
            Vec2 p{get<double>(in), get<double>(in)};
            require(isfinite(p.x) && isfinite(p.y), "nonfinite polygon vertex");
            points.push_back(p);
        }
        return points;
    };
    auto layout = [&] {
        const uint32_t size = get<uint32_t>(in);
        require(size <= model.quantity, "too many parts in state");
        Layout laid;
        laid.reserve(size);
        for (uint32_t i = 0; i < size; ++i) {
            const uint32_t id = get<uint32_t>(in);
            if (id) {
                require(id <= poses.size(), "unknown pose reference");
                laid.push_back(poses[id - 1]);
                continue;
            }
            const uint32_t type = get<uint32_t>(in);
            const double z = get<double>(in), height = get<double>(in);
            const int32_t preferred = get<int32_t>(in);
            const double score = get<double>(in), gap = get<double>(in);
            require(isfinite(score) && isfinite(gap), "invalid contact score");
            Poly poly{ring(), {}};
            const uint32_t holes = get<uint32_t>(in);
            require(holes <= 1'000'000, "invalid hole count");
            for (uint32_t j = 0; j < holes; ++j)
                poly.holes.push_back(ring());
            Tile tile(type, move(poly), z, height, gap >= 0 ? optional<double>(gap) : nullopt, preferred,
                      score);
            valid_pose(model, tile);
            auto key = make_shared<const HashedTileKey>(tile_key(tile, tile.poly()));
            tile.exact_key = *pool.insert(move(key)).first;
            poses.push_back(move(tile));
            laid.push_back(poses.back());
        }
        return laid;
    };
    state.pending.clear();
    const uint64_t pending = get<uint64_t>(in);
    for (uint64_t i = 0; i < pending; ++i)
        state.pending.push_back(layout());
    const uint64_t next = get<uint64_t>(in);
    for (uint64_t i = 0; i < next; ++i) {
        auto laid = layout();
        auto key = model.key(laid);
        require(state.next.emplace(move(key), move(laid)).second, "duplicate next-layer state");
    }
    state.deepest = layout();

    vector<SharedTileKey> keys;
    const uint64_t visited = get<uint64_t>(in);
    for (uint64_t i = 0; i < visited; ++i) {
        Key key;
        const uint32_t count = get<uint32_t>(in);
        require(count <= model.quantity, "too many parts in visited state");
        key.tiles.reserve(count);
        for (uint32_t j = 0; j < count; ++j) {
            const uint32_t id = get<uint32_t>(in);
            if (id) {
                require(id <= keys.size(), "unknown visited pose reference");
                key.tiles.push_back(keys[id - 1]);
                continue;
            }
            const uint32_t size = get<uint32_t>(in);
            require(size >= 3 && size <= 24'000'000, "invalid visited pose key length");
            TileKey values(size);
            require(bool(in.read(reinterpret_cast<char*>(values.data()),
                                 static_cast<streamsize>(size * sizeof(int64_t)))),
                    "truncated pose key");
            auto tile = make_shared<const HashedTileKey>(move(values));
            keys.push_back(*pool.insert(move(tile)).first);
            key.tiles.push_back(keys.back());
        }
        key.prepare_hash();
        require(state.discovered.insert(move(key)), "duplicate key in visited table");
    }
    if (lazy) {
        state.cursors.resize(state.pending.size());
        for (auto& cursor : state.cursors) {
            const auto flags = get<uint8_t>(in);
            cursor.single_type = split_types && (flags & 8);
            const auto old_flags = cursor.single_type ? flags ^ 8 : flags;
            require((old_flags <= 3 && old_flags != 2) || (old_flags == 5 && model.batch_by_part),
                    "invalid candidate cursor flags");
            cursor.started = flags & 1;
            cursor.positioned = flags & 2;
            cursor.at_type_start = flags & 4;
            for (size_t& index : cursor.after) {
                const auto saved = get<uint64_t>(in);
                require(saved <= numeric_limits<size_t>::max(), "candidate cursor index overflow");
                index = static_cast<size_t>(saved);
            }
            require(!(cursor.positioned || cursor.at_type_start || cursor.single_type) ||
                        cursor.after[0] < model.shapes.size(),
                    "candidate cursor part index");
        }
    }
    require(in.peek() == char_traits<char>::eof(), "trailing bytes in binary checkpoint");
}

class LegacyReader {
    istream& in;
    string chunk;

public:
    explicit LegacyReader(istream& input) : in(input) {}

    int peek() {
        in >> ws;
        return in.peek();
    }

    void take(char expected) {
        require(peek() == expected, "unexpected legacy JSON delimiter");
        in.get();
    }

    // v17 pose objects have numeric arrays and a string type id. A brace in
    // a quoted id does not terminate the record.
    void record(string& encoded, char opening, char closing) {
        take(opening);
        encoded.assign(1, opening);
        const bool quoted = opening == '"';
        bool inside = quoted;
        while (getline(in, chunk, closing)) {
            require(!in.eof(), "unterminated legacy record");
            encoded.append(chunk);
            encoded.push_back(closing);
            if (quoted) {
                size_t escapes = 0;
                for (auto p = chunk.rbegin(); p != chunk.rend() && *p == '\\'; ++p)
                    ++escapes;
                if (escapes % 2 == 0)
                    return;
            } else {
                for (size_t at = chunk.find('"'); at != string::npos; at = chunk.find('"', at + 1)) {
                    size_t escapes = 0;
                    for (size_t p = at; p > 0 && chunk[p - 1] == '\\'; --p)
                        ++escapes;
                    if (escapes % 2 == 0)
                        inside = !inside;
                }
                if (!inside)
                    return;
            }
        }
        require(false, "truncated legacy checkpoint");
    }

    Json scalar() {
        string text;
        if (peek() == '"')
            record(text, '"', '"');
        else
            while (true) {
                int c = in.peek();
                if (c == char_traits<char>::eof() || c == ',' || c == '}' || isspace(c))
                    break;
                text.push_back(static_cast<char>(in.get()));
            }
        return JsonParser(text).parse();
    }

    template <class Visit> void array(Visit visit) {
        take('[');
        if (peek() != ']') {
            while (true) {
                visit();
                if (peek() != ',')
                    break;
                in.get();
            }
        }
        take(']');
    }
};

static void read_legacy(istream& in, const Model& model, State& state) {
    LegacyReader reader(in);
    unordered_map<string, Tile> poses;
    unordered_map<string, SharedTileKey> keys;
    KeyPool pool;
    string encoded;
    auto layout = [&] {
        Layout laid;
        reader.array([&] {
            reader.record(encoded, '{', '}');
            auto known = poses.find(encoded);
            if (known == poses.end()) {
                Tile tile = model.decode_tile(JsonParser(encoded).parse());
                valid_pose(model, tile);
                tile.exact_key = *pool.insert(tile.exact_key).first;
                known = poses.emplace(encoded, move(tile)).first;
            }
            require(laid.size() < model.quantity, "too many parts in legacy state");
            laid.push_back(known->second);
        });
        return laid;
    };
    auto count = [](const Json& value) {
        const double number = value.n(-1);
        require(number >= 0 && number < ldexp(1., 64) && floor(number) == number, "invalid legacy counter");
        return static_cast<uint64_t>(number);
    };
    set<string> fields;
    reader.take('{');
    while (reader.peek() != '}') {
        string name = reader.scalar().s();
        require(fields.insert(name).second, "repeated legacy field");
        reader.take(':');
        if (name == "pending") {
            state.pending.clear();
            reader.array([&] {
                state.pending.push_back(layout());
                if (state.pending.size() % 8192 == 0)
                    cout << "checkpoint_pending_loaded=" << state.pending.size() << endl;
            });
        } else if (name == "next") {
            reader.array([&] {
                auto row = layout();
                auto key = model.key(row);
                require(state.next.emplace(move(key), move(row)).second, "duplicate legacy next state");
            });
        } else if (name == "deepest_partial") {
            state.deepest = layout();
        } else if (name == "discovered") {
            size_t loaded = 0;
            reader.array([&] {
                Key key;
                reader.array([&] {
                    reader.record(encoded, '[', ']');
                    auto known = keys.find(encoded);
                    if (known == keys.end()) {
                        const Json record = JsonParser(encoded).parse();
                        TileKey values;
                        values.reserve(record.a().size());
                        for (const auto& item : record.a()) {
                            const double value = item.n(numeric_limits<double>::quiet_NaN());
                            require(value >= -ldexp(1., 63) && value < ldexp(1., 63) && floor(value) == value,
                                    "invalid legacy pose key");
                            values.push_back(static_cast<int64_t>(value));
                        }
                        auto tile = make_shared<const HashedTileKey>(move(values));
                        known = keys.emplace(encoded, *pool.insert(move(tile)).first).first;
                    }
                    require(key.tiles.size() < model.quantity, "too many parts in legacy visited state");
                    key.tiles.push_back(known->second);
                });
                key.prepare_hash();
                require(state.discovered.insert(move(key)), "duplicate legacy visited state");
                if (++loaded % 8192 == 0)
                    cout << "checkpoint_visited_loaded=" << loaded << endl;
            });
        } else {
            Json value = reader.scalar();
            if (name == "schema")
                require(value.s() == legacy_checkpoint_schema, "legacy schema mismatch");
            else if (name == "input_hash")
                require(value.s() == model.input.full_hash, "legacy input hash mismatch");
            else if (name == "expanded")
                state.expanded = count(value);
            else if (name == "duplicates")
                state.duplicates = count(value);
            else if (name == "matches")
                state.equations = count(value);
            else if (name == "max_placed")
                state.max_placed = count(value);
            else if (name == "elapsed_sec")
                state.elapsed = value.n(-1);
        }
        if (reader.peek() != ',')
            break;
        reader.take(',');
    }
    reader.take('}');
    require(reader.peek() == char_traits<char>::eof(), "trailing data in legacy checkpoint");
    require(fields.contains("schema") && fields.contains("input_hash") && fields.contains("pending") &&
                fields.contains("next"),
            "missing legacy checkpoint field");
    if (model.input.cfg.extra.at("first_solution_only").b(true))
        require(fields.contains("discovered"), "missing legacy visited states");
    verify_header(model, state);
}

static void read(const string& path, const Model& model, State& state) {
    vector<char> buffer(1 << 20);
    ifstream in;
    in.rdbuf()->pubsetbuf(buffer.data(), buffer.size());
    in.open(path, ios::binary);
    require(bool(in), "cannot open " + path);
    array<char, magic.size()> tag{};
    in.read(tag.data(), tag.size());
    in.clear();
    in.seekg(0);
    const string_view version(tag.data(), tag.size());
    const bool split_types = version == split_cursor_magic;
    const bool lazy = version == cursor_magic || split_types;
    require(lazy == model.uses_cursor() && (!split_types || model.batch_by_part),
            "candidate-cursor search mode mismatch");
    if (version == magic || lazy)
        read_binary(in, model, state, lazy, split_types);
    else
        read_legacy(in, model, state);
}

} // namespace face_checkpoint
