#include "face_tiling_internal.hpp"
#include "face_tiling_modes.hpp"

namespace face_tiling {
#include "face/face_parallel.hpp"
#include "face/single_step_layout_index.hpp"
#include "face/face_layout_graph.hpp"
#include "face/face_checkpoint.hpp"

int hardest_first_context_switch_search(Model& model,const Problem& pb,const CliOptions& opts) {
    if (model.lazy_type_order.empty() || model.part_priority.empty())
        throw runtime_error("UNSUPPORTED: --hardest-first-context-switch requires geometric_packing input");
    SearchConfig cfg=pb.cfg;
    apply_runtime_overrides(cfg,opts);
    const double requested_seconds=opts.time_sec.value_or(cfg.time_budget_sec);
    const bool unlimited=(requested_seconds<=0.0);
    const auto started=chrono::steady_clock::now();
    const auto deadline=search_deadline_after(started,requested_seconds);
    // A producer is never cut off by wall time or by a truncated domain.  It
    // hands one accepted child edge back to the scheduler at a time so the
    // deepest search context can be reconsidered; the same persistent cursor is
    // resumed immediately afterwards.  This is a scheduling handoff, not a
    // candidate-domain limit.
    const size_t candidate_batch=1;

    size_t total_parts=0;
    for (const auto& part : pb.parts) total_parts+=static_cast<size_t>(part.quantity);

    auto type_area=[&](size_t type) {
        double best=0;
        for (const auto& form : model.shapes[type]) best=max(best,poly_area_abs(form.poly));
        return best;
    };
    vector<size_t> type_order(model.shapes.size());
    iota(type_order.begin(),type_order.end(),0);
    stable_sort(type_order.begin(),type_order.end(),[&](size_t a,size_t b) {
        const double aa=type_area(a),ab=type_area(b);
        if (abs(aa-ab)>1e-9) return aa>ab;
        const double va=model.part_volumes_mm3[a],vb=model.part_volumes_mm3[b];
        if (abs(va-vb)>1e-9) return va>vb;
        return pb.parts[a].id<pb.parts[b].id;
    });
    const size_t max_streams_per_context=8;
    bool forced_type_order=false;
    if (const auto& forced=cfg.extra.at("difficulty_type_order"); forced.is_arr() && !forced.a().empty()) {
        forced_type_order=true;
        map<string,size_t> rank;
        for (size_t i=0;i<forced.a().size();++i) rank.try_emplace(forced.a()[i].s(),i);
        stable_sort(type_order.begin(),type_order.end(),[&](size_t a,size_t b) {
            auto ra=rank.find(pb.parts[a].id),rb=rank.find(pb.parts[b].id);
            const size_t va=ra==rank.end()?numeric_limits<size_t>::max():ra->second;
            const size_t vb=rb==rank.end()?numeric_limits<size_t>::max():rb->second;
            if (va!=vb) return va<vb;
            return type_area(a)>type_area(b);
        });
    }

    struct CandidateStream {
        size_t type=0;
        ProbeCandidateProducer producer;
        bool in_flight=false;
        bool finished=false;
    };
    struct Context {
        uint64_t id=0;
        shared_ptr<const Layout> layout;
        vector<int> remaining;
        vector<char> started;
        vector<CandidateStream> streams;
        size_t next_type_cursor=0;
        size_t depth=0;
        bool dead=false;
    };
    // A worker returns fully materialized child search nodes.  There is no
    // separate packing/placement phase: a candidate pose IS the edge to a child
    // context, and the worker has already applied that edge to the parent state.
    struct ChildState {
        Layout layout;
        vector<int> remaining;
        size_t depth=0;
    };
    struct GenerationJob {
        uint64_t context_id=0;
        size_t stream_index=0;
        size_t type=0;
        size_t depth=0;
        double area=0;
        shared_ptr<const Layout> layout;
        vector<int> remaining;
        ProbeCandidateProducer producer;
    };
    struct GenerationJobLess {
        bool operator()(const GenerationJob& a,const GenerationJob& b) const {
            if (a.depth!=b.depth) return a.depth<b.depth;
            if (abs(a.area-b.area)>1e-9) return a.area<b.area;
            if (a.context_id!=b.context_id) return a.context_id>b.context_id;
            return a.stream_index>b.stream_index;
        }
    };
    struct GenerationResult {
        uint64_t context_id=0;
        size_t stream_index=0;
        size_t type=0;
        ProbeCandidateProducer producer;
        vector<ChildState> children;
        bool interrupted=false;
        bool finished=false;
        uint64_t matches=0;
    };

    unordered_map<uint64_t,Context> contexts;
    contexts.reserve(16384);
    uint64_t next_context_id=1;
    uint64_t contexts_created=0,streams_created=0,streams_finished=0,child_states_created=0;

    size_t worker_count=min<size_t>(16,max<size_t>(1,static_cast<size_t>(cfg.threads)));
    vector<unique_ptr<Model>> worker_models;
    worker_models.reserve(worker_count);
    for (size_t i=0;i<worker_count;++i)
        worker_models.push_back(make_unique<Model>(pb,opts.local_rect_cover,opts.cavity_constraints));

    mutex job_mutex;
    condition_variable job_cv;
    priority_queue<GenerationJob,vector<GenerationJob>,GenerationJobLess> job_queue;
    mutex result_mutex;
    vector<GenerationResult> result_queue;
    atomic<bool> cancel{false};
    atomic<bool> stop_workers{false};
    atomic<bool> generation_interrupt{false};
    atomic<size_t> outstanding{0};
    uint64_t generated_batches=0,generated_candidates=0,generation_yields=0;
    vector<thread> workers;
    workers.reserve(worker_count);
    for (size_t worker_index=0;worker_index<worker_count;++worker_index) {
        workers.emplace_back([&,worker_index] {
            Model& worker=*worker_models[worker_index];
            while (true) {
                GenerationJob job;
                {
                    unique_lock<mutex> lock(job_mutex);
                    job_cv.wait(lock,[&] {return stop_workers.load() || !job_queue.empty();});
                    if (stop_workers.load() && job_queue.empty()) break;
                    job=move(const_cast<GenerationJob&>(job_queue.top()));
                    job_queue.pop();
                }
                GenerationResult result;
                result.context_id=job.context_id;
                result.stream_index=job.stream_index;
                result.type=job.type;
                vector<Tile> candidates;
                worker.probe_target_type=job.type;
                worker.probe_ignore_horizontal_support=true;
                // Keep the producer workspace across handoffs.  It contains
                // only layout-local prepared yaw/target caches; resetting it on
                // every one-child handoff was the main source of repeated work.
                try {
                    append_probe_candidate_batch(worker,*job.layout,job.type,job.producer,
                        candidates,deadline,
                        result.interrupted,result.matches,candidate_batch,&generation_interrupt);
                } catch (...) {
                    worker.probe_target_type.reset();
                    outstanding.fetch_sub(1);
                    throw;
                }
                worker.probe_target_type.reset();
                result.producer=move(job.producer);
                result.finished=result.producer.finished;
                ++generated_batches;
                if (result.interrupted) ++generation_yields;
                generated_candidates+=candidates.size();
                result.children.reserve(candidates.size());
                for (auto& tile : candidates) {
                    Layout child_layout=*job.layout;
                    child_layout.push_back(move(tile));
                    vector<int> child_remaining=job.remaining;
                    --child_remaining[job.type];
                    result.children.push_back(ChildState{move(child_layout),move(child_remaining),
                        job.depth+1});
                }
                {
                    lock_guard<mutex> lock(result_mutex);
                    result_queue.push_back(move(result));
                }
                outstanding.fetch_sub(1);
            }
        });
    }

    auto start_more_streams=[&](Context& ctx) {
        size_t active=0;
        for (const auto& stream : ctx.streams)
            if (!stream.finished || stream.in_flight) ++active;
        while (active<max_streams_per_context) {
            bool started_one=false;
            while (ctx.next_type_cursor<type_order.size()) {
                const size_t type=type_order[ctx.next_type_cursor++];
                if (ctx.remaining[type]<=0 || ctx.started[type]) continue;
                ctx.started[type]=1;
                ctx.streams.push_back(CandidateStream{type,ProbeCandidateProducer{},false,false});
                ++streams_created;
                ++active;
                started_one=true;
                break;
            }
            if (!started_one) break;
        }
    };

    Layout best_layout;
    Layout found_layout;
    Json found_validation(Json::Object{});
    bool found=false,timed_out=false;
    uint64_t max_depth=0;
    auto note_best=[&](const Layout& layout) {
        if (layout.size()>best_layout.size()) {
            best_layout=layout;
            max_depth=max(max_depth,layout.size());
        }
    };
    auto validate_layout=[&](const Layout& layout)->tuple<bool,string> {
        vector<int> counts(pb.parts.size());
        for (size_t t=0;t<counts.size();++t) counts[t]=pb.parts[t].quantity;
        for (const auto& tile : layout) {
            if (tile.type>=counts.size() || --counts[tile.type]<0)
                return {false,"inventory mismatch"};
        }
        for (int value : counts) if (value!=0) return {false,"inventory incomplete"};
        Layout prior;
        prior.reserve(layout.size());
        for (size_t i=0;i<layout.size();++i) {
            const auto& tile=layout[i];
            if (!model.fits(tile,prior,true))
                return {false,"exact bounds/collision/support check failed at placement "+to_string(i+1)};
            prior.push_back(tile);
        }
        return {true,"ok"};
    };

    auto layout_pose_json=[&](const Layout& layout) {
        Json rows(Json::Array{});
        for (const auto& tile : layout) rows.push_back(probe_tile_json(model,tile));
        return rows;
    };
    auto producer_to_json=[&](const ProbeCandidateProducer& producer) {
        Json j(Json::Object{});
        j["initialized"]=producer.initialized;
        j["finished"]=producer.finished;
        j["batches"]=static_cast<int64_t>(producer.batches);
        j["matches"]=static_cast<int64_t>(producer.matches);
        Json cursor(Json::Object{});
        Json after(Json::Array{});
        for (size_t k=0;k<producer.cursor.after.size();++k)
            after.push_back(static_cast<int64_t>(producer.cursor.after[k]));
        cursor["after"]=move(after);
        cursor["started"]=producer.cursor.started;
        cursor["positioned"]=producer.cursor.positioned;
        cursor["finished"]=producer.cursor.finished;
        cursor["at_type_start"]=producer.cursor.at_type_start;
        cursor["single_type"]=producer.cursor.single_type;
        Json circle_origins(Json::Array{});
        for (const auto& [x,y,zv] : producer.cursor.analytic_circle_origins)
            circle_origins.push_back(Json::Array{static_cast<int64_t>(x),
                static_cast<int64_t>(y),static_cast<int64_t>(zv)});
        cursor["analytic_circle_origins"]=move(circle_origins);
        j["cursor"]=move(cursor);
        return j;
    };
    auto producer_from_json=[&](const Json& j) {
        if (!j.is_obj()) throw runtime_error("CHECKPOINT: candidate producer must be an object");
        ProbeCandidateProducer producer;
        producer.initialized=j.at("initialized").b(false);
        producer.finished=j.at("finished").b(false);
        producer.batches=static_cast<uint64_t>(max(0.0,j.at("batches").n(0)));
        producer.matches=static_cast<uint64_t>(max(0.0,j.at("matches").n(0)));
        const Json& cursor=j.at("cursor");
        const Json& after=cursor.at("after");
        if (!after.is_arr()||after.a().size()!=producer.cursor.after.size())
            throw runtime_error("CHECKPOINT: producer cursor.after has wrong size");
        for (size_t k=0;k<producer.cursor.after.size();++k)
            producer.cursor.after[k]=static_cast<size_t>(max(0.0,after[k].n(0)));
        producer.cursor.started=cursor.at("started").b(false);
        producer.cursor.positioned=cursor.at("positioned").b(false);
        producer.cursor.finished=cursor.at("finished").b(false);
        producer.cursor.at_type_start=cursor.at("at_type_start").b(false);
        producer.cursor.single_type=cursor.at("single_type").b(false);
        const Json& circle_origins=cursor.at("analytic_circle_origins");
        if (circle_origins.is_arr()) for (const auto& row : circle_origins.a()) {
            if (!row.is_arr()||row.a().size()!=3) continue;
            producer.cursor.analytic_circle_origins.emplace(
                static_cast<int64_t>(llround(row.a()[0].n(0))),
                static_cast<int64_t>(llround(row.a()[1].n(0))),
                static_cast<int64_t>(llround(row.a()[2].n(0))));
        }
        return producer;
    };

    set<RotationCanonicalHash> seen_rotation_states;
    uint64_t rotation_duplicate_children_dropped=0;
    const string forest_checkpoint_path=opts.checkpoint.empty()
        ? (fs::path(opts.output)/"candidate_forest_checkpoint.json").string()
        : opts.checkpoint;
    const double checkpoint_interval_sec=opts.no_checkpoint ? 0.0 :
        opts.checkpoint_every_sec.value_or(60.0);
    const bool checkpoint_enabled=!opts.no_checkpoint && checkpoint_interval_sec>0.0;
    auto checkpoint_started=chrono::steady_clock::now();
    auto next_checkpoint_at=checkpoint_enabled
        ? checkpoint_started+chrono::duration_cast<chrono::steady_clock::duration>(
              chrono::duration<double>(checkpoint_interval_sec))
        : chrono::steady_clock::time_point::max();
    bool checkpoint_requested=false;
    bool resume_loaded=false;
    uint64_t checkpoint_writes=0;
    double elapsed_sec_prior=0;
    size_t initial_seed_parts=0;
    string initial_seed_file=opts.hardest_first_seed;

    auto snapshot_remaining_json=[&](const Layout& layout) {
        vector<int> counts(pb.parts.size());
        for (size_t t=0;t<counts.size();++t) counts[t]=pb.parts[t].quantity;
        for (const auto& tile : layout)
            if (tile.type<counts.size()) --counts[tile.type];
        Json out(Json::Object{});
        for (size_t t=0;t<counts.size();++t)
            if (counts[t]>0) out[pb.parts[t].id]=static_cast<int64_t>(counts[t]);
        return out;
    };
    auto snapshot_poses_json=[&](const Layout& layout) {
        Json out(Json::Object{});
        out["schema"]="face-layout-poses/v1";
        out["placements"]=layout_pose_json(layout);
        return out;
    };

    function<void()> save_forest_checkpoint;
    save_forest_checkpoint=[&]() {
        if (opts.no_checkpoint) return;
        const double elapsed_total_now=elapsed_sec_prior+
            chrono::duration<double>(chrono::steady_clock::now()-started).count();
        Json checkpoint(Json::Object{});
        checkpoint["schema"]="face-tiling-candidate-forest-checkpoint/v1";
        checkpoint["input"]=pb.source_path;
        checkpoint["full_input_hash"]=pb.full_hash;
        checkpoint["fixed_input_hash"]=pb.fixed_hash;
        checkpoint["elapsed_sec_prior"]=elapsed_sec_prior;
        checkpoint["elapsed_sec_total"]=elapsed_total_now;
        checkpoint["next_context_id"]=static_cast<int64_t>(next_context_id);
        checkpoint["contexts_created"]=static_cast<int64_t>(contexts_created);
        checkpoint["streams_created"]=static_cast<int64_t>(streams_created);
        checkpoint["streams_finished"]=static_cast<int64_t>(streams_finished);
        checkpoint["child_states_created"]=static_cast<int64_t>(child_states_created);
        checkpoint["generated_batches"]=static_cast<int64_t>(generated_batches);
        checkpoint["generated_candidates"]=static_cast<int64_t>(generated_candidates);
        checkpoint["generation_yields"]=static_cast<int64_t>(generation_yields);
        checkpoint["rotation_duplicate_children_dropped"]=
            static_cast<int64_t>(rotation_duplicate_children_dropped);
        checkpoint["checkpoint_writes"]=static_cast<int64_t>(checkpoint_writes);
        checkpoint["initial_seed_parts"]=static_cast<int64_t>(initial_seed_parts);
        checkpoint["initial_seed_file"]=initial_seed_file;
        checkpoint["resume_loaded"]=resume_loaded;
        checkpoint["best_layout"]=layout_pose_json(best_layout);
        checkpoint["best_partial_parts"]=static_cast<int64_t>(best_layout.size());
        Json hashes(Json::Array{});
        for (const auto& hash : seen_rotation_states)
            hashes.push_back(Json::Array{static_cast<int64_t>(hash.first),
                                         static_cast<int64_t>(hash.second)});
        checkpoint["seen_rotation_states"]=move(hashes);
        Json context_rows(Json::Array{});
        vector<uint64_t> ids;
        ids.reserve(contexts.size());
        for (const auto& [id,ctx] : contexts) if (!ctx.dead) ids.push_back(id);
        sort(ids.begin(),ids.end());
        for (uint64_t id : ids) {
            const Context& ctx=contexts.at(id);
            Json row(Json::Object{});
            row["id"]=static_cast<int64_t>(ctx.id);
            row["depth"]=static_cast<int64_t>(ctx.depth);
            row["next_type_cursor"]=static_cast<int64_t>(ctx.next_type_cursor);
            row["layout"]=layout_pose_json(*ctx.layout);
            Json remaining(Json::Array{});
            for (int value : ctx.remaining) remaining.push_back(static_cast<int64_t>(value));
            row["remaining"]=move(remaining);
            Json started(Json::Array{});
            for (char value : ctx.started) started.push_back(static_cast<int64_t>(value?1:0));
            row["started"]=move(started);
            Json streams(Json::Array{});
            for (const auto& stream : ctx.streams) {
                Json srow(Json::Object{});
                srow["type"]=static_cast<int64_t>(stream.type);
                srow["finished"]=stream.finished;
                srow["producer"]=producer_to_json(stream.producer);
                streams.push_back(move(srow));
            }
            row["streams"]=move(streams);
            context_rows.push_back(move(row));
        }
        checkpoint["contexts"]=move(context_rows);
        write_text_atomic(forest_checkpoint_path,json_dump(checkpoint,2));
        ++checkpoint_writes;
        write_text_atomic((fs::path(opts.output)/"candidate_forest_progress.json").string(),
            json_dump(Json(Json::Object{
                {"schema","face-tiling-candidate-forest-progress/v1"},
                {"elapsed_sec_total",elapsed_total_now},
                {"best_partial_parts",static_cast<int64_t>(best_layout.size())},
                {"best_partial_remaining",snapshot_remaining_json(best_layout)},
                {"contexts_live",static_cast<int64_t>(ids.size())},
                {"contexts_created",static_cast<int64_t>(contexts_created)},
                {"child_states_created",static_cast<int64_t>(child_states_created)},
                {"generated_batches",static_cast<int64_t>(generated_batches)},
                {"generated_candidates",static_cast<int64_t>(generated_candidates)},
                {"checkpoint_file",forest_checkpoint_path},
                {"checkpoint_writes",static_cast<int64_t>(checkpoint_writes)}
            }),2));
        write_text_atomic((fs::path(opts.output)/"candidate_forest_best_poses.json").string(),
                          json_dump(snapshot_poses_json(best_layout),2));
    };

    auto load_forest_checkpoint=[&](const string& path) {
        const Json checkpoint=parse_json_file(path);
        if (checkpoint.at("schema").s()!="face-tiling-candidate-forest-checkpoint/v1")
            throw runtime_error("CHECKPOINT: not a candidate forest checkpoint");
        if (checkpoint.at("full_input_hash").s()!=pb.full_hash)
            throw runtime_error("CHECKPOINT: full input hash mismatch for candidate forest resume");
        elapsed_sec_prior=checkpoint.at("elapsed_sec_total").n(0.0);
        next_context_id=static_cast<uint64_t>(max(0.0,checkpoint.at("next_context_id").n(1)));
        contexts_created=static_cast<uint64_t>(max(0.0,checkpoint.at("contexts_created").n(0)));
        streams_created=static_cast<uint64_t>(max(0.0,checkpoint.at("streams_created").n(0)));
        streams_finished=static_cast<uint64_t>(max(0.0,checkpoint.at("streams_finished").n(0)));
        child_states_created=static_cast<uint64_t>(max(0.0,checkpoint.at("child_states_created").n(0)));
        generated_batches=static_cast<uint64_t>(max(0.0,checkpoint.at("generated_batches").n(0)));
        generated_candidates=static_cast<uint64_t>(max(0.0,checkpoint.at("generated_candidates").n(0)));
        generation_yields=static_cast<uint64_t>(max(0.0,checkpoint.at("generation_yields").n(0)));
        rotation_duplicate_children_dropped=static_cast<uint64_t>(max(0.0,
            checkpoint.at("rotation_duplicate_children_dropped").n(0)));
        checkpoint_writes=static_cast<uint64_t>(max(0.0,checkpoint.at("checkpoint_writes").n(0)));
        initial_seed_parts=static_cast<size_t>(max(0.0,checkpoint.at("initial_seed_parts").n(0)));
        initial_seed_file=checkpoint.at("initial_seed_file").s("");
        contexts.clear();
        for (const auto& row : checkpoint.at("contexts").a()) {
            Context ctx;
            ctx.id=static_cast<uint64_t>(max(0.0,row.at("id").n(0)));
            ctx.depth=static_cast<size_t>(max(0.0,row.at("depth").n(0)));
            ctx.next_type_cursor=static_cast<size_t>(max(0.0,row.at("next_type_cursor").n(0)));
            vector<int> decoded_remaining;
            Layout layout=decode_layout_poses_json(model,row.at("layout"),
                                                   decoded_remaining,"candidate forest context");
            ctx.layout=make_shared<const Layout>(move(layout));
            ctx.remaining=decoded_remaining;
            const Json& remaining=row.at("remaining");
            if (remaining.is_arr()&&remaining.a().size()==ctx.remaining.size())
                for (size_t i=0;i<ctx.remaining.size();++i)
                    if (static_cast<int>(llround(remaining[i].n(0)))!=ctx.remaining[i])
                        throw runtime_error("CHECKPOINT: context remaining inventory mismatch");
            ctx.started.assign(pb.parts.size(),0);
            const Json& started=row.at("started");
            if (started.is_arr()) for (size_t i=0;i<min(started.a().size(),ctx.started.size());++i)
                ctx.started[i]=started[i].b(false)?1:0;
            ctx.streams.clear();
            for (const auto& srow : row.at("streams").a()) {
                CandidateStream stream;
                stream.type=static_cast<size_t>(max(0.0,srow.at("type").n(0)));
                if (stream.type>=model.shapes.size())
                    throw runtime_error("CHECKPOINT: context stream has invalid type");
                stream.finished=srow.at("finished").b(false);
                stream.in_flight=false;
                stream.producer=producer_from_json(srow.at("producer"));
                ctx.streams.push_back(move(stream));
            }
            next_context_id=max(next_context_id,ctx.id+1);
            contexts.emplace(ctx.id,move(ctx));
        }
        if (contexts.empty()) throw runtime_error("CHECKPOINT: candidate forest has no live contexts");
        vector<int> best_remaining;
        best_layout=decode_layout_poses_json(model,checkpoint.at("best_layout"),
                                             best_remaining,"candidate forest best layout");
        max_depth=max(max_depth,best_layout.size());
        seen_rotation_states.clear();
        for (const auto& hash_row : checkpoint.at("seen_rotation_states").a()) {
            if (!hash_row.is_arr()||hash_row.a().size()!=2) continue;
            seen_rotation_states.insert({static_cast<uint64_t>(
                llround(hash_row.a()[0].n(0))),static_cast<uint64_t>(
                llround(hash_row.a()[1].n(0)))});
        }
        if (seen_rotation_states.empty())
            for (const auto& [id,ctx] : contexts)
                seen_rotation_states.insert(canonical_rotation_layout_hash(
                    *ctx.layout,model.width,model.depth));
        resume_loaded=true;
    };

    if (!opts.resume.empty()) {
        load_forest_checkpoint(opts.resume);
    }
    if (!resume_loaded) {
        Layout initial_seed_layout;
        vector<int> initial_seed_remaining;
        if (!opts.hardest_first_seed.empty()) {
            initial_seed_layout=load_partial_seed_layout(model,opts.hardest_first_seed,
                                                         initial_seed_remaining);
            initial_seed_parts=initial_seed_layout.size();
            note_best(initial_seed_layout);
        }
        Context root;
        root.id=next_context_id++;
        root.layout=make_shared<const Layout>(initial_seed_layout);
        root.remaining.resize(pb.parts.size());
        root.started.assign(pb.parts.size(),0);
        if (initial_seed_parts>0) {
            root.remaining=initial_seed_remaining;
        } else {
            for (size_t t=0;t<pb.parts.size();++t) root.remaining[t]=pb.parts[t].quantity;
        }
        root.depth=initial_seed_parts;
        contexts.emplace(root.id,move(root));
        ++contexts_created;
        seen_rotation_states.insert(canonical_rotation_layout_hash(
            initial_seed_layout,model.width,model.depth));
    }
    if (!opts.no_checkpoint) save_forest_checkpoint();
    auto next_progress=chrono::steady_clock::now()+chrono::seconds(30);
    bool stop_after_checkpoint=false;

    while (true) {
        const auto loop_now=chrono::steady_clock::now();
        if (!unlimited && loop_now>=deadline) {
            timed_out=true;
            stop_after_checkpoint=true;
            checkpoint_requested=true;
            generation_interrupt.store(true,memory_order_relaxed);
        }
        if (checkpoint_enabled && loop_now>=next_checkpoint_at) {
            checkpoint_requested=true;
            generation_interrupt.store(true,memory_order_relaxed);
        }
        if (loop_now>=next_progress) {
            size_t live_contexts=0,max_live=0,active_streams=0,in_flight_streams=0;
            map<size_t,size_t> depth_hist;
            for (const auto& [id,ctx] : contexts) {
                if (ctx.dead) continue;
                ++live_contexts;
                max_live=max(max_live,ctx.depth);
                ++depth_hist[ctx.depth];
                for (const auto& stream : ctx.streams) {
                    if (stream.in_flight) ++in_flight_streams;
                    if (!stream.finished || stream.in_flight) ++active_streams;
                }
            }
            const double live_sec=chrono::duration<double>(loop_now-started).count();
            const auto wall_now=chrono::system_clock::to_time_t(chrono::system_clock::now());
            tm wall_tm{};
#if defined(_WIN32)
            localtime_s(&wall_tm,&wall_now);
#else
            localtime_r(&wall_now,&wall_tm);
#endif
            char wall_text[32]{};
            strftime(wall_text,sizeof(wall_text),"%Y-%m-%d %H:%M:%S",&wall_tm);
            cout<<"["<<wall_text<<"] candidate_forest_live"
                <<" elapsed_sec="<<fixed<<setprecision(1)<<live_sec
                <<" best="<<best_layout.size()<<"/"<<total_parts
                <<" contexts_total="<<contexts_created
                <<" live_contexts="<<live_contexts
                <<" max_live_depth="<<max_live
                <<" active_streams="<<active_streams
                <<" in_flight_streams="<<in_flight_streams
                <<" outstanding="<<outstanding.load()
                <<" children_created="<<child_states_created
                <<" candidates="<<generated_candidates
                <<" batches="<<generated_batches
                <<" yields="<<generation_yields;
            size_t shown=0;
            for (auto it=depth_hist.rbegin();it!=depth_hist.rend() && shown<6;++it,++shown)
                cout<<" d"<<it->first<<":"<<it->second;
            cout<<"\n"<<flush;
            next_progress=loop_now+chrono::seconds(30);
        }

        vector<GenerationResult> results;
        {
            lock_guard<mutex> lock(result_mutex);
            results.swap(result_queue);
        }
        for (auto& result : results) {
            auto it=contexts.find(result.context_id);
            if (it==contexts.end()) continue;
            Context& ctx=it->second;
            if (result.stream_index>=ctx.streams.size()) continue;
            auto& stream=ctx.streams[result.stream_index];
            stream.in_flight=false;
            const bool was_finished=stream.finished;
            stream.producer=move(result.producer);
            stream.finished=stream.producer.finished;
            if (stream.finished && !was_finished) ++streams_finished;
            for (auto& child_state : result.children) {
                ++child_states_created;
                if (child_state.layout.size()==total_parts) {
                    auto [ok,reason]=validate_layout(child_state.layout);
                    if (ok) {
                        found=true;
                        found_layout=move(child_state.layout);
                        found_validation=Json(Json::Object{{"passed",true},{"reason","ok"},
                            {"parts",static_cast<int64_t>(found_layout.size())},
                            {"horizontal_support_requirement",model.require_horizontal_support?"required":"disabled"}});
                        break;
                    }
                    continue;
                }
                const auto rotation_hash=canonical_rotation_layout_hash(
                    child_state.layout,model.width,model.depth);
                if (!seen_rotation_states.insert(rotation_hash).second) {
                    ++rotation_duplicate_children_dropped;
                    continue;
                }
                Context child;
                child.id=next_context_id++;
                child.layout=make_shared<const Layout>(move(child_state.layout));
                child.remaining=move(child_state.remaining);
                child.started.assign(pb.parts.size(),0);
                child.depth=child_state.depth;
                note_best(*child.layout);
                contexts.emplace(child.id,move(child));
                ++contexts_created;
            }
            if (found) break;
        }
        if (found) break;

        if (checkpoint_requested) {
            bool results_empty=false;
            {
                lock_guard<mutex> lock(result_mutex);
                results_empty=result_queue.empty();
            }
            if (outstanding.load()!=0 || !results_empty) {
                this_thread::sleep_for(chrono::milliseconds(1));
                continue;
            }
            save_forest_checkpoint();
            checkpoint_requested=false;
            if (checkpoint_enabled)
                next_checkpoint_at=chrono::steady_clock::now()+
                    chrono::duration_cast<chrono::steady_clock::duration>(
                        chrono::duration<double>(checkpoint_interval_sec));
            if (stop_after_checkpoint) break;
            generation_interrupt.store(false,memory_order_relaxed);
        }

        vector<GenerationJob> jobs;
        vector<uint64_t> dead_ids;
        for (auto& [id,ctx] : contexts) {
            if (ctx.dead) continue;
            start_more_streams(ctx);
            size_t active=0;
            for (const auto& stream : ctx.streams)
                if (!stream.finished || stream.in_flight) ++active;
            const bool unstarted=ctx.next_type_cursor<type_order.size();
            if (active==0 && !unstarted) {ctx.dead=true;dead_ids.push_back(id);continue;}
            for (size_t si=0;si<ctx.streams.size();++si) {
                auto& stream=ctx.streams[si];
                if (stream.finished || stream.in_flight) continue;
                stream.in_flight=true;
                GenerationJob job;
                job.context_id=ctx.id; job.stream_index=si; job.type=stream.type;
                job.depth=ctx.depth; job.area=type_area(stream.type);
                job.layout=ctx.layout; job.remaining=ctx.remaining; job.producer=stream.producer;
                jobs.push_back(move(job));
            }
        }
        for (uint64_t id : dead_ids) contexts.erase(id);
        sort(jobs.begin(),jobs.end(),[&](const GenerationJob& a,const GenerationJob& b) {
            if (a.depth!=b.depth) return a.depth>b.depth;
            if (abs(a.area-b.area)>1e-9) return a.area>b.area;
            if (a.context_id!=b.context_id) return a.context_id<b.context_id;
            return a.stream_index<b.stream_index;
        });
        const size_t inflight_cap=max<size_t>(worker_count*4,4);
        size_t inflight_now=outstanding.load();
        for (auto& job : jobs) {
            if (inflight_now>=inflight_cap) {
                auto it=contexts.find(job.context_id);
                if (it!=contexts.end() && job.stream_index<it->second.streams.size())
                    it->second.streams[job.stream_index].in_flight=false;
                continue;
            }
            {
                lock_guard<mutex> lock(job_mutex);
                job_queue.push(move(job));
            }
            outstanding.fetch_add(1);
            ++inflight_now;
            job_cv.notify_one();
        }

        bool live=false;
        for (const auto& [id,ctx] : contexts) if (!ctx.dead) {live=true;break;}
        if (!live && outstanding.load()==0) break;
        this_thread::sleep_for(chrono::milliseconds(1));
    }

    if (!found && !checkpoint_requested) save_forest_checkpoint();
    generation_interrupt.store(true,memory_order_relaxed);
    cancel.store(true);
    {
        lock_guard<mutex> lock(job_mutex);
        stop_workers.store(true);
    }
    job_cv.notify_all();
    for (auto& thread : workers) thread.join();
    for (auto& worker : worker_models) model.merge_contour_feature_metrics(*worker);

    const double elapsed=chrono::duration<double>(chrono::steady_clock::now()-started).count();
    if (found) best_layout=found_layout;
    auto remaining_json=[&](const Layout& layout) {
        vector<int> counts(pb.parts.size());
        for (size_t t=0;t<counts.size();++t) counts[t]=pb.parts[t].quantity;
        for (const auto& tile : layout) if (tile.type<counts.size()) --counts[tile.type];
        Json out(Json::Object{});
        for (size_t t=0;t<counts.size();++t) if (counts[t]>0) out[pb.parts[t].id]=static_cast<int64_t>(counts[t]);
        return out;
    };
    auto poses_json=[&](const Layout& layout) {
        Json out(Json::Object{});
        out["schema"]="face-layout-poses/v1";
        Json placements(Json::Array{});
        for (const auto& tile : layout) placements.push_back(probe_tile_json(model,tile));
        out["placements"]=move(placements);
        return out;
    };
    Json result(Json::Object{});
    result["schema"]="face-tiling-candidate-forest/v1";
    result["mode"]="candidate_list_is_the_search_tree";
    result["input"]=pb.source_path;
    result["found"]=found;
    result["timed_out"]=timed_out;
    result["elapsed_sec"]=elapsed;
    result["elapsed_sec_total"]=elapsed_sec_prior+elapsed;
    result["resumed"]=resume_loaded;
    result["resume_file"]=opts.resume;
    result["checkpoint_file"]=forest_checkpoint_path;
    result["checkpoint_writes"]=static_cast<int64_t>(checkpoint_writes);
    result["total_parts"]=static_cast<int64_t>(total_parts);
    result["seed_file"]=initial_seed_file;
    result["seed_parts"]=static_cast<int64_t>(initial_seed_parts);
    result["best_partial_parts"]=static_cast<int64_t>(best_layout.size());
    result["best_partial_remaining"]=remaining_json(best_layout);
    result["configuration"]=Json(Json::Object{
        {"candidate_batch",static_cast<int64_t>(candidate_batch)},
        {"candidate_domain_limits","none"},
        {"worker_threads",static_cast<int64_t>(worker_count)},
        {"max_streams_per_context",static_cast<int64_t>(max_streams_per_context)},
        {"per_type_candidate_time_budget","none"},
        {"cooperative_preemption_quantum_sec",0.0},
        {"preemption_semantics","no wall-clock candidate slice; every accepted child is an immediate resumable handoff; producer cursor/domain is never truncated"},
        {"candidate_timeout_prunes",0},
        {"packing_stage","none; worker-generated candidates directly become child search nodes"},
        {"warm_start","load exact face-layout-poses/v1 seed; search only remaining inventory"},
        {"seed_parts",static_cast<int64_t>(initial_seed_parts)},
        {"checkpoint_interval_sec",checkpoint_interval_sec},
        {"checkpoint_schema","face-tiling-candidate-forest-checkpoint/v1"},
        {"resumable","frontier contexts + producer cursors + rotation hashes + best layout"},
        {"type_order",forced_type_order?"forced_difficulty_order_then_area":"footprint_area_desc"},
        {"child_state_canonicalization",
            fabs(model.width-model.depth)<=geometric_epsilon ?
                "rotation_0_90_180_270_square" : "rotation_0_180_rectangle"},
        {"use_contour_features",model.use_contour_features},
        {"curve_geometry",curve_geometry_stats(model.input)},
        {"contour_anchor_min_length_mm",model.contour_anchor_min_length_mm},
        {"contour_arc_candidate_min_length_mm",model.contour_arc_candidate_min_length_mm},
        {"contour_arc_candidate_min_radius_mm",model.contour_arc_candidate_min_radius_mm},
        {"contour_arc_tangent_samples",static_cast<int64_t>(model.contour_arc_tangent_samples)},
        {"contour_circle_tangent_samples",static_cast<int64_t>(model.contour_circle_tangent_samples)},
        {"contour_circle_contact_equations",model.contour_circle_contacts},
        {"contour_feature_metrics",model.contour_feature_stats()},
        {"collision_geometry_source","authoritative line/arc CurveProfile; derived point rings are acceleration only"},
        {"global_run_wall_limit_sec",unlimited?0.0:requested_seconds},
        {"global_run_limit_semantics","whole-run stop only; it does not classify a candidate/type as exhausted"}
    });
    result["statistics"]=Json(Json::Object{
        {"contexts_created",static_cast<int64_t>(contexts_created)},
        {"candidate_streams_created",static_cast<int64_t>(streams_created)},
        {"candidate_streams_finished",static_cast<int64_t>(streams_finished)},
        {"child_states_created",static_cast<int64_t>(child_states_created)},
        {"candidate_batches_generated",static_cast<int64_t>(generated_batches)},
        {"candidates_generated",static_cast<int64_t>(generated_candidates)},
        {"max_depth",static_cast<int64_t>(max_depth)},
        {"best_partial_parts",static_cast<int64_t>(best_layout.size())},
        {"initial_seed_parts",static_cast<int64_t>(initial_seed_parts)},
        {"candidate_timeout_prunes",0},
        {"rotation_duplicate_child_states_dropped",
            static_cast<int64_t>(rotation_duplicate_children_dropped)},
        {"cooperative_generation_yields",static_cast<int64_t>(generation_yields)},
        {"checkpoint_writes",static_cast<int64_t>(checkpoint_writes)},
        {"resumed",resume_loaded}
    });
    if (found) result["validation"]=found_validation;
    else result["validation"]=Json(Json::Object{{"passed",false},
        {"reason",timed_out?"global run limit reached; candidate forest remains resumable":"candidate forest exhausted"}});
    const string result_path=(fs::path(opts.output)/"candidate_forest_result.json").string();
    if (found) {
        write_text_atomic((fs::path(opts.output)/"candidate_forest_poses.json").string(),
                          json_dump(poses_json(found_layout),2));
        write_probe_scad(model,found_layout,(fs::path(opts.output)/"candidate_forest_preview.scad").string());
    } else {
        write_text_atomic((fs::path(opts.output)/"candidate_forest_best_poses.json").string(),
                          json_dump(poses_json(best_layout),2));
        write_probe_scad(model,best_layout,(fs::path(opts.output)/"candidate_forest_best_preview.scad").string());
    }
    write_text_atomic(result_path,json_dump(result,2));
    cout<<"candidate_forest_found="<<(found?"yes":"no")
        <<" timed_out="<<(timed_out?"yes":"no")
        <<" placed="<<best_layout.size()<<"/"<<total_parts
        <<" contexts="<<contexts_created
        <<" streams="<<streams_created
        <<" children="<<child_states_created
        <<" candidates="<<generated_candidates
        <<" candidate_timeout_prunes=0"
        <<" elapsed_sec="<<elapsed<<"\n";
    cout<<"candidate_forest_result="<<result_path<<"\n";
    return 0;
}

} // namespace face_tiling
